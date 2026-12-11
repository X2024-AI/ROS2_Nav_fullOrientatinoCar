#!/usr/bin/env python3
"""End-to-end test of the base driver WITHOUT the car.

fake_mcu (pty)  <->  serial_bridge  <->  base_controller  +  static lidar TF,
all started through the real launch file, on an isolated ROS domain. The test
node drives the base and checks:

  1. link comes up: ~100 Hz wheel feedback, diagnostics OK, no CRC errors
  2. forward 0.3 m/s for 2 s      -> odometry x ~= 0.58 m, y and yaw stay ~0
  3. strafe left 0.2 m/s for 1.5 s -> y grows, x unchanged
  4. turn 0.8 rad/s for 1.5 s     -> yaw ~= 1.15 rad (gyro fusion)
  5. /cmd_vel stops arriving       -> wheel commands drop to zero (timeout)
  6. e-stop service                -> wheel commands zero, /estop latched; release restores
  7. TF odom -> base_footprint -> livox_frame resolves; /joint_states has 4 wheels
  8. battery voltage reported (~23.95 V from the fake MCU)
  9. odometry matches the simulator's ground truth (5 cm / 3 deg)
 10. kill the fake MCU            -> diagnostics report the MCU offline

Run:  bash scripts/run_e2e_test.sh          (add --soak 120 for a longer link soak)
"""

import argparse
import math
import os
import select
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener



class Harness(Node):

    def __init__(self) -> None:
        super().__init__("e2e_test")
        self.latest = {}
        self.counts = {}
        self.odom = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self._keep("odom"), 50)
        self.create_subscription(JointState, "wheel_feedback", self._keep("wheel_feedback"), 50)
        self.create_subscription(JointState, "joint_states", self._keep("joint_states"), 50)
        self.create_subscription(Float32MultiArray, "wheel_commands", self._keep("wheel_commands"), 50)
        self.create_subscription(BatteryState, "battery_state", self._keep("battery"), 5)
        self.create_subscription(DiagnosticArray, "diagnostics", self._keep("diagnostics"), 5)
        self.create_subscription(Bool, "estop", self._keep("estop"), 5)
        self.create_subscription(Twist, "cmd_vel_mux", self._keep("cmd_vel_mux"), 5)

    def _keep(self, name):
        def cb(msg):
            self.latest[name] = (msg, time.monotonic())
            self.counts[name] = self.counts.get(name, 0) + 1
        return cb

    def count(self, name: str) -> int:
        return self.counts.get(name, 0)

    def age(self, name: float) -> float:
        return time.monotonic() - self.latest[name][1] if name in self.latest else 1e9

    def spin_for(self, seconds: float, cmd=None, rate: float = 20.0) -> None:
        """Spin for `seconds`, republishing `cmd` (vx, vy, wz) at `rate` Hz."""
        end = time.monotonic() + seconds
        next_pub = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if cmd is not None and time.monotonic() >= next_pub:
                t = Twist()
                t.linear.x, t.linear.y, t.angular.z = float(cmd[0]), float(cmd[1]), float(cmd[2])
                self.pub_cmd.publish(t)
                next_pub = time.monotonic() + 1.0 / rate

    def wait_for(self, name: str, timeout: float = 20.0, cond=None) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if name in self.latest and (cond is None or cond(self.latest[name][0])):
                return True
        return False

    def wheel_commands(self):
        return list(self.latest["wheel_commands"][0].data) if "wheel_commands" in self.latest else None

    def diag_value(self, key: str):
        if "diagnostics" not in self.latest:
            return None
        for st in self.latest["diagnostics"][0].status:
            for kv in st.values:
                if kv.key == key:
                    return kv.value
        return None

    @staticmethod
    def as_level(value) -> int:
        """diagnostic level as int: rclpy (Humble) exposes uint8 fields AND the
        class constants (DiagnosticStatus.ERROR ...) as one-byte bytes."""
        return value[0] if isinstance(value, bytes) else int(value)

    def bridge_diag_error(self, msg) -> bool:
        """True when the serial_bridge reports ERROR with the MCU offline."""
        for st in msg.status:
            if st.name == "omnicar_base/serial_bridge":
                kv = {k.key: k.value for k in st.values}
                return (self.as_level(st.level) == self.as_level(DiagnosticStatus.ERROR)
                        and kv.get("mcu_online") == "False")
        return False

    def call(self, srv_type, name: str, request):
        client = self.create_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=5.0):
            raise AssertionError("service %s not available" % name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.result()


class Checker:
    def __init__(self) -> None:
        self.failures = 0

    def check(self, cond: bool, what: str) -> None:
        print("  [%s] %s" % (" ok " if cond else "FAIL", what))
        if not cond:
            self.failures += 1

    def close(self, value: float, target: float, tol: float, what: str) -> None:
        self.check(abs(value - target) <= tol, "%s: %.4f (expected %.4f +/- %.4f)" % (what, value, target, tol))


def read_lines(proc, timeout: float = 0.0):
    """Non-blocking read of available stdout lines from a subprocess."""
    lines = []
    try:
        ready, _, _ = select.select([proc.stdout], [], [], timeout)
        if ready:
            lines.append(proc.stdout.readline())
    except (OSError, ValueError):
        pass
    return lines


def main(args=None) -> int:
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--soak", type=float, default=0.0, help="extra seconds of idle link soak at the end")
    a = cli.parse_args(args)

    checker = Checker()
    rclpy.init()
    h = Harness()
    fake = launch = None
    try:
        print("== starting fake_mcu and robot.launch.py")
        # Start the installed executables directly (not through "ros2 run", which does
        # not forward signals to its child) and each in its own process group.
        from ament_index_python.packages import get_package_prefix
        fake_cmd = os.path.join(get_package_prefix("omnicar_base"), "lib", "omnicar_base", "fake_mcu")
        fake = subprocess.Popen([fake_cmd, "--quiet"], start_new_session=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        port = None
        end = time.monotonic() + 15.0
        while time.monotonic() < end and port is None:
            line = fake.stdout.readline()
            if line.startswith("FAKE_MCU_PORT="):
                port = line.strip().split("=", 1)[1]
        assert port, "fake_mcu did not report its pty"
        print("   fake_mcu on %s (pid %d)" % (port, fake.pid))

        launch_log = os.environ.get("OMNICAR_E2E_LAUNCH_LOG")   # set to a file name to keep the launch output
        launch = subprocess.Popen(
            ["ros2", "launch", "omnicar_bringup", "robot.launch.py",
             "use_serial:=true", "use_lidar:=false", "port:=%s" % port],
            start_new_session=True,
            stdout=open(launch_log, "w") if launch_log else subprocess.DEVNULL, stderr=subprocess.STDOUT)

        print("== 1. link bring-up")
        got = h.wait_for("wheel_feedback", 30.0)
        checker.check(got, "wheel_feedback received")
        n0 = h.count("wheel_feedback")
        h.spin_for(2.0)
        rate = (h.count("wheel_feedback") - n0) / 2.0
        checker.check(95.0 <= rate <= 105.0, "wheel feedback rate %.1f Hz (expected ~100)" % rate)
        ok_diag = h.wait_for("diagnostics", 5.0)
        checker.check(ok_diag, "diagnostics received")
        checker.check(h.diag_value("mcu_online") == "True", "MCU online (STATUS frames arriving)")
        checker.check(h.diag_value("crc_errors") in ("0", None), "no CRC errors so far (%s)" % h.diag_value("crc_errors"))
        st_rate = h.diag_value("status_rate_hz")
        print("     status rate %s Hz, flags %s, vbat %s V" % (st_rate, h.diag_value("mcu_flags"), h.diag_value("vbat_v")))

        h.call(Trigger, "/base_controller/reset_odom", Trigger.Request())
        h.spin_for(0.3)

        print("== 2. forward 0.3 m/s for 2 s")
        h.spin_for(2.0, cmd=(0.3, 0.0, 0.0))
        h.spin_for(0.6, cmd=(0.0, 0.0, 0.0))
        o = h.latest["odom"][0]
        checker.close(o.pose.pose.position.x, 0.582, 0.03, "odom x")     # 0.3 * (2.0 - 0.06 s wheel lag)
        checker.close(o.pose.pose.position.y, 0.0, 0.01, "odom y")
        checker.close(yaw_of(o), 0.0, math.radians(0.5), "odom yaw")
        x_after_forward = o.pose.pose.position.x

        print("== 3. strafe left 0.2 m/s for 1.5 s")
        h.spin_for(1.5, cmd=(0.0, 0.2, 0.0))
        h.spin_for(0.6, cmd=(0.0, 0.0, 0.0))
        o = h.latest["odom"][0]
        checker.close(o.pose.pose.position.y, 0.288, 0.03, "odom y")
        checker.close(o.pose.pose.position.x, x_after_forward, 0.015, "odom x unchanged")

        print("== 4. turn 0.8 rad/s for 1.5 s (gyro fusion)")
        h.spin_for(1.5, cmd=(0.0, 0.0, 0.8))
        h.spin_for(0.6, cmd=(0.0, 0.0, 0.0))
        o = h.latest["odom"][0]
        checker.close(yaw_of(o), 1.152, math.radians(4.0), "odom yaw")

        print("== 5. cmd_vel timeout")
        h.spin_for(0.5, cmd=(0.3, 0.0, 0.0))
        moving = max(abs(v) for v in h.wheel_commands())
        checker.check(moving > 0.5, "wheel commands non-zero while driving (peak %.2f rad/s)" % moving)
        h.spin_for(1.0)                                   # publish nothing
        stopped = max(abs(v) for v in h.wheel_commands())
        checker.check(h.age("wheel_commands") < 0.2, "wheel_commands still published after the timeout")
        checker.check(stopped == 0.0, "wheel commands are zero %.1f s after cmd_vel stopped (peak %.3f)" % (1.0, stopped))

        print("== 6. e-stop")
        h.spin_for(0.5, cmd=(0.3, 0.0, 0.0))
        res = h.call(SetBool, "/base_controller/estop", SetBool.Request(data=True))
        checker.check(bool(res.success), "estop service accepted")
        h.spin_for(0.5, cmd=(0.3, 0.0, 0.0))
        checker.check(max(abs(v) for v in h.wheel_commands()) == 0.0, "wheel commands zero while e-stopped")
        checker.check(h.latest.get("estop", (None,))[0] is not None
                      and h.latest["estop"][0].data is True, "/estop latched true")
        res = h.call(SetBool, "/base_controller/estop", SetBool.Request(data=False))
        h.spin_for(0.5, cmd=(0.3, 0.0, 0.0))
        checker.check(max(abs(v) for v in h.wheel_commands()) > 0.0, "driving again after the e-stop release")
        h.spin_for(0.6, cmd=(0.0, 0.0, 0.0))

        print("== 7. TF and joint states")
        h.spin_for(0.3)
        try:
            h.tf.lookup_transform("odom", "base_footprint", rclpy.time.Time())
            checker.check(True, "TF odom -> base_footprint")
        except Exception as exc:  # noqa: BLE001
            checker.check(False, "TF odom -> base_footprint: %s" % exc)
        try:
            t = h.tf.lookup_transform("base_footprint", "livox_frame", rclpy.time.Time())
            checker.check(True, "TF base_footprint -> livox_frame (static_transform_publisher)")
            checker.check(t.transform.translation.z > 0.2,
                          "lidar frame sits above the floor (z = %.3f, robot.yaml says 0.22)" % t.transform.translation.z)
        except Exception as exc:  # noqa: BLE001
            checker.check(False, "TF base_footprint -> livox_frame: %s" % exc)
        js = h.latest.get("joint_states", (None,))[0]
        checker.check(js is not None and list(js.name) == ["wheel_1_joint", "wheel_2_joint",
                                                           "wheel_3_joint", "wheel_4_joint"],
                      "/joint_states carries the four wheel joints")
        wheels = h.latest.get("wheel_feedback", (None,))[0]
        checker.check(wheels is not None and len(wheels.position) == 4 and any(abs(v) > 1.0 for v in wheels.position),
                      "wheel positions advanced (ticks -> rad)")

        print("== 8. battery")
        bat = h.latest.get("battery", (None,))[0]
        checker.check(bat is not None and abs(bat.voltage - 23.95) < 0.5, "battery voltage %.2f V" % (bat.voltage if bat else -1))

        if a.soak > 0.0:
            print("== soak: %.0f s on a idle link" % a.soak)
            n0 = h.count("wheel_feedback")
            t0 = time.monotonic()
            h.spin_for(a.soak)
            dt = time.monotonic() - t0
            rate = (h.count("wheel_feedback") - n0) / dt
            checker.check(95.0 <= rate <= 105.0, "feedback rate %.1f Hz over %.0f s" % (rate, dt))
            checker.check(h.diag_value("crc_errors") in ("0", None), "no CRC errors after the soak")

        print("== 9. odometry vs simulator ground truth")
        h.spin_for(0.3)
        o = h.latest["odom"][0]
        fake.send_signal(signal.SIGINT)
        gt = None
        end = time.monotonic() + 5.0
        while time.monotonic() < end and gt is None:
            for line in read_lines(fake, 0.2):
                if line.startswith("POSE"):
                    _, gx, gy, gyaw = line.split()[:4]
                    gt = (float(gx), float(gy), float(gyaw))
        checker.check(gt is not None, "simulator reported its final pose")
        if gt:
            checker.close(o.pose.pose.position.x, gt[0], 0.05, "odom x vs simulator")
            checker.close(o.pose.pose.position.y, gt[1], 0.05, "odom y vs simulator")
            checker.close(yaw_of(o), gt[2], math.radians(3.0), "odom yaw vs simulator")

        print("== 10. link loss")
        gone = h.wait_for("diagnostics", 6.0, cond=h.bridge_diag_error)
        checker.check(gone, "diagnostics report ERROR / MCU offline after the link died")
        if not gone and "diagnostics" in h.latest:
            for st in h.latest["diagnostics"][0].status:
                kv = {k.key: k.value for k in st.values}
                print("       diag %s level=%s msg=%r mcu_online=%s connected=%s age=%.1fs" % (
                    st.name, h.as_level(st.level), st.message, kv.get("mcu_online"), kv.get("connected"),
                    h.age("diagnostics")))
        h.spin_for(0.3)
        checker.check(h.diag_value("crc_errors") in ("0", None),
                      "still no CRC errors over the whole run (%s)" % h.diag_value("crc_errors"))

    finally:
        for proc in (launch, fake):
            if proc is not None and proc.poll() is None:
                # the whole process group, so no child is left behind
                os.killpg(proc.pid, signal.SIGINT)
        for proc in (launch, fake):
            if proc is None:
                continue
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)
        h.destroy_node()
        rclpy.shutdown()

    print("\n%d check(s) failed" % checker.failures if checker.failures else "\nE2E: ALL CHECKS PASSED")
    return 1 if checker.failures else 0


def yaw_of(o: Odometry) -> float:
    q = o.pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


if __name__ == "__main__":
    sys.exit(main())
