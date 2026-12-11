#!/usr/bin/env python3
"""Fake base controller: emulates the STM32 firmware over a pseudo-terminal.

Lets the whole ROS 2 side run without the car::

    ros2 run omnicar_base fake_mcu            # prints the pty path, e.g. /dev/pts/7
    ros2 run omnicar_base serial_bridge --ros-args -p port:=/dev/pts/7

It behaves like ``firmware/omnicar_f4`` seen from the USB cable: it parses CMD
frames, applies a first-order lag to the wheel speeds, integrates the same
kinematics a real robot would, and sends STATUS frames at 100 Hz with rotor
rpm, rotor ticks, gyro z (from the simulated yaw rate) and battery voltage.

Options such as ``--slip-yaw 0.7`` (wheels under-report yaw, like a real omni
base), ``--gyro-bias-dps 0.3`` and ``--noise 0.2`` reproduce the imperfections
that the gyro fusion on the ROS side exists for.

``--fake-scan`` adds a simulated 2D lidar: the car drives inside a simple room
(see RoomWorld) and a ``sensor_msgs/LaserScan`` is ray-cast from the car's true
pose at 10 Hz on /scan (frame ``livox_frame``), plus the ground-truth pose as
``nav_msgs/Odometry`` on /fake/ground_truth (frame ``fake_world``). With it the
complete stack can be run without hardware::

    fake_mcu --fake-scan                       # car + lidar
    ros2 launch omnicar_bringup mapping.launch.py use_lidar:=false port:=<pty>
    ... save_map, then navigation.launch.py on the saved map
"""

import argparse
import math
import os
import pty
import signal
import sys
import time
import tty

import numpy as np

from omnicar_base import protocol as proto
from omnicar_base.kinematics import ROTOR_TICKS_PER_REV, OmniKinematics, integrate_pose, rpm_to_rad_s

DEFAULT_WHEEL_POSES = [[0.20, 0.18, -45.0], [0.20, -0.18, -135.0], [-0.20, -0.18, 135.0], [-0.20, 0.18, 45.0]]


class RoomWorld:
    """A simple static world for the simulated lidar: an 8 x 6 m room with three
    boxes. Everything is axis-aligned, given as (x0, y0, x1, y1). The map built
    from this world by slam_toolbox is what navigation.launch.py localizes on."""

    BOXES = [
        (-4.0, -3.0, 4.0, 3.0),        # outer walls (the car drives inside)
        (-1.2, 0.6, -0.2, 1.6),        # box A
        (1.4, -1.8, 2.6, -0.8),        # box B
        (-2.6, -2.2, -1.6, -1.4),      # box C
        (0.8, 1.6, 2.0, 2.2),          # box D
    ]
    SCAN_RAYS = 360
    RANGE_MIN = 0.15
    RANGE_MAX = 12.0
    NOISE_STD = 0.01                  # range noise [m]

    def __init__(self) -> None:
        segments = []
        for x0, y0, x1, y1 in self.BOXES:
            segments += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
        self.segments = segments
        self.angles = np.linspace(-np.pi, np.pi, self.SCAN_RAYS, endpoint=False)

    def ranges(self, x: float, y: float, yaw: float, rng) -> np.ndarray:
        """LaserScan ranges [m] of a sensor at (x, y, yaw) (angles relative to yaw)."""
        ang = self.angles + yaw
        dx, dy = np.cos(ang), np.sin(ang)
        best = np.full(ang.shape, self.RANGE_MAX)
        for ax, ay, bx, by in self.segments:
            ex, ey = bx - ax, by - ay
            with np.errstate(divide="ignore", invalid="ignore"):
                denom = dx * ey - dy * ex
                t = ((ax - x) * ey - (ay - y) * ex) / denom        # along the ray
                u = ((ax - x) * dy - (ay - y) * dx) / denom        # along the segment
            hit = (np.abs(denom) > 1e-12) & (t > 0.0) & (u >= 0.0) & (u <= 1.0) & (t < best)
            best = np.where(hit, t, best)
        if self.NOISE_STD > 0.0 and rng is not None:
            best = best + rng.normal(0.0, self.NOISE_STD, best.shape)
        return np.clip(best, self.RANGE_MIN, self.RANGE_MAX)


class FakeMcu:
    def __init__(self, wheel_radius=0.05, wheel_poses=None, lag_tau=0.06, rpm_limit=proto.ROTOR_RPM_LIMIT,
                 cmd_timeout=0.30, vbat_mv=23950, slip_yaw=1.0, gyro_bias_dps=0.0, noise=0.0,
                 seed=1234, fake_scan=False, scan_frame="livox_frame"):
        self.kin = OmniKinematics(wheel_radius, wheel_poses or DEFAULT_WHEEL_POSES)
        self.world = RoomWorld() if fake_scan else None
        self.scan_frame = scan_frame
        self.rng = np.random.default_rng(seed)
        self.ros = None            # set by start_fake_scan()
        self.lag_tau = lag_tau
        self.parser = proto.Parser(rpm_limit=rpm_limit)
        self.cmd_timeout = cmd_timeout
        self.vbat_mv = vbat_mv
        self.slip_yaw = slip_yaw
        self.gyro_bias_dps = gyro_bias_dps
        self.noise = noise
        self.lcg = seed & 0xFFFFFFFF

        self.master_fd = None
        self.slave_fd = None
        self.port = None

        self.cmd = proto.Command()
        self.cmd_time = None
        self.ever_had_cmd = False
        self.wheel_rpm = [0.0] * 4          # rotor rpm
        self.ticks_f = [0.0] * 4            # fractional rotor ticks
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.wz = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.scan_count = 0
        self.seq = 0
        self.mcu_ms = 0
        self.flags = proto.ST_USB_CONFIG
        self.rx_bytes = 0

    # ------------------------------------------------------------------ pty
    def open(self, port: str = None) -> str:
        """Create a raw pty pair (or open a given device); returns the device name."""
        if port is None:
            self.master_fd, self.slave_fd = pty.openpty()
            # Raw mode: the line discipline must not rewrite 0x0A/0x0D, swallow
            # 0x00 or turn 0x03 into SIGQUIT.
            tty.setraw(self.slave_fd)
            tty.setraw(self.master_fd)
            self.port = os.ttyname(self.slave_fd)
        else:
            self.master_fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            self.port = port
        os.set_blocking(self.master_fd, False)
        return self.port

    def close(self) -> None:
        for fd in (self.master_fd, self.slave_fd):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self.master_fd = self.slave_fd = None

    # -------------------------------------------------------------- physics
    def _rand(self) -> float:
        self.lcg = (1103515245 * self.lcg + 12345) & 0xFFFFFFFF
        return (self.lcg >> 8) / float(1 << 24) - 0.5       # ~U(-0.5, 0.5)

    def read_commands(self, now: float) -> None:
        try:
            data = os.read(self.master_fd, 4096)
        except (BlockingIOError, OSError):
            return
        self.rx_bytes += len(data)
        for cmd in self.parser.feed(data):
            self.cmd = cmd
            self.cmd_time = now
            self.ever_had_cmd = True

    def step(self, dt: float, now: float) -> None:
        """Advance the simulation by dt seconds."""
        self.read_commands(now)

        valid = (self.cmd_time is not None and (now - self.cmd_time) < self.cmd_timeout
                 and self.cmd.enable)
        target = [float(v) if valid else 0.0 for v in self.cmd.rpm]

        # First-order lag of every wheel towards its target (motor + mechanics).
        alpha = min(1.0, dt / self.lag_tau) if self.lag_tau > 0.0 else 1.0
        for i in range(4):
            self.wheel_rpm[i] += (target[i] - self.wheel_rpm[i]) * alpha
            self.ticks_f[i] += self.wheel_rpm[i] / 60.0 * ROTOR_TICKS_PER_REV * dt

        vx, vy, wz = self.kin.wheels_to_body(rpm_to_rad_s(self.wheel_rpm))
        self.x, self.y, self.yaw = integrate_pose(self.x, self.y, self.yaw, vx, vy, wz, dt)
        self.wz = wz
        self.vx = vx
        self.vy = vy

        silent = self.cmd_time is not None and (now - self.cmd_time) >= self.cmd_timeout
        self.flags = (proto.ST_USB_CONFIG
                      | (proto.ST_MOTORS_ENABLED if valid else 0)
                      | (proto.ST_CMD_TIMEOUT if silent else 0))
        self.mcu_ms = int(now * 1000.0) & 0xFFFFFFFF

    def build_status(self) -> proto.Status:
        """STATUS frame like the firmware sends it (gyro = simulated yaw rate)."""
        gyro_dps = math.degrees(self.wz * self.slip_yaw) + self.gyro_bias_dps
        if self.noise > 0.0:
            gyro_dps += self.noise * self._rand() * 2.0
        gyro_raw = max(-32768, min(32767, int(round(gyro_dps * proto.GYRO_LSB_PER_DPS))))
        load = sum(abs(v) for v in self.wheel_rpm) / 4.0
        return proto.Status(
            seq=self.seq, flags=self.flags,
            rpm=[int(round(v)) for v in self.wheel_rpm],
            ticks=[int(math.floor(t)) for t in self.ticks_f],
            gyro=[0, 0, gyro_raw],
            vbat_mv=int(self.vbat_mv - 0.6 * load),            # voltage sag with load
            temp=[31, 32, 31, 33],
            last_cmd_seq=self.cmd.seq if self.ever_had_cmd else proto.CMD_SEQ_NONE,
            mcu_ms=self.mcu_ms)

    def send_status(self, frame: bytes) -> None:
        try:
            os.write(self.master_fd, frame)
        except OSError:
            pass                       # nobody has the port open yet

    # ------------------------------------------------------- simulated lidar
    def start_fake_scan(self) -> None:
        """Publish the ray-cast /scan and the ground-truth pose (needs --fake-scan)."""
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import Quaternion
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan

        rclpy.init()
        node = Node("fake_lidar")
        self.ros = {
            "rclpy": rclpy,
            "node": node,
            "scan_pub": node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data),
            "gt_pub": node.create_publisher(Odometry, "/fake/ground_truth", 10),
            "LaserScan": LaserScan,
            "Odometry": Odometry,
            "Quaternion": Quaternion,
        }

    def publish_fake_scan(self) -> None:
        """One 360 degree scan (10 Hz) and the ground-truth pose."""
        ros = self.ros
        if ros is None or self.world is None:
            return
        node = ros["node"]
        rclpy = ros["rclpy"]
        stamp = node.get_clock().now().to_msg()

        scan = ros["LaserScan"]()
        scan.header.stamp = stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = float(self.world.angles[0])
        scan.angle_max = float(self.world.angles[-1] + (self.world.angles[1] - self.world.angles[0]))
        scan.angle_increment = float(self.world.angles[1] - self.world.angles[0])
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.world.RANGE_MIN
        scan.range_max = self.world.RANGE_MAX
        scan.ranges = [float(v) for v in self.world.ranges(self.x, self.y, self.yaw, self.rng)]
        ros["scan_pub"].publish(scan)

        gt = ros["Odometry"]()
        gt.header.stamp = stamp
        gt.header.frame_id = "fake_world"
        gt.child_frame_id = "base_footprint"
        gt.pose.pose.position.x = self.x
        gt.pose.pose.position.y = self.y
        gt.pose.pose.orientation = ros["Quaternion"](z=float(np.sin(self.yaw / 2.0)), w=float(np.cos(self.yaw / 2.0)))
        gt.twist.twist.linear.x, gt.twist.twist.linear.y, gt.twist.twist.angular.z = self.vx, self.vy, self.wz
        ros["gt_pub"].publish(gt)
        # keep this node's DDS events (timers/graph) serviced
        rclpy.spin_once(node, timeout_sec=0.0)


def main(args=None) -> int:
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--port", default=None, help="existing pty/serial device instead of creating one")
    cli.add_argument("--rate", type=float, default=100.0, help="STATUS frame rate [Hz]")
    cli.add_argument("--wheel-radius", type=float, default=0.05)
    cli.add_argument("--lag-tau", type=float, default=0.06, help="wheel first-order lag [s]")
    cli.add_argument("--slip-yaw", type=float, default=1.0,
                     help="fraction of the true yaw rate the gyro reports (1.0 = ideal)")
    cli.add_argument("--gyro-bias-dps", type=float, default=0.0, help="constant gyro bias [deg/s]")
    cli.add_argument("--noise", type=float, default=0.0, help="gyro white noise amplitude [deg/s]")
    cli.add_argument("--battery", type=float, default=23.95, help="battery voltage [V]")
    cli.add_argument("--duration", type=float, default=0.0, help="exit after this many seconds (0 = run until Ctrl-C)")
    cli.add_argument("--quiet", action="store_true", help="do not print the pose once per second")
    cli.add_argument("--fake-scan", action="store_true",
                     help="also publish a ray-cast /scan (10 Hz) and /fake/ground_truth from a simulated room")
    cli.add_argument("--scan-frame", default="livox_frame", help="frame_id of the simulated scan")
    a = cli.parse_args(args)

    mcu = FakeMcu(wheel_radius=a.wheel_radius, lag_tau=a.lag_tau, vbat_mv=int(a.battery * 1000.0),
                  slip_yaw=a.slip_yaw, gyro_bias_dps=a.gyro_bias_dps, noise=a.noise,
                  fake_scan=a.fake_scan, scan_frame=a.scan_frame)
    port = mcu.open(a.port)
    print("FAKE_MCU_PORT=%s" % port, flush=True)
    if a.fake_scan:
        mcu.start_fake_scan()
        print("FAKE_MCU_SCAN=/scan world=room", flush=True)

    running = {"ok": True}

    def _stop(signum, frame):
        running["ok"] = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    period = 1.0 / a.rate
    t0 = time.monotonic()
    next_t = t0
    last_print = t0
    while running["ok"]:
        now = time.monotonic() - t0
        if a.duration > 0.0 and now >= a.duration:
            break
        mcu.seq = (mcu.seq + 1) & 0xFF
        mcu.step(period, now)
        mcu.send_status(proto.pack_status(mcu.build_status()))
        mcu.scan_count += 1
        if a.fake_scan and mcu.scan_count % max(1, int(round(a.rate / 10.0))) == 0:
            mcu.publish_fake_scan()
        next_t += period
        pause = next_t - time.monotonic()
        if pause > 0.0:
            time.sleep(pause)
        else:
            next_t = time.monotonic()          # fell behind: do not accumulate a debt
        if not a.quiet and (time.monotonic() - last_print) > 1.0:
            last_print = time.monotonic()
            print("POSE %.4f %.4f %.4f  rpm=%s" % (mcu.x, mcu.y, mcu.yaw, [round(v) for v in mcu.wheel_rpm]),
                  flush=True)
    print("POSE %.4f %.4f %.4f" % (mcu.x, mcu.y, mcu.yaw), flush=True)
    mcu.close()
    if mcu.ros is not None:
        mcu.ros["node"].destroy_node()
        mcu.ros["rclpy"].shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
