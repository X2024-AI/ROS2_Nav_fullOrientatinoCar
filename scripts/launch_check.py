#!/usr/bin/env python3
"""Full-stack check without the car: fake MCU with simulated lidar + real launch files.

    bash scripts/run_launch_check.sh

Phase 1  mapping.launch.py   parameters land; drive a 1 m lap by "teleop";
                             slam_toolbox builds a map with occupied cells;
                             save_map stores it.
Phase 2  navigation.launch.py on that map: every Nav2 node active, parameters
                             land (AMCL omni, costmap yaml block, footprint from
                             robot.yaml, MPPI under its Humble names, absolute
                             behaviour-tree path), the velocity chain
                             twist_mux -> velocity_smoother -> /cmd_vel works,
                             AMCL is seeded with seed_amcl, and a NavigateToPose
                             goal sent with goto is REACHED: ground truth and AMCL
                             pose end on the goal.

Why: a launch file that loads proves nothing. Nav2 ignores unknown parameter
names, a misspelled YAML node name leaves a node on its defaults and one wrong
BT plugin name stops bt_navigator from configuring (all three happened in
WarehouseRunner / during this port).
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

GOAL = (0.0, -1.6, 0.0)          # 1.6 m straight ahead of the start pose, free space in the room

qos_profile_sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)


class Checker:
    def __init__(self) -> None:
        self.failures = 0

    def check(self, cond: bool, what: str) -> None:
        print("  [%s] %s" % (" ok " if cond else "FAIL", what))
        if not cond:
            self.failures += 1


class Probe(Node):

    def __init__(self) -> None:
        super().__init__("launch_check")
        self.latest = {}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)   # kept on purpose

    def keep(self, name, qos=10):
        def cb(msg):
            self.latest[name] = (msg, time.monotonic())
        return cb

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, name: str, timeout: float, cond=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if name in self.latest and (cond is None or cond(self.latest[name][0])):
                return self.latest[name][0]
        return None

    def tf_ok(self, parent: str, child: str, expect_z: float = None, timeout: float = 10.0) -> bool:
        """True when the pose of `child` in `parent` is available (z = expect_z if given).
        lookup_transform(parent, child) = child expressed in parent."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.2)
            if self.tf.can_transform(parent, child, Time()):
                if expect_z is None:
                    return True
                z = self.tf.lookup_transform(parent, child, Time()).transform.translation.z
                return abs(z - expect_z) < 1e-3
        return False

    def param(self, node_name: str, name: str, quiet: bool = False):
        """Value of a parameter of another node (None if not available)."""
        client = self.create_client(GetParameters, "%s/get_parameters" % node_name)
        if not client.wait_for_service(timeout_sec=5.0):
            if not quiet:
                print("       (parameter service of %s not available)" % node_name)
            return None
        req = GetParameters.Request()
        req.names = [name]
        future = client.call_async(req)
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.destroy_client(client)
        if not future.done() or future.result() is None or not future.result().values:
            return None
        v = future.result().values[0]
        return {
            ParameterType.PARAMETER_BOOL: v.bool_value,
            ParameterType.PARAMETER_INTEGER: v.integer_value,
            ParameterType.PARAMETER_DOUBLE: v.double_value,
            ParameterType.PARAMETER_STRING: v.string_value,
            ParameterType.PARAMETER_DOUBLE_ARRAY: list(v.double_array_value),
            ParameterType.PARAMETER_STRING_ARRAY: list(v.string_array_value),
        }.get(v.type, v)

    def lifecycle_state(self, node_name: str, timeout: float = 45.0) -> str:
        client = self.create_client(GetState, "%s/get_state" % node_name)
        end = time.monotonic() + timeout
        state = "not active"
        while time.monotonic() < end:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
                if future.done() and future.result() is not None:
                    st = future.result().current_state
                    if st.id == State.PRIMARY_STATE_ACTIVE:
                        state = "active"
                        break
                    state = "state %d (%s)" % (st.id, st.label)
            time.sleep(0.2)
        self.destroy_client(client)
        return state


def start_fake(fake_scan: bool) -> subprocess.Popen:
    exe = os.path.join(get_package_prefix("omnicar_base"), "lib", "omnicar_base", "fake_mcu")
    fake = subprocess.Popen([exe, "--quiet"] + (["--fake-scan"] if fake_scan else []),
                            start_new_session=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, bufsize=1)
    fake.port = None          # type: ignore[attr-defined]
    end = time.monotonic() + 15.0
    while time.monotonic() < end:
        line = fake.stdout.readline()
        if not line:
            break
        if line.startswith("FAKE_MCU_PORT="):
            fake.port = line.strip().split("=", 1)[1]          # type: ignore[attr-defined]
        if line.startswith("FAKE_MCU_SCAN="):
            break
    if getattr(fake, "port", None) is None:
        fake.kill()
        raise RuntimeError("fake_mcu did not start")
    print("   fake_mcu on %s%s" % (fake.port, " with simulated lidar" if fake_scan else ""))
    return fake


def stop(proc: subprocess.Popen) -> None:
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=5)


def launch(name: str, fake: subprocess.Popen, extra=()) -> subprocess.Popen:
    args = ["ros2", "launch", "omnicar_bringup", name,
            "use_serial:=true", "use_lidar:=false", "rviz:=false", "teleop:=false", "port:=%s" % fake.port]
    return subprocess.Popen(args + list(extra), start_new_session=True, stdout=subprocess.DEVNULL,
                            stderr=subprocess.STDOUT)


def teleop(p: Probe, twist: tuple, seconds: float) -> None:
    """Drive through the teleop input of twist_mux (what keyboard teleop uses)."""
    pub = p.create_publisher(Twist, "cmd_vel_teleop", 10)
    end = time.monotonic() + seconds
    nxt = 0.0
    while time.monotonic() < end:
        rclpy.spin_once(p, timeout_sec=0.01)
        if time.monotonic() >= nxt:
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = twist
            pub.publish(t)
            nxt = time.monotonic() + 0.05
    t = Twist()
    for _ in range(6):                       # release: teleop back to zero, then silence
        pub.publish(t)
        p.spin(0.05)
    p.destroy_publisher(pub)


def yaw_of(pose) -> float:
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


_GT_SUB = {}
_AMCL_SUB = {}


def ground_truth(p: Probe, timeout: float = 5.0):
    """Latest ground-truth pose (x, y, yaw); the subscription is created once."""
    if "sub" not in _GT_SUB:
        _GT_SUB["sub"] = p.create_subscription(Odometry, "/fake/ground_truth", p.keep("gt"), 10)
    p.latest.pop("gt", None)
    msg = p.wait("gt", timeout)
    return (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(msg.pose.pose)) if msg else None


def amcl_pose(p: Probe, timeout: float = 5.0):
    if "sub" not in _AMCL_SUB:
        _AMCL_SUB["sub"] = p.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", p.keep("amcl"), 10)
    msg = p.wait("amcl", timeout)
    return (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(msg.pose.pose)) if msg else None


# ------------------------------------------------------------------ phase 1
def check_common(p: Probe, c: Checker) -> None:
    c.check(p.tf_ok("base_footprint", "livox_frame", expect_z=0.22),
            "static TF base_footprint -> livox_frame from robot.yaml (z = 0.22)")
    c.check(abs(float(p.param("/base_controller", "wheel_radius") or 0) - 0.05) < 1e-9, "base_controller: wheel_radius from robot.yaml")
    layout = p.param("/base_controller", "wheel_layout")
    c.check(isinstance(layout, list) and len(layout) == 12 and layout[0] == 0.20 and layout[2] == -45.0,
            "base_controller: wheel_layout (flat) from robot.yaml")
    c.check(p.param("/base_controller", "max_vy") == 0.5, "base_controller: holonomic (max_vy = 0.5)")
    c.check(p.param("/base_controller", "odom_frame_id") == "odom" and p.param("/base_controller", "base_frame_id") == "base_footprint",
            "base_controller: frames odom / base_footprint")
    c.check(p.param("/serial_bridge", "port") is not None, "serial_bridge: running")


def phase_mapping(p: Probe, c: Checker, fake: subprocess.Popen, map_stem: str) -> str:
    print("== phase 1: mapping.launch.py")
    p.create_subscription(LaserScan, "/scan", p.keep("scan"), qos_profile_sensor)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    p.create_subscription(OccupancyGrid, "/map", p.keep("map"), map_qos)

    proc = launch("mapping.launch.py", fake)
    try:
        p.spin(6.0)
        check_common(p, c)
        c.check(p.param("/slam_toolbox", "scan_topic") == "/scan", "slam_toolbox: scan_topic /scan")
        c.check(p.param("/slam_toolbox", "base_frame") == "base_footprint", "slam_toolbox: base_frame base_footprint")
        c.check(p.param("/slam_toolbox", "use_sim_time") is False, "slam_toolbox: use_sim_time false")
        # slam_toolbox (Humble) is a plain node, not a lifecycle node: it is "on" as
        # soon as it advertises /map and /tf.
        p.spin(1.0)
        c.check("slam_toolbox" in [n.lstrip("/") for n, _ in p.get_node_names_and_namespaces()],
                "slam_toolbox node present")
        c.check(p.count_publishers("/map") >= 1 and p.count_publishers("/tf") >= 2,
                "slam_toolbox advertises /map and /tf (map publishers %d, tf %d)"
                % (p.count_publishers("/map"), p.count_publishers("/tf")))
        mux = p.param("/twist_mux", "topics.navigation.topic")
        c.check(mux == "cmd_vel_nav", "twist_mux loaded config/twist_mux.yaml (topics.navigation.topic)")
        scan = p.wait("scan", 10.0)
        c.check(scan is not None and len(scan.ranges) == 360,
                "simulated /scan arriving (360 rays, frame %s)" % (scan.header.frame_id if scan else "-"))

        # drive a 1 m square: teleop is the input keyboard teleop uses
        teleop(p, (0.25, 0.0, 0.0), 4.6)
        teleop(p, (0.0, 0.25, 0.0), 4.6)
        teleop(p, (-0.25, 0.0, 0.0), 4.6)
        teleop(p, (0.0, -0.25, 0.0), 4.6)
        p.spin(3.0)
        gt = ground_truth(p)
        c.check(gt is not None, "ground truth available")
        if gt:
            c.check(abs(gt[0]) < 0.08 and abs(gt[1]) < 0.08 and abs(gt[2]) < 0.05,
                    "lap closed: car back at the start (%.3f, %.3f, %.1f deg)" % (gt[0], gt[1], math.degrees(gt[2])))
        grid = p.latest.get("map", (None,))[0]
        if grid is not None:
            data = np.array(grid.data)
            occupied = int((data > 50).sum())
            free = int((data == 0).sum())
            c.check(occupied > 300 and free > 2000,
                    "slam_toolbox built a map (%dx%d, %d occupied / %d free cells)"
                    % (grid.info.width, grid.info.height, occupied, free))
            c.check(abs(grid.info.resolution - 0.05) < 1e-6, "map resolution 0.05 from slam_params.yaml")
        else:
            c.check(False, "slam_toolbox built a map (no /map received)")

        out = subprocess.run(["ros2", "run", "omnicar_bringup", "save_map", "-o", map_stem],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=60)
        print("     save_map: " + out.stdout.strip().replace("\n", "\n               "))
        c.check(out.returncode == 0 and os.path.isfile(map_stem + ".yaml") and os.path.isfile(map_stem + ".pgm"),
                "save_map wrote %s.{yaml,pgm}" % os.path.basename(map_stem))
    finally:
        stop(proc)
        p.spin(1.5)
    return map_stem + ".yaml"


# ------------------------------------------------------------------ phase 2
def phase_navigation(p: Probe, c: Checker, fake: subprocess.Popen, map_file: str) -> None:
    print("== phase 2: navigation.launch.py on the map built in phase 1")
    p.create_subscription(Float32MultiArray, "/wheel_commands", p.keep("wheels"), 20)
    proc = launch("navigation.launch.py", fake, ["map:=%s" % map_file])
    try:
        p.spin(5.0)
        check_common(p, c)
        for node in ("/map_server", "/amcl", "/controller_server", "/planner_server", "/behavior_server",
                     "/bt_navigator", "/waypoint_follower", "/velocity_smoother", "/smoother_server"):
            c.check(p.lifecycle_state(node, 45) == "active", "%s active" % node)

        c.check(p.param("/amcl", "robot_model_type") == "nav2_amcl::OmniMotionModel", "amcl: omni motion model")
        c.check(p.param("/amcl", "scan_topic") == "scan" and p.param("/amcl", "base_frame_id") == "base_footprint",
                "amcl: scan topic and base frame")
        c.check(p.param("/amcl", "use_sim_time") is False, "amcl: use_sim_time false")
        c.check(p.param("/local_costmap/local_costmap", "resolution") == 0.05,
                "local_costmap: yaml block really applied (resolution 0.05)")
        c.check(p.param("/local_costmap/local_costmap", "use_sim_time") is False, "local_costmap: use_sim_time false")
        c.check(p.param("/local_costmap/local_costmap", "robot_base_frame") == "base_footprint", "local_costmap: base frame")
        c.check(p.param("/global_costmap/global_costmap", "use_sim_time") is False, "global_costmap: use_sim_time false")
        fp = p.param("/local_costmap/local_costmap", "footprint")
        c.check(isinstance(fp, str) and fp.startswith("[[0.21, 0.19]"), "costmap footprint from robot.yaml (%s)" % fp)
        c.check(p.param("/global_costmap/global_costmap", "footprint") == fp, "global costmap footprint identical")
        c.check(p.param("/controller_server", "FollowPathMPPI.vy_max") == 0.5, "MPPI: vy_max 0.5 (strafing enabled)")
        c.check(p.param("/controller_server", "FollowPathMPPI.motion_model") == "Omni", "MPPI: motion_model Omni")
        c.check(p.param("/controller_server", "FollowPathMPPI.PathAlignCritic.cost_weight") == 10.0,
                "MPPI: PathAlignCritic.cost_weight 10.0 (the Humble name)")
        c.check(p.param("/controller_server", "FollowPathMPPI.PathAlignCritic.cost_gain", quiet=True) is None,
                "MPPI: no ignored cost_gain key")
        vs = p.param("/velocity_smoother", "max_velocity")
        c.check(isinstance(vs, list) and len(vs) == 3 and vs[0] == 0.8 and vs[1] == 0.5 and vs[2] == 1.5,
                "velocity_smoother: max_velocity [0.8, 0.5, 1.5] (got %r)" % (vs,))
        share = get_package_share_directory("omnicar_bringup")
        c.check(p.param("/bt_navigator", "default_nav_to_pose_bt_xml") ==
                os.path.join(share, "config", "bt", "nav_bt_omni_mppi.xml"),
                "bt_navigator: behaviour tree path (absolute)")
        c.check(p.param("/bt_navigator", "robot_base_frame") == "base_footprint", "bt_navigator: base frame")
        c.check(str(p.param("/map_server", "yaml_filename")).endswith(os.path.basename(map_file)),
                "map_server: yaml_filename is the requested map")

        # velocity chain by hand: a teleop twist must come out of the smoother on /cmd_vel
        peak = {"cmd": 0.0, "wheel": 0.0}
        sub_cmd = p.create_subscription(Twist, "cmd_vel", lambda m: peak.__setitem__("cmd", max(peak["cmd"], abs(m.linear.x))), 10)
        sub_wh = p.create_subscription(Float32MultiArray, "/wheel_commands",
                                       lambda m: peak.__setitem__("wheel", max(peak["wheel"], max(abs(w) for w in m.data))), 20)
        teleop(p, (0.2, 0.0, 0.0), 2.0)
        p.destroy_subscription(sub_cmd)
        p.destroy_subscription(sub_wh)
        c.check(peak["cmd"] > 0.05, "teleop twist reaches /cmd_vel through twist_mux + velocity_smoother (peak x=%.3f)" % peak["cmd"])
        c.check(peak["wheel"] > 0.3, "and becomes wheel commands (peak %.2f rad/s)" % peak["wheel"])
        p.spin(1.5)                                     # let teleop time out in the mux

        # localize + navigate
        gt = ground_truth(p)
        c.check(gt is not None, "ground truth available")
        # /amcl_pose is only published on filter updates: subscribe before seeding
        _AMCL_SUB["sub"] = p.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", p.keep("amcl"), 10)
        p.latest.pop("amcl", None)
        rclpy.spin_once(p, timeout_sec=0.1)
        seed = subprocess.run(["ros2", "run", "omnicar_bringup", "seed_amcl",
                               "%.3f" % gt[0], "%.3f" % gt[1], "%.1f" % math.degrees(gt[2])],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
        c.check(seed.returncode == 0,
                "seed_amcl ran (initial pose %.2f, %.2f, %.0f deg)" % (gt[0], gt[1], math.degrees(gt[2])))
        pose = amcl_pose(p, 10.0)
        c.check(pose is not None and math.hypot(pose[0] - gt[0], pose[1] - gt[1]) < 0.30,
                "AMCL pose agrees with ground truth after seeding (%s; truth %.2f, %.2f)"
                % (("%.2f, %.2f" % pose[:2]) if pose else "none", gt[0], gt[1]))

        t0 = time.monotonic()
        goto = subprocess.Popen(["ros2", "run", "omnicar_bringup", "goto",
                                 "%.3f" % GOAL[0], "%.3f" % GOAL[1], "%.1f" % math.degrees(GOAL[2]), "--timeout", "150"],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        last_sample = 0.0
        while goto.poll() is None:
            p.spin(0.25)
            if time.monotonic() - last_sample > 1.0 and goto.poll() is None:
                last_sample = time.monotonic()
                g = p.latest.get("gt", (None,))[0]
                a = p.latest.get("amcl", (None,))[0]
                if g is not None and a is not None:
                    print("     t=%4.1fs truth (%6.2f, %6.2f)  amcl (%6.2f, %6.2f)  |diff| %.3f  amcl_age %.2fs"
                          % (time.monotonic() - t0, g.pose.pose.position.x, g.pose.pose.position.y,
                             a.pose.pose.position.x, a.pose.pose.position.y,
                             math.hypot(a.pose.pose.position.x - g.pose.pose.position.x,
                                        a.pose.pose.position.y - g.pose.pose.position.y),
                             time.monotonic() - p.latest["amcl"][1]), flush=True)
        out = goto.communicate()[0]
        elapsed = time.monotonic() - t0
        goto.returncode = goto.returncode or 0
        print("     goto: " + out.strip().replace("\n", "\n           "))
        c.check(goto.returncode == 0, "goto reached the goal (%.1f, %.1f) in %.1f s" % (GOAL[0], GOAL[1], elapsed))
        gt_end = ground_truth(p)
        pose_end = amcl_pose(p)
        if gt_end:
            err = math.hypot(gt_end[0] - GOAL[0], gt_end[1] - GOAL[1])
            print("     final: truth (%.3f, %.3f, %.1f deg)  amcl %s" % (gt_end[0], gt_end[1], math.degrees(gt_end[2]),
                  ("(%.3f, %.3f, %.1f deg)" % (pose_end[0], pose_end[1], math.degrees(pose_end[2]))) if pose_end else "none"))
            # xy_goal_tolerance is 0.10 m in the localized frame; add localization
            # and deceleration scatter (measured 0.06 .. 0.21 m run to run).
            c.check(err < 0.25, "true final pose on the goal: error %.3f m, yaw %.1f deg" % (err, math.degrees(gt_end[2])))
        else:
            c.check(False, "true final pose available")
        if pose_end and gt_end:
            e = math.hypot(pose_end[0] - gt_end[0], pose_end[1] - gt_end[1])
            c.check(e < 0.25, "AMCL still tracks the truth at the goal (error %.3f m)" % e)
    finally:
        stop(proc)


def main(args=None) -> int:
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--map-dir", default="/tmp/omnicar_launch_check", help="where the test map is written")
    a = cli.parse_args(args)

    rclpy.init()
    p = Probe()
    c = Checker()
    fake = None
    try:
        os.makedirs(a.map_dir, exist_ok=True)
        fake = start_fake(fake_scan=True)
        map_file = phase_mapping(p, c, fake, os.path.join(a.map_dir, "room"))
        phase_navigation(p, c, fake, map_file)
    finally:
        if fake is not None:
            stop(fake)
        p.destroy_node()
        rclpy.shutdown()

    print("\n%d check(s) failed" % c.failures if c.failures else "\nLAUNCH CHECK: ALL CHECKS PASSED")
    print("test map kept in %s (room.yaml / room.pgm)" % a.map_dir)
    return 1 if c.failures else 0


if __name__ == "__main__":
    sys.exit(main())
