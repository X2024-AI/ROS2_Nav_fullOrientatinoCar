#!/usr/bin/env python3
"""patrol: visit a list of waypoints in order (port of WarehouseRunner's
waypoint_patrol.py, with the waypoints in a file instead of hard-coded).

    ros2 run omnicar_bringup patrol                         # config/waypoints.yaml
    ros2 run omnicar_bringup patrol --file my_points.yaml --loops 3
    ros2 run omnicar_bringup patrol --record                 # record the current pose as a waypoint

Waypoint file (frame: map; yaw in degrees; a waypoint without yaw keeps the
heading of the previous waypoint, as in WarehouseRunner):

    frame: map
    waypoints:
      - [2.04, -0.99, 0]
      - [x: -1.43, y: -5.74, yaw: 90]
"""

import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

from omnicar_bringup.goto import send_goal


def load_waypoints(path: str):
    with open(os.path.expanduser(path)) as fh:
        data = yaml.safe_load(fh)
    frame = data.get("frame", "map")
    points = []
    for w in data.get("waypoints", []):
        if isinstance(w, dict):
            points.append((float(w["x"]), float(w["y"]), w.get("yaw")))
        else:
            points.append((float(w[0]), float(w[1]), w[2] if len(w) > 2 else None))
    return frame, points


def progress(text: str) -> None:
    """One updating line while a goal is running."""
    print("  " + text, end="\r", flush=True)


def record_waypoint(node: Node, path: str) -> int:
    """Append the current AMCL pose to the waypoint file."""
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    got = []

    def cb(m):
        got.append(m)

    sub = node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", cb, qos)
    t0 = time.monotonic()
    while not got and time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_subscription(sub)
    if not got:
        print("no /amcl_pose received (AMCL only publishes while moving); record skipped")
        return 1
    p = got[-1].pose.pose
    q = p.orientation
    yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
    path = os.path.expanduser(path)
    new = not os.path.isfile(path)
    with open(path, "a") as fh:
        if new:
            fh.write("frame: map\nwaypoints:\n")
        elif not os.path.getsize(path):
            fh.write("frame: map\nwaypoints:\n")
        fh.write("  - [%.3f, %.3f, %.1f]\n" % (p.position.x, p.position.y, yaw))
    print("recorded waypoint [%.3f, %.3f, %.1f] -> %s" % (p.position.x, p.position.y, yaw, path))
    return 0


def main(args=None) -> int:
    argv = list(sys.argv[1:] if args is None else args)
    rclpy.init(args=argv)
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--file", "-f", default="", help="waypoint yaml (default: config/waypoints.yaml)")
    cli.add_argument("--loops", type=int, default=1, help="how many times to run the list")
    cli.add_argument("--timeout", type=float, default=300.0, help="per-goal timeout [s]")
    cli.add_argument("--precise", action="store_true", help="use the 3 cm goal checker")
    cli.add_argument("--record", action="store_true", help="append the current pose to the file and exit")
    a = cli.parse_args(rclpy.utilities.remove_ros_args(argv))

    path = a.file
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = get_package_share_directory("omnicar_bringup") + "/config/waypoints.yaml"

    node = Node("patrol")
    if a.record:
        code = record_waypoint(node, path)
        rclpy.shutdown()
        return code
    if yaml is None:
        print("PyYAML is required")
        return 2

    frame, points = load_waypoints(path)
    if not points:
        print("no waypoints in %s" % path)
        return 2
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    bt = ""
    if a.precise:
        from ament_index_python.packages import get_package_share_directory
        bt = get_package_share_directory("omnicar_bringup") + "/config/bt/nav_bt_omni_mppi_precise.xml"

    reached = 0
    total = 0
    last_yaw = 0.0
    for loop in range(a.loops):
        for i, (x, y, yaw_deg) in enumerate(points):
            if yaw_deg is None:
                # keep the heading of the previous waypoint (WarehouseRunner rule)
                if i > 0:
                    px, py, _ = points[i - 1]
                    last_yaw = math.atan2(y - py, x - px)
            else:
                last_yaw = math.radians(yaw_deg)
            total += 1
            print("loop %d/%d  waypoint %d/%d: (%.2f, %.2f, %.0f deg)" %
                  (loop + 1, a.loops, i + 1, len(points), x, y, math.degrees(last_yaw)))
            ok, message = send_goal(node, client, x, y, last_yaw, frame, bt, a.timeout, log=progress)
            print("  %s %s" % ("OK  " if ok else "FAIL", message))
            reached += 1 if ok else 0
    print("patrol finished: %d/%d waypoints reached" % (reached, total))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if reached == total else 3


if __name__ == "__main__":
    raise SystemExit(main())
