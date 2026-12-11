#!/usr/bin/env python3
"""seed_amcl: set the initial pose of AMCL from the command line.

Why not `ros2 topic pub --once /initialpose ...`: nav2_amcl subscribes with
BEST_EFFORT / VOLATILE QoS and one-shot CLI publishers pair too late or die
mid-discovery, so the message silently never lands (verified repeatedly on
WarehouseRunner). This node publishes at ~2 Hz for ~8 s, which does land.
RViz's "2D Pose Estimate" button works as well.

    ros2 run omnicar_bringup seed_amcl              # map origin (0, 0, 0)
    ros2 run omnicar_bringup seed_amcl 1.2 -0.5 90  # x [m], y [m], yaw [deg]
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped


def main(args=None) -> int:
    argv = list(sys.argv[1:] if args is None else args)
    rclpy.init(args=argv)
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("x", nargs="?", type=float, default=0.0)
    cli.add_argument("y", nargs="?", type=float, default=0.0)
    cli.add_argument("yaw", nargs="?", type=float, default=0.0, help="yaw in degrees (or radians with --rad)")
    cli.add_argument("--rad", action="store_true", help="interpret yaw as radians")
    cli.add_argument("--topic", default="/initialpose")
    a = cli.parse_args(rclpy.utilities.remove_ros_args(argv))
    yaw = a.yaw if a.rad else math.radians(a.yaw)

    node = Node("amcl_seeder")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    pub = node.create_publisher(PoseWithCovarianceStamped, a.topic, qos)
    time.sleep(2.0)                       # let discovery pair before the first publish

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x = a.x
    msg.pose.pose.position.y = a.y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
    msg.pose.covariance[35] = 0.03

    for _ in range(16):
        # Stamp a little in the past: AMCL looks the pose up in TF at the stamp
        # and the wheel odometry is always a few milliseconds behind "now".
        stamp = node.get_clock().now() - Duration(seconds=0.2)
        msg.header.stamp = stamp.to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.25)
        time.sleep(0.25)

    node.get_logger().info("seeded %s at (%.3f, %.3f, yaw %.1f deg)" % (a.topic, a.x, a.y, math.degrees(yaw)))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
