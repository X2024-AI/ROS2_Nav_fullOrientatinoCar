#!/usr/bin/env python3
"""particle_relay: repack AMCL particles for RViz.

nav2 (Humble) publishes /particle_cloud as nav2_msgs/ParticleCloud (best
effort) and RViz2 has no display for that type. This node republishes it as
geometry_msgs/PoseArray on /particle_cloud_pa, which the RViz configs in
rviz/nav.rviz display. Started automatically by navigation.launch.py.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseArray
from nav2_msgs.msg import ParticleCloud


def main(args=None) -> int:
    rclpy.init(args=args)
    node = Node("particle_relay")
    pub = node.create_publisher(PoseArray, "/particle_cloud_pa", 10)

    def relay(msg: ParticleCloud) -> None:
        pa = PoseArray()
        pa.header = msg.header
        pa.poses = [p.pose for p in msg.particles]
        pub.publish(pa)

    node.create_subscription(ParticleCloud, "/particle_cloud", relay, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
