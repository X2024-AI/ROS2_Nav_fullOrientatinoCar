#!/usr/bin/env python3
"""odom_check: print distance travelled and yaw change from /odom.

A calibration aid: drive the robot a known distance or spin it a known number
of turns, then compare with what is printed here (press Enter to reset).

    ros2 run omnicar_base odom_check -- --topic /odom
"""

import argparse
import math
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomCheck(Node):

    def __init__(self, topic: str) -> None:
        super().__init__("odom_check")
        self.sub = self.create_subscription(Odometry, topic, self._on_odom, 20)
        self.ref = None
        self.path = 0.0
        self.last_xy = None
        self.last_print = ""
        self.create_timer(0.25, self._print)
        self._set_raw()

    @staticmethod
    def _set_raw() -> None:
        try:
            fd = sys.stdin.fileno()
            tty.setraw(fd)
        except (termios.error, ValueError, OSError):
            pass

    def _reset(self) -> None:
        self.ref = None
        self.path = 0.0
        self.last_xy = None
        print("reference reset" + " " * 40)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.ref is None:
            self.ref = (p.x, p.y, yaw)
        if self.last_xy is not None:
            self.path += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        x0, y0, yaw0 = self.ref
        dx, dy, dyaw = p.x - x0, p.y - y0, yaw - yaw0
        v = msg.twist.twist.linear
        self.last_print = ("dx=%+7.3f m  dy=%+7.3f m  path=%7.3f m  dyaw=%+7.1f deg  |v|=%4.2f m/s"
                           % (dx, dy, self.path, math.degrees(dyaw), math.hypot(v.x, v.y)))

    def _print(self) -> None:
        sys.stdout.write("\r" + self.last_print)
        sys.stdout.flush()
        try:
            ready, _, _ = select.select([sys.stdin], [], [], 0.0)
            if ready:
                key = sys.stdin.read(1)
                if key in ("\r", "\n", " "):
                    self._reset()
                elif key in ("q", "\x03", "\x1b"):       # q, Ctrl-C, Esc
                    raise KeyboardInterrupt
        except (OSError, ValueError):
            pass


def main(args=None) -> int:
    argv = args if args is not None else sys.argv
    rclpy.init(args=argv)                                   # consumes --ros-args
    stripped = [a for a in rclpy.utilities.remove_ros_args(argv)]
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--topic", default="/odom")
    a = cli.parse_args(stripped[1:])
    node = None
    try:
        node = OdomCheck(a.topic)
        print("odom_check on %s: Enter = reset reference, q = quit" % a.topic)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        print()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
