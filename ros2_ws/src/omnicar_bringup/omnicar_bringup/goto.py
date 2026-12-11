#!/usr/bin/env python3
"""goto: send one NavigateToPose goal and report what happens.

    ros2 run omnicar_bringup goto 2.0 -1.5 90            # x [m] y [m] yaw [deg]
    ros2 run omnicar_bringup goto 2.0 -1.5 0 --precise   # 3 cm goal checker
    ros2 run omnicar_bringup goto 1.0 0.0 --timeout 120

Exit code: 0 reached, 2 goal could not be sent, 3 not reached (aborted, cancelled, timed out).
Replaces WarehouseRunner's sim-only nav_goal.py (which needed ground truth).
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


def yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def send_goal(node: Node, client: ActionClient, x: float, y: float, yaw: float, frame: str,
              behavior_tree: str = "", timeout: float = 300.0, log=print, retries: int = 3):
    """Send one goal; returns (succeeded, message). Reused by patrol.py.

    The goal request is retried: with FastDDS a freshly started client
    occasionally gets no response (the server logs "Failed to send goal
    response (timeout)"), which would otherwise look like a dead Nav2.
    """
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = frame
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    _, _, qz, qw = yaw_to_quaternion(yaw)
    goal.pose.pose.orientation.z = qz
    goal.pose.pose.orientation.w = qw
    if behavior_tree:
        goal.behavior_tree = behavior_tree

    latest = {"feedback": None}

    def on_feedback(feedback_msg) -> None:
        # Humble's rclpy has no ClientGoalHandle.feedback: use the callback.
        latest["feedback"] = feedback_msg.feedback

    for attempt in range(1, max(1, retries) + 1):
        if not client.wait_for_server(timeout_sec=10.0):
            return False, "NavigateToPose action server not available (is navigation.launch.py running?)"
        if attempt > 1:
            time.sleep(1.0)                       # let DDS discovery settle
        future = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
        if future.done():
            break
        log("  no goal response within 8 s (attempt %d/%d), retrying" % (attempt, max(1, retries)))
    else:
        return False, "no response to the goal request after %d attempts" % max(1, retries)
    t0 = time.monotonic()
    handle = future.result()
    if not handle.accepted:
        return False, "goal rejected by the server"

    result_future = handle.get_result_async()
    last_print = 0.0
    while rclpy.ok() and not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.2)
        feedback = latest["feedback"]
        now = time.monotonic()
        if feedback is not None and now - last_print > 1.0:
            last_print = now
            log("  remaining %.2f m, %.1f s elapsed" % (feedback.distance_remaining, now - t0))
        if now - t0 > timeout:
            handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=10.0)
            return False, "timed out after %.0f s (cancelled)" % timeout

    result = result_future.result()
    if result.status == GoalStatus.STATUS_SUCCEEDED:
        return True, "reached (%.1f s)" % (time.monotonic() - t0)
    names = {GoalStatus.STATUS_CANCELED: "cancelled", GoalStatus.STATUS_ABORTED: "aborted"}
    return False, "goal %s (status %d)%s" % (names.get(result.status, "ended"), result.status,
                                             "" if result.result is None else ": " + str(result.result))


def main(args=None) -> int:
    argv = list(sys.argv[1:] if args is None else args)
    rclpy.init(args=argv)
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("x", type=float)
    cli.add_argument("y", type=float)
    cli.add_argument("yaw", nargs="?", type=float, default=0.0, help="yaw in degrees")
    cli.add_argument("--rad", action="store_true", help="interpret yaw as radians")
    cli.add_argument("--frame", default="map")
    cli.add_argument("--timeout", type=float, default=300.0, help="seconds before the goal is cancelled")
    cli.add_argument("--precise", action="store_true",
                     help="use the 3 cm goal checker (config/bt/nav_bt_omni_mppi_precise.xml)")
    cli.add_argument("--bt", default="", help="explicit behaviour tree xml for this goal")
    a = cli.parse_args(rclpy.utilities.remove_ros_args(argv))

    yaw = a.yaw if a.rad else math.radians(a.yaw)
    bt = a.bt
    if a.precise and not bt:
        try:
            from ament_index_python.packages import get_package_share_directory
            bt = get_package_share_directory("omnicar_bringup") + "/config/bt/nav_bt_omni_mppi_precise.xml"
        except Exception as exc:  # noqa: BLE001
            print("cannot locate the precise behaviour tree: %s" % exc)
            return 2

    node = Node("goto")
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    print("goal: x=%.3f y=%.3f yaw=%.1f deg frame=%s%s" % (a.x, a.y, math.degrees(yaw), a.frame,
                                                           " (precise)" if bt else ""))
    ok, message = send_goal(node, client, a.x, a.y, yaw, a.frame, bt, a.timeout)
    print("SUCCESS: " + message if ok else "FAILED: " + message)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 3


if __name__ == "__main__":
    raise SystemExit(main())
