"""teleop.launch.py - drive the car with the wireless keyboard (no SLAM, no Nav2).

    ros2 launch omnicar_bringup teleop.launch.py
    ros2 launch omnicar_bringup teleop.launch.py use_serial:=false   # only RViz + static TF

Keys (teleop_twist_keyboard):
    i / ,        forward / back          j / l      turn left / right
    shift+U / O  forward-left / -right   shift+J/L  strafe left / right
    q / z        10 % faster / slower    k          stop
    e / c        faster / slower turning

Emergency stop from another terminal (latched until released):
    ros2 service call /base_controller/estop std_srvs/srv/SetBool "{data: true}"
    ros2 service call /base_controller/estop std_srvs/srv/SetBool "{data: false}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from omnicar_bringup.robot_config import ROBOT_LAUNCH_ARGS


def generate_launch_description():
    bringup = get_package_share_directory("omnicar_bringup")
    rviz = LaunchConfiguration("rviz")

    robot_args = {name: LaunchConfiguration(name) for name in ROBOT_LAUNCH_ARGS if name != "mux_output"}
    robot_args["mux_output"] = "cmd_vel"

    forwarded = [DeclareLaunchArgument(name, default_value=default, description="forwarded to robot.launch.py")
                 for name, default in (("use_serial", "true"), ("use_lidar", "false"), ("port", "/dev/omnicar"),
                                       ("imu_topic", "/imu/data"),
                                       ("robot_yaml", os.path.join(bringup, "config", "robot.yaml")),
                                       ("holonomic", "true"))]

    return LaunchDescription([
        *forwarded,
        DeclareLaunchArgument("rviz", default_value="false", description="start RViz"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "robot.launch.py")),
            launch_arguments=robot_args.items()),
        Node(package="teleop_twist_keyboard", executable="teleop_twist_keyboard", output="screen",
             remappings=[("cmd_vel", "cmd_vel_teleop")],
             parameters=[{"speed": 0.4, "turn": 0.8, "repeat_rate": 0.0, "key_timeout": 0.0}]),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", os.path.join(bringup, "rviz", "robot.rviz")],
             condition=IfCondition(rviz)),
    ])
