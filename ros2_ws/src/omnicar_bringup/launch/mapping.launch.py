"""mapping.launch.py - build a map with slam_toolbox while driving by keyboard.

    ros2 launch omnicar_bringup mapping.launch.py
    ros2 run nav2_map_server map_saver_cli -f ~/maps/arena     # when done

Starts: robot.launch.py (driver, lidar static TF, twist_mux -> cmd_vel, lidar -> /scan),
slam_toolbox in online asynchronous mode, keyboard teleop and RViz.

Arguments
    use_serial, use_lidar, port, imu_topic, robot_yaml, holonomic   forwarded
    teleop:=true|false     keyboard teleop (i/, = forward/back, j/l = turn,
                           shift+U/O/J/L = strafe, q/z = faster/slower)
    rviz:=true|false       RViz with the mapping config
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from omnicar_bringup.robot_config import ROBOT_LAUNCH_ARGS


def generate_launch_description():
    bringup = get_package_share_directory("omnicar_bringup")
    slam_toolbox = get_package_share_directory("slam_toolbox")

    teleop = LaunchConfiguration("teleop")
    rviz = LaunchConfiguration("rviz")

    # During mapping nothing runs nav2's velocity_smoother: the mux feeds cmd_vel.
    robot_args = {name: LaunchConfiguration(name) for name in ROBOT_LAUNCH_ARGS if name != "mux_output"}
    robot_args["mux_output"] = "cmd_vel"

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "robot.launch.py")),
        launch_arguments=robot_args.items())

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_toolbox, "launch", "online_async_launch.py")),
        launch_arguments={"slam_params_file": os.path.join(bringup, "config", "slam_params.yaml"),
                          "use_sim_time": "false"}.items())

    teleop_node = Node(
        package="teleop_twist_keyboard", executable="teleop_twist_keyboard", output="screen",
        remappings=[("cmd_vel", "cmd_vel_teleop")],
        parameters=[{"speed": 0.4, "turn": 0.8, "repeat_rate": 0.0, "key_timeout": 0.0}],
        condition=IfCondition(teleop))

    rviz_node = Node(
        package="rviz2", executable="rviz2", name="rviz2", output="screen",
        arguments=["-d", os.path.join(bringup, "rviz", "slam.rviz")],
        condition=IfCondition(rviz))

    declared = [DeclareLaunchArgument(name, default_value=default, description="forwarded to robot.launch.py")
                for name, default in (("use_serial", "true"), ("use_lidar", "true"), ("port", "/dev/omnicar"),
                                      ("imu_topic", "/imu/data"),
                                      ("robot_yaml", os.path.join(bringup, "config", "robot.yaml")),
                                      ("holonomic", "true"))]

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        *declared,
        DeclareLaunchArgument("teleop", default_value="true", description="keyboard teleop"),
        DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
        robot,
        slam,
        teleop_node,
        rviz_node,
    ])
