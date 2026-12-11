"""nav2_navigation.launch.py - the Nav2 move-base part (planner, controller,
behaviours, bt_navigator, waypoint follower, velocity smoother, lifecycle).

Based on nav2_bringup/launch/navigation_launch.py (Apache-2.0). The only
difference is the velocity chain, which is mux -> smoother on this robot:

    controller_server, behavior_server  ->  cmd_vel_nav   -> twist_mux
    teleop                              ->  cmd_vel_teleop -> twist_mux
    twist_mux                           ->  cmd_vel_mux   -> velocity_smoother
    velocity_smoother                   ->  cmd_vel       -> base_controller

(stock nav2_bringup lets velocity_smoother output cmd_vel directly.)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory("nav2_bringup")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")

    lifecycle_nodes = ["controller_server", "smoother_server", "planner_server", "behavior_server",
                       "bt_navigator", "waypoint_follower", "velocity_smoother"]

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key="",
        param_rewrites={"use_sim_time": use_sim_time, "autostart": autostart},
        convert_types=True)

    nodes = [
        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings + [("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server", output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings + [("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings),
        Node(package="nav2_waypoint_follower", executable="waypoint_follower", name="waypoint_follower",
             output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="screen",
             parameters=[configured_params],
             arguments=["--ros-args", "--log-level", log_level],
             remappings=remappings + [("cmd_vel", "cmd_vel_mux"), ("cmd_vel_smoothed", "cmd_vel")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen",
             arguments=["--ros-args", "--log-level", log_level],
             parameters=[{"use_sim_time": use_sim_time, "autostart": autostart,
                          "node_names": lifecycle_nodes}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=os.path.join(bringup_dir, "params", "nav2_params.yaml"),
                              description="Nav2 parameter file"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),
        *nodes,
    ])
