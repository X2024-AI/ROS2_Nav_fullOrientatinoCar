"""navigation.launch.py - localize on a saved map and run Nav2.

    ros2 launch omnicar_bringup navigation.launch.py map:=$HOME/maps/arena.yaml
    ros2 launch omnicar_bringup navigation.launch.py bt:=nav_bt_omni_dwb.xml
    ros2 launch omnicar_bringup navigation.launch.py slam:=true     # navigate while mapping

Starts: robot.launch.py (driver, lidar static TF, twist_mux -> cmd_vel_mux, lidar -> /scan),
map_server + AMCL (or slam_toolbox with slam:=true), the Nav2 nodes (controller,
planner, behaviours, bt_navigator, velocity smoother -> cmd_vel) and RViz.

At launch time config/nav2_params.yaml is copied to a temporary file with
  * the footprint replaced by robot.yaml's "footprint" (must contain the robot),
  * the behaviour tree set to config/bt/<bt>,
  * strafing disabled everywhere when holonomic:=false
and that file is handed to all Nav2 nodes, so the YAML and the base controller
always use the same numbers.

Arguments
    map:=<map.yaml>        occupancy grid to localize on (default maps/arena.yaml)
    bt:=<file.xml>         behaviour tree in config/bt/ (default nav_bt_omni_mppi.xml)
    slam:=true|false       use slam_toolbox instead of map_server + AMCL
    teleop:=true|false     keyboard teleop alongside Nav2 (teleop has priority)
    rviz:=true|false       RViz with the navigation config
    autostart:=true|false  bring the Nav2 lifecycle nodes up automatically
    imu_topic:=auto        Mid-360 gyro with lidar, MCU gyro without lidar
    use_serial, use_lidar, port, robot_yaml, holonomic   forwarded
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from omnicar_bringup import robot_config
from omnicar_bringup.robot_config import ROBOT_LAUNCH_ARGS


def _configured_params(bringup: str, robot: dict, bt: str, holonomic: bool) -> str:
    """Write nav2_params.yaml with robot-specific values into a temp file."""
    with open(os.path.join(bringup, "config", "nav2_params.yaml")) as fh:
        params = yaml.safe_load(fh)

    footprint = str(robot["footprint"])
    for node in ("local_costmap", "global_costmap"):
        params[node][node]["ros__parameters"]["footprint"] = footprint

    bt_path = os.path.join(bringup, "config", "bt", bt)
    if not os.path.isfile(bt_path):
        available = sorted(f for f in os.listdir(os.path.join(bringup, "config", "bt")) if f.endswith(".xml"))
        raise RuntimeError("behaviour tree %r not found; available: %s" % (bt, ", ".join(available)))
    params["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = bt_path
    params["bt_navigator"]["ros__parameters"]["default_nav_through_poses_bt_xml"] = os.path.join(
        bringup, "config", "bt", "nav_bt_omni_through_poses.xml")

    if not holonomic:
        mppi = params["controller_server"]["ros__parameters"]["FollowPathMPPI"]
        mppi["vy_max"] = 0.0
        mppi["vy_std"] = 0.05
        dwb = params["controller_server"]["ros__parameters"]["FollowPathDWB"]
        dwb["min_vel_y"] = 0.0
        dwb["max_vel_y"] = 0.0
        dwb["acc_lim_y"] = 0.0
        dwb["decel_lim_y"] = 0.0
        smoother = params["velocity_smoother"]["ros__parameters"]
        smoother["max_velocity"][1] = 0.0
        smoother["min_velocity"][1] = 0.0
        smoother["max_accel"][1] = 0.0
        smoother["max_decel"][1] = 0.0

    fd, path = tempfile.mkstemp(prefix="omnicar_nav2_", suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(params, fh, default_flow_style=False, sort_keys=False)
    return path


def _launch_setup(context, *args, **kwargs):
    bringup = get_package_share_directory("omnicar_bringup")
    nav2_bringup = get_package_share_directory("nav2_bringup")
    slam_toolbox = get_package_share_directory("slam_toolbox")

    # mux_output is not a declared argument here (it is set explicitly below).
    cfg = {k: LaunchConfiguration(k).perform(context) for k in ROBOT_LAUNCH_ARGS if k != "mux_output"}
    holonomic = cfg["holonomic"].lower() in ("true", "1", "yes")
    if cfg["imu_topic"] == "auto":
        lidar_on = cfg["use_lidar"].lower() in ("true", "1", "yes")
        cfg["imu_topic"] = "/livox/imu" if lidar_on else "/imu/data"
    use_slam = LaunchConfiguration("slam").perform(context).lower() in ("true", "1", "yes")
    teleop_on = LaunchConfiguration("teleop").perform(context).lower() in ("true", "1", "yes")
    rviz_on = LaunchConfiguration("rviz").perform(context).lower() in ("true", "1", "yes")
    autostart = LaunchConfiguration("autostart").perform(context)
    map_file = LaunchConfiguration("map").perform(context)

    robot = robot_config.load(cfg["robot_yaml"])
    params_file = _configured_params(bringup, robot, LaunchConfiguration("bt").perform(context), holonomic)

    robot_args = dict(cfg)
    robot_args["mux_output"] = "cmd_vel_mux"          # -> velocity_smoother -> cmd_vel

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, "launch", "localization_launch.py")),
        launch_arguments={"map": map_file, "use_sim_time": "false", "params_file": params_file,
                          "autostart": autostart}.items())
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_toolbox, "launch", "online_async_launch.py")),
        launch_arguments={"slam_params_file": os.path.join(bringup, "config", "slam_params.yaml"),
                          "use_sim_time": "false"}.items())

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "nav2_navigation.launch.py")),
        launch_arguments={"params_file": params_file, "use_sim_time": "false", "autostart": autostart}.items())

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "robot.launch.py")),
            launch_arguments=robot_args.items()),
        slam if use_slam else localization,
        nav,
        Node(package="omnicar_bringup", executable="particle_relay", name="particle_relay", output="screen"),
    ]
    if not use_slam and not os.path.isfile(os.path.expanduser(map_file)):
        print("\n[omnicar] WARNING: map file %r does not exist - map_server will not start. "
              "Build one first:  ros2 launch omnicar_bringup mapping.launch.py\n" % map_file)

    if teleop_on:
        actions.append(Node(
            package="teleop_twist_keyboard", executable="teleop_twist_keyboard", output="screen",
            remappings=[("cmd_vel", "cmd_vel_teleop")],
            parameters=[{"speed": 0.4, "turn": 0.8, "repeat_rate": 0.0, "key_timeout": 0.0}]))
    if rviz_on:
        actions.append(Node(
            package="rviz2", executable="rviz2", name="rviz2", output="screen",
            arguments=["-d", os.path.join(bringup, "rviz", "nav.rviz")]))

    return actions


def generate_launch_description():
    bringup = get_package_share_directory("omnicar_bringup")

    forwarded = [DeclareLaunchArgument(name, default_value=default, description="forwarded to robot.launch.py")
                 for name, default in (("use_serial", "true"), ("use_lidar", "true"), ("port", "/dev/omnicar"),
                                       ("imu_topic", "auto"),
                                       ("robot_yaml", os.path.join(bringup, "config", "robot.yaml")),
                                       ("holonomic", "true"))]

    return LaunchDescription([
        *forwarded,
        DeclareLaunchArgument("map", default_value=os.path.join(bringup, "maps", "arena.yaml"),
                              description="map to localize on (.yaml written by map_saver_cli)"),
        DeclareLaunchArgument("bt", default_value="nav_bt_omni_mppi.xml",
                              description="behaviour tree file name inside config/bt/"),
        DeclareLaunchArgument("slam", default_value="false", description="use slam_toolbox instead of AMCL"),
        DeclareLaunchArgument("teleop", default_value="false", description="keyboard teleop alongside Nav2"),
        DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
        DeclareLaunchArgument("autostart", default_value="true", description="lifecycle autostart"),
        OpaqueFunction(function=_launch_setup),
    ])
