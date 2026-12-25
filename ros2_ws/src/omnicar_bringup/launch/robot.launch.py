"""robot.launch.py - everything that makes the car a ROS robot (no URDF).

    static_transform_publisher  base_footprint -> livox_frame (lidar offset from robot.yaml)
    serial_bridge               USB CDC link to the firmware            (use_serial)
    base_controller             /cmd_vel -> wheels (the original firmware's omni mixer),
                               odometry, TF odom -> base_footprint, e-stop (use_serial)
    twist_mux                   teleop (100) > navigation (10), e-stop lock (255)
    livox_ros_driver2_node      Mid-360 point cloud and IMU              (use_lidar)
    pointcloud_to_laserscan     Mid-360 cloud -> /scan                    (use_lidar)

The car is controlled the way the original firmware controls it: a body command
(vx, vy, wz) is mixed into the four wheel speeds with the same sign table
(see omnicar_base/kinematics.py). No robot model is needed for that.

Arguments (all forwarded by mapping/navigation.launch.py):
    use_serial:=true|false   base driver + odometry (false = only the static TF + mux)
    use_lidar:=true|false    Livox driver + /scan projection
    port:=/dev/omnicar       serial_bridge port (a pty for the fake MCU works too)
    imu_topic:=/imu/data     gyro used for yaw (/livox/imu for the Mid-360 IMU)
    robot_yaml:=<path>       geometry file (default: config/robot.yaml)
    holonomic:=true|false    false = no strafing (max_vy = 0)
    mux_output:=cmd_vel_mux  twist_mux output (cmd_vel_mux -> velocity_smoother when
                             navigating; cmd_vel when only teleop + SLAM run)
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from omnicar_bringup import robot_config


def _declare(name: str, default: str, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def _launch_setup(context, *args, **kwargs):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in robot_config.ROBOT_LAUNCH_ARGS}
    use_serial = cfg["use_serial"].lower() in ("true", "1", "yes")
    use_lidar = cfg["use_lidar"].lower() in ("true", "1", "yes")
    holonomic = cfg["holonomic"].lower() in ("true", "1", "yes")

    bringup = get_package_share_directory("omnicar_bringup")
    robot = robot_config.load(cfg["robot_yaml"])

    nodes = [
        # The only fixed frame the stack needs: where the lidar sits on the car.
        Node(package="tf2_ros", executable="static_transform_publisher", name="lidar_static_tf",
             output="screen", arguments=robot_config.lidar_static_tf(robot)),
    ]

    if use_serial:
        nodes.append(Node(
            package="omnicar_base", executable="serial_bridge", name="serial_bridge", output="screen",
            parameters=[{"port": cfg["port"], "wheel_names": list(robot["wheel_names"])}]))
        # Wheel slip must not pull the Mid-360 heading back after a turn.
        gyro_params = {"use_imu": True, "imu_topic": cfg["imu_topic"]}
        if cfg["imu_topic"].lstrip("/") == "livox/imu":
            gyro_params["yaw_correction_gain"] = 0.0
        nodes.append(Node(
            package="omnicar_base", executable="base_controller", name="base_controller", output="screen",
            parameters=[robot_config.base_controller_params(robot, holonomic), gyro_params]))

    # twist_mux output -> velocity_smoother input (navigation.launch.py)
    nodes.append(Node(
        package="twist_mux", executable="twist_mux", name="twist_mux", output="screen",
        parameters=[os.path.join(bringup, "config", "twist_mux.yaml")],
        remappings=[("cmd_vel_out", cfg["mux_output"])]))

    if use_lidar:
        nodes.append(Node(
            package="livox_ros_driver2", executable="livox_ros_driver2_node", name="livox_lidar_publisher",
            output="screen",
            parameters=[{"xfer_format": 0,                 # 0 = sensor_msgs/PointCloud2
                         "multi_topic": 0,
                         "data_src": 0,
                         "publish_freq": 10.0,
                         "output_data_type": 0,
                         "frame_id": robot.get("lidar_frame", "livox_frame"),
                         "user_config_path": os.path.join(bringup, "config", "livox", "MID360_config.json"),
                         "cmdline_input_bd_code": "livox0000000001"}]))
        scan_yaml = os.path.join(bringup, "config", "pointcloud_to_laserscan.yaml")
        with open(scan_yaml) as fh:
            scan_params = yaml.safe_load(fh)["pointcloud_to_laserscan"]["ros__parameters"]
        scan_params.update(robot_config.scan_params(robot))
        nodes.append(Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan", output="screen",
            parameters=[scan_params],
            remappings=[("cloud_in", "/livox/lidar"), ("scan", "/scan")]))

    return nodes


def generate_launch_description():
    bringup = get_package_share_directory("omnicar_bringup")
    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        _declare("use_serial", "true", "start serial_bridge and base_controller"),
        _declare("use_lidar", "true", "start the Livox driver and the /scan projection"),
        _declare("port", "/dev/omnicar", "serial_bridge port"),
        _declare("imu_topic", "/imu/data", "gyro topic used for the yaw fusion"),
        _declare("robot_yaml", os.path.join(bringup, "config", "robot.yaml"), "robot geometry file"),
        _declare("holonomic", "true", "false: forbid strafing (max_vy = 0)"),
        _declare("mux_output", "cmd_vel_mux", "twist_mux output topic"),
        OpaqueFunction(function=_launch_setup),
    ])
