"""Load config/robot.yaml and derive parameters for the nodes.

Used by the launch files (at launch time) so that the base controller, the
lidar frame and the Nav2 footprint always come from the same numbers.
"""

import os

import yaml

#: Launch arguments every top-level launch file forwards to robot.launch.py.
ROBOT_LAUNCH_ARGS = ("use_serial", "use_lidar", "port", "imu_topic", "robot_yaml", "holonomic", "mux_output")


def load(path: str) -> dict:
    with open(os.path.expanduser(path)) as fh:
        data = yaml.safe_load(fh)
    if "omnicar" not in data:
        raise ValueError("%s must contain a top-level 'omnicar:' mapping" % path)
    return data["omnicar"]


def lidar_static_tf(robot: dict) -> list:
    """Arguments for tf2_ros/static_transform_publisher: base_footprint -> livox_frame
    (--frame-id is the parent, --child-frame-id the child; --roll/--pitch/--yaw
    give the lidar's orientation in the parent). scripts/launch_check.py verifies
    that the lidar frame ends up at +lidar_z above the floor."""
    t = [repr(float(robot["lidar_" + k])) for k in ("x", "y", "z")]
    r = [repr(float(robot["lidar_" + k])) for k in ("roll", "pitch", "yaw")]
    return ["--x", t[0], "--y", t[1], "--z", t[2],
            "--roll", r[0], "--pitch", r[1], "--yaw", r[2],
            "--frame-id", robot.get("base_frame", "base_footprint"),
            "--child-frame-id", robot.get("lidar_frame", "livox_frame")]


def base_controller_params(robot: dict, holonomic: bool = True) -> dict:
    """Parameter overrides for the omnicar_base/base_controller node."""
    return {
        "wheel_radius": float(robot["wheel_radius"]),
        # flat [x, y, angle_deg] * 4: ROS parameters cannot hold nested lists
        "wheel_layout": [float(v) for pose in robot["wheel_poses"] for v in pose],
        "wheel_signs": [float(s) for s in robot.get("wheel_signs", [1.0, 1.0, 1.0, 1.0])],
        "wheel_names": list(robot["wheel_names"]),
        "max_vx": float(robot["max_vx"]),
        "min_vx": float(robot["min_vx"]),
        "max_vy": float(robot["max_vy"]) if holonomic else 0.0,
        "max_wz": float(robot["max_wz"]),
        "wheel_speed_limit": float(robot["wheel_speed_limit"]),
        "min_wheel_speed": float(robot.get("min_wheel_speed", 0.3)),
        "max_accel_xy": float(robot.get("max_accel_xy", 2.5)),
        "max_decel_xy": float(robot.get("max_decel_xy", 3.0)),
        "max_accel_wz": float(robot.get("max_accel_wz", 3.2)),
        "max_decel_wz": float(robot.get("max_decel_wz", 4.0)),
        "odom_frame_id": robot.get("odom_frame", "odom"),
        "base_frame_id": robot.get("base_frame", "base_footprint"),
    }


def scan_params(robot: dict) -> dict:
    """Overrides for pointcloud_to_laserscan taken from robot.yaml."""
    return {
        "min_height": float(robot.get("scan_min_height", 0.10)),
        "max_height": float(robot.get("scan_max_height", 0.60)),
        "range_min": float(robot.get("scan_range_min", 0.30)),
        "range_max": float(robot.get("scan_range_max", 20.0)),
        "target_frame": robot.get("base_frame", "base_footprint"),
    }
