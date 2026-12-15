# Testing SLAM

`robot.launch.py` already provides everything a SLAM node consumes. You only add your
own SLAM node (and a way to move the car).

## What is provided

| what | topic / frame | source | rate | QoS |
|------|---------------|--------|------|-----|
| 2D laser scan | `/scan`, frame `livox_frame` | `pointcloud_to_laserscan` (slab of the Mid-360 cloud) | 10 Hz | **sensor data (best effort)** |
| raw 3D cloud | `/livox/lidar`, frame `livox_frame` | `livox_ros_driver2` | 10 Hz | best effort |
| wheel odometry | `/odom`, TF `odom → base_footprint` | `base_controller` (wheels + gyro) | 100 Hz | reliable |
| gyro | `/imu/data`, frame `base_footprint` | `serial_bridge` (BMI088) | 100 Hz | reliable |
| lidar mounting | TF `base_footprint → livox_frame` (static) | `static_transform_publisher`, values from `config/robot.yaml` | – | latched |

No URDF: there is no `base_link`, no `map` frame and no `robot_state_publisher`.
If your SLAM publishes the `map → odom` transform, set RViz's fixed frame to `map`.

## On the car

```bash
source ~/.omnicar_env.sh
# 1. driver + odometry + lidar -> /scan + keyboard teleop + RViz (no SLAM, no Nav2)
ros2 launch omnicar_bringup teleop.launch.py use_lidar:=true rviz:=true
# 2. in a second terminal: check the inputs of your SLAM node
ros2 topic hz /scan          # ~10 Hz
ros2 topic hz /odom          # ~100 Hz
ros2 run tf2_ros tf2_echo odom livox_frame     # must show the lidar offset from robot.yaml
# 3. start your SLAM node (second terminal), drive with the keyboard
#    i / ,   forward / back      j / l   turn      shift+U O J L   strafe      q / z   faster / slower
# 4. reference for comparison: slam_toolbox
ros2 launch omnicar_bringup mapping.launch.py            # instead of 1.; builds /map and map -> odom
ros2 run omnicar_bringup save_map --install              # -> maps/arena.{pgm,yaml}
```

Do this first — it decides whether SLAM works at all:

* **Wheel radius** (`docs/calibration.md` § 1, 2 minutes). `robot.yaml` ships the value
  measured on the reference car (`0.075 m`); your wheels may differ. A wrong radius scales
  odometry and the scan matcher fights it on every update.
* **Lidar offset** (`lidar_x/y/z`, `lidar_yaw` in `config/robot.yaml`): push the car around
  by hand in front of a wall with the RViz fixed frame on `odom`; the wall in `/scan` must
  stay put while the car turns.
* `/scan` must not contain the car itself (`scan_range_min`) and must not be empty on one side
  (`scan_min_height` / `scan_max_height`, see `docs/hardware.md`).

## On the development machine (no car)

The simulator speaks the same protocol and publishes the same topics; the lidar is a ray-cast
in a simple 8 × 6 m room with four boxes:

```bash
source ~/data/Codes/Ros2/omnicar_ws/install/setup.bash
ros2 run omnicar_base fake_mcu --fake-scan            # prints FAKE_MCU_PORT=/dev/pts/N
ros2 launch omnicar_bringup teleop.launch.py use_lidar:=false port:=/dev/pts/N teleop:=false rviz:=true
ros2 topic echo /fake/ground_truth --once             # ground-truth pose of the simulated car
```

`/fake/ground_truth` (`nav_msgs/Odometry`, frame `fake_world`) lets you score your map or
trajectory against the truth. Options of the simulator that reproduce real-world imperfect
inputs: `--slip-yaw 0.7` (wheels under-report yaw), `--gyro-bias-dps 0.3`, `--noise 0.2`.
`scripts/launch_check.py` shows how to drive the car programmatically (publish on
`/cmd_vel_teleop`) and how to wait for topics.

## Reset the map / restart the mapping stack

The SLAM map lives only in slam_toolbox's RAM. To start a new map run (and
reset odometry to 0), save the old map if you want it and restart the mapping
stack:

```bash
source /tmp/omnicar_env.sh                                  # ROS env on this NUC
ros2 run omnicar_bringup save_map -o ~/qx_ws/maps/my_map    # optional: keep old map
pkill -INT -f "ros2 launch omnicar_bringup mapping.launch.py"
sleep 5
setsid ros2 launch omnicar_bringup mapping.launch.py \
  use_serial:=true use_lidar:=true port:=/dev/ttyACM0 imu_topic:=/livox/imu \
  teleop:=false rviz:=false holonomic:=true > /tmp/slam_mapping.log 2>&1 &
```

Or do all of it with the helper script:

```bash
bash scripts/reset_mapping.sh              # reset only
SAVE_MAP=1 bash scripts/reset_mapping.sh   # save map_<timestamp>.{pgm,yaml} first
```

Notes:
* Restarting the whole mapping launch resets `base_controller`'s odom to 0 and
  gives slam_toolbox an empty map (odom reset matters: otherwise the new map
  starts with old odometry drift).
* The keyboard teleop process and the RViz windows are separate; they survive
  the restart. The new twist_mux re-subscribes to `/cmd_vel_teleop` within a
  second. If teleop stops responding, Ctrl-C it and rerun the teleop command.
* Verify the fresh state with `ros2 topic echo /odom --once` (0, 0) and
  `ros2 topic echo /map_metadata --once` (small map).
* Saving a map at the end: `ros2 run omnicar_bringup save_map -o ~/qx_ws/maps/arena`
  (add `--install` to also copy it to the package's `maps/arena.*`).

## Notes for your own node

* Subscribe to `/scan` with `rclpy.qos.qos_profile_sensor_data` — a reliable subscription
  receives **nothing** from a best-effort publisher.
* Publish the grid as `nav_msgs/OccupancyGrid` on `/map` with **transient local** QoS depth 1
  (latched; that is what RViz, map_server and the costmaps expect):
  `self.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))`.
* A SLAM node that estimates the pose publishes TF `map → odom` (a *correction*, small and
  slowly varying); `base_controller` owns `odom → base_footprint`. Never publish two parents
  for one frame.
* Time: everything runs on wall-clock time (`use_sim_time: false`).
* Keep the first tests slow (≤ 0.3 m/s, no spinning in place): the projected 2D scan is sparse
  while the non-repetitive Mid-360 pattern fills in.
