# Calibration

All numbers live in `ros2_ws/src/omnicar_bringup/config/robot.yaml`. The values shipped in
this repository are the measurements from the reference car (2026-12-14): wheel radius
0.075 m, wheel centre spacing 0.50 × 0.50 m (half-spans 0.25 m), lidar 0.45 m above the floor, footprint 0.34 m.
Re-measure for your own chassis — changes take effect at the next launch (no rebuild with
`--symlink-install`).

## 1. Wheel radius (`wheel_radius`)

1. Flat floor, ≥ 3 m free. `ros2 launch omnicar_bringup teleop.launch.py use_lidar:=false`
   and `ros2 run omnicar_base odom_check`.
2. Press Enter in `odom_check` to reset, drive straight ~2 m at a moderate speed, stop, note
   `dx` (call it *d_odom*) and measure the real distance *d_real* (floor tiles / tape measure).
3. `wheel_radius_new = wheel_radius_old × d_real / d_odom`. Repeat once to confirm (< 1 %).

## 2. Wheel positions (`wheel_poses` = [x, y, angle])

Measure the wheel contact points relative to the car's centre (half length *a*, half width *b*).
The angles stay ±45° for an X configuration. What matters for driving is mostly `k = a + b`
(rotation ↔ wheel speed); check it:

1. Reset `odom_check`, command a rotation: `ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"`
   for 12.6 s (= 2π), Ctrl-C.
2. The car should have turned exactly one turn; `dyaw` in `odom_check` comes from the gyro and
   is trustworthy. If the car turned too far, `a` and `b` are too large:
   `k_new = k_old × 2π / dyaw_measured_on_the_floor` (keep the a:b ratio, scale both).
3. If wheels and gyro disagree about the direction of rotation, check `imu_z_sign`.

## 3. Wheel signs and order (`wheel_signs`, order of `wheel_poses`)

Step 3 of `docs/bringup.md`: forward / strafe / rotate commands, wheels off the ground.
Typical result after the first assembly: one or two wheels mirrored → `-1` in `wheel_signs`.
If the car drives a curve instead of a straight line with `linear.x`, two wheels are swapped:
reorder `wheel_poses` (1 = front-left, 2 = front-right, 3 = rear-right, 4 = rear-left, relative
to the firmware's forward direction).

## 4. Gyro

* With lidar enabled, navigation uses `/livox/imu`. Check the rate with
  `ros2 topic hz /livox/imu` and keep the car still until `Gyro yaw active` appears.
  The controller averages 200 stationary updates. The raw rate may include a bias.
* For the onboard BMI088, check `imu_ok=True` and `/imu/data`. The reference board
  reported `imu_ok=False`. Select `imu_topic:=/livox/imu` explicitly when mapping.
* One full turn by hand should give `dyaw ≈ ±360°` in `odom_check` within ~2 %.
  Verify the sign with `imu_z_sign`.

## 5. Lidar extrinsic (`lidar_x/y/z`, `lidar_yaw`)

1. RViz (`teleop.launch.py use_lidar:=true rviz:=true`): the cloud must sit on the lidar's
   real position on the car and the red `/scan` must be horizontal.
2. Fixed frame `odom`: rotate the car in place by hand in front of a wall. The wall in `/scan`
   must stay where it is while the car turns (follow the `livox_frame` axes). If the wall "swings", `lidar_x/y`
   (or `lidar_yaw`) are wrong: with a wrong offset *r* the wall shifts by up to *2r* per turn.
3. Scan slab: `scan_min_height`/`scan_max_height` — points of the car itself or of the floor
   must not appear; low obstacles you care about (box edges, chair legs) must appear.
   Raise `scan_range_min` until the car is gone from `/scan`.

## 6. Footprint

`footprint` (polygon) must contain the whole car: wheels, NUC, lidar, any protrusions
(0.02 m margin). Check in RViz with the navigation config (`/local_costmap/published_footprint`).

## 7. Speed loops (firmware, `Core/Inc/board_config.h`)

Only if the motors behave badly (hum, oscillate, slow at low speed, one wheel lags):
`BOARD_SPEED_KP / KI / KD`, `BOARD_SPEED_INTEG_MAX`. The reference car uses
`BOARD_SPEED_INTEG_MAX = 1200` — the earlier value 600 left 0.1 m/s targets (173 rotor rpm)
below breakaway friction and the car would not start. Test with the wheels off the ground and
`ros2 topic echo /wheel_feedback` versus `/wheel_commands`: the measured speed should reach the
command within ~0.1 s without overshoot. Reflash after changes.

## 8. Navigation tuning (`config/nav2_params.yaml`)

| what | where | shipped value | when to change |
|------|-------|---------------|----------------|
| max speed | `FollowPathMPPI.vx_max / vy_max / wz_max`, `velocity_smoother.max_velocity` | 0.6 / 0.4 / 1.0 | raise towards 0.8 / 0.5 / 1.2 only after clean runs |
| acceleration | `velocity_smoother.max_accel`, base `max_accel_xy` in robot.yaml | 3.0 / 2.5 / 4.0, 3.0 m/s² | wheels slip → lower |
| obstacle distance | `inflation_radius` (costmaps), `ObstaclesCritic.repulsion_weight` | 0.4 m, 1.5 | drives too close / too far from walls |
| path following | `PathAlignCritic.cost_weight`, `PathFollowCritic.cost_weight` | 10, 5 | cuts corners: align up; zigzags: align down |
| strafing | `PreferForwardCritic.cost_weight`, `PathAngleCritic.forward_preference` | 1.0, false | car crab-walks too much: prefer-forward up |
| goal tolerance | `general_goal_checker` / `precise_goal_checker` | 0.10 / 0.03 m | mission needs |
| AMCL | `update_min_d/a`, `max_particles`, `laser_likelihood_max_dist` | 0.0 / 0.0, 3000, 2.0 | 0.0 updates the filter on every scan, also while stationary; pose jumps, long convergence |

Validate parameter names after editing:
`python3 scripts/check_nav2_params.py ros2_ws/src/omnicar_bringup/config/nav2_params.yaml`.
