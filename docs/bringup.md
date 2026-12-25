# Bring-up checklist (on the real car)

Do the steps in this order; each one has a pass criterion. "NUC terminal" means a
shell with `source ~/.omnicar_env.sh` done.

## 0. Firmware: build and flash (Windows, Keil µVision)

1. Open `firmware/omnicar_f4/MDK-ARM/fullOrientationCar.uvprojx` (target `pid_control`),
   **Rebuild** → 0 errors. (Optional Linux check: `make -C firmware/omnicar_f4/gcc`.)
2. Flash with the J-Link as before.
3. Power the board from the battery, **wheels off the ground**.

Pass criteria:
* The board enumerates on the NUC as a USB CDC device: `ls -l /dev/omnicar` → `/dev/ttyACM?`
  (`dmesg` shows "OMNICAR Base Controller").
* `ros2 topic echo /diagnostics --once` (after step 2) shows `usb_configured=True`.

What is different from the old firmware — expect to re-check how the motors feel:
* USB CDC host link; the NUC is the only commander (no DR16, the remote override is compiled out).
* Clock from the 12 MHz crystal (needed for USB); CAN/DBUS timings unchanged.
* BMI088 gyro read at 1 kHz; battery ADC; motor/CAN health flags.
* Speed loop: **no 15 rpm deadband, integral-term clamp, derivative on measurement, identical
  gains on all four motors** (the old firmware had different gains on motor 1). If a motor
  behaves worse than before, tune `BOARD_SPEED_*` in `Core/Inc/board_config.h`.

## 1. Host-mode sanity (wheels off the ground)

No remote is involved: with the NUC silent the board holds the motors released.

* Power the board: wheels limp, nothing moves.
* `ros2 topic echo /diagnostics` (see step 2): `rc_online=False`, `rc_mode=False`,
  `motors_enabled=False`, `usb_configured=True`.

## 2. Link and sensors (NUC terminal)

```bash
ros2 launch omnicar_bringup teleop.launch.py use_lidar:=false
ros2 topic echo /diagnostics      # second terminal
```

Pass criteria (`omnicar_base/serial_bridge`):
`level=OK`, `mcu_online=True`, `status_rate_hz`≈100, `crc_errors=0`, `vbat_v`≈battery,
`usb_configured=True`, `host_port_open=True`, `can_fault=False`, `rc_online=False`,
`rc_mode=False`, `motor_temp_c` plausible. Check `imu_ok` separately. If false,
the board supplies no gyro samples. Use the Mid-360 for heading as described below.

```bash
ros2 topic hz /wheel_feedback     # ~100 Hz
ros2 topic hz /imu/data           # ~100 Hz (only if imu_ok)
ros2 topic echo /battery_state --once
```

## 3. Wheel order and signs (wheels off the ground)

Drive the body twist directly at 20 Hz and watch the wheels:

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.2}}"
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```
(Ctrl-C after each command; while a command is running the keyboard teleop must be closed.)

| command | the floor-facing side of every wheel moves |
|---------|---------------------------------------------|
| linear x +0.2 (forward) | towards the **back** |
| linear y +0.2 (strafe left) | towards the **right** |
| angular z +0.5 (turn counter-clockwise) | **clockwise** |

A single wheel turning the wrong way → `wheel_signs` for that wheel to `-1` in
`config/robot.yaml`. Wheels swapped → reorder `wheel_poses` (and keep `wheel_names` consistent).
Rebuild is not needed (`--symlink-install`), relaunch instead.

## 4. On the floor: odometry, e-stop, timeouts

Open area, wireless keyboard:

```bash
ros2 launch omnicar_bringup teleop.launch.py use_lidar:=false
ros2 run omnicar_base odom_check          # second terminal: dx, dy, dyaw since the last Enter
```

Pass criteria:
* `i` → `dx` grows, `dy≈0`, `dyaw≈0`; `shift+J` (strafe left) → `dy` grows; `j` → `dyaw` grows.
* e-stop: `ros2 service call /base_controller/estop std_srvs/srv/SetBool "{data: true}"`
  → the car stops and ignores the keyboard; `{data: false}` → drives again.
* stop publishing (close the teleop terminal while driving) → the car stops within ~0.6 s.
* pull the USB cable while driving → the car stops within ~0.4 s; `ros2 topic echo /diagnostics`
  shows ERROR "no STATUS frames from the MCU"; replug → `connected` again without restarting.

## 5. Calibration

Follow `docs/calibration.md` (wheel radius, wheel distances, gyro, lidar extrinsic), then
continue. Write the results into `config/robot.yaml`.

## 6. Lidar

```bash
ros2 launch omnicar_bringup teleop.launch.py use_lidar:=true rviz:=true
ros2 topic hz /livox/lidar      # 10 Hz      ros2 topic hz /scan   # 10 Hz
```

Pass criteria (RViz, config `rviz/robot.rviz`, fixed frame `base_footprint`): the point cloud
sits on the lidar's real position, the red `/scan` ring shows the walls of the room at the right
distance, nothing of the car itself appears in `/scan`. Turn the car by hand: with the fixed
frame set to `odom` the walls stay put while the car turns (follow the `livox_frame` axes; a wall that
"swings" means the lidar offset is wrong, see `docs/calibration.md`).

## 7. Mapping

```bash
ros2 launch omnicar_bringup mapping.launch.py imu_topic:=/livox/imu            # teleop + slam_toolbox + RViz
ros2 run omnicar_bringup save_map --install              # when done: maps/arena.{pgm,yaml}
```

Drive slowly (≤ 0.4 m/s), return to the start so slam_toolbox can close the loop.
Pass criteria: the saved map (RViz, `nav.rviz` after step 8) has sharp single walls, no
doubled rooms, the origin yaw in `arena.yaml` is `0.0` (always written that way).

## 8. Localization and navigation

```bash
ros2 launch omnicar_bringup navigation.launch.py         # map: maps/arena.yaml by default
```

Wait for `Gyro yaw active` with the car stationary. Navigation selects `/livox/imu`
with the lidar enabled. After carrying the car, set the pose again.

1. Set the initial pose ("2D Pose Estimate" in RViz, or
   `ros2 run omnicar_bringup seed_amcl X Y YAW_DEG`).
2. Send a goal 1–2 m away (the "Nav2 Goal" tool, or `ros2 run omnicar_bringup goto X Y YAW_DEG`).
3. Watch `/plan`, `/local_plan`, the costmaps, the AMCL particles (orange) and the "Navigation 2" panel.
4. Waypoints: in the RViz "Navigation 2" panel click "Waypoint / Nav Through Poses Mode", pick
   points with "Nav2 Goal", then "Start Waypoint Following" (or "Start Nav Through Poses").
   From the CLI: edit `config/waypoints.yaml` (`patrol --record` appends the current pose) and
   run `ros2 run omnicar_bringup patrol --loops 2`.

The shipped `nav2_params.yaml` is the conservative stage-1 setting
(`FollowPathMPPI.vx_max: 0.6`, `vy_max: 0.4`, `wz_max: 1.0`,
`velocity_smoother.max_velocity: [0.6, 0.4, 1.0]`, `inflation_radius: 0.4` m). For the very
first autonomous runs lower the speed further (e.g. `vx_max: 0.4`, `wz_max: 0.8`) and keep a
hand on the e-stop. Raise the limits step by step. If the AMCL pose arrow sits on a wrong
heading (scan points not on the walls), re-seed with "2D Pose Estimate" / `seed_amcl`;
`update_min_d/a: 0.0` makes AMCL refresh on every scan.

Controller fallback: `navigation.launch.py bt:=nav_bt_omni_dwb.xml` (DWB instead of MPPI), and
tight goal tolerance for single goals: `goto X Y YAW --precise` (3 cm).

## 9. What the automated checks already covered

The earlier development-machine checks covered the following
(`bash scripts/build.sh --full`): firmware compiles for ARM and passes the protocol vectors;
ROS packages build; 32 unit tests (now 34); a fake MCU over a pty drives the real `serial_bridge` and
`base_controller` (odometry, e-stop, timeouts, link loss); and a simulated room + lidar runs the
real launch files through mapping → save → localization → a Nav2 goal reached. What those tests
cannot cover: motor tuning, wheel slip, the real lidar's noise, network setup, and the physical
wiring — that is what this checklist is for.
