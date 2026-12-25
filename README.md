# ROS 2 Nav2 + SLAM on the real 4-omni-wheel car

[![ci](https://github.com/X2024-AI/ROS2_Nav_fullOrientatinoCar/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/X2024-AI/ROS2_Nav_fullOrientatinoCar/actions/workflows/ci.yml)

Deploys the Nav2 / slam_toolbox stack developed for the `WarehouseRunner` (TIAGo simulation)
onto a real 4-omni-wheel robot: RoboMaster Type-C board with 4 × M3508, Livox Mid-360, Intel NUC.
The project contains both halves that were missing for a real robot: a **base-controller
firmware with a USB link** and the **ROS 2 packages** that drive, localize and navigate it.

There is **no URDF and no robot model**: the wheels are driven exactly the way the original
firmware drives them — a body command (vx, vy, wz) is mixed into four wheel speeds with the
same sign table — and the **NUC is the only commander** (no DR16 remote). The only fixed frame
the SLAM/Nav2 stack needs (where the lidar sits) is a static transform.

```
            ┌──────────── NUC (ROS 2 Humble) ──────────────────────────────────────┐
 keyboard ──▶ teleop_twist_keyboard ──▶ cmd_vel_teleop ──┐                        │
 RViz ──▶ /goal_pose ──▶ bt_navigator (MPPI, omni) ─▶ cmd_vel_nav ─┼─▶ twist_mux ─▶ velocity_smoother ─▶ /cmd_vel ─▶ base_controller ─▶ /wheel_commands
            │                                                    │                                                     │
            │  planner_server ◀─ global_costmap ◀─ /map ◀─ map_server + AMCL ◀─ /scan ◀─ pointcloud_to_laserscan ◀─ livox_ros_driver2 ◀─ Mid-360
            │  controller_server ◀─ local_costmap ◀─────────────────────────────────────── /odom, TF odom→base_footprint ◀─ base_controller
            └────────────────────────────────────────────────────────────────────────────┘
                                    USB CDC (virtual COM)  ▲        │ STATUS 100 Hz: wheel speeds, ticks, gyro, battery
                                                           └────────┘ CMD 50 Hz: wheel speed targets
            ┌──────────── RoboMaster Type-C board — firmware/omnicar_f4 ─────────────────┐
            │ protocol → host mode (NUC only) → 4 × speed PID → CAN1 → C620            │  BMI088 gyro · battery ADC
            └─────────────────────────────────────────────────────────────────────────────┘
```

## Verification status

**25 December 2026 — localization update.** The reference car reported
`imu_ok=False` and no samples on `/imu/data`. Navigation now uses the Mid-360
gyro when the lidar is enabled. The controller integrates translation from the
heading at the start of each interval. During a gyro outage it adds wheel
rotation to the last heading and resumes gyro integration from that estimate.

| Check | Result |
|-------|--------|
| Recorded hand-carried turn, replayed with the corrected estimator | −195.8° from the gyro, −194.7° from successive scans, about 0° from the wheels |
| Stationary scan after restarting and restoring the pose on `arena.yaml` | 83.5% of endpoints within 10 m were within 15 cm of an occupied cell. Median distance 5 cm. |
| Isolated navigation simulation with reference geometry, simulated gyro and 100 ms scan delay | Goal error 8.1 cm, AMCL position error 1 cm |

The simulation used a temporary test setup. Earlier runs with the stock synthetic
scan timing showed stale transforms and false goal completion. A powered drive
with the updated estimator remains to be verified.

The updated packages built on Humble and all **34 unit tests** passed, including
the new tests for gyro loss and stationary bias calibration.

### Earlier integration results

**Hardware-less checks** (test entry point: `bash scripts/build.sh --full` on Ubuntu 22.04 + ROS 2 Humble with the packages from `scripts/setup_nuc.sh`; the ARM firmware step is skipped if no `gcc-arm-none-eabi` is installed):

| check | result |
|-------|--------|
| firmware builds for the STM32F407 (`-Wall -Wextra -Werror` on all new/changed code) | 28 kB flash, 6.9 kB RAM |
| firmware ↔ ROS 2 protocol: same golden vectors in C and Python | pass |
| ROS 2 packages build (Humble), 32 unit tests (protocol, kinematics, odometry, yaw fusion) | pass |
| every Nav2 parameter name checked against the installed binaries | 279 keys, 0 unknown |
| the wheel mixer reproduces the original firmware's sign table; the lidar frame is a static TF (no URDF) | pass |
| fake MCU over a pty → real `serial_bridge` + `base_controller`: 100 Hz link, odometry = simulator truth, strafe, turn with gyro fusion, cmd_vel timeout, e-stop + release, TF chain, battery, link loss | all pass |
| simulated room + lidar → real launch files: SLAM builds a map, `save_map`, all Nav2 nodes active, AMCL seeded, **Nav2 goal reached** (true pose 4 cm from the goal, AMCL within 9 cm) | 58/58 |

**Verified on the reference car** (RoboMaster Type-C + 4 × M3508/C620 + Mid-360 + Intel NUC,
2026-12-14/15):

| check | result |
|-------|--------|
| USB CDC link board ↔ NUC: 100 Hz STATUS, 0 CRC errors, telemetry/battery OK | pass |
| wheels-up direction test: forward `+ − − +`, strafe left `− − + +`, rotate CCW `− − − −`; feedback equals `/wheel_commands` | pass |
| measured geometry (wheel radius 0.075 m, wheel centre spacing 0.50 × 0.50 m, lidar 0.45 m): 0.25 m command → 0.250 m odometry, 0.248 m scan-matched | pass |
| low-speed torque fix (`BOARD_SPEED_INTEG_MAX` 600 → 1200): ±0.94 rad/s wheel tracking at 0.1 m/s | pass |
| slam_toolbox mapping on the real Mid-360 `/scan`: room map built and saved (`maps/arena.{pgm,yaml}`) | pass |
| AMCL + Nav2 MPPI (Omni): goal sent from RViz reached (`Goal succeeded`), AMCL scan match ≈ 0.85 | pass |
| waypoint patrol tooling (RViz Navigation 2 waypoint mode, custom through-poses BT, `patrol` CLI) | wired and available |

What still depends on your own hardware — lidar placement, motor/speed-loop tuning, network
setup, wheel measurements — is the ordered checklist in **[`docs/bringup.md`](docs/bringup.md)**.

## Layout

```
README.md  docs/  scripts/  udev/
firmware/omnicar_f4/        Keil project (fullOrientationCar firmware + USB host link, gyro, battery)
  Core/{Inc,Src}            protocol, host_link, bmi088, battery, rc_monitor, board_config + edited originals
  USB_DEVICE/  Middlewares/ USB CDC device stack (ST, BSD-3)
  gcc/  tests/host/         Linux check build · protocol golden-vector test
ros2_ws/src/
  omnicar_base/             serial_bridge · base_controller (original omni mixer, odometry, e-stop) · fake_mcu · odom_check (+ tests)
  omnicar_bringup/          launch files · config (robot, Nav2, SLAM, scan slab, twist_mux, Livox) · BT XMLs · RViz
                            · maps/arena.{pgm,yaml} (reference map) · tools: goto, patrol, seed_amcl, particle_relay, save_map
```

Documentation: [protocol](docs/protocol.md) · [hardware](docs/hardware.md) ·
[NUC setup](docs/nuc_setup.md) · [bring-up checklist](docs/bringup.md) · [calibration](docs/calibration.md) ·
[SLAM testing](docs/slam_testing.md)

## Quick start

### Development machine (no car)

```bash
bash scripts/build.sh --full        # build + unit tests + parameter check + e2e + full-stack launch check (~4 min)
```

Try the stack by hand with the simulator:

```bash
source <workspace>/install/setup.bash              # workspace path printed by build.sh
ros2 run omnicar_base fake_mcu --fake-scan        # prints FAKE_MCU_PORT=/dev/pts/N  (car + simulated lidar)
ros2 launch omnicar_bringup mapping.launch.py use_lidar:=false port:=/dev/pts/N teleop:=false rviz:=true
```

### On the NUC

1. Copy the project (`NUC_HOST=user@ip bash scripts/sync_to_nuc.sh`), then
   `bash scripts/setup_nuc.sh --net-iface <iface>` — details: [docs/nuc_setup.md](docs/nuc_setup.md).
2. Build and flash the firmware in Keil (`firmware/omnicar_f4/README.md`), connect the NUC to
   the board's micro-USB socket.
3. Work through [docs/bringup.md](docs/bringup.md): host-mode sanity → link → wheel signs →
   odometry and safety paths → calibration → lidar → mapping → navigation.

```bash
ros2 launch omnicar_bringup teleop.launch.py                   # keyboard: i/, j/l, shift+U/O/J/L
ros2 launch omnicar_bringup mapping.launch.py imu_topic:=/livox/imu  # build a map
ros2 run omnicar_bringup save_map --install                     # -> maps/arena.{pgm,yaml}
ros2 launch omnicar_bringup navigation.launch.py                # localize on maps/arena.yaml + navigate
ros2 run omnicar_bringup goto 1.0 -2.0 90                       # one goal (x m, y m, yaw deg)
ros2 service call /base_controller/estop std_srvs/srv/SetBool "{data: true}"     # e-stop (latched)
```

Keep the car still until `base_controller` logs `Gyro yaw active` and the bias
(about five seconds on the reference NUC). Check the scan against the map in RViz
and use **2D Pose Estimate** after moving the car by hand. The gyro tracks rotation
while the wheels measure translation.

For mapping with the Mid-360, pass `imu_topic:=/livox/imu` explicitly. For
navigation this is automatic. With the lidar disabled, navigation uses
`/imu/data` if the onboard BMI088 is available. Both costmaps use a 0.4 m inflation radius.

## Reproducing on another car

Reference stack (tested): Ubuntu 22.04, ROS 2 Humble, Nav2 1.1.20, slam_toolbox 2.6.10,
twist_mux 4.3, teleop_twist_keyboard 2.4.1, Livox ROS Driver 2 v1.2.4 + Livox-SDK2,
Python 3.10; firmware: Keil MDK-ARM 5 (ARMCLANG 6) target `pid_control`, or GCC
arm-none-eabi 10.3 for the check build.

1. **Hardware**: parts and wiring — [`docs/hardware.md`](docs/hardware.md). The geometry
   shipped in `config/robot.yaml` is what was measured on the reference car (wheel radius
   0.075 m, wheel centre spacing 0.50 × 0.50 m (half-spans 0.25 m), lidar 0.45 m above the floor, centred, arrow
   forward, footprint half-width 0.34 m). Re-measure your chassis with
   [`docs/calibration.md`](docs/calibration.md).
2. **Firmware**: open the Keil project and flash — [`firmware/omnicar_f4/README.md`](firmware/omnicar_f4/README.md).
3. **NUC**: `bash scripts/setup_nuc.sh --net-iface <iface>` installs the ROS packages, Livox
   driver/SDK, udev rule and `192.168.1.50/24` host address — [`docs/nuc_setup.md`](docs/nuc_setup.md).
   Put your lidar's IP in `config/livox/MID360_config.json` (reference lidar: `192.168.1.173`).
4. **Build & hardware-less tests**: `bash scripts/build.sh --full` (unit tests, protocol
   golden vectors, 279 Nav2 parameter names, fake-MCU end-to-end, simulated mapping →
   localization → Nav2 goal).
5. **Bring-up**: follow [`docs/bringup.md`](docs/bringup.md) on the car: host mode, wheel signs,
   odometry, e-stop/link-loss, calibration, lidar, mapping, navigation.
6. **Map**: the reference map from our car is included as
   `ros2_ws/src/omnicar_bringup/maps/arena.{pgm,yaml}` (`navigation.launch.py` loads it by
   default); build your own with `mapping.launch.py imu_topic:=/livox/imu` + `save_map --install`.

The CI workflow ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs the GCC firmware
protocol test, the Python unit tests and a YAML syntax check on every push.

## Configuration

| file | content |
|------|---------|
| `ros2_ws/src/omnicar_bringup/config/robot.yaml` | **single source of truth** for geometry (wheel radius/positions/signs), limits, lidar pose, scan slab, Nav2 footprint. Shipped values are measured on the reference car — re-measure yours (`docs/calibration.md`). |
| `ros2_ws/src/omnicar_bringup/maps/arena.{pgm,yaml}` | reference occupancy grid from the car (405 × 328 @ 0.05 m); default map of `navigation.launch.py`. |
| `config/nav2_params.yaml` | Nav2 for Humble: AMCL omni motion model, MPPI in `Omni` motion model, DWB fallback, costmaps on `/scan`, velocity smoother with y. Validated by `scripts/check_nav2_params.py`. |
| `config/slam_params.yaml` | slam_toolbox (online async). |
| `config/pointcloud_to_laserscan.yaml`, `config/livox/MID360_config.json` | Mid-360 → `/scan`, lidar/host IPs. |
| `config/twist_mux.yaml` | teleop (priority 100) over navigation (10), e-stop lock (255). |
| `firmware/omnicar_f4/Core/Inc/board_config.h` | firmware timeouts, rpm limit, speed-loop gains. |

Launch arguments of `mapping.launch.py` / `navigation.launch.py` / `teleop.launch.py`:

| argument | default | meaning |
|----------|---------|---------|
| `use_serial` | true | start `serial_bridge` + `base_controller` (false: only the static lidar TF + mux) |
| `use_lidar` | mapping/nav: true | Livox driver + `/scan` projection |
| `port` | `/dev/omnicar` | serial port of the board |
| `imu_topic` | navigation: `auto`, mapping/teleop: `/imu/data` | `auto` selects `/livox/imu` with lidar and `/imu/data` otherwise |
| `holonomic` | true | false: strafing disabled everywhere |
| `map` | `maps/arena.yaml` | navigation: map to localize on |
| `bt` | `nav_bt_omni_mppi.xml` | navigation: behaviour tree (`nav_bt_omni_dwb.xml`, `*_precise.xml`) |
| `slam` | false | navigation: use slam_toolbox instead of AMCL |
| `teleop` / `rviz` | see docs | start the keyboard teleop / RViz |

Topics and services: `/cmd_vel` (in), `/wheel_commands`, `/wheel_feedback` (JointState),
`/odom`, `/joint_states`, `/imu/data`, `/battery_state`, `/diagnostics`, `/estop` (latched Bool),
services `/base_controller/estop` (SetBool) and `/base_controller/reset_odom` (Trigger).

## What was carried over from WarehouseRunner — and what was corrected

Ported: the Nav2 parameter structure (AMCL, costmaps, controller server, behaviour tree
navigation with RoundRobin recovery), the RViz layout, and the helper tools (`seed_amcl`,
`particle_relay`, the patrol idea, now with a waypoint file).

Found and fixed during the port (all of them are "loads fine but does nothing" problems):

* Humble's MPPI takes **`cost_weight`**, not `cost_gain`; `ax_max/ay_max/az_max`, `vy_min`,
  `critical_cost`, `trajectory_header_step` and PathAngleCritic `mode` do not exist in 1.1.20
  — the old YAML's values were silently ignored. Weights are now set deliberately (verified
  against the Humble sources).
* A wrong `plugin_lib_names` entry stops `bt_navigator` from configuring; the list is now
  nav2_bringup's Humble default and `check_nav2_params.py` verifies every library exists.
* The `local_costmap.local_costmap.ros__parameters` key (a dead block in the old file).
* `seed_amcl` publishes best-effort for several seconds (one-shot `/initialpose` is lost).
* `/amcl_pose`, `/diagnostics` are only published on updates; tools must subscribe first.

Not ported: Stanley / PID-pure-pursuit plugins and the docking behaviour tree (sim-only,
differential-drive specific), Gazebo anything.

## SLAM & navigation testing

Everything SLAM needs is provided by `robot.launch.py`; `docs/slam_testing.md` lists the
prerequisites (calibrated geometry, lidar IP) and how to test SLAM on the car or with the
simulated lidar. `docs/bringup.md` has the on-car mapping → save → localization → navigation
checklist; a map built on the reference car is included in `maps/arena.{pgm,yaml}`.

## Notes

* The project folder may live on NTFS. Colcon cannot build there, so `scripts/build.sh`
  symlinks the packages into `~/data/Codes/Ros2/omnicar_ws` (override with `OMNICAR_WS`). On the
  NUC the folder is on Linux and `ros2_ws` is built in place. If you keep the project in git on
  NTFS use `git config core.fileMode false`.
* Licences: own code Apache-2.0 (see `LICENSE`); third-party components keep their own
  licences — see [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) (STM32 CMSIS Apache-2.0,
  STM32F4 HAL BSD-3-Clause / ST terms, ST USB device library under ST's Ultimate Liberty
  licence, Nav2-derived launch/BT structure Apache-2.0).
