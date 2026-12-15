# Hardware

## Parts

| what | model / notes |
|------|---------------|
| Chassis | 4 omni wheels in X configuration, 4 × DJI **M3508** gear motors with **C620** ESCs (CAN1, ids `0x201`–`0x204`) |
| Control board | DJI **RoboMaster Development Board Type C**, STM32F407IGH6 @ 168 MHz |
| Remote | none — the NUC is the only commander (the board's DBUS input stays unused; DR16 support is compiled out) |
| Computer | Intel NUC, Ubuntu 22.04, ROS 2 Humble |
| Lidar | Livox **Mid-360** (Ethernet), non-repetitive scanning, 360° × 59° FOV (−7° … +52° vertical) |
| Peripherals | display, wireless keyboard (keyboard teleop) |
| Battery | 6S LiPo, 24 V nominal (board input range 8–28 V, cut-off 28 V) |

## Wiring

| connection | from | to | notes |
|------------|------|----|-------|
| Base controller | NUC USB-A | board micro-USB socket (PA11 = DM, PA12 = DP) | plain USB data cable. The socket is the STM32's USB OTG FS peripheral — it is **not** a UART bridge; the virtual COM port only exists with this firmware. The board may also be powered from this socket (STM32 only, not the motors) for bench tests. |
| Lidar | NUC Ethernet (RJ45) | Mid-360 | host `192.168.1.50/24`, lidar `192.168.1.173` on the reference car (use the IP on your lidar's label in `config/livox/MID360_config.json`). Gigabit recommended. |
| Motors | board CAN1 | C620 ESCs | CAN H / L, ids 1 … 4 = wheel 1 … 4 |
| Power | battery XT30/XT60 | board XT30 + ESCs | common ground is established through the board/ESC harness |

No UART adapter is needed. (The board's two UART ports, silkscreened UART1/UART2 on the case,
are USART6 and USART1; this project does not use them.)

## Board resources used by this firmware

| peripheral | use | pins |
|------------|-----|------|
| CAN1 | 4 × C620 | PD0 / PD1 |
| USART3 | (unused DBUS input, no remote) | PC11 |
| TIM6 | 1 kHz tick: control loop, gyro sampling | – |
| **USB OTG FS** | host link (CDC) | PA11 / PA12 |
| **SPI1** | **BMI088 gyro** | SCK PB3, MOSI PA7, MISO PB4, gyro chip select PB0 (accelerometer CS PA4 is left high, unused) |
| **ADC3 channel 8** | battery voltage | PF10, divider 200 kΩ / 22 kΩ → V = V_adc × 10.09 |
| SWD | flashing / debugging (J-Link) | PA13 / PA14 |

Clock: the firmware now runs from the board's **12 MHz crystal** (HSE → PLL: 168 MHz core,
PLLQ = 7 → an exact 48 MHz USB clock). Before, it ran on the internal HSI, which cannot clock
USB within spec. Peripheral bus clocks are unchanged (APB1 42 MHz, APB2 84 MHz), so CAN, DBUS
and control timing are the same as before. If the crystal should fail to start the firmware falls
back to HSI (USB then likely does not enumerate).

## Control source and safety paths

The car has **no DR16 remote**: the NUC commands it over USB, always (firmware setting
`BOARD_USE_REMOTE = 0` in `Core/Inc/board_config.h`; the remote override and the legacy stick
mixer stay in the code and can be re-enabled if a DR16 is installed later).

Every one of these brings the car to a stop:

| path | reaction |
|------|----------|
| ROS 2 e-stop: `ros2 service call /base_controller/estop std_srvs/srv/SetBool "{data: true}"` | latched until released with `{data: false}`; also locks the velocity mux |
| keyboard teleop closed / `/cmd_vel` silent for 0.5 s | wheels stop |
| USB cable pulled | board brakes within 300 ms, releases the motors after 400 ms |
| a motor stops answering (CAN) | motors released until the bus is healthy |

For autonomous runs keep a hand on the keyboard or the USB cable; a hardware mains
kill switch is still the better e-stop.

## Livox Mid-360: what the 2D scan can and cannot see

The 3D cloud is projected to one 2D scan (`pointcloud_to_laserscan`, slab
`scan_min_height … scan_max_height` above the floor, from `config/robot.yaml`). With the lidar
mounted upright at height *h*, its lower field of view ends 7° below horizontal, so the floor
is reached at distance `h / tan 7°`, and the 0.10 m lower edge of the slab at
`(h - 0.10) / tan 7°`. On the reference car *h* = 0.45 m (`lidar_z`), i.e. the floor only
beyond ~3.7 m and 0.10 m-high features beyond ~2.9 m — low thresholds, cables or ramps
farther away are invisible. Mounting the lidar lower shrinks that blind zone (0.22 m → floor
at 1.8 m). `scan_max_height: 0.60` and `scan_range_min: 0.30` exclude the ceiling and the
car's own chassis.

Livox frame convention: x forward (arrow on the top cover), y left, z up. Set
`lidar_yaw` in `robot.yaml` so that the arrow points to the car's front, and check in RViz that
the scan turns with the robot and the walls stay put.
