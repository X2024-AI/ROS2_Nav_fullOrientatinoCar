# omnicar_f4 — base controller firmware

RoboMaster Development Board Type C (STM32F407IGH6) + 4 × M3508/C620. This is the
`fullOrientationCar` firmware from `SchoolRobotCompePrac1` extended with:

* **USB CDC host link** (`USB_DEVICE/`, ST USB device library in `Middlewares/`) — protocol in
  `docs/protocol.md`: `protocol.c` (framing, CRC, parser, clamp) and `host_link.c` (ring
  buffer, telemetry snapshot, 100 Hz STATUS frames).
* **Mode logic** in `main.c`: the NUC always commands the car over USB — this car has no
  DR16 (`BOARD_USE_REMOTE = 0`); the remote override and the legacy stick mixer stay in the
  code. Host command timeout → brake → coast.
* **BMI088 gyro** over SPI1 (`bmi088.c`), sampled at 1 kHz, averaged per STATUS frame.
* **Battery ADC** (`battery.c`, ADC3 channel 8 on PF10).
* **CAN hardening** (`can.c`): automatic bus-off recovery and retransmission enabled, motor
  feedback watchdog → `CAN_FAULT`.
* **Speed-loop fixes** (`pid.c/h`, `main.c`): no 15 rpm deadband, integral-term clamp,
  derivative on measurement, identical gains for all four motors, PID reset on stop,
  fixed `SW_UP` fall-through, motor feedback first-frame guard.
* **Clock**: HSE 12 MHz crystal (as DJI's template) with `PLLQ = 7` → 48 MHz USB clock.

Tunables: `Core/Inc/board_config.h` (timeouts, rpm limit, PID gains, debug motor disable).

## Build and flash (primary: Keil µVision on Windows)

Open `MDK-ARM/fullOrientationCar.uvprojx`, select target **pid_control**, *Rebuild*, flash
with the J-Link (settings in `MDK-ARM/JLinkSettings.ini`). Output: `MDK-ARM/pid_control/pid_control.hex`.

The `.ioc` was kept in sync by hand (USB_OTG_FS device, USB_DEVICE CDC, HSE clock tree); the
new code lives in its own modules and `USER CODE` sections, so a CubeMX regeneration keeps it.

## Linux check build (optional)

```bash
# toolchain, no root needed: Ubuntu's cross compiler unpacked into the user cache
mkdir -p /tmp/armtc && cd /tmp/armtc
apt-get download gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev
mkdir -p ~/.cache/arm-none-eabi-ubuntu && for d in *.deb; do dpkg -x "$d" ~/.cache/arm-none-eabi-ubuntu; done
# (or: sudo apt install gcc-arm-none-eabi and pass TOOLS=/usr)
make -C firmware/omnicar_f4/gcc            # -> gcc/build/omnicar_f4.{elf,bin}, size report
make -C firmware/omnicar_f4/tests/host run # protocol golden vectors with the host compiler
```

Result of the last run: all new/modified sources compile with `-Wall -Wextra -Werror`;
FLASH ≈ 28 kB (2.7 %), RAM ≈ 6.9 kB (6 %).

## Safety features

| feature | behaviour |
|---------|-----------|
| host command timeout | 300 ms → brake 100 ms → release |
| host `ENABLE = 0` | brake (the ROS e-stop uses this) |
| rpm clamp | ±9000 rotor rpm |
| remote override | compiled out (`BOARD_USE_REMOTE 0`); enable only with a DR16 installed |
| motor fault | no feedback for 200 ms / bus-off → release |
| `BOARD_DEBUG_MOTORS_DISABLE` | set to 1 for a first flash: telemetry only |
