# Base controller protocol v1

Normative specification of the link between the Intel NUC (ROS 2) and the
RoboMaster Type-C board firmware. Implementations:

* firmware: `firmware/omnicar_f4/Core/Src/protocol.c` (+ `host_link.c`, USB CDC transport)
* ROS 2: `ros2_ws/src/omnicar_base/omnicar_base/protocol.py` (+ `serial_bridge.py`)
* both are checked against the same golden vectors in
  `ros2_ws/src/omnicar_base/test/test_protocol.py` and
  `firmware/omnicar_f4/tests/host/test_protocol.c`.

## Transport

USB full-speed CDC (virtual COM port) between the NUC and the board's micro-USB
socket. On Linux the board appears as `/dev/ttyACM0` and, with the udev rule
installed, as `/dev/omnicar`. Baud rate / parity settings are irrelevant for USB.

* VID:PID `0483:5740`, serial string `OMNICAR-TYPEC-0001` (from `USB_DEVICE/App/usbd_desc.c`).
* Host → board: CMD frames, 20 … 50 Hz (default 50 Hz).
* Board → host: STATUS frames at 100 Hz, always (even when no command arrives), so the host
  can detect a dead link.
* If the host application closes the port, DTR drops and the board reports it (STATUS flag
  `PORT_OPEN = 0`).

## Framing

All multi-byte fields are **little-endian** and packed byte-wise (no padding).
Checksum: **CRC16-CCITT-FALSE** (poly `0x1021`, init `0xFFFF`, no reflection, no final XOR;
check value of the ASCII string `123456789` is `0x29B1`) over every byte of the frame before
the CRC field. The CRC is transmitted low byte first.

Parser rule: keep a sliding window of one frame length. If the window starts with the header
but the CRC fails, drop the **oldest** byte and continue (rescan from *i+1*), because the header
pattern also occurs inside int16 payloads.

## CMD frame (NUC → board), 14 bytes

| offset | size | field    | type | meaning |
|-------:|-----:|----------|------|---------|
| 0      | 1    | sync0    | u8   | `0xAA` |
| 1      | 1    | sync1    | u8   | `0x55` |
| 2      | 1    | seq      | u8   | sequence counter, wraps |
| 3      | 1    | flags    | u8   | bit0 `ENABLE` = 1: apply the targets; 0: force all targets to zero |
| 4      | 8    | rpm[4]   | i16  | wheel speed targets in **rotor rpm**, wheel *i* = motor *i* = CAN id `0x200 + i` |
| 12     | 2    | crc16    | u16  | over bytes 0 … 11 |

"Rotor rpm" is the unit of the C620 feedback and command words (the motor's rotor, before the
3591/187 ≈ 19.2 gear ratio; the M3508 reaches ≈ 9300 rotor rpm without load). The board clamps
every target to ±9000 rpm.

## STATUS frame (board → NUC), 47 bytes

| offset | size | field         | type | meaning |
|-------:|-----:|---------------|------|---------|
| 0      | 1    | sync0         | u8   | `0x55` |
| 1      | 1    | sync1         | u8   | `0xAA` |
| 2      | 1    | seq           | u8   | sequence counter |
| 3      | 1    | flags         | u8   | see below |
| 4      | 8    | rpm[4]        | i16  | measured rotor rpm (C620 feedback, ~1 kHz, sampled for this frame) |
| 12     | 16   | ticks[4]      | i32  | accumulated rotor encoder ticks, 8192 per rotor revolution |
| 28     | 6    | gyro[3]       | i16  | BMI088 raw x, y, z; 16.384 LSB per deg/s (±2000 deg/s); 0 if no IMU |
| 34     | 2    | vbat_mv       | u16  | battery voltage in mV (ADC on PF10, divider 200k/22k) |
| 36     | 4    | temp[4]       | i8   | C620 temperatures in °C |
| 40     | 1    | last_cmd_seq  | u8   | `seq` of the last accepted CMD, `0xFF` if none since reset |
| 41     | 4    | mcu_ms        | u32  | board uptime in ms at the time of the snapshot (`HAL_GetTick`, wraps after 49.7 days) |
| 45     | 2    | crc16         | u16  | over bytes 0 … 44 |

### STATUS flag bits

| bit | name            | meaning |
|----:|-----------------|---------|
| 0   | `RC_ONLINE`     | a DR16 remote is sending frames (always 0 on this car) |
| 1   | `RC_MODE`       | 1: the remote sticks command the motors; 0: the host (USB) commands them (always 0 on this car) |
| 2   | `CMD_TIMEOUT`   | the host stopped sending valid CMD frames (targets are zero) |
| 3   | `IMU_OK`        | the BMI088 answered and the gyro data is valid |
| 4   | `CAN_FAULT`     | a motor stopped sending feedback, the CAN bus is in bus-off, or frames could not be queued |
| 5   | `MOTORS_ENABLED`| wheel targets are being applied (not stopped / faulted / in a mode change) |
| 6   | `PORT_OPEN`     | the host application has the port open (DTR asserted) |
| 7   | `USB_CONFIG`    | the USB device is enumerated and configured |

## Timing and safety behaviour of the board

| situation | reaction |
|-----------|----------|
| valid CMD with `ENABLE`, younger than 300 ms | the four targets drive the speed loops (100 Hz) |
| CMD with `ENABLE = 0`, or no CMD for 300 ms (up to +100 ms) | hold zero wheel speed (speed loops brake) |
| no CMD for more than 400 ms | release the motors (zero current) and reset the controllers |
| a target beyond ±9000 rotor rpm | clamped |
| command source | **always the host** — this car has no DR16, the remote override is compiled out (`BOARD_USE_REMOTE = 0`) |
| mode change (5 identical switch readings ≈ 50 ms) | 50 ms of zero motion, controllers reset |
| motor feedback missing for 200 ms / bus-off | motors released until the bus is healthy again |

## Conversions (ROS side)

* wheel angular speed [rad/s] = rotor rpm · 2π / 60 / 19.2032 (3591/187)
* wheel angle [rad] = ticks · 2π / 8192 / 19.2032
* gyro rate [rad/s] = raw / 16.384 · π / 180

## Golden vectors

```
CMD    seq=1   flags=1 rpm=[300,-120,0,450]      AA 55 01 01 2C 01 88 FF 00 00 C2 01 5E 70
CMD    seq=127 flags=0 rpm=[-32768,32767,-1,1]   AA 55 7F 00 00 80 FF 7F FF FF 01 00 A4 7C
STATUS seq=42  flags=0x81 rpm=[100,-200,300,-400] ticks=[1,-2,100000,-100000] gyro=[16,-32,492]
       vbat=23950 mV temp=[21,22,23,24] last_cmd_seq=42 mcu_ms=0x00123456
       55 AA 2A 81 64 00 38 FF 2C 01 70 FE 01 00 00 00 FE FF FF FF A0 86 01 00 60 79 FE FF
       10 00 E0 FF EC 01 8E 5D 15 16 17 18 2A 56 34 12 00 FF FF
```
