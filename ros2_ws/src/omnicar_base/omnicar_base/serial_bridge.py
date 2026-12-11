#!/usr/bin/env python3
"""serial_bridge: USB CDC link between ROS 2 and the base controller firmware.

Subscribes
    /wheel_commands   std_msgs/Float32MultiArray   wheel speed targets [rad/s],
                      wheel i == motor i (see kinematics.py)
Publishes
    /wheel_feedback   sensor_msgs/JointState       measured wheel position [rad],
                      velocity [rad/s]
    /imu/data         sensor_msgs/Imu              BMI088 gyro, frame base_footprint (no orientation,
                      only while the firmware reports IMU_OK)
    /battery_state    sensor_msgs/BatteryState     battery voltage
    /diagnostics      diagnostic_msgs/DiagnosticArray

Wire format: docs/protocol.md.  The node never blocks: a reader thread parses
STATUS frames and publishes them, a timer sends CMD frames at ``cmd_rate``.
If no STATUS arrives for ``link_timeout`` seconds the MCU is declared offline
and command sending stops (the firmware then applies its own 300 ms timeout).
"""

import threading
import time

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Float32MultiArray

try:
    import serial
except ImportError:  # pragma: no cover - reported at runtime instead of import time
    serial = None

from omnicar_base import protocol as proto
from omnicar_base.kinematics import rad_s_to_rpm, rpm_to_rad_s, ticks_to_rad


class SerialBridge(Node):

    def __init__(self) -> None:
        super().__init__("serial_bridge")
        self.declare_parameter("port", "/dev/omnicar")
        self.declare_parameter("baud", 115200)              # irrelevant for USB CDC
        self.declare_parameter("wheel_names", ["wheel_1_joint", "wheel_2_joint",
                                               "wheel_3_joint", "wheel_4_joint"])
        self.declare_parameter("cmd_rate", 50.0)            # CMD frames per second
        self.declare_parameter("command_timeout", 0.5)      # /wheel_commands older than this -> stop
        self.declare_parameter("link_timeout", 0.3)         # no STATUS for this long -> MCU offline
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("imu_frame_id", "base_footprint")   # no URDF: use a frame that exists
        self.declare_parameter("gyro_covariance", 1e-4)
        self.declare_parameter("reconnect_min", 0.5)
        self.declare_parameter("reconnect_max", 5.0)
        self.declare_parameter("low_battery_v", 20.0)

        gp = self.get_parameter
        self.port = gp("port").value
        self.baud = int(gp("baud").value)
        self.wheel_names = [str(n) for n in gp("wheel_names").value]
        self.cmd_rate = float(gp("cmd_rate").value)
        self.command_timeout = float(gp("command_timeout").value)
        self.link_timeout = float(gp("link_timeout").value)
        self.publish_imu = bool(gp("publish_imu").value)
        self.imu_frame_id = str(gp("imu_frame_id").value)
        self.gyro_cov = float(gp("gyro_covariance").value)
        self.reconnect_min = float(gp("reconnect_min").value)
        self.reconnect_max = float(gp("reconnect_max").value)
        self.low_battery_v = float(gp("low_battery_v").value)

        self.pub_feedback = self.create_publisher(JointState, "wheel_feedback", 20)
        self.pub_imu = self.create_publisher(Imu, "imu/data", 20)
        self.pub_battery = self.create_publisher(BatteryState, "battery_state", 5)
        self.pub_diag = self.create_publisher(DiagnosticArray, "diagnostics", 5)
        self.create_subscription(Float32MultiArray, "wheel_commands", self._on_wheel_commands, 10)

        self._ser = None
        self._rx_buf = bytearray()
        self._alive = True
        self._cmd_seq = 0
        self._cmd = None                     # latest /wheel_commands
        self._cmd_time = 0.0
        self._cmd_count = 0
        self._tx_count = 0
        self._tx_errors = 0
        self._lock = threading.Lock()

        # link statistics (written by the reader thread, read by the diagnostics timer)
        self._last_status = None
        self._last_status_time = 0.0
        self._rx_frames = 0
        self._rx_bytes = 0
        self._rx_crc_errors = 0
        self._rx_frames_window = 0
        self._rx_rate = 0.0
        self._connected_since = 0.0
        self._reconnects = 0
        self._last_error = ""
        self._open_error_reported = False

        period = 1.0 / max(1.0, self.cmd_rate)
        self.create_timer(period, self._send_cmd)
        self.create_timer(1.0, self._publish_diagnostics)

        self._thread = threading.Thread(target=self._reader_loop, name="serial_reader", daemon=True)
        self._thread.start()
        self.get_logger().info(
            "serial_bridge: port=%s, %d wheels, cmd %.0f Hz" % (self.port, len(self.wheel_names), self.cmd_rate))

    # --------------------------------------------------------------- lifecycle
    def destroy_node(self) -> None:
        self._alive = False
        try:
            self._close()
        finally:
            super().destroy_node()

    def _close(self) -> None:
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001 - nothing useful to do when closing fails
                pass

    def _open(self) -> bool:
        if serial is None:
            self._last_error = "pyserial is not installed (python3-serial)"
            if not self._open_error_reported:
                self.get_logger().error(self._last_error)
                self._open_error_reported = True
            return False
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.1,
                                rtscts=False, dsrdtr=False, exclusive=True)
        except (serial.SerialException, OSError, ValueError) as exc:
            self._last_error = str(exc)
            if not self._open_error_reported:
                self.get_logger().error("cannot open %s: %s (retrying)" % (self.port, exc))
                self._open_error_reported = True
            return False
        ser.reset_input_buffer()
        self._ser = ser
        self._connected_since = time.monotonic()
        self.get_logger().info("connected to %s" % self.port)
        return True

    # ---------------------------------------------------------------- reading
    def _reader_loop(self) -> None:
        backoff = self.reconnect_min
        while self._alive and rclpy.ok():
            if self._ser is None:
                if not self._open():
                    time.sleep(backoff)
                    backoff = min(self.reconnect_max, backoff * 1.5)
                    continue
                backoff = self.reconnect_min
            try:
                waiting = self._ser.in_waiting
                data = self._ser.read(waiting if waiting > 0 else 1)
            except Exception as exc:  # noqa: BLE001 - any failure means "link lost"
                if self._alive:
                    self.get_logger().warning("link lost: %s" % exc)
                self._reconnects += 1
                self._close()
                self._rx_buf.clear()
                continue
            if data:
                self._rx_bytes += len(data)
                self._rx_buf += data
                self._parse()

    def _parse(self) -> None:
        """Extract all complete STATUS frames currently in the buffer.

        USB may deliver several frames in one burst. Their true sampling times
        are reconstructed from the MCU clock: the last frame of a burst gets the
        arrival time, earlier ones are shifted back by the mcu_ms difference.
        """
        arrival = self.get_clock().now()
        frames = []
        buf = self._rx_buf
        while True:
            i = buf.find(proto.STATUS_SYNC)
            if i < 0:
                if len(buf) > 1:
                    del buf[:len(buf) - 1]
                break
            if i > 0:
                del buf[:i]
            if len(buf) < proto.STATUS_SIZE:
                break
            frame = bytes(buf[:proto.STATUS_SIZE])
            status = proto.unpack_status(frame)
            del buf[:proto.STATUS_SIZE]
            if status is None:
                self._rx_crc_errors += 1
                # resync from i+1: keep the byte after the header
                buf[:0] = frame[1:2]
                continue
            frames.append(status)

        if not frames:
            return
        latest_ms = frames[-1].mcu_ms
        for st in frames:
            dm = (latest_ms - st.mcu_ms) & 0xFFFFFFFF
            if dm > 0x80000000:
                dm = 0
            stamp = arrival.nanoseconds - int(dm) * 1000000
            self._on_status(st, stamp)
        self._rx_frames += len(frames)
        self._rx_frames_window += len(frames)
        self._last_status_time = time.monotonic()

    # ---------------------------------------------------------------- events
    def _on_status(self, st: proto.Status, stamp_ns: int) -> None:
        if not self._alive:
            return
        self._last_status = st
        sec, nanosec = divmod(stamp_ns, 1000000000)

        js = JointState()
        js.header.stamp.sec = sec
        js.header.stamp.nanosec = nanosec
        js.name = list(self.wheel_names)
        js.position = [float(v) for v in ticks_to_rad(st.ticks)]
        js.velocity = [float(v) for v in rpm_to_rad_s(st.rpm)]
        js.effort = [0.0] * len(js.name)
        self.pub_feedback.publish(js)

        if self.publish_imu and st.has(proto.ST_IMU_OK):
            imu = Imu()
            imu.header.stamp.sec = sec
            imu.header.stamp.nanosec = nanosec
            imu.header.frame_id = self.imu_frame_id
            w = [proto.GyroDpsToRadPerS(v) for v in st.gyro]
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = w
            imu.orientation_covariance[0] = -1.0                      # no orientation estimate
            imu.linear_acceleration_covariance[0] = -1.0               # no accelerometer data
            c = self.gyro_cov
            imu.angular_velocity_covariance = [c, 0.0, 0.0, 0.0, c, 0.0, 0.0, 0.0, c]
            self.pub_imu.publish(imu)

        bat = BatteryState()
        bat.header.stamp.sec = sec
        bat.header.stamp.nanosec = nanosec
        bat.voltage = st.vbat_mv / 1000.0
        bat.present = True
        bat.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        bat.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        bat.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        # Simple 6S LiPo model used only for display: 25.2 V full, 19.8 V empty.
        bat.percentage = max(0.0, min(1.0, (bat.voltage - 19.8) / (25.2 - 19.8)))
        self.pub_battery.publish(bat)

    def _on_wheel_commands(self, msg: Float32MultiArray) -> None:
        if len(msg.data) != len(self.wheel_names):
            self.get_logger().warning(
                "wheel_commands has %d entries, expected %d" % (len(msg.data), len(self.wheel_names)),
                throttle_duration_sec=2.0)
            return
        with self._lock:
            self._cmd = [float(v) for v in msg.data]
            self._cmd_time = time.monotonic()
            self._cmd_count += 1

    # ---------------------------------------------------------------- writing
    @property
    def mcu_online(self) -> bool:
        return (time.monotonic() - self._last_status_time) < self.link_timeout

    def _send_cmd(self) -> None:
        if self._ser is None or not self.mcu_online:
            return                      # the firmware's own timeout brakes the motors
        now = time.monotonic()
        with self._lock:
            cmd, t = self._cmd, self._cmd_time
        fresh = cmd is not None and (now - t) < self.command_timeout
        if fresh:
            rpm = [max(-proto.ROTOR_RPM_LIMIT, min(proto.ROTOR_RPM_LIMIT, int(round(float(v)))))
                   for v in rad_s_to_rpm(cmd)]          # the firmware clamps again
            flags = proto.CMD_FLAG_ENABLE
        else:
            rpm, flags = [0, 0, 0, 0], 0       # stale command: brake (enable = 0)
        self._cmd_seq = (self._cmd_seq + 1) & 0xFF
        frame = proto.pack_cmd(self._cmd_seq, flags, rpm)
        try:
            self._ser.write(frame)
            self._tx_count += 1
        except Exception as exc:  # noqa: BLE001
            self._tx_errors += 1
            self._last_error = "write failed: %s" % exc
            self._close()

    # ----------------------------------------------------------- diagnostics
    def _publish_diagnostics(self) -> None:
        st = self._last_status
        online = self.mcu_online
        self._rx_rate = float(self._rx_frames_window)
        self._rx_frames_window = 0
        vbat = (st.vbat_mv / 1000.0) if st is not None else 0.0

        level = DiagnosticStatus.OK
        message = "OK"
        if self._ser is None:
            level, message = DiagnosticStatus.ERROR, "not connected: %s" % (self._last_error or "no device")
        elif not online:
            level, message = DiagnosticStatus.ERROR, "no STATUS frames from the MCU"
        elif vbat < self.low_battery_v:
            level, message = DiagnosticStatus.WARN, "battery low"
        elif st is not None and (st.has(proto.ST_CAN_FAULT) or st.has(proto.ST_RC_MODE)):
            level, message = DiagnosticStatus.WARN, "MCU reports a warning"

        status = DiagnosticStatus()
        status.name = "omnicar_base/serial_bridge"
        status.level = level
        status.message = message
        status.hardware_id = "omnicar-mcu"
        kv = [
            KeyValue(key="port", value=self.port),
            KeyValue(key="connected", value=str(self._ser is not None)),
            KeyValue(key="mcu_online", value=str(online)),
            KeyValue(key="status_rate_hz", value="%.1f" % self._rx_rate),
            KeyValue(key="rx_frames", value=str(self._rx_frames)),
            KeyValue(key="rx_bytes", value=str(self._rx_bytes)),
            KeyValue(key="crc_errors", value=str(self._rx_crc_errors)),
            KeyValue(key="tx_frames", value=str(self._tx_count)),
            KeyValue(key="tx_errors", value=str(self._tx_errors)),
            KeyValue(key="reconnects", value=str(self._reconnects)),
            KeyValue(key="cmd_timeout", value=str(not (self._cmd is not None and
                                                       (time.monotonic() - self._cmd_time) < self.command_timeout))),
        ]
        if st is not None:
            kv += [
                KeyValue(key="vbat_v", value="%.2f" % vbat),
                KeyValue(key="mcu_flags", value="0x%02X" % st.flags),
                KeyValue(key="rc_online", value=str(st.has(proto.ST_RC_ONLINE))),
                KeyValue(key="rc_mode", value=str(st.has(proto.ST_RC_MODE))),
                KeyValue(key="mcu_cmd_timeout", value=str(st.has(proto.ST_CMD_TIMEOUT))),
                KeyValue(key="imu_ok", value=str(st.has(proto.ST_IMU_OK))),
                KeyValue(key="can_fault", value=str(st.has(proto.ST_CAN_FAULT))),
                KeyValue(key="motors_enabled", value=str(st.has(proto.ST_MOTORS_ENABLED))),
                KeyValue(key="host_port_open", value=str(st.has(proto.ST_PORT_OPEN))),
                KeyValue(key="usb_configured", value=str(st.has(proto.ST_USB_CONFIG))),
                KeyValue(key="motor_temp_c", value=" ".join("%d" % t for t in st.temp)),
            ]
        status.values = kv

        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.pub_diag.publish(msg)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
