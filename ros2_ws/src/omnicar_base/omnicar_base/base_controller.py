#!/usr/bin/env python3
"""base_controller: kinematics, odometry and safety of the 4-omni-wheel base.

Subscribes
    /cmd_vel          geometry_msgs/Twist         final velocity command (after
                      twist_mux + velocity_smoother)
    /wheel_feedback   sensor_msgs/JointState      measured wheels (serial_bridge)
    imu_topic         sensor_msgs/Imu             gyro, default /imu/data; remap
                      to /livox/imu to use the Mid-360 instead of the BMI088
Publishes
    /wheel_commands   std_msgs/Float32MultiArray  wheel speed targets [rad/s]
    /odom             nav_msgs/Odometry           wheel (+ gyro) odometry
    tf                odom -> base_footprint      the ONLY publisher of this transform
    /joint_states     sensor_msgs/JointState      wheel angles/speeds (logging, RViz)
    /estop            std_msgs/Bool               latched e-stop state (twist_mux lock)
Services
    ~/estop           std_srvs/SetBool            true: ignore /cmd_vel, command zero
    ~/reset_odom      std_srvs/Trigger            set the odometry pose back to zero

All geometry comes from parameters (see omnicar_bringup/config/robot.yaml); see
kinematics.py for the conventions.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from omnicar_base.kinematics import OmniKinematics, YawFusion, default_wheel_poses, integrate_pose, wrap_angle


def _quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class BaseController(Node):

    def __init__(self) -> None:
        super().__init__("base_controller")
        self.declare_parameter("wheel_radius", 0.05)
        # ROS parameters cannot hold nested lists: flat [x, y, angle_deg] * 4.
        self.declare_parameter("wheel_layout", [v for pose in default_wheel_poses(0.20, 0.18) for v in pose])
        self.declare_parameter("wheel_signs", [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter("wheel_names", ["wheel_1_joint", "wheel_2_joint",
                                               "wheel_3_joint", "wheel_4_joint"])
        self.declare_parameter("max_vx", 1.0)
        self.declare_parameter("min_vx", -0.6)
        self.declare_parameter("max_vy", 0.5)
        self.declare_parameter("max_wz", 1.5)
        self.declare_parameter("wheel_speed_limit", 40.0)     # rad/s at the wheel
        self.declare_parameter("min_wheel_speed", 0.3)        # below this a wheel would stall
        self.declare_parameter("cmd_vel_timeout", 0.5)
        # Acceleration limiting of the commanded twist, active in every mode
        # (teleop during mapping does not pass through nav2's velocity_smoother).
        self.declare_parameter("max_accel_xy", 2.5)           # m/s^2
        self.declare_parameter("max_decel_xy", 3.0)           # m/s^2
        self.declare_parameter("max_accel_wz", 3.2)           # rad/s^2
        self.declare_parameter("max_decel_wz", 4.0)           # rad/s^2
        self.declare_parameter("use_imu", True)
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("imu_z_sign", 1.0)
        self.declare_parameter("imu_timeout", 0.1)
        self.declare_parameter("gyro_bias_samples", 200)
        self.declare_parameter("yaw_correction_gain", 0.02)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_joint_states", True)
        self.declare_parameter("pose_covariance_xy", 0.01)
        self.declare_parameter("pose_covariance_yaw", 0.02)
        self.declare_parameter("twist_covariance_lin", 0.01)
        self.declare_parameter("twist_covariance_ang", 0.02)

        gp = self.get_parameter
        self.wheel_names = [str(n) for n in gp("wheel_names").value]
        layout = [float(v) for v in gp("wheel_layout").value]
        if len(layout) != 12:
            raise RuntimeError("wheel_layout must hold 12 numbers (x, y, angle_deg for 4 wheels), got %d"
                               % len(layout))
        self.kin = OmniKinematics(float(gp("wheel_radius").value),
                                  [layout[i:i + 3] for i in range(0, 12, 3)],
                                  [float(s) for s in gp("wheel_signs").value])
        if len(self.wheel_names) != len(self.kin.wheel_poses):
            raise RuntimeError("wheel_names must have one entry per wheel_poses entry")
        self.max_vx = float(gp("max_vx").value)
        self.min_vx = float(gp("min_vx").value)
        self.max_vy = float(gp("max_vy").value)
        self.max_wz = float(gp("max_wz").value)
        self.wheel_speed_limit = float(gp("wheel_speed_limit").value)
        self.min_wheel_speed = float(gp("min_wheel_speed").value)
        self.cmd_vel_timeout = float(gp("cmd_vel_timeout").value)
        self.accel_xy = float(gp("max_accel_xy").value)
        self.decel_xy = float(gp("max_decel_xy").value)
        self.accel_wz = float(gp("max_accel_wz").value)
        self.decel_wz = float(gp("max_decel_wz").value)
        self.use_imu = bool(gp("use_imu").value)
        self.imu_z_sign = float(gp("imu_z_sign").value)
        self.imu_timeout = float(gp("imu_timeout").value)
        self.odom_frame_id = str(gp("odom_frame_id").value)
        self.base_frame_id = str(gp("base_frame_id").value)
        self.publish_tf = bool(gp("publish_tf").value)
        self.publish_joint_states = bool(gp("publish_joint_states").value)
        self.cov_xy = float(gp("pose_covariance_xy").value)
        self.cov_yaw = float(gp("pose_covariance_yaw").value)
        self.cov_lin = float(gp("twist_covariance_lin").value)
        self.cov_ang = float(gp("twist_covariance_ang").value)

        self.pub_wheels = self.create_publisher(Float32MultiArray, "wheel_commands", 10)
        self.pub_odom = self.create_publisher(Odometry, "odom", 20)
        self.pub_js = self.create_publisher(JointState, "joint_states", 20)
        self.pub_estop = self.create_publisher(Bool, "estop", 5)
        self.tf_bc = TransformBroadcaster(self)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(JointState, "wheel_feedback", self._on_wheel_feedback, 20)
        if self.use_imu:
            self.create_subscription(Imu, str(gp("imu_topic").value), self._on_imu,
                                     rclpy.qos.qos_profile_sensor_data)
        self.create_service(SetBool, "~/estop", self._on_estop)
        self.create_service(Trigger, "~/reset_odom", self._on_reset_odom)

        self.fusion = YawFusion(correction_gain=float(gp("yaw_correction_gain").value),
                                bias_samples=int(gp("gyro_bias_samples").value),
                                gyro_scale=self.imu_z_sign)

        self._cmd = None                 # [vx, vy, wz]
        self._cmd_time = None            # rclpy Time
        self._estop = False
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._yaw_wheel = 0.0            # wheel reference, rebased on IMU loss
        self._last_stamp = None
        self._imu_rate = 0.0
        self._imu_time = None
        self._using_gyro = False
        self._last_twist = (0.0, 0.0, 0.0)
        self._last_dt = 0.0
        self._ramp_twist = (0.0, 0.0, 0.0)       # acceleration-limited command
        self._warned_names = False

        self.create_timer(0.2, self._publish_estop)

        self.get_logger().info(
            "base_controller: %d wheels R=%.3f, limits vx[%.2f, %.2f] vy ±%.2f wz ±%.2f, imu=%s"
            % (len(self.wheel_names), self.kin.wheel_radius, self.min_vx, self.max_vx,
               self.max_vy, self.max_wz, str(gp("imu_topic").value) if self.use_imu else "off"))

    # ------------------------------------------------------------------ input
    def _on_cmd_vel(self, msg: Twist) -> None:
        vx, vy, wz = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        if any(math.isnan(v) or math.isinf(v) for v in (vx, vy, wz)):
            self.get_logger().warning("cmd_vel contains NaN/Inf, ignored", throttle_duration_sec=2.0)
            return
        self._cmd = (vx, vy, wz)
        self._cmd_time = self.get_clock().now()

    def _on_imu(self, msg: Imu) -> None:
        if not math.isfinite(msg.angular_velocity.z):
            return
        self._imu_rate = float(msg.angular_velocity.z)
        self._imu_time = self.get_clock().now()

    def _on_estop(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self._estop = bool(request.data)
        response.success = True
        message = "E-STOP engaged: cmd_vel ignored until released" if self._estop else "E-STOP released"
        response.message = message
        # One logging call site must keep one severity (rclpy rule), hence two lines.
        if self._estop:
            self.get_logger().warning(message)
        else:
            self.get_logger().info(message)
        self._publish_estop()
        return response

    def _on_reset_odom(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._x = self._y = self._yaw = self._yaw_wheel = 0.0
        self.fusion.reset()
        self._last_stamp = None
        response.success = True
        response.message = "odometry pose reset to zero"
        self.get_logger().info(response.message)
        return response

    def _publish_estop(self) -> None:
        msg = Bool()
        msg.data = self._estop
        self.pub_estop.publish(msg)      # repeated at 5 Hz so twist_mux always sees the state

    # ------------------------------------------------------------- odometry
    def _wheel_order(self, names) -> list:
        if not names or list(names) == self.wheel_names:
            return list(range(len(self.wheel_names)))
        try:
            return [list(names).index(n) for n in self.wheel_names]
        except ValueError:
            if not self._warned_names:
                self.get_logger().warning(
                    "wheel_feedback names %s do not match %s: assuming the same order"
                    % (list(names), self.wheel_names))
                self._warned_names = True
            return list(range(len(self.wheel_names)))

    def _on_wheel_feedback(self, msg: JointState) -> None:
        n = len(self.wheel_names)
        if len(msg.velocity) < n or len(msg.position) < n:
            self.get_logger().warning("wheel_feedback is too short (%d)" % len(msg.velocity),
                                      throttle_duration_sec=2.0)
            return
        order = self._wheel_order(msg.name)
        wheels = [float(msg.velocity[i]) for i in order]
        positions = [float(msg.position[i]) for i in order]

        # header.stamp is a builtin_interfaces/Time message: convert before doing arithmetic
        stamp_msg = msg.header.stamp
        if stamp_msg.sec > 0 or stamp_msg.nanosec > 0:
            stamp = Time.from_msg(stamp_msg)
        else:
            stamp_msg = self.get_clock().now().to_msg()
            stamp = Time.from_msg(stamp_msg)
        if self._last_stamp is not None:
            dt = (stamp - self._last_stamp).nanoseconds * 1e-9
        else:
            dt = 0.0
        self._last_stamp = stamp
        self._last_dt = dt if 0.0 < dt < 0.5 else 0.0

        vx, vy, wz_wheel = self.kin.wheels_to_body(wheels)

        if 0.0 < dt < 0.5:
            yaw_prev = self._yaw
            imu_fresh = (self.use_imu and self._imu_time is not None
                         and (self.get_clock().now() - self._imu_time).nanoseconds * 1e-9 < self.imu_timeout)
            if imu_fresh:
                stationary = max(abs(w) for w in wheels) < 0.1
                self._yaw_wheel += wz_wheel * dt
                self._yaw = self.fusion.update(self._imu_rate, self._yaw_wheel, dt,
                                               stationary=stationary)
            else:
                self._yaw = self.fusion.follow_wheels(yaw_prev, wz_wheel, dt)
                self._yaw_wheel = self._yaw
                if self.use_imu:
                    self.get_logger().warning("No fresh IMU, using wheel yaw", throttle_duration_sec=5.0)
            using_gyro = imu_fresh and self.fusion.initialized
            if using_gyro and not self._using_gyro:
                self.get_logger().info("Gyro yaw active, bias %.5f rad/s" % self.fusion.bias)
            self._using_gyro = using_gyro
            wz_used = wrap_angle(self._yaw - yaw_prev) / dt
            # integrate_pose already rotates through this interval.
            self._x, self._y, _ = integrate_pose(self._x, self._y, yaw_prev, vx, vy, wz_used, dt)
            self._last_twist = (vx, vy, wz_used)
        elif dt >= 0.5:
            self.get_logger().warning("wheel_feedback gap of %.2f s: odometry continued" % dt,
                                      throttle_duration_sec=5.0)

        self._publish_odom(stamp_msg)
        if self.publish_joint_states:
            js = JointState()
            js.header.stamp = stamp_msg
            js.name = list(self.wheel_names)
            js.position = positions
            js.velocity = wheels
            self.pub_js.publish(js)
        self._publish_wheel_commands()

    def _publish_odom(self, stamp_msg) -> None:
        vx, vy, wz = self._last_twist
        odom = Odometry()
        odom.header.stamp = stamp_msg
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = _quat_from_yaw(self._yaw)
        cxy, cyaw, cl, ca = self.cov_xy, self.cov_yaw, self.cov_lin, self.cov_ang
        odom.pose.covariance = [cxy, 0.0, 0.0, 0.0, 0.0, 0.0,
                                0.0, cxy, 0.0, 0.0, 0.0, 0.0,
                                0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                                0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                                0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                                0.0, 0.0, 0.0, 0.0, 0.0, cyaw]
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = [cl, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, cl, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, ca]
        self.pub_odom.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp_msg
            tf.header.frame_id = self.odom_frame_id
            tf.child_frame_id = self.base_frame_id
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.translation.z = 0.0
            tf.transform.rotation = _quat_from_yaw(self._yaw)
            self.tf_bc.sendTransform(tf)

    # ---------------------------------------------------------------- commands
    def _limit_accel(self, vx: float, vy: float, wz: float):
        """Slew-rate limit the commanded twist towards (vx, vy, wz)."""
        lvx, lvy, lwz = self._ramp_twist
        dt = self._last_dt
        if dt <= 0.0:
            return vx, vy, wz
        dvx, dvy = vx - lvx, vy - lvy
        d = math.hypot(dvx, dvy)
        lim = self.decel_xy if math.hypot(vx, vy) < math.hypot(lvx, lvy) else self.accel_xy
        if d > lim * dt and d > 0.0:
            dvx *= lim * dt / d
            dvy *= lim * dt / d
        lim_w = self.decel_wz if abs(wz) < abs(lwz) else self.accel_wz
        dwz = max(-lim_w * dt, min(lim_w * dt, wz - lwz))
        self._ramp_twist = (lvx + dvx, lvy + dvy, lwz + dwz)
        return self._ramp_twist

    def _publish_wheel_commands(self) -> None:
        """Called on every feedback sample (~100 Hz) so commands never go stale."""
        n = len(self.wheel_names)
        now = self.get_clock().now()
        cmd = None
        if not self._estop and self._cmd is not None:
            age = (now - self._cmd_time).nanoseconds * 1e-9
            if age < self.cmd_vel_timeout:
                cmd = self._cmd
            elif age - self.cmd_vel_timeout < 0.2:
                self.get_logger().info("cmd_vel timed out (%.2f s): stopping" % age, throttle_duration_sec=1.0)

        if cmd is None:
            # e-stop or lost /cmd_vel: stop now, and restart from rest next time.
            self._ramp_twist = (0.0, 0.0, 0.0)
            wheels = [0.0] * n
        else:
            vx = max(self.min_vx, min(self.max_vx, cmd[0]))
            vy = 0.0 if self.max_vy <= 0.0 else max(-self.max_vy, min(self.max_vy, cmd[1]))
            wz = max(-self.max_wz, min(self.max_wz, cmd[2]))
            vx, vy, wz = self._limit_accel(vx, vy, wz)
            wheels = self.kin.body_to_wheels(vx, vy, wz)
            peak = max(abs(w) for w in wheels)
            if peak > self.wheel_speed_limit:
                scale = self.wheel_speed_limit / peak     # keep the motion direction
                wheels = [w * scale for w in wheels]
            wheels = [0.0 if abs(w) < self.min_wheel_speed else float(w) for w in wheels]

        msg = Float32MultiArray()
        msg.data = [float(w) for w in wheels]
        self.pub_wheels.publish(msg)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = BaseController()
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
