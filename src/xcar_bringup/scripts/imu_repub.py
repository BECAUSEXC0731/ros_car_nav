#!/usr/bin/python3
"""校正 IMU 的 z 轴角速度，补齐缺失的协方差，供 EKF 融合。"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu


class ImuRepub(Node):
    def __init__(self):
        super().__init__('imu_repub')

        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('mirror_mounting', True)
        self.declare_parameter('publish_raw_orientation', False)
        self.declare_parameter('fill_zero_covariance', True)
        self.declare_parameter('orientation_variance', 0.001)  # rad²
        self.declare_parameter('angular_velocity_variance', 0.01)  # (rad/s)²
        self.declare_parameter('restamp', True)
        self.declare_parameter('clock_offset', 0.0)
        # 整圈标定：实际 360°，原始积分约 352.9°。
        self.declare_parameter('gyro_scale', 1.02)

        self.declare_parameter('estimate_gyro_bias', True)
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('stationary_velocity_threshold', 1.0e-3)
        # 无零速指令时，仅在角速度足够小（rad/s）时更新零偏。
        # 默认放宽到 0.40，覆盖 mecanum 约 0.25 rad/s 的陀螺零偏；
        # diff 需要更严格时由 robots.yaml 单独传入 0.05。
        self.declare_parameter('stationary_gyro_threshold', 0.40)
        self.declare_parameter('stationary_delay', 1.0)
        self.declare_parameter('stationary_delay_no_cmd', 3.0)  # 无指令历史时的确认时间（秒）
        self.declare_parameter('cmd_stale_timeout', 5.0)  # 最后一条非零指令失效多久后放弃指令判据
        self.declare_parameter('bias_time_constant', 2.0)  # 零偏滤波时间常数（秒）
        self.declare_parameter('bias_report_period', 5.0)

        self.frame_id_ = self.get_parameter('frame_id').value
        self.mirror_mounting_ = bool(
            self.get_parameter('mirror_mounting').value)
        self.publish_raw_orientation_ = bool(
            self.get_parameter('publish_raw_orientation').value)
        self.fill_zero_ = self.get_parameter('fill_zero_covariance').value
        self.ori_var_ = self.get_parameter('orientation_variance').value
        self.ang_var_ = self.get_parameter('angular_velocity_variance').value
        self.restamp_ = self.get_parameter('restamp').value
        self.clock_offset_ = float(self.get_parameter('clock_offset').value)
        self.gyro_scale_ = self.get_parameter('gyro_scale').value
        self.last_stamp_ = None
        self.last_bias_time_ = None
        self.header_age_sum_ = 0.0
        self.header_age_cnt_ = 0

        self.estimate_bias_ = self.get_parameter('estimate_gyro_bias').value
        self.stationary_vel_thr_ = \
            self.get_parameter('stationary_velocity_threshold').value
        self.stationary_gyro_thr_ = \
            self.get_parameter('stationary_gyro_threshold').value
        self.stationary_delay_ = self.get_parameter('stationary_delay').value
        self.stationary_delay_no_cmd_ = \
            self.get_parameter('stationary_delay_no_cmd').value
        self.cmd_stale_timeout_ = \
            self.get_parameter('cmd_stale_timeout').value
        self.bias_tc_ = self.get_parameter('bias_time_constant').value
        self.bias_report_period_ = self.get_parameter('bias_report_period').value

        self.bias_ = 0.0
        self.bias_ready_ = False
        self.stationary_time_ = 0.0
        self.cmd_vel_stamp_ = None
        self.cmd_vel_linear_x_ = 0.0
        self.cmd_vel_linear_y_ = 0.0
        self.cmd_vel_angular_ = 0.0

        self.get_logger().info(
            f'imu_repub: /imu -> /imu_rotated (frame_id={self.frame_id_}), '
            f'fill_zero_covariance = {self.fill_zero_}, '
            f'estimate_gyro_bias = {self.estimate_bias_}, '
            f'mirror_mounting = {self.mirror_mounting_}, '
            f'clock_offset = {self.clock_offset_:+.3f}s, '
            f'publish_raw_orientation = {self.publish_raw_orientation_}, '
            f'gyro_scale = {self.gyro_scale_}')

        self.pub = self.create_publisher(Imu, 'imu_rotated', qos_profile_sensor_data)
        self.sub = self.create_subscription(
            Imu, 'imu', self.callback, qos_profile_sensor_data)

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.cmd_vel_sub_ = self.create_subscription(
            Twist, cmd_vel_topic, self._cmd_vel_callback, qos_profile_sensor_data)

        if self.estimate_bias_ and self.bias_report_period_ > 0.0:
            self.create_timer(self.bias_report_period_, self._report_bias)

    @staticmethod
    def _is_all_zero(cov):
        return all(v == 0.0 for v in cov)

    def callback(self, msg: Imu):
        now = self.get_clock().now()

        # 先在传感器坐标系中估计并扣除零偏，再缩放和修正安装方向。
        if self.estimate_bias_:
            self._update_gyro_bias(msg.angular_velocity.z)
            msg.angular_velocity.z = (msg.angular_velocity.z - self.bias_) * self.gyro_scale_
        else:
            msg.angular_velocity.z = msg.angular_velocity.z * self.gyro_scale_

        if self.fill_zero_:
            if self._is_all_zero(msg.orientation_covariance):
                msg.orientation_covariance[0] = self.ori_var_
                msg.orientation_covariance[4] = self.ori_var_
                msg.orientation_covariance[8] = self.ori_var_
            if self._is_all_zero(msg.angular_velocity_covariance):
                msg.angular_velocity_covariance[0] = self.ang_var_
                msg.angular_velocity_covariance[4] = self.ang_var_
                msg.angular_velocity_covariance[8] = self.ang_var_

        if self.mirror_mounting_:
            msg.angular_velocity.z = -msg.angular_velocity.z

        msg.header.frame_id = self.frame_id_

        # 默认不提供绝对姿态，协方差首项为 -1 表示该测量不可用。
        if not self.publish_raw_orientation_:
            msg.orientation.x = 0.0
            msg.orientation.y = 0.0
            msg.orientation.z = 0.0
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0

        has_stamp = msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0
        if has_stamp:
            self.header_age_sum_ += (
                now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            self.header_age_cnt_ += 1

        if self.restamp_:
            if has_stamp:
                # 保留采样时刻，只补偿时钟偏移，避免引入传输抖动。
                stamp = Time.from_msg(msg.header.stamp) + Duration(
                    seconds=self.clock_offset_)
            else:
                stamp = now
            if self.last_stamp_ is not None and stamp <= self.last_stamp_:
                stamp = self.last_stamp_ + Duration(nanoseconds=1)
            self.last_stamp_ = stamp
            msg.header.stamp = stamp.to_msg()

        self.pub.publish(msg)

    def _cmd_vel_callback(self, msg: Twist) -> None:
        self.cmd_vel_linear_x_ = msg.linear.x
        self.cmd_vel_linear_y_ = msg.linear.y
        self.cmd_vel_angular_ = msg.angular.z
        self.cmd_vel_stamp_ = self.get_clock().now()

    def _update_gyro_bias(self, vyaw: float) -> None:
        """用 x/y 平移、转向指令和陀螺读数判断静止。"""
        now = self.get_clock().now()
        dt = 0.0
        if self.last_bias_time_ is not None:
            dt = (now - self.last_bias_time_).nanoseconds * 1e-9
        self.last_bias_time_ = now
        if dt <= 0.0:
            return

        if self.cmd_vel_stamp_ is None:
            # 从未收到指令时，仅凭陀螺判断，使用较长的确认时间。
            cmd_stopped = abs(vyaw) < self.stationary_gyro_thr_
            need = self.stationary_delay_no_cmd_
        else:
            cmd_age = (now - self.cmd_vel_stamp_).nanoseconds * 1e-9
            cmd_zero = (abs(self.cmd_vel_linear_x_) < self.stationary_vel_thr_
                        and abs(self.cmd_vel_linear_y_) < self.stationary_vel_thr_
                        and abs(self.cmd_vel_angular_) < self.stationary_vel_thr_)
            if cmd_age < 1.0:
                # 刚收到的零速指令最可靠：此时按指令判静止，不再用陀螺幅值
                # 门槛，否则零偏大于门槛的底盘（如 mecanum 约 0.25 rad/s）
                # 永远无法初始化零偏。
                cmd_stopped = cmd_zero
                need = self.stationary_delay_
            elif cmd_zero:
                # 指令源仍在持续发零速，用陀螺门槛兜底。
                cmd_stopped = abs(vyaw) < self.stationary_gyro_thr_
                need = self.stationary_delay_
            elif cmd_age < self.cmd_stale_timeout_:
                # 最后一条指令非零且尚未超时，可能仍在运动，不估计零偏。
                cmd_stopped = False
                need = self.stationary_delay_
            else:
                # 指令源已停发足够久，退回仅凭陀螺判断。
                cmd_stopped = abs(vyaw) < self.stationary_gyro_thr_
                need = self.stationary_delay_no_cmd_

        if cmd_stopped:
            self.stationary_time_ += dt
        else:
            self.stationary_time_ = 0.0
            return

        if self.stationary_time_ < need:
            return

        if not self.bias_ready_:
            # 第一帧判定静止时直接用当前读数初始化，避免从 0 慢慢爬升：
            # 陀螺零偏大时（例如麦克纳姆约 -0.25 rad/s）从 0 收敛要十几秒，
            # 这段时间 EKF 会持续按大零偏积分、定位节点不断修正，表现为静止抖动。
            self.bias_ = vyaw
            self.bias_ready_ = True
            self.get_logger().info(
                f'陀螺零偏估计就绪：{self.bias_:+.4f} rad/s '
                f'({self.bias_ * 57.2958:+.2f} deg/s)，之后发布时扣除')
            return

        # 后续滑动平均逼近零偏
        alpha = min(1.0, dt / self.bias_tc_) if self.bias_tc_ > 0.0 else 1.0
        self.bias_ += alpha * (vyaw - self.bias_)

    def _report_bias(self) -> None:
        if self.header_age_cnt_ > 0:
            avg = self.header_age_sum_ / self.header_age_cnt_
            self.get_logger().info(
                f'原始 /imu 时间戳比接收时刻平均旧 {avg * 1000:.0f} ms'
                f'（最近 {self.header_age_cnt_} 帧）')
            self.header_age_sum_ = 0.0
            self.header_age_cnt_ = 0
        if self.bias_ready_:
            self.get_logger().info(
                f'当前陀螺零偏扣除量：{self.bias_:+.4f} rad/s '
                f'({self.bias_ * 57.2958:+.2f} deg/s)')


def main(args=None):
    rclpy.init(args=args)
    node = ImuRepub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().warn(f'imu_repub 退出: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
