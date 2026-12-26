#!/usr/bin/python3
"""修正轮式里程计的协方差、时间戳和坐标系，发布 odom_cov。"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry

# 位姿与速度协方差均按行展开，以下为 6×6 矩阵的对角索引。
POSE_X, POSE_Y, POSE_Z = 0, 7, 14
POSE_ROLL, POSE_PITCH, POSE_YAW = 21, 28, 35

TWIST_DIAG = (0, 7, 14, 21, 28, 35)


class OdomCovRepub(Node):
    def __init__(self):
        super().__init__('odom_cov_repub')

        self.declare_parameter('input_topic', 'odom')
        self.declare_parameter('output_topic', 'odom_cov')
        self.declare_parameter('restamp', True)
        # 坐标系名留空时保留原消息的值。
        self.declare_parameter('frame_id', '')
        self.declare_parameter('child_frame_id', '')
        self.declare_parameter('clock_offset', 0.0)
        self.declare_parameter('invert_x', False)
        self.declare_parameter('x_variance', 5.0e-4)  # m²
        self.declare_parameter('y_variance', 5.0e-4)  # m²
        self.declare_parameter('yaw_variance', 5.0)  # rad²
        self.declare_parameter('ignored_variance', 1.0)
        self.declare_parameter('twist_fallback_variance', 1.0e-2)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.x_var_ = self.get_parameter('x_variance').value
        self.y_var_ = self.get_parameter('y_variance').value
        self.yaw_var_ = self.get_parameter('yaw_variance').value
        self.ignored_var_ = self.get_parameter('ignored_variance').value
        self.twist_var_ = self.get_parameter('twist_fallback_variance').value

        self.logged_input_cov_ = False
        self.restamp_ = self.get_parameter('restamp').value
        self.clock_offset_ = float(self.get_parameter('clock_offset').value)
        self.invert_x_ = bool(self.get_parameter('invert_x').value)
        self.frame_id_ = self.get_parameter('frame_id').value
        self.child_frame_id_ = self.get_parameter('child_frame_id').value
        self.last_stamp_ = None

        self.get_logger().info(
            f'odom_cov_repub: {in_topic} -> {out_topic}, '
            f'x_var={self.x_var_:.1e}, y_var={self.y_var_:.1e}, '
            f'yaw_var={self.yaw_var_:.2f} rad^2 (越大越不信编码器航向), '
            f'clock_offset={self.clock_offset_:+.3f}s, '
            f'restamp={self.restamp_}, invert_x={self.invert_x_}, '
            f'frame_id={self.frame_id_ or "(keep)"}, '
            f'child_frame_id={self.child_frame_id_ or "(keep)"}')

        self.pub = self.create_publisher(Odometry, out_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            Odometry, in_topic, self.callback, qos_profile_sensor_data)

    @staticmethod
    def _is_all_zero(cov):
        return all(v == 0.0 for v in cov)

    def callback(self, msg: Odometry):
        if not self.logged_input_cov_:
            self.logged_input_cov_ = True
            cov = msg.pose.covariance
            age = (self.get_clock().now() -
                   Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            self.get_logger().info(
                '收到下位机 /odom，原始 pose 协方差对角 '
                f'[x={cov[POSE_X]:.3g}, y={cov[POSE_Y]:.3g}, yaw={cov[POSE_YAW]:.3g}]'
                f'，时间戳比接收时刻旧 {age * 1000:.0f} ms'
                f'{"  <- 全 0，EKF 原本等于无限信任它" if self._is_all_zero(cov) else ""}')

        # 当前 EKF 只融合轮速，不使用这里的位姿协方差。
        msg.pose.covariance[POSE_X] = self.x_var_
        msg.pose.covariance[POSE_Y] = self.y_var_
        msg.pose.covariance[POSE_YAW] = self.yaw_var_
        msg.pose.covariance[POSE_Z] = self.ignored_var_
        msg.pose.covariance[POSE_ROLL] = self.ignored_var_
        msg.pose.covariance[POSE_PITCH] = self.ignored_var_

        # 仅在整张速度协方差矩阵为零时填充对角线。
        if self._is_all_zero(msg.twist.covariance):
            for i in TWIST_DIAG:
                msg.twist.covariance[i] = self.twist_var_

        if self.invert_x_:
            msg.pose.pose.position.x = -msg.pose.pose.position.x
            msg.twist.twist.linear.x = -msg.twist.twist.linear.x

        # 优先使用原时间戳加时钟偏移；无有效时间戳时使用接收时刻。
        if self.restamp_:
            if msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0:
                stamp = Time.from_msg(msg.header.stamp) + Duration(
                    seconds=self.clock_offset_)
            else:
                stamp = self.get_clock().now()
            if self.last_stamp_ is not None and stamp <= self.last_stamp_:
                stamp = self.last_stamp_ + Duration(nanoseconds=1)
            self.last_stamp_ = stamp
            msg.header.stamp = stamp.to_msg()

        if self.frame_id_:
            msg.header.frame_id = self.frame_id_
        if self.child_frame_id_:
            msg.child_frame_id = self.child_frame_id_

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomCovRepub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().warn(f'odom_cov_repub 退出: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
