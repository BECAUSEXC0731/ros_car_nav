#!/usr/bin/python3
"""按领航车坐标系计算跟随目标；默认经 Nav2，直控模式直接发布速度，不做路径规划。"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class FollowController(Node):
    def __init__(self):
        super().__init__('follow_controller')
        self.declare_parameter('leader', 'diff')
        self.declare_parameter('follower', 'mecanum')
        self.declare_parameter('offset_x', -1.0)
        self.declare_parameter('offset_y', 0.0)
        self.declare_parameter('offset_yaw', 0.0)
        self.declare_parameter('target_rate', 2.0)
        self.declare_parameter('goal_deadband', 0.2)
        self.declare_parameter('goal_preempt', 0.4)
        self.declare_parameter('mode', 'nav_follow')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('max_linear', 0.2)
        self.declare_parameter('max_angular', 0.6)
        self.declare_parameter('kp_linear', 0.8)
        self.declare_parameter('kp_angle', 1.0)
        self.declare_parameter('direct_cmd_topic', 'cmd_vel_raw')

        self.leader = self.get_parameter('leader').value
        self.follower = self.get_parameter('follower').value
        self.offset_x = float(self.get_parameter('offset_x').value)
        self.offset_y = float(self.get_parameter('offset_y').value)
        self.offset_yaw = float(self.get_parameter('offset_yaw').value)
        self.target_rate = float(self.get_parameter('target_rate').value)
        self.deadband = float(self.get_parameter('goal_deadband').value)
        self.preempt = float(self.get_parameter('goal_preempt').value)
        self.mode = self.get_parameter('mode').value
        self.map_frame = self.get_parameter('map_frame').value
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.kp_linear = float(self.get_parameter('kp_linear').value)
        self.kp_angle = float(self.get_parameter('kp_angle').value)
        direct_topic = self.get_parameter('direct_cmd_topic').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(
            self, NavigateToPose, f'/{self.follower}/navigate_to_pose')
        self.cmd_pub = self.create_publisher(
            Twist, f'/{self.follower}/{direct_topic}', 10)

        self.goal_handle = None
        self.goal_active = False
        self.last_goal = None
        self.pending_goal = None

        rate = max(self.target_rate, 0.5)
        self.create_timer(1.0 / rate, self.timer_cb)
        self.get_logger().info(
            f'follow_controller: leader={self.leader} follower={self.follower} '
            f'offset=({self.offset_x:.2f},{self.offset_y:.2f},{self.offset_yaw:.2f}) '
            f'mode={self.mode}')

    def _lookup(self, frame):
        tf = self.tf_buffer.lookup_transform(
            self.map_frame, frame, Time(),
            timeout=Duration(seconds=0.0))
        return (tf.transform.translation.x,
                tf.transform.translation.y,
                quat_to_yaw(tf.transform.rotation))

    def timer_cb(self):
        try:
            lx, ly, lyaw = self._lookup(f'{self.leader}/base_footprint')
        except Exception:
            return

        c, s = math.cos(lyaw), math.sin(lyaw)
        tx = lx + c * self.offset_x - s * self.offset_y
        ty = ly + s * self.offset_x + c * self.offset_y
        tyaw = norm_angle(lyaw + self.offset_yaw)

        if self.mode == 'direct_follow':
            self._direct_follow(tx, ty, tyaw)
            return

        self._nav_follow(tx, ty, tyaw)

    def _need_send(self, tx, ty, tyaw):
        if self.last_goal is None:
            return True
        dx = tx - self.last_goal[0]
        dy = ty - self.last_goal[1]
        dyaw = abs(norm_angle(tyaw - self.last_goal[2]))
        return math.hypot(dx, dy) > self.deadband or dyaw > 0.3

    def _preempt_needed(self, tx, ty, tyaw):
        if self.last_goal is None:
            return False
        dx = tx - self.last_goal[0]
        dy = ty - self.last_goal[1]
        dyaw = abs(norm_angle(tyaw - self.last_goal[2]))
        return math.hypot(dx, dy) > self.preempt or dyaw > 0.6

    def _nav_follow(self, tx, ty, tyaw):
        if not self.client.server_is_ready():
            return
        if self.goal_active:
            if self._preempt_needed(tx, ty, tyaw):
                self.pending_goal = (tx, ty, tyaw)
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                self.goal_active = False
                self.goal_handle = None
            return
        if self.pending_goal is not None:
            # 等待旧目标的回调发送新目标，避免重复下发。
            return
        if not self._need_send(tx, ty, tyaw):
            return
        self._send_goal(tx, ty, tyaw)

    def _send_goal(self, tx, ty, tyaw):
        self.pending_goal = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = tx
        goal.pose.pose.position.y = ty
        goal.pose.pose.orientation.z = math.sin(tyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(tyaw / 2.0)

        self.goal_active = True
        self.last_goal = (tx, ty, tyaw)
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        try:
            handle = future.result()
        except Exception:
            handle = None
        if handle is None or not handle.accepted:
            self.goal_active = False
            self.last_goal = None
            self.get_logger().warn('follow goal rejected')
            if self.pending_goal is not None:
                goal = self.pending_goal
                self.pending_goal = None
                self._send_goal(*goal)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        try:
            result = future.result()
            status = result.status
        except Exception:
            status = -1
        self.goal_active = False
        self.goal_handle = None
        self.last_goal = None
        if self.pending_goal is not None:
            goal = self.pending_goal
            self.pending_goal = None
            self._send_goal(*goal)
            return
        self.get_logger().info(f'follow goal finished, status={status}')

    def _direct_follow(self, tx, ty, tyaw):
        try:
            fx, fy, fyaw = self._lookup(f'{self.follower}/base_footprint')
        except Exception:
            return
        dx, dy = tx - fx, ty - fy
        c, s = math.cos(fyaw), math.sin(fyaw)
        ex = c * dx + s * dy
        ey = -s * dx + c * dy
        eyaw = norm_angle(tyaw - fyaw)
        cmd = Twist()
        cmd.linear.x = clamp(self.kp_linear * ex, -self.max_linear, self.max_linear)
        cmd.linear.y = clamp(self.kp_linear * ey, -self.max_linear, self.max_linear)
        cmd.angular.z = clamp(self.kp_angle * eyaw, -self.max_angular, self.max_angular)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FollowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
