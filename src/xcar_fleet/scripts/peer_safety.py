#!/usr/bin/python3
"""按两车间距缩放速度；指令超时后持续发零速。"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener


class PeerSafety(Node):
    def __init__(self):
        super().__init__('peer_safety')
        self.declare_parameter('self_frame', '')
        self.declare_parameter('peer_frame', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('slow_distance', 0.80)
        self.declare_parameter('tf_timeout', 0.4)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('startup_grace', 5.0)
        self.declare_parameter('require_peer', True)
        self.declare_parameter('cmd_in', 'cmd_vel_safe')
        self.declare_parameter('cmd_out', 'cmd_vel')
        self.declare_parameter('rate', 20.0)

        self.self_frame = self.get_parameter('self_frame').value
        self.peer_frame = self.get_parameter('peer_frame').value
        self.map_frame = self.get_parameter('map_frame').value
        self.stop_d = float(self.get_parameter('stop_distance').value)
        self.slow_d = float(self.get_parameter('slow_distance').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.startup_grace = float(self.get_parameter('startup_grace').value)
        self.require_peer = bool(self.get_parameter('require_peer').value)
        cmd_in = self.get_parameter('cmd_in').value
        cmd_out = self.get_parameter('cmd_out').value
        rate = float(self.get_parameter('rate').value)

        self.cmd_in_name = cmd_in
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.start_time = self.get_clock().now()
        self.last_cmd = None
        self.last_cmd_time = None
        self.last_peer_ok = None
        self._last_log_ns = {}

        self.sub = self.create_subscription(
            Twist, cmd_in, self.cmd_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, cmd_out, QoSProfile(depth=10))
        self.dist_pub = self.create_publisher(Float32, 'peer_distance', 10)

        self.create_timer(1.0 / max(rate, 1.0), self.timer_cb)
        self.get_logger().info(
            f'peer_safety: {self.self_frame} <-> {self.peer_frame}, '
            f'stop={self.stop_d:.2f}m, slow={self.slow_d:.2f}m, '
            f'cmd {cmd_in} -> {cmd_out}')

    def cmd_cb(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    @staticmethod
    def zero():
        return Twist()

    def _warn_throttled(self, key, msg, period=2.0):
        """按 key 限频告警，避免 20 Hz 循环刷屏。"""
        now_ns = self.get_clock().now().nanoseconds
        last_ns = self._last_log_ns.get(key)
        if last_ns is None or (now_ns - last_ns) * 1e-9 >= period:
            self._last_log_ns[key] = now_ns
            self.get_logger().warn(msg)

    def _lookup(self, frame, now):
        tf = self.tf_buffer.lookup_transform(
            self.map_frame, frame, Time(),
            timeout=Duration(seconds=0.0))
        stamp = Time.from_msg(tf.header.stamp)
        age = (now - stamp).nanoseconds * 1e-9
        if age > self.tf_timeout:
            raise RuntimeError(f'TF too old: {frame} age={age:.2f}s')
        return tf

    def timer_cb(self):
        now = self.get_clock().now()
        out = self.zero()
        peer_ok = False
        dist = None
        self_tf = None
        peer_tf = None
        self_err = ''
        peer_err = ''
        try:
            self_tf = self._lookup(self.self_frame, now)
        except Exception as e:  # noqa: BLE001
            self_err = str(e)
        try:
            peer_tf = self._lookup(self.peer_frame, now)
        except Exception as e:  # noqa: BLE001
            peer_err = str(e)

        if self_tf is not None and peer_tf is not None:
            dx = peer_tf.transform.translation.x - self_tf.transform.translation.x
            dy = peer_tf.transform.translation.y - self_tf.transform.translation.y
            dist = math.hypot(dx, dy)
            peer_ok = True
            self.last_peer_ok = now

        if peer_ok:
            self.dist_pub.publish(Float32(data=float(dist)))
            cmd_fresh = (
                self.last_cmd is not None and self.last_cmd_time is not None and
                (now - self.last_cmd_time).nanoseconds * 1e-9 <= self.cmd_timeout)
            if cmd_fresh:
                scale = 1.0
                if dist <= self.stop_d:
                    scale = 0.0
                    self._warn_throttled(
                        'stop_distance',
                        f'两车距离 {dist:.2f} m ≤ 停车阈值 {self.stop_d:.2f} m，输出零速')
                elif dist < self.slow_d:
                    scale = (dist - self.stop_d) / max(self.slow_d - self.stop_d, 1e-6)
                    self._warn_throttled(
                        'slow_distance',
                        f'两车距离 {dist:.2f} m，限速系数 {scale:.2f}')
                out.linear.x = self.last_cmd.linear.x * scale
                out.linear.y = self.last_cmd.linear.y * scale
                out.angular.z = self.last_cmd.angular.z * scale
            else:
                self._warn_throttled(
                    'cmd_stale',
                    f'{self.cmd_in_name} 超过 {self.cmd_timeout:.2f} s 未更新，输出零速')
        else:
            reasons = []
            if self_err:
                reasons.append(f'{self.map_frame}->{self.self_frame}: {self_err}')
            if peer_err:
                reasons.append(f'{self.map_frame}->{self.peer_frame}: {peer_err}')
            reason = '; '.join(reasons) or '未知 TF 错误'
            # 任一 TF 无效时，只有在宽限期内或不要求对方在线时才允许转发新指令。
            elapsed = (now - self.start_time).nanoseconds * 1e-9
            if self.require_peer and elapsed > self.startup_grace:
                self._warn_throttled(
                    'tf_stop',
                    f'TF 不可用（{reason}），已过启动宽限期，持续输出零速')
                out = self.zero()
            else:
                self._warn_throttled(
                    'tf_grace',
                    f'TF 暂不可用（{reason}），宽限期内仍转发指令')
                cmd_fresh = (
                    self.last_cmd is not None and self.last_cmd_time is not None and
                    (now - self.last_cmd_time).nanoseconds * 1e-9 <= self.cmd_timeout)
                if cmd_fresh:
                    out = self.last_cmd
                else:
                    out = self.zero()

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PeerSafety()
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
