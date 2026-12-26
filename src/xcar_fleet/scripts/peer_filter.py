#!/usr/bin/python3
"""过滤对方车体，仅供定位使用；Nav2 避障仍需原点云。"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points
from tf2_ros import Buffer, TransformListener


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PeerFilter(Node):
    def __init__(self):
        super().__init__('peer_filter')
        self.declare_parameter('input_topic', 'scan_cloud')
        self.declare_parameter('output_topic', 'scan_cloud_loc')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('peer_frame', '')
        self.declare_parameter('peer_half_x', 0.20)
        self.declare_parameter('peer_half_y', 0.15)
        self.declare_parameter('margin', 0.08)

        self.map_frame = self.get_parameter('map_frame').value
        self.peer_frame = self.get_parameter('peer_frame').value
        self.half_x = float(self.get_parameter('peer_half_x').value)
        self.half_y = float(self.get_parameter('peer_half_y').value)
        self.margin = float(self.get_parameter('margin').value)
        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(
            PointCloud2, in_topic, self.cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            PointCloud2, out_topic, qos_profile_sensor_data)
        self.get_logger().info(
            f'peer_filter: {in_topic} -> {out_topic}, peer={self.peer_frame}')

    def _tf(self, target, source):
        return self.tf_buffer.lookup_transform(
            target, source, Time(), timeout=Duration(seconds=0.0))

    def cb(self, msg):
        if not self.peer_frame or not msg.header.frame_id:
            self.pub.publish(msg)
            return
        try:
            tf_s = self._tf(self.map_frame, msg.header.frame_id)
            tf_p = self._tf(self.map_frame, self.peer_frame)
        except Exception:
            self.pub.publish(msg)
            return

        sx, sy = tf_s.transform.translation.x, tf_s.transform.translation.y
        syaw = quat_to_yaw(tf_s.transform.rotation)
        px, py = tf_p.transform.translation.x, tf_p.transform.translation.y
        pyaw = quat_to_yaw(tf_p.transform.rotation)
        cs, ss = math.cos(syaw), math.sin(syaw)
        cp, sp = math.cos(pyaw), math.sin(pyaw)

        kept = []
        for x, y, z in read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
            mx = sx + cs * x - ss * y
            my = sy + ss * x + cs * y
            dx, dy = mx - px, my - py
            # 将地图坐标转到对方车体系，再按矩形轮廓和余量筛选。
            bx = cp * dx + sp * dy
            by = -sp * dx + cp * dy
            if abs(bx) <= self.half_x + self.margin and abs(by) <= self.half_y + self.margin:
                continue
            kept.append((float(x), float(y), float(z)))

        header = PointCloud2().header
        header.frame_id = msg.header.frame_id
        header.stamp = msg.header.stamp
        self.pub.publish(create_cloud_xyz32(header, kept))


def main(args=None):
    rclpy.init(args=args)
    node = PeerFilter()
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
