#!/usr/bin/python3
"""将其他车辆的轮廓顶点变换到 map，发布到本车 peer_cloud 供碰撞监测。"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import Buffer, TransformListener


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PeerMarker(Node):
    def __init__(self):
        super().__init__('peer_marker')
        self.declare_parameter('robots_yaml', '')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('map_frame', 'map')

        robots_yaml = self.get_parameter('robots_yaml').value
        if not robots_yaml:
            robots_yaml = os.path.join(
                get_package_share_directory('xcar_nav'),
                'config', 'robots.yaml')
        with open(robots_yaml, 'r') as f:
            self.robots = yaml.safe_load(f)['robots']

        self.map_frame = self.get_parameter('map_frame').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud_pubs = {}
        for r in self.robots:
            ns = r['namespace']
            self.cloud_pubs[r['name']] = self.create_publisher(
                PointCloud2, f'/{ns}/peer_cloud', qos)

        rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / max(rate, 1.0), self.timer_cb)
        self.get_logger().info(
            f'peer_marker: robots={[r["name"] for r in self.robots]}, '
            f'map_frame={self.map_frame}, rate={rate:.1f}Hz')

    def _peer_points(self, peer):
        frame = peer['frames']['base']
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, frame, Time(),
                timeout=Duration(seconds=0.02))
        except Exception:
            return None

        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        yaw = quat_to_yaw(tf.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        pts = []
        for x, y in peer['footprint']:
            px = tx + c * x - s * y
            py = ty + s * x + c * y
            pts.append((px, py, 0.0))
        return pts

    def timer_cb(self):
        stamp = self.get_clock().now().to_msg()
        for ego in self.robots:
            points = []
            for peer in self.robots:
                if peer['name'] == ego['name']:
                    continue
                pts = self._peer_points(peer)
                if pts:
                    points.extend(pts)
            if not points:
                continue
            header = PointCloud2().header
            header.frame_id = self.map_frame
            header.stamp = stamp
            cloud = create_cloud_xyz32(header, points)
            self.cloud_pubs[ego['name']].publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = PeerMarker()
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
