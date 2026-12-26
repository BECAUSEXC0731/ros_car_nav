#!/usr/bin/python3
"""按每束采样时刻补偿底盘运动，输出扫描中点激光系下的点云和可选 LaserScan。"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros


def q_mul(a, b):
    """按 (x, y, z, w) 顺序计算四元数积 a ⊗ b。"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by + ay * bw + az * bx - ax * bz,
            aw * bz + az * bw + ax * by - ay * bx,
            aw * bw - ax * bx - ay * by - az * bz)


def q_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def q_rot(q, v):
    """用单位四元数 q 旋转向量 v。"""
    vq = (v[0], v[1], v[2], 0.0)
    r = q_mul(q, q_mul(vq, q_conj(q)))
    return (r[0], r[1], r[2])


def q_nlerp(qa, qb, f):
    """沿较短的旋转方向做归一化线性插值。"""
    bx, by, bz, bw = qb
    dot = qa[0] * bx + qa[1] * by + qa[2] * bz + qa[3] * bw
    if dot < 0:
        bx, by, bz, bw = -bx, -by, -bz, -bw
        dot = -dot
    x = qa[0] + (bx - qa[0]) * f
    y = qa[1] + (by - qa[1]) * f
    z = qa[2] + (bz - qa[2]) * f
    w = qa[3] + (bw - qa[3]) * f
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return qa
    return (x / n, y / n, z / n, w / n)


class ScanDeskew(Node):
    def __init__(self):
        super().__init__('scan_deskew')
        self.declare_parameter('input_topic', 'scan_ts')
        self.declare_parameter('output_topic', 'scan_cloud')
        self.declare_parameter('output_scan_topic', 'scan_deskewed')
        self.declare_parameter('publish_scan', True)
        self.declare_parameter('time_increment_override', 0.0)
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('robot_frame', 'base_footprint')

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        out_scan_topic = self.get_parameter('output_scan_topic').value
        self.publish_scan_ = bool(self.get_parameter('publish_scan').value)
        self.time_increment_override_ = float(
            self.get_parameter('time_increment_override').value)
        self.world_frame_ = self.get_parameter('world_frame').value
        self.robot_frame_ = self.get_parameter('robot_frame').value

        self.tf_buf_ = tf2_ros.Buffer()
        self.tf_listener_ = tf2_ros.TransformListener(self.tf_buf_, self)
        self.pub_ = self.create_publisher(PointCloud2, out_topic, qos_profile_sensor_data)
        self.scan_pub_ = None
        if self.publish_scan_:
            # 可靠发布以兼容建图和 RViz 订阅。
            scan_qos = QoSProfile(
                depth=5,
                history=QoSHistoryPolicy.KEEP_LAST,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE)
            self.scan_pub_ = self.create_publisher(
                LaserScan, out_scan_topic, scan_qos)
        self.sub_ = self.create_subscription(
            LaserScan, in_topic, self.on_scan, qos_profile_sensor_data)
        self.drop_count_ = 0
        self.warned_pos_inc_ = False
        self.get_logger().info(
            f'scan_deskew: {in_topic} -> {out_topic}'
            + (f' / {out_scan_topic}' if self.publish_scan_ else '')
            + f' (world={self.world_frame_}, robot={self.robot_frame_}, '
              f'time_increment_override={self.time_increment_override_:+.6f}s)')

    def _warn_drop(self, e):
        """限频报告因 TF 查询失败而丢弃的扫描。"""
        self.drop_count_ += 1
        if self.drop_count_ % 25 == 1:
            self.get_logger().warn(
                f'TF 查询失败，已丢弃 {self.drop_count_} 帧，最近一次原因: {e}')

    @staticmethod
    def _tf_xyzq(tf):
        t = tf.transform.translation
        q = tf.transform.rotation
        return (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)

    def on_scan(self, scan):
        n = len(scan.ranges)
        if n == 0:
            return

        scan_time = scan.scan_time if scan.scan_time > 0.0 else 0.2
        half = Duration(seconds=scan_time / 2.0)
        # 以 scan_repub 给出的中点为准，不能用最新 TF 的时间替代。
        t_mid = Time.from_msg(scan.header.stamp)

        try:
            tf_bl = self.tf_buf_.lookup_transform(
                self.robot_frame_, scan.header.frame_id, Time())
            # 从扫描起点插值到最新可用 TF，避免向未来外推。
            tf_ob_start = self.tf_buf_.lookup_transform(
                self.world_frame_, self.robot_frame_, t_mid - half)
            tf_ob_end = self.tf_buf_.lookup_transform(
                self.world_frame_, self.robot_frame_, Time())
        except Exception as e:  # noqa: BLE001
            self._warn_drop(e)
            return

        t_start_s = tf_ob_start.header.stamp.sec + tf_ob_start.header.stamp.nanosec * 1e-9
        t_end_s = tf_ob_end.header.stamp.sec + tf_ob_end.header.stamp.nanosec * 1e-9
        t_mid_s = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        # 负步长表示索引越大，采样越早；覆盖值也要保留方向。
        time_inc = (self.time_increment_override_
                    if abs(self.time_increment_override_) > 1e-9
                    else scan.time_increment)
        if abs(time_inc) <= 1e-9:
            time_inc = scan_time / max(1, n)
        if (abs(self.time_increment_override_) <= 1e-9
                and scan.time_increment > 0.0 and not self.warned_pos_inc_):
            self.warned_pos_inc_ = True
            self.get_logger().warn(
                '输入 /scan.time_increment 为正；本车数组索引随角度递减，应为负。'
                '请烧录固件 time_increment 修复，或把 time_increment_override '
                '设为 -0.000892857。')

        t_bl, q_bl = self._tf_xyzq(tf_bl)
        t_ob_s, q_ob_s = self._tf_xyzq(tf_ob_start)
        t_ob_e, q_ob_e = self._tf_xyzq(tf_ob_end)
        # 将中点和各束的插值比例限制在可用 TF 区间内。
        f_mid = (t_mid_s - t_start_s) / max(1e-9, t_end_s - t_start_s)
        f_mid = max(0.0, min(1.0, f_mid))
        t_ob_m = (t_ob_s[0] + (t_ob_e[0] - t_ob_s[0]) * f_mid,
                  t_ob_s[1] + (t_ob_e[1] - t_ob_s[1]) * f_mid,
                  t_ob_s[2] + (t_ob_e[2] - t_ob_s[2]) * f_mid)
        q_ob_m = q_nlerp(q_ob_s, q_ob_e, f_mid)

        # T_odom_laser(t_mid) = T_odom_base(t_mid) ∘ T_base_laser
        q_ol_m = q_mul(q_ob_m, q_bl)
        r_bl = q_rot(q_ob_m, t_bl)
        t_ol_m = (t_ob_m[0] + r_bl[0], t_ob_m[1] + r_bl[1], t_ob_m[2] + r_bl[2])
        q_ol_m_inv = q_conj(q_ol_m)

        pts = []
        ranges_mid = [math.inf] * n
        for i in range(n):
            r = scan.ranges[i]
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue
            # 按采样时间插值，不能假设最新 TF 恰好对应扫描终点。
            t_i = t_mid_s + (i - (n - 1) / 2.0) * time_inc
            f = (t_i - t_start_s) / max(1e-9, t_end_s - t_start_s)
            f = max(0.0, min(1.0, f))

            ti = (t_ob_s[0] + (t_ob_e[0] - t_ob_s[0]) * f,
                  t_ob_s[1] + (t_ob_e[1] - t_ob_s[1]) * f,
                  t_ob_s[2] + (t_ob_e[2] - t_ob_s[2]) * f)
            qi = q_nlerp(q_ob_s, q_ob_e, f)

            a = scan.angle_min + i * scan.angle_increment
            p_laser = (r * math.cos(a), r * math.sin(a), 0.0)

            # 先把采样时刻的激光点变换到 odom。
            p_base = q_rot(q_bl, p_laser)
            p_base = (p_base[0] + t_bl[0], p_base[1] + t_bl[1], p_base[2] + t_bl[2])
            p_odom = q_rot(qi, p_base)
            p_odom = (p_odom[0] + ti[0], p_odom[1] + ti[1], p_odom[2] + ti[2])

            # 再用扫描中点的逆变换投回激光系，保留射线清除所需的传感器原点。
            d = (p_odom[0] - t_ol_m[0], p_odom[1] - t_ol_m[1], p_odom[2] - t_ol_m[2])
            p_mid = q_rot(q_ol_m_inv, d)
            pts.append([p_mid[0], p_mid[1], p_mid[2]])

            # 同一角度只保留最近回波，空束为 inf。
            r_mid = math.hypot(p_mid[0], p_mid[1])
            if scan.range_min <= r_mid <= scan.range_max:
                a_mid = math.atan2(p_mid[1], p_mid[0])
                idx = int(round(
                    ((a_mid - scan.angle_min) % (2.0 * math.pi))
                    / scan.angle_increment)) % n
                if r_mid < ranges_mid[idx]:
                    ranges_mid[idx] = r_mid

        if not pts:
            return

        header = scan.header
        header.frame_id = scan.header.frame_id
        header.stamp = t_mid.to_msg()
        cloud = point_cloud2.create_cloud_xyz32(header, pts)
        self.pub_.publish(cloud)

        if self.scan_pub_ is not None:
            out = LaserScan()
            out.header = scan.header
            out.header.stamp = t_mid.to_msg()
            out.header.frame_id = scan.header.frame_id
            out.angle_min = scan.angle_min
            out.angle_max = scan.angle_max
            out.angle_increment = scan.angle_increment
            out.time_increment = 0.0  # 补偿后所有束共用同一参考时刻
            out.scan_time = scan_time
            out.range_min = scan.range_min
            out.range_max = scan.range_max
            out.ranges = ranges_mid
            out.intensities = []
            self.scan_pub_.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanDeskew()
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
