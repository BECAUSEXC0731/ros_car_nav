#!/usr/bin/python3
"""将扫描时间对齐到一圈的中点，按需修正角度方向和坐标系。"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


class ScanRepub(Node):
    def __init__(self):
        super().__init__('scan_repub')

        self.declare_parameter('input_topic', 'scan')
        self.declare_parameter('output_topic', 'scan_ts')
        self.declare_parameter('restamp', True)
        self.declare_parameter('compensate_scan_time', True)
        # 下位机时间加此偏移得到上位机时间（秒）。
        self.declare_parameter('clock_offset', 0.0)
        # 额外回退时间（秒），用于处理时间戳略超前的情况。
        self.declare_parameter('extra_backoff', 0.0)
        self.declare_parameter('mirror', False)
        self.declare_parameter('frame_id', '')
        self.declare_parameter('report_period', 5.0)
        # 可靠发布可同时满足可靠和尽力而为两种订阅。
        self.declare_parameter('reliable', False)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.restamp_ = self.get_parameter('restamp').value
        self.compensate_scan_time_ = self.get_parameter('compensate_scan_time').value
        self.clock_offset_ = float(self.get_parameter('clock_offset').value)
        self.extra_backoff_ = float(self.get_parameter('extra_backoff').value)
        self.mirror_ = bool(self.get_parameter('mirror').value)
        self.frame_id_ = self.get_parameter('frame_id').value
        report_period = self.get_parameter('report_period').value
        reliable = self.get_parameter('reliable').value
        if self.extra_backoff_ < 0.0:
            self.get_logger().warn(
                f'extra_backoff = {self.extra_backoff_:.3f}s 为负值，按 0 处理')
            self.extra_backoff_ = 0.0

        self.last_stamp_ = None
        self.offset_sum_ = 0.0
        self.offset_cnt_ = 0
        self.out_age_sum_ = 0.0
        self.out_age_cnt_ = 0

        self.get_logger().info(
            f'scan_repub: {in_topic} -> {out_topic}, '
            f'restamp = {self.restamp_}, '
            f'compensate_scan_time = {self.compensate_scan_time_}, '
            f'clock_offset = {self.clock_offset_:+.3f}s, '
            f'extra_backoff = {self.extra_backoff_:.3f}s, '
            f'mirror = {self.mirror_}, '
            f'frame_id = {self.frame_id_ or "(keep)"}, '
            f'qos = {"RELIABLE" if reliable else "BEST_EFFORT"}')

        if reliable:
            pub_qos = QoSProfile(
                depth=5,
                history=QoSHistoryPolicy.KEEP_LAST,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE)
        else:
            pub_qos = qos_profile_sensor_data
        self.pub_ = self.create_publisher(LaserScan, out_topic, pub_qos)
        self.sub_ = self.create_subscription(
            LaserScan, in_topic, self.callback, qos_profile_sensor_data)

        if report_period > 0.0:
            self.create_timer(report_period, self.report_offset)

    def callback(self, msg: LaserScan):
        now = self.get_clock().now()

        has_stamp = msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0
        if has_stamp:
            self.offset_sum_ += (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            self.offset_cnt_ += 1

        if self.restamp_:
            if has_stamp:
                # 固件时间戳对应扫描起点，加半圈得到中点。
                stamp = Time.from_msg(msg.header.stamp)
                shift = self.clock_offset_
                if self.compensate_scan_time_ and msg.scan_time > 0.0:
                    shift += msg.scan_time / 2.0
                shift -= self.extra_backoff_
                stamp = stamp + Duration(seconds=shift)
            else:
                # 缺少原始时间戳时，用接收时刻近似扫描终点。
                backoff = self.extra_backoff_
                if self.compensate_scan_time_ and msg.scan_time > 0.0:
                    backoff += msg.scan_time / 2.0
                stamp = now - Duration(seconds=backoff)
            # 确保输出时间戳严格递增。
            if self.last_stamp_ is not None and stamp <= self.last_stamp_:
                stamp = self.last_stamp_ + Duration(nanoseconds=1)
            self.last_stamp_ = stamp
            msg.header.stamp = stamp.to_msg()
            self.out_age_sum_ += (now - stamp).nanoseconds * 1e-9
            self.out_age_cnt_ += 1

        if self.mirror_:
            # 镜像时反转束序并对角度取负，保持角度步长不变。
            msg.ranges = list(reversed(msg.ranges))
            if len(msg.intensities) > 0:
                msg.intensities = list(reversed(msg.intensities))
            msg.angle_min, msg.angle_max = -msg.angle_max, -msg.angle_min
            # 束序反转后，去畸变所用的采样时间步长也要反号。
            msg.time_increment = -msg.time_increment

        if self.frame_id_:
            msg.header.frame_id = self.frame_id_

        self.pub_.publish(msg)

    def report_offset(self):
        parts = []
        if self.offset_cnt_ > 0:
            avg = self.offset_sum_ / self.offset_cnt_
            parts.append(f'原始 /scan 戳比接收时刻平均旧 {avg * 1000:.0f} ms')
        if self.out_age_cnt_ > 0:
            out_avg = self.out_age_sum_ / self.out_age_cnt_
            parts.append(f'/scan_ts 平均年龄 {out_avg * 1000:.0f} ms')
        if not parts:
            return
        if self.restamp_:
            status = ('已按 header + clock_offset + 半圈重打戳'
                      f'（clock_offset {self.clock_offset_ * 1000:+.0f} ms, '
                      f'extra_backoff {self.extra_backoff_ * 1000:.0f} ms）')
        else:
            status = '未改戳'
        self.get_logger().info('；'.join(parts + [status]))
        self.offset_sum_ = 0.0
        self.offset_cnt_ = 0
        self.out_age_sum_ = 0.0
        self.out_age_cnt_ = 0


def main(args=None):
    rclpy.init(args=args)
    node = ScanRepub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().warn(f'scan_repub 退出: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
