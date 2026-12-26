#!/usr/bin/python3
"""用 rosbag 中的去畸变点云检查障碍格覆盖率，假设局部地图在 odom 系。"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
from collections import defaultdict

bag = sys.argv[1] if len(sys.argv) > 1 else '/tmp/smear_test'
LASER_YAW = 2.4435  # 差速车激光安装角（弧度），分析其他车型时需核对

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))

clouds = []
tfs = []
maps = []
while reader.has_next():
    topic, data, t = reader.read_next()
    ts = t * 1e-9
    if topic == '/scan_cloud':
        m = deserialize_message(data, PointCloud2)
        pts = [(p[0], p[1]) for p in pc2.read_points(m, field_names=('x', 'y'), skip_nans=True)]
        clouds.append((ts, pts))
    elif topic == '/tf':
        for tf in deserialize_message(data, TFMessage).transforms:
            tfs.append((ts, tf))
    elif topic == '/local_costmap/costmap':
        maps.append((ts, deserialize_message(data, OccupancyGrid)))

ob = sorted([(ts, tf) for ts, tf in tfs if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_footprint'], key=lambda x: x[0])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ob_at(t):
    if not ob:
        return None
    # 相邻 TF 之间按时间插值，航向取最短角差。
    import bisect
    ts_arr = [x[0] for x in ob]
    i = bisect.bisect_left(ts_arr, t)
    if i == 0:
        return ob[0][1]
    if i >= len(ob):
        return ob[-1][1]
    t0, tf0 = ob[i - 1]
    t1, tf1 = ob[i]
    f = (t - t0) / max(1e-9, t1 - t0)
    f = max(0.0, min(1.0, f))
    y0, y1 = yaw_of(tf0.transform.rotation), yaw_of(tf1.transform.rotation)
    y = y0 + math.atan2(math.sin(y1 - y0), math.cos(y1 - y0)) * f
    x = tf0.transform.translation.x + (tf1.transform.translation.x - tf0.transform.translation.x) * f
    yy = tf0.transform.translation.y + (tf1.transform.translation.y - tf0.transform.translation.y) * f
    return x, yy, y


def laser_to_odom(p, ob_t):
    """按雷达安装角和车体位姿将激光点变换到 odom。"""
    c, s = math.cos(LASER_YAW), math.sin(LASER_YAW)
    xb = c * p[0] - s * p[1]
    yb = s * p[0] + c * p[1]
    if ob_t is None:
        return None
    xo, yo, yo_w = ob_t
    c2, s2 = math.cos(yo_w), math.sin(yo_w)
    return (c2 * xb - s2 * yb + xo, s2 * xb + c2 * yb + yo)


print('帧数: cloud', len(clouds), 'map', len(maps))
for tm, cmap in maps[-3:]:
    g = np.array(cmap.data, dtype=np.int16).reshape(cmap.info.height, cmap.info.width)
    lethal = g >= 99
    if lethal.sum() == 0:
        print(f'  t={tm:.1f} 致命格 0，跳过')
        continue
    tc, pts = min(clouds, key=lambda x: abs(x[0] - tm))
    ob_t = ob_at(tc)
    ox, oy, res = cmap.info.origin.position.x, cmap.info.origin.position.y, cmap.info.resolution
    # 投影点周围一格也计入覆盖。
    grid = set()
    for p in pts:
        q = laser_to_odom(p, ob_t)
        if q is None:
            continue
        c = int((q[0] - ox) / res)
        r = int((q[1] - oy) / res)
        for drr in (-1, 0, 1):
            for dcc in (-1, 0, 1):
                grid.add((r + drr, c + dcc))
    total = int(lethal.sum())
    explained = sum(1 for r in range(cmap.info.height) for c in range(cmap.info.width) if lethal[r, c] and (r, c) in grid)
    print(f'  t={tm:.1f} 致命格 {total} | 被去畸变点云解释 {explained} ({100*explained/max(1,total):.0f}%)')

    # 当前距离变换以非自由格为零，不能用致命格上的值衡量障碍厚度。
    free = g == 0
    from scipy import ndimage
    d = ndimage.distance_transform_edt(free)
    thick = d[lethal]
    print(f'    厚度分布: 均值{thick.mean():.2f}格 中位{np.median(thick):.0f}格 最大{thick.max():.0f}格 | '
          f'<=2格占{(thick<=2).mean()*100:.0f}% | >=5格占{(thick>=5).mean()*100:.0f}%')
