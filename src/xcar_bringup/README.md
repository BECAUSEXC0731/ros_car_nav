# xcar_bringup —— 机器人本体启动包

把下位机的原始数据整理成"能用"的 TF 与话题：**URDF 静态 TF + 里程计/IMU 融合 +
激光时间戳/去畸变处理**。建图和导航都会 include 它。

## 1. 文件说明

| 文件 | 说明 |
|---|---|
| `launch/robot_base.launch.py` | 本体启动入口（下面所有节点） |
| `launch/urdf2tf.launch.py` | 启动 `robot_state_publisher`，发布 URDF 静态 TF |
| `config/ekf.yaml` | `robot_localization` 参数 |
| `src/odom2tf.cpp` | 降级方案：`/odom` 直接转 TF（`use_ekf:=false` 时用） |
| `scripts/imu_repub.py` | `/imu` → `/imu_rotated`（背装 vyaw 符号、协方差兜底、陀螺零偏、重打戳） |
| `scripts/odom_cov_repub.py` | `/odom` → `/odom_cov`（改协方差 + 按 header 重打戳） |
| `scripts/scan_repub.py` | `/scan` → `/scan_ts`（按上位机时钟重打戳，对齐扫描中点） |
| `scripts/scan_deskew.py` | `/scan_ts` → `/scan_cloud`（点云）+ `/scan_deskewed`（LaserScan），转镜雷达运动畸变补偿 |

## 2. 启动

```bash
ros2 launch xcar_bringup robot_base.launch.py               # 默认：用 EKF
ros2 launch xcar_bringup robot_base.launch.py use_ekf:=false # 降级：odom2tf 直通
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_ekf` | `true` | `true` = EKF 融合；`false` = 只把 `/odom` 转成 TF（无 IMU 时用） |
| `use_deskew` | `true` | 是否启动 `scan_deskew`，生成 `/scan_cloud` 与 `/scan_deskewed` |

单独看模型：`ros2 launch xcar_bringup urdf2tf.launch.py`（或 `xcar_description/display.launch.py`）。

## 3. 节点与数据流

```
/scan ──→ scan_repub ──→ /scan_ts ──→ scan_deskew ──→ /scan_cloud (PointCloud2, 激光系)
                                              └──────→ /scan_deskewed (LaserScan, 激光系，给 slam)
/odom ──→ odom_cov_repub ──→ /odom_cov ─┐
/imu  ──→ imu_repub     ──→ /imu_rotated ┴─→ ekf_node ──→ TF: odom -> base_footprint
                                                          /odom/filtered
miakenm.urdf ──→ robot_state_publisher ──→ TF: base_footprint -> base_link -> 雷达/IMU/轮子
```

| 节点 | 输入 | 输出 | 关键参数 |
|---|---|---|---|
| `robot_state_publisher` | `urdf/miakenm.urdf` | 静态 TF | 全部 fixed joint → `/tf_static` |
| `imu_repub` | `/imu` (`base_link`) | `/imu_rotated` (`base_link`) | `frame_id`, `mirror_mounting`, `estimate_gyro_bias`, `clock_offset` |
| `odom_cov_repub` | `/odom` | `/odom_cov` | `x/y_variance`, `yaw_variance`, `invert_x: False`, `clock_offset` |
| `scan_repub` | `/scan` | `/scan_ts` | `restamp: True`, `reliable: True`, `compensate_scan_time`, `clock_offset: 0.0`, `extra_backoff: 0.0`, `mirror: False` |
| `scan_deskew` | `/scan_ts` | `/scan_cloud`, `/scan_deskewed` | `world_frame: odom`, `robot_frame: base_footprint`, `publish_scan: true`, `time_increment_override: 0.0` |
| `ekf_node` | `/odom_cov`, `/imu_rotated` | TF `odom->base_footprint` | `config/ekf.yaml` |
| `odom2tf` | `/odom` | TF `odom->base_footprint` | `restamp: True`（仅 `use_ekf:=false`） |

`/odom` 本身保持原样，Nav2 等照常订阅；`/scan` 原始话题也保留。

## 4. 为什么要有这些节点（设计说明）

1. **时钟对齐**：2026-12-10 实测下位机 `/odom`、`/imu` 的 header 与上位机接收时刻只差
   ±20 ms，`/scan` 平均旧约 220 ms（≈ 扫描一圈 200 ms + 传输），说明时钟已同步。
   `scan_repub` 以下位机 `/scan` header（扫描起点）为基准，加 `clock_offset`
   （默认 0）和 `scan_time/2`，把时间戳对齐到**扫描中点**；
   这样逐帧使用真实采样时刻，不受 micro-ROS UDP 接收抖动影响。
   旧实现“接收时刻 - extra_backoff - 半圈”会让时间戳误差达 ±100 ms，
   旋转停转后表现为点云绕车转，已废弃。
   IMU/odom 也按 `header + clock_offset` 重打戳：固件 `/imu` 用 `mpu.update()`
   的采样时刻，`/odom` 用定时器计算时刻；上位机不再用接收时刻，避免
   micro-ROS/UDP 抖动直接变成 EKF 的角速度/里程计时间误差。
2. **运动畸变**：5 Hz 转镜雷达一圈 200 ms，224 束点各自采样时刻不同。车旋转时
   用单一时间戳变换整圈点，会把墙"糊"开。`scan_deskew` 按每束点真实时刻插值补偿，
   输出保持在**激光系**：`/scan_cloud` 给 Nav2 代价地图，`/scan_deskewed`
   （去畸变 LaserScan，同 frame、同 `t_mid`）给 `slam_toolbox` 建图。
   固件的 `time_increment` 必须与数组索引的时间顺序一致：本车 `index_angle=2π−θ`，
   所以固件已把它设为**负值**；若暂未烧固件，用 `time_increment_override:
   -0.000892857` 临时纠正，不要与固件修复同时生效。
3. **EKF 只信该信的**：轮式 odom 只取前进速度 `vx`，不使用固件预积分的 x/y
   位置（固件是用自己的 `odom.angle` 积分的，与 IMU 航向实测差约 90°，
   直接采信会“横着走”）；航向由 IMU 的 `vyaw` 积分主导，绝对位姿由
   `slam_toolbox` / `lidar_loc` 的扫描匹配纠正。下位机 `/imu` 已按 `base_link` 发布、静止时
   `linear_acceleration.z≈+9.8`（z 朝上）；但原始 vyaw 左转为负、右转为正，
   `imu_repub` 用 `mirror_mounting` 取反后再给 EKF。物理前进时固件 `vx` 为正，
   `invert_x: False`，EKF 前进为正。
   实测 0.6 rad/s 指令、实际约 1.1 rad/s 时，`imu0_twist_rejection_threshold: 5.0`
   （5σ≈0.5 rad/s）会把 IMU `vyaw` 成批拒绝，EKF 角速度只有 0.598，
   `map->odom` 3 秒被修正约 0.71 rad（40°）；已改为 20.0（20σ≈2 rad/s），
   覆盖目标转速并保留异常尖峰保护。
4. **零偏**：`imu_repub` 在"已指令停止且 vyaw 足够小"时滑动平均估计陀螺零偏并扣除，
   估计值周期性打进日志。
5. **扫描方向镜像**：部分转镜雷达的角度方向与 ROS 逆时针约定相反，直接用会让
   建图/定位的左右整体镜像。`scan_repub` 的 `mirror: True` 会绕激光系 x 轴镜像
   （`ranges` 反序、`angle_min/max` 取负），前后不变、左右互换。

## 5. 验证

```bash
ros2 topic hz /scan_ts        # ≈5 Hz
ros2 topic hz /scan_cloud     # ≈5 Hz（use_deskew:=true 时）
ros2 topic hz /scan_deskewed  # ≈5 Hz，去畸变 LaserScan，给 slam
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_monitor odom base_footprint   # Average Delay 应为几十 ms
ros2 topic echo /odom/filtered --once
```

## 6. 注意

- Python 脚本首行必须是 `#!/usr/bin/python3`（Humble 的 `rclpy` 只认系统 py3.10）。
- 新增脚本要加进 `CMakeLists.txt` 的 `install(PROGRAMS)`。
- `odom -> base_footprint` **只能有一个发布者**：EKF 或 `odom2tf`，不要同时开。
- `scan_deskew` 查 TF 时用 `Time()`（零时刻 = 最新可用），不要查 `now()`，
  否则会因"未来时刻"抛外推异常并整帧丢弃。
