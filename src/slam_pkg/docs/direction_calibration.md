# 建图方向标定与排障（2026-12 定版）

本文记录"前进/后退、左右转、marker 朝向、map 朝向"反复出错的最终结论。
建图前如果方向又不对，先按本文顺序核对，不要同时改多个符号。

## 1. 最终数据流

```text
/odom  ──odom_cov_repub──► /odom_cov ─┐
                                       ├─► ekf_node ──► TF: odom -> base_footprint
/imu   ──imu_repub───────► /imu_rotated┘

/scan ──scan_repub──► /scan_ts ──scan_deskew──► /scan_deskewed ──► slam_toolbox
                                                                    └─► /map + TF: map -> odom

TF: base_footprint -> base_link -> laser_frame
```

关键点：**slam_toolbox 不订阅任何 odom 话题**，它只用 TF
`odom -> base_footprint`；EKF 的输入是 `/odom_cov` 和 `/imu_rotated`。

## 2. 最终参数（建图必须一致）

| 位置 | 参数 | 最终值 |
|---|---|---|
| `xcar_bringup/config/ekf.yaml` | `odom0_config` | **只开 vx**；x/y 关闭 |
| 同上 | `imu0_config` | **只开 vyaw** |
| 同上 | `base_link_frame` / `world_frame` | `base_footprint` / `odom` |
| `xcar_bringup/scripts/odom_cov_repub.py` | `invert_x` | `False` |
| `xcar_bringup/scripts/imu_repub.py` | `source_frame` / `frame_id` | 都是 `base_link` |
| 同上 | `mirror_mounting` | `True`（原始 vyaw 左负 → 输出左正） |
| 同上 | `publish_raw_orientation` | `False` |
| `xcar_bringup/scripts/scan_repub.py` | `clock_offset` / `extra_backoff` / `mirror` | `0.0` / `0.0` / `False` |
| `xcar_description/urdf/miakenm.urdf` | `base_joint` | `rpy="0 0 0"` |
| 同上 | `front_marker_joint` | `xyz="0.15 0 0.02"` |
| 同上 | `laser_link` | `rpy="0 0 2.4435"` |
| 同上 | `laser_frame` | `rpy="0 0 2.9671"` |
| `xcar_bringup/scripts/scan_deskew.py` | `publish_scan` / `output_scan_topic` | `True` / `scan_deskewed` |
| `slam_pkg/config/slam_params.yaml` | `base_frame` / `scan_topic` | `base_footprint` / `/scan_deskewed` |
| 同上 | `minimum_travel_distance` / `do_loop_closing` | `0.0` / `false`（小场地；0.0 允许纯旋转扫描） |

固件侧要求（ESP32 / X_roscar）：

- 正 `cmd_vel.linear.x` 驱动物理车头；
- `/odom` 的 `twist.linear.x` 在物理前进时为正；
- 固件内部 `odom.angle` / MPU 航向融合**不参与** ROS 位姿（EKF 只取 vx）；
- `/scan.time_increment` 必须为**负值**：本车 `index_angle=2π−θ`，索引增大对应采样更早；
  若暂未烧固件，用 `scan_deskew` 的 `time_increment_override=-0.000892857` 临时纠正。

## 3. 为什么会反复出错（根因）

1. **位置和朝向用了两个航向**
   - 早期 EKF 用固件预积分的 x/y 位置；固件 x/y 用固件内部 `odom.angle` 积分，
     而 EKF 的 yaw 来自 IMU。两者实测差约 90°，于是"前进"变成"横着走"。
   - 修正：EKF 只取轮速 `vx`，用 IMU 的 `vyaw` 自己积分 x/y，位置和朝向共用航向。

2. **前进符号和 marker 朝向是两件独立的事**
   - marker 朝向 = EKF yaw = IMU `vyaw`；
   - 前进/后退 = EKF 对轮速 `vx` 的积分；
   - map 的静态朝向 = `laser_frame`。
   - 所以"marker 对了但前进反"不是互斥，只需单独标定 `vx` 符号（`invert_x`）。

3. **IMU 背装**
   - 原始 `/imu.angular_velocity.z` 左转为负；`imu_repub` 的
     `mirror_mounting=True` 翻成左正，EKF 航向才正确。

4. **激光零位与车头差 180°**
   - `laser_frame` 原来 -10°，建图整体会被转 180°，marker 在 map 里指向车尾；
   - 改为 `laser_link=2.4435`、`laser_frame=2.9671`（各 +180°）后，map 静态朝向正确。

5. **重复 TF 发布者（最容易误判）**
   - 之前同时存在两个 `robot_state_publisher`（其中一个是 AMR_sim Gazebo 仿真），
     它们发布同名 `base_footprint/base_link`，marker 会忽正忽反，符号怎么改都"没效果"。
   - 建图前必须确认只有一个 `robot_state_publisher`，且没有 Gazebo/其他仿真在跑。

## 4. 建图前验证清单

```bash
# 1) 只有一个 robot_state_publisher，且没有 gazebo
ros2 node list | grep -E "robot_state_publisher|gazebo"

# 2) 前进时轮速 vx 为正
ros2 topic echo /odom_cov --once --field twist.twist.linear.x

# 3) 左转时 /imu_rotated 的 z 为正
ros2 topic echo /imu_rotated --once --field angular_velocity.z

# 4) 左转时 EKF yaw 增大
ros2 run tf2_ros tf2_echo odom base_footprint

# 5) 静态 TF 正确
ros2 run tf2_ros tf2_echo base_footprint base_link    # yaw 0
ros2 run tf2_ros tf2_echo base_link laser_frame       # yaw 170°
```

RViz 检查：

- Fixed Frame = `odom`：物理前进 → 模型向前；左转 → 向左；marker 在物理车头；
- Fixed Frame = `map`：重新建图后，marker 与物理车头一致，激光点贴在 map 墙上。

## 5. 注意

- 改 URDF / launch 后必须重启 launch **和 RViz**，`robot_state_publisher` 不会热加载；
- 方向问题按"odom 层（vx 符号）→ IMU 层（vyaw 符号）→ 激光/map 层（laser_frame）"
  分开查，不要一次改多个符号；
- 用错误方向建出的旧地图不要保存，修正后重新建图；
- 不要用原始 `/odom` 的 pose/yaw 判断方向（轮式 yaw 不可信）；建图用 TF，
  EKF 只取 `vx` + `vyaw`。
