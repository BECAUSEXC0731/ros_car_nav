# slam_pkg —— slam_toolbox / Cartographer 建图

用 `scan_deskew` 去畸变后的 `/scan_deskewed`（LaserScan）建 2D 栅格地图，
输出 `/map` 与 `map -> odom` TF。
建完图用 `map_saver_cli` 存成 pgm/yaml，给 `xcar_nav` 导航用。
提供两套建图后端，二选一启动：

- `slam_robot.launch.py`：slam_toolbox
- `cartographer_2d.launch.py`：Cartographer 2D（内置回环与位姿图优化）

## 1. 文件说明

| 文件 | 说明 |
|---|---|
| `launch/slam_robot.launch.py` | slam_toolbox 入口：机器人本体 + slam_toolbox（+ 可选 RViz） |
| `launch/cartographer_2d.launch.py` | Cartographer 入口：机器人本体 + cartographer_node + /map 栅格发布 |
| `config/slam_params.yaml` | slam_toolbox 参数，只列本车调过的值 |
| `config/cartographer_2d.lua.in` | Cartographer 2D 参数模板，launch 时按 frame_prefix 渲染 |
| `docs/direction_calibration.md` | 方向标定与建图排障记录 |
| `CMakeLists.txt` | 只安装 `launch/` 和 `config/`，无编译代码 |

## 2. 启动

```bash
cd ~/roscar_nav_last
source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 launch slam_pkg slam_robot.launch.py                 # 无 RViz
ros2 launch slam_pkg slam_robot.launch.py use_rviz:=true  # 带 RViz
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_rviz` | `false` | 是否同时启动 RViz2 |
| `use_deskew` | `true` | 启动 `scan_deskew`，生成去畸变 `/scan_deskewed` 给 slam |
| `scan_topic` | `/scan_deskewed` | slam 订阅的激光话题；回退用 `/scan_ts` |

回退到未去畸变（A/B 或 `scan_deskew` 异常时）：

```bash
ros2 launch slam_pkg slam_robot.launch.py use_deskew:=false scan_topic:=/scan_ts
```

## 3. 组成

```text
robot_base.launch.py（xcar_bringup）
  ├─ robot_state_publisher（miakenm.urdf）→ 静态 TF
  └─ ekf_node 或 odom2tf → TF: odom -> base_footprint

scan_deskew（xcar_bringup）
  /scan_ts → /scan_deskewed（LaserScan，激光系，stamp=扫描中点）

slam_toolbox（sync_slam_toolbox_node）
  /scan_deskewed → /map，TF: map -> odom
```

本 launch **不启动** AMCL、Nav2、`lidar_loc`、`odom2tf`（默认 `use_ekf:=true`），
避免抢发 `odom -> base_footprint` 或 `map -> odom`。

## 4. 数据流

```text
/odom  ──odom_cov_repub──► /odom_cov ─┐
                                       ├─► ekf_node ──► TF: odom -> base_footprint
/imu   ──imu_repub───────► /imu_rotated┘

/scan ──scan_repub──► /scan_ts ──scan_deskew──► /scan_deskewed ──► slam_toolbox
                                                                    └─► /map + TF: map -> odom
```

- slam_toolbox **不订阅**任何 odom/imu 话题，只用 `/scan_deskewed` + TF；
- `/scan_cloud`、`/odom/filtered` 是旁路，不参与建图；
- `/scan_ts` 是回退输入，A/B 时用 `scan_topic:=/scan_ts use_deskew:=false`；
- 方向标定细节见 [`docs/direction_calibration.md`](docs/direction_calibration.md)。

## 5. 建图流程

```bash
# 1) 起建图
ros2 launch slam_pkg slam_robot.launch.py use_rviz:=true

# 2) 另开终端遥控走一圈（慢一点，转弯别太快）
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3) 存图（直接存进导航包）
ros2 run nav2_map_server map_saver_cli -f src/xcar_nav/maps/新地图名
colcon build --packages-select xcar_nav
```

## 6. 参数要点（`config/slam_params.yaml`）

只列本车调过的值；未列出的参数使用 slam_toolbox Humble 默认值。

| 参数 | 值 | 说明 |
|---|---|---|
| `scan_topic` | `/scan_deskewed` | 去畸变 LaserScan；回退 `/scan_ts` |
| `map_update_interval` | `1.0` | 地图刷新间隔 [s]；降低 updateMap 持锁频率 |
| `resolution` | `0.05` | 栅格分辨率 [m]，与导航地图一致 |
| `max_laser_range` | `8.0` | 与 `/scan_deskewed` 的 `range_max` 对齐 |
| `minimum_time_interval` | `0.1` | 最快 10 Hz 处理扫描（默认 0.5） |
| `minimum_travel_distance` | `0.0` | 关闭纯平移门控，让原地旋转扫描也进入匹配；静止噪声大时再加 heading 门控 |
| `minimum_travel_heading` | `0.05` | 转约 2.9° 加一个节点（门控阶段基本不参与） |
| `transform_publish_period` | `0.02` | `map -> odom` 重发周期 [s] |
| `transform_timeout` | `0.4` | 显式设置，降低未来打戳；异常时回 0.5 |
| `scan_queue_size` | `3` | 默认 1；map 更新/CPU 抖动时少丢扫描 |
| `do_loop_closing` | `false` | 小场地诊断期关闭，避免误闭合导致全图阶跃 |
| `debug_logging` | `true` | 诊断期打开；稳定后改回 false |
| `ceres_preconditioner` | `JACOBI` | 本车调过；默认 `SCHUR_JACOBI` |

## 7. Cartographer 2D 建图

与 slam_toolbox 流程等价，只是换成 Cartographer 后端；**两套建图 launch 互斥**，
不要同时启动（都会发布 `map -> odom`）。

```bash
# 1) 起建图（默认订阅 /scan_deskewed + /odom/filtered）
ros2 launch slam_pkg cartographer_2d.launch.py use_rviz:=true

# 2) 遥控走一圈
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3) 存图（直接存进导航包）
ros2 run nav2_map_server map_saver_cli -f src/xcar_nav/maps/新地图名 \
  --ros-args -p map_subscribe_transient_local:=true
colcon build --packages-select xcar_nav
```

双车/命名空间模式（与 `slam_robot.launch.py` 参数接口一致）：

```bash
ros2 launch slam_pkg cartographer_2d.launch.py \
  namespace:=diff frame_prefix:=diff/ \
  model:=$PWD/src/xcar_description/urdf/differ.urdf \
  ekf_params:=$PWD/src/xcar_bringup/config/diff_ekf.yaml \
  imu_mirror_mounting:=false

ros2 run nav2_map_server map_saver_cli -f src/xcar_nav/maps/shared \
  --ros-args -r __ns:=/diff -p map_subscribe_transient_local:=true
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `scan_topic` | `scan_deskewed` | Cartographer 订阅的激光话题；回退用 `scan_topic:=scan_ts use_deskew:=false` |
| `odom_topic` | `odom/filtered` | EKF 融合里程计；不用原始 `/odom` 的轮式 yaw |
| `map_resolution` | `0.05` | 子图与 `/map` 分辨率 [m] |
| `lua_template` | `config/cartographer_2d.lua.in` | Lua 参数模板绝对路径 |

数据流与 TF 约定：

```text
robot_base.launch.py
  ├─ EKF → TF: odom -> base_footprint，话题 /odom/filtered
  └─ scan_deskew → /scan_deskewed（激光系，stamp=扫描中点）

cartographer_node
  ├─ 读 /scan_deskewed + /odom/filtered + TF
  ├─ TF: map -> odom（provide_odom_frame = false，published_frame = odom）
  └─ /submap_list → cartographer_occupancy_grid_node → /map
```

要点（`config/cartographer_2d.lua.in`）：

- `tracking_frame = <frame_prefix>base_footprint`，`published_frame = <frame_prefix>odom`，
  `provide_odom_frame = false`；与 EKF 的 `odom -> base_footprint` 分工，**不抢发**。
- `use_imu_data = false`：2D 建图不订阅 IMU 话题，航向来自 EKF（IMU 角速度）+ 激光匹配。
- 5 Hz 扫描下开启相关扫描匹配（`use_online_correlative_scan_matching`）并放宽
  `motion_filter` 的时间门槛；回环约束门槛 `min_score = 0.65` 降低小场地误匹配。
- 调整配置后需重新 `colcon build --packages-select slam_pkg`（或在源码目录直接改模板后重启）。
  每次启动的 Lua 会渲染到 `/tmp/cartographer_2d_*/cartographer_2d.lua`，日志里会打印路径。

## 8. 注意

- **不要和 `xcar_nav navigation.launch.py` / `xcar_jiguang lidar_loc` 同时运行**，
  它们也会发 `map -> odom`。
- 建图前确认只有一个 `robot_state_publisher`，且没有 Gazebo/其他仿真在跑。
- 建图质量差时，先查 TF（`tf2_monitor`）、`/scan_ts` 年龄和 `/scan_deskewed` 是否在发，
  再考虑调参；目标速度 0.5 m/s、1 rad/s，再快需要继续改善固件时间戳/扫描解析。
- 存图后的 pgm 若覆盖了正在用的地图，需 `colcon build --packages-select xcar_nav`
  并重启导航。
