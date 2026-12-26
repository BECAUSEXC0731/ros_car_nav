# roscar_nav_last

基于 **ROS 2 Humble** 的差速小车 SLAM / 定位 / 导航工作空间。

下位机（STM32 + 转镜激光雷达）通过 micro-ROS 发布 `/scan`、`/odom`、`/imu`，
上位机负责 **TF 融合 → 建图 → 定位 → Nav2 导航**。

---

## 1. 功能包一览

| 功能包 | 作用 | 启动入口 |
|---|---|---|
| `xcar_description` | URDF 模型 + RViz 显示 | `ros2 launch xcar_description display.launch.py` |
| `xcar_bringup` | 本体启动：URDF→静态 TF、EKF 融合、雷达时间戳/去畸变 | `ros2 launch xcar_bringup robot_base.launch.py` |
| `slam_pkg` | slam_toolbox / Cartographer 建图 | `ros2 launch slam_pkg slam_robot.launch.py` 或 `cartographer_2d.launch.py` |
| `xcar_jiguang` | 纯激光地图匹配定位（**替代 AMCL**，发布 `map -> odom`） | `ros2 launch xcar_jiguang lidar_loc.launch.py` |
| `xcar_nav` | Nav2 导航（静态地图 + 定位 + 规划控制） | `ros2 launch xcar_nav navigation.launch.py` |
| `xcar_fleet` | 双车协同：安全避让、领航-跟随、任务分配 | `ros2 launch xcar_fleet fleet.launch.py` |

依赖关系：

```
xcar_nav ──→ xcar_jiguang / xcar_bringup / xcar_description
slam_pkg ──→ xcar_bringup / xcar_description
```

各包详细说明见 `src/<包名>/README.md`。

---

## 2. 环境依赖

- Ubuntu 22.04 + ROS 2 Humble
- 系统 Python **3.10**（Humble 的 `rclpy` 不认 conda 的 python，脚本已写死 `/usr/bin/python3`）

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox ros-humble-robot-localization \
                 ros-humble-tf2-tools libopencv-dev
```

下位机连接（另起终端）：

```bash
docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:$ROS_DISTRO \
  udp4 --port 8888 -v6
```

启动后确认数据：

```bash
ros2 topic hz /scan     # ≈5 Hz（转镜雷达一圈 200 ms）
ros2 topic hz /odom
ros2 topic hz /imu
```

---

## 3. 编译

```bash
cd ~/roscar_nav_last
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

只改某个包时：`colcon build --packages-select <包名>`。
（`build/`、`install/`、`log/` 是编译产物，不需要提交。）

---

## 4. 常用流程

### 4.1 建图

```bash
ros2 launch slam_pkg slam_robot.launch.py          # slam_toolbox；加 use_rviz:=true 开 RViz
# 或换 Cartographer 2D（二选一，勿同时启动）：
ros2 launch slam_pkg cartographer_2d.launch.py     # 加 use_rviz:=true 开 RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 另开终端遥控跑一圈
```

跑完存图（直接存进 `xcar_nav/maps/`）：

```bash
ros2 run nav2_map_server map_saver_cli -f src/xcar_nav/maps/新地图名
colcon build --packages-select xcar_nav
```

### 4.2 导航

```bash
ros2 launch xcar_nav navigation.launch.py                       # 默认地图 maps/qinshi.yaml
ros2 launch xcar_nav navigation.launch.py map:=$PWD/src/xcar_nav/maps/qinshi.yaml use_rviz:=true
```

RViz 里：先 **2D Pose Estimate** 给初值 → 再 **2D Goal Pose** 下目标。

命令行直接下发目标点（不用 RViz）：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

> ⚠️ 建图与导航**不能同时运行**：`map -> odom` 会分别由建图（slam_toolbox /
> Cartographer）与 `lidar_loc` 发布，互相抢发；两套建图 launch 也互斥。

---

## 5. 数据流与 TF 权责

```mermaid
graph LR
  SCAN["/scan<br/>(下位机)"] --> REPUB["scan_repub<br/>重打戳对齐时钟"]
  REPUB --> TS["/scan_ts"]
  TS --> DESKEW["scan_deskew<br/>运动畸变补偿"]
  DESKEW --> CLOUD["/scan_cloud<br/>(PointCloud2, 激光系)"]

  ODOM["/odom<br/>(下位机)"] --> COV["odom_cov_repub<br/>修正协方差"]
  COV --> EKF["ekf_node<br/>robot_localization"]
  IMU["/imu<br/>(下位机)"] --> IREP["imu_repub<br/>frame/零偏"]
  IREP --> EKF
  EKF --> TF1["TF: odom → base_footprint"]

  MAP["/map<br/>map_server"] --> LL["lidar_loc<br/>扫描匹配"]
  CLOUD --> LL
  LL --> TF2["TF: map → odom"]

  TF1 --> NAV2["Nav2<br/>planner / controller"]
  TF2 --> NAV2
  NAV2 --> CMD["/cmd_vel_nav"] --> SMOOTH["velocity_smoother"] --> CV["/cmd_vel<br/>(下位机)"]
```

| TF 段 | 唯一发布者 | 说明 |
|---|---|---|
| `base_footprint → base_link → 雷达/IMU/轮子` | `robot_state_publisher`（`miakenm.urdf`） | 全部 fixed joint，无关节状态发布器 |
| `odom → base_footprint` | `ekf_node`（默认）或 `odom2tf`（`use_ekf:=false`） | **只能有一个**发布者 |
| `map → odom` | 建图时 slam_toolbox 或 Cartographer；导航时 `lidar_loc` | 只能有一个发布者 |

关键话题：

| 话题 | 类型 | 发布者 |
|---|---|---|
| `/scan` / `/scan_ts` | `LaserScan` | 下位机 / `scan_repub` |
| `/scan_cloud` | `PointCloud2` | `scan_deskew`（去畸变，激光系） |
| `/odom` / `/odom_cov` / `/odom/filtered` | `Odometry` | 下位机 / `odom_cov_repub` / `ekf_node` |
| `/imu_rotated` | `Imu` | `imu_repub` |
| `/amcl_pose` | `PoseWithCovarianceStamped` | `lidar_loc`（沿用 AMCL 话题名） |
| `/cmd_vel` | `Twist` | `velocity_smoother` → 下位机 |

---

## 6. 目录结构

```
roscar_nav_last/
├── README.md                 本文件
├── 指令.txt                   常用命令速查
├── src/
│   ├── xcar_description/     URDF + RViz
│   ├── xcar_bringup/         本体启动（TF / EKF / 雷达预处理）
│   ├── slam_pkg/             建图
│   ├── xcar_jiguang/         纯激光定位
│   └── xcar_nav/             Nav2 导航 + 地图
├── tools/                    离线验证 / 实车诊断脚本（见 tools/README.md）
├── build/ install/ log/      编译产物
```

---

## 7. 约定与坑

1. **TF 不能抢发**：`odom -> base_footprint` 只由 EKF（或 `odom2tf`）发布；
   `map -> odom` 只由建图（slam_toolbox 或 Cartographer）或 `lidar_loc`（导航）发布。
2. **下位机时钟比上位机旧 0.4~0.7 s**，所以 `scan_repub` / `odom2tf` 会按接收时刻重打戳；
   `scan_repub` 还会减去 `scan_time/2` 把时间戳对齐到扫描中点。
3. **转镜雷达有运动畸变**：一圈 200 ms 内车位姿在变，单一时间戳会把整圈"糊"开，
   必须用 `scan_deskew` 输出的 `/scan_cloud`（保持在激光系，否则射线清除会错）。
4. **轮子里程计 yaw 不可信**（实测方向反 + 比例约 48%），EKF 的 `odom0_config`
   已把 yaw 关闭，航向靠 IMU 陀螺积分 + 激光匹配兜底。详见 `xcar_bringup/README.md`。
5. **Python 节点必须用 `#!/usr/bin/python3`**，且新增脚本要加进
   `CMakeLists.txt` 的 `install(PROGRAMS)`，否则 `ros2 run` 找不到。
6. 改了 RViz 配置要**重启 RViz** 才生效。

---

## 8. 排障速查

| 现象 | 先查什么 |
|---|---|
| RViz 里点云和地图对不上、整体滞后 | `ros2 run tf2_ros tf2_monitor map base_link` 看 Delay；确认 `/scan_ts` 有数据 |
| 旋转时局部代价地图糊成一片 | `ros2 topic hz /scan_cloud` 是否 ≈5 Hz（`scan_deskew` 是否在跑） |
| 定位不动 / 位姿乱跳 | `lidar_loc` 日志里的"质量"是否 >0.9；是否点过 2D Pose Estimate |
| 车不动但 RViz 有路径 | `ros2 topic echo /cmd_vel`；确认下位机订阅同一话题 |
| 局部代价地图"脏块" | 多为被墙遮挡区域的历史标记（Nav2 固有行为），停车 3 s 会自动清理 |

更多诊断脚本与用法：`tools/README.md`。

---

## 9. 双车协同（diff 差速 + mecanum 麦克纳姆）

一台上位机同时控制两台车，共用一个 DDS domain、一张共享地图：

| 项目 | diff（差速） | mecanum（麦克纳姆） |
|---|---|---|
| namespace | `/diff` | `/mecanum` |
| frame 前缀 | `diff/` | `mecanum/` |
| 固件 NVS `ns` | `diff` | `mecanum` |
| 固件 UDP 端口 | `8888` | `8889` |
| 固件 `kin_type` | `0` | `1` |
| URDF | `differ.urdf` | `miakenm.urdf` |
| IMU 安装 | 反面，`imu_mirror_mounting=false` | 正面，`imu_mirror_mounting=true` |
| Nav2 底盘 | 关闭 y 采样/速度 | 全向，保留 y |

### 9.1 固件：同一份固件，不同 NVS

固件在 `~/桌面/X_roscar`，已支持 NVS 配置 `port`、`ns`（配网页新增）和 `cmd_vel` 500 ms 看门狗。两台车烧同一份新固件，配网页分别设置上表 NVS。

启动两个 agent：

```bash
docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:$ROS_DISTRO \
  udp4 --port 8888 -v6

docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:$ROS_DISTRO \
  udp4 --port 8889 -v6
```

验证隔离：

```bash
ros2 node list | grep xcar_node        # /diff/xcar_node、/mecanum/xcar_node
ros2 topic list | grep -E '^/(diff|mecanum)/(scan|odom|imu|cmd_vel)$'
ros2 topic hz /diff/scan
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/diff/cmd_vel   # 只有 diff 动
```

### 9.2 建共享地图（只用一台车）

1. 停掉两车导航与 `lidar_loc`。
2. 只用 diff 建图：

```bash
ros2 launch slam_pkg slam_robot.launch.py \
  namespace:=diff frame_prefix:=diff/ \
  model:=$PWD/src/xcar_description/urdf/differ.urdf \
  ekf_params:=$PWD/src/xcar_bringup/config/diff_ekf.yaml \
  imu_mirror_mounting:=false
```

3. 保存地图并重编译：

```bash
ros2 run nav2_map_server map_saver_cli -f src/xcar_nav/maps/shared \
  --ros-args -p map_subscribe_transient_local:=true
colcon build --packages-select xcar_nav
source install/setup.bash
```

4. 按两车在共享地图中的实际起点，修改：
   - `src/xcar_jiguang/config/diff_lidar_loc.yaml` 的 `initial_pose`
   - `src/xcar_jiguang/config/mecanum_lidar_loc.yaml` 的 `initial_pose`

### 9.3 启动双车

```bash
ros2 launch xcar_fleet fleet.launch.py use_rviz:=true
# 可选：use_safety:=false 关闭安全层；use_follow:=true 启动跟随；
#       use_fleet_manager:=true 启动任务分配
```

配置入口：`src/xcar_nav/config/robots.yaml`（两车身份、frame、参数文件、IMU 安装）；安全/跟随/任务参数在 `src/xcar_fleet/config/`。

分别下发目标：

```bash
ros2 action send_goal /diff/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
ros2 action send_goal /mecanum/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
```

速度安全链（默认开启）：

```
Nav2 -> cmd_vel_raw -> collision_monitor -> cmd_vel_safe -> peer_safety -> cmd_vel -> 固件
```

- `peer_cloud`：对方车体 footprint 的合成点云（`map` 系），补足激光盲区。
- `collision_monitor`：激光 + peer 点云，减速/停车。
- `peer_safety`：基于 TF 距离的最终门控，TF/命令丢失时持续输出零速。
- 固件 500 ms `cmd_vel` 看门狗：断网/上位机崩溃时自动停车。

### 9.4 RViz 初始位姿、目标点与性能

**手动设置初始位姿**

默认 `set_initial_pose: false`，两车都在 RViz 里手动给初值：

1. `use_rviz:=true` 会启动两个轻量窗口：diff 用 `diff.rviz`，mecanum 用 `mecanum.rviz`。
2. 等 `map_server` 发布 `/map`、窗口出现地图后，在 diff 窗口点 **2D Pose Estimate**，点在地图上 diff 的实际位置；它发布 `/diff/initialpose`。mecanum 窗口同理发布 `/mecanum/initialpose`。
3. `lidar_loc` 日志会出现“初始化位姿（RViz 2D Pose Estimate / initialpose）”，随后 `map -> diff/base_footprint` 出现。
4. 想恢复自动初值：在 `diff_lidar_loc.yaml` / `mecanum_lidar_loc.yaml` 中把 `set_initial_pose: true` 并填 `initial_pose`；需要粗搜索再开 `global_relocalize`。

**分别给导航点**

- diff 窗口点 **2D Goal Pose** → 发布 `/diff/goal_pose`。
- mecanum 窗口点 **2D Goal Pose** → 发布 `/mecanum/goal_pose`。
- Nav2 的 `bt_navigator` 已订阅 `<ns>/goal_pose`，两车目标互不干扰。

**性能优化（默认已应用）**

- RViz 精简显示：默认显示 `/map`、RobotModel、LaserScan、Path、Global/Local Costmap，帧率 15 Hz；Odometry/IMU 默认关闭；视角已改为以 map 原点为中心俯视。
- Nav2：`controller_frequency` 15→10 Hz；全局代价地图 update/publish 降为 2 Hz 且 `always_send_full_costmap: false`；局部代价地图 update 5 Hz / publish 2 Hz；DWB 采样 `vx/vy/vtheta` 降为 10/5/15（diff 的 vy 仍为 1）。
- 若仍卡顿：`use_rviz:=false` 只开一个窗口（`rviz2 -d src/xcar_nav/rviz/diff.rviz` 或 `mecanum.rviz`），或把 RViz 的 Frame Rate 降到 10；也可以只把 RViz 放到另一台电脑做显示。

### 9.5 跟随与任务分配

```bash
# 领航-跟随（diff 领航，mecanum 跟随；默认 offset_x=-1.0）
ros2 run xcar_fleet follow_controller.py --ros-args \
  -p leader:=diff -p follower:=mecanum -p offset_x:=-1.0

# 任务分配（读 tasks.yaml）
ros2 run xcar_fleet fleet_manager.py --ros-args \
  -p config:=$PWD/src/xcar_fleet/config/fleet.yaml
ros2 topic echo /fleet/status
```

注意事项：

- 建图与导航互斥；不要同时跑建图（slam_toolbox / Cartographer）和 `lidar_loc`，也不要两车同时建图。
- 共享地图只保留一个全局 `map_server`（`/map`）。
- 差速车 Nav2 已关闭 y 速度/采样；麦轮 EKF 已开启 vy，实车先验证横移方向与 odom 符号。
- 两车 IMU 安装面相反：diff `imu_mirror_mounting=false`，mecanum `true`。
- 单机用法不变：`ros2 launch xcar_nav navigation.launch.py` 仍可用。
