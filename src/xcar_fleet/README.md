# xcar_fleet —— 双车协同层

在一台上位机上同时运行 **diff（差速）** 与 **mecanum（麦克纳姆）** 两套导航栈，并提供：

- 两车互相避让（合成 peer 点云 + collision_monitor + 最终距离门控）
- 领航-跟随 / 编队
- 中央任务分配

## 1. 目录

```
xcar_fleet/
├── config/
│   ├── fleet.yaml                       # 安全/跟随/任务参数
│   ├── tasks.yaml                       # 任务样例
│   ├── collision_monitor_diff.yaml      # diff 车安全区域
│   └── collision_monitor_mecanum.yaml   # mecanum 车安全区域
├── launch/
│   ├── fleet.launch.py                  # 双车顶层入口
│   └── safety.launch.py                 # peer_marker + collision_monitor + peer_safety
└── scripts/
    ├── peer_marker.py                   # 对方车体 footprint -> /<ns>/peer_cloud
    ├── peer_safety.py                   # cmd_vel_safe -> cmd_vel 最终距离门控
    ├── peer_filter.py                   # 可选：从本车 scan_cloud 剔除对方点
    ├── follow_controller.py             # 领航-跟随
    └── fleet_manager.py                 # 任务分配
```

两车身份/frame/参数文件统一由 `xcar_nav/config/robots.yaml` 描述，本包不重复维护。

## 2. 启动

先按根 README 完成共享地图与初始位姿设置，然后：

```bash
ros2 launch xcar_fleet fleet.launch.py use_rviz:=true
```

可选参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_safety` | `true` | 启动 collision_monitor + peer_safety；false 时 Nav2 直接输出 cmd_vel |
| `use_follow` | `false` | 启动 `follow_controller.py` |
| `use_fleet_manager` | `false` | 启动 `fleet_manager.py` |
| `use_rviz` | `false` | 启动 diff.rviz / mecanum.rviz 两套 RViz |
| `robots_yaml` | `xcar_nav/config/robots.yaml` | 双车配置 |
| `fleet_config` | `xcar_fleet/config/fleet.yaml` | 协同参数 |
| `tasks_yaml` | `xcar_fleet/config/tasks.yaml` | 任务列表 |
| `nav2_delay` | `3.0` | 等待本体/定位后启动 Nav2 的秒数 |

### RViz 操作与性能

- `use_rviz:=true` 启动两个轻量 RViz 窗口：`diff.rviz`、`mecanum.rviz`。
- 默认 `set_initial_pose: false`：等地图显示后，在对应窗口点 **2D Pose Estimate**（发布到 `/diff/initialpose` 或 `/mecanum/initialpose`）。
- 在对应窗口点 **2D Goal Pose**（发布到 `/diff/goal_pose` 或 `/mecanum/goal_pose`）；`bt_navigator` 已订阅 `<ns>/goal_pose`。
- 已默认降低负载：RViz 显示静态地图、RobotModel、LaserScan、Path、Global/Local Costmap，帧率 15 Hz；Odometry/IMU 默认关闭；Nav2 控制 10 Hz、全局/局部代价地图降频、`always_send_full_costmap: false`、DWB 采样降档。
- 仍卡顿时：`use_rviz:=false`，只开一个窗口，或把 RViz 放到另一台电脑。

## 3. 速度安全链

```
Nav2 controller -> cmd_vel_nav
velocity_smoother -> cmd_vel_raw
collision_monitor -> cmd_vel_safe      # 仅订阅 /<ns>/peer_cloud（车车避让）
peer_safety -> cmd_vel                 # TF 距离门控 + 命令/TF 超时零速
固件订阅 /<ns>/cmd_vel
```

- `peer_cloud` 在 `map` 系发布对方车体四角点，补足本车激光盲区。
- `collision_monitor` **只使用 `peer_cloud`，不订阅本车 `scan_ts`**：`stop/slowdown`
  多边形是全向的，本车扫描点含墙面/家具，车辆贴墙停放（< 0.45 m）时会持续误触发停车。
  墙体和普通障碍由 Nav2 局部/全局代价地图与控制器碰撞检测负责（RPP
  `use_collision_detection`、DWB `BaseObstacle`）。
- `PolygonStop` 半边长 0.30 m，对方车体角点进入即硬停车（正对时约两车中心距 0.45 m）；
  `max_points: 0` 表示任意角点进入就触发（原值 4 对只有 4 个点的 `peer_cloud` 永不触发）。
  连续减速由 `peer_safety` 按 0.45~0.80 m 线性缩放完成，避免两层同时乘 0.3。
- `peer_safety` 在没有新命令或 peer TF 丢失时**持续发布零速**并限频告警；固件还有
  500 ms cmd_vel 看门狗。排查时留意它的告警即可区分「缺 TF / 指令超时 / 距离触发」。
- 安全距离在 `fleet.yaml` 的 `safety` 段调整；临时绕过整条安全链可用
  `use_safety:=false`。

## 4. 跟随

```bash
ros2 run xcar_fleet follow_controller.py --ros-args \
  -p leader:=diff -p follower:=mecanum \
  -p offset_x:=-1.0 -p offset_y:=0.0
```

- `mode:=nav_follow`（默认）：把 leader 机体系下的期望位姿作为 `NavigateToPose` 目标发给 follower，带死区和抢占阈值。
- `mode:=direct_follow`：直接发 Twist 到 follower 的 `cmd_vel_raw`，经 collision_monitor + peer_safety；只适合空旷区域。
- 跟随距离应大于 leader 的膨胀/车体半径，否则 follower 会把 leader 当障碍。

## 5. 任务分配

编辑 `config/tasks.yaml` 后：

```bash
ros2 run xcar_fleet fleet_manager.py --ros-args \
  -p config:=$PWD/src/xcar_fleet/config/fleet.yaml
ros2 topic echo /fleet/status
ros2 service call /fleet/cancel std_srvs/srv/Trigger "{}"
```

按能力标签（`diff` / `mecanum` / `any`）和最近空闲车分配；两个目标距离小于 `min_task_separation` 时串行执行；失败重试一次。

## 6. 注意

- 跟随模式与任务模式不要同时给 follower 发目标。
- 建图与导航互斥；共享地图只保留一个全局 `map_server`。
- 两车 IMU 安装面相反：diff `imu_mirror_mounting=false`，mecanum `true`。
- 对方车体可能拉低 `lidar_loc` 匹配质量；必要时在对应命名空间启动 `peer_filter.py` 并使用 `scan_cloud_loc`。
