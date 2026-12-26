# xcar_description —— 机器人 URDF 模型

小车几何、固定 TF 和 RViz 配置。实际使用 `miakenm.urdf`，由
`xcar_bringup` 的 `robot_state_publisher` 加载；`display.launch.py` 可单独查看模型。

## 1. 文件说明

| 文件 | 说明 |
|---|---|
| `urdf/miakenm.urdf` | **当前实车模型**，包含完整 visual 细节（全部为 `fixed` joint） |
| `urdf/xcar.urdf` | 旧版简单模型，保留作对照/回退；不要和新标定混用 |
| `launch/display.launch.py` | 只启动 `robot_state_publisher` + RViz，查看模型 |
| `rviz/model.rviz` | 模型查看配置：Fixed Frame = `base_footprint`，只含 Grid + RobotModel |
| `rviz/display.rviz` | 建图/导航用配置：Fixed Frame = `map`，含 Map `/map`、LaserScan `/scan_ts` 等 |

## 2. 坐标系（miakenm.urdf）

```text
base_footprint                      地面投影（URDF 根，与 EKF 的 base_link_frame 一致）
└── base_joint (fixed, z=0.05)
    └── base_link                   车体
        ├── front_marker            x=+0.15（车头红色标记）
        ├── 四个车轮                x=±0.10, y=±0.12, z=-0.02
        ├── imu_joint → imu_link    z=0.03, yaw=-0.6109（-35°）
        ├── laser_joint → laser_link    z=0.075, yaw=2.4435（140°）
        └── laser_frame_joint → laser_frame  z=0.075, yaw=2.9671（170°）
```

> `/scan` 的 `frame_id` 是 **`laser_frame`**，不是 `laser_link`。
> `base_joint`、两个 laser joint、`imu_joint` 的 origin 是建图/定位标定过的，
> **不要为了视觉好看去改它们**。

## 3. 使用

```bash
ros2 launch xcar_description display.launch.py
# 自定义模型路径：
ros2 launch xcar_description display.launch.py model:=/abs/path/to/robot.urdf
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `model` | `<share>/urdf/miakenm.urdf` | URDF 绝对路径 |

本 launch 自己启动 `robot_state_publisher`，不 include `xcar_bringup`，避免包间循环依赖。

## 4. 修改指引

- **只改 visual**（尺寸、颜色、位置）不会影响 TF；可以自由调整。
- **改 `base_joint` / `laser_joint` / `laser_frame_joint` / `imu_joint` 的 origin
  会改变标定结果**，必须重新做方向/建图验证，不能只看 RViz 顺眼。
- 车体尺寸变化时，同步 `xcar_nav/config/nav2_params.yaml` 里的 `footprint`，
  否则避障会不准。
- 所有 joint 都是 `fixed`，**没有** `joint_state_publisher`，也不需要 `/joint_states`。
- 改 URDF 后必须重启 `robot_state_publisher` / launch 和 RViz，不会热加载。
