# CLAUDE.md —— roscar_nav_last 项目工作习惯

> 本文件在项目内每次会话自动加载。以下规则优先于默认行为。
> 详细背景见根目录 `README.md` 与各包 `README.md`，不要在本文件重复大段摘抄。

---

## 0. 输出规范（强制）

### A. 先思考，再行动

在任何实质操作**之前**——代码修改、调试、架构决策、多步命令、下最终结论——
先在回复正文中用 `<thinking>` 块输出推理过程：

- 对问题的理解与拆解；
- 考虑过的备选方案，以及放弃原因（适用时）；
- 选择当前方案的依据；
- 识别到的不确定性、假设或风险，并标注置信度（低 / 中 / 高）。

`<thinking>` 必须是**回复中可见的正文**，不能只停留在内部推理。
简单事实性问题可适当精简，但同样不得跳过验证、不得编造未确认的事实。

### B. 执行步骤可见

每次调用工具或修改文件时：

- 操作**前**说明：下一步要做什么、为什么这么做；
- 操作**后**用一句话总结观察或结果；
- 中途调整计划时，显式说明调整原因。

并行策略：无依赖的读取 / 搜索 / 诊断命令放在同一轮并行执行；
有写操作时，不并行修改同一文件。

### C. 最后给结论

完成思考与步骤展示后，再给出精炼的最终答案或变更摘要。
结论要可执行、可核对，不要用大段过程复述代替结论。

---

## 1. 项目定位

ROS 2 Humble 差速小车工作空间：下位机（STM32 + 转镜激光雷达，micro-ROS）
发布 `/scan`、`/odom`、`/imu`；上位机负责 **TF 融合 → 建图 → 纯激光定位 → Nav2 导航**。

| 包 | 职责 | 构建类型 |
|---|---|---|
| `xcar_description` | URDF 模型 + RViz | ament_cmake |
| `xcar_bringup` | 静态 TF、EKF 融合、雷达重打戳 / 去畸变 | ament_cmake |
| `slam_pkg` | slam_toolbox 建图 | ament_cmake |
| `xcar_jiguang` | 纯激光地图匹配定位，替代 AMCL，发布 `map -> odom` | ament_cmake |
| `xcar_nav` | Nav2 导航、参数、地图、RViz | ament_cmake |

目录约定：节点源码在 `src/<包>/src/`（Python 在 `scripts/`），参数在 `config/`，
启动文件在 `launch/`，地图在 `xcar_nav/maps/`，离线诊断脚本在根目录 `tools/`。

---

## 2. 构建与运行

```bash
cd ~/roscar_nav_last
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

- 只改一个包：`colcon build --packages-select <包名>`。
- 改完 launch / config / maps 后，导航前必须重新 `source install/setup.bash`。
- `build/`、`install/`、`log/` 为编译产物，**不要提交、不要在里面改源码**。
- 本机无单元测试、无 lint 配置；验证以「编译通过 + 实际启动 / 离线回放」为准。

---

## 3. 代码约定

1. **Python 一律系统解释器**：shebang 写 `#!/usr/bin/python3`，
   不要用 conda 的 python（Humble 的 `rclpy` 只认 py3.10）。
2. 新增 Python 脚本必须加入对应 `CMakeLists.txt` 的 `install(PROGRAMS ...)`，
   否则 `ros2 run` 找不到。
3. 本仓库注释、日志、文档以**中文**为主，沿用现有风格（解释「为什么」而非复述代码）。
4. 参数改动优先落在 `config/*.yaml`，不要把可调参数硬编码进 launch / 源码。
5. 新增 launch 参数用 `DeclareLaunchArgument`，并给出可用的默认值。
6. 不引入新的第三方依赖，除非明确说明用途并与现有 Humble 环境兼容。

---

## 4. 硬约束（违反会直接导致系统异常）

1. **TF 唯一发布者**
   - `odom -> base_footprint`：只由 `ekf_node`（或降级 `odom2tf`）发布，二选一。
   - `map -> odom`：建图时由 `slam_toolbox`，导航时由 `lidar_loc`；**二者不可同时运行**。
   - `base_footprint -> base_link -> 传感器`：只由 `robot_state_publisher` 发布。
2. **时间戳**：下位机时钟比上位机旧 0.4~0.7 s。涉及时间的节点必须走
   `scan_repub` 的重打戳逻辑，不要直接用下位机时间做 TF / 代价地图输入。
3. **转镜雷达去畸变**：一圈 200 ms，必须使用 `scan_deskew` 输出的 `/scan_cloud`
   （保持在激光系）；不要把整圈当成单一时刻处理。
4. **轮式 yaw 不可信**：EKF 的 `odom0_config` 已关闭 yaw，航向靠 IMU + 激光匹配。
   不要「顺手」把 yaw 打开来修复航向问题。
5. **建图与导航互斥**，切换流程时先停掉另一侧的全部节点。
6. **地图变更**：`map_saver_cli` 存到 `src/xcar_nav/maps/` 后，需重新编译 `xcar_nav`
   才会进入 `install/`。

---

## 5. 排障与验证

- 先看数据源，再看算法：`ros2 topic hz /scan`、`/odom`、`/scan_cloud`，再查 TF
  （`ros2 run tf2_ros tf2_monitor map base_link`）。
- 定位 / 代价地图问题，优先复用 `tools/` 下的离线与诊断脚本（见 `tools/README.md`），
  不要每次重新写临时脚本。
- 修改定位或 TF 相关逻辑后，至少跑一次离线仿真链路（`tools/lidar_sim.py` +
  `tools/jitter.py`）并记录前后差异；仅编译通过不等于验证完成。
- 结论中如实报告：哪些验证跑了、结果如何；没跑的测试要明确说明。

---

## 6. Git 约定

- 只在你被要求时提交；提交前先 `git status` / `git diff`，确认不包含
  `build/`、`install/`、`log/`、`__pycache__/`、bag 文件。
- 一次提交只做一件事，提交信息用中文描述「改了什么、为什么」。
- 不擅自改写历史、不强制推送、不删除他人未提交的改动。
