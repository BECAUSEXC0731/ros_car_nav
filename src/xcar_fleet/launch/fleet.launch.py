"""两车共用地图，分别启动导航栈，可选安全层、跟随和任务分配。"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def resolve_path(p):
    if os.path.isabs(p):
        return p
    pkg, rest = p.split('/', 1)
    return os.path.join(get_package_share_directory(pkg), rest)


def launch_setup(context, *args, **kwargs):
    fleet_dir = get_package_share_directory('xcar_fleet')
    nav_dir = get_package_share_directory('xcar_nav')

    robots_yaml = LaunchConfiguration('robots_yaml').perform(context)
    fleet_config = LaunchConfiguration('fleet_config').perform(context)
    tasks_yaml = LaunchConfiguration('tasks_yaml').perform(context)
    use_safety = LaunchConfiguration('use_safety').perform(context)
    use_follow = LaunchConfiguration('use_follow').perform(context)
    use_fleet_manager = LaunchConfiguration('use_fleet_manager').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    nav2_delay = LaunchConfiguration('nav2_delay').perform(context)

    with open(robots_yaml, 'r') as f:
        root = yaml.safe_load(f)
    robots = root['robots']
    with open(fleet_config, 'r') as f:
        fleet_cfg = yaml.safe_load(f) or {}
    follow_cfg = fleet_cfg.get('follow', {})

    actions = []

    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'map_server.launch.py')),
        launch_arguments={'map': resolve_path(root['map'])}.items())
    actions.append(map_server)

    # 按车传入模型、TF 前缀和参数文件。
    for r in robots:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_dir, 'launch', 'robot_stack.launch.py')),
            launch_arguments={
                'namespace': r['namespace'],
                'model': resolve_path(r['model']),
                'frame_prefix': r['frame_prefix'],
                'odom_frame': r['frames']['odom'],
                'base_frame': r['frames']['base'],
                'base_link_frame': r['frames']['base_link'],
                'laser_frame': r['frames']['laser'],
                'ekf_params': resolve_path(r['ekf_params']),
                'lidar_loc_params': resolve_path(r['lidar_loc_params']),
                'nav2_params': resolve_path(r['nav2_params']),
                'imu_mirror_mounting': str(
                    r.get('imu_mirror_mounting', True)).lower(),
                'imu_gyro_scale': str(r.get('imu_gyro_scale', 1.02)),
                'imu_stationary_gyro_threshold': str(
                    r.get('imu_stationary_gyro_threshold', 0.05)),
                'use_safety': use_safety,
                'nav2_delay': nav2_delay,
            }.items())
        actions.append(stack)

    if use_safety.lower() == 'true':
        safety = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(fleet_dir, 'launch', 'safety.launch.py')),
            launch_arguments={'robots_yaml': robots_yaml}.items())
        actions.append(safety)

    if use_follow.lower() == 'true':
        actions.append(Node(
            package='xcar_fleet',
            executable='follow_controller.py',
            name='follow_controller',
            output='screen',
            parameters=[{
                'leader': follow_cfg.get('leader', 'diff'),
                'follower': follow_cfg.get('follower', 'mecanum'),
                'offset_x': float(follow_cfg.get('offset_x', -1.0)),
                'offset_y': float(follow_cfg.get('offset_y', 0.0)),
                'offset_yaw': float(follow_cfg.get('offset_yaw', 0.0)),
                'target_rate': float(follow_cfg.get('target_rate', 2.0)),
                'goal_deadband': float(follow_cfg.get('goal_deadband', 0.2)),
                'goal_preempt': float(follow_cfg.get('goal_preempt', 0.4)),
                'mode': follow_cfg.get('mode', 'nav_follow'),
            }]))

    if use_fleet_manager.lower() == 'true':
        actions.append(Node(
            package='xcar_fleet',
            executable='fleet_manager.py',
            name='fleet_manager',
            output='screen',
            parameters=[{
                'config': fleet_config,
                'robots_yaml': robots_yaml,
                'tasks_yaml': tasks_yaml,
            }]))

    # RViz 留在根命名空间，共享 /tf。
    if use_rviz.lower() == 'true':
        for r in robots:
            rviz_file = os.path.join(nav_dir, 'rviz', f'{r["name"]}.rviz')
            actions.append(Node(
                package='rviz2',
                executable='rviz2',
                name=f'rviz2_{r["name"]}',
                arguments=['-d', rviz_file],
                output='screen'))

    return actions


def generate_launch_description():
    nav_dir = get_package_share_directory('xcar_nav')
    fleet_dir = get_package_share_directory('xcar_fleet')

    declare_robots = DeclareLaunchArgument(
        'robots_yaml',
        default_value=os.path.join(nav_dir, 'config', 'robots.yaml'))
    declare_config = DeclareLaunchArgument(
        'fleet_config',
        default_value=os.path.join(fleet_dir, 'config', 'fleet.yaml'))
    declare_tasks = DeclareLaunchArgument(
        'tasks_yaml',
        default_value=os.path.join(fleet_dir, 'config', 'tasks.yaml'))
    declare_safety = DeclareLaunchArgument(
        'use_safety', default_value='true',
        description='是否启动 collision_monitor + peer_safety 安全层')
    declare_follow = DeclareLaunchArgument(
        'use_follow', default_value='false',
        description='是否启动领航-跟随控制器')
    declare_manager = DeclareLaunchArgument(
        'use_fleet_manager', default_value='false',
        description='是否启动中央任务分配器')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='是否启动 diff/mecanum 两套 RViz')
    declare_delay = DeclareLaunchArgument(
        'nav2_delay', default_value='3.0',
        description='等待本体/定位起来的秒数再启动 Nav2')

    return LaunchDescription([
        declare_robots,
        declare_config,
        declare_tasks,
        declare_safety,
        declare_follow,
        declare_manager,
        declare_rviz,
        declare_delay,
        OpaqueFunction(function=launch_setup),
    ])
