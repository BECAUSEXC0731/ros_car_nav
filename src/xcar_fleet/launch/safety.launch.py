"""按车启动车车碰撞监测与距离限速；peer_marker 合成对方车体点云。"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def launch_setup(context, *args, **kwargs):
    fleet_dir = get_package_share_directory('xcar_fleet')
    nav_dir = get_package_share_directory('xcar_nav')

    robots_yaml = LaunchConfiguration('robots_yaml').perform(context)
    with open(robots_yaml, 'r') as f:
        robots = yaml.safe_load(f)['robots']
    # 安全阈值读取包内 fleet.yaml，不继承上层的 fleet_config。
    with open(os.path.join(fleet_dir, 'config', 'fleet.yaml'), 'r') as f:
        fleet_cfg = yaml.safe_load(f) or {}
    safety = fleet_cfg.get('safety', {})

    actions = [
        Node(
            package='xcar_fleet',
            executable='peer_marker.py',
            name='peer_marker',
            output='screen',
            parameters=[{
                'robots_yaml': robots_yaml,
                'publish_rate': 10.0,
                'map_frame': 'map',
            }]),
    ]

    for r in robots:
        peers = [x for x in robots if x['name'] != r['name']]
        if not peers:
            continue
        # 车距检查仅使用列表中的第一辆其他车辆。
        peer = peers[0]
        ns = r['namespace']
        cm_yaml = os.path.join(
            fleet_dir, 'config', f'collision_monitor_{r["name"]}.yaml')
        configured_cm = ParameterFile(
            RewrittenYaml(
                source_file=cm_yaml,
                root_key=ns,
                param_rewrites={'use_sim_time': 'false'},
                convert_types=True),
            allow_substs=True)

        collision_monitor = Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[configured_cm])

        lifecycle = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['collision_monitor'],
                'use_sim_time': False,
            }])

        peer_safety = Node(
            package='xcar_fleet',
            executable='peer_safety.py',
            name='peer_safety',
            output='screen',
            parameters=[{
                'self_frame': r['frames']['base'],
                'peer_frame': peer['frames']['base'],
                'map_frame': 'map',
                'stop_distance': float(safety.get('stop_distance', 0.45)),
                'slow_distance': float(safety.get('slow_distance', 0.80)),
                'tf_timeout': float(safety.get('tf_timeout', 0.4)),
                'cmd_timeout': float(safety.get('cmd_timeout', 0.5)),
                'startup_grace': float(safety.get('startup_grace', 5.0)),
                'require_peer': bool(safety.get('require_peer', True)),
                'cmd_in': 'cmd_vel_safe',
                'cmd_out': 'cmd_vel',
                'rate': 20.0,
            }])

        actions.append(GroupAction([
            PushRosNamespace(ns),
            collision_monitor,
            lifecycle,
            peer_safety,
        ]))

    return actions


def generate_launch_description():
    nav_dir = get_package_share_directory('xcar_nav')
    declare_robots = DeclareLaunchArgument(
        'robots_yaml',
        default_value=os.path.join(nav_dir, 'config', 'robots.yaml'),
        description='双车配置 robots.yaml')
    return LaunchDescription([
        declare_robots,
        OpaqueFunction(function=launch_setup),
    ])
