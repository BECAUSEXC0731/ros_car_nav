"""在根命名空间发布共享的 /map，供定位和全局代价地图使用。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_dir = get_package_share_directory('xcar_nav')

    map_yaml = LaunchConfiguration('map')
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(nav_dir, 'maps', 'shiyanshi.yaml'),
        description='地图 yaml 路径；多机时统一传共享地图')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        respawn=True,
        parameters=[{
            'yaml_filename': map_yaml,
            'topic_name': 'map',
            'frame_id': 'map',
            'use_sim_time': False,
        }])

    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
            'use_sim_time': False,
        }])

    return LaunchDescription([
        declare_map,
        map_server,
        map_lifecycle,
    ])
