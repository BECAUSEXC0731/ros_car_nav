"""启动激光定位。独立调试可附带地图服务和 RViz，本体 TF 和扫描数据由外部提供。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_dir = get_package_share_directory('xcar_jiguang')
    nav_dir = get_package_share_directory('xcar_nav')

    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    with_rviz = LaunchConfiguration('use_rviz')
    start_map_server = LaunchConfiguration('start_map_server')

    declare_namespace = DeclareLaunchArgument(
        'namespace', default_value='',
        description='ROS 命名空间，例如 diff、mecanum')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_dir, 'config', 'lidar_loc.yaml'),
        description='lidar_loc 参数文件')
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(nav_dir, 'maps', 'qinshi.yaml'),
        description='调试用静态地图')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='是否启动 RViz2')
    declare_start_map_server = DeclareLaunchArgument(
        'start_map_server', default_value='true',
        description='是否启动共享 map_server；多机时由上层启动，传 false')

    # 整车启动已提供 /map，关闭此处的地图服务以免重复发布。
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_yaml,
                     'topic_name': 'map',
                     'frame_id': 'map',
                     'use_sim_time': False}],
        condition=IfCondition(start_map_server))

    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_debug',
        output='screen',
        parameters=[{'autostart': True, 'node_names': ['map_server'],
                     'use_sim_time': False}],
        condition=IfCondition(start_map_server))

    # 给 YAML 加上命名空间，使参数匹配各车的 lidar_loc。
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True),
        allow_substs=True)

    lidar_loc = Node(
        package='xcar_jiguang',
        executable='lidar_loc',
        name='lidar_loc',
        output='screen',
        parameters=[configured_params])

    robot_nodes = GroupAction([
        PushRosNamespace(namespace),
        lidar_loc,
    ])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav_dir, 'rviz', 'nav2_view.rviz')],
        condition=IfCondition(with_rviz))

    return LaunchDescription([
        declare_namespace,
        declare_params,
        declare_map,
        declare_rviz,
        declare_start_map_server,
        map_server,
        map_lifecycle,
        robot_nodes,
        rviz,
    ])
