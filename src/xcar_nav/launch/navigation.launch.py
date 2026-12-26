"""单机导航入口：地图服务、本体、定位、Nav2 和可选 RViz。双车使用 fleet.launch.py。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    nav_dir = get_package_share_directory('xcar_nav')
    bringup_dir = get_package_share_directory('xcar_bringup')
    jiguang_dir = get_package_share_directory('xcar_jiguang')
    description_dir = get_package_share_directory('xcar_description')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_rviz = LaunchConfiguration('use_rviz')
    nav2_delay = LaunchConfiguration('nav2_delay')
    namespace = LaunchConfiguration('namespace')
    frame_prefix = LaunchConfiguration('frame_prefix')
    model = LaunchConfiguration('model')
    ekf_params = LaunchConfiguration('ekf_params')
    lidar_loc_params = LaunchConfiguration('lidar_loc_params')
    imu_mirror_mounting = LaunchConfiguration('imu_mirror_mounting')
    imu_gyro_scale = LaunchConfiguration('imu_gyro_scale')
    imu_stationary_gyro_threshold = LaunchConfiguration(
        'imu_stationary_gyro_threshold')

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(nav_dir, 'maps', 'shiyanshi.yaml'),
        description='地图路径')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(nav_dir, 'config', 'nav2_params.yaml'),
        description='Nav2 参数文件')
    declare_rviz = DeclareLaunchArgument('use_rviz', default_value='false')
    declare_delay = DeclareLaunchArgument(
        'nav2_delay', default_value='3.0',
        description='等待机器人本体起来的秒数，再启动 Nav2')
    declare_namespace = DeclareLaunchArgument('namespace', default_value='')
    declare_frame_prefix = DeclareLaunchArgument('frame_prefix', default_value='')
    declare_model = DeclareLaunchArgument(
        'model',
        default_value=os.path.join(description_dir, 'urdf', 'miakenm.urdf'))
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params',
        default_value=os.path.join(bringup_dir, 'config', 'ekf.yaml'))
    declare_lidar_loc_params = DeclareLaunchArgument(
        'lidar_loc_params',
        default_value=os.path.join(jiguang_dir, 'config', 'lidar_loc.yaml'))
    declare_imu_mirror = DeclareLaunchArgument(
        'imu_mirror_mounting', default_value='true')
    declare_imu_gyro = DeclareLaunchArgument(
        'imu_gyro_scale', default_value='1.02')
    declare_imu_stationary_gyro = DeclareLaunchArgument(
        'imu_stationary_gyro_threshold', default_value='0.40',
        description='静止陀螺零偏估计的 |vyaw| 门槛 [rad/s]，默认覆盖 mecanum 零偏')

    # 空前缀对应单机默认 TF。
    odom_frame = PythonExpression(["'", frame_prefix, "' + 'odom'"])
    base_frame = PythonExpression(["'", frame_prefix, "' + 'base_footprint'"])
    base_link_frame = PythonExpression(["'", frame_prefix, "' + 'base_link'"])
    laser_frame = PythonExpression(["'", frame_prefix, "' + 'laser_frame'"])

    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'map_server.launch.py')),
        launch_arguments={'map': map_yaml}.items())

    robot_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'robot_stack.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'frame_prefix': frame_prefix,
            'model': model,
            'ekf_params': ekf_params,
            'lidar_loc_params': lidar_loc_params,
            'nav2_params': params_file,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'base_link_frame': base_link_frame,
            'laser_frame': laser_frame,
            'imu_mirror_mounting': imu_mirror_mounting,
            'imu_gyro_scale': imu_gyro_scale,
            'imu_stationary_gyro_threshold': imu_stationary_gyro_threshold,
            'nav2_delay': nav2_delay,
            'use_safety': 'false',
        }.items())

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav_dir, 'rviz', 'nav2_view.rviz')],
        condition=IfCondition(use_rviz))

    return LaunchDescription([
        declare_map,
        declare_params,
        declare_rviz,
        declare_delay,
        declare_namespace,
        declare_frame_prefix,
        declare_model,
        declare_ekf_params,
        declare_lidar_loc_params,
        declare_imu_mirror,
        declare_imu_gyro,
        declare_imu_stationary_gyro,
        map_server,
        robot_stack,
        rviz,
    ])
