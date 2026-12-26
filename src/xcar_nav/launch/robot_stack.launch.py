"""组装本体、激光定位和 Nav2；各子启动文件自行设置命名空间。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    nav_dir = get_package_share_directory('xcar_nav')
    bringup_dir = get_package_share_directory('xcar_bringup')
    jiguang_dir = get_package_share_directory('xcar_jiguang')

    # 在创建定时器前解析本车参数，避免延迟启动时读到另一辆车的配置。
    namespace = LaunchConfiguration('namespace').perform(context)
    model = LaunchConfiguration('model').perform(context)
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context)
    odom_frame = LaunchConfiguration('odom_frame').perform(context)
    base_frame = LaunchConfiguration('base_frame').perform(context)
    base_link_frame = LaunchConfiguration('base_link_frame').perform(context)
    laser_frame = LaunchConfiguration('laser_frame').perform(context)
    ekf_params = LaunchConfiguration('ekf_params').perform(context)
    imu_mirror_mounting = LaunchConfiguration(
        'imu_mirror_mounting').perform(context)
    imu_gyro_scale = LaunchConfiguration('imu_gyro_scale').perform(context)
    imu_stationary_gyro_threshold = LaunchConfiguration(
        'imu_stationary_gyro_threshold').perform(context)
    lidar_loc_params = LaunchConfiguration('lidar_loc_params').perform(context)
    nav2_params = LaunchConfiguration('nav2_params').perform(context)
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    nav2_delay = float(LaunchConfiguration('nav2_delay').perform(context))
    use_safety = LaunchConfiguration('use_safety').perform(context)

    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'robot_base.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'model': model,
            'frame_prefix': frame_prefix,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'base_link_frame': base_link_frame,
            'laser_frame': laser_frame,
            'ekf_params': ekf_params,
            'imu_mirror_mounting': imu_mirror_mounting,
            'imu_gyro_scale': imu_gyro_scale,
            'imu_stationary_gyro_threshold': imu_stationary_gyro_threshold,
        }.items())

    lidar_loc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(jiguang_dir, 'launch', 'lidar_loc.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'params_file': lidar_loc_params,
            'start_map_server': 'false',
            'use_rviz': 'false',
        }.items())

    nav2 = TimerAction(
        period=nav2_delay,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_dir, 'launch', 'nav2_robot.launch.py')),
            launch_arguments={
                'namespace': namespace,
                'params_file': nav2_params,
                'bt_xml': bt_xml,
                'use_safety': use_safety,
                'use_sim_time': 'false',
            }.items())])

    return [robot_base, lidar_loc, nav2]


def generate_launch_description():
    nav_dir = get_package_share_directory('xcar_nav')
    bringup_dir = get_package_share_directory('xcar_bringup')
    jiguang_dir = get_package_share_directory('xcar_jiguang')
    description_dir = get_package_share_directory('xcar_description')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='ROS 命名空间，例如 diff、mecanum'),
        DeclareLaunchArgument(
            'model',
            default_value=os.path.join(description_dir, 'urdf', 'miakenm.urdf'),
            description='URDF 绝对路径'),
        DeclareLaunchArgument(
            'frame_prefix', default_value='',
            description='TF frame 前缀，例如 diff/'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('base_link_frame', default_value='base_link'),
        DeclareLaunchArgument('laser_frame', default_value='laser_frame'),
        DeclareLaunchArgument(
            'ekf_params',
            default_value=os.path.join(bringup_dir, 'config', 'ekf.yaml')),
        DeclareLaunchArgument(
            'imu_mirror_mounting', default_value='true',
            description='IMU 是否镜像安装（diff=false，mecanum=true）'),
        DeclareLaunchArgument('imu_gyro_scale', default_value='1.02'),
        DeclareLaunchArgument(
            'imu_stationary_gyro_threshold', default_value='0.40',
            description='静止陀螺零偏估计的 |vyaw| 门槛 [rad/s]，默认覆盖 mecanum 零偏'),
        DeclareLaunchArgument(
            'lidar_loc_params',
            default_value=os.path.join(jiguang_dir, 'config', 'lidar_loc.yaml')),
        DeclareLaunchArgument(
            'nav2_params',
            default_value=os.path.join(nav_dir, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument(
            'bt_xml',
            default_value=os.path.join(
                nav_dir, 'behavior_trees', 'navigate_to_pose_smooth.xml')),
        DeclareLaunchArgument(
            'nav2_delay', default_value='3.0',
            description='等待本体/定位起来的秒数再启动 Nav2'),
        DeclareLaunchArgument(
            'use_safety', default_value='false',
            description='true 时 Nav2 输出 cmd_vel_raw，走安全层'),
        OpaqueFunction(function=launch_setup),
    ])
