import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    bringup_dir = get_package_share_directory('xcar_bringup')
    description_dir = get_package_share_directory('xcar_description')

    namespace = LaunchConfiguration('namespace')
    use_ekf = LaunchConfiguration('use_ekf')
    use_deskew = LaunchConfiguration('use_deskew')
    model = LaunchConfiguration('model')
    frame_prefix = LaunchConfiguration('frame_prefix')
    odom_frame = LaunchConfiguration('odom_frame')
    base_frame = LaunchConfiguration('base_frame')
    base_link_frame = LaunchConfiguration('base_link_frame')
    laser_frame = LaunchConfiguration('laser_frame')
    ekf_params = LaunchConfiguration('ekf_params')
    imu_mirror_mounting = LaunchConfiguration('imu_mirror_mounting')
    imu_gyro_scale = LaunchConfiguration('imu_gyro_scale')
    imu_stationary_gyro_threshold = LaunchConfiguration(
        'imu_stationary_gyro_threshold')

    declare_use_ekf = DeclareLaunchArgument(
        'use_ekf', default_value='true',
        description='是否启动 EKF')
    declare_use_deskew = DeclareLaunchArgument(
        'use_deskew', default_value='true',
        description='是否启动 scan_deskew（/scan_ts -> /scan_cloud）')

    declare_namespace = DeclareLaunchArgument(
        'namespace', default_value='',
        description='ROS 命名空间，例如 diff、mecanum')
    declare_model = DeclareLaunchArgument(
        'model',
        default_value=os.path.join(description_dir, 'urdf', 'miakenm.urdf'),
        description='URDF 绝对路径；差速车用 differ.urdf，麦轮用 miakenm.urdf')
    declare_frame_prefix = DeclareLaunchArgument(
        'frame_prefix', default_value='',
        description='TF frame 前缀，例如 diff/、mecanum/')
    declare_odom_frame = DeclareLaunchArgument(
        'odom_frame', default_value='odom',
        description='里程计系 frame')
    declare_base_frame = DeclareLaunchArgument(
        'base_frame', default_value='base_footprint',
        description='机器人基座 frame')
    declare_base_link_frame = DeclareLaunchArgument(
        'base_link_frame', default_value='base_link',
        description='IMU 输出 frame')
    declare_laser_frame = DeclareLaunchArgument(
        'laser_frame', default_value='laser_frame',
        description='激光 frame')
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params',
        default_value=os.path.join(bringup_dir, 'config', 'ekf.yaml'),
        description='EKF 参数文件')
    # 两车 IMU 安装面相反，由各车配置决定是否反转角速度。
    declare_imu_mirror_mounting = DeclareLaunchArgument(
        'imu_mirror_mounting', default_value='true',
        description='IMU 是否镜像安装（翻转 vyaw 符号）')
    declare_imu_gyro_scale = DeclareLaunchArgument(
        'imu_gyro_scale', default_value='1.02',
        description='陀螺比例校准系数')
    declare_imu_stationary_gyro_threshold = DeclareLaunchArgument(
        'imu_stationary_gyro_threshold', default_value='0.40',
        description='静止陀螺零偏估计的 |vyaw| 门槛 [rad/s]，默认覆盖 mecanum 零偏')

    # 将参数放到对应命名空间下，才能匹配各车的 ekf_node。
    configured_ekf = RewrittenYaml(
        source_file=ekf_params,
        root_key=namespace,
        param_rewrites={},
        convert_types=True)

    urdf2tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'urdf2tf.launch.py')),
        launch_arguments={
            'model': model,
            'frame_prefix': frame_prefix,
        }.items())

    imu_repub = Node(
        package='xcar_bringup',
        executable='imu_repub.py',
        name='imu_repub',
        output='screen',
        parameters=[{'frame_id': base_link_frame,
                     'mirror_mounting': ParameterValue(
                         imu_mirror_mounting, value_type=bool),
                     'gyro_scale': ParameterValue(
                         imu_gyro_scale, value_type=float),
                     'stationary_gyro_threshold': ParameterValue(
                         imu_stationary_gyro_threshold, value_type=float),
                     'clock_offset': 0.0}],
        condition=IfCondition(use_ekf))

    odom_cov_repub = Node(
        package='xcar_bringup',
        executable='odom_cov_repub.py',
        name='odom_cov_repub',
        output='screen',
        parameters=[{'frame_id': odom_frame,
                     'child_frame_id': base_frame,
                     'invert_x': False,
                     'clock_offset': 0.0}],
        condition=IfCondition(use_ekf))

    scan_repub = Node(
        package='xcar_bringup',
        executable='scan_repub.py',
        name='scan_repub',
        output='screen',
        parameters=[{'frame_id': laser_frame,
                     'restamp': True, 'reliable': True,
                     'clock_offset': 0.0, 'extra_backoff': 0.0,
                     'mirror': False}])

    # 点云用于定位和避障，重采样的 LaserScan 用于建图。
    scan_deskew = Node(
        package='xcar_bringup',
        executable='scan_deskew.py',
        name='scan_deskew',
        output='screen',
        parameters=[{'world_frame': odom_frame,
                     'robot_frame': base_frame,
                     'publish_scan': True,
                     'output_scan_topic': 'scan_deskewed',
                     'time_increment_override': 0.0}],
        condition=IfCondition(use_deskew))

    # EKF 与 odom2tf 互斥，确保 odom → base_footprint 只有一个发布者。
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_node',
        output='screen',
        parameters=[configured_ekf],
        remappings=[('odometry/filtered', 'odom/filtered')],
        condition=IfCondition(use_ekf))

    odom2tf = Node(
        package='xcar_bringup',
        executable='odom2tf',
        name='odom2tf',
        output='screen',
        parameters=[{'restamp': True,
                     'odom_frame': odom_frame,
                     'base_frame': base_frame,
                     'odom_topic': 'odom'}],
        condition=UnlessCondition(use_ekf))

    nodes = GroupAction([
        PushRosNamespace(namespace),
        urdf2tf,
        imu_repub,
        odom_cov_repub,
        scan_repub,
        scan_deskew,
        ekf_node,
        odom2tf,
    ])

    return LaunchDescription([
        declare_use_ekf,
        declare_use_deskew,
        declare_namespace,
        declare_model,
        declare_frame_prefix,
        declare_odom_frame,
        declare_base_frame,
        declare_base_link_frame,
        declare_laser_frame,
        declare_ekf_params,
        declare_imu_mirror_mounting,
        declare_imu_gyro_scale,
        declare_imu_stationary_gyro_threshold,
        nodes,
    ])
