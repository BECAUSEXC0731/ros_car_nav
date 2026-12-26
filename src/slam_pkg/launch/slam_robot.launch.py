import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    """启动单车建图；同一辆车不能同时由 lidar_loc 发布 map → odom。"""
    slam_dir = get_package_share_directory('slam_pkg')
    bringup_dir = get_package_share_directory('xcar_bringup')
    description_dir = get_package_share_directory('xcar_description')

    use_rviz = LaunchConfiguration('use_rviz')
    use_deskew = LaunchConfiguration('use_deskew')
    scan_topic = LaunchConfiguration('scan_topic')
    namespace = LaunchConfiguration('namespace')
    frame_prefix = LaunchConfiguration('frame_prefix')
    model = LaunchConfiguration('model')
    slam_params = LaunchConfiguration('slam_params')
    ekf_params = LaunchConfiguration('ekf_params')
    imu_mirror_mounting = LaunchConfiguration('imu_mirror_mounting')
    imu_gyro_scale = LaunchConfiguration('imu_gyro_scale')

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='是否同时启动 RViz2')
    declare_use_deskew = DeclareLaunchArgument(
        'use_deskew', default_value='true',
        description='建图时是否启动 scan_deskew，生成去畸变 LaserScan')
    declare_scan_topic = DeclareLaunchArgument(
        'scan_topic', default_value='scan_deskewed',
        description='slam_toolbox 订阅的激光话题；相对名，回退用 scan_ts')
    declare_namespace = DeclareLaunchArgument(
        'namespace', default_value='',
        description='ROS 命名空间，例如 diff、mecanum')
    declare_frame_prefix = DeclareLaunchArgument(
        'frame_prefix', default_value='',
        description='TF frame 前缀，例如 diff/')
    declare_model = DeclareLaunchArgument(
        'model',
        default_value=os.path.join(description_dir, 'urdf', 'miakenm.urdf'),
        description='URDF 绝对路径')
    declare_slam_params = DeclareLaunchArgument(
        'slam_params',
        default_value=os.path.join(slam_dir, 'config', 'slam_params.yaml'))
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params',
        default_value=os.path.join(bringup_dir, 'config', 'ekf.yaml'),
        description='EKF 参数文件；多机时传对应车的 diff_ekf.yaml / mecanum_ekf.yaml')
    declare_imu_mirror = DeclareLaunchArgument(
        'imu_mirror_mounting', default_value='true',
        description='IMU 是否镜像安装（diff=false，mecanum=true）')
    declare_imu_gyro = DeclareLaunchArgument(
        'imu_gyro_scale', default_value='1.02')

    # TF 前缀独立于话题命名空间，需与本体的 frame 一致。
    base_frame = PythonExpression(["'", frame_prefix, "' + 'base_footprint'"])
    odom_frame = PythonExpression(["'", frame_prefix, "' + 'odom'"])
    base_link_frame = PythonExpression(["'", frame_prefix, "' + 'base_link'"])
    laser_frame = PythonExpression(["'", frame_prefix, "' + 'laser_frame'"])

    configured_slam = RewrittenYaml(
        source_file=slam_params,
        root_key=namespace,
        param_rewrites={
            'base_frame': base_frame,
            'odom_frame': odom_frame,
            'scan_topic': scan_topic,
        },
        convert_types=True)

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
            'use_deskew': use_deskew,
        }.items())

    # 默认使用去畸变的 LaserScan，不使用导航点云。
    slam = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        namespace=namespace,
        output='screen',
        parameters=[configured_slam, {'scan_topic': scan_topic}])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(description_dir, 'rviz', 'display.rviz')],
        condition=IfCondition(use_rviz))

    return LaunchDescription([
        declare_use_rviz,
        declare_use_deskew,
        declare_scan_topic,
        declare_namespace,
        declare_frame_prefix,
        declare_model,
        declare_slam_params,
        declare_ekf_params,
        declare_imu_mirror,
        declare_imu_gyro,
        robot_base,
        slam,
        rviz,
    ])
