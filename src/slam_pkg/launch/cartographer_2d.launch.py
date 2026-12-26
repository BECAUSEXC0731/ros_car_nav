import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _topic_name(namespace, name):
    """相对话题名按节点命名空间补全，绝对名原样返回。"""
    if name.startswith('/'):
        return name
    namespace = namespace.strip('/')
    return f'/{namespace}/{name}' if namespace else f'/{name}'


def _launch_cartographer(context, *args, **kwargs):
    """把模板渲染到本次启动专用的临时 Lua，再启动 Cartographer 节点。"""
    namespace = LaunchConfiguration('namespace').perform(context)
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context)
    scan_topic = LaunchConfiguration('scan_topic').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    map_resolution = float(LaunchConfiguration('map_resolution').perform(context))
    lua_template = LaunchConfiguration('lua_template').perform(context)

    with open(lua_template, 'r', encoding='utf-8') as f:
        lua_text = f.read()

    # 与 slam_robot.launch.py 保持一致：map 不前缀，odom/base 按 frame_prefix 加前缀。
    map_frame = 'map'
    odom_frame = frame_prefix + 'odom'
    tracking_frame = frame_prefix + 'base_footprint'

    replacements = {
        '__MAP_FRAME__': map_frame,
        '__TRACKING_FRAME__': tracking_frame,
        '__PUBLISHED_FRAME__': odom_frame,
        '__ODOM_FRAME__': odom_frame,
        '__RESOLUTION__': f'{map_resolution:.3f}',
    }
    for key, value in replacements.items():
        lua_text = lua_text.replace(key, value)

    config_dir = tempfile.mkdtemp(prefix='cartographer_2d_')
    lua_path = os.path.join(config_dir, 'cartographer_2d.lua')
    with open(lua_path, 'w', encoding='utf-8') as f:
        f.write(lua_text)

    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        namespace=namespace,
        output='screen',
        arguments=[
            '-configuration_directory', config_dir,
            '-configuration_basename', 'cartographer_2d.lua',
        ],
        remappings=[
            ('scan', _topic_name(namespace, scan_topic)),
            ('odom', _topic_name(namespace, odom_topic)),
        ])

    # 把子图拼成 nav_msgs/OccupancyGrid，供 RViz 与 map_saver_cli 使用。
    occupancy_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        namespace=namespace,
        output='screen',
        parameters=[{
            'resolution': map_resolution,
            'publish_period_sec': 1.0,
        }])

    return [
        LogInfo(msg=(
            f'Cartographer: scan={_topic_name(namespace, scan_topic)}, '
            f'odom={_topic_name(namespace, odom_topic)}, '
            f'map->{odom_frame} (tracking={tracking_frame}), '
            f'resolution={map_resolution:.3f}, lua={lua_path}')),
        cartographer,
        occupancy_grid,
    ]


def generate_launch_description():
    """启动单车 Cartographer 2D 建图；与 slam_robot.launch.py / lidar_loc 互斥。"""
    slam_dir = get_package_share_directory('slam_pkg')
    bringup_dir = get_package_share_directory('xcar_bringup')
    description_dir = get_package_share_directory('xcar_description')

    use_rviz = LaunchConfiguration('use_rviz')
    use_deskew = LaunchConfiguration('use_deskew')
    scan_topic = LaunchConfiguration('scan_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    namespace = LaunchConfiguration('namespace')
    frame_prefix = LaunchConfiguration('frame_prefix')
    model = LaunchConfiguration('model')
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
        description='Cartographer 订阅的激光话题；相对名，回退用 scan_ts')
    declare_odom_topic = DeclareLaunchArgument(
        'odom_topic', default_value='odom/filtered',
        description='Cartographer 订阅的里程计话题；使用 EKF 融合输出')
    declare_map_resolution = DeclareLaunchArgument(
        'map_resolution', default_value='0.05',
        description='子图与 /map 栅格分辨率 [m]')
    declare_lua_template = DeclareLaunchArgument(
        'lua_template',
        default_value=os.path.join(
            slam_dir, 'config', 'cartographer_2d.lua.in'),
        description='Cartographer Lua 参数模板绝对路径')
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
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params',
        default_value=os.path.join(bringup_dir, 'config', 'ekf.yaml'),
        description='EKF 参数文件；多机时传对应车的 diff_ekf.yaml / mecanum_ekf.yaml')
    declare_imu_mirror = DeclareLaunchArgument(
        'imu_mirror_mounting', default_value='true',
        description='IMU 是否镜像安装（diff=false，mecanum=true）')
    declare_imu_gyro = DeclareLaunchArgument(
        'imu_gyro_scale', default_value='1.02')

    # TF 前缀独立于话题命名空间，需与本体 frame 一致。
    base_frame = PythonExpression(["'", frame_prefix, "' + 'base_footprint'"])
    odom_frame = PythonExpression(["'", frame_prefix, "' + 'odom'"])
    base_link_frame = PythonExpression(["'", frame_prefix, "' + 'base_link'"])
    laser_frame = PythonExpression(["'", frame_prefix, "' + 'laser_frame'"])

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

    def _launch_rviz(context, *args, **kwargs):
        """按需打开 RViz；命名空间模式下重映射 display.rviz 中的绝对话题名。"""
        use_rviz_value = LaunchConfiguration('use_rviz').perform(context).strip().lower()
        if use_rviz_value not in ('true', '1', 'yes', 'on'):
            return []
        rviz_namespace = LaunchConfiguration('namespace').perform(context).strip('/')
        remappings = []
        if rviz_namespace:
            # display.rviz 里的话题是绝对名，补上节点命名空间前缀才能看到对应车。
            for topic in ('map', 'map_updates', 'odom/filtered',
                          'robot_description', 'imu_rotated', 'scan_deskewed',
                          'plan', 'global_costmap/costmap',
                          'global_costmap/costmap_updates',
                          'local_costmap/costmap',
                          'local_costmap/costmap_updates', 'local_plan',
                          'cam_a/image_raw', 'initialpose', 'goal_pose',
                          'clicked_point'):
                remappings.append((f'/{topic}', f'/{rviz_namespace}/{topic}'))
        return [Node(
            package='rviz2',
            executable='rviz2',
            name=f'rviz2_{rviz_namespace}' if rviz_namespace else 'rviz2',
            arguments=['-d', os.path.join(description_dir, 'rviz', 'display.rviz')],
            remappings=remappings,
            output='screen')]

    cartographer = OpaqueFunction(function=_launch_cartographer)
    rviz = OpaqueFunction(function=_launch_rviz)

    return LaunchDescription([
        declare_use_rviz,
        declare_use_deskew,
        declare_scan_topic,
        declare_odom_topic,
        declare_map_resolution,
        declare_lua_template,
        declare_namespace,
        declare_frame_prefix,
        declare_model,
        declare_ekf_params,
        declare_imu_mirror,
        declare_imu_gyro,
        robot_base,
        cartographer,
        rviz,
    ])
