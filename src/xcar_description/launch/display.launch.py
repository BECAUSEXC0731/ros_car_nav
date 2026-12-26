import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """独立启动模型和 RViz，无需底盘数据或导航栈。"""
    description_dir = get_package_share_directory('xcar_description')
    default_model = os.path.join(description_dir, 'urdf', 'miakenm.urdf')

    declare_model = DeclareLaunchArgument(
        'model', default_value=default_model,
        description='URDF 的绝对路径')
    declare_frame_prefix = DeclareLaunchArgument(
        'frame_prefix', default_value='',
        description='TF frame 前缀，例如 diff/')
    declare_namespace = DeclareLaunchArgument(
        'namespace', default_value='',
        description='ROS 命名空间，例如 diff')

    robot_description = ParameterValue(
        Command(['cat ', LaunchConfiguration('model')]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': False,
                     'frame_prefix': LaunchConfiguration('frame_prefix')}])

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(description_dir, 'rviz', 'model.rviz')],
        output='screen')

    return LaunchDescription([
        declare_model,
        declare_frame_prefix,
        declare_namespace,
        robot_state_publisher,
        rviz2,
    ])
