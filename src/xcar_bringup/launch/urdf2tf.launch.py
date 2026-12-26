import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """两种底盘均为固定关节，只需发布静态 TF。"""
    urdf_tutorial_path = get_package_share_directory('xcar_description')
    xcar_model_path = urdf_tutorial_path + '/urdf/miakenm.urdf'
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(xcar_model_path),
        description='URDF 的绝对路径')
    action_declare_arg_frame_prefix = launch.actions.DeclareLaunchArgument(
        name='frame_prefix', default_value='',
        description='TF frame 前缀，例如 diff/ 或 mecanum/')
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            ['cat ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': False,
                     'frame_prefix': launch.substitutions.LaunchConfiguration(
                         'frame_prefix')}]
    )
    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        action_declare_arg_frame_prefix,
        robot_state_publisher_node,
    ])
