from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('arm_description')

    default_model = PathJoinSubstitution([pkg_share, 'urdf', 'arm.urdf.xacro'])
    default_rviz = PathJoinSubstitution([pkg_share, 'rviz', 'view_arm.rviz'])

    model_arg = DeclareLaunchArgument(
        'model',
        default_value=default_model,
        description='Absolute path to robot Xacro/URDF file',
    )
    rviz_arg = DeclareLaunchArgument(
        'rvizconfig',
        default_value=default_rviz,
        description='Absolute path to RViz2 configuration file',
    )

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', LaunchConfiguration('model')]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )

    return LaunchDescription([
        model_arg,
        rviz_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ])
