from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import FindExecutable


def generate_launch_description():
    model = PathJoinSubstitution([
        FindPackageShare('drone_description'), 'urdf', 'x3.urdf.xacro'])
    rviz_config = PathJoinSubstitution([
        FindPackageShare('drone_description'), 'rviz', 'drone.rviz'])
    use_sim_time = LaunchConfiguration('use_sim_time')

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                Command([FindExecutable(name='xacro'), ' ', model]), value_type=str),
            'use_sim_time': use_sim_time,
        }],
        output='screen')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        state_publisher,
        rviz,
    ])
