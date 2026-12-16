from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_launch = PathJoinSubstitution([FindPackageShare('drone_gazebo'), 'launch', 'simulation.launch.py'])
    params = PathJoinSubstitution([FindPackageShare('drone_hover'), 'config', 'pid_params.yaml'])
    rviz = PathJoinSubstitution([FindPackageShare('drone_description'), 'rviz', 'drone.rviz'])
    controller = Node(package='drone_hover', executable='hover_pid', output='screen',
                      parameters=[params, {
                          'use_sim_time': LaunchConfiguration('use_sim_time'),
                          'target_x': ParameterValue(LaunchConfiguration('target_x'), value_type=float),
                          'target_y': ParameterValue(LaunchConfiguration('target_y'), value_type=float),
                          'target_z': ParameterValue(LaunchConfiguration('target_z'), value_type=float)}])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('command_box', default_value=LaunchConfiguration('gui')),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [FindPackageShare('drone_gazebo'), 'worlds', 'practice.world'])),
        DeclareLaunchArgument('verbose', default_value='false'),
        DeclareLaunchArgument('target_x', default_value='2.0'),
        DeclareLaunchArgument('target_y', default_value='2.0'),
        DeclareLaunchArgument('target_z', default_value='3.0'),
        DeclareLaunchArgument('enable_plotjuggler', default_value='false'),
        DeclareLaunchArgument('enable_rviz', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                                                   'gui': LaunchConfiguration('gui'),
                                                   'world': LaunchConfiguration('world'),
                                                   'verbose': LaunchConfiguration('verbose')}.items()),
        # The controller gates itself on valid, advancing odometry and checks for competing publishers.
        controller,
        Node(package='drone_hover', executable='command_box', output='screen',
             condition=IfCondition(LaunchConfiguration('command_box'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=IfCondition(LaunchConfiguration('enable_rviz'))),
        Node(package='plotjuggler', executable='plotjuggler', condition=IfCondition(
            LaunchConfiguration('enable_plotjuggler')), output='screen')])
