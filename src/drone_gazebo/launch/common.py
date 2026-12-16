from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import FindExecutable


def simulation_actions():
    world = LaunchConfiguration('world')
    default_world = PathJoinSubstitution([FindPackageShare('drone_gazebo'), 'worlds', 'practice.world'])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('gazebo_ros'), '/launch/gazebo.launch.py']),
        launch_arguments={'world': world, 'gui': LaunchConfiguration('gui'),
                          'verbose': LaunchConfiguration('verbose')}.items())
    model = PathJoinSubstitution([FindPackageShare('drone_description'), 'urdf', 'x3.urdf.xacro'])
    # xacro is run by robot_state_publisher; its robot_description is also used by spawn_entity.
    from launch_ros.actions import Node
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': ParameterValue(
                                Command([FindExecutable(name='xacro'), ' ', model]), value_type=str),
                            'use_sim_time': LaunchConfiguration('use_sim_time')}],
               output='screen')
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py',
                 arguments=['-entity', 'x3', '-topic', 'robot_description', '-z', '0.08'],
                 output='screen')
    env = SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', [FindPackagePrefix('drone_gazebo'), '/lib:',
                                                         EnvironmentVariable('GAZEBO_PLUGIN_PATH', default_value='')])
    model_env = SetEnvironmentVariable('GAZEBO_MODEL_PATH', [
        FindPackageShare('drone_gazebo'), '/models:',
        EnvironmentVariable('GAZEBO_MODEL_PATH', default_value='')])
    return [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('verbose', default_value='false'),
        env, model_env, gazebo, rsp, spawn]
