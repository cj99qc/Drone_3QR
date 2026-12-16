import os
from pathlib import Path
import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(get_package_share_directory('drone_qr'))
    robot = xacro.process_file(str(root/'models/x3.urdf.xacro')).toxml()
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    def prepend(key, path):
        return SetEnvironmentVariable(key, str(path)+os.pathsep+os.environ.get(key,''))
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k,v in
          dict(gui='true', debug_view='false', auto_start='true', use_sim_time='true').items()],
        prepend('GAZEBO_MODEL_PATH', root/'models'),
        prepend('GAZEBO_PLUGIN_PATH', Path(get_package_prefix('drone_gazebo'))/'lib'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI',''),
        ExecuteProcess(cmd=['gzserver','--verbose','-s','libgazebo_ros_init.so',
                            '-s','libgazebo_ros_factory.so',str(root/'worlds/yard_qr.sdf')],
                       output='screen', on_exit=[Shutdown(reason='server stopped')]),
        ExecuteProcess(cmd=['gzclient'],condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim, {'robot_description': ParameterValue(robot,value_type=str)}]),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity','x3','-topic','robot_description','-z','0.15']),
        *[Node(package='drone_qr', executable=name, output='screen',
               parameters=[str(root/'config/controller.yaml'),sim,
                           {'show_results': ParameterValue(LaunchConfiguration('gui'), value_type=bool)}
                           if name == 'mission_logger' else {}])
          for name in ('mission_logger','qr_detector')],
        Node(package='drone_qr', executable='search_controller', output='screen',
             parameters=[str(root/'config/controller.yaml'),sim],
             condition=IfCondition(LaunchConfiguration('auto_start'))),
        Node(package='rqt_image_view', executable='rqt_image_view', arguments=['/qr/debug_image'],
             condition=IfCondition(LaunchConfiguration('debug_view')))
    ])
