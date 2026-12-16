from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo
import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location('drone_gazebo_launch_common', Path(__file__).with_name('common.py'))
_common = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_common)


def generate_launch_description():
    return LaunchDescription(_common.simulation_actions() + [
        LogInfo(msg='Keyboard teleop uses /X3/gazebo/command/twist. Ctrl+C stops teleop and the simulation together.'),
        # Keep the teleop process under ros2 launch ownership. Starting an external
        # gnome-terminal here can leave a keyboard node publishing after launch exits.
        ExecuteProcess(cmd=['ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard',
                            '--ros-args', '-r', 'cmd_vel:=/X3/gazebo/command/twist'],
                       output='screen', emulate_tty=True)])
