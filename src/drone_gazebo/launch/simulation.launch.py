from launch import LaunchDescription
import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location('drone_gazebo_launch_common', Path(__file__).with_name('common.py'))
_common = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_common)


def generate_launch_description():
    return LaunchDescription(_common.simulation_actions())
