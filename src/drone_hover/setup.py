from glob import glob
from pathlib import Path
from setuptools import setup
root = Path(__file__).resolve().parent
def files(directory, pattern='*'):
    return [str(path.relative_to(root)) for path in (root / directory).glob(pattern) if path.is_file()]
setup(name='drone_hover', version='0.2.0', packages=['drone_hover'],
      data_files=[('share/ament_index/resource_index/packages', files('resource')),
                  ('share/drone_hover', ['package.xml']),
                  ('share/drone_hover/config', files('config', '*.yaml')),
                  ('share/drone_hover/launch', files('launch', '*.launch.py')),
                  ('share/drone_hover/layouts', files('layouts')),
                  ('share/drone_hover/scripts', files('scripts'))],
      entry_points={'console_scripts':['command_box = drone_hover.command_box:main',
                                       'hover_pid = drone_hover.hover_pid:main',
                                       'analyze_hover_bag = drone_hover.analyze_bag:main']})
