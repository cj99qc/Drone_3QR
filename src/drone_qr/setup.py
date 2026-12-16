from pathlib import Path
from setuptools import setup, find_packages
root=Path(__file__).parent
def data(d, pattern='*'):
    return [str(p.relative_to(root)) for p in (root/d).glob(pattern) if p.is_file()]
def resources():
    for folder in ('models','scripts','docs','worlds','config','launch'):
        for path in (root/folder).rglob('*'):
            if path.is_file() and '__pycache__' not in path.parts:
                rel = path.relative_to(root)
                yield ('share/drone_qr/'+str(rel.parent), [str(rel)])
setup(name='drone_qr', version='0.1.0', packages=["drone_qr"],
      data_files=[('share/ament_index/resource_index/packages', ['resource/drone_qr']),
                  ('share/drone_qr',['package.xml']),
                  *resources()],
      entry_points={'console_scripts':['qr_detector=drone_qr.qr_detector:main','search_controller=drone_qr.search_controller:main','mission_logger=drone_qr.mission_logger:main']})
