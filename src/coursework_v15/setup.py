from pathlib import Path
from setuptools import find_packages, setup

root = Path(__file__).parent
data = [('share/ament_index/resource_index/packages', ['resource/coursework_v15']),
        ('share/coursework_v15', ['package.xml'])]
for folder in ('launch', 'config', 'assets', 'rviz'):
    for directory in sorted({p.parent for p in (root / folder).rglob('*') if p.is_file()}):
        data.append(('share/coursework_v15/' + directory.relative_to(root).as_posix(),
                     [str(p.relative_to(root)) for p in sorted(directory.iterdir()) if p.is_file()]))
setup(name='coursework_v15', version='0.1.0', packages=find_packages(),
      data_files=data, install_requires=['setuptools', 'PyYAML'], zip_safe=True,
      maintainer='Student', maintainer_email='student@example.invalid',
      description='Autonomous simulated maze mission for variant 15', license='Apache-2.0',
      entry_points={'console_scripts': [
          'mission = coursework_v15.ros.mission:main',
          'sensors = coursework_v15.ros.sensors:main',
      ]})
