from glob import glob
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'ugv_nav'
maps = []
for folder in sorted(Path('map').glob('*')):
    if folder.is_dir() and not folder.name.startswith('.'):
        files = [str(folder / name) for name in ('map.pgm', 'map.yaml', 'map.pbstream')
                 if (folder / name).is_file()]
        if files:
            maps.append((f'share/{package_name}/{folder.as_posix()}', files))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*')),
        *maps,
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='yang-yy24@mails.tsinghua.edu.cn',
    description='Launch Nav2 with named rover maps',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cartographer_initial_pose = ugv_nav.cartographer_initial_pose:main',
        ],
    },
)
