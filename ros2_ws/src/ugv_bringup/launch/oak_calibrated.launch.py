"""Run the fixed front OAK-D Lite and LD06 with the bag calibration for this rover."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def generate_launch_description():
    mxid = '1944301041C9067E00'
    config = Path(get_package_share_directory('ugv_oak')) / 'config' / mxid
    bringup = Path(get_package_share_directory('ugv_bringup')) / 'launch' / 'bringup.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('use_base', default_value='false',
                              description='Also start the serial chassis node'),
        SetParameter(name='camera.i_mx_id', value=mxid),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup)),
            launch_arguments={
                'use_base': LaunchConfiguration('use_base'),
                'use_oak': 'true',
                'oak_extrinsics': str(config / 'oak_ld06.json'),
                'oak_rgb_url': (config / 'rgb_640x360.yaml').as_uri(),
            }.items(),
        ),
    ])
