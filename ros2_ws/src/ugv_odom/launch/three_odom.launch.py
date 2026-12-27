"""Run wheel, independent RF2O and OAK stereo-inertial odometry together."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, launch_file, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / launch_file
    return GroupAction(actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                 launch_arguments=arguments.items())
    ])


def generate_launch_description():
    calibration = (Path(get_package_share_directory('ugv_oak')) / 'config'
                   / '1944301041C9067E00' / 'oak_ld06.json')
    vins_config = Path(get_package_share_directory('ugv_vins')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('vins_config', default_value=str(vins_config)),
        DeclareLaunchArgument('oak_extrinsics', default_value=str(calibration)),
        DeclareLaunchArgument('base_port', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('sample_period_ms', default_value='20',
                              description='ESP32 feedback period in milliseconds'),
        # Bringup owns the serial port, LD06 and the calibrated static transforms.
        include('ugv_bringup', 'bringup.launch.py', use_base='true', use_oak='false',
                sample_period_ms=LaunchConfiguration('sample_period_ms'),
                base_port=LaunchConfiguration('base_port'),
                lidar_port=LaunchConfiguration('lidar_port'),
                oak_extrinsics=LaunchConfiguration('oak_extrinsics')),
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             output='screen', parameters=[{
                 'laser_scan_topic': '/scan',
                 'odom_topic': '/odom/laser',
                 'base_frame_id': 'base_footprint',
                 'odom_frame_id': 'laser_odom',
                 'publish_tf': False,
                 'init_pose_from_topic': ParameterValue('', value_type=str),
                 'ld06_grid': True,
                 'freq': 50.0,  # Poll faster than the 10 Hz LD06. Only new scans publish.
             }]),
        # Only the VINS profile opens the OAK. It enables both mono streams and IMU.
        include('ugv_vins', 'oak_vins.launch.py', mode='vio', camera='true',
                vins_config=LaunchConfiguration('vins_config')),
    ])
