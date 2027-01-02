"""Run wheel, independent RF2O and OAK stereo-inertial odometry together."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import ExecutableInPackage


def include(package, launch_file, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / launch_file
    return GroupAction(actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                 launch_arguments=arguments.items())
    ])


def validate_source(context):
    if (LaunchConfiguration('odom_source').perform(context) == 'fused' and
            LaunchConfiguration('use_fusion').perform(context) == 'false'):
        raise ValueError('odom_source:=fused requires use_fusion:=true')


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
        DeclareLaunchArgument('use_yaw_pi', default_value='true',
                              description='Request ESP32 IMU yaw-rate control on Rover'),
        DeclareLaunchArgument('yaw_deadband', default_value='0.0',
                              description='Base angular deadband in rad/s (0.2 for legacy mode)'),
        DeclareLaunchArgument('use_speaker', default_value='true'),
        DeclareLaunchArgument('motion_recovery', default_value='true', choices=['true', 'false'],
                              description='Allow validated VINS recovery while moving'),
        DeclareLaunchArgument('oak_rectified', default_value='true', choices=['true', 'false'],
                              description='Enable OAK rectified stereo feature checks'),
        DeclareLaunchArgument('align_odom', default_value='true'),
        DeclareLaunchArgument('use_fusion', default_value='true', choices=['true', 'false'],
                              description='Run the adaptive /odom/fused estimator'),
        DeclareLaunchArgument('odom_source', default_value='raw', choices=['raw', 'fused'],
                              description='Source for /odom and TF odom -> base_footprint'),
        DeclareLaunchArgument('fusion_config', default_value='',
                              description='Optional path to adaptive.yaml'),
        DeclareLaunchArgument('oak_rectified_json', default_value='',
                              description='Optional rectified.json for the installed OAK'),
        DeclareLaunchArgument('laser_offset_ms', default_value='80.0',
                              description='LD06 first-ray offset to match chassis yaw (ms)'),
        DeclareLaunchArgument('prediction_offset_ms', default_value='25.0'),
        DeclareLaunchArgument('speaker_device', default_value='plughw:CARD=Device,DEV=0'),
        # Reject inconsistent settings before opening any hardware.
        OpaqueFunction(function=validate_source),
        # Bringup owns the serial port, LD06 and the calibrated static transforms.
        include('ugv_bringup', 'bringup.launch.py', use_base='true', use_oak='false',
                sample_period_ms=LaunchConfiguration('sample_period_ms'),
                use_yaw_pi=LaunchConfiguration('use_yaw_pi'),
                yaw_deadband=LaunchConfiguration('yaw_deadband'),
                use_speaker=LaunchConfiguration('use_speaker'),
                speaker_device=LaunchConfiguration('speaker_device'),
                odom_source=LaunchConfiguration('odom_source'),
                base_port=LaunchConfiguration('base_port'),
                lidar_port=LaunchConfiguration('lidar_port'),
                oak_extrinsics=LaunchConfiguration('oak_extrinsics')),
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration('use_speaker')),
            cmd=[ExecutableInPackage('announce_ready', 'ugv_bringup'),
                 '/speaker_node/odometry', '/odom', '/odom/laser', '/vins/odometry'],
            output='screen'),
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
        Node(package='ugv_odom', executable='time_aligner', output='screen',
             condition=IfCondition(LaunchConfiguration('align_odom')),
             parameters=[{key: ParameterValue(LaunchConfiguration(key), value_type=float)
                          for key in ('laser_offset_ms', 'prediction_offset_ms')}]),
        # Fusion consumes original measurements, independent of the aligned preview.
        Node(package='ugv_localization', executable='online_fusion', output='screen',
             condition=IfCondition(LaunchConfiguration('use_fusion')),
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
             parameters=[{
                 'config': ParameterValue(LaunchConfiguration('fusion_config'), value_type=str),
                 'rectified': ParameterValue(
                     LaunchConfiguration('oak_rectified_json'), value_type=str),
                 'settings': PathJoinSubstitution(
                     [LaunchConfiguration('vins_config'), 'vio.yaml']),
                 'laser_offset_ms': ParameterValue(LaunchConfiguration('laser_offset_ms'),
                                                   value_type=float),
             }]),
        # Only the VINS profile opens the OAK. It enables both mono streams and IMU.
        include('ugv_vins', 'oak_vins.launch.py', mode='vio', camera='true',
                motion_recovery=LaunchConfiguration('motion_recovery'),
                oak_rectified=LaunchConfiguration('oak_rectified'),
                vins_config=LaunchConfiguration('vins_config')),
    ])
