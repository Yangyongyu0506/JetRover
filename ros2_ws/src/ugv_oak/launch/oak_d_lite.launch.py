"""Start the camera alone. The rover state publisher owns base_link -> 3d_camera_link."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetParameter, SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    driver = PathJoinSubstitution([
        FindPackageShare('depthai_ros_driver'), 'launch', 'camera.launch.py'])
    config = PathJoinSubstitution([
        FindPackageShare('ugv_oak'), 'config', 'oak_d_lite.yaml'])
    rgb_url = LaunchConfiguration('oak_rgb_url')
    return LaunchDescription([GroupAction([
        DeclareLaunchArgument('oak_rgb_url', default_value='',
                              description='Optional file:/// URL for RGB CameraInfo'),
        SetParameter(name='rgb.i_calibration_file', value=rgb_url,
                     condition=LaunchConfigurationNotEquals('oak_rgb_url', '')),
        # Reserve /robot_description for the rover state publisher.
        SetRemap(src='/robot_description', dst='/oak/robot_description'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver),
            launch_arguments={
                'params_file': config,
                'parent_frame': '3d_camera_link',
                'name': 'oak',
                'camera_model': 'OAK-D-LITE',
                'override_cam_model': 'true',
                'publish_tf_from_calibration': 'true',
                'rectify_rgb': 'false',
                'use_rviz': 'false',
            }.items(),
        )
    ])])
