"""Run OAK stereo odometry without taking ownership of the vehicle TF tree."""
from datetime import datetime
import os
from pathlib import Path
from shutil import copyfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap


def estimator(context):
    config = Path(LaunchConfiguration('vins_config').perform(context)).expanduser()
    mode = LaunchConfiguration('mode').perform(context)
    root = Path(os.environ.get('UGV_DATA_DIR', Path.home() / '.ros' / 'jetrover'))
    run = root.resolve() / 'vins' / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '-' + mode)
    run.mkdir(parents=True)
    for name in ('left.yaml', 'right.yaml'):
        copyfile(config / name, run / name)
    params = run / 'settings.yaml'
    params.write_text((config / (mode + '.yaml')).read_text().replace('@OUTPUT@', str(run)))
    return [Node(package='vins', executable='vins_node', namespace='vins',
                 arguments=[str(params)], output='screen',
                 parameters=[{'rover_guard': mode == 'vio',
                              'rover_motion_recovery': LaunchConfiguration('motion_recovery').perform(context) == 'true',
                              'oak_rectified': LaunchConfiguration('oak_rectified').perform(context) == 'true'}],
                 additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})]


def generate_launch_description():
    config = Path(get_package_share_directory('ugv_vins')) / 'config'
    driver = Path(get_package_share_directory('depthai_ros_driver')) / 'launch' / 'camera.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('vins_config', default_value=str(config)),
        DeclareLaunchArgument('mode', default_value='vio', choices=['vio', 'stereo']),
        DeclareLaunchArgument('motion_recovery', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('oak_rectified', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        GroupAction(condition=IfCondition(LaunchConfiguration('camera')), actions=[
            SetRemap(src='/robot_description', dst='/oak/robot_description'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(driver)),
                                     launch_arguments={
                                         'params_file': PathJoinSubstitution([LaunchConfiguration('vins_config'), 'oak.yaml']),
                                         'name': 'oak',
                                         'parent_frame': '3d_camera_link',
                                         'camera_model': 'OAK-D-LITE',
                                         'override_cam_model': 'true',
                                         'publish_tf_from_calibration': 'true',
                                         'rectify_rgb': 'false',
                                         'use_rviz': 'false',
                                     }.items()),
        ]),
        OpaqueFunction(function=estimator),
    ])
