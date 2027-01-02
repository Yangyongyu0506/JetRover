import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

PKG_DIR = get_package_share_directory('ugv_bringup')


def state_publisher(context):
    robot = ET.parse(Path(PKG_DIR) / 'urdf' / 'ugv_rover.urdf')
    path = LaunchConfiguration('oak_extrinsics').perform(context)
    if path:
        fit = json.loads(Path(path).expanduser().read_text())
        origin = robot.find("./joint[@name='3d_camera_link_joint']/origin")
        for key, field in [('xyz', 'base_link_to_oak_xyz_m'), ('rpy', 'rpy_rad')]:
            values = fit[field]
            if len(values) != 3 or not all(math.isfinite(v) for v in values):
                raise ValueError(f'Invalid {field} in {path}')
            origin.set(key, ' '.join(map(str, values)))
    # The base supplies no wheel angles. Let robot_state_publisher compute
    # the four wheel transforms from the same model as the sensor mounts.
    wheels = [j.attrib['name'] for j in robot.findall("./joint[@type='continuous']")
              if j.find('child').attrib['link'].endswith('_wheel_link')]
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ET.tostring(robot.getroot(), encoding='unicode')}],
    ), Node(
        package='ugv_description',
        executable='wheel_rest_pose',
        condition=IfCondition(LaunchConfiguration('publish_wheel_rest_pose')),
        parameters=[{'wheel_joints': wheels}],
    )]


def generate_launch_description():
    serial_node = Node(
        condition=IfCondition(LaunchConfiguration("use_base")),
        package="ugv_bringup",
        executable="serial_node",
        name="serial_node",
        output="screen",
        parameters=[
            {
                "baudrate": 230400,
                "port": LaunchConfiguration("base_port"),
                "do_servo_calib": False,
                "sample_period_ms": LaunchConfiguration("sample_period_ms"),
                "use_yaw_pi": LaunchConfiguration("use_yaw_pi"),
                "yaw_deadband": ParameterValue(
                    LaunchConfiguration("yaw_deadband"), value_type=float),
            }
        ],
    )
    odom_interface = Node(
        condition=IfCondition(LaunchConfiguration('use_base')),
        package='ugv_bringup',
        executable='odom_interface',
        output='screen',
        parameters=[{'odom_source': LaunchConfiguration('odom_source')}],
    )
    speaker_node = Node(
        condition=IfCondition(LaunchConfiguration('use_speaker')),
        package='ugv_bringup',
        executable='speaker_node',
        output='screen',
        parameters=[{
            'device': LaunchConfiguration('speaker_device'),
            'auto_announce': LaunchConfiguration('use_base'),
            'odom_topics': LaunchConfiguration('speaker_odom_topics'),
        }],
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ugv_oak'), 'launch', 'oak_d_lite.launch.py'])),
        condition=IfCondition(LaunchConfiguration('use_oak')),
    )
    lidar_node = Node(
        package="ldlidar_stl_ros2",
        executable="ldlidar_stl_ros2_node",
        name="LD06",
        output="screen",
        parameters=[
            {"product_name": "LDLiDAR_LD06"},
            {"topic_name": "scan"},
            {"frame_id": "base_lidar_link"},
            {"port_name": LaunchConfiguration("lidar_port")},
            {"port_baudrate": 230400},
            {"laser_scan_dir": True},
            {"acquisition_order": True},
            {"enable_angle_crop_func": False},
            {"angle_crop_min": 135.0},
            {"angle_crop_max": 225.0},
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('base_port', default_value='/dev/ttyTHS1'),
            DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0'),
            DeclareLaunchArgument('use_oak', default_value='true'),
            DeclareLaunchArgument('oak_extrinsics', default_value='',
                                  description='Optional fit_board.py pose JSON'),
            DeclareLaunchArgument('use_base', default_value='true'),
            DeclareLaunchArgument('publish_wheel_rest_pose', default_value='true',
                                  description='Disable when providing wheel joint states'),
            DeclareLaunchArgument('odom_source', default_value='raw', choices=['raw', 'fused'],
                                  description='Source for /odom and the matching vehicle TF'),
            DeclareLaunchArgument('sample_period_ms', default_value='20'),
            DeclareLaunchArgument('use_yaw_pi', default_value='true'),
            DeclareLaunchArgument('yaw_deadband', default_value='0.2'),
            DeclareLaunchArgument('use_speaker', default_value='true'),
            DeclareLaunchArgument('speaker_device', default_value='plughw:CARD=Device,DEV=0'),
            DeclareLaunchArgument('speaker_odom_topics', default_value='[odom]'),
            serial_node,
            odom_interface,
            speaker_node,
            lidar_node,
            OpaqueFunction(function=state_publisher),
            camera,
        ]
    )
