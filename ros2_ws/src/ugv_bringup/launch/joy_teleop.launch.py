from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ugv_bringup'), 'launch', 'bringup.launch.py'])),
        launch_arguments={'sample_period_ms': '10'}.items(),
    )
    joyparser_node = Node(
        package="ugv_bringup",
        executable="joyparser_node",
        name="joyparser_node",
        output="screen",
        parameters=[{
            'max_linear_vel': 0.3,
            'max_angular_vel': 0.5,
        }]
    )
    return LaunchDescription([bringup, joyparser_node])
