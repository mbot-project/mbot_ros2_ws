from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    apriltag_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('mbot_vision'), 'launch', 'apriltag.launch.py'])
        )
    )

    box_detector_node = Node(
        package='mbot_vision',
        executable='box_detector',
        name='box_detector',
        parameters=[PathJoinSubstitution([FindPackageShare('mbot_vision'), 'config', 'box_detector.yaml'])],
        output='screen'
    )

    return LaunchDescription([apriltag_launch, box_detector_node])
