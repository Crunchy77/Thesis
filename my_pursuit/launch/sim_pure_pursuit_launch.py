from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('my_pursuit'),
        'config',
        'pure_pursuit_params.yaml'
    )
    return LaunchDescription([
        Node(
            package='my_pursuit',
            executable='pure_pursuit_node',
            name='pure_pursuit',
            parameters=[cfg],
            output='screen'
        ),
        Node(
            package='my_pursuit',
            executable='waypoint_visualizer_node',
            name='waypoint_visualizer_node',
            parameters=[cfg],
            output='screen'
        )
    ])