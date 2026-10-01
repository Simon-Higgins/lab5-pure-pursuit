"""This is the launch file used by the Levine Waypoint Finder:

    ros2 launch pure_pursuit levine_finder_launch.py

"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            name='spielberg',
            executable='pure_pursuit_node.py',
            parameters=[{'track': 'spielberg'}]
        )
    ])