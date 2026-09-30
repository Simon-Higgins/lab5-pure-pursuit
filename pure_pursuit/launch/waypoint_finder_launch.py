"""This is the launch file used by the Waypoint Finder:

    ros2 launch pure_pursuit waypoint_finder_launch.py

"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            name='waypoint',
            executable='waypoint_finder_node.py'
        )
    ])