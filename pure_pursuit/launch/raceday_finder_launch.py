"""This is the launch file used by the Raceday Waypoint Finder:

    ros2 launch pure_pursuit raceday_finder_launch.py

"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            name='raceday_finder',
            executable='raceday_finder_node.py',
        )
    ])