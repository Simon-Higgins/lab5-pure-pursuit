"""This is the launch file used by the Spielberg Finder:

    ros2 launch pure_pursuit spielberg_finder_launch.py

"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            name='spielberg',
            executable='spielberg_finder_node.py'
        )
    ])