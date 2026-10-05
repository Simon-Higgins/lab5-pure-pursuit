"""Real car: follow waypoints/raceday.csv using the particle filter's pose.

    ros2 launch pure_pursuit raceday_launch.py                  # drive
    ros2 launch pure_pursuit raceday_launch.py visualize:=true  # drive + show waypoints/goal in Foxglove

Record raceday.csv first with: ros2 launch pure_pursuit raceday_finder_launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('visualize', default_value='false'),
        Node(
            package='pure_pursuit',
            name='raceday',
            executable='pure_pursuit_node.py',
            # real-car values: slow and safe for a hallway. raceday.csv is a one-way path
            # (loop False), so the car stops at its end instead of turning back to the start.
            parameters=[{'track': 'raceday', 'odom_topic': '/pf/pose/odom', 'loop': False,
                         'speed': 1.5, 'corner_speed': 1.0, 'slow_angle': 0.15, 'lookahead': 1.0,
                         'visualize': ParameterValue(LaunchConfiguration('visualize'), value_type=bool)}]
        )
    ])
