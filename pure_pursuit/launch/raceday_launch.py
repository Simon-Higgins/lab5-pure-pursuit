"""Launch file runs on raceday map:

    ros2 launch pure_pursuit raceday_launch.py

"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            name='levine',
            executable='pure_pursuit_raceday_node.py',
            # tuned in sim: 8 m/s straights, 3 m/s once steering passes 0.05 rad (9+ m/s hit the SE corner)
            parameters=[{'track': 'levine', 'speed': 8.0, 'corner_speed': 3.0,
                         'lookahead': 2.0, 'slow_angle': 0.05}]
        )
    ])