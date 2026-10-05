"""Launch file runs on levine map:

    ros2 launch pure_pursuit levine_launch.py

"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # visualize:=true shows the waypoints and goal point (for the video); off for grading
        DeclareLaunchArgument('visualize', default_value='false'),
        Node(
            package='pure_pursuit',
            name='levine',
            executable='pure_pursuit_node.py',
            # tuned in sim: 8 m/s straights, 3 m/s once steering passes 0.05 rad (9+ m/s hit the SE corner)
            parameters=[{'track': 'levine', 'speed': 8.0, 'corner_speed': 3.0,
                         'lookahead': 2.0, 'slow_angle': 0.05,
                         'visualize': ParameterValue(LaunchConfiguration('visualize'), value_type=bool)}]
        )
    ])