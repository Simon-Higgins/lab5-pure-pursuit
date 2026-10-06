"""Launch file runs on spielberg map:

    ros2 launch pure_pursuit spielberg_launch.py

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
            name='spielberg',
            executable='pure_pursuit_node.py',
            # spielberg.csv: the sim centerline moved 40% toward the sim raceline, with a speed per point
            # from its curvature.
            # Older paths kept in waypoints/: spielberg_centerline.csv, spielberg_recorded_simon.csv
            parameters=[{'track': 'spielberg', 'use_csv_speed': False, 'speed_scale': 0.85,
                         'lookahead': 0.85, 'lookahead_gain': 0.25,
                         'visualize': ParameterValue(LaunchConfiguration('visualize'), value_type=bool)}]
        )
    ])