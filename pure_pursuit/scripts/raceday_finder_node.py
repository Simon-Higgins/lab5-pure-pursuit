#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import csv
from nav_msgs.msg import Odometry
import os
from ament_index_python.packages import get_package_share_directory

class RacedayFinder(Node):
    def __init__(self):
        super().__init__('raceday_finder_node')
        self.get_logger().info("GOT ODOM")
        package_dir = get_package_share_directory('pure_pursuit')
        
        #Path to the csv, we may need to adjust this path based on where the file is located
        self.csv_path = os.path.join(package_dir,'waypoints','raceday.csv')
        self.file = open(self.csv_path,'w')
        self.file.write("x,y,speed\n")
        self.subscription = self.create_subscription(Odometry,'/pf/pose/odom', self.save_waypoint, 10)

        # Speed from wheel/VESC odometry
        self.odom_subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.speed_callback,
            10
        )
        self.speed = 0.0

    def speed_callback(self, msg):
        self.speed = msg.twist.twist.linear.x

    def save_waypoint(self, pose_msg):

        x = pose_msg.pose.pose.position.x
        y = pose_msg.pose.pose.position.y
        speed = self.speed

        if abs(speed) < 0.1:
            # Skip recording waypoints if the car is nearly stationary
            return

        self.get_logger().info(f"x = {x}, y = {y}")

        self.file.write(f"{x},{y},{speed}\n")
        self.file.flush()  # Ensure data is written to the file immediately
    
def main(args = None):
    rclpy.init(args=args)
    waypoint_finder= RacedayFinder()
    waypoint_finder.get_logger().info('Raceday Finder Started')
    try:
        rclpy.spin(waypoint_finder)
    except KeyboardInterrupt:
        pass
    finally:
        waypoint_finder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()