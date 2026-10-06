#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import csv
from nav_msgs.msg import Odometry
import os
import time
from ament_index_python.packages import get_package_share_directory

class SpielbergFinder(Node):
    def __init__(self):
        super().__init__('spielberg_finder_node')

        # Record to a NEW file in the home folder, not over the waypoints the
        # package default uses. Copy and rename it into pure_pursuit/waypoints/ by hand once its good.
        default = time.strftime(f'~/spielberg_waypoints_%Y%m%d_%H%M%S.csv')
        csv_path = os.path.expanduser(self.declare_parameter('output', default).value)
        self.file = open(csv_path, 'x')   # 'x' refuses to overwrite an existing file
        self.file.write("x,y,speed\n")
        self.get_logger().info(f'Recording waypoints to {csv_path}')
        self.subscription = self.create_subscription(Odometry,'/ego_racecar/odom', self.save_waypoint, 10)

    def save_waypoint(self, msg):

        x = msg.pose.pose.position.x
       
        y = msg.pose.pose.position.y
        

        speed = msg.twist.twist.linear.x

        if abs(speed) < 0.1:
            # Skip recording waypoints if the car is nearly stationary
            return

        self.get_logger().info(f"x = {x}, y = {y}, speed = {speed}")

        self.file.write(f"{x},{y},{speed}\n")
        self.file.flush()  # Ensure data is written to the file immediately
    
def main(args = None):
    rclpy.init(args=args)
    waypoint_finder= SpielbergFinder()
    waypoint_finder.get_logger().info('Spielberg Finder Started')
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