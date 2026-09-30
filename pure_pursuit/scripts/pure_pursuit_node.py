#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
# TODO CHECK: include needed ROS msg type headers and libraries

class PurePursuit(Node):
    """ 
    Implement Pure Pursuit on the car
    This is just a template, you are free to implement your own node!
    """
    def __init__(self):
        # TODO: load the waypoints of `track` from the package's installed waypoints/ folder:
        #       os.path.join(get_package_share_directory('pure_pursuit'), 'waypoints', <your csv>)
        #       (ament_index_python.packages). A path like /home/you/... only exists on your laptop.
        
        super().__init__('pure_pursuit_node')
        # launch/levine_launch.py sets track:=levine, launch/spielberg_launch.py track:=spielberg
        
        self.declare_parameter('track', 'levine')
        
        track = self.get_parameter('track').value
        
        csv_path = os.path.expanduser('~/roboracer_ws/src/ese-6150-lab-5-pure-pursuit-group-2/pure_pursuit/waypoints/levine.csv')
        
        self.file = open(csv_path,'r')
        
        self.pose = self.create_subscription(Odometry,'/ego_racecar/odom', self.pose_callback, 10)
        

    def pose_callback(self, pose_msg):
        # TODO: find the current position
        
        x = pose_msg.pose.pose.position.x
    
        y = pose_msg.pose.pose.position.y        

        speed = pose_msg.twist.twist.linear.x

        quaternion = np.array([data.pose.pose.orientation.x, 
                           data.pose.pose.orientation.y, 
                           data.pose.pose.orientation.z, 
                           data.pose.pose.orientation.w])

        yaw = np.arctan2(2 * ((quaternion[2] * quaternion[3]) + quaternion[0] *quaternion[1])),1 -(2 *(quaternion[1]**2)+ (quaternion[2]**2))


        # TODO: transform goal point to vehicle frame of reference

        # TODO: calculate curvature/steering angle

        # TODO: publish drive message, don't forget to limit the steering angle.

def main(args=None):
    rclpy.init(args=args)
    print("PurePursuit Initialized")
    pure_pursuit_node = PurePursuit()
    rclpy.spin(pure_pursuit_node)

    pure_pursuit_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
