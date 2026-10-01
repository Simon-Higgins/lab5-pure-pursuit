#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
import os
from nav_msgs.msg import Odometry

class PurePursuit(Node):
    """ 
    Pure Pursuit Implementation
    """
    def __init__(self):
        
        #Initialize
        super().__init__('pure_pursuit_node')

        self.declare_parameter('track', 'levine')
        self.track = self.get_parameter('track').value
        self.L = 1.0  # lookahead distance in meters, you can tune this parameter
        self.wheelbase = 0.257  # wheelbase of the car in meters, you can tune this parameter
        
        #Path to the csv, we may need to adjust this path based on where the file is located
        if self.track == 'levine':
            self.csv_path = os.path.expanduser('~/roboracer_ws/src/ese-6150-lab-5-pure-pursuit-group-2/pure_pursuit/waypoints/levine.csv')
        elif self.track == 'spielberg':
            self.csv_path = os.path.expanduser('~/roboracer_ws/src/ese-6150-lab-5-pure-pursuit-group-2/pure_pursuit/waypoints/spielberg.csv')
        
        #Open the csv file and load the data into a numpy array
        self.file = open(self.csv_path,'r')
        self.file_data = np.loadtxt(self.file,delimiter=",",skiprows=1)
        
        #Subscribe to Odometry to get the current position of the car, we will need to change this to the correct topic for the actual car
        self.pose = self.create_subscription(Odometry,'/ego_racecar/odom', self.pose_callback, 10)
        #Drive publisher - We will need to change this to the correct topic for the actual car
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    
    def publish_drive(self, speed, steering=0.0):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def pose_callback(self, pose_msg):
        
        #Car X Position
        x = pose_msg.pose.pose.position.x
    
        #Car Y Position
        y = pose_msg.pose.pose.position.y        

        #Car Speed - we don't need this for now but I'm keeping it in just in case
        speed = pose_msg.twist.twist.linear.x


        #All of the x,y waypoints in our csv file
        waypoints = self.file_data[:,:2]

        #Vector of our current position
        current_pos = np.array([x, y])

        #Find distances from our current position to all of the waypoints
        distances = np.linalg.norm(waypoints - current_pos,axis=1)

        #Pick out the index of the nearest point
        nearest_point_idx = np.argmin(distances)

        #Filter down all of our points to only ones that are beyond our nearest point so we don't go backwards
        filtered_distances = distances[nearest_point_idx:]

        #Find the point closest to L meters away from us - this will be our goal point
        local_l_index = np.argmin(np.abs(filtered_distances-self.L))
        nearest_L_index = local_l_index + nearest_point_idx
        nearest_L_point = waypoints[nearest_L_index]

        #This quaternion is used to calculate yaw. It is only relevant to that, if you provide yaw directly we can delete this line
        quaternion = np.array([pose_msg.pose.pose.orientation.x, 
                           pose_msg.pose.pose.orientation.y, 
                           pose_msg.pose.pose.orientation.z, 
                           pose_msg.pose.pose.orientation.w])

        #This is the angle our car is currently facing, we will need it to rotate our coordinate frame into the standard reference frame
        yaw = np.arctan2(2 * (quaternion[3] * quaternion[2] + quaternion[0] * quaternion[1]),
                    1 - 2 * (quaternion[1]**2 + quaternion[2]**2))

        #Rotation matrix to rotate our coordinate frame into the standard reference frame
        rotation_matrix = np.array([
        [np.cos(-yaw), -np.sin(-yaw)],
        [np.sin(-yaw), np.cos(-yaw)]])
        
        #Current distance to our goal point in both x and y directions
        dx = nearest_L_point[0] - current_pos[0]
        dy = nearest_L_point[1] - current_pos[1]

        #Vectorized differences
        vectorized_distance = np.array([dx,dy])


        #Apply a rotation to our distances to get the new x y coordinates of our goal point in the standard reference frame - review slides for more details on this 
        rotated_distances = rotation_matrix @ vectorized_distance

        #Curvature
        curvature = (2 * rotated_distances[1]) / (self.L**2)

        speed = 1.0

        #Steering Angle - may need to tune the wheelbase as I'm not sure exactly how long our car is from axle to axle
        steering_angle = np.arctan(curvature * self.wheelbase)

        #Publish the drive message with the calculated speed and steering angle
        self.publish_drive(speed, steering_angle)

def main(args=None):
    rclpy.init(args=args)
    print("PurePursuit Initialized")
    pure_pursuit_node = PurePursuit()
    rclpy.spin(pure_pursuit_node)

    pure_pursuit_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
