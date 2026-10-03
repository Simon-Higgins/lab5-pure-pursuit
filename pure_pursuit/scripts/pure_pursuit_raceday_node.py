#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
import os
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory



class PurePursuit(Node):
    """ 
    Pure Pursuit Implementation
    """
    def __init__(self):
        
        #Initialize
        super().__init__('pure_pursuit_raceday_node')

        self.declare_parameter('track', 'levine')
        self.track = self.get_parameter('track').value
        #True if the csv was recorded driving the opposite way to the graded/leaderboard direction (set in spielberg_launch.py)
        self.declare_parameter('reverse', False)
        self.reverse = self.get_parameter('reverse').value
        self.L = float(self.declare_parameter('lookahead', 1.2).value)  # lookahead distance in meters, set per track in the launch file
        #Speeds in m/s, set per track in the launch file: full speed when steering gently, corner_speed when steering harder than slow_angle
        self.max_speed = float(self.declare_parameter('speed', 1.0).value)
        self.corner_speed = float(self.declare_parameter('corner_speed', 1.0).value)
        self.slow_angle = float(self.declare_parameter('slow_angle', 0.15).value)  # radians
        #If the csv has a speed column, use_csv_speed drives at those speeds (times speed_scale) instead
        self.use_csv_speed = bool(self.declare_parameter('use_csv_speed', False).value)
        self.speed_scale = float(self.declare_parameter('speed_scale', 1.0).value)
        #Look further ahead the faster we go: L = lookahead + lookahead_gain * speed
        self.lookahead_gain = float(self.declare_parameter('lookahead_gain', 0.0).value)
        self.wheelbase = 0.33  # wheelbase of the car in meters (sim car: lf + lr = 0.33), tune this for real car

        package_dir = get_package_share_directory('pure_pursuit')
        
        #Path to the csv, we may need to adjust this path based on where the file is located

        self.csv_path = os.path.join(package_dir,'waypoints','raceday.csv')
        
        #Open the csv file and load the data into a numpy array
        self.file_data = np.loadtxt(self.csv_path,delimiter=",",skiprows=1)

        #The recording has a point every few millimetres and runs a little past where it started.
        #Keep a point every 5 cm and cut it into one closed lap so we can wrap from the end back to the start
        keep = self.make_loop(self.file_data[:,:2], 0.05)
        self.waypoints = self.file_data[keep, :2]
        #Speed for each waypoint, if the csv has a third column (for optimised spielberg run)
        self.waypoint_speeds = self.file_data[keep, 2] if self.file_data.shape[1] > 2 else None
        if self.reverse:
            self.waypoints = self.waypoints[::-1].copy()
            if self.waypoint_speeds is not None:
                self.waypoint_speeds = self.waypoint_speeds[::-1].copy()
        
        #Subscribe to Odometry to get the current position of the car, we will need to change this to the correct topic for the actual car
        self.pose = self.create_subscription(Odometry,'/pf/pose/odom', self.pose_callback, 10)
        #Drive publisher - We will need to change this to the correct topic for the actual car
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    
    @staticmethod
    def make_loop(xy, spacing):
        #Keep only points at least `spacing` apart (returns the row numbers kept)
        keep = [0]
        for i in range(1, len(xy)):
            if np.linalg.norm(xy[i] - xy[keep[-1]]) >= spacing - 1e-6:
                keep.append(i)
        keep = np.array(keep)
        pts = xy[keep]
        #In the second half of the recording, cut where the path comes closest to its start
        travelled = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))
        second_half = np.flatnonzero(travelled > 0.5 * travelled[-1])
        if second_half.size:
            gap = np.linalg.norm(pts[second_half] - pts[0], axis=1)
            k = int(np.argmin(gap))
            if gap[k] < 1.0:
                keep = keep[:second_half[k]]
        return keep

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

        #All of the x,y waypoints in our csv file
        waypoints = self.waypoints

        #Vector of our current position
        current_pos = np.array([x, y])

        #Find distances from our current position to all of the waypoints
        distances = np.linalg.norm(waypoints - current_pos,axis=1)

        #Pick out the index of the nearest point
        nearest_point_idx = np.argmin(distances)

        #Lookahead grows with speed so steering stays calm on fast straights
        L = self.L

        #Filter down all of our points to only ones that are beyond our nearest point so we don't go backwards.
        #Wrap past the end of the list back to the start, and only look a little past L (points are 5 cm apart)
        
        
                #Filter down all of our points to only ones that are beyond our nearest point so we don't go backwards.
        #Wrap past the end of the list back to the start, and only look a little past L (points are 5 cm apart)
        ahead = (nearest_point_idx + np.arange(int(2 * L / 0.05) + 20)) % len(waypoints)
        filtered_distances = distances[ahead]

        #Find the point closest to L meters away from us - this will be our goal point
        local_l_index = np.argmin(np.abs(filtered_distances-L))
        nearest_L_index = ahead[local_l_index]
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
        curvature = (2 * rotated_distances[1]) / (L**2)

        #Steering Angle - may need to tune the wheelbase as I'm not sure exactly how long our car is from axle to axle
        steering_angle = np.arctan(curvature * self.wheelbase)

        #Go fast when the path ahead is fairly straight, slow down for corners
        speed = self.max_speed if abs(steering_angle) < self.slow_angle else self.corner_speed
        if self.use_csv_speed and self.waypoint_speeds is not None:
            speed = self.speed_scale * self.waypoint_speeds[nearest_point_idx]

        self.get_logger().info(
        f"pos=({x:.2f},{y:.2f}) "
        f"target=({nearest_L_point[0]:.2f},{nearest_L_point[1]:.2f}) "
        f"L={L:.2f} "
        f"local=({rotated_distances[0]:.2f},{rotated_distances[1]:.2f}) "
        f"steer={steering_angle:.3f}"
    )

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
