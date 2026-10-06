#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
import os
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile, DurabilityPolicy



class PurePursuit(Node):
    """ 
    Pure Pursuit Implementation
    """
    def __init__(self):
        
        #Initialize
        super().__init__('pure_pursuit_node')

        self.declare_parameter('track', 'levine')
        self.track = self.get_parameter('track').value
        
        #True if the csv was recorded driving the opposite way to the graded/leaderboard direction (set in spielberg_launch.py)
        #Added because Simon did a reverse run on the track
        self.declare_parameter('reverse', False)
        self.reverse = self.get_parameter('reverse').value

        self.L = float(self.declare_parameter('lookahead', 0.75).value)  # lookahead distance in meters, set per track in the launch file
        
    
        #If the csv has a speed column, use_csv_speed drives at those speeds (times speed_scale) instead
        #Helps to control the car around corners better
        self.use_csv_speed = bool(self.declare_parameter('use_csv_speed', False).value)
        self.speed_scale = float(self.declare_parameter('speed_scale', 1.0).value)
        
        #Look further ahead the faster we go: L = lookahead + lookahead_gain * speed
        self.lookahead_gain = float(self.declare_parameter('lookahead_gain', 0.0).value)
        self.wheelbase = 0.33  # wheelbase of the car in meters (sim car: lf + lr = 0.33), tune this for real car
        
        #Pose topic: the sim's ground truth by default; on the car use the particle filter (/pf/pose/odom)
        self.odom_topic = self.declare_parameter('odom_topic', '/ego_racecar/odom').value
        
        #True for a closed lap (wraps end -> start); False for a one-way path (car stops at the end)
        self.loop = bool(self.declare_parameter('loop', True).value)

        package_dir = get_package_share_directory('pure_pursuit')
        
        #Path to the csv, adjust this path based on where the file is located
        if self.track == 'levine':
            self.csv_path = os.path.join(package_dir,'waypoints','levine.csv')
        elif self.track == 'spielberg':
            self.csv_path = os.path.join(package_dir,'waypoints','spielberg.csv')
        else:
            #any other track name loads waypoints/<track>.csv (e.g. 'raceday' on the real car)
            self.csv_path = os.path.join(package_dir,'waypoints',f'{self.track}.csv')
        
        #Open the csv file and load the data into a numpy array
        self.file_data = np.loadtxt(self.csv_path,delimiter=",",skiprows=1)

        #The recording has a point every few millimetres and runs a little past where it started.
        #Keep a point every 5 cm and cut it into one closed lap so we can wrap from the end back to the start
        keep = self.make_loop(self.file_data[:,:2], 0.05, self.loop)
        self.waypoints = self.file_data[keep, :2]
        #Speed for each waypoint, if the csv has a third column (for optimised spielberg run)
        self.waypoint_speeds = self.file_data[keep, 2] if self.file_data.shape[1] > 2 else None
        if self.reverse:
            self.waypoints = self.waypoints[::-1].copy()
            if self.waypoint_speeds is not None:
                self.waypoint_speeds = self.waypoint_speeds[::-1].copy()
        
        #Subscribe to Odometry to get the current position of the car, we will need to change this to the correct topic for the actual car
        self.pose = self.create_subscription(Odometry, self.odom_topic, self.pose_callback, 10)
        #Drive publisher - We will need to change this to the correct topic for the actual car
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        #Visualization for the video only. Off by default: the autograder only allows /drive,
        #so these publishers are not created unless visualize:=true
        self.visualize = bool(self.declare_parameter('visualize', False).value)
        if self.visualize:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.path_pub = self.create_publisher(Marker, '/pure_pursuit/waypoints', latched)
            self.goal_pub = self.create_publisher(Marker, '/pure_pursuit/goal', 10)
            self.path_marker = self.make_marker(Marker.LINE_STRIP, 0, (0.1, 0.8, 0.2), 0.08)
            drawn = np.vstack([self.waypoints, self.waypoints[:1]]) if self.loop else self.waypoints
            self.path_marker.points = [Point(x=float(px), y=float(py), z=0.05) for px, py in drawn]
            self.path_pub.publish(self.path_marker)
            #re-send the path every second so a viewer that connects later still gets it
            self.create_timer(1.0, lambda: self.path_pub.publish(self.path_marker))
            self.last_goal_pub = None

    
    @staticmethod
    def make_loop(xy, spacing, close=True):
        '''Create a looped path by keeping points at least `spacing` apart and optionally closing the loop.'''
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
        if close and second_half.size:
            gap = np.linalg.norm(pts[second_half] - pts[0], axis=1)
            k = int(np.argmin(gap))
            if gap[k] < 1.0:
                keep = keep[:second_half[k]]
        return keep

    def make_marker(self, kind, marker_id, rgb, size):
        '''Create a visualization marker of the waypoints or goal.'''
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'pure_pursuit'
        m.id = marker_id
        m.type = kind
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        return m

    def publish_drive(self, speed, steering=0.0):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def pose_callback(self, pose_msg):
        
        #Car X Position in meters
        x = pose_msg.pose.pose.position.x
    
        #Car Y Position in meters
        y = pose_msg.pose.pose.position.y        

        #Car Speed in meters per second
        speed = pose_msg.twist.twist.linear.x


        #All of the x,y waypoints in our csv file
        waypoints = self.waypoints

        #Vector of our current position
        current_pos = np.array([x, y])

        #Find distances from our current position to all of the waypoints
        distances = np.linalg.norm(waypoints - current_pos,axis=1)

        #Pick out the index of the nearest point
        nearest_point_idx = np.argmin(distances)

        #Lookahead grows with speed so steering stays calm on fast straights
        L = self.L + self.lookahead_gain * abs(speed)

        #Filter down all of our points to only ones that are beyond our nearest point so we don't go backwards.
        #Wrap past the end of the list back to the start, and only look a little past L (points are 5 cm apart)
        ahead = nearest_point_idx + np.arange(int(2 * L / 0.05) + 20)
        ahead = ahead % len(waypoints) if self.loop else np.minimum(ahead, len(waypoints) - 1)
        filtered_distances = distances[ahead]

        #Find the point closest to L meters away from us - this will be our goal point
        local_l_index = np.argmin(np.abs(filtered_distances-L))
        nearest_L_index = ahead[local_l_index]
        nearest_L_point = waypoints[nearest_L_index]

        #This quaternion is used to calculate yaw. It is only relevant to that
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


        #Apply a rotation to our distances to get the new x y coordinates of our goal point in the standard reference frame
        # review slides for more details on this 
        rotated_distances = rotation_matrix @ vectorized_distance

        #Curvature
        curvature = (2 * rotated_distances[1]) / (L**2)

        #Steering Angle - may need to tune the wheelbase. Need to know how long our car is from axle to axle
        steering_angle = np.arctan(curvature * self.wheelbase)

        #Go fast when the path ahead is fairly straight, slow down for corners
        angle = abs(steering_angle)

        # ============================================================
        # LEVINE
        # KNOWN-GOOD SAFE ~8.1 TABLE — DO NOT TOUCH
        # ============================================================

        if self.track == 'levine':

            if angle < 0.008:
                speed = 9.5
            elif angle < 0.015:
                speed = 9.0
            elif angle < 0.025:
                speed = 8.2
            elif angle < 0.035:
                speed = 7.0      # critical Levine corner fix
            elif angle < 0.045:
                speed = 6.7
            elif angle < 0.055:
                speed = 6.0
            elif angle < 0.070:
                speed = 5.4
            elif angle < 0.085:
                speed = 4.9
            elif angle < 0.100:
                speed = 4.5
            elif angle < 0.120:
                speed = 4.1
            elif angle < 0.140:
                speed = 3.8
            elif angle < 0.165:
                speed = 3.5
            elif angle < 0.190:
                speed = 3.2
            elif angle < 0.220:
                speed = 3.0
            elif angle < 0.250:
                speed = 2.8
            elif angle < 0.280:
                speed = 2.7
            elif angle < 0.320:
                speed = 2.6
            else:
                speed = 2.5


        # ============================================================
        # SPIELBERG
        # MUCH MORE AGGRESSIVE
        # ============================================================

        elif self.track == 'spielberg':

            # STRAIGHTS — preserve the speed
            if angle < 0.008:
                speed = 10.0
            elif angle < 0.015:
                speed = 9.5
            elif angle < 0.025:
                speed = 9.0

            # FAST SWEEPERS — small reduction
            elif angle < 0.040:
                speed = 8.0
            elif angle < 0.055:
                speed = 7.2
            elif angle < 0.070:
                speed = 6.5

            # CORNERS — back these off
            elif angle < 0.090:
                speed = 5.8
            elif angle < 0.110:
                speed = 5.2
            elif angle < 0.130:
                speed = 4.8

            # MEDIUM / TIGHT
            elif angle < 0.150:
                speed = 4.5
            elif angle < 0.170:
                speed = 4.2
            elif angle < 0.190:
                speed = 4.0
            elif angle < 0.210:
                speed = 3.8

            # TIGHT CORNERS
            elif angle < 0.230:
                speed = 3.6
            elif angle < 0.250:
                speed = 3.4
            elif angle < 0.270:
                speed = 3.2
            elif angle < 0.290:
                speed = 3.0

            # HAIRPINS
            elif angle < 0.310:
                speed = 2.9
            elif angle < 0.340:
                speed = 2.8
            elif angle < 0.370:
                speed = 2.7
            else:
                speed = 2.6

        # ============================================================
        # FALLBACK
        # ============================================================

        else:
            speed = 3.0
            
        if self.use_csv_speed and self.waypoint_speeds is not None:
            speed = self.speed_scale * self.waypoint_speeds[nearest_point_idx]
        #One-way path: stop once we are within half a metre of its last point
        if not self.loop and np.linalg.norm(waypoints[-1] - current_pos) < 0.5:
            speed = 0.0

        #Publish the drive message with the calculated speed and steering angle
        self.publish_drive(speed, steering_angle)

        #Show the goal point we are chasing (video only), at most 20 times a second
        now = self.get_clock().now()
        if self.visualize and (self.last_goal_pub is None
                               or (now - self.last_goal_pub).nanoseconds > 50_000_000):
            self.last_goal_pub = now
            goal = self.make_marker(Marker.SPHERE, 1, (1.0, 0.1, 0.1), 0.3)
            goal.header.stamp = now.to_msg()
            goal.pose.position.x = float(nearest_L_point[0])
            goal.pose.position.y = float(nearest_L_point[1])
            goal.pose.position.z = 0.15
            self.goal_pub.publish(goal)

def main(args=None):
    rclpy.init(args=args)
    print("PurePursuit Initialized")
    pure_pursuit_node = PurePursuit()
    rclpy.spin(pure_pursuit_node)

    pure_pursuit_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
