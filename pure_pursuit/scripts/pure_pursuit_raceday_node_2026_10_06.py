#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
import os
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy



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
        self.L = float(self.declare_parameter('lookahead', 1.0).value)  # lookahead distance in meters, set per track in the launch file
        
        #Speeds in m/s, set per track in the launch file: full speed when steering gently, corner_speed when steering harder than slow_angle
        self.max_speed = float(self.declare_parameter('speed', 1.0).value)
        self.corner_speed = float(self.declare_parameter('corner_speed', 1.0).value)
        self.slow_angle = float(self.declare_parameter('slow_angle', 0.15).value)  # radians
        
        # If the CSV has a speed column, scale its target speed at runtime.
        # Keep speed_scale as an overall multiplier, then apply a separate
        # multiplier for straights and corners. The CSV file itself is unchanged.
        self.use_csv_speed = bool(self.declare_parameter('use_csv_speed', False).value)
        self.speed_scale = float(self.declare_parameter('speed_scale', 1.0).value)
        self.straight_speed_scale = float(
            self.declare_parameter('straight_speed_scale', 1.0).value)
        self.corner_speed_scale = float(
            self.declare_parameter('corner_speed_scale', 0.7).value)
        
        #Look further ahead the faster we go: L = lookahead + lookahead_gain * speed
        self.lookahead_gain = float(self.declare_parameter('lookahead_gain', 0.0).value)
        
        # Disable drive output when manually driving the car to inspect waypoint selection.
        self.enable_drive = bool(self.declare_parameter('enable_drive', True).value)
        self.visualize = bool(self.declare_parameter('visualize', False).value)
        self.loop = bool(self.declare_parameter('loop', True).value)
        self.max_steering_angle = float(
            self.declare_parameter('max_steering_angle', 0.34).value)
        self.waypoint_file = str(
            self.declare_parameter('waypoint_file', 'raceday.csv').value)
        self.wheelbase = 0.33  # wheelbase of the car in meters (sim car: lf + lr = 0.33), tune this for real car

        package_dir = get_package_share_directory('pure_pursuit')
        
        #Path to the csv, we may need to adjust this path based on where the file is located

        self.csv_path = os.path.join(package_dir, 'waypoints', self.waypoint_file)
        
        #Open the csv file and load the data into a numpy array
        self.file_data = np.loadtxt(self.csv_path,delimiter=",",skiprows=1)

        #The recording has a point every few millimetres and runs a little past where it started.

        self.waypoints = self.file_data[:, :2]
        self.waypoint_speeds = (
            self.file_data[:, 2] if self.file_data.shape[1] >= 3 else None)
        if self.reverse:
            self.waypoints = self.waypoints[::-1].copy()
            if self.waypoint_speeds is not None:
                self.waypoint_speeds = self.waypoint_speeds[::-1].copy()
        closed_step = np.linalg.norm(
            np.roll(self.waypoints, -1, axis=0) - self.waypoints, axis=1)
        self.waypoint_spacing = float(np.median(closed_step[closed_step > 1e-4]))
        
        #Subscribe to Odometry to get the current position of the car, we will need to change this to the correct topic for the actual car
        self.pose = self.create_subscription(Odometry,'/pf/pose/odom', self.pose_callback, 10)
        #Drive publisher - We will need to change this to the correct topic for the actual car
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        if self.visualize:
            # if visualization is enabled, create the necessary publishers for RViz markers
            latched = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.path_pub = self.create_publisher(
                Marker, '/pure_pursuit/waypoints', latched)
            self.nearest_pub = self.create_publisher(
                Marker, '/pure_pursuit/nearest', 10)
            self.goal_pub = self.create_publisher(
                Marker, '/pure_pursuit/goal', 10)
            self.lookahead_pub = self.create_publisher(
                Marker, '/pure_pursuit/lookahead_circle', 10)
            self.publish_waypoint_path()

        self.get_logger().info(
            f'Loaded {len(self.waypoints)} waypoints from {self.waypoint_file}; '
            f'loop={self.loop}, use_csv_speed={self.use_csv_speed}, '
            f'enable_drive={self.enable_drive}, visualize={self.visualize}')

    def make_marker(self, marker_type, marker_id, namespace, color, scale):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = float(scale)
        marker.scale.y = float(scale)
        marker.scale.z = float(scale)
        marker.color.r = float(color[0])
        marker.color.g = float(color[1])
        marker.color.b = float(color[2])
        marker.color.a = 1.0
        return marker

    def publish_waypoint_path(self):
        '''Publish the waypoint path as a LINE_STRIP marker in RViz.'''
        marker = self.make_marker(
            Marker.LINE_STRIP, 0, 'raceday_waypoints', (0.1, 0.9, 0.2), 0.06)
        marker.header.stamp = self.get_clock().now().to_msg()
        for waypoint in self.waypoints:
            point = Point()
            point.x = float(waypoint[0])
            point.y = float(waypoint[1])
            point.z = 0.05
            marker.points.append(point)
        if self.loop and len(marker.points):
            point = Point()
            point.x = float(self.waypoints[0, 0])
            point.y = float(self.waypoints[0, 1])
            point.z = 0.05
            marker.points.append(point)
        self.path_pub.publish(marker)

    def publish_selection_markers(self, current_pos, nearest_point, goal_point, lookahead):
        '''Publish the nearest waypoint, lookahead goal, and lookahead circle as markers in RViz.'''
        now = self.get_clock().now().to_msg()

        nearest = self.make_marker(
            Marker.SPHERE, 1, 'nearest_waypoint', (0.1, 0.4, 1.0), 0.28)
        nearest.header.stamp = now
        nearest.pose.position.x = float(nearest_point[0])
        nearest.pose.position.y = float(nearest_point[1])
        nearest.pose.position.z = 0.14
        self.nearest_pub.publish(nearest)

        goal = self.make_marker(
            Marker.SPHERE, 2, 'lookahead_goal', (1.0, 0.1, 0.1), 0.32)
        goal.header.stamp = now
        goal.pose.position.x = float(goal_point[0])
        goal.pose.position.y = float(goal_point[1])
        goal.pose.position.z = 0.16
        self.goal_pub.publish(goal)

        circle = self.make_marker(
            Marker.LINE_STRIP, 3, 'lookahead_circle', (1.0, 0.8, 0.0), 0.04)
        circle.header.stamp = now
        for angle in np.linspace(0.0, 2.0 * np.pi, 73):
            point = Point()
            point.x = float(current_pos[0] + lookahead * np.cos(angle))
            point.y = float(current_pos[1] + lookahead * np.sin(angle))
            point.z = 0.06
            circle.points.append(point)
        self.lookahead_pub.publish(circle)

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

        profile_speed = (self.waypoint_speeds[nearest_point_idx]
                         if self.waypoint_speeds is not None else self.max_speed)
        # Look farther ahead on fast sections while retaining the configured
        # base lookahead in tight corners.
        lookahead_speed = (self.speed_scale * profile_speed
                           if self.use_csv_speed else profile_speed)
        L = self.L + self.lookahead_gain * abs(float(lookahead_speed))

        # Search only forward along the recorded direction. For a closed race
        # track the search wraps through the end of the CSV back to its start.
        search_count = max(20, int(2.5 * L / self.waypoint_spacing) + 10)
        ahead = nearest_point_idx + np.arange(search_count)
        if self.loop:
            ahead %= len(waypoints)
        else:
            ahead = np.minimum(ahead, len(waypoints) - 1)
        local_l_index = np.argmin(np.abs(distances[ahead] - L))
        nearest_L_index = int(ahead[local_l_index])

#       Get the actual target waypoint
        nearest_L_point = waypoints[nearest_L_index]

        if self.visualize:
            self.publish_selection_markers(
                current_pos,
                waypoints[nearest_point_idx],
                nearest_L_point,
                L)
    
        #This quaternion is used to calculate yaw.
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

        #Steering Angle - may need to tune the wheelbase. Need to know how long our car is from axle to axle
        steering_angle = np.arctan(curvature * self.wheelbase)
        steering_angle = np.clip(
            steering_angle, -self.max_steering_angle, self.max_steering_angle)

        #Go fast when the path ahead is fairly straight, slow down for corners
        speed = self.max_speed if abs(steering_angle) < self.slow_angle else self.corner_speed
        if self.use_csv_speed and self.waypoint_speeds is not None:
            section_scale = (self.straight_speed_scale
                             if abs(steering_angle) < self.slow_angle
                             else self.corner_speed_scale)
            speed = (self.speed_scale * section_scale
                     * self.waypoint_speeds[nearest_point_idx])

        self.get_logger().info(
            f"pos=({x:.2f},{y:.2f}) "
            f"nearest_idx={nearest_point_idx} "
            f"target_idx={nearest_L_index} "
            f"target=({nearest_L_point[0]:.2f},{nearest_L_point[1]:.2f}) "
            f"L={L:.2f} "
            f"local=({rotated_distances[0]:.2f},{rotated_distances[1]:.2f}) "
            f"speed={speed:.2f} steer={steering_angle:.3f}",
            throttle_duration_sec=1.0)
        #Publish the drive message with the calculated speed and steering angle
        if self.enable_drive:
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
