import os
import numpy as np

#Load in our files

csv_path = os.path.expanduser('~/roboracer_ws/src/ese-6150-lab-5-pure-pursuit-group-2/pure_pursuit/waypoints/levine.csv')        

file = open(csv_path,'r')

data = np.loadtxt(file,delimiter=",",skiprows=1)


#From here we calculate the goal point, this updates at every timestep
waypoints = data[:,:2]


#Current Position
current_pos = np.array([-10.968,0.2145])

#Find distances to each point
distances = np.linalg.norm((waypoints - current_pos),axis=1)

#Find nearest point
nearest_point_idx = np.argmin(distances)

#Filter down to points that are beyond our nearest point so we dont go backwards
filtered_distances = distances[nearest_point_idx:]

#L
L = 1

#Find the point closest to L meters away from us
nearest_L_index = np.argmin(np.abs(distances-L))

nearest_L_point = waypoints[nearest_L_index]

#We now have our goal point and need to rotate our coordinate system so that we can calculate our steering angle

x = 0.200562
y = 0.391904
z = 0.360423
w = 0.822363

yaw = np.arctan2(2 * ((z* w) + x *y)),1 -(2 *(y**2)+ (z**2))

rotation_matrix = np.array([
    [np.cos(-yaw), -np.sin(-yaw)],
    [np.sin(-yaw), np.cos(-yaw)]
])

dx = nearest_L_point[0] - current_pos[0]
dy = nearest_L_point[0] - current_pos[1]

vectorized_distance = np.array([dx,dy])

rotated_distances = rotation_matrix @ vectorized_distance

radius = (L **2) / 2*np.abs(rotated_distances[1])

curvature = 1 / radius

#We now have our curvature and want to steer along the curvature

wheelbase = 0.22

steering_angle = np.arctan(curvature * wheelbase)

