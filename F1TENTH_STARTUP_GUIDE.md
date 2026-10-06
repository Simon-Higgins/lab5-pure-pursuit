# F1TENTH Real-Car Startup Guide

This guide applies to the Jetson workspace:

```text
/home/nvidia/f1tenth_ws
```

This vehicle uses a SICK LiDAR. Start the vehicle and sensors with `sick_bringup_launch.py`; do not use the Hokuyo-oriented `bringup_launch.py`.

## Common Pre-Startup Checks

1. Power on the vehicle, VESC, and SICK LiDAR.
2. Turn on and connect the 8BitDo controller.
3. Allow approximately 20–30 seconds for the LiDAR to boot.
4. Make sure the emergency stop is available and clear all people and obstacles from the vehicle's surroundings.

Check the devices from any terminal:

```bash
ls -l /dev/input/js0
ls -l /dev/sensors/vesc /dev/ttyACM0
nc -vz -w 2 192.168.0.10 2111
nc -vz -w 2 192.168.0.10 2112
```

Expected results:

- `/dev/input/js0` exists.
- Either `/dev/sensors/vesc` or `/dev/ttyACM0` exists.
- The SICK LiDAR is reachable on ports `2111` and `2112`.

> Run both `source` commands in every new terminal. Do not accidentally enter `~source` or `setup.bashsh`.

---

# Part 1: Manual Controller Mode

In this mode, a person controls speed and steering with the game controller. Pure Pursuit is not required. The particle filter is also unnecessary if you only need manual driving.

## Manual Terminal 1: Start the Vehicle, Controller, and SICK LiDAR

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 launch f1tenth_stack sick_bringup_launch.py
```

Keep this terminal running. Under normal conditions, this launch file starts:

- VESC communication;
- the controller node and teleoperation commands;
- the Ackermann command multiplexer;
- the SICK LiDAR;
- wheel odometry.

## Manual Terminal 2: Foxglove (Optional)

To view LiDAR and odometry data in Foxglove, open a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Connect from local Foxglove using:

```text
ws://localhost:8765
```

If Foxglove is running on a different computer, forward port `8765` from the Jetson or connect to `ws://<Jetson-IP>:8765`.

## Checks Before Manual Driving

Run the following in an additional terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 topic hz /joy
```

Press `Ctrl+C`, then check each remaining topic separately:

```bash
ros2 topic hz /scan
ros2 topic hz /sensors/core
ros2 topic hz /odom
```

Reference rates:

```text
/scan          approximately 15 Hz
/sensors/core  approximately 50 Hz
/odom          approximately 50 Hz
```

Do not begin driving until `/joy` updates in response to controller input. Start at low speed in a safe area.

## View the Final Chassis Command During Manual Driving

```bash
ros2 topic echo /ackermann_cmd
```

If controller messages are present but the vehicle does not move, check:

```bash
ros2 topic hz /joy
ros2 topic hz /ackermann_cmd
ros2 topic hz /sensors/core
```

---

# Part 2: Pure Pursuit Autonomous Mode

This mode uses the `race_1` map, particle-filter localization, and the `race1.csv` trajectory. Keep all four terminals below running at the same time.

> Autonomous mode publishes real speed and steering commands to the chassis. Clear the track, keep the controller or physical emergency stop ready, and perform the first steering check with the driven wheels raised.

## Autonomous Terminal 1: Start the Vehicle, Controller, and SICK LiDAR

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 launch f1tenth_stack sick_bringup_launch.py
```

## Autonomous Terminal 2: Start the Particle Filter

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 launch particle_filter localize_launch.py
```

Current particle-filter settings:

```yaml
map: race_1
max_particles: 10000
max_viz_particles: 30
```

## Autonomous Terminal 3: Start the Foxglove Bridge

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

A successful startup should print:

```text
Server listening on port 8765
```

### Set the Initial Pose in Foxglove

1. Set `Fixed frame: map` and `Display frame: map` in the 3D panel.
2. Enable `/map`, `/scan`, `/pf/viz/particles`, and `/pf/viz/inferred_pose`.
3. Select `Publish 2D pose estimate (/initialpose)`.
4. Press and hold the left mouse button at the vehicle's actual map position, drag toward its actual forward direction, and release.
5. Confirm that the particle-filter terminal prints `SETTING POSE` and that `/scan` aligns with the map boundaries.

Before starting Pure Pursuit, check its localization input:

```bash
ros2 topic hz /pf/pose/odom
ros2 topic info /pf/pose/odom
```

The expected message type is:

```text
nav_msgs/msg/Odometry
```

## Autonomous Terminal 4: Start race1 Pure Pursuit

Run this only after the initial pose is correct, the laser scan aligns with the map, and `/pf/pose/odom` is publishing continuously:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 run pure_pursuit pure_pursuit_raceday_node.py \
  --ros-args \
  -p waypoint_file:=race1.csv \
  -p loop:=true \
  -p use_csv_speed:=true \
  -p straight_speed_scale:=0.82 \
  -p corner_speed_scale:=0.72 \
  -p slow_angle:=0.15 \
  -p lookahead:=0.65 \
  -p lookahead_gain:=0.25 \
  -p max_steering_angle:=0.34 \
  -p enable_drive:=true \
  -p visualize:=true
```

Pure Pursuit interfaces:

```text
Subscribe: /pf/pose/odom  [nav_msgs/msg/Odometry]
Publish:   /drive         [ackermann_msgs/msg/AckermannDriveStamped]
```

Enable these topics in Foxglove:

```text
/map
/scan
/pf/viz/particles
/pf/viz/inferred_pose
/pure_pursuit/waypoints
/pure_pursuit/goal
```

Visualization details:

- The path line represents the waypoints in `race1.csv`.
- The goal marker represents the lookahead point currently selected by Pure Pursuit.
- The base lookahead is `0.65 m`; `lookahead_gain=0.25` increases it with speed.

## Monitor Autonomous Driving

Use an additional terminal to run these checks one at a time:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/f1tenth_ws/install/setup.bash

ros2 topic hz /pf/pose/odom
ros2 topic hz /drive
ros2 topic echo /drive
ros2 topic echo /ackermann_cmd
```

`drive.speed` is measured in `m/s`, and `drive.steering_angle` is measured in `rad`. Positive steering means left; negative steering means right.

## Stop Autonomous Driving

1. If the vehicle is becoming unsafe, use the controller safety mechanism or physical emergency stop first.
2. Press `Ctrl+C` in Autonomous Terminal 4 to stop Pure Pursuit.
3. For a complete shutdown, stop the Foxglove, particle-filter, and bringup terminals afterward.

---

# Common Troubleshooting

## No Messages on `/scan`

Confirm that the SICK launch file was used:

```bash
ros2 launch f1tenth_stack sick_bringup_launch.py
```

Check the SICK network ports:

```bash
nc -vz -w 2 192.168.0.10 2111
nc -vz -w 2 192.168.0.10 2112
```

## No Messages on `/odom`

```bash
ls -l /dev/sensors/vesc /dev/ttyACM0
ros2 topic hz /sensors/core
```

If the VESC USB connection was unplugged or re-enumerated after bringup started, stop and restart bringup.

## No Messages on `/pf/pose/odom`

Check each required input:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /initialpose --once
```

Confirm that the particle-filter terminal printed `SETTING POSE`.

## Red Exclamation Mark in Foxglove

First check whether the corresponding topics are publishing:

```bash
ros2 topic hz /scan
ros2 topic hz /pf/viz/inferred_pose
```

Then confirm that the Foxglove 3D panel uses `map` as its `Fixed frame`.

## Foxglove Bridge Reports That the Port Is in Use

An `Address already in use` error means another Foxglove Bridge already occupies port `8765`. Do not start a second bridge. Inspect the listener with:

```bash
ss -ltnp | grep 8765
```

## Rebuild After Modifying Code

A rebuild is unnecessary for a normal startup. After changing source code, configuration, or waypoints, run:

```bash
cd /home/nvidia/f1tenth_ws
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install --packages-select particle_filter pure_pursuit

source /home/nvidia/f1tenth_ws/install/setup.bash
```

Restart all affected ROS nodes after the build completes.
