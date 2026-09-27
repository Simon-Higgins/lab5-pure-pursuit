# My steps for mapping Levine 2nd floor with slam_toolbox

Needed at the end: `levine_2nd.pgm` and `levine_2nd.yaml` in this folder,
made on the real car.

## Pre/Laptop Tasks

- [ ] `git pull` in this repo.
- [ ] car's SSH login (`ssh <user>@<car>`) and `ROS_DOMAIN_ID`
- [ ] Car and joystick charged.
- [ ] The car has `slam_toolbox` and the map saver:
      `ros2 pkg list | grep -E "slam_toolbox|nav2_map_server"`.
      If not: `sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server`.

## On the car (three SSH terminals)

1. **Sensors and teleop**:
   ```bash
   ros2 launch f1tenth_stack bringup_launch.py
   ```
   Check that `ros2 topic hz /scan` shows ~40 Hz and that
   `ros2 run tf2_tools view_frames` shows `odom -> base_link -> laser`.
   (No `odom -> base_link` means no map)

2. **Start SLAM:**
   ```bash
   ros2 launch slam_toolbox online_async_launch.py
   ```
   The defaults (`base_link`, `odom`, `/scan`) match the car. Watch `/map`
   in RViz or Foxglove.

3. **Drive the loop with the joystick.** Slow, about 1 m/s, smooth, no sharp
   turns, walls always in view. Go all the way round and a few metres past
   my start point so the loop closes, then stop and wait about 5 s.

4. **Save the map** while SLAM is still running, from the folder I want the
   files in:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f levine_2nd
   ```
   That writes `levine_2nd.pgm` and `levine_2nd.yaml` together.

## Back on the laptop

```bash
scp <user>@<car>:~/levine_2nd.* ~/Projects/ese-6150-lab-5-pure-pursuit-group-2/map/
```
Open the pgm and check it: walls are single crisp lines and the loop closes.
If walls are doubled or smeared then drive it again, slower.
Check that `levine_2nd.yaml` says `image: levine_2nd.pgm`. Then push to repo!
```bash
git add map/levine_2nd.pgm map/levine_2nd.yaml
git commit -m "Add Levine 2nd floor map from slam_toolbox"
git push
```
