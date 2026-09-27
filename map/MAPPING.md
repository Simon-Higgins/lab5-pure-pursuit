# My steps for mapping Levine 2nd floor with slam_toolbox

Needed at the end: `levine_2nd.pgm` and `levine_2nd.yaml` in this folder,
made on the real car.

Tested 2026-09-27 in a random room and it worked. The gotchas found that
day are baked into the steps below, so don't skip the checks.

## Pre/Laptop Tasks

- [ ] `git pull` in this repo.
- [ ] car's SSH login (`ssh <user>@<car>`) and `ROS_DOMAIN_ID`
- [ ] Car and joystick charged.
- [ ] The car has `slam_toolbox`, the map saver and (optional) foxglove:
      `ros2 pkg list | grep -E "slam_toolbox|nav2_map_server|foxglove"`.
      If not: `sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-foxglove-bridge`.

## On the car (three SSH terminals)

**Every terminal** needs ROS sourced first (it is not in `.bashrc`):
```bash
source /opt/ros/jazzy/setup.bash && source ~/f1tenth_ws/install/setup.bash
```

0. **Clean slate.** Two bringups at once share the VESC serial port and
   corrupt the odometry (the map comes out as a huge fuzzy blob). Check:
   ```bash
   pgrep -af "bringup_launch|online_async"
   ```
   Kill anything listed (`pkill -f bringup_launch; pkill -f online_async_launch`).

1. **LiDAR network.** The SICK is on 192.168.0.10 over ethernet and the
   wired connection does not always come up by itself:
   ```bash
   sudo nmcli con up "Wired connection 1"
   ip -4 -br addr show enP8p1s0        # want 192.168.0.2/24
   ```
   (`ping` is blocked for non-root on this Jetson, so don't trust a ping failure.)

2. **Sensors and teleop.** This car has a SICK lidar, so use the SICK launch,
   NOT `bringup_launch.py` (that one starts a Hokuyo driver that never connects):
   ```bash
   ros2 launch f1tenth_stack sick_bringup_launch.py
   ```
   Check `ros2 topic hz /scan` shows ~15-25 Hz and `ros2 topic hz /odom` ~50 Hz.
   (No `/scan` data means the network step failed OR the lidar driver crashed.
   No `/odom` means no map.)

   **Lidar driver crash.** If the lidar is still booting when bringup starts,
   the SICK driver fails its init and segfaults, while the rest of bringup
   (odom, joystick) carries on looking healthy. SLAM then never gets a scan
   and the map save times out. Give the lidar ~1 min after power-on before
   launching.

3. **Start SLAM** with our params file. The Jazzy defaults do NOT match the
   car: they want `base_footprint` (we publish `base_link`) and default to
   sim time (there is no `/clock`, so SLAM would ignore everything):
   ```bash
   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false slam_params_file:=/home/nvidia/f1tenth_ws/src/ese-6150-lab-5-pure-pursuit-group-2/map/slam_params.yaml
   ```
   To watch it live: `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`
   in a spare terminal, then Foxglove on the laptop -> `ws://<car-ip>:8765`.
   Use a **3D panel** (NOT the "Map" panel, that one is for GPS and just says
   "Waiting for messages"). Display frame `map`, tick `/map` and `/scan`.

4. **Drive the loop with the joystick.** Slow, about 1 m/s, smooth, no sharp
   turns, walls always in view. Go all the way round and a few metres past
   my start point so the loop closes, then stop and wait about 5 s.

   Messed up? Reset SLAM without relaunching and drive again:
   ```bash
   ros2 service call /slam_toolbox/reset slam_toolbox/srv/Reset "{pause_new_measurements: false}"
   ```

5. **Save the map** while SLAM is still running, from the folder I want the
   files in. slam_toolbox only builds the map image when someone is
   subscribed to `/map`, and it publishes every 5 s, so the saver needs a
   longer timeout than its 2 s default (otherwise "Failed to spin map
   subscription"):
   ```bash
   ros2 run nav2_map_server map_saver_cli -f levine_2nd --ros-args -p save_map_timeout:=20.0
   ```
   That writes `levine_2nd.pgm` and `levine_2nd.yaml` together.

6. **Quick look on the car** (no display, but VS Code can preview a PNG):
   ```bash
   python3 -c "from PIL import Image; Image.open('levine_2nd.pgm').save('levine_2nd.png')"
   ```

## Back on the laptop

Open the png and check it: walls are single crisp lines and the loop closes.
If walls are doubled or smeared then drive it again, slower. If the whole
thing is a giant blob with no walls, odometry was bad: see step 0.
Check that `levine_2nd.yaml` says `image: levine_2nd.pgm`. Then push to repo!
```bash
git add map/levine_2nd.pgm map/levine_2nd.yaml
git commit -m "Add Levine 2nd floor map from slam_toolbox"
git push
```
