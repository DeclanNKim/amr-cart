# Command reference

Everyday commands for running the cart. For first-time setup and calibration see
[BRINGUP.md](BRINGUP.md).

## 0. Every new terminal

```bash
cd ~/Documents/amr-cart && source /opt/ros/humble/setup.bash && source install/setup.bash
```

After changing any code or config file, rebuild (once, in any terminal):

```bash
colcon build && source install/setup.bash
```

Stop anything with **Ctrl+C** in its terminal. Only one program can use the LiDAR or the Uno at a
time, so stop the old launch before starting another.

---

## 1. LiDAR only

```bash
ros2 launch amr_cart lidar.launch.py
```

Check it publishes (~7 Hz):

```bash
ros2 topic hz /scan
```

## 2. Wheel encoders only

```bash
ros2 run amr_cart serial_bridge --ros-args --params-file src/amr_cart/config/serial_bridge.yaml
```

Watch the position the encoders report:

```bash
ros2 topic echo /wheel/odometry --field pose.pose.position
```

Raw counts straight from the Uno (stop the bridge or any launch first; Ctrl+C to exit):

```bash
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200 -q
```

---

## 3. Make a map

One launch starts the LiDAR, scan filter, SLAM and (in encoder mode) the encoder bridge + EKF.
You don't need sections 1 and 2.

**LiDAR only** — use this until all four encoders count. SLAM tracks movement by matching scans,
so you can push, carry or turn the cart:

```bash
ros2 launch amr_cart mapping.launch.py use_encoders:=false
```

**With wheel encoders** — SLAM only adds a scan after the *wheels* report 20 cm or ~11° of motion,
so the map won't update if the wheels don't turn:

```bash
ros2 launch amr_cart mapping.launch.py
```

Optional: update the map more often (default every 1.0 s):

```bash
ros2 launch amr_cart mapping.launch.py use_encoders:=false map_update_interval:=0.5
```

**Clear the map:** Ctrl+C and launch again.

**Save the map** (while mapping is still running; change the name each time):

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

Writes `my_map.pgm` (image) and `my_map.yaml` (scale and origin).

### Is the map good enough to save?

- Walls you passed are solid black lines with no big gaps.
- Each wall is one thin line, not doubled — doubled means it slipped: restart and go slower.
- Back at the start, the new walls land on the old ones.
- Floor you'll drive on is light grey (free), not dark grey-green (unknown).
- A few specks from people walking by are fine.

---

## 4. RViz2

```bash
rviz2
```

1. **Fixed Frame** → `map`
2. **Add → By topic**, as needed:

| Display | Topic | Shows |
|---|---|---|
| Map | `/map` | The map (Color Scheme `map`) |
| LaserScan | `/scan_filtered` | Live LiDAR points, cart and pusher removed |
| TF | — | `base_link` axes = where SLAM thinks the cart is (red forward, green left) |
| MarkerArray | `/slam_toolbox/graph_visualization` | Trail of where the cart has been |
| Odometry | `/odometry/filtered` | Encoder/EKF estimate (encoder mode only). Set **Keep** to 1 and untick **Covariance** to declutter |
| Path | `/plan` | Nav2's full route |
| Path | `/local_plan` | Where Nav2 wants to go next |
| Map | `/global_costmap/costmap` | Nav2 obstacles + safety margin (Color Scheme `costmap`) |

3. **File → Save Config** so you don't have to add them again.

Measure a distance: **Measure** tool, click one point then another.

## 5. Watch the cart's position (numbers)

Position on the map, SLAM-corrected (x, y in meters; last angle = heading in degrees):

```bash
ros2 run tf2_ros tf2_echo map base_link
```

Encoder-only estimate (encoder mode only):

```bash
ros2 topic echo /wheel/odometry --field pose.pose.position
```

---

## 6. Record and replay data

Record while mapping runs (Ctrl+C to stop):

```bash
mkdir -p ~/bags && ros2 bag record -o ~/bags/run_$(date +%H%M%S) /scan /scan_filtered /wheel/odometry /odometry/filtered /tf /tf_static
```

List recordings and see what's in one:

```bash
ls ~/bags
```

```bash
ros2 bag info ~/bags/<folder name>
```

Replay (stop the mapping launch first so the live and recorded data don't mix):

```bash
ros2 bag play ~/bags/<folder name>
```

---

## 7. Nav2 (shows directions; you push the cart)

Nothing drives the motors yet, so Nav2 only shows what it would do.

Terminal 1:

```bash
ros2 launch amr_cart mapping.launch.py use_encoders:=false
```

Terminal 2, once the map has appeared (ready at `Managed nodes are active`):

```bash
ros2 launch amr_cart navigation.launch.py
```

In RViz add `/plan`, `/local_plan` and `/global_costmap/costmap` (table above), click
**2D Goal Pose**, then click-and-drag on the map (the drag sets the final heading). Push the cart
along the line; the route updates as you go.

The exact command it would send (x = forward, y = left m/s; angular z = turn left rad/s):

```bash
ros2 topic echo /cmd_vel
```

Cancel the goal (otherwise it gives up after 60 s without movement):

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

---

## 8. Arduino firmware

Always use `/dev/ttyACM0` here, not `/dev/arduino` (uploading through the symlink fails with
"Device unsupported"). Stop any launch using the Uno first.

```bash
arduino-cli compile --upload --fqbn arduino:renesas_uno:unor4wifi -p /dev/ttyACM0 firmware/amr_encoders
```

---

## 9. Quick checks

Are the LiDAR and Uno plugged in?

```bash
ls -l /dev/rplidar /dev/arduino
```

What's running?

```bash
ros2 node list
```

Which topics exist, and is one publishing?

```bash
ros2 topic list
```

```bash
ros2 topic hz /scan_filtered
```

Leftover processes after a crash (look for duplicates before launching again):

```bash
pgrep -af "rplidar|slam|serial_bridge|ekf_node|scan_to_scan|nav2"
```
