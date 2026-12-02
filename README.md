# AMR Cart

Differential-drive cart: RPLiDAR + Arduino Uno (wheel encoders over USB serial) + Jetson Orin Nano.

**Platform:** JetPack 6 (Ubuntu 22.04) · ROS 2 Humble · Gazebo Fortress

## Data flow

```
Arduino (encoders) --USB serial--> serial bridge --/odom--> robot_localization (EKF) --> odom->base_link TF
RPLiDAR --USB--> rplidar_ros --/scan--> slam_toolbox (mapping) / Nav2 AMCL (localization) --> Nav2 --/cmd_vel--> serial bridge --> Arduino (motors)
```

## Dependencies

All installed from apt via `rosdep` (declared in `src/amr_cart/package.xml`):

| Package | Purpose |
|---|---|
| `rplidar_ros` | RPLiDAR driver, publishes `/scan` |
| `python3-serial` (pyserial) | Jetson <-> Arduino UART link |
| `robot_localization` | EKF fusing wheel odometry (+ IMU later) |
| `slam_toolbox` | Builds the 2D map (Nav2 itself does not map) |
| `navigation2`, `nav2_bringup` | Localization (AMCL), planning, control |
| `robot_state_publisher`, `xacro` | Robot model (URDF) and static TFs |
| `rviz2` | Visualization |
| `ros_gz_sim`, `ros_gz_bridge` | Gazebo Fortress simulation + ROS bridge |
| `teleop_twist_keyboard` | Drive manually while mapping |

Arduino side: an encoder library such as [Encoder](https://www.pjrc.com/teensy/td_libs_Encoder.html) (Paul Stoffregen). Flash with Arduino IDE or `arduino-cli`.

## Firmware (Arduino Uno R4 WiFi)

`firmware/amr_encoders/` reads the four goBILDA 5202 (13.7:1) encoders and sends
`E,<millis>,<FL>,<FR>,<RL>,<RR>` 50 times a second at 115200 baud
(cumulative counts, 384.5 per wheel revolution).

| Wheel | Encoder A | Encoder B |
|---|---|---|
| Front left | D2 | D3 |
| Front right | D8 | D12 |
| Rear left | A1 | A2 |
| Rear right | A3 | D11 |

Encoder power: 5V and GND from the Uno. Each pin above has its own interrupt
channel; don't move an encoder to another pin without checking the R4 WiFi pinmux.
Free for motors later: D4, D5, D6, D7, D9, D10, D13 (all PWM-capable).

## Setup

```bash
# one-time
sudo rosdep init && rosdep update
sudo cp udev/99-amr-cart.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger
# -> /dev/rplidar and /dev/arduino, readable without sudo; also allows Arduino uploads

# build
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

Measure the cart and fill in `src/amr_cart/config/serial_bridge.yaml`
(wheel diameter, wheelbase, track width) and the LiDAR height/offset in
`launch/mapping.launch.py`.

## Upload firmware

```bash
arduino-cli compile --upload --fqbn arduino:renesas_uno:unor4wifi -p /dev/ttyACM0 firmware/amr_encoders
```

## Run

All everyday commands (mapping, saving, RViz, recording, Nav2, firmware) are in [COMMANDS.md](COMMANDS.md).

```bash
ros2 launch amr_cart mapping.launch.py                      # encoders + EKF + SLAM
ros2 launch amr_cart mapping.launch.py use_encoders:=false  # LiDAR only
ros2 launch amr_cart lidar.launch.py                        # LiDAR driver alone
ros2 launch amr_cart navigation.launch.py                   # Nav2, second terminal, while mapping runs
```

Topics: `/scan`, `/scan_filtered` (cart body and pusher removed; used for mapping), `/wheel/odometry` (raw encoders), `/odometry/filtered` (EKF), `/map`, and from Nav2 `/plan` (path), `/local_plan` (next ~1.7 s), `/cmd_vel` (velocity command; nothing drives the motors yet).

Nav2 settings: `config/nav2_params.yaml` lists only what differs from Nav2's defaults (mecanum sideways motion, cart footprint, `/scan_filtered`); `navigation.launch.py` merges it over them.

## Encoder bring-up checklist

1. Upload firmware, then `cat /dev/arduino` — expect `E,...` lines at 50 Hz.
2. Roll the cart **forward** by hand: all four counts should increase. Flip
   `DIRECTION` in the sketch for any that decrease, re-upload.
3. Spin each wheel alone to confirm FL/FR/RL/RR are wired to the right pins.
4. `ros2 launch amr_cart mapping.launch.py`, then `ros2 topic echo /wheel/odometry --field pose.pose`:
   - push forward 1 m → x ≈ +1
   - slide left 1 m → y ≈ +1 (if y goes negative or barely moves, the mecanum
     wheels may be mounted in the wrong pattern - rollers should form an X seen from above)
   - turn in place 90° counter-clockwise → yaw ≈ +90°
5. If distances are consistently off, recheck `wheel_diameter`; if only turns
   are off, adjust `wheelbase`/`track_width`.
