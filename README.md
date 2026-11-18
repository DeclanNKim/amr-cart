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

## Setup

```bash
# one-time
sudo rosdep init && rosdep update
sudo usermod -aG dialout $USER   # serial port access; log out/in after

# build
cd amr_cart_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch amr_cart lidar.launch.py lidar_port:=/dev/ttyUSB0
```
