# Encoder Bring-Up Checklist

Step-by-step guide for connecting the Arduino Uno R4 WiFi encoders to the
Jetson and getting accurate odometry and maps. Work through it in order; each
step builds on the one before.

**Every new terminal:** start with

```bash
cd ~/Documents/amr-cart && source install/setup.bash
```

This moves into the project and loads its ROS packages. Without it, `ros2 launch amr_cart ...`
fails with "package not found". (ROS itself is already loaded by `~/.bashrc`.)

---

## Part 1 — Before the Uno arrives

### ☐ 1.1 Measure the cart

Use a tape measure, all values in **meters**, **center to center**:

| Value | How to measure |
|---|---|
| Wheel diameter | Across the wheel, roller to roller. goBILDA mecanum is usually 0.096 or 0.104 |
| Wheelbase | Front axle center to rear axle center |
| Track width | Left wheel center to right wheel center |
| LiDAR x / y | From the center of the cart (midway between all 4 wheels) to the LiDAR's center. x = forward, y = left |
| LiDAR z | From the floor to the LiDAR's spinning lens |
| Cart outline | From the cart center to the outside of the frame/columns: front, rear, left, right (at LiDAR height) |

### ☐ 1.2 Enter the wheel measurements

```bash
nano src/amr_cart/config/serial_bridge.yaml
```

Replace `wheel_diameter`, `wheelbase` and `track_width`. Save with Ctrl-O, Enter, exit with Ctrl-X.
These convert encoder counts into meters and turning angles; every odometry number depends on them.

### ☐ 1.3 Enter the LiDAR position

```bash
nano src/amr_cart/launch/mapping.launch.py
```

Find the line:

```python
arguments=['--z', '0.2', '--frame-id', 'base_link', '--child-frame-id', 'laser']),
```

and replace it with your measurements, for example:

```python
arguments=['--x', '0.05', '--y', '0.0', '--z', '0.25', '--frame-id', 'base_link', '--child-frame-id', 'laser']),
```

This tells ROS where the LiDAR sits on the cart, so walls end up in the right place relative to the wheels.

### ☐ 1.3b Enter the cart outline (hides the cart and you from the map)

```bash
nano src/amr_cart/config/scan_filter.yaml
```

`filter1` (`cart_body`) removes every LiDAR point inside a box around the cart, so the cart's
columns and frame never appear on the map. Set `min_x`/`max_x` (rear/front) and `min_y`/`max_y`
(right/left) to your cart-outline measurements **plus about 3 cm**. Rear and right are negative.
Example for a cart reaching 0.30 m forward, 0.30 m back and 0.25 m to each side:
`min_x: -0.33`, `max_x: 0.33`, `min_y: -0.28`, `max_y: 0.28`.

`filter2` (`pusher`) removes a zone behind the cart where you stand while pushing. Set its `max_x`
to the same value as `filter1`'s `min_x`. **Delete `filter2` once the motors drive the cart**, or it
will be blind to obstacles behind it.

Both boxes are relative to the cart center, so they only line up if step 1.3 (LiDAR position) is right.

Then copy the `cart_body` numbers into the two `footprint:` lines in
`src/amr_cart/config/nav2_params.yaml` (corners as `[x, y]`: front-left, front-right, rear-right,
rear-left) so Nav2 knows how big the cart is.

### ☐ 1.4 Rebuild

```bash
colcon build --symlink-install && source install/setup.bash
```

Copies the edited config into the installed package. Expect `Summary: 1 package finished`.

### ☐ 1.5 Check the LiDAR still works

```bash
ros2 launch amr_cart lidar.launch.py
```

Expect `RPLidar health status : OK.` Stop with Ctrl-C.

### ☐ 1.6 Wire the encoders (Uno unplugged)

Each goBILDA encoder cable has 4 wires: **GND, 5V, A, B**. Check the wire order on goBILDA's
spec sheet before connecting.

| Wheel | Encoder A → | Encoder B → |
|---|---|---|
| Front left | D2 | D3 |
| Front right | D8 | D12 |
| Rear left | A1 | A2 |
| Rear right | A3 | D11 |

All 4 encoder GND wires → Uno GND. All 4 encoder 5V wires → Uno 5V.
**Don't move encoders to other pins**: each of these 8 has its own interrupt channel, and some
other pins share one.

### ☐ 1.7 Commit tonight's work

```bash
git add -A && git commit -m "Encoder firmware, serial bridge, EKF, mapping launch, udev rules" && git push
```

Saves everything to GitHub so nothing is lost if the Jetson has problems.

---

## Part 2 — Uno connected

### ☐ 2.1 Plug in the Uno and check it appears

```bash
ls -l /dev/arduino
```

Expect `/dev/arduino -> ttyACM0` (number may differ). The udev rule creates this name, so it
stays the same no matter what order USB devices are plugged in.
**If it's missing**, see [Troubleshooting](#troubleshooting).

### ☐ 2.2 Upload the firmware

```bash
arduino-cli compile --upload --fqbn arduino:renesas_uno:unor4wifi -p /dev/ttyACM0 firmware/amr_encoders
```

Compiles the sketch for the R4 WiFi and flashes it. Takes about a minute; the progress bar
reaches 100% and it exits without an error.

**Use the real port (`/dev/ttyACM0`, the target shown by `ls -l /dev/arduino`) for `arduino-cli`,
not `/dev/arduino`.** Through the alias, arduino-cli skips the reset that puts the Uno into upload
mode and fails with `Device unsupported`, and its monitor shows nothing. ROS uses `/dev/arduino`
normally; only arduino-cli has this problem.
If you get `arduino-cli: command not found`, run `source ~/.profile` and retry.

### ☐ 2.3 Watch the raw encoder data

```bash
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200 -q
```

Shows what the Uno sends. Expect a stream of lines like:

```
E,10240,0,0,0,0
```

Format: `E, Uno-uptime-ms, FL, FR, RL, RR`. Counts start at 0 and stay there while the wheels are still.
**Keep this running for 2.4 and 2.5.** Stop with Ctrl-C.

### ☐ 2.4 Check each wheel is on the right pins

Turn **one wheel at a time** by hand, about one full turn forward:

| Turn this wheel | This column should change (≈ ±385 per turn) |
|---|---|
| Front left | 1st number after the time |
| Front right | 2nd |
| Rear left | 3rd |
| Rear right | 4th |

If the wrong column changes, two encoder cables are swapped. Fix the wiring (not the code).
If a count only flickers between two values (e.g. 0 and 1), one of that encoder's A/B wires
isn't connected.

### ☐ 2.5 Check count direction

Roll the **whole cart forward** about 1 m. Every count should **increase**.

No room to roll it? Lift the cart and turn each wheel **forward** by hand instead: the **top of
the wheel moves toward the front of the cart**. Each wheel's count should increase.

For any wheel whose count decreases (expect one whole side, because the motors face opposite
ways), open the sketch:

```bash
nano firmware/amr_encoders/amr_encoders.ino
```

and change that wheel's entry in this line to `-1` (order is FL, FR, RL, RR):

```cpp
const int8_t DIRECTION[4] = {1, 1, 1, 1};
```

Example: if both right wheels count down, use `{1, -1, 1, -1}`. Then re-upload (step 2.2) and
repeat this step until all four increase going forward.

---

## Part 3 — Odometry in ROS

### ☐ 3.1 Start everything

Terminal 1:

```bash
ros2 launch amr_cart mapping.launch.py
```

Starts the LiDAR, the encoder bridge, the EKF and slam_toolbox. Look for
`Connected to /dev/arduino` and `RPLidar health status : OK.` and no red `ERROR` lines.

### ☐ 3.2 Check data is flowing

Terminal 2:

```bash
ros2 topic hz /wheel/odometry
```

Expect about 50 Hz. Ctrl-C, then:

```bash
ros2 topic hz /odometry/filtered
```

Expect about 30 Hz. `/wheel/odometry` is the raw encoder estimate; `/odometry/filtered` is the
EKF's output, which drives the `odom → base_link` transform used for mapping.

### ☐ 3.3 Movement tests

Restart terminal 1's launch before each test so position starts at zero. In terminal 2:

```bash
ros2 topic echo /wheel/odometry --field pose.pose
```

Mark the start point on the floor with tape, push the cart by hand, then read the last
`position` and `orientation`:

| Test | Expected result |
|---|---|
| Push straight forward 1.00 m | `x` ≈ 1.0, `y` ≈ 0 |
| Slide straight left 1.00 m (no turning) | `y` ≈ +1.0, `x` ≈ 0 |
| Turn in place 90° counter-clockwise (seen from above) | `orientation z` ≈ 0.707 |

Orientation is a quaternion: `z` = 0.383 means 45°, 0.707 means 90°, 1.0 means 180°.
Negative `z` means clockwise.

- **Forward is negative** → direction flags are wrong; redo 2.5.
- **Slide left gives negative `y` or almost nothing** → mecanum wheels may be in the wrong
  arrangement. Seen from above, the rollers on the four wheels should form an **X**.
- **Turn is the wrong sign** → left and right wheels may be swapped in wiring; redo 2.4.

### ☐ 3.4 Calibrate

Small errors are normal; correct them in `serial_bridge.yaml`, rebuild (step 1.4) and retest:

- **Forward distance off** (e.g. pushed 1.00 m, odometry says 0.95):
  `new wheel_diameter = old wheel_diameter × actual ÷ reported` → `0.096 × 1.00 ÷ 0.95 = 0.101`.
  Push farther (3–5 m) for a more accurate number.
- **Turn angle off** (e.g. turned 360°, odometry says 380°):
  multiply **both** `wheelbase` and `track_width` by `reported ÷ actual` → `× 380 ÷ 360`.
  Do several full turns for accuracy.

Fix the distance first, then the turns.

---

## Part 4 — Mapping

### ☐ 4.1 Check the LiDAR faces the right way

With `mapping.launch.py` running, open RViz in terminal 2:

```bash
rviz2
```

Set **Fixed Frame** to `base_link`, then **Add** → **LaserScan** (topic `/scan`) and **Add** → **TF**.
Stand about 1 m **in front of** the cart. Your legs should appear along the red (x) axis of
`base_link`. If they appear behind, add `'--yaw', '3.14159'` to the LiDAR line from step 1.3, rebuild
and check again.

Then check the cart filter: change the LaserScan display's topic from `/scan` to `/scan_filtered`.
The cart's columns and frame (and you, standing behind it) should disappear while walls stay.
If a column still shows, enlarge the box in `scan_filter.yaml` (step 1.3b), rebuild, relaunch.

### ☐ 4.2 Make a map

Walk **directly behind** the cart while pushing: that's the only place the pusher zone hides you.
Anyone beside or in front of the cart will be added to the map.

In RViz, set **Fixed Frame** to `map` and **Add** → **Map** (topic `/map`). Push the cart slowly
around the room, including past any open sides of the earlier test map. Go back to the start point
at the end: returning to a place it has already seen lets slam_toolbox correct accumulated drift.

### ☐ 4.3 Save the map

Terminal 3, while the launch is still running:

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/room1
```

Writes `room1.pgm` (image) and `room1.yaml` (scale and origin); Nav2 uses these later. Use a new
name each time or it overwrites.

### ☐ 4.4 Commit

```bash
git add -A && git commit -m "Calibrate wheel odometry and LiDAR mount" && git push
```

---

## Part 5 — Nav2 (watch its directions while you push)

Nothing drives the motors yet, so Nav2 only *shows* what it would do; you push the cart along.

### ☐ 5.1 Start mapping, then Nav2

Terminal 1 (`use_encoders:=false` until all four encoders count):

```bash
ros2 launch amr_cart mapping.launch.py use_encoders:=false
```

Terminal 2, once the map has appeared:

```bash
ros2 launch amr_cart navigation.launch.py
```

Ready when it prints `Managed nodes are active`.

### ☐ 5.2 Add the Nav2 displays in RViz

Add → By topic: `/plan` (Path, the full route), `/local_plan` (Path, where it wants to go next),
`/global_costmap/costmap` (Map, Color Scheme `costmap`: obstacles plus a safety margin).

### ☐ 5.3 Give it a goal and follow it

Click **2D Goal Pose** in the RViz toolbar, then click-and-drag on the map (drag sets the final
heading). Push the cart along the green line; the path re-plans as you move. To see the exact
command (x = forward, y = left, angular z = turn left, m/s and rad/s):

```bash
ros2 topic echo /cmd_vel
```

It gives up if the cart doesn't move for 60 s. To stop early:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `/dev/arduino` missing | Run `lsusb \| grep 2341`. If the Uno shows a product ID other than `1002`, the udev rule doesn't match it: use `-p /dev/ttyACM0` (and `arduino_port:=/dev/ttyACM0` for the launch) and let Claude update the rule. |
| Upload says `Device unsupported` | You used `-p /dev/arduino`. Use `-p /dev/ttyACM0` (see step 2.2). |
| Upload says no device found / times out | Double-tap the Uno's RESET button (the LED pulses, meaning bootloader mode) and rerun step 2.2. |
| Monitor shows garbled characters | Wrong speed: make sure `-c baudrate=115200` is included. |
| All counts stay 0 | Check encoder 5V and GND wiring; make sure the upload succeeded. |
| `No data from Arduino for 0.5 s` in the launch | Another program (e.g. the monitor from 2.3) has the port open. Close it. |
| `Ignoring impossible encoder jump` | Electrical noise on encoder wires. Keep encoder cables away from motor power cables. |
| LiDAR `SL_RESULT_OPERATION_TIMEOUT` | Unplug and replug the LiDAR USB, then relaunch. |
| Map looks smeared or doubled | Move slower, especially when turning; check odometry calibration (3.4). |
| Only want the old LiDAR-only behavior | `ros2 launch amr_cart mapping.launch.py use_encoders:=false` |
