"""Arduino encoder bridge.

Reads `E,<millis>,<FL>,<FR>,<RL>,<RR>` lines (cumulative encoder counts) from
the Uno and publishes mecanum wheel odometry on /wheel/odometry.
robot_localization fuses that and publishes the odom -> base_link transform.
"""
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def mecanum_forward(d_fl, d_fr, d_rl, d_rr, half_wheelbase, half_track):
    """Wheel travel (m) -> robot motion (dx, dy, dtheta) in the robot's own frame.

    Standard X-pattern mecanum (rollers form an X seen from above).
    x forward, y left, theta counter-clockwise.
    """
    dx = (d_fl + d_fr + d_rl + d_rr) / 4.0
    dy = (-d_fl + d_fr + d_rl - d_rr) / 4.0
    dtheta = (-d_fl + d_fr - d_rl + d_rr) / (4.0 * (half_wheelbase + half_track))
    return dx, dy, dtheta


def parse_line(line):
    """Return (millis, [fl, fr, rl, rr]) or None for anything that isn't a valid E line."""
    parts = line.strip().split(',')
    if len(parts) != 6 or parts[0] != 'E':
        return None
    try:
        values = [int(p) for p in parts[1:]]
    except ValueError:
        return None
    return values[0], values[1:]


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')
        self.port = self.declare_parameter('port', '/dev/arduino').value
        self.baud = self.declare_parameter('baud', 115200).value
        # Measure these on the cart. Wheelbase = front-to-rear axle distance,
        # track = left-to-right wheel distance, both center to center.
        wheel_diameter = self.declare_parameter('wheel_diameter', 0.096).value
        self.half_wheelbase = self.declare_parameter('wheelbase', 0.30).value / 2.0
        self.half_track = self.declare_parameter('track_width', 0.30).value / 2.0
        counts_per_rev = self.declare_parameter('counts_per_rev', 384.5).value
        self.max_wheel_speed = self.declare_parameter('max_wheel_speed', 5.0).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        publish_tf = self.declare_parameter('publish_tf', False).value

        self.meters_per_count = math.pi * wheel_diameter / counts_per_rev
        self.pub = self.create_publisher(Odometry, 'wheel/odometry', 10)
        self.tf = TransformBroadcaster(self) if publish_tf else None

        self.x = self.y = self.theta = 0.0
        self.last = None  # (millis, counts) of the previous line
        self.running = True
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

    def read_loop(self):
        warned = False
        while self.running and rclpy.ok():
            try:
                with serial.Serial(self.port, self.baud, timeout=0.5) as ser:
                    self.get_logger().info(f'Connected to {self.port}')
                    warned = False
                    self.last = None
                    while self.running and rclpy.ok():
                        raw = ser.readline()
                        if not raw:
                            self.get_logger().warn(
                                'No data from Arduino for 0.5 s', throttle_duration_sec=5.0)
                            continue
                        parsed = parse_line(raw.decode('ascii', errors='ignore'))
                        if parsed:
                            self.on_counts(*parsed)
            except (serial.SerialException, OSError) as e:
                if not warned:
                    self.get_logger().warn(f'{self.port} unavailable ({e}); retrying every second')
                    warned = True
                time.sleep(1.0)

    def on_counts(self, millis, counts):
        if self.last is None or millis <= self.last[0]:
            # First line, or the Arduino restarted: start counting from here.
            self.last = (millis, counts)
            return
        dt = (millis - self.last[0]) / 1000.0
        d = [(c - p) * self.meters_per_count for c, p in zip(counts, self.last[1])]
        self.last = (millis, counts)

        if max(abs(v) for v in d) / dt > self.max_wheel_speed:
            self.get_logger().warn(f'Ignoring impossible encoder jump: {d}')
            return

        dx, dy, dth = mecanum_forward(*d, self.half_wheelbase, self.half_track)
        mid = self.theta + dth / 2.0
        self.x += dx * math.cos(mid) - dy * math.sin(mid)
        self.y += dx * math.sin(mid) + dy * math.cos(mid)
        self.theta = math.atan2(math.sin(self.theta + dth), math.cos(self.theta + dth))
        self.publish(dx / dt, dy / dt, dth / dt)

    def publish(self, vx, vy, wz):
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.theta / 2.0), math.cos(self.theta / 2.0)

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = wz
        # Diagonal variances. Sideways and turning slip more than forward on mecanum.
        for i, v in enumerate((0.01, 0.05, 1e6, 1e6, 1e6, 0.05)):
            msg.pose.covariance[i * 7] = v
            msg.twist.covariance[i * 7] = v
        self.pub.publish(msg)

        if self.tf:
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
