#!/usr/bin/env python3
"""Module B: perception-to-control with damping and hardware safety.

Completed version of Resources/Greenswip_autonomy_sprint/Vision_control_starter.py.

Pipeline per camera frame:
    green HSV mask -> centroid -> normalised steering error in [-1, 1]
    -> centre deadband -> proportional angular command (clamped)
    -> forward speed reduced as the turn gets sharper (clamped) -> /cmd_vel

Safety (always active, not configurable off):
    * /manual_override (std_msgs/Bool): True publishes a zero Twist immediately and holds
      zero until False is received.
    * Frame watchdog: if no camera frame has been processed for `frame_timeout` seconds
      (camera stalled or video ended), a zero Twist is published at `watchdog_rate_hz`.
"""
import os

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

DEFAULT_VIDEO = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'Resources', 'Greenswip_autonomy_sprint', 'sample_path.mp4')

# Green target in OpenCV HSV (H 0-179). Verified on all 450 frames of sample_path.mp4:
# the cube is always detected; the blue sphere and orange cylinder never enter the mask.
GREEN_LOW = np.array([35, 60, 60])
GREEN_HIGH = np.array([85, 255, 255])
MIN_TARGET_AREA = 500.0  # moments m00 (mask is 0/255, so this is 500/255 ≈ 2 px)


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', DEFAULT_VIDEO)
        self.declare_parameter('max_linear_vel', 0.5)    # m/s
        self.declare_parameter('max_angular_vel', 0.8)   # rad/s
        # Centre deadband, as a fraction of half the image width (0 disables).
        self.declare_parameter('deadband', 0.05)
        # Forward-speed reduction in turns: v = v_max * max(min_speed_scale,
        #   1 - turn_slowdown * |w| / w_max). 0 disables.
        self.declare_parameter('turn_slowdown', 0.7)
        self.declare_parameter('min_speed_scale', 0.3)
        # Watchdog: stop if no frame for this long. 0.4 s + one 50 ms watchdog period
        # keeps the worst-case stop latency under the required 0.5 s.
        self.declare_parameter('frame_timeout', 0.4)
        self.declare_parameter('watchdog_rate_hz', 20.0)

        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.turn_slowdown = float(self.get_parameter('turn_slowdown').value)
        self.min_speed_scale = float(self.get_parameter('min_speed_scale').value)
        self.frame_timeout = float(self.get_parameter('frame_timeout').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Bool, '/manual_override', self.on_override, 10)

        video_path = self.get_parameter('video_path').value
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open video: {video_path}')
        else:
            self.get_logger().info(f'Video: {video_path}')

        self.override = False
        self.stream_ended = False
        self.watchdog_tripped = False
        self.last_frame_time = self.get_clock().now()

        self.frame_timer = self.create_timer(1.0 / 30.0, self.process_frame)
        rate = float(self.get_parameter('watchdog_rate_hz').value)
        self.watchdog_timer = self.create_timer(1.0 / rate, self.check_watchdog)

    # ---------------------------------------------------------------- safety
    def publish_stop(self):
        self.cmd_pub.publish(Twist())  # explicit all-zero Twist

    def on_override(self, msg: Bool):
        if msg.data and not self.override:
            self.override = True
            self.publish_stop()  # stop now, not at the next frame
            self.get_logger().warn('Manual override ON: vehicle halted, autonomy ignored')
        elif not msg.data and self.override:
            self.override = False
            self.get_logger().info('Manual override OFF: autonomy resumed')

    def check_watchdog(self):
        age = (self.get_clock().now() - self.last_frame_time).nanoseconds * 1e-9
        if age > self.frame_timeout:
            if not self.watchdog_tripped:
                self.watchdog_tripped = True
                self.get_logger().warn(
                    f'Watchdog: no camera frame for {age:.2f} s, stopping vehicle')
            self.publish_stop()

    # ---------------------------------------------------------------- control
    def compute_command(self, err: float) -> Twist:
        """err: target offset from image centre, normalised to [-1, 1] (+ = right)."""
        cmd = Twist()
        # Deadband with a continuous edge: the error is re-scaled so the command starts
        # from zero at the deadband boundary instead of jumping.
        if abs(err) <= self.deadband:
            steer = 0.0
        else:
            steer = np.sign(err) * (abs(err) - self.deadband) / (1.0 - self.deadband)
        # Image x grows to the right; ROS angular.z is positive counter-clockwise (left).
        # (+ 0.0 turns IEEE negative zero into 0.0, so echo shows "0.0", not "-0.0")
        ang = float(np.clip(-steer * self.max_ang, -self.max_ang, self.max_ang)) + 0.0
        scale = max(self.min_speed_scale, 1.0 - self.turn_slowdown * abs(ang) / self.max_ang)
        cmd.linear.x = float(np.clip(self.max_lin * scale, 0.0, self.max_lin))
        cmd.angular.z = ang
        return cmd

    def process_frame(self):
        if self.stream_ended:
            return
        ret, frame = self.cap.read()
        if not ret:
            # No more frames: stop feeding the watchdog; it brings the vehicle to rest.
            self.stream_ended = True
            self.cap.release()
            self.get_logger().info('Video stream ended')
            return

        self.last_frame_time = self.get_clock().now()
        if self.watchdog_tripped:
            self.watchdog_tripped = False
            self.get_logger().info('Camera frames resumed')

        if self.override:
            self.publish_stop()
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, GREEN_LOW, GREEN_HIGH)
        moments = cv2.moments(mask)

        if moments['m00'] > MIN_TARGET_AREA:
            cx = moments['m10'] / moments['m00']
            err = (cx - w / 2.0) / (w / 2.0)
            self.cmd_pub.publish(self.compute_command(err))
        else:
            # Target lost: do not drive blind (assumption documented in README).
            self.publish_stop()


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()  # leave the vehicle stopped on shutdown
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
