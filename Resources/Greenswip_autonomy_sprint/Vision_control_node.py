#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')

        # Declared parameters (preserve starter defaults + add tunable control params)
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('deadband', 0.05)          # 5% normalized center deadband
        self.declare_parameter('kp_angular', 1.2)         # Proportional steering gain
        self.declare_parameter('watchdog_timeout', 0.5)   # 0.5-second safety watchdog

        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.kp_angular = float(self.get_parameter('kp_angular').value)
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.override_sub = self.create_subscription(
            Bool, '/manual_override', self.override_callback, 10
        )

        # Safety states
        self.manual_override = False
        self.watchdog_triggered = False
        self.last_frame_time = self.get_clock().now()

        # Video capture
        video_path = self.get_parameter('video_path').value
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Failed to open video file: {video_path}')

        # Timers: 30 Hz vision loop + 10 Hz safety watchdog
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)
        self.watchdog_timer = self.create_timer(0.02, self.check_watchdog)

        self.get_logger().info('VisionControlNode started. Listening on /manual_override.')

    def publish_stop(self):
        """Explicitly publish a zero-velocity Twist message."""
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0
        stop_cmd.angular.z = 0.0
        self.cmd_pub.publish(stop_cmd)

    def override_callback(self, msg: Bool):
        self.manual_override = msg.data
        if self.manual_override:
            self.get_logger().warn('MANUAL OVERRIDE ACTIVE: Halting vehicle (0.0, 0.0).')
            self.publish_stop()
        else:
            self.get_logger().info('Manual override released. Resuming autonomous tracking.')

    def check_watchdog(self):
        if self.manual_override:
            self.last_frame_time = self.get_clock().now()
            return
        elapsed = (self.get_clock().now() - self.last_frame_time).nanoseconds / 1e9
        if elapsed >= self.watchdog_timeout:
            if not self.watchdog_triggered:
                self.get_logger().warn(
                    f'WATCHDOG TRIGGERED: No camera frames for {elapsed:.2f}s. Stopping vehicle.'
                )
                self.watchdog_triggered = True
            self.publish_stop()

    def process_frame(self):
        # If manual override is active, enforce stop and ignore autonomous logic
        if self.manual_override:
            self.publish_stop()
            return

        ret, frame = self.cap.read()
        if not ret:
            # Do not update last_frame_time so the 0.5s watchdog triggers cleanly
            return

        # Fresh frame received: reset watchdog timestamp
        self.last_frame_time = self.get_clock().now()
        self.watchdog_triggered = False

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))

        moments = cv2.moments(mask)
        cmd = Twist()

        if moments['m00'] > 500:
            cx = int(moments['m10'] / moments['m00'])
            error_px = cx - (w // 2)
            norm_error = error_px / (w / 2.0)  # Range: [-1.0, 1.0]

            # 1. Center deadband to prevent steering jitter
            if abs(norm_error) < self.deadband:
                angular_z = 0.0
            else:
                angular_z = -self.kp_angular * norm_error

            # 2. Clamp angular velocity to declared limit
            angular_z = float(np.clip(angular_z, -self.max_angular_vel, self.max_angular_vel))

            # 3. Reduce forward speed during sharp turns
            turn_ratio = abs(angular_z) / self.max_angular_vel
            linear_x = self.max_linear_vel * (1.0 - 0.7 * turn_ratio)
            linear_x = float(np.clip(linear_x, 0.0, self.max_linear_vel))

            cmd.linear.x = linear_x
            cmd.angular.z = angular_z
        else:
            # Target lost in frame -> safe stop
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()