"""
ackermann_controller_node.py
----------------------------

Visual-servo controller for the Greenswip Ackermann robot.

Input:
    /target_box  Float32MultiArray
        [detected, error_x, area_ratio]

Output:
    /cmd_vel     Twist

Logic:
- If the box is detected:
    - steer toward the box center
    - keep moving forward
    - stop only when the detected box area covers 60% of the camera image
- If the box is not detected:
    - stop safely

Ackermann note:
- This node never rotates in place.
- Turning is done by moving forward while applying angular velocity.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String


class AckermannController(Node):
    def __init__(self):
        super().__init__('ackermann_controller')

        # Vehicle parameters
        self.declare_parameter('wheel_base', 0.295)
        self.declare_parameter('max_steer', 0.524)

        # Motion tuning
        self.declare_parameter('base_speed', 0.32)
        self.declare_parameter('min_speed', 0.16)
        self.declare_parameter('kp_steer', 0.70)

        # Stop when the detected box covers 60% of the camera frame.
        self.declare_parameter('stop_area_ratio', 0.60)

        # Number of consecutive frames required before stopping.
        # This prevents one noisy frame from stopping the robot too early.
        self.declare_parameter('stop_confirm_frames', 4)

        # Latest detector values
        self.target_seen = False
        self.error_x = 0.0
        self.area_ratio = 0.0
        self.stop_counter = 0

        # ROS interfaces
        self.sub = self.create_subscription(
            Float32MultiArray,
            '/target_box',
            self.target_callback,
            10,
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_pub = self.create_publisher(String, '/ackermann_controller/debug_text', 10)

        self.timer = self.create_timer(0.1, self.control_loop)


    def target_callback(self, msg):
        """
        Read detector output.

        Expected /target_box format:
            msg.data[0] = detected flag
            msg.data[1] = normalized horizontal error
            msg.data[2] = detected box area ratio
        """
        if len(msg.data) < 3:
            self.target_seen = False
            return

        self.target_seen = msg.data[0] > 0.5
        self.error_x = float(msg.data[1])
        self.area_ratio = float(msg.data[2])

    def control_loop(self):
        """Convert target position and target size into Ackermann-style motion."""
        wheel_base = float(self.get_parameter('wheel_base').value)
        max_steer = float(self.get_parameter('max_steer').value)
        base_speed = float(self.get_parameter('base_speed').value)
        min_speed = float(self.get_parameter('min_speed').value)
        kp_steer = float(self.get_parameter('kp_steer').value)
        stop_area_ratio = float(self.get_parameter('stop_area_ratio').value)
        stop_confirm_frames = int(self.get_parameter('stop_confirm_frames').value)

        cmd = Twist()

        # No valid box detected.
        # Stop instead of guessing, because the task is target-based navigation.
        if not self.target_seen:
            self.stop_counter = 0
            self.publish_debug('STOP: box not detected', cmd)
            self.cmd_pub.publish(cmd)
            return

        # Stop only when the actual detected box area is large enough.
        if self.area_ratio >= stop_area_ratio:
            self.stop_counter += 1
        else:
            self.stop_counter = 0

        if self.stop_counter >= stop_confirm_frames:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.publish_debug('STOP: box area reached 60%', cmd)
            self.cmd_pub.publish(cmd)
            return

        # Steering command from visual error.
        # error_x < 0 means box is left, error_x > 0 means box is right.
        steer = -kp_steer * self.error_x
        steer = max(-max_steer, min(max_steer, steer))

        # Slow down during sharper steering, but never reverse or spin in place.
        steering_slowdown = max(0.50, 1.0 - abs(self.error_x))

        # Also slow slightly as the box gets larger.
        # The robot still moves forward until area reaches the stop threshold.
        closeness = min(self.area_ratio / max(stop_area_ratio, 1e-6), 1.0)
        approach_slowdown = max(0.55, 1.0 - 0.35 * closeness)

        speed = base_speed * steering_slowdown * approach_slowdown
        speed = max(min_speed, speed)

        # Convert steering angle into angular velocity approximation.
        # This gives curved forward motion instead of spin-in-place behavior.
        cmd.linear.x = speed
        cmd.angular.z = (speed / wheel_base) * math.tan(steer)

        self.publish_debug('DRIVE: steering toward box', cmd)
        self.cmd_pub.publish(cmd)

    def publish_debug(self, reason, cmd):
        """Publish readable debug information."""
        text = (
            f'{reason} | '
            f'seen={self.target_seen} '
            f'error_x={self.error_x:.2f} '
            f'area={self.area_ratio:.2f} '
            f'stop_counter={self.stop_counter} '
            f'vx={cmd.linear.x:.2f} '
            f'wz={cmd.angular.z:.2f}'
        )

        msg = String()
        msg.data = text
        self.debug_pub.publish(msg)



def main():
    rclpy.init()
    node = AckermannController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
