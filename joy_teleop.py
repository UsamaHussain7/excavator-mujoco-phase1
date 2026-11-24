#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray, Bool

DEADZONE = 0.12

def dz(val: float) -> float:
    return 0.0 if abs(val) < DEADZONE else val

class ISOExcavatorJoyTeleop(Node):
    def __init__(self):
        super().__init__("iso_excavator_joy_teleop")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_pub = self.create_publisher(Float32MultiArray, "/manual_arm_vel", 10)
        self.reset_pub = self.create_publisher(Bool, "/reset_episode", 10)
        self.prev_buttons = []
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.get_logger().info("ISO Excavator Joy Teleop ready (L-Stick: Swing/Arm | R-Stick: Bucket/Boom | D-Pad: Tracks)")

    def on_joy(self, msg: Joy):
        ax = list(msg.axes) + [0.0] * 8
        btn = list(msg.buttons) + [0] * 12

        # ISO Excavator Pattern: [Rotation, Boom, Arm, Bucket]
        swing_vel = dz(ax[0]) * 1.35
        arm_vel = dz(ax[1]) * 0.80
        bucket_vel = dz(ax[3]) * 0.95
        boom_vel = dz(ax[4]) * 0.65

        # D-Pad (axes 6 & 7) for Track Drive
        track_lin = dz(ax[7]) * 2.2
        track_yaw = dz(ax[6]) * 1.8

        tw = Twist()
        tw.linear.x = float(track_lin)
        tw.angular.z = float(track_yaw)
        self.cmd_pub.publish(tw)

        arm_msg = Float32MultiArray()
        arm_msg.data = [float(swing_vel), float(boom_vel), float(arm_vel), float(bucket_vel)]
        self.arm_pub.publish(arm_msg)

        # Button 3 (Y/Triangle) resets boulders on rising edge
        if len(self.prev_buttons) > 3 and btn[3] == 1 and self.prev_buttons[3] == 0:
            self.reset_pub.publish(Bool(data=True))
        self.prev_buttons = btn

def main():
    rclpy.init()
    node = ISOExcavatorJoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
