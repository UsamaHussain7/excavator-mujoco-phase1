#!/usr/bin/env python3
import struct, threading, time
import usb.core
import usb.util
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray, Bool

VID, PID = 0x3537, 0x1093
DEADZONE = 0.14

def dz(val: float) -> float:
    return 0.0 if abs(val) < DEADZONE else val

class DirectUSBXboxExcavatorTeleop(Node):
    def __init__(self):
        super().__init__("iso_excavator_joy_teleop")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_pub = self.create_publisher(Float32MultiArray, "/manual_arm_vel", 10)
        self.reset_pub = self.create_publisher(Bool, "/reset_episode", 10)

        self.lx = self.ly = self.rx = self.ry = 0.0
        self.dpad_y = self.dpad_x = 0.0
        self.prev_y = 0
        self.was_moving = False

        dev = usb.core.find(idVendor=VID, idProduct=PID)
        if dev is None:
            self.get_logger().error("USB Xbox controller 3537:1093 not found!")
            return

        for cfg in dev:
            for intf in cfg:
                if dev.is_kernel_driver_active(intf.bInterfaceNumber):
                    try:
                        dev.detach_kernel_driver(intf.bInterfaceNumber)
                    except Exception:
                        pass

        dev.set_configuration()
        cfg = dev.get_active_configuration()
        ep_in = None
        for intf in cfg:
            for ep in intf:
                if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN:
                    ep_in = ep
                    break
            if ep_in is not None:
                break

        self.get_logger().info(f"Connected Xbox 360 Controller on EP 0x{ep_in.bEndpointAddress:02x} (UDPv4 ROS2 active)!")
        threading.Thread(target=self._usb_loop, args=(dev, ep_in), daemon=True).start()
        self.create_timer(0.033, self.publish_cmd)

    def _usb_loop(self, dev, ep_in):
        while rclpy.ok():
            try:
                data = dev.read(ep_in.bEndpointAddress, ep_in.wMaxPacketSize, timeout=100)
                if len(data) >= 14 and data.__getitem__(0) == 0x00 and data.__getitem__(1) == 0x14:
                    btn_lo, btn_hi, _, _, lx, ly, rx, ry = struct.unpack("<BBBBhhhh", bytes(data[2:14]))
                    self.lx = dz(lx / 32768.0)
                    self.ly = dz(ly / 32768.0)
                    self.rx = dz(rx / 32768.0)
                    self.ry = dz(ry / 32768.0)

                    self.dpad_y = (1.0 if (btn_lo & 0x01) else 0.0) - (1.0 if (btn_lo & 0x02) else 0.0)
                    self.dpad_x = (1.0 if (btn_lo & 0x04) else 0.0) - (1.0 if (btn_lo & 0x08) else 0.0)

                    y_btn = 1 if (btn_hi & 0x80) else 0
                    if False and y_btn == 1 and self.prev_y == 0:
                        self.reset_pub.publish(Bool(data=True))
                    self.prev_y = y_btn
            except usb.core.USBTimeoutError:
                continue
            except Exception:
                time.sleep(0.02)

    def publish_cmd(self):
        # BHL (SAE) Pattern: Left Stick = Swing + Boom | Right Stick = Bucket + Arm
        swing_vel  = -self.lx * 0.95
        boom_vel   = self.ly * 0.65
        bucket_vel = self.rx * 0.72
        arm_vel    = -self.ry * 0.58

        track_lin = self.dpad_y * 2.2
        track_yaw = self.dpad_x * 1.8

        moving = any(abs(v) > 1e-4 for v in (swing_vel, boom_vel, arm_vel, bucket_vel, track_lin, track_yaw))
        if moving or self.was_moving:
            tw = Twist()
            tw.linear.x = float(track_lin)
            tw.angular.z = float(track_yaw)
            self.cmd_pub.publish(tw)

            arm_msg = Float32MultiArray()
            arm_msg.data = [float(swing_vel), float(boom_vel), float(arm_vel), float(bucket_vel)]
            self.arm_pub.publish(arm_msg)

        self.was_moving = moving

def main():
    rclpy.init()
    node = DirectUSBXboxExcavatorTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
