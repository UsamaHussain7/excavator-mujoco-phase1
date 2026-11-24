#!/usr/bin/env python3
import shutil, subprocess
import tkinter as tk
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32MultiArray

DRIVE_SPEED = 2.5
TURN_SPEED = 1.2
ARM_SPEED = 0.45


class TkPadROS2Node(Node):
    def __init__(self):
        super().__init__("tk_pad_node")
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_pub = self.create_publisher(Float32MultiArray, "/manual_arm_vel", 10)
        self.dig_pub = self.create_publisher(Bool, "/auto_dig_trigger", 10)

        self.drive_dir = 0.0
        self.yaw_cmd = 0.0
        # [Rotation, Boom, Arm, Bucket]
        self.arm_vel = [0.0, 0.0, 0.0, 0.0]

        # Stream active commands at 20 Hz so watchdog stays alive while held
        self.create_timer(0.05, self.publish_cmds)

    def publish_cmds(self):
        if abs(self.drive_dir) > 1e-4 or abs(self.yaw_cmd) > 1e-4:
            t = Twist()
            t.linear.x = float(self.drive_dir * DRIVE_SPEED)
            t.angular.z = float(self.yaw_cmd)
            self.cmd_vel_pub.publish(t)

        if any(abs(v) > 1e-4 for v in self.arm_vel):
            msg = Float32MultiArray()
            msg.data = [float(v) for v in self.arm_vel]
            self.arm_pub.publish(msg)

    def stop_all(self):
        self.drive_dir = 0.0
        self.yaw_cmd = 0.0
        self.arm_vel = [0.0, 0.0, 0.0, 0.0]
        self.cmd_vel_pub.publish(Twist())
        stop_arm = Float32MultiArray()
        stop_arm.data = [0.0, 0.0, 0.0, 0.0]
        self.arm_pub.publish(stop_arm)
        b = Bool()
        b.data = False
        self.dig_pub.publish(b)

    def trigger_auto_dig(self):
        b = Bool()
        b.data = True
        self.dig_pub.publish(b)


def main():
    rclpy.init()
    node = TkPadROS2Node()

    root = tk.Tk()
    root.title("Excavator Side Dock Pad (ROS 2 Jazzy)")
    root.configure(bg="#1e1e24")

    # Dock cleanly on the right edge of the screen
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    pad_w, pad_h = min(560, int(sw * 0.34)), min(480, int(sh * 0.60))
    root.geometry(f"{pad_w}x{pad_h}+{sw - pad_w - 16}+60")

    def tile_mujoco():
        if shutil.which("wmctrl"): subprocess.run(
            ["wmctrl", "-r", "MuJoCo", "-e", f"0,0,40,{sw - pad_w - 32},{sh - 80}"],
            stderr=subprocess.DEVNULL,
        )

    root.after(800, tile_mujoco)

    key_map = {}

    def make_btn(parent, icon, label, key_hint, r, c, on_press, on_release, bg="#2b2d38", active="#e09f1f"):
        btn = tk.Button(
            parent, text=f"{icon}\n{label}\n[{key_hint}]",
            font=("Sans", 10, "bold"), fg="#fff", bg=bg,
            activebackground=active, activeforeground="#000",
            relief="raised", bd=3, width=9, height=3
        )
        btn.grid(row=r, column=c, padx=4, pady=4, sticky="nsew")
        btn.bind("<ButtonPress-1>", lambda e: on_press())
        btn.bind("<ButtonRelease-1>", lambda e: on_release())
        key_map[key_hint.lower()] = (btn, on_press, on_release, bg, active)

    main_f = tk.Frame(root, bg="#1e1e24", padx=10, pady=10)
    main_f.pack(fill="both", expand=True)

    drv_f = tk.LabelFrame(main_f, text=" TRACKS ", font=("Sans", 9, "bold"), fg="#f5b041", bg="#1e1e24")
    drv_f.grid(row=0, column=0, padx=6, pady=4, sticky="ns")
    make_btn(drv_f, "▲", "Forward", "W", 0, 1, lambda: setattr(node, "drive_dir", 1.0), lambda: setattr(node, "drive_dir", 0.0))
    make_btn(drv_f, "◄", "Left", "A", 1, 0, lambda: setattr(node, "yaw_cmd", TURN_SPEED), lambda: setattr(node, "yaw_cmd", 0.0))
    make_btn(drv_f, "■", "LOCK", "X", 1, 1, node.stop_all, node.stop_all, bg="#b02a2a", active="#ff4d4d")
    make_btn(drv_f, "►", "Right", "D", 1, 2, lambda: setattr(node, "yaw_cmd", -TURN_SPEED), lambda: setattr(node, "yaw_cmd", 0.0))
    make_btn(drv_f, "▼", "Reverse", "S", 2, 1, lambda: setattr(node, "drive_dir", -1.0), lambda: setattr(node, "drive_dir", 0.0))

    arm_f = tk.LabelFrame(main_f, text=" HYDRAULICS ", font=("Sans", 9, "bold"), fg="#5dade2", bg="#1e1e24")
    arm_f.grid(row=0, column=1, padx=6, pady=4, sticky="ns")
    def set_j(idx, val): node.arm_vel[idx] = val
    make_btn(arm_f, "▲", "Boom Up", "I", 0, 0, lambda: set_j(1, ARM_SPEED), lambda: set_j(1, 0.0))
    make_btn(arm_f, "▼", "Boom Dn", "K", 0, 1, lambda: set_j(1, -ARM_SPEED), lambda: set_j(1, 0.0))
    make_btn(arm_f, "↺", "Cab L", "J", 0, 2, lambda: set_j(0, ARM_SPEED), lambda: set_j(0, 0.0))
    make_btn(arm_f, "↻", "Cab R", "L", 0, 3, lambda: set_j(0, -ARM_SPEED), lambda: set_j(0, 0.0))
    make_btn(arm_f, "↗", "Arm Out", "U", 1, 0, lambda: set_j(2, ARM_SPEED), lambda: set_j(2, 0.0))
    make_btn(arm_f, "↙", "Arm In", "O", 1, 1, lambda: set_j(2, -ARM_SPEED), lambda: set_j(2, 0.0))
    make_btn(arm_f, "✊", "Curl", "N", 1, 2, lambda: set_j(3, ARM_SPEED), lambda: set_j(3, 0.0))
    make_btn(arm_f, "🖐", "Open", "M", 1, 3, lambda: set_j(3, -ARM_SPEED), lambda: set_j(3, 0.0))

    auto_btn = tk.Button(
        main_f, text="⚡ AUTO DIG CYCLE (GREEN BEACON)", font=("Sans", 10, "bold"),
        bg="#1e8449", fg="#fff", activebackground="#2ecc71", height=2,
        command=node.trigger_auto_dig
    )
    auto_btn.grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=8)

    pressed = set()
    root.bind("<KeyPress>", lambda e: (pressed.add(e.keysym.lower()), key_map[e.keysym.lower()][1]()) if e.keysym.lower() in key_map and e.keysym.lower() not in pressed else None)
    root.bind("<KeyRelease>", lambda e: (pressed.discard(e.keysym.lower()), key_map[e.keysym.lower()][2]()) if e.keysym.lower() in key_map else None)

    def spin_ros():
        rclpy.spin_once(node, timeout_sec=0.0)
        root.after(20, spin_ros)

    root.after(20, spin_ros)
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
