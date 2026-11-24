#!/usr/bin/env python3
import os, time, math, signal, subprocess, threading
from datetime import datetime
import numpy as np
from PIL import Image as PILImage, ImageTk
import tkinter as tk
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import PoseStamped, PoseArray, Twist
from std_msgs.msg import String, Bool, Float32MultiArray

TOPICS = [
    "/joint_states", "/joint_targets", "/bucket_pose", "/boulder_poses",
    "/autonomy_state", "/cmd_vel", "/manual_arm_vel", "/bucket_target",
    "/camera/cab/image_raw", "/camera/boom/image_raw", "/camera/site/image_raw",
]


class OperatorStudioNode(Node):
    def __init__(self):
        super().__init__("operator_studio")
        self.frames = {"cab": None, "boom": None, "site": None}
        self.autonomy_state, self.lighting = "MANUAL_READY", "day"
        self.recording, self.rec_proc, self.rec_start_dt, self.temp_bag_dir = False, None, None, ""
        self.idle_sec, self.last_telemetry_t = 0.0, None
        self.in_frame_count, self.total_frame_checks = 0, 0
        self.hopper_delivered, self.last_saved_label = False, "None yet"
        self.active_drive, self.active_arm = [0.0, 0.0], [0.0, 0.0, 0.0, 0.0]

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_pub = self.create_publisher(Float32MultiArray, "/manual_arm_vel", 10)
        self.dig_pub = self.create_publisher(Bool, "/auto_dig_trigger", 10)
        self.reset_pub = self.create_publisher(Bool, "/reset_episode", 10)
        self.light_pub = self.create_publisher(String, "/set_lighting", 10)

        self.create_subscription(Image, "/camera/cab/image_raw", lambda m: self.on_img("cab", m), 2)
        self.create_subscription(Image, "/camera/boom/image_raw", lambda m: self.on_img("boom", m), 2)
        self.create_subscription(Image, "/camera/site/image_raw", lambda m: self.on_img("site", m), 2)
        self.create_subscription(String, "/autonomy_state", self.on_state, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(PoseStamped, "/bucket_pose", self.on_bucket, 10)
        self.create_subscription(PoseArray, "/boulder_poses", self.on_boulders, 10)
        self.create_timer(0.05, self.publish_manual_loop)

    def publish_manual_loop(self):
        if any(abs(x) > 1e-4 for x in self.active_drive):
            tw = Twist()
            tw.linear.x, tw.angular.z = self.active_drive[0], self.active_drive[1]
            self.cmd_pub.publish(tw)
        if any(abs(x) > 1e-4 for x in self.active_arm):
            self.arm_pub.publish(Float32MultiArray(data=list(self.active_arm)))

    def stop_all_motion(self):
        self.active_drive, self.active_arm = [0.0, 0.0], [0.0, 0.0, 0.0, 0.0]
        self.cmd_pub.publish(Twist())
        self.arm_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, 0.0]))

    def on_img(self, key, msg):
        self.frames[key] = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))

    def on_state(self, msg):
        self.autonomy_state = msg.data

    def on_joints(self, msg):
        now = time.monotonic()
        if self.recording and self.last_telemetry_t is not None and msg.velocity:
            if max(abs(v) for v in msg.velocity[:6]) < 0.015:
                self.idle_sec += (now - self.last_telemetry_t)
        self.last_telemetry_t = now

    def on_bucket(self, msg):
        x, y, z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        if self.recording:
            self.total_frame_checks += 1
            if -1.5 <= x <= 5.5 and -3.0 <= y <= 5.0 and -0.2 <= z <= 3.5:
                self.in_frame_count += 1

    def on_boulders(self, msg):
        for p in msg.poses:
            if math.hypot(p.position.x - 0.50, p.position.y - 3.80) < 0.85 and p.position.z > 0.05:
                self.hopper_delivered = True

    def toggle_lighting(self):
        self.lighting = "night" if self.lighting == "day" else "day"
        self.light_pub.publish(String(data=self.lighting))

    def start_recording(self):
        if self.recording:
            return
        os.makedirs("dataset_mcap", exist_ok=True)
        self.idle_sec, self.in_frame_count, self.total_frame_checks, self.hopper_delivered = 0.0, 0, 0, False
        self.rec_start_dt = datetime.now()
        self.temp_bag_dir = f"dataset_mcap/.tmp_{self.rec_start_dt.strftime('%Y%m%d_%H%M%S')}"
        self.rec_proc = subprocess.Popen(
            ["ros2", "bag", "record", "-s", "mcap", "-o", self.temp_bag_dir] + TOPICS,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.recording = True

    def stop_and_grade(self):
        if not self.recording:
            return
        self.recording = False
        end_dt = datetime.now()
        if self.rec_proc:
            self.rec_proc.send_signal(signal.SIGINT)
            try:
                self.rec_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.rec_proc.kill()
            self.rec_proc = None
        fr = self.in_frame_count / max(1, self.total_frame_checks)
        grade = "A" if (self.idle_sec <= 3.0 and fr >= 0.98 and self.hopper_delivered) else "B"
        clip = (f"EXC01-{self.rec_start_dt.strftime('%Y%m%d')}-{self.rec_start_dt.strftime('%H%M%S')}-"
                f"{end_dt.strftime('%H%M%S')}-{self.lighting}-{grade}")
        if os.path.exists(self.temp_bag_dir):
            os.rename(self.temp_bag_dir, os.path.join("dataset_mcap", clip))
        self.last_saved_label = (f"{clip} (pause={self.idle_sec:.1f}s, frame={fr*100:.0f}%, "
                                 f"dump={'YES' if self.hopper_delivered else 'NO'})")


class StudioGUI:
    def __init__(self, node):
        self.node, self.photo_refs = node, {}
        self.root = tk.Tk()
        self.root.title("Excavator Operator & Research Studio - Monitor 2")
        self.root.configure(bg="#F4F6F9")

        cam_frame = tk.Frame(self.root, bg="#F4F6F9")
        cam_frame.pack(padx=6, pady=4)
        self.cam_labels = {}
        for idx, (k, t) in enumerate([("cab", "CAB CAM"), ("boom", "BOOM CAM"), ("site", "SITE CAM")]):
            box = tk.LabelFrame(cam_frame, text=t, bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
            box.grid(row=0, column=idx, padx=4)
            lbl = tk.Label(box, text="waiting for camera...", bg="#E5E7EB", width=55, height=20)
            lbl.pack(padx=2, pady=2)
            self.cam_labels[k] = lbl

        hud = tk.Frame(self.root, bg="#FFFFFF", bd=1, relief="solid")
        hud.pack(fill="x", padx=10, pady=3)
        self.hud_lbl = tk.Label(hud, text="State: MANUAL_READY", bg="#FFFFFF", fg="#111827", font=("Sans", 10, "bold"))
        self.hud_lbl.pack(pady=2)
        self.saved_lbl = tk.Label(hud, text="Last Saved: None yet", bg="#FFFFFF", fg="#2563EB", font=("Sans", 9))
        self.saved_lbl.pack(pady=1)

        pads = tk.Frame(self.root, bg="#F4F6F9")
        pads.pack(pady=4)

        b1 = tk.LabelFrame(pads, text="TRACKS (W/A/S/D)", bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
        b1.grid(row=0, column=0, padx=6)
        self.hold_btn(b1, "FWD (W)", 0, 1, drv=[2.2, 0.0])
        self.hold_btn(b1, "LEFT (A)", 1, 0, drv=[0.0, 1.8])
        self.hold_btn(b1, "REV (S)", 1, 1, drv=[-2.2, 0.0])
        self.hold_btn(b1, "RIGHT (D)", 1, 2, drv=[0.0, -1.8])

        b2 = tk.LabelFrame(pads, text="SWING & BOOM (I/K/J/L)", bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
        b2.grid(row=0, column=1, padx=6)
        self.hold_btn(b2, "BOOM UP (I)", 0, 1, arm=[0.0, 0.65, 0.0, 0.0])
        self.hold_btn(b2, "SWING L (J)", 1, 0, arm=[1.35, 0.0, 0.0, 0.0])
        self.hold_btn(b2, "BOOM DN (K)", 1, 1, arm=[0.0, -0.65, 0.0, 0.0])
        self.hold_btn(b2, "SWING R (L)", 1, 2, arm=[-1.35, 0.0, 0.0, 0.0])

        b3 = tk.LabelFrame(pads, text="STICK & BUCKET (U/O/N/M)", bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
        b3.grid(row=0, column=2, padx=6)
        self.hold_btn(b3, "ARM OUT (U)", 0, 0, arm=[0.0, 0.0, -0.80, 0.0])
        self.hold_btn(b3, "CURL IN (N)", 0, 1, arm=[0.0, 0.0, 0.0, 0.95])
        self.hold_btn(b3, "ARM IN (O)", 1, 0, arm=[0.0, 0.0, 0.80, 0.0])
        self.hold_btn(b3, "DUMP (M)", 1, 1, arm=[0.0, 0.0, 0.0, -0.95])

        ctrl = tk.Frame(self.root, bg="#F4F6F9")
        ctrl.pack(pady=6)
        tk.Button(ctrl, text="AUTO DIG", bg="#16A34A", fg="white", font=("Sans", 9, "bold"), width=14,
                  command=lambda: self.node.dig_pub.publish(Bool(data=True))).grid(row=0, column=0, padx=4)
        tk.Button(ctrl, text="E-STOP", bg="#DC2626", fg="white", font=("Sans", 9, "bold"), width=14,
                  command=self.on_estop).grid(row=0, column=1, padx=4)
        tk.Button(ctrl, text="RESET", bg="#2563EB", fg="white", font=("Sans", 9, "bold"), width=14,
                  command=lambda: self.node.reset_pub.publish(Bool(data=True))).grid(row=0, column=2, padx=4)
        self.light_btn = tk.Button(ctrl, text="LIGHT: DAY", bg="#F59E0B", fg="#111827", font=("Sans", 9, "bold"),
                                   width=14, command=self.on_light)
        self.light_btn.grid(row=0, column=3, padx=4)
        self.rec_btn = tk.Button(ctrl, text="REC EPISODE", bg="#111827", fg="white", font=("Sans", 9, "bold"),
                                 width=16, command=self.on_rec)
        self.rec_btn.grid(row=0, column=4, padx=4)

        self.bind_keys()
        self.refresh()

    def hold_btn(self, parent, txt, r, c, drv=None, arm=None):
        b = tk.Button(parent, text=txt, bg="#E5E7EB", fg="#111827", activebackground="#93C5FD",
                      font=("Sans", 8, "bold"), width=11, height=2)
        b.grid(row=r, column=c, padx=2, pady=2)

        def press(_):
            if drv:
                self.node.active_drive = list(drv)
            else:
                self.node.active_arm = list(arm)

        b.bind("<ButtonPress-1>", press)
        b.bind("<ButtonRelease-1>", lambda _: self.node.stop_all_motion())

    def bind_keys(self):
        km = {
            "w": ("d", [2.2, 0.0]), "s": ("d", [-2.2, 0.0]),
            "a": ("d", [0.0, 1.8]), "d": ("d", [0.0, -1.8]),
            "i": ("a", [0.0, 0.65, 0.0, 0.0]), "k": ("a", [0.0, -0.65, 0.0, 0.0]),
            "j": ("a", [1.35, 0.0, 0.0, 0.0]), "l": ("a", [-1.35, 0.0, 0.0, 0.0]),
            "u": ("a", [0.0, 0.0, -0.80, 0.0]), "o": ("a", [0.0, 0.0, 0.80, 0.0]),
            "n": ("a", [0.0, 0.0, 0.0, 0.95]), "m": ("a", [0.0, 0.0, 0.0, -0.95]),
        }

        def key_press(e):
            k = e.keysym.lower()
            if k in km:
                kind, vec = km[k]
                if kind == "d":
                    self.node.active_drive = list(vec)
                else:
                    self.node.active_arm = list(vec)

        def key_release(e):
            if e.keysym.lower() in km:
                self.node.stop_all_motion()

        self.root.bind("<KeyPress>", key_press)
        self.root.bind("<KeyRelease>", key_release)

    def on_estop(self):
        self.node.stop_all_motion()
        self.node.dig_pub.publish(Bool(data=False))

    def on_light(self):
        self.node.toggle_lighting()
        d = self.node.lighting == "day"
        self.light_btn.config(text="LIGHT: DAY" if d else "LIGHT: NIGHT",
                              bg="#F59E0B" if d else "#374151", fg="#111827" if d else "white")

    def on_rec(self):
        if not self.node.recording:
            self.node.start_recording()
            self.rec_btn.config(text="STOP & GRADE", bg="#DC2626")
        else:
            self.node.stop_and_grade()
            self.rec_btn.config(text="REC EPISODE", bg="#111827")

    def refresh(self):
        for k in ("cab", "boom", "site"):
            arr = self.node.frames[k]
            if arr is not None:
                im = ImageTk.PhotoImage(PILImage.fromarray(arr).resize((440, 330), PILImage.Resampling.BILINEAR))
                self.photo_refs[k] = im
                self.cam_labels[k].config(image=im, text="", width=440, height=330)
        fr = (self.node.in_frame_count / max(1, self.node.total_frame_checks)) * 100.0
        self.hud_lbl.config(text=(f"[{'REC' if self.node.recording else 'READY'}] {self.node.autonomy_state} | "
                                  f"Light: {self.node.lighting.upper()} | Pause: {self.node.idle_sec:.1f}s/3.0s | "
                                  f"In-Frame: {fr:.0f}% | Hopper: {'YES' if self.node.hopper_delivered else 'NO'}"))
        self.saved_lbl.config(text=f"Last Saved: {self.node.last_saved_label}")
        self.root.after(66, self.refresh)


def main():
    rclpy.init()
    node = OperatorStudioNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    gui = StudioGUI(node)
    try:
        gui.root.mainloop()
    finally:
        if node.recording:
            node.stop_and_grade()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
