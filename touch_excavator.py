import os
import time
import math
import threading
import tkinter as tk
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("model/excavator/excavator_flat.xml")
data = mujoco.MjData(model)

act_ids = {model.actuator(i).name: i for i in range(model.nu)}
yaw_id = int(model.joint("drive_yaw").qposadr)

# Map each hydraulic actuator to its joint qpos index and joint limits
arm_joints = {
    "Rotation": model.joint("chassis"),
    "Boom":     model.joint("chassis piston rod"),
    "Arm":      model.joint("boom piston rod"),
    "Bucket":   model.joint("arm piston rod"),
}
qpos_ids = {name: int(j.qposadr) for name, j in arm_joints.items()}
joint_limits = {}
for name, j in arm_joints.items():
    if j.limited:
        joint_limits[name] = (float(j.range[0]), float(j.range[1]))
    else:
        joint_limits[name] = (-100.0, 100.0)

# Step once to initialize joint positions, then lock target_pos to starting pose
mujoco.mj_step(model, data)
target_pos = {name: float(data.qpos[qpos_ids[name]]) for name in arm_joints}
vel_cmd = {name: 0.0 for name in arm_joints}
beacon_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "safety_beacon_led")
def set_safety_beacon(is_autonomous: bool):
    if beacon_geom_id != -1:
        model.geom_rgba[beacon_geom_id] = [0.0, 1.0, 0.3, 1.0] if is_autonomous else [1.0, 0.65, 0.0, 1.0]
set_safety_beacon(False)
TRACK_WIDTH = 1.15
def apply_differential_tracks(v_left: float, v_right: float, yaw: float):
    v_lin = 0.5 * (v_left + v_right)
    w_yaw = (v_right - v_left) / TRACK_WIDTH
    data.ctrl[act_ids["DriveX"]] = v_lin * math.cos(yaw)
    data.ctrl[act_ids["DriveY"]] = v_lin * math.sin(yaw)
    data.ctrl[act_ids["DriveYaw"]] = w_yaw
drive_yaw_cmd = 0.0
drive_dir = 0
running = True

DRIVE_SPEED = 2.5
TURN_SPEED = 1.2
ARM_SPEED = 0.45   # Smooth hydraulic travel rate
HOLD_KP = 18.0     # Stiffness gain that locks the arm against gravity

def sim_loop():
    global running
    dt = model.opt.timestep
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running() and running:
            step_start = time.time()

            # 1. Base drive velocity
            yaw = float(data.qpos[yaw_id])
            v_l = (drive_dir * DRIVE_SPEED) - (0.5 * TRACK_WIDTH * drive_yaw_cmd)
            v_r = (drive_dir * DRIVE_SPEED) + (0.5 * TRACK_WIDTH * drive_yaw_cmd)
            apply_differential_tracks(v_l, v_r, yaw)

            # 2. Hydraulic Position-Hold Servo Loop
            for name in arm_joints:
                curr = float(data.qpos[qpos_ids[name]])
                if abs(vel_cmd[name]) > 1e-5:
                    # Advance target position while button/key is held
                    lo, hi = joint_limits[name]
                    target_pos[name] = max(lo, min(hi, target_pos[name] + vel_cmd[name] * dt))
                # Closed-loop P-controller holds target_pos rigidly against gravity
                err = target_pos[name] - curr
                data.ctrl[act_ids[name]] = HOLD_KP * err

            mujoco.mj_step(model, data)
            viewer.sync()

            elapsed = time.time() - step_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    running = False
    os._exit(0)

threading.Thread(target=sim_loop, daemon=True).start()

root = tk.Tk()
root.title("Excavator Touch & Key Pad (Position-Hold Active)")
root.configure(bg="#1e1e24")
root.attributes("-topmost", True)

def set_drive(direction):
    global drive_dir
    drive_dir = direction

def set_yaw(val):
    global drive_yaw_cmd
    beacon_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "safety_beacon_led")
    def set_safety_beacon(is_autonomous: bool):
        if beacon_geom_id != -1:
            model.geom_rgba[beacon_geom_id] = [0.0, 1.0, 0.3, 1.0] if is_autonomous else [1.0, 0.65, 0.0, 1.0]
    set_safety_beacon(False)
    TRACK_WIDTH = 1.15
    def apply_differential_tracks(v_left: float, v_right: float, yaw: float):
        v_lin = 0.5 * (v_left + v_right)
        w_yaw = (v_right - v_left) / TRACK_WIDTH
        data.ctrl[act_ids["DriveX"]] = v_lin * math.cos(yaw)
        data.ctrl[act_ids["DriveY"]] = v_lin * math.sin(yaw)
        data.ctrl[act_ids["DriveYaw"]] = w_yaw
    drive_yaw_cmd = val

def set_arm(name, value):
    # Snap target to current position when starting a move so response is instant
    if value != 0.0:
        target_pos[name] = float(data.qpos[qpos_ids[name]])
    vel_cmd[name] = value

def stop_all():
    global drive_dir, drive_yaw_cmd
    drive_dir = 0
    beacon_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "safety_beacon_led")
    def set_safety_beacon(is_autonomous: bool):
        if beacon_geom_id != -1:
            model.geom_rgba[beacon_geom_id] = [0.0, 1.0, 0.3, 1.0] if is_autonomous else [1.0, 0.65, 0.0, 1.0]
    set_safety_beacon(False)
    TRACK_WIDTH = 1.15
    def apply_differential_tracks(v_left: float, v_right: float, yaw: float):
        v_lin = 0.5 * (v_left + v_right)
        w_yaw = (v_right - v_left) / TRACK_WIDTH
        data.ctrl[act_ids["DriveX"]] = v_lin * math.cos(yaw)
        data.ctrl[act_ids["DriveY"]] = v_lin * math.sin(yaw)
        data.ctrl[act_ids["DriveYaw"]] = w_yaw
    drive_yaw_cmd = 0.0
    for name in arm_joints:
        vel_cmd[name] = 0.0
        target_pos[name] = float(data.qpos[qpos_ids[name]])

def on_close():
    global running
    running = False
    os._exit(0)

root.protocol("WM_DELETE_WINDOW", on_close)

key_map = {}

def make_touch_btn(parent, icon, label, key_hint, row, col, on_press, on_release, bg="#2b2d38", active="#e09f1f"):
    btn = tk.Button(
        parent,
        text=f"{icon}\n{label}\n[{key_hint}]",
        font=("Sans", 11, "bold"),
        fg="#ffffff",
        bg=bg,
        activebackground=active,
        activeforeground="#000000",
        relief="raised",
        bd=3,
        width=10,
        height=3
    )
    btn.grid(row=row, column=col, padx=5, pady=5, sticky="nsew")
    btn.bind("<ButtonPress-1>", lambda e: on_press())
    btn.bind("<ButtonRelease-1>", lambda e: on_release())
    key_map[key_hint.lower()] = (btn, on_press, on_release, bg, active)
    return btn

main_frame = tk.Frame(root, bg="#1e1e24", padx=12, pady=12)
main_frame.pack(fill="both", expand=True)

drive_frame = tk.LabelFrame(
    main_frame, text=" TRACKS (DRIVE) ", font=("Sans", 10, "bold"),
    fg="#f5b041", bg="#1e1e24", padx=8, pady=8
)
drive_frame.grid(row=0, column=0, padx=8, pady=4, sticky="ns")

make_touch_btn(drive_frame, "▲", "Forward", "W", 0, 1, lambda: set_drive(1), lambda: set_drive(0))
make_touch_btn(drive_frame, "◄", "Turn Left", "A", 1, 0, lambda: set_yaw(TURN_SPEED), lambda: set_yaw(0.0))
make_touch_btn(drive_frame, "■", "LOCK ALL", "X", 1, 1, stop_all, stop_all, bg="#b02a2a", active="#ff4d4d")
make_touch_btn(drive_frame, "►", "Turn Right", "D", 1, 2, lambda: set_yaw(-TURN_SPEED), lambda: set_yaw(0.0))
make_touch_btn(drive_frame, "▼", "Reverse", "S", 2, 1, lambda: set_drive(-1), lambda: set_drive(0))

arm_frame = tk.LabelFrame(
    main_frame, text=" HYDRAULIC ARM & BUCKET (AUTO-HOLD) ", font=("Sans", 10, "bold"),
    fg="#5dade2", bg="#1e1e24", padx=8, pady=8
)
arm_frame.grid(row=0, column=1, padx=8, pady=4, sticky="ns")

make_touch_btn(arm_frame, "▲", "Boom Up", "I", 0, 0, lambda: set_arm("Boom", ARM_SPEED), lambda: set_arm("Boom", 0.0))
make_touch_btn(arm_frame, "▼", "Boom Down", "K", 0, 1, lambda: set_arm("Boom", -ARM_SPEED), lambda: set_arm("Boom", 0.0))
make_touch_btn(arm_frame, "↺", "Cab Left", "J", 0, 2, lambda: set_arm("Rotation", ARM_SPEED), lambda: set_arm("Rotation", 0.0))
make_touch_btn(arm_frame, "↻", "Cab Right", "L", 0, 3, lambda: set_arm("Rotation", -ARM_SPEED), lambda: set_arm("Rotation", 0.0))

make_touch_btn(arm_frame, "↗", "Arm Out", "U", 1, 0, lambda: set_arm("Arm", ARM_SPEED), lambda: set_arm("Arm", 0.0))
make_touch_btn(arm_frame, "↙", "Arm In", "O", 1, 1, lambda: set_arm("Arm", -ARM_SPEED), lambda: set_arm("Arm", 0.0))
make_touch_btn(arm_frame, "✊", "Bucket Curl", "N", 1, 2, lambda: set_arm("Bucket", ARM_SPEED), lambda: set_arm("Bucket", 0.0))
make_touch_btn(arm_frame, "🖐", "Bucket Open", "M", 1, 3, lambda: set_arm("Bucket", -ARM_SPEED), lambda: set_arm("Bucket", 0.0))

pressed_keys = set()

def on_key_press(event):
    k = event.keysym.lower()
    if k in key_map and k not in pressed_keys:
        pressed_keys.add(k)
        btn, action_press, _, _, active = key_map[k]
        btn.configure(bg=active, fg="#000000")
        action_press()

def on_key_release(event):
    k = event.keysym.lower()
    if k in key_map:
        pressed_keys.discard(k)
        btn, _, action_release, bg, _ = key_map[k]
        btn.configure(bg=bg, fg="#ffffff")
        action_release()

root.bind("<KeyPress>", on_key_press)
root.bind("<KeyRelease>", on_key_release)
root.focus_force()

root.mainloop()
