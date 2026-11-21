import os
import time
import math
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("model/excavator/excavator_flat.xml")
data = mujoco.MjData(model)

act_ids = {model.actuator(i).name: i for i in range(model.nu)}
ctrl = {name: 0.0 for name in act_ids}
last_press = {name: 0.0 for name in act_ids}

DRIVE_SPEED = 2.5
TURN_SPEED = 1.2
ARM_SPEED = 0.8
HOLD_TIMEOUT = 0.55

yaw_id = int(model.joint("drive_yaw").qposadr[0])
drive_dir = 0
last_drive_time = 0.0
running = True

def key_callback(keycode):
    global drive_dir, last_drive_time, running
    now = time.time()
    key = chr(keycode).upper() if 32 <= keycode <= 126 else ""

    if key == "Q":
        running = False
    elif key == "W":
        drive_dir = 1
        last_drive_time = now
    elif key == "S":
        drive_dir = -1
        last_drive_time = now
    elif key == "A":
        ctrl["DriveYaw"] = TURN_SPEED
        last_press["DriveYaw"] = now
    elif key == "D":
        ctrl["DriveYaw"] = -TURN_SPEED
        last_press["DriveYaw"] = now
    elif key == "I":
        ctrl["Boom"] = ARM_SPEED
        last_press["Boom"] = now
    elif key == "K":
        ctrl["Boom"] = -ARM_SPEED
        last_press["Boom"] = now
    elif key == "J":
        ctrl["Rotation"] = ARM_SPEED
        last_press["Rotation"] = now
    elif key == "L":
        ctrl["Rotation"] = -ARM_SPEED
        last_press["Rotation"] = now
    elif key == "U":
        ctrl["Arm"] = ARM_SPEED
        last_press["Arm"] = now
    elif key == "O":
        ctrl["Arm"] = -ARM_SPEED
        last_press["Arm"] = now
    elif key == "N":
        ctrl["Bucket"] = ARM_SPEED
        last_press["Bucket"] = now
    elif key == "M":
        ctrl["Bucket"] = -ARM_SPEED
        last_press["Bucket"] = now

print("Controls: W/S = Drive | A/D = Turn | I/K = Boom | J/L = Swing | U/O = Arm | N/M = Bucket | Q = Quit")

with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
    while viewer.is_running() and running:
        step_start = time.time()

        if step_start - last_drive_time > HOLD_TIMEOUT:
            drive_dir = 0

        yaw = float(data.qpos[yaw_id])
        ctrl["DriveX"] = drive_dir * DRIVE_SPEED * math.cos(yaw)
        ctrl["DriveY"] = drive_dir * DRIVE_SPEED * math.sin(yaw)

        for name in ["DriveYaw", "Rotation", "Boom", "Arm", "Bucket"]:
            if step_start - last_press[name] > HOLD_TIMEOUT:
                ctrl[name] = 0.0

        for name, val in ctrl.items():
            data.ctrl[act_ids[name]] = val

        mujoco.mj_step(model, data)
        viewer.sync()

        elapsed = time.time() - step_start
        if elapsed < model.opt.timestep:
            time.sleep(model.opt.timestep - elapsed)

os._exit(0)
