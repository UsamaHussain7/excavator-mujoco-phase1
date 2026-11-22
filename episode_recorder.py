#!/usr/bin/env python3
import os, sys, time, signal, subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

TOPICS = [
    "/joint_states", "/bucket_pose", "/autonomy_state",
    "/cmd_vel", "/manual_arm_vel", "/bucket_target",
    "/camera/cab/image_raw", "/camera/boom/image_raw", "/camera/site/image_raw",
]


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "teleop"
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 50
    os.makedirs("dataset_mcap", exist_ok=True)

    rclpy.init()
    node = Node("episode_recorder")
    trig_pub = node.create_publisher(Bool, "/auto_dig_trigger", 10)
    start_ep = len([d for d in os.listdir("dataset_mcap") if d.startswith("ep_")]) + 1

    try:
        for ep in range(start_ep, start_ep + count):
            bag_dir = f"dataset_mcap/ep_{ep:03d}"
            if mode == "teleop":
                if input(f"\n[ep_{ep:03d}] Press ENTER to record (or 'q' to quit): ").strip().lower() == "q":
                    break
            proc = subprocess.Popen(["ros2", "bag", "record", "-s", "mcap", "-o", bag_dir] + TOPICS)
            time.sleep(0.8)

            if mode == "batch":
                print(f"[ep_{ep:03d}] Auto-dig rollout recording (22s)...")
                trig_pub.publish(Bool(data=True))
                time.sleep(22.0)
            else:
                input(f"[ep_{ep:03d}] Recording LIVE -> Press ENTER to stop & save...")

            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5)
            print(f"Saved -> {bag_dir}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

