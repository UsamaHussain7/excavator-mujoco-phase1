#!/usr/bin/env python3
import os, re, json, glob
from pathlib import Path
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32MultiArray

PATTERN = re.compile(r"^(EXC\d+)-(\d{8})-(\d{6})-(\d{6})-(day|night)-(A|B)$")
TASK_PROMPT = "Scoop the boulder and dump it into the yellow hopper"

def export_episode(ep_dir: Path, ep_idx: int, out_root: Path):
    m = PATTERN.match(ep_dir.name)
    exc_id, rec_date, t_start, t_end, lighting, grade = m.groups() if m else ("EXC01", "", "", "", "day", "B")

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(ep_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )

    latest_state = np.zeros(6, dtype=np.float32)
    latest_action = np.zeros(6, dtype=np.float32)
    latest_imgs = {
        "cab": np.zeros((480, 640, 3), dtype=np.uint8),
        "boom": np.zeros((480, 640, 3), dtype=np.uint8),
        "site": np.zeros((480, 640, 3), dtype=np.uint8),
    }

    vid_dir = out_root / "videos" / f"episode_{ep_idx:06d}"
    vid_dir.mkdir(parents=True, exist_ok=True)
    writers = {
        k: cv2.VideoWriter(str(vid_dir / f"observation.images.{k}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (640, 480))
        for k in ("cab", "boom", "site")
    }

    rows = []
    frame_idx = 0
    t0_ns = None

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if t0_ns is None:
            t0_ns = t_ns

        if topic == "/joint_states":
            msg = deserialize_message(data, JointState)
            if len(msg.position) >= 6:
                latest_state = np.array(msg.position[:6], dtype=np.float32)
        elif topic == "/joint_targets":
            msg = deserialize_message(data, Float32MultiArray)
            if len(msg.data) >= 6:
                latest_action = np.array(msg.data[:6], dtype=np.float32)
        elif topic in ("/camera/cab/image_raw", "/camera/boom/image_raw", "/camera/site/image_raw"):
            msg = deserialize_message(data, Image)
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            cam_key = topic.split("/")[2]
            latest_imgs[cam_key] = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

            if cam_key == "site":
                for k in ("cab", "boom", "site"):
                    writers[k].write(latest_imgs[k])
                rows.append({
                    "episode_index": ep_idx,
                    "frame_index": frame_idx,
                    "timestamp": round((t_ns - t0_ns) * 1e-9, 4),
                    "observation.state": latest_state.tolist(),
                    "action": latest_action.tolist(),
                    "task": TASK_PROMPT,
                    "grade": grade,
                    "lighting": lighting,
                })
                frame_idx += 1

    for w in writers.values():
        w.release()

    data_dir = out_root / "data"
    data_dir.mkdir(parents=True, exist_ok=True)
    pq.write_table(pa.Table.from_pylist(rows), data_dir / f"episode_{ep_idx:06d}.parquet")

    return {
        "episode_index": ep_idx,
        "clip_name": ep_dir.name,
        "excavator_id": exc_id,
        "date": rec_date,
        "lighting": lighting,
        "grade": grade,
        "length": frame_idx,
        "tasks": [TASK_PROMPT],
    }

def main():
    in_root = Path("dataset_mcap")
    out_root = Path("dataset_lerobot")
    meta_dir = out_root / "meta"
    meta_dir.mkdir(parents=True, exist_ok=True)

    ep_dirs = sorted([p for p in in_root.glob("EXC*") if p.is_dir()])
    if not ep_dirs:
        print("No EXC* episodes found in dataset_mcap/")
        return

    episodes_meta = []
    for idx, ep_dir in enumerate(ep_dirs):
        info = export_episode(ep_dir, idx, out_root)
        episodes_meta.append(info)
        print(f"Exported [{idx}] {ep_dir.name} -> {info['length']} frames | grade={info['grade']} | light={info['lighting']}")

    with open(meta_dir / "episodes.jsonl", "w") as f:
        for item in episodes_meta:
            f.write(json.dumps(item) + "\n")

    info_json = {
        "codebase_version": "v2.1",
        "robot_type": "excavator_4dof_tracked",
        "fps": 15,
        "total_episodes": len(episodes_meta),
        "total_frames": sum(e["length"] for e in episodes_meta),
        "features": {
            "observation.images.cab": {"dtype": "video", "shape": [480, 640, 3]},
            "observation.images.boom": {"dtype": "video", "shape": [480, 640, 3]},
            "observation.images.site": {"dtype": "video", "shape": [480, 640, 3]},
            "observation.state": {"dtype": "float32", "shape": [6]},
            "action": {"dtype": "float32", "shape": [6]},
        },
    }
    with open(meta_dir / "info.json", "w") as f:
        json.dump(info_json, f, indent=2)

    print(f"✅ LeRobot export complete -> {out_root}/ ({info_json['total_episodes']} episodes, {info_json['total_frames']} total frames)")

if __name__ == "__main__":
    main()
