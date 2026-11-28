#!/usr/bin/env python3
import sys, time, math, random
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image, PointCloud2, PointField
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, PoseArray, Pose
from std_msgs.msg import String, Bool, Float32, Float32MultiArray
import mujoco
import mujoco.viewer
from excavator_ik import ExcavatorJacobianIK

HOLD_KP = 28.0
CMD_TIMEOUT_SEC = 0.5
CAM_W, CAM_H = 424, 240


class ExcavatorROS2Bridge(Node):
    def __init__(self, xml_path: str = "model/excavator/excavator_flat.xml"):
        super().__init__("excavator_ros2_node")
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_step(self.model, self.data)

        self.act_ids = {self.model.actuator(i).name: i for i in range(self.model.nu)}
        self.yaw_id = int(self.model.joint("drive_yaw").qposadr.item())
        self.beacon_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "safety_beacon_led")
        self.bucket_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "bucket_tip")
        self.lidar_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "lidar_site")

        self.arm_joints = {
            "Rotation": self.model.joint("chassis"),
            "Boom": self.model.joint("chassis piston rod"),
            "Arm": self.model.joint("boom piston rod"),
            "Bucket": self.model.joint("arm piston rod"),
        }
        self.qpos_ids = {k: int(j.qposadr.item()) for k, j in self.arm_joints.items()}
        self.joint_limits = {
            k: (float(j.range.item(0)), float(j.range.item(1))) if bool(j.limited.item()) else (-100.0, 100.0)
            for k, j in self.arm_joints.items()
        }

        self.pub_joint_names = [self.model.joint(i).name for i in range(self.model.njnt) if self.model.joint(i).name]
        self.pub_qpos_ids = [int(self.model.joint(n).qposadr.item()) for n in self.pub_joint_names]
        self.pub_qvel_ids = [int(self.model.joint(n).dofadr.item()) for n in self.pub_joint_names]

        self.init_qpos = self.data.qpos.copy()
        self.init_qvel = self.data.qvel.copy()
        self.target_pos = {k: float(self.data.qpos[self.qpos_ids[k]]) for k in self.arm_joints}
        self.cmd_v_lin, self.cmd_w_yaw, self.last_cmd_time = 0.0, 0.0, 0.0
        self.manual_arm_vel = [0.0, 0.0, 0.0, 0.0]
        self.last_arm_cmd_time = 0.0
        self.bucket_curl_override = None
        self.autonomy_state = "MANUAL_READY"
        self.latest_bucket_target = None
        self.ik = ExcavatorJacobianIK(self.model)
        self.ik_step_counter = 0
        self.lighting_mode = "day"

        self.renderer = mujoco.Renderer(self.model, height=CAM_H, width=CAM_W)
        self.cam_names = [
            c for c in ("cab_cam", "boom_cam", "site_cam")
            if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, c) != -1
        ]
        self.cam_pubs = {
            "cab_cam": self.create_publisher(Image, "/camera/cab/image_raw", 2),
            "boom_cam": self.create_publisher(Image, "/camera/boom/image_raw", 2),
            "site_cam": self.create_publisher(Image, "/camera/site/image_raw", 2),
        }
        self.set_safety_beacon(False)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.target_pub = self.create_publisher(Float32MultiArray, "/joint_targets", 10)
        self.bucket_pub = self.create_publisher(PoseStamped, "/bucket_pose", 10)
        self.boulder_pub = self.create_publisher(PoseArray, "/boulder_poses", 10)
        self.state_pub = self.create_publisher(String, "/autonomy_state", 10)
        self.lidar_pub = self.create_publisher(PointCloud2, "/lidar/points", 2)
        az = np.linspace(-np.pi, np.pi, 180, endpoint=False)
        el = np.deg2rad(np.array([-28.0, -20.0, -13.0, -7.0, -2.0, 4.0]))
        AZ, EL = np.meshgrid(az, el)
        self.lidar_dirs_local = np.stack([np.cos(EL)*np.cos(AZ), np.cos(EL)*np.sin(AZ), np.sin(EL)], axis=-1).reshape(-1, 3).astype(np.float64)
        self.lidar_nray = self.lidar_dirs_local.shape[0]
        self.lidar_geomid = np.zeros(self.lidar_nray, dtype=np.int32)
        self.lidar_dist = np.zeros(self.lidar_nray, dtype=np.float64)

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(PointStamped, "/bucket_target", self.on_bucket_target, 10)
        self.create_subscription(Bool, "/auto_dig_trigger", self.on_auto_dig_trigger, 10)
        self.create_subscription(Float32MultiArray, "/manual_arm_vel", self.on_manual_arm_vel, 10)
        self.create_subscription(Float32, "/bucket_curl_override", self.on_bucket_curl_override, 10)
        self.create_subscription(Bool, "/reset_episode", self.on_reset_episode, 10)
        self.create_subscription(String, "/set_lighting", self.on_set_lighting, 10)

        self.create_timer(0.02, self.publish_telemetry)
        self.cam_rr_idx = 0
        self.create_timer(0.05, self.publish_cameras)
        self.create_timer(0.10, self.publish_lidar)
        self.get_logger().info(f"Single-process 640x480 bridge active | cams={self.cam_names}")

    def set_safety_beacon(self, is_autonomous: bool):
        if self.beacon_geom_id != -1:
            self.model.geom_rgba[self.beacon_geom_id] = [0.1, 0.95, 0.2, 1.0] if is_autonomous else [1.0, 0.65, 0.0, 1.0]

    def on_set_lighting(self, msg: String):
        mode = msg.data.strip().lower()
        if mode not in ("day", "night"):
            return
        self.lighting_mode = mode
        is_day = (mode == "day")
        for i in range(self.model.nlight):
            self.model.light_diffuse[i] = [0.95, 0.95, 0.92] if is_day else [0.22, 0.26, 0.36]
            self.model.light_ambient[i] = [0.55, 0.55, 0.55] if is_day else [0.12, 0.14, 0.20]
        self.get_logger().info(f"Lighting switched -> {mode.upper()}")

    def on_reset_episode(self, msg: Bool):
        if not msg.data:
            return
        self.data.qpos[:] = self.init_qpos[:]
        self.data.qvel[:] = self.init_qvel[:]
        self.bucket_curl_override = None
        self.latest_bucket_target = None
        for bname in tuple(f"boulder_{i}" for i in range(1, 19)):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, bname)
            if bid != -1:
                jadr = int(self.model.body_jntadr.item(bid))
                if jadr != -1:
                    qadr = int(self.model.jnt_qposadr.item(jadr))
                    r = random.uniform(3.45, 4.15)
                    theta = random.uniform(-0.45, 0.45)
                    self.data.qpos[qadr + 0] = r * math.cos(theta)
                    self.data.qpos[qadr + 1] = r * math.sin(theta)
                    self.data.qpos[qadr + 2] = 0.25
        mujoco.mj_forward(self.model, self.data)
        for k in self.arm_joints:
            self.target_pos[k] = float(self.data.qpos[self.qpos_ids[k]])
        self.autonomy_state = "MANUAL_READY"
        self.set_safety_beacon(False)

    def on_cmd_vel(self, msg: Twist):
        self.cmd_v_lin, self.cmd_w_yaw = float(msg.linear.x), float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def on_manual_arm_vel(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.manual_arm_vel = [float(x) for x in msg.data[:4]]
            self.last_arm_cmd_time = time.monotonic()

    def on_bucket_curl_override(self, msg: Float32):
        val = float(msg.data)
        self.bucket_curl_override = None if math.isnan(val) else val

    def on_bucket_target(self, msg: PointStamped):
        self.latest_bucket_target = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self.autonomy_state = "IK_TRACKING"
        self.set_safety_beacon(True)

    def on_auto_dig_trigger(self, msg: Bool):
        if msg.data:
            self.autonomy_state = "AUTO_DIG_ARMED"
            self.set_safety_beacon(True)
        else:
            self.bucket_curl_override = None
            self.latest_bucket_target = None
            self.autonomy_state = "MANUAL_READY"
            self.set_safety_beacon(False)

    def apply_controls(self):
        if time.monotonic() - self.last_cmd_time > CMD_TIMEOUT_SEC:
            self.cmd_v_lin, self.cmd_w_yaw = 0.0, 0.0
        yaw = float(self.data.qpos[self.yaw_id])
        self.data.ctrl[self.act_ids["DriveX"]] = self.cmd_v_lin * math.cos(yaw)
        self.data.ctrl[self.act_ids["DriveY"]] = self.cmd_v_lin * math.sin(yaw)
        if not hasattr(self, "hold_yaw"):
            self.hold_yaw = yaw
            self.yaw_dof_id = int(self.model.joint("drive_yaw").dofadr.item())
        if abs(self.cmd_w_yaw) > 1e-4:
            self.hold_yaw = yaw
            self.data.ctrl[self.act_ids["DriveYaw"]] = self.cmd_w_yaw
        else:
            self.data.qpos[self.yaw_id] = self.hold_yaw
            self.data.qvel[self.yaw_dof_id] = 0.0
            self.data.ctrl[self.act_ids["DriveYaw"]] = 0.0

        arm_keys = ["Rotation", "Boom", "Arm", "Bucket"]
        active_vel = self.manual_arm_vel if (time.monotonic() - self.last_arm_cmd_time <= 0.25) else [0.0, 0.0, 0.0, 0.0]
        dt_step = self.model.opt.timestep

        if any(abs(v) > 1e-5 for v in active_vel):
            self.latest_bucket_target, self.bucket_curl_override = None, None
        elif self.latest_bucket_target is not None:
            self.ik_step_counter += 1
            if self.ik_step_counter % 5 == 0:
                ik_targets, err = self.ik.compute_step(self.data, self.latest_bucket_target)
                self.target_pos.update(ik_targets)
                if err < 0.03:
                    self.autonomy_state = "IK_TARGET_REACHED"

        if self.bucket_curl_override is not None:
            lo, hi = self.joint_limits["Bucket"]
            self.target_pos["Bucket"] = max(lo, min(hi, self.bucket_curl_override))

        for idx, name in enumerate(arm_keys):
            curr = float(self.data.qpos[self.qpos_ids[name]])
            if abs(active_vel[idx]) > 1e-5:
                self.target_pos[name] = curr
                self.data.ctrl[self.act_ids[name]] = active_vel[idx]
            else:
                self.data.ctrl[self.act_ids[name]] = 10.0 * (self.target_pos[name] - curr)

    def publish_cameras(self):
        if not self.cam_names:
            return
        cname = self.cam_names[self.cam_rr_idx % len(self.cam_names)]
        self.cam_rr_idx += 1
        now = self.get_clock().now().to_msg()
        self.renderer.update_scene(self.data, camera=cname)
        rgb = self.renderer.render()
        im = Image()
        im.header.stamp, im.header.frame_id = now, cname
        im.height, im.width, im.encoding, im.step = CAM_H, CAM_W, "rgb8", CAM_W * 3
        im.data = rgb.tobytes()
        self.cam_pubs[cname].publish(im)

    def publish_lidar(self):
        if self.lidar_site_id == -1:
            return
        pnt = self.data.site_xpos[self.lidar_site_id].astype(np.float64).copy()
        mat = self.data.site_xmat[self.lidar_site_id].reshape(3, 3).astype(np.float64)
        vec = np.ascontiguousarray(self.lidar_dirs_local @ mat.T)
        mujoco.mj_multiRay(self.model, self.data, pnt, vec.ravel(), None, 1, -1, self.lidar_geomid, self.lidar_dist, None, self.lidar_nray, 16.0)
        valid = (self.lidar_dist > 0.35) & (self.lidar_dist < 15.5)
        if not np.any(valid):
            return
        pts = (pnt[None, :] + vec[valid] * self.lidar_dist[valid, None]).astype(np.float32)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.height = 1
        msg.width = pts.shape[0]
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * pts.shape[0]
        msg.is_dense = True
        msg.data = pts.tobytes()
        self.lidar_pub.publish(msg)

    def publish_telemetry(self):
        now = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = now
        js.name = self.pub_joint_names
        js.position = [float(self.data.qpos[idx]) for idx in self.pub_qpos_ids]
        js.velocity = [float(self.data.qvel[idx]) for idx in self.pub_qvel_ids]
        self.joint_pub.publish(js)

        jt = Float32MultiArray()
        jt.data = [float(self.target_pos[k]) for k in ("Rotation", "Boom", "Arm", "Bucket")] + [self.cmd_v_lin, self.cmd_w_yaw]
        self.target_pub.publish(jt)

        bp = PoseStamped()
        bp.header.stamp, bp.header.frame_id = now, "world"
        pos = self.data.site_xpos[self.bucket_site_id]
        bp.pose.position.x, bp.pose.position.y, bp.pose.position.z = float(pos.item(0)), float(pos.item(1)), float(pos.item(2))
        self.bucket_pub.publish(bp)

        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = now, "world"
        for bname in tuple(f"boulder_{i}" for i in range(1, 19)):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, bname)
            if bid != -1:
                p = Pose()
                bpos = self.data.xpos[bid]
                p.position.x, p.position.y, p.position.z = float(bpos.item(0)), float(bpos.item(1)), float(bpos.item(2))
                pa.poses.append(p)
        self.boulder_pub.publish(pa)

        st = String()
        st.data = self.autonomy_state
        self.state_pub.publish(st)


def main():
    headless = "--headless" in sys.argv
    rclpy.init()
    node = ExcavatorROS2Bridge()
    dt = node.model.opt.timestep
    try:
        if headless:
            node.get_logger().info("Running in fast --headless mode (no 3D viewer window)")
            while rclpy.ok():
                t0 = time.time()
                rclpy.spin_once(node, timeout_sec=0.0)
                node.apply_controls()
                mujoco.mj_step(node.model, node.data)
                el = time.time() - t0
                if el < dt:
                    time.sleep(dt - el)
        else:
            with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
                while viewer.is_running() and rclpy.ok():
                    t0 = time.time()
                    rclpy.spin_once(node, timeout_sec=0.0)
                    for _ in range(3):
                        node.apply_controls()
                        mujoco.mj_step(node.model, node.data)
                    viewer.sync()
                    el = time.time() - t0
                    target_dt = dt * 3.0
                    if el < target_dt:
                        time.sleep(target_dt - el)
    except KeyboardInterrupt:
        pass
    finally:
        node.renderer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
