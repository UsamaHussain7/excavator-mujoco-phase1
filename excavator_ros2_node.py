#!/usr/bin/env python3
import time
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from std_msgs.msg import String, Bool, Float32MultiArray
import mujoco
import mujoco.viewer
import numpy as np
from excavator_ik import ExcavatorJacobianIK

HOLD_KP = 18.0
CMD_TIMEOUT_SEC = 0.5


class ExcavatorROS2Bridge(Node):
    def __init__(self, xml_path: str = "model/excavator/excavator_flat.xml"):
        super().__init__("excavator_ros2_node")

        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_step(self.model, self.data)

        self.act_ids = {self.model.actuator(i).name: i for i in range(self.model.nu)}
        self.yaw_id = int(self.model.joint("drive_yaw").qposadr.item())
        self.beacon_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "safety_beacon_led"
        )
        self.bucket_site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "bucket_tip"
        )

        self.arm_joints = {
            "Rotation": self.model.joint("chassis"),
            "Boom": self.model.joint("chassis piston rod"),
            "Arm": self.model.joint("boom piston rod"),
            "Bucket": self.model.joint("arm piston rod"),
        }
        self.qpos_ids = {k: int(j.qposadr.item()) for k, j in self.arm_joints.items()}
        self.joint_limits = {
            k: (float(j.range[0]), float(j.range[1])) if j.limited else (-100.0, 100.0)
            for k, j in self.arm_joints.items()
        }

        self.pub_joint_names = [
            self.model.joint(i).name
            for i in range(self.model.njnt)
            if self.model.joint(i).name
        ]
        self.pub_qpos_ids = [int(self.model.joint(n).qposadr.item()) for n in self.pub_joint_names]
        self.pub_qvel_ids = [int(self.model.joint(n).dofadr.item()) for n in self.pub_joint_names]

        self.target_pos = {
            k: float(self.data.qpos[self.qpos_ids[k]]) for k in self.arm_joints
        }
        self.cmd_v_lin = 0.0
        self.cmd_w_yaw = 0.0
        self.last_cmd_time = time.monotonic()
        self.autonomy_state = "MANUAL_READY"
        self.latest_bucket_target = None
        self.manual_arm_vel = [0.0, 0.0, 0.0, 0.0]
        self.last_arm_cmd_time = 0.0

        self.ik = ExcavatorJacobianIK(self.model)
        self.ik_step_counter = 0
        self.set_safety_beacon(False)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.bucket_pub = self.create_publisher(PoseStamped, "/bucket_pose", 10)
        self.state_pub = self.create_publisher(String, "/autonomy_state", 10)

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(PointStamped, "/bucket_target", self.on_bucket_target, 10)
        self.create_subscription(Bool, "/auto_dig_trigger", self.on_auto_dig_trigger, 10)
        self.create_subscription(Float32MultiArray, "/manual_arm_vel", self.on_manual_arm_vel, 10)

        self.create_timer(0.02, self.publish_telemetry)
        self.get_logger().info("Excavator ROS 2 Jazzy bridge active on /joint_states, /bucket_pose, /autonomy_state")

    def set_safety_beacon(self, is_autonomous: bool):
        if self.beacon_geom_id != -1:
            self.model.geom_rgba[self.beacon_geom_id] = (
                [0.0, 1.0, 0.3, 1.0] if is_autonomous else [1.0, 0.65, 0.0, 1.0]
            )

    def on_cmd_vel(self, msg: Twist):
        self.cmd_v_lin = float(msg.linear.x)
        self.cmd_w_yaw = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def on_bucket_target(self, msg: PointStamped):
        self.latest_bucket_target = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self.autonomy_state = "IK_TRACKING"
        self.set_safety_beacon(True)
        self.get_logger().info(
            f"Received /bucket_target: ({msg.point.x:.3f}, {msg.point.y:.3f}, {msg.point.z:.3f})"
        )

    def on_manual_arm_vel(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.manual_arm_vel = [float(x) for x in msg.data[:4]]
            self.last_arm_cmd_time = time.monotonic()

    def on_auto_dig_trigger(self, msg: Bool):
        if msg.data:
            self.autonomy_state = "AUTO_DIG_ARMED"
            self.set_safety_beacon(True)
            self.get_logger().info("Auto-dig triggered -> State: AUTO_DIG_ARMED (Beacon GREEN)")
        else:
            self.autonomy_state = "MANUAL_READY"
            self.ik = ExcavatorJacobianIK(self.model)
        self.ik_step_counter = 0
        self.set_safety_beacon(False)
            self.get_logger().info("Auto-dig cancelled -> State: MANUAL_READY (Beacon AMBER)")

    def apply_controls(self):
        if time.monotonic() - self.last_cmd_time > CMD_TIMEOUT_SEC:
            self.cmd_v_lin = 0.0
            self.cmd_w_yaw = 0.0

        yaw = float(self.data.qpos[self.yaw_id])
        self.data.ctrl[self.act_ids["DriveX"]] = self.cmd_v_lin * math.cos(yaw)
        self.data.ctrl[self.act_ids["DriveY"]] = self.cmd_v_lin * math.sin(yaw)
        self.data.ctrl[self.act_ids["DriveYaw"]] = self.cmd_w_yaw

        arm_keys = ["Rotation", "Boom", "Arm", "Bucket"]
        active_vel = self.manual_arm_vel if (time.monotonic() - self.last_arm_cmd_time <= 0.25) else [0.0]*4
        dt_step = self.model.opt.timestep
        # If manual arm button pressed, cancel IK target and hand back manual control
        if any(abs(v) > 1e-5 for v in active_vel):
            self.latest_bucket_target = None
        elif self.latest_bucket_target is not None:
            self.ik_step_counter += 1
            if self.ik_step_counter % 5 == 0:
                ik_targets, err = self.ik.compute_step(self.data, self.latest_bucket_target)
                self.target_pos.update(ik_targets)
                if err < 0.025:
                    self.autonomy_state = "IK_TARGET_REACHED"

        for idx, name in enumerate(arm_keys):
            curr = float(self.data.qpos[self.qpos_ids[name]])
            if abs(active_vel[idx]) > 1e-5:
                lo, hi = self.joint_limits[name]
                self.target_pos[name] = max(lo, min(hi, self.target_pos[name] + active_vel[idx] * dt_step))
            err = self.target_pos[name] - curr
            self.data.ctrl[self.act_ids[name]] = HOLD_KP * err

    def publish_telemetry(self):
        now = self.get_clock().now().to_msg()

        js = JointState()
        js.header.stamp = now
        js.name = self.pub_joint_names
        js.position = [float(self.data.qpos[idx]) for idx in self.pub_qpos_ids]
        js.velocity = [float(self.data.qvel[idx]) for idx in self.pub_qvel_ids]
        self.joint_pub.publish(js)

        bp = PoseStamped()
        bp.header.stamp = now
        bp.header.frame_id = "world"
        if self.bucket_site_id != -1:
            pos = self.data.site_xpos[self.bucket_site_id]
            mat = self.data.site_xmat[self.bucket_site_id].reshape(9)
        else:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "bucket")
            pos = self.data.xpos[bid]
            mat = self.data.xmat[bid].reshape(9)

        quat = np.zeros(4, dtype=np.float64)
        mujoco.mju_mat2Quat(quat, mat)
        bp.pose.position.x = float(pos[0])
        bp.pose.position.y = float(pos[1])
        bp.pose.position.z = float(pos[2])
        bp.pose.orientation.w = float(quat[0])
        bp.pose.orientation.x = float(quat[1])
        bp.pose.orientation.y = float(quat[2])
        bp.pose.orientation.z = float(quat[3])
        self.bucket_pub.publish(bp)

        st = String()
        st.data = self.autonomy_state
        self.state_pub.publish(st)


def main():
    rclpy.init()
    node = ExcavatorROS2Bridge()
    dt = node.model.opt.timestep

    try:
        with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                step_start = time.time()
                rclpy.spin_once(node, timeout_sec=0.0)
                node.apply_controls()
                mujoco.mj_step(node.model, node.data)
                viewer.sync()

                elapsed = time.time() - step_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
