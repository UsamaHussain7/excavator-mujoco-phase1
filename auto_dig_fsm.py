#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PointStamped
from std_msgs.msg import Bool, String, Float32


class AutoDigFSMNode(Node):
    """6-Stage Autonomous Dig & Dump State Machine (ROS 2 Jazzy)."""

    def __init__(self):
        super().__init__("auto_dig_fsm")
        self.boulder_xyz = (3.60, 0.00, 0.20)
        self.hopper_xyz = (0.50, 3.80, 0.00)

        self.bucket_pos = None
        self.stage = "IDLE"
        self.stage_start_time = 0.0
        self.active = False

        self.target_pub = self.create_publisher(PointStamped, "/bucket_target", 10)
        self.curl_pub = self.create_publisher(Float32, "/bucket_curl_override", 10)
        self.status_pub = self.create_publisher(String, "/dig_fsm_status", 10)
        self.trigger_pub = self.create_publisher(Bool, "/auto_dig_trigger", 10)

        self.create_subscription(PoseStamped, "/bucket_pose", self.on_bucket_pose, 10)
        self.create_subscription(Bool, "/auto_dig_trigger", self.on_trigger, 10)

        self.create_timer(0.05, self.step_fsm)
        self.get_logger().info("6-Stage AutoDigFSM ready.")

    def on_bucket_pose(self, msg: PoseStamped):
        self.bucket_pos = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def on_trigger(self, msg: Bool):
        if msg.data and not self.active:
            self.active = True
            self.enter_stage("1_APPROACH")
        elif not msg.data and self.active:
            self.active = False
            self.stage = "IDLE"
            self.send_curl(float("nan"))
            self.get_logger().info("Auto-dig stopped -> IDLE")

    def enter_stage(self, new_stage: str):
        self.stage = new_stage
        self.stage_start_time = time.monotonic()
        self.get_logger().info(f"=== FSM Stage -> {new_stage} ===")

    def send_target(self, x: float, y: float, z: float):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)
        self.target_pub.publish(msg)

    def send_curl(self, piston_target: float):
        msg = Float32()
        msg.data = float(piston_target)
        self.curl_pub.publish(msg)

    def dist_to(self, goal: tuple[float, float, float]) -> float:
        if self.bucket_pos is None:
            return 999.0
        return math.dist(self.bucket_pos, goal)

    def step_fsm(self):
        st = String()
        st.data = self.stage
        self.status_pub.publish(st)

        if not self.active or self.bucket_pos is None:
            return

        elapsed = time.monotonic() - self.stage_start_time
        bx, by, _ = self.boulder_xyz
        hx, hy, _ = self.hopper_xyz

        if self.stage == "1_APPROACH":
            goal = (bx + 0.25, by, 0.90)
            self.send_curl(-0.35)
            self.send_target(*goal)
            if self.dist_to(goal) < 0.14 or elapsed > 4.0:
                self.enter_stage("2_LOWER")

        elif self.stage == "2_LOWER":
            goal = (bx + 0.25, by, 0.22)
            self.send_curl(-0.35)
            self.send_target(*goal)
            if self.dist_to(goal) < 0.12 or elapsed > 3.5:
                self.enter_stage("3_SCOOP")

        elif self.stage == "3_SCOOP":
            goal = (bx - 0.35, by, 0.35)
            self.send_curl(1.05)
            self.send_target(*goal)
            if elapsed > 3.0:
                self.enter_stage("4_LIFT")

        elif self.stage == "4_LIFT":
            goal = (bx - 0.20, by, 1.85)
            self.send_curl(1.05)
            self.send_target(*goal)
            if self.dist_to(goal) < 0.16 or elapsed > 4.0:
                self.enter_stage("5_SWING")

        elif self.stage == "5_SWING":
            goal = (hx, hy, 1.85)
            self.send_curl(1.05)
            self.send_target(*goal)
            if self.dist_to(goal) < 0.20 or elapsed > 5.5:
                self.enter_stage("6_DUMP")

        elif self.stage == "6_DUMP":
            goal = (hx, hy, 1.65)
            self.send_target(*goal)
            self.send_curl(-0.40)
            if elapsed > 3.0:
                self.active = False
                self.stage = "IDLE"
                self.send_curl(float("nan"))
                done_msg = Bool()
                done_msg.data = False
                self.trigger_pub.publish(done_msg)
                self.get_logger().info("=== 6-Stage Dig & Dump Cycle Complete! ===")


def main():
    rclpy.init()
    node = AutoDigFSMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
