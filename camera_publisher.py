#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image
import mujoco

W, H = 320, 240


class CameraPublisherNode(Node):
    def __init__(self):
        super().__init__("camera_publisher_node")
        self.model = mujoco.MjModel.from_xml_path("model/excavator/excavator_flat.xml")
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, height=H, width=W)

        self.qpos_map = {
            self.model.joint(i).name: int(self.model.joint(i).qposadr.item())
            for i in range(self.model.njnt) if self.model.joint(i).name
        }
        self.cams = ["cab_cam", "boom_cam", "site_cam"]
        self.pubs = {
            "cab_cam": self.create_publisher(Image, "/camera/cab/image_raw", 5),
            "boom_cam": self.create_publisher(Image, "/camera/boom/image_raw", 5),
            "site_cam": self.create_publisher(Image, "/camera/site/image_raw", 5),
        }
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_timer(0.066, self.render_and_pub)
        self.get_logger().info("Publishing 3 RGB cameras at 15 Hz.")

    def on_joints(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self.qpos_map:
                self.data.qpos[self.qpos_map[name]] = pos
        mujoco.mj_forward(self.model, self.data)

    def render_and_pub(self):
        now = self.get_clock().now().to_msg()
        for cname in self.cams:
            self.renderer.update_scene(self.data, camera=cname)
            rgb = self.renderer.render()
            im = Image()
            im.header.stamp = now
            im.header.frame_id = cname
            im.height, im.width, im.encoding, im.step = H, W, "rgb8", W * 3
            im.data = rgb.tobytes()
            self.pubs[cname].publish(im)


def main():
    rclpy.init()
    node = CameraPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.renderer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
