#!/usr/bin/env python3
"""fake_teleop: sustituye al nodo de teleoperacion para probar el robot.

Espera a recibir /teleop/measured_pose (la publica teleop_gate), la toma como
centro y publica en /teleop/target_pose_raw una oscilacion senoidal pequena
en un eje. No necesita saber donde esta el robot.

    ros2 run fr3_teleop_support fake_teleop --ros-args -p axis:=z -p amplitude_m:=0.01 -p frequency_hz:=0.2
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class FakeTeleop(Node):
    def __init__(self):
        super().__init__("fake_teleop")
        self.declare_parameter("axis", "z")
        self.declare_parameter("amplitude_m", 0.01)
        self.declare_parameter("frequency_hz", 0.2)
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("measured_topic", "/teleop/measured_pose")
        self.declare_parameter("output_topic", "/teleop/target_pose_raw")

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.axis = {"x": 0, "y": 1, "z": 2}[str(gp("axis")).lower()]
        self.amp = float(gp("amplitude_m"))
        self.freq = float(gp("frequency_hz"))
        self.center = None
        self.t0 = None

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PoseStamped, gp("output_topic"), qos)
        self.create_subscription(PoseStamped, gp("measured_topic"), self.on_measured, 1)
        self.create_timer(1.0 / float(gp("rate_hz")), self.on_timer)
        self.get_logger().info("fake_teleop esperando /teleop/measured_pose ...")

    def on_measured(self, msg):
        if self.center is None:
            self.center = msg
            self.t0 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                f"Centro fijado en ({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, "
                f"{msg.pose.position.z:.3f}). Oscilando {self.amp} m a {self.freq} Hz")

    def on_timer(self):
        if self.center is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.center.header.frame_id
        c = self.center.pose
        offset = self.amp * math.sin(2.0 * math.pi * self.freq * t)
        pos = [c.position.x, c.position.y, c.position.z]
        pos[self.axis] += offset
        out.pose.position.x, out.pose.position.y, out.pose.position.z = pos
        out.pose.orientation.x = c.orientation.x
        out.pose.orientation.y = c.orientation.y
        out.pose.orientation.z = c.orientation.z
        out.pose.orientation.w = c.orientation.w
        self.pub.publish(out)


def main():
    rclpy.init()
    node = FakeTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
