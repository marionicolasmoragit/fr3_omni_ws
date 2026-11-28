#!/usr/bin/env python3
"""teleop_gate: filtra la pose objetivo del teleop antes de pasarla al controlador.

  /teleop/target_pose_raw  --->  [teleop_gate]  --->  <controlador>/target_pose
                                      ^   |
                  TF (pose medida) ---+   +--> /teleop/measured_pose, /teleop/status
          /teleop/contact_wrench -----+

El gate arranca DESARMADO y no publica nada hasta que se arma con:
    ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: true}"
Para desarmar (el robot mantiene la pose actual):
    ros2 service call /teleop_gate/enable std_srvs/srv/SetBool "{data: false}"
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from std_msgs.msg import String
from std_srvs.srv import SetBool

from fr3_teleop_support.safety import GateLimits, TeleopGateCore


class TeleopGate(Node):
    def __init__(self):
        super().__init__("teleop_gate")

        d = self.declare_parameter
        d("base_frame", "fr3_link0")
        d("ee_frame", "fr3_hand_tcp")  # DEBE ser el mismo que end_effector_frame de CRISP
        d("check_frame", True)
        d("input_topic", "/teleop/target_pose_raw")
        d("output_topic", "/cartesian_impedance_controller/target_pose")
        d("measured_topic", "/teleop/measured_pose")
        d("contact_wrench_topic", "/teleop/contact_wrench")
        d("status_topic", "/teleop/status")
        d("publish_rate_hz", 200.0)
        d("workspace_min", [0.25, -0.30, 0.15])
        d("workspace_max", [0.65, 0.30, 0.65])
        d("max_lin_speed", 0.10)
        d("max_ang_speed", 0.5)
        d("max_tilt_deg", 30.0)
        d("max_lead_lin_m", 0.02)
        d("max_lead_ang_deg", 10.0)
        d("input_timeout_s", 0.10)
        d("measured_timeout_s", 0.30)
        d("force_limit_n", 0.0)
        d("wrench_timeout_s", 0.30)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.base_frame = gp("base_frame")
        self.ee_frame = gp("ee_frame")
        self.check_frame = gp("check_frame")

        limits = GateLimits(
            ws_min=tuple(float(x) for x in gp("workspace_min")),
            ws_max=tuple(float(x) for x in gp("workspace_max")),
            max_lin_speed=float(gp("max_lin_speed")),
            max_ang_speed=float(gp("max_ang_speed")),
            max_tilt=math.radians(float(gp("max_tilt_deg"))),
            max_lead_lin=float(gp("max_lead_lin_m")),
            max_lead_ang=math.radians(float(gp("max_lead_ang_deg"))),
            input_timeout=float(gp("input_timeout_s")),
            measured_timeout=float(gp("measured_timeout_s")),
            force_limit=float(gp("force_limit_n")),
            wrench_timeout=float(gp("wrench_timeout_s")),
        )
        self.core = TeleopGateCore(limits)

        # TF: pose medida del efector en el marco base (mismo URDF que usa CRISP)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Entrada: sensor_data (best effort) acepta publicadores reliable y best_effort
        self.create_subscription(
            PoseStamped, gp("input_topic"), self.on_input, qos_profile_sensor_data)
        self.create_subscription(
            WrenchStamped, gp("contact_wrench_topic"), self.on_wrench, qos_profile_sensor_data)

        # Salida hacia CRISP: su suscripcion es reliable con profundidad 1
        out_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_target = self.create_publisher(PoseStamped, gp("output_topic"), out_qos)
        self.pub_measured = self.create_publisher(PoseStamped, gp("measured_topic"), 1)
        self.pub_status = self.create_publisher(String, gp("status_topic"), 1)

        self.create_service(SetBool, "~/enable", self.on_enable)

        self.last_t = self.now_s()
        self.last_state = None
        self.tick = 0
        self.rate = float(gp("publish_rate_hz"))
        self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(
            f"teleop_gate listo (DESARMADO). base={self.base_frame} ee={self.ee_frame}")

    # ------------------------------------------------------------ utilidades
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def update_measured(self, now):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        t = tf.transform.translation
        r = tf.transform.rotation
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        # Si la transformada es estatica (sello 0) la damos por actual
        if stamp == 0.0:
            stamp = now
        self.core.set_measured((t.x, t.y, t.z), (r.x, r.y, r.z, r.w), stamp)

    def make_pose(self, p, q):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        return msg

    # ------------------------------------------------------------ callbacks
    def on_input(self, msg):
        if self.check_frame and msg.header.frame_id != self.base_frame:
            self.get_logger().warn(
                f"Pose rechazada: frame_id '{msg.header.frame_id}' != '{self.base_frame}'",
                throttle_duration_sec=2.0)
            return
        p = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        o = msg.pose.orientation
        err = self.core.push_input(p, (o.x, o.y, o.z, o.w), self.now_s())
        if err:
            self.get_logger().warn(f"Pose rechazada: {err}", throttle_duration_sec=2.0)

    def on_wrench(self, msg):
        f = msg.wrench.force
        self.core.set_force(math.sqrt(f.x ** 2 + f.y ** 2 + f.z ** 2), self.now_s())

    def on_enable(self, request, response):
        now = self.now_s()
        self.update_measured(now)
        if request.data:
            ok, text = self.core.arm(now)
        else:
            self.core.disarm(now, "solicitado")
            ok, text = True, "desarmado: el robot mantiene la pose actual"
        response.success = ok
        response.message = text
        self.get_logger().info(f"enable({request.data}) -> {ok}: {text}")
        return response

    def on_timer(self):
        now = self.now_s()
        dt = now - self.last_t
        self.last_t = now
        self.update_measured(now)

        out = self.core.step(now, dt)
        if self.core.measured_fresh(now):
            self.pub_measured.publish(self.make_pose(self.core.meas_p, self.core.meas_q))
        if out is not None:
            self.pub_target.publish(self.make_pose(*out))

        status = self.core.status_text()
        if status != self.last_state:
            self.get_logger().info(f"Estado: {status}")
            self.last_state = status
        self.tick += 1
        if self.tick % max(1, int(self.rate / 10.0)) == 0:
            self.pub_status.publish(String(data=status))


def main():
    rclpy.init()
    node = TeleopGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
