#!/usr/bin/env python3
"""wrench_feedback: prepara la fuerza externa estimada del FR3.

Entrada (descubre el tipo solo: geometry_msgs/WrenchStamped o geometry_msgs/Wrench):
    /franka_robot_state_broadcaster/external_wrench_in_base_frame

Salidas:
    /teleop/contact_wrench  fuerza FISICA en N (sin sesgo, filtrada). La usa el vigilante
                            de fuerza de teleop_gate. No esta escalada ni saturada.
    /teleop/haptic_wrench   fuerza para el Omni: zona muerta, escala, saturacion.
                            Si dejan de llegar datos publica ceros (nunca repite la ultima).

Servicio para quitar el sesgo (con el robot quieto y la sonda SIN tocar nada):
    ros2 service call /wrench_feedback/zero_bias std_srvs/srv/Trigger
"""
import rclpy
from geometry_msgs.msg import Wrench, WrenchStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from fr3_teleop_support.safety import WrenchProcessor


def make_stamped(stamp, frame_id, values):
    msg = WrenchStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    w = msg.wrench
    w.force.x, w.force.y, w.force.z = values[0], values[1], values[2]
    w.torque.x, w.torque.y, w.torque.z = values[3], values[4], values[5]
    return msg


class WrenchFeedback(Node):
    def __init__(self):
        super().__init__("wrench_feedback")

        d = self.declare_parameter
        d("input_topic", "/franka_robot_state_broadcaster/external_wrench_in_base_frame")
        d("contact_topic", "/teleop/contact_wrench")
        d("haptic_topic", "/teleop/haptic_wrench")
        d("output_frame_id", "fr3_link0")  # solo etiqueta: no se rota nada
        d("publish_rate_hz", 200.0)
        d("lpf_cutoff_hz", 20.0)
        d("haptic_deadband_n", 0.5)
        d("haptic_scale", 0.1)
        d("haptic_max_force_n", 1.5)
        d("haptic_sign", 1.0)
        d("publish_torque", False)
        d("stale_timeout_s", 0.2)
        d("zero_bias_seconds", 1.0)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.input_topic = gp("input_topic")
        self.frame_id = gp("output_frame_id")
        self.stale_timeout = float(gp("stale_timeout_s"))
        self.zero_seconds = float(gp("zero_bias_seconds"))

        self.proc = WrenchProcessor(
            lpf_hz=float(gp("lpf_cutoff_hz")),
            deadband_n=float(gp("haptic_deadband_n")),
            scale=float(gp("haptic_scale")),
            max_force_n=float(gp("haptic_max_force_n")),
            sign=float(gp("haptic_sign")),
            publish_torque=bool(gp("publish_torque")),
        )

        self.pub_contact = self.create_publisher(WrenchStamped, gp("contact_topic"), 1)
        self.pub_haptic = self.create_publisher(WrenchStamped, gp("haptic_topic"), 1)
        self.create_service(Trigger, "~/zero_bias", self.on_zero)

        self.sub = None
        self.last_rx = None
        self.last_contact = None
        self.last_haptic = (0.0,) * 6
        self.last_t = self.now_s()
        self.discover_timer = self.create_timer(1.0, self.try_subscribe)
        self.create_timer(1.0 / float(gp("publish_rate_hz")), self.on_timer)
        self.get_logger().info(f"wrench_feedback esperando el topic {self.input_topic}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- descubrimiento del tipo del topic de entrada
    def try_subscribe(self):
        if self.sub is not None:
            return
        types = dict(self.get_topic_names_and_types()).get(self.input_topic)
        if not types:
            self.get_logger().warn(
                f"No existe aun {self.input_topic}", throttle_duration_sec=5.0)
            return
        if "geometry_msgs/msg/WrenchStamped" in types:
            self.sub = self.create_subscription(
                WrenchStamped, self.input_topic, self.on_stamped, qos_profile_sensor_data)
        elif "geometry_msgs/msg/Wrench" in types:
            self.sub = self.create_subscription(
                Wrench, self.input_topic, self.on_plain, qos_profile_sensor_data)
        else:
            self.get_logger().error(
                f"Tipo no soportado en {self.input_topic}: {types}", throttle_duration_sec=5.0)
            return
        self.get_logger().info(f"Suscrito a {self.input_topic} ({types[0]})")
        self.discover_timer.cancel()

    def on_stamped(self, msg):
        self._process_wrench(msg.wrench)

    def on_plain(self, msg):
        self._process_wrench(msg)

    def _process_wrench(self, w):
        now = self.now_s()
        dt = now - self.last_t if self.last_rx is None else now - self.last_rx
        self.last_rx = now
        values = [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z]
        res = self.proc.feed(values, max(dt, 1e-4))
        if res is None:
            self.get_logger().warn("Wrench no valido (NaN o tamano incorrecto)",
                                   throttle_duration_sec=2.0)
            return
        self.last_contact, self.last_haptic = res

    def on_zero(self, request, response):
        self.proc.begin_zeroing(self.zero_seconds)
        response.success = True
        response.message = (f"Calculando sesgo durante {self.zero_seconds:.1f} s. "
                            "Mantén el robot quieto y la sonda sin tocar nada.")
        return response

    def on_timer(self):
        now = self.now_s()
        stamp = self.get_clock().now().to_msg()
        fresh = self.last_rx is not None and (now - self.last_rx) <= self.stale_timeout
        if fresh and self.last_contact is not None:
            self.pub_contact.publish(make_stamped(stamp, self.frame_id, self.last_contact))
            self.pub_haptic.publish(make_stamped(stamp, self.frame_id, self.last_haptic))
        else:
            # datos caducados: NO se publica contact_wrench (el vigilante lo detecta)
            # y al haptico se le manda fuerza cero
            self.pub_haptic.publish(make_stamped(stamp, self.frame_id, (0.0,) * 6))


def main():
    rclpy.init()
    node = WrenchFeedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
