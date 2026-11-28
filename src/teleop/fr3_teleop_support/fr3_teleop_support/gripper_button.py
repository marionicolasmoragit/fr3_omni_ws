"""Abre/cierra la pinza Franka con el boton 'back' del Omni (cada pulsacion alterna).

Corre en el PC del robot (necesita franka_msgs). Lo lanza teleop_support.launch.py:
    ros2 run fr3_teleop_support gripper_button
Parametros (config/support_nodes.yaml): button_topic, force_n, open_width_m, speed_mps

- Solo mueve la pinza con el gate ARMADO (estado reciente en /teleop/status).
  Las pulsaciones con el gate desarmado se descartan, no quedan pendientes.
- Solo actua en el flanco de pulsacion y las ignora mientras la pinza se mueve.
  Si una orden no responde en un tiempo limite, se abandona y se puede reintentar.
- Al arrancar no mueve nada (hay que ver antes el boton suelto). Si la pinza
  esta abierta, la 1a pulsacion cierra.
- Cierra con 'grasp' a fuerza limitada y acepta cualquier anchura de objeto.
"""
import time

import rclpy
from franka_msgs.action import Grasp, Move
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String

MAX_WIDTH = 0.08
MAX_FORCE = 40.0
ARMED_STATES = ("WAITING_INPUT", "TRACKING", "HOLD_TIMEOUT")
STATUS_TIMEOUT_S = 0.5     # el gate publica su estado a 10 Hz
RESPONSE_MARGIN_S = 5.0    # margen sobre el recorrido completo antes de abandonar una orden


class GripperButton(Node):
    def __init__(self):
        super().__init__("gripper_button")
        d = self.declare_parameter
        d("button_topic", "/arm/back")
        d("force_n", 20.0)
        d("open_width_m", 0.078)
        d("speed_mps", 0.05)
        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.force = min(max(float(gp("force_n")), 1.0), MAX_FORCE)
        self.open_width = min(max(float(gp("open_width_m")), 0.0), MAX_WIDTH)
        self.speed = min(max(float(gp("speed_mps")), 0.005), 0.1)

        self.grasp = ActionClient(self, Grasp, "/franka_gripper/grasp")
        self.move = ActionClient(self, Move, "/franka_gripper/move")
        self.width = None
        self.closed = None          # se decide con la anchura inicial
        self.prev = None            # None: aun no se ha visto el boton
        self.busy = False
        self.busy_since = 0.0
        self.order = 0              # identifica la orden en curso
        self.timeout = MAX_WIDTH / self.speed + RESPONSE_MARGIN_S
        self.armed = False
        self.status_t = None
        self.create_subscription(String, "/teleop/status", self.on_status, 10)
        self.create_subscription(JointState, "/franka_gripper/joint_states", self.on_joints, 10)
        self.create_subscription(Joy, gp("button_topic"), self.on_button, 10)
        self.get_logger().info(
            f"Boton {gp('button_topic')}: alterna pinza. Fuerza {self.force:.0f} N")

    def on_status(self, msg):
        self.armed = msg.data.split(":", 1)[0] in ARMED_STATES
        self.status_t = time.monotonic()

    def gate_armed(self):
        return (self.armed and self.status_t is not None
                and time.monotonic() - self.status_t <= STATUS_TIMEOUT_S)

    def on_joints(self, msg):
        if len(msg.position) >= 2:
            self.width = msg.position[0] + msg.position[1]
            if self.closed is None:
                self.closed = self.width < 0.5 * self.open_width

    def on_button(self, msg):
        pressed = bool(msg.buttons and msg.buttons[0] == 1)
        rising = pressed and self.prev is False
        self.prev = pressed
        if not rising:
            return
        if not self.gate_armed():
            self.get_logger().warn("Gate no armado: pulsacion ignorada")
            return
        if self.busy and time.monotonic() - self.busy_since > self.timeout:
            self.get_logger().error(
                f"La orden anterior no ha respondido en {self.timeout:.0f} s: se abandona")
            self.busy = False
        if self.busy:
            self.get_logger().warn("Pinza en movimiento: pulsacion ignorada")
            return
        if self.closed is None:
            self.get_logger().warn("Sin estado de la pinza (/franka_gripper/joint_states)")
            return
        if self.closed:
            client, goal, label = self.move, Move.Goal(), "ABRIR"
            goal.width, goal.speed = self.open_width, self.speed
        else:
            client, goal, label = self.grasp, Grasp.Goal(), "CERRAR"
            goal.width, goal.speed, goal.force = 0.0, self.speed, self.force
            goal.epsilon.inner, goal.epsilon.outer = MAX_WIDTH, MAX_WIDTH
        if not client.server_is_ready():
            self.get_logger().error("El nodo de la pinza no responde (franka_gripper)")
            return
        self.busy = True
        self.busy_since = time.monotonic()
        self.order += 1
        order = self.order
        target_closed = not self.closed
        self.get_logger().info(label)
        client.send_goal_async(goal).add_done_callback(
            lambda f: self.on_accepted(f, order, target_closed, label))

    def on_accepted(self, future, order, target_closed, label):
        if order != self.order:     # respuesta tardia de una orden abandonada
            return
        handle = future.result()
        if not handle.accepted:
            self.busy = False
            self.get_logger().error(f"{label}: orden rechazada")
            return
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(f, order, target_closed, label))

    def on_result(self, future, order, target_closed, label):
        if order != self.order:
            return
        self.busy = False
        res = future.result().result
        # Aunque el agarre 'falle', la pinza se ha movido: la siguiente pulsacion hace lo contrario
        self.closed = target_closed
        width = "?" if self.width is None else f"{1000 * self.width:.0f} mm"
        if res.success:
            self.get_logger().info(f"{label}: hecho (anchura {width})")
        else:
            self.get_logger().warn(f"{label}: sin exito (anchura {width}) {res.error}")


def main():
    rclpy.init()
    node = GripperButton()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
