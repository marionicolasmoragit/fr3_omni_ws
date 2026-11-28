#!/usr/bin/env python3
"""Vigila la teleoperacion en el PC del robot. No mueve nada: solo avisa y DESARMA el gate.

Comprueba:
  - robot: reflejos, que lleguen datos, que no esten congelados y la calidad del control
  - gate: que siga publicando su estado
  - nodos del PC del robot: gate, fuerza, CRISP, pinza y boton de la pinza
  - portatil: que omni_teleop este conectado y sus ordenes lleguen al gate

Para no cargar el PC, los topics de 1 kHz no se escuchan siempre: cada 2 s se toma una
muestra corta. Uso: vigilante_teleop.py <bringup.log>
"""
import os
import sys
import time

import rclpy
from franka_msgs.msg import FrankaRobotState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

JOINTS = "/franka_robot_state_broadcaster/measured_joint_states"
STATE = "/franka_robot_state_broadcaster/robot_state"
CRITICAL_NODES = ("teleop_gate", "wrench_feedback", "cartesian_impedance_controller")
GRIPPER_NODES = ("franka_gripper", "gripper_button")
LAPTOP_NODE = "omni_teleop"
STATUS_TIMEOUT_S = 2.0     # el gate publica su estado a 10 Hz
RATE_WARN, RATE_DISARM = 0.99, 0.95
RED, YEL, GRN, END = "\033[1;31m", "\033[1;33m", "\033[1;32m", "\033[0m"


def say(color, text):
    print(f"{color}[{time.strftime('%H:%M:%S')}] {text}{END}", flush=True)


class Watchdog(Node):
    def __init__(self, log_path):
        super().__init__("teleop_watchdog")
        self.log_path, self.log_pos, self.reflex = log_path, 0, False
        self.status = None
        self.status_t = None
        self.armed = False
        self.alarms = {}
        self.low_rate = 0
        self.no_data = 0
        self.disarm_cli = self.create_client(SetBool, "/teleop_gate/enable")
        self.create_subscription(String, "/teleop/status", self.on_status, 10)

    def on_status(self, msg):
        self.status_t = time.monotonic()
        if msg.data != self.status:
            self.status = msg.data
            self.armed = msg.data.split(":")[0] in ("WAITING_INPUT", "TRACKING", "HOLD_TIMEOUT")
            color = RED if msg.data.startswith("FAULT") else GRN
            say(color, f"Gate: {msg.data}")

    def disarm(self):
        if self.armed and self.disarm_cli.service_is_ready():
            self.disarm_cli.call_async(SetBool.Request(data=False))
            say(RED, "DESARMANDO el gate")

    def alarm(self, key, active, text, disarm=True):
        """Avisa al aparecer el problema (y cada 20 s mientras dure)."""
        now = time.monotonic()
        if not active:
            if self.alarms.pop(key, None) is not None:
                say(GRN, f"Resuelto: {key}")
            return
        if now - self.alarms.get(key, -1e9) > 20.0:
            self.alarms[key] = now
            say(RED if disarm else YEL, text)
        if disarm:
            self.disarm()

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def sample(self):
        efforts, rates = [], []
        a = self.create_subscription(
            JointState, JOINTS, lambda m: efforts.append(tuple(m.effort)), qos_profile_sensor_data)
        b = self.create_subscription(
            FrankaRobotState, STATE, lambda m: rates.append(m.control_command_success_rate),
            qos_profile_sensor_data)
        end = time.monotonic() + 0.8
        while time.monotonic() < end and (len(efforts) < 50 or not rates):
            rclpy.spin_once(self, timeout_sec=0.02)
        self.destroy_subscription(a)
        self.destroy_subscription(b)
        return efforts, rates

    def check_log(self):
        try:
            with open(self.log_path, errors="replace") as f:
                f.seek(self.log_pos)
                chunk = f.read()
                self.log_pos = f.tell()
        except OSError:
            return
        if "aborted by reflex" in chunk:
            self.reflex = True

    def step(self):
        self.check_log()
        self.alarm("reflejo", self.reflex,
                   "REFLEJO del robot: el control esta parado. Ctrl+C, revisa Desk y relanza.")
        efforts, rates = self.sample()
        self.no_data = self.no_data + 1 if len(efforts) < 20 else 0
        self.alarm("sin datos", self.no_data >= 2, "No llega el estado del robot.")
        frozen = len(efforts) >= 20 and len(set(efforts)) == 1
        self.alarm("datos congelados", frozen,
                   "Datos del robot CONGELADOS (valores repetidos). Ctrl+C y relanza.")
        if rates:
            rate = min(rates)
            self.low_rate = self.low_rate + 1 if rate < RATE_DISARM else 0
            self.alarm("comunicacion mala", self.low_rate >= 2,
                       f"Comunicacion con el robot muy mala ({rate:.2f}).")
            self.alarm("comunicacion", RATE_DISARM <= rate < RATE_WARN,
                       f"Comunicacion con el robot por debajo de {RATE_WARN} ({rate:.2f}). "
                       f"Carga: {os.getloadavg()[0]:.1f}", disarm=False)
        self.spin_for(0.2)          # procesa estados pendientes antes de mirar su antiguedad
        silent = (self.status_t is None
                  or time.monotonic() - self.status_t > STATUS_TIMEOUT_S)
        self.alarm("estado del gate", silent, "El gate no publica su estado.")
        present = set(self.get_node_names())
        critical = [n for n in CRITICAL_NODES if n not in present]
        self.alarm("nodos", bool(critical), f"Nodos caidos: {', '.join(critical)}")
        gripper = [n for n in GRIPPER_NODES if n not in present]
        self.alarm("pinza", bool(gripper),
                   f"La pinza no funcionara. Nodos caidos: {', '.join(gripper)}", disarm=False)
        # Portatil: solo avisa. Sin ordenes, el gate ya mantiene la pose por si mismo.
        laptop_gone = LAPTOP_NODE not in present
        self.alarm("portatil", laptop_gone,
                   "No se ve omni_teleop: portatil sin lanzar o sin comunicacion.", disarm=False)
        if not silent:              # sin estado del gate no se sabe si las ordenes llegan
            self.alarm("ordenes del portatil", self.status == "HOLD_TIMEOUT",
                       "Las ordenes del portatil han dejado de llegar: el robot mantiene la pose.",
                       disarm=False)


def main():
    rclpy.init()
    node = Watchdog(sys.argv[1])
    try:
        node.spin_for(2.0)
        say(GRN, "Vigilando. Ctrl+C para pararlo todo.")
        while rclpy.ok():
            node.step()
            node.spin_for(1.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
