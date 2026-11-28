"""`fake_omni`: simula el driver del Omni (pose + botón) para probar sin hardware.

Publica con los MISMOS topics/tipos configurables que usa omni_teleop:
  * pose: círculo en el plano XY del Omni + pequeña oscilación de orientación
  * botón: pulsado `press_s` segundos, suelto `release_s` segundos, en bucle
  * opcional: cortes de datos (`dropout_every_s`) para probar los timeouts
Se suscribe al topic de fuerza y avisa si llega fuerza != 0 con el botón suelto.

NO ejecutar a la vez que el driver real (se detecta y se para).
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from omni_teleop_v2 import msg_adapters as ma
from omni_teleop_v2.teleop_core import quat_from_axis_angle

QOS_REL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
QOS_BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST, depth=1)


class FakeOmni(Node):

    def __init__(self):
        super().__init__('fake_omni')
        d = {
            'omni_pose_topic': '/arm/measured_cp',
            'omni_pose_msg_type': 'PoseStamped',
            'omni_button_topic': '/arm/button1',
            'button_msg_type': 'Joy',
            'button_index': 0,
            'omni_force_topic': '/arm/servo_cf',
            'omni_force_msg_type': 'WrenchStamped',
            'frame_id': 'omni_base',
            'rate_hz': 200.0,
            'output_units_scale': 1.0,    # 1000.0 para simular un driver en mm
            'center': [0.0, 0.0, 0.0],    # m
            'radius_m': 0.02,
            'period_s': 8.0,
            'rot_amplitude_deg': 10.0,
            'press_s': 6.0,
            'release_s': 3.0,
            'dropout_every_s': 0.0,       # 0 = sin cortes
            'dropout_len_s': 0.2,
        }
        for k, v in d.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in d}

        self.pose_cls = ma.pose_class(self.c['omni_pose_msg_type'])
        self.btn_cls = ma.button_class(self.c['button_msg_type'])
        self.pub_pose = self.create_publisher(self.pose_cls, self.c['omni_pose_topic'], QOS_BE)
        self.pub_btn = self.create_publisher(self.btn_cls, self.c['omni_button_topic'], QOS_REL)
        self.create_subscription(ma.force_class(self.c['omni_force_msg_type']),
                                 self.c['omni_force_topic'], self._on_force, QOS_BE)

        self.t0 = time.monotonic()
        self.pressed = False
        self.t_change = self.t0
        self.max_f = 0.0
        self.bad_f = 0
        self.stopped = False
        self.create_timer(1.0 / self.c['rate_hz'], self._tick)
        self.create_timer(2.0, self._report)
        self.get_logger().warn('fake_omni ACTIVO: no lo uses con el driver real conectado.')

    def _tick(self):
        if self.stopped:
            return
        t = time.monotonic() - self.t0
        cyc = self.c['press_s'] + self.c['release_s']
        pressed = (t % cyc) < self.c['press_s']
        if pressed != self.pressed:
            self.pressed = pressed
            self.t_change = time.monotonic()
            self.get_logger().info(f'botón {"PULSADO" if pressed else "suelto"}')
        self._publish_button(pressed)   # se publica siempre (como un Joy periódico)

        de = self.c['dropout_every_s']
        if de > 0 and (t % de) > (de - self.c['dropout_len_s']):
            return  # simulamos que el driver deja de publicar la pose

        w = 2 * math.pi / self.c['period_s']
        r = self.c['radius_m']
        p = np.asarray(self.c['center'], dtype=float) + [r * math.cos(w * t) - r,
                                                         r * math.sin(w * t), 0.0]
        ang = math.radians(self.c['rot_amplitude_deg']) * math.sin(w * t)
        q = quat_from_axis_angle([0, 0, 1], ang)
        msg = ma.pose_to_msg(self.pose_cls, self.c['frame_id'], self.get_clock().now().to_msg(),
                             p * self.c['output_units_scale'], q)
        self.pub_pose.publish(msg)

    def _publish_button(self, pressed):
        m = self.btn_cls()
        if self.c['button_msg_type'] == 'Joy':
            m.header.stamp = self.get_clock().now().to_msg()
            m.buttons = [0] * (self.c['button_index'] + 1)
            m.buttons[self.c['button_index']] = 1 if pressed else 0
        else:
            m.data = bool(pressed)
        self.pub_btn.publish(m)

    def _on_force(self, msg):
        f = np.linalg.norm(ma.force_from_msg(msg))
        self.max_f = max(self.max_f, f)
        # 30 ms de margen tras soltar (latencia de un ciclo + DDS)
        if not self.pressed and f > 1e-9 and time.monotonic() - self.t_change > 0.03:
            self.bad_f += 1

    def _report(self):
        if self.count_publishers(self.c['omni_pose_topic']) > 1 and not self.stopped:
            self.stopped = True
            self.get_logger().error('Hay otro publicador de la pose del Omni (¿driver real?). '
                                    'fake_omni se detiene.')
        self.get_logger().info(f'max |F| recibida (2 s): {self.max_f:.3f} N')
        if self.bad_f:
            self.get_logger().error(f'{self.bad_f} mensajes de fuerza != 0 con el botón SUELTO')
        self.max_f = 0.0
        self.bad_f = 0


def main(args=None):
    rclpy.init(args=args)
    node = FakeOmni()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
