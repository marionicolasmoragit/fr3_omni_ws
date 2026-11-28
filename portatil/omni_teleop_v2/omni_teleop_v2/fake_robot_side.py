"""`fake_robot_side`: imita el lado robot (gate + wrench_feedback) en el DOMINIO 10.

SOLO para banco de pruebas sin robot y SIN domain_bridge: publica en los
mismos topics que el bridge (/teleop/measured_pose, /teleop/haptic_wrench,
/teleop/status). Si los dos corren a la vez habrá 2 publicadores -> se
detecta y este nodo se detiene.

Modelo (muy simple, no es el gate real):
  * measured_pose sigue al objetivo con primer orden (tau) y límite 0.10 m/s.
  * Pared virtual horizontal en z = wall_z: si el efector baja de ahí, la
    fuerza externa sobre el robot es +k·penetración en z (empuja hacia
    arriba). Luego zona muerta 0.5 N, escala 0.1, saturación 1.5 N.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from omni_teleop_v2 import msg_adapters as ma
from omni_teleop_v2.teleop_core import normalize_quat, quat_slerp, saturate_norm

QOS_REL1 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                      depth=1, durability=DurabilityPolicy.VOLATILE)


class FakeRobotSide(Node):

    def __init__(self):
        super().__init__('fake_robot_side')
        d = {
            'target_topic': '/teleop/target_pose_raw',
            'measured_topic': '/teleop/measured_pose',
            'wrench_topic': '/teleop/haptic_wrench',
            'status_topic': '/teleop/status',
            'frame_id': 'fr3_link0',
            'rate_hz': 100.0,
            'initial_position': [0.4, 0.0, 0.3],
            'initial_orientation_xyzw': [1.0, 0.0, 0.0, 0.0],
            'tau_s': 0.1,
            'max_speed_mps': 0.10,
            'wall_z': 0.28,
            'wall_k_npm': 300.0,
            'deadzone_n': 0.5,
            'scale': 0.1,
            'saturation_n': 1.5,
        }
        for k, v in d.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in d}
        self.p = np.asarray(self.c['initial_position'], dtype=float)
        self.q = normalize_quat(self.c['initial_orientation_xyzw'])
        self.tp, self.tq = self.p.copy(), self.q.copy()
        self.t_last = time.monotonic()
        self.stopped = False

        self.create_subscription(PoseStamped, self.c['target_topic'], self._on_target, QOS_REL1)
        self.pub_meas = self.create_publisher(PoseStamped, self.c['measured_topic'], QOS_REL1)
        self.pub_wr = self.create_publisher(WrenchStamped, self.c['wrench_topic'], QOS_REL1)
        self.pub_st = self.create_publisher(String, self.c['status_topic'], QOS_REL1)
        self.create_timer(1.0 / self.c['rate_hz'], self._tick)
        self.create_timer(1.0, self._slow)
        self.create_timer(0.1, self._status)
        self.get_logger().warn('fake_robot_side ACTIVO: solo banco de pruebas, SIN domain_bridge.')

    def _on_target(self, msg):
        _, p, q = ma.pose_from_msg(msg)
        qn = normalize_quat(q)
        if qn is not None and np.all(np.isfinite(p)):
            self.tp, self.tq = np.asarray(p, dtype=float), qn

    def _tick(self):
        if self.stopped:
            return
        now = time.monotonic()
        dt = min(0.05, now - self.t_last)
        self.t_last = now
        a = min(1.0, dt / self.c['tau_s'])
        step = (self.tp - self.p) * a
        n = np.linalg.norm(step)
        vmax = self.c['max_speed_mps'] * dt
        if n > vmax:
            step *= vmax / n
        self.p = self.p + step
        self.q = quat_slerp(self.q, self.tq, a)
        stamp = self.get_clock().now().to_msg()
        self.pub_meas.publish(ma.pose_to_msg(PoseStamped, self.c['frame_id'], stamp,
                                             self.p, self.q))
        # Pared: la "medida" se queda en la superficie, la fuerza viene del objetivo
        pen = self.c['wall_z'] - self.tp[2]
        f_ext = np.array([0.0, 0.0, self.c['wall_k_npm'] * pen if pen > 0 else 0.0])
        if self.p[2] < self.c['wall_z']:
            self.p[2] = self.c['wall_z']
        mag = np.linalg.norm(f_ext)
        f = np.zeros(3) if mag < self.c['deadzone_n'] else f_ext * self.c['scale']
        f = saturate_norm(f, self.c['saturation_n'])
        w = WrenchStamped()
        w.header.stamp = stamp
        w.header.frame_id = self.c['frame_id']
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (float(v) for v in f)
        self.pub_wr.publish(w)

    def _slow(self):
        for t in (self.c['measured_topic'], self.c['wrench_topic']):
            if self.count_publishers(t) > 1 and not self.stopped:
                self.stopped = True
                self.get_logger().error(f'Otro publicador en {t} (¿domain_bridge?). Me detengo.')

    def _status(self):
        # El robot simulado siempre sigue: se anuncia como gate armado
        if not self.stopped:
            self.pub_st.publish(String(data='TRACKING:banco de pruebas'))


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobotSide()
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
