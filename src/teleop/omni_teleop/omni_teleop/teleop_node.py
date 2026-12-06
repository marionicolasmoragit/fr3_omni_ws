"""Nodo ROS 2 `omni_teleop`: Geomagic Touch/Omni -> FR3 (vía teleop_gate).

Responsabilidades del nodo (la lógica está en teleop_core.py):
  * Suscribirse al Omni (pose + botón) y al lado robot (measured_pose,
    haptic_wrench, status) guardando el dato y la hora MONÓTONA de llegada.
  * Un único temporizador a `publish_rate_hz` que llama a TeleopCore.step()
    y publica /teleop/target_pose_raw y la fuerza al Omni.
  * Apagado limpio: varios ceros de fuerza al Omni antes de salir.

Este nodo NUNCA llama a /teleop/teleop_gate/enable ni publica en topics de
CRISP / franka.
"""
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped, WrenchStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

from omni_teleop import msg_adapters as ma
from omni_teleop.teleop_core import TeleopCore, TeleopParams, rpy_to_matrix

# QoS -------------------------------------------------------------------------
# Objetivo al gate: exactamente lo pedido en el contrato.
QOS_TARGET = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST, depth=1,
                        durability=DurabilityPolicy.VOLATILE)
# Suscripciones "último valor": BEST_EFFORT es compatible con publicadores
# RELIABLE y BEST_EFFORT, así no hay incompatibilidad silenciosa de QoS.
QOS_LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1,
                        durability=DurabilityPolicy.VOLATILE)
# Botón: si es por eventos, perder el evento de "soltar" sería peligroso,
# por eso RELIABLE con cola (configurable si el driver publica BEST_EFFORT).
QOS_BUTTON_RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=10,
                                 durability=DurabilityPolicy.VOLATILE)
QOS_BUTTON_BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST, depth=10,
                           durability=DurabilityPolicy.VOLATILE)
# Publicadores hacia el Omni: RELIABLE es compatible con ambos tipos de sub.
QOS_FORCE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       durability=DurabilityPolicy.VOLATILE)


class OmniTeleopNode(Node):

    def __init__(self):
        super().__init__('omni_teleop')
        P = self._declare_params()
        self.cfg = P

        if P['omni_to_base_mode'] == 'matrix':
            R = np.asarray(P['omni_to_base_matrix'], dtype=float)
        elif P['omni_to_base_mode'] == 'rpy':
            rpy = P['omni_to_base_rpy']
            if len(rpy) != 3:
                raise ValueError('omni_to_base_rpy necesita 3 valores [r, p, y] en rad')
            R = rpy_to_matrix(*rpy)
        else:
            raise ValueError("omni_to_base_mode debe ser 'rpy' o 'matrix'")

        params = TeleopParams(
            position_scale=P['position_scale'], rot_scale=P['rot_scale'],
            orientation_mode=P['orientation_mode'], R_omni_to_base=R,
            units_scale=P['units_scale'], ema_alpha=P['ema_alpha'],
            force_rise_rate_nps=P['force_rise_rate_nps'],
            haptic_sign=P['haptic_sign'],
            omni_timeout_s=P['omni_timeout_s'],
            measured_timeout_s=P['measured_timeout_s'],
            wrench_timeout_s=P['wrench_timeout_s'],
            measured_jump_m=P['measured_jump_m'],
            measured_jump_rad=P['measured_jump_rad'],
            max_divergence_m=P['max_divergence_m'],
            max_divergence_rad=P['max_divergence_rad'],
            max_lin_speed_mps=P['max_lin_speed_mps'],
            max_ang_speed_radps=P['max_ang_speed_radps'],
            omni_max_abs_position_m=P['omni_max_abs_position_m'],
            status_timeout_s=P['status_timeout_s'],
            reindex_keep_m=P['reindex_keep_m'],
            reindex_keep_rad=P['reindex_keep_rad'],
            wrist_axis=np.asarray(P['wrist_axis'], dtype=float),
            wrist_signs=np.asarray(P['wrist_signs'], dtype=float),
            tilt_frame_rpy=np.asarray(P['tilt_frame_rpy'], dtype=float),
        )
        self.core = TeleopCore(params)   # valida y lanza ValueError si algo no cuadra

        # Parámetros congelados en ejecución: cambiar escala/rotación en caliente
        # con el robot enganchado provocaría un salto. Se reinicia el nodo.
        self.add_on_set_parameters_callback(self._reject_param_change)

        # ---- publicadores
        self.pub_target = self.create_publisher(PoseStamped, P['target_topic'], QOS_TARGET)
        self.force_cls = ma.force_class(P['omni_force_msg_type'])
        self.pub_force = None
        if P['force_output_enabled']:
            self.pub_force = self.create_publisher(self.force_cls, P['omni_force_topic'],
                                                   QOS_FORCE)
        self.pub_preview = self.create_publisher(Vector3Stamped, P['force_preview_topic'],
                                                 QOS_FORCE)

        self.pub_gripper = self.create_publisher(Empty, P['gripper_topic'], 10)

        # ---- suscripciones (callbacks mínimos: guardar y volver)
        self.create_subscription(ma.pose_class(P['omni_pose_msg_type']),
                                 P['omni_pose_topic'], self._on_omni_pose, QOS_LATEST)
        if P['orientation_mode'] == 'wrist':
            self.create_subscription(JointState, P['omni_joint_topic'], self._on_joints,
                                     QOS_LATEST)
        self.create_subscription(ma.button_class(P['button_msg_type']),
                                 P['omni_button_topic'], self._on_button,
                                 QOS_BUTTON_RELIABLE if P['button_qos_reliable']
                                 else QOS_BUTTON_BE)
        self.create_subscription(ma.button_class(P['button_msg_type']),
                                 P['omni_back_topic'], self._on_back,
                                 QOS_BUTTON_RELIABLE if P['button_qos_reliable']
                                 else QOS_BUTTON_BE)
        self.create_subscription(PoseStamped, P['measured_topic'], self._on_measured,
                                 QOS_LATEST)
        self.create_subscription(WrenchStamped, P['wrench_topic'], self._on_wrench,
                                 QOS_LATEST)
        self.create_subscription(String, P['status_topic'], self._on_status, QOS_LATEST)

        # ---- estado del nodo
        self.n = dict(omni=0, button=0, meas=0, wrench=0, tx=0, force_tx=0, rej=0)
        self._last_status = None
        self._last_state = None
        self._button_seen = False
        self._inhibited = False          # >1 publicador en el topic objetivo
        self._pub_checked = False
        self._last_force = np.zeros(3)
        self._last_preview = np.zeros(3)
        self._t_start = time.monotonic()
        self._t_stats = self._t_start

        # ---- temporizadores
        self.create_timer(1.0 / P['publish_rate_hz'], self._on_timer)
        self.create_timer(1.0, self._check_single_publisher)
        self.create_timer(P['log_period_s'], self._log_stats)

        self.get_logger().info(
            f'omni_teleop listo: {P["publish_rate_hz"]:.0f} Hz, escala={P["position_scale"]}, '
            f'orientación={P["orientation_mode"]}, R_omni->base=\n{np.round(R, 3)}')
        if self.pub_force is None:
            self.get_logger().warn(
                'force_output_enabled=false: NO se envía fuerza al Omni. Fuerza calculada '
                f'visible en {P["force_preview_topic"]} (comprobar el signo antes de activar).')
        self.get_logger().info('Este nodo NO arma el gate. El operador lo arma a mano.')

    # ------------------------------------------------------------------ params
    def _declare_params(self):
        d = {
            # topics del Omni [VERIFICAR con `ros2 topic list -t` en el contenedor]
            'omni_pose_topic': '/arm/measured_cp',
            'omni_pose_msg_type': 'PoseStamped',
            'omni_button_topic': '/arm/button1',
            'button_msg_type': 'Joy',
            'button_index': 0,
            'button_invert': False,
            'button_qos_reliable': True,
            'omni_back_topic': '/arm/back',
            'gripper_topic': '/teleop/gripper_toggle',
            'omni_force_topic': '/arm/servo_cf',
            'omni_force_msg_type': 'WrenchStamped',
            'omni_force_frame_id': '',
            'force_output_enabled': False,
            'force_preview_topic': '/omni_teleop/force_preview',
            # contrato con el robot
            'target_topic': '/teleop/target_pose_raw',
            'measured_topic': '/teleop/measured_pose',
            'wrench_topic': '/teleop/haptic_wrench',
            'status_topic': '/teleop/status',
            'robot_base_frame': 'fr3_link0',
            # mapeo
            'publish_rate_hz': 200.0,
            'position_scale': 0.3,
            'rot_scale': 0.5,
            'orientation_mode': 'fixed',
            'wrist_axis': [0.0, 0.0, -1.0],
            'omni_joint_topic': '/arm/measured_js',
            'wrist_joint_names': ['yaw', 'pitch', 'roll'],
            'wrist_signs': [1.0, 1.0, 1.0],
            'tilt_frame_rpy': [0.0, 1.5707963, 0.0],
            'omni_to_base_mode': 'rpy',
            'omni_to_base_rpy': [0.0, 0.0, 0.0],
            'omni_to_base_matrix': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            'units_scale': 1.0,
            'ema_alpha': 1.0,
            # fuerza
            'force_rise_rate_nps': 5.0,
            'haptic_sign': 1.0,
            # seguridad
            'omni_timeout_s': 0.05,
            'measured_timeout_s': 0.3,
            'wrench_timeout_s': 0.2,
            'measured_jump_m': 0.05,
            'measured_jump_rad': 0.35,
            'max_divergence_m': 0.05,
            'max_divergence_rad': 0.35,
            'status_timeout_s': 0.5,
            'reindex_keep_m': 0.02,
            'reindex_keep_rad': 0.175,
            'max_lin_speed_mps': 0.10,
            'max_ang_speed_radps': 0.5,
            'omni_max_abs_position_m': 0.5,
            'check_single_publisher': True,
            'shutdown_zero_count': 10,
            'log_period_s': 5.0,
        }
        out = {}
        for k, v in d.items():
            self.declare_parameter(k, v)
            out[k] = self.get_parameter(k).value
        if out['publish_rate_hz'] <= 0 or out['log_period_s'] <= 0:
            raise ValueError('publish_rate_hz y log_period_s deben ser > 0')
        return out

    def _reject_param_change(self, params):
        return SetParametersResult(
            successful=False,
            reason='omni_teleop: parámetros congelados por seguridad; reinicia el nodo')

    # ------------------------------------------------------------------ callbacks
    def _on_omni_pose(self, msg):
        self.n['omni'] += 1
        _, p, q = ma.pose_from_msg(msg)
        err = self.core.update_omni(p, q, time.monotonic())
        if err:
            self.n['rej'] += 1
            self.get_logger().warn(f'Omni rechazado: {err}', throttle_duration_sec=1.0)

    def _on_joints(self, msg):
        names = self.cfg['wrist_joint_names']
        values = dict(zip(msg.name, msg.position))
        if not all(n in values for n in names):
            self.n['rej'] += 1
            self.get_logger().warn(f'{self.cfg["omni_joint_topic"]} no trae las articulaciones '
                                   f'{list(names)}', throttle_duration_sec=2.0)
            return
        err = self.core.update_wrist([values[n] for n in names], time.monotonic())
        if err:
            self.n['rej'] += 1
            self.get_logger().warn(err, throttle_duration_sec=1.0)

    def _on_button(self, msg):
        self.n['button'] += 1
        pressed = ma.button_from_msg(msg, self.cfg['button_index'])
        if pressed is None:
            # Botón desconocido -> tratarlo como SUELTO (fallo seguro)
            pressed = False
            self.get_logger().warn(
                f'El mensaje de botón no tiene índice {self.cfg["button_index"]}',
                throttle_duration_sec=2.0)
        elif self.cfg['button_invert']:
            pressed = not pressed
        self._button_seen = True
        self.core.update_button(pressed, time.monotonic())

    def _on_back(self, msg):
        pressed = ma.button_from_msg(msg, self.cfg['button_index'])
        if pressed is None:
            self.get_logger().warn(
                f'El mensaje del segundo botón no tiene índice {self.cfg["button_index"]}',
                throttle_duration_sec=2.0)
            return
        if self.cfg['button_invert']:
            pressed = not pressed
        if self.core.update_back(pressed, time.monotonic()) and not self._inhibited:
            self.pub_gripper.publish(Empty())    # el gate decide en el robot si está armado
            self.get_logger().info('Pinza: orden de abrir/cerrar enviada')

    def _on_measured(self, msg):
        self.n['meas'] += 1
        if msg.header.frame_id != self.cfg['robot_base_frame']:
            self.n['rej'] += 1
            self.get_logger().warn(
                f'measured_pose en frame "{msg.header.frame_id}" != '
                f'"{self.cfg["robot_base_frame"]}" -> ignorado', throttle_duration_sec=2.0)
            return
        _, p, q = ma.pose_from_msg(msg)
        err = self.core.update_measured(p, q, time.monotonic())
        if err:
            self.n['rej'] += 1
            self.get_logger().warn(err, throttle_duration_sec=1.0)

    def _on_wrench(self, msg):
        self.n['wrench'] += 1
        if msg.header.frame_id != self.cfg['robot_base_frame']:
            self.n['rej'] += 1
            self.get_logger().warn(
                f'haptic_wrench en frame "{msg.header.frame_id}" -> ignorado',
                throttle_duration_sec=2.0)
            return
        f = msg.wrench.force
        err = self.core.update_wrench([f.x, f.y, f.z], time.monotonic())
        if err:
            self.n['rej'] += 1
            self.get_logger().warn(err, throttle_duration_sec=1.0)

    def _on_status(self, msg):
        # El núcleo lo usa para saber si el gate está armado.
        self.core.update_status(msg.data, time.monotonic())
        if msg.data != self._last_status:
            self._last_status = msg.data
            self.get_logger().info(f'[gate] {msg.data}')

    # ------------------------------------------------------------------ timer
    def _on_timer(self):
        now = time.monotonic()
        res = self.core.step(now)
        for ev in res.events:
            # Eventos normales (clutch, recuperación) a INFO; el resto a WARN.
            if ev.startswith(('Clutch', 'Datos frescos', 'Gate armado')):
                self.get_logger().info(ev)
            else:
                self.get_logger().warn(ev)
        if res.state != self._last_state:
            self.get_logger().info(f'Estado: {res.state.value}')
            self._last_state = res.state

        stamp = self.get_clock().now().to_msg()
        can_publish = self._pub_checked and not self._inhibited
        if res.publish_target and can_publish:
            self.pub_target.publish(ma.pose_to_msg(PoseStamped, self.cfg['robot_base_frame'],
                                                   stamp, res.target_p, res.target_q))
            self.n['tx'] += 1

        force = res.force_omni if can_publish else np.zeros(3)
        self._last_force = force
        self._last_preview = res.force_preview
        self.pub_preview.publish(ma.force_to_msg(Vector3Stamped, self.cfg['omni_force_frame_id'],
                                                 stamp, res.force_preview))
        if self.pub_force is not None:
            self.pub_force.publish(ma.force_to_msg(self.force_cls,
                                                   self.cfg['omni_force_frame_id'], stamp, force))
            self.n['force_tx'] += 1

        self.get_logger().debug(
            f'st={res.state.value} pub={res.publish_target} '
            f'p={None if res.target_p is None else np.round(res.target_p, 4).tolist()} '
            f'F={np.round(force, 3).tolist()}', throttle_duration_sec=0.2)

    def _check_single_publisher(self):
        if not self.cfg['check_single_publisher']:
            self._pub_checked = True
            return
        n = self.count_publishers(self.cfg['target_topic'])   # incluye el nuestro
        self._pub_checked = True
        if n > 1 and not self._inhibited:
            self._inhibited = True    # enclavado hasta reiniciar el nodo
            self.get_logger().error(
                f'{n} publicadores en {self.cfg["target_topic"]} (debe haber 1). '
                'Dejo de publicar objetivo y fuerza HASTA REINICIAR. ¿fake o 2º nodo?')

    def _log_stats(self):
        now = time.monotonic()
        dt = max(1e-6, now - self._t_stats)
        self._t_stats = now
        rates = {k: v / dt for k, v in self.n.items() if k != 'rej'}
        self.get_logger().info(
            f'[{self.core.state.value}] in: omni {rates["omni"]:.0f} Hz, measured '
            f'{rates["meas"]:.0f} Hz, wrench {rates["wrench"]:.0f} Hz, botón '
            f'{self.n["button"]} msgs | out: objetivo {rates["tx"]:.0f} Hz, fuerza '
            f'{rates["force_tx"]:.0f} Hz | '
            f'clutch={"PULSADO" if self.core.button_pressed else "suelto"} '
            f'| F_omni={np.round(self._last_force, 2).tolist()} N '
            f'(preview {np.linalg.norm(self._last_preview):.2f} N) | rechazados {self.n["rej"]}'
            + (' | INHIBIDO' if self._inhibited else ''))
        if not self._button_seen and now - self._t_start > 3.0:
            self.get_logger().warn(f'Sin mensajes de botón en {self.cfg["omni_button_topic"]} '
                                   '(¿topic/tipo/QoS?). El clutch se considera suelto.')
        for k in self.n:
            self.n[k] = 0

    # ------------------------------------------------------------------ apagado
    def send_zero_force(self):
        """Varios ceros al Omni. Solo se usa al cerrar (fuera del temporizador)."""
        if self.pub_force is None:
            return
        for _ in range(int(self.cfg['shutdown_zero_count'])):
            self.pub_force.publish(ma.force_to_msg(
                self.force_cls, self.cfg['omni_force_frame_id'],
                self.get_clock().now().to_msg(), np.zeros(3)))
            # Pausa corta para que DDS entregue cada mensaje. Está en el
            # camino de apagado, NO en el hilo del temporizador.
            time.sleep(0.005)


def _raise_keyboard_interrupt(signum, frame):
    # Solo cuenta la primera señal: una segunda (p. ej. Ctrl-C del terminal más la
    # que reenvía ros2 launch) cortaría el envío de fuerza cero.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # Desactivamos el manejador de señales de rclpy para que Ctrl-C no
    # invalide el contexto antes de poder mandar los ceros de fuerza.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)   # docker stop / launch

    node = None
    try:
        node = OmniTeleopNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                if rclpy.ok():
                    node.get_logger().info('Apagando: envío fuerza cero al Omni')
                    node.send_zero_force()
            except Exception as e:  # noqa: BLE001 - en apagado no se puede hacer más
                print(f'[omni_teleop] error enviando ceros: {e}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
