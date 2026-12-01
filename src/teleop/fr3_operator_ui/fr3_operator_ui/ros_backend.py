"""Conexion con ROS 2: escucha la teleoperacion y llama a los servicios del gate.

Corre rclpy en un hilo aparte. La interfaz (hilo de Qt) solo:
  - lee snapshot() a ~10 Hz
  - llama a request_enable() / request_zero_bias()
  - recoge las respuestas con poll_replies()

No publica en ningun topic de control: solo usa los servicios que ya usaba el
operador a mano (/teleop_gate/enable y /wrench_feedback/zero_bias).
"""
import copy
import math
import queue
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from fr3_operator_ui.model import Snapshot, parse_omni_health, parse_omni_log

QOS_LATEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1,
                        durability=DurabilityPolicy.VOLATILE)
QOS_BUTTON = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST, depth=10,
                        durability=DurabilityPolicy.VOLATILE)
QOS_ROSOUT = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST, depth=100,
                        durability=DurabilityPolicy.VOLATILE)

SERVICE_TIMEOUT_S = 3.0


class OperatorUiNode(Node):
    def __init__(self):
        super().__init__("operator_ui")
        d = self.declare_parameter
        d("status_topic", "/teleop/status")
        d("measured_topic", "/teleop/measured_pose")
        d("contact_topic", "/teleop/contact_wrench")
        d("gripper_topic", "/franka_gripper/joint_states")
        d("omni_pose_topic", "/arm/measured_cp")
        d("omni_clutch_topic", "/arm/front")
        d("target_topic", "/teleop/target_pose_raw")
        d("controller_topic", "/target_pose")
        d("omni_node_name", "omni_teleop")
        d("gate_node", "/teleop_gate")
        d("zero_bias_service", "/wrench_feedback/zero_bias")
        # Valores por defecto (si no se pueden leer del gate) y escalas de omni_teleop.yaml
        d("force_limit_n", 10.0)
        d("workspace_min", [0.20, -0.60, 0.15])
        d("workspace_max", [0.80, 0.60, 1.00])
        d("gripper_open_width_m", 0.078)
        d("fine_position_scale", 0.3)
        d("position_scale", 1.0)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        self._lock = threading.Lock()
        self._s = Snapshot(
            force_limit=float(gp("force_limit_n")),
            ws_min=tuple(float(x) for x in gp("workspace_min")),
            ws_max=tuple(float(x) for x in gp("workspace_max")),
            open_width=float(gp("gripper_open_width_m")),
            fine_scale=float(gp("fine_position_scale")),
            coarse_scale=float(gp("position_scale")),
        )
        self.replies = queue.Queue()
        self.target_topic = gp("target_topic")
        self.controller_topic = gp("controller_topic")
        self.omni_node = gp("omni_node_name")
        self.omni_pose_topic = gp("omni_pose_topic")
        gate = gp("gate_node").rstrip("/")

        self.create_subscription(String, gp("status_topic"), self._on_status, QOS_LATEST)
        self.create_subscription(PoseStamped, gp("measured_topic"), self._on_measured, QOS_LATEST)
        self.create_subscription(WrenchStamped, gp("contact_topic"), self._on_contact, QOS_LATEST)
        self.create_subscription(JointState, gp("gripper_topic"), self._on_gripper, QOS_LATEST)
        self.create_subscription(Joy, gp("omni_clutch_topic"), self._on_clutch, QOS_BUTTON)
        self.create_subscription(Log, "/rosout", self._on_rosout, QOS_ROSOUT)

        self.enable_cli = self.create_client(SetBool, f"{gate}/enable")
        self.zero_cli = self.create_client(Trigger, gp("zero_bias_service"))
        self.param_cli = self.create_client(GetParameters, f"{gate}/get_parameters")
        self._params_loaded = False
        self._params_pending = False

        # El driver del Omni publica a ~500 Hz: no se escucha. Crear y destruir
        # suscripciones periodicamente tambien se evita (puede cortar los datos).
        self.create_timer(1.0, self._slow_checks)

    # ------------------------------------------------------------------ API para Qt
    def snapshot(self) -> Snapshot:
        with self._lock:
            return copy.copy(self._s)

    def request_enable(self, value: bool):
        self._call(self.enable_cli, SetBool.Request(data=value),
                   "enable_on" if value else "enable_off")

    def request_zero_bias(self):
        self._call(self.zero_cli, Trigger.Request(), "zero_bias")

    # ------------------------------------------------------------------ internos
    def _call(self, client, request, kind):
        if not client.wait_for_service(timeout_sec=0.5):
            self.replies.put((kind, False, "__no_service__"))
            return
        fut = client.call_async(request)
        done = threading.Event()

        def on_done(f):
            done.set()
            try:
                r = f.result()
                self.replies.put((kind, bool(r.success), r.message))
            except Exception as exc:  # noqa: BLE001
                self.replies.put((kind, False, str(exc)))
        fut.add_done_callback(on_done)

        def watchdog():
            if not done.wait(SERVICE_TIMEOUT_S):
                self.replies.put((kind, False, "__timeout__"))
        threading.Thread(target=watchdog, daemon=True).start()

    def _set(self, **kw):
        with self._lock:
            for k, v in kw.items():
                setattr(self._s, k, v)

    def _on_status(self, msg):
        self._set(gate_status=msg.data, gate_status_t=time.monotonic())

    def _on_measured(self, msg):
        p = msg.pose.position
        v = (p.x, p.y, p.z)
        if all(math.isfinite(c) for c in v):
            self._set(measured_p=v, measured_t=time.monotonic())

    def _on_contact(self, msg):
        f = msg.wrench.force
        n = math.sqrt(f.x ** 2 + f.y ** 2 + f.z ** 2)
        if math.isfinite(n):
            self._set(contact_force=n, contact_t=time.monotonic())

    def _on_gripper(self, msg):
        if len(msg.position) >= 2:
            self._set(gripper_width=msg.position[0] + msg.position[1],
                      gripper_t=time.monotonic())

    def _on_clutch(self, msg):
        if msg.buttons:
            self._set(clutch_pressed=bool(msg.buttons[0]))

    def _on_rosout(self, msg):
        if msg.name.split(".")[-1] != self.omni_node:
            return
        state, mode = parse_omni_log(msg.msg)
        kw = {}
        if state:
            kw.update(omni_state=state, omni_state_t=time.monotonic())
        if mode:
            kw["omni_mode"] = mode
        rate, inhibited = parse_omni_health(msg.msg)
        if rate is not None:
            kw.update(omni_rate=rate, omni_rate_t=time.monotonic())
        if inhibited is not None:
            kw["omni_inhibited"] = inhibited
        if kw:
            self._set(**kw)

    def _slow_checks(self):
        # quien publica/escucha (no depende de ver nombres de nodos entre Humble y Jazzy)
        teleop = self.count_publishers(self.target_topic)
        if teleop == 0:              # sin programa del mando no queda ningun bloqueo vigente
            self._set(omni_inhibited=False)
        self._set(teleop_publishers=teleop,
                  omni_publishers=self.count_publishers(self.omni_pose_topic),
                  controller_ready=self.count_subscribers(self.controller_topic) > 0)
        if not self._params_loaded and not self._params_pending \
                and self.param_cli.service_is_ready():
            self._params_pending = True
            req = GetParameters.Request(names=["workspace_min", "workspace_max", "force_limit_n"])
            self.param_cli.call_async(req).add_done_callback(self._on_params)

    def _on_params(self, fut):
        self._params_pending = False
        try:
            vals = fut.result().values
            lo = tuple(vals[0].double_array_value)
            hi = tuple(vals[1].double_array_value)
            lim = vals[2].double_value
        except Exception:  # noqa: BLE001
            return
        kw = {}
        if len(lo) == 3 and len(hi) == 3:
            kw.update(ws_min=lo, ws_max=hi)
        if lim > 0:
            kw["force_limit"] = lim
        self._set(**kw)
        self._params_loaded = True
        self.get_logger().info(f"Configuración del gate leída: caja {lo}..{hi}, límite {lim} N")


class RosBackend:
    """Envuelve el nodo y su hilo."""

    demo = False

    def __init__(self, args=None):
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        self.node = OperatorUiNode()
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001 - se cierra con la ventana
            pass

    def snapshot(self):
        return self.node.snapshot()

    def request_enable(self, value):
        threading.Thread(target=self.node.request_enable, args=(value,), daemon=True).start()

    def request_zero_bias(self):
        threading.Thread(target=self.node.request_zero_bias, daemon=True).start()

    def poll_replies(self):
        out = []
        while True:
            try:
                out.append(self.node.replies.get_nowait())
            except queue.Empty:
                return out

    def shutdown(self):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()
