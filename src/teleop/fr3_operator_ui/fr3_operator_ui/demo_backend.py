"""Backend simulado para ensayar la interfaz sin robot ni ROS.

Teclas (solo en modo demostracion):
  C  pulsar / soltar el boton delantero del mando (clutch)
  G  abrir / cerrar la pinza
  M  cambiar modo de precision
  F  mantener pulsada: el robot empuja contra algo (sube la fuerza)
  K  cortar / recuperar la conexion con el robot
"""
import math
import random
import time

from fr3_operator_ui.model import Snapshot


class DemoBackend:
    demo = True

    def __init__(self):
        self.t0 = time.monotonic()
        self.s = Snapshot()
        self.s.omni_mode = "FINO"
        self.s.gripper_width = 0.078
        self.s.measured_p = (0.50, 0.0, 0.45)
        self.state = "DISARMED"
        self.reason = ""
        self.clutch = False
        self.pushing = False
        self.comm_cut = False
        self.force = 0.0
        self.vel = [0.0, 0.0, 0.0]
        self._replies = []
        self._last = self.t0
        self._grip_target = None

    # ---- teclas
    def key(self, k, pressed=True):
        if k == "C" and pressed:
            self.clutch = not self.clutch
        elif k == "G" and pressed:
            if self.state != "DISARMED" and not self.state.startswith("FAULT"):
                self._grip_target = 0.0 if self.s.gripper_width > 0.04 else 0.078
        elif k == "M" and pressed:
            self.s.omni_mode = "GRUESO" if self.s.omni_mode == "FINO" else "FINO"
            self.clutch = False
        elif k == "F":
            self.pushing = pressed
        elif k == "K" and pressed:
            self.comm_cut = not self.comm_cut

    # ---- API comun con RosBackend
    def request_enable(self, value):
        if self.comm_cut:
            self._replies.append(("enable_on" if value else "enable_off", False, "__no_service__"))
            return
        if value:
            self.state, self.reason = "WAITING_INPUT", ""
            self._replies.append(("enable_on", True, "armado"))
        else:
            self.state, self.reason = "DISARMED", "solicitado"
            self._replies.append(("enable_off", True, "desarmado"))

    def request_zero_bias(self):
        self.force = 0.0
        self._replies.append(("zero_bias", True, "ok"))

    def poll_replies(self):
        out, self._replies = self._replies, []
        return out

    def shutdown(self):
        pass

    def snapshot(self):
        now = time.monotonic()
        dt = min(now - self._last, 0.2)
        self._last = now
        el = now - self.t0
        s = self.s
        up = lambda delay: now if el > delay else None  # noqa: E731

        armed = self.state in ("WAITING_INPUT", "TRACKING", "HOLD_TIMEOUT")
        if armed and self.state == "WAITING_INPUT":
            self.state = "TRACKING"
        engaged = armed and self.clutch

        # movimiento suave aleatorio mientras "sigue la mano"
        if engaged:
            amp = 0.02 if s.omni_mode == "FINO" else 0.06
            for i in range(3):
                self.vel[i] = 0.9 * self.vel[i] + random.gauss(0, amp) * dt * 5
            p = [c + v * dt for c, v in zip(s.measured_p, self.vel)]
            p = [min(max(c, lo), hi) for c, lo, hi in zip(p, s.ws_min, s.ws_max)]
            s.measured_p = tuple(p)

        target = 13.0 if self.pushing else (0.3 + 0.2 * math.sin(el) if engaged else 0.15)
        self.force += (target - self.force) * min(1.0, dt * (1.5 if self.pushing else 4.0))
        if armed and self.force > s.force_limit:
            self.state, self.reason = "FAULT", "LIMITE_DE_FUERZA"

        if self._grip_target is not None:
            step = 0.05 * dt
            w = s.gripper_width
            w = min(w + step, self._grip_target) if self._grip_target > w \
                else max(w - step, self._grip_target)
            s.gripper_width = w
            if abs(w - self._grip_target) < 1e-4:
                self._grip_target = None

        s.omni_publishers = 1 if el > 0.5 else 0
        s.teleop_publishers = 1 if el > 1.0 else 0
        comm = (now - 10.0) if self.comm_cut else up(1.5)
        s.gate_status_t = comm
        s.gate_status = f"{self.state}:{self.reason}" if self.reason else self.state
        s.measured_t = None if self.comm_cut else up(2.0)
        s.controller_ready = el > 2.5 and not self.comm_cut
        s.contact_t = None if self.comm_cut else up(2.5)
        s.contact_force = self.force
        s.gripper_t = None if self.comm_cut else up(3.0)
        s.clutch_pressed = self.clutch
        s.omni_state = ("ENGAGED" if engaged else "HOLD") if el > 1.0 else "WAIT_DATA"
        s.omni_state_t = now
        return Snapshot(**s.__dict__)
