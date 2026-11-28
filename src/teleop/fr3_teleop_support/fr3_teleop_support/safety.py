"""Logica de seguridad SIN dependencias de ROS, para poder probarla con unittest.

Contiene:
  - utilidades de vectores y cuaterniones (x, y, z, w)
  - TeleopGateCore: maquina de estados que filtra la pose objetivo antes de
    pasarla al controlador de impedancia (caja de trabajo, limite de inclinacion,
    limite de velocidad, limite de adelanto, vigilante, fuerza maxima)
  - WrenchProcessor: filtrado y escalado de la fuerza externa para el haptico
"""
import math
from dataclasses import dataclass

# ---------------------------------------------------------------- vectores


def is_finite_seq(seq):
    return all(math.isfinite(c) for c in seq)


def v_sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def v_add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def v_scale(a, s):
    return tuple(x * s for x in a)


def v_norm(a):
    return math.sqrt(sum(x * x for x in a))


def clamp_box(p, lo, hi):
    return tuple(min(max(c, l), h) for c, l, h in zip(p, lo, hi))


def inside_box(p, lo, hi):
    return all(l <= c <= h for c, l, h in zip(p, lo, hi))


def move_towards(p_from, p_to, max_dist):
    """Mueve p_from hacia p_to como mucho max_dist."""
    d = v_sub(p_to, p_from)
    n = v_norm(d)
    if n <= max_dist or n < 1e-12:
        return tuple(p_to)
    return v_add(p_from, v_scale(d, max_dist / n))


# ------------------------------------------------------------- cuaterniones


def q_normalize(q):
    if len(q) != 4 or not is_finite_seq(q):
        raise ValueError("cuaternion no valido")
    n = v_norm(q)
    if n < 1e-6:
        raise ValueError("cuaternion nulo")
    return tuple(c / n for c in q)


def q_conj(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_angle(a, b):
    """Angulo minimo [rad] entre dos orientaciones unitarias."""
    r = q_mul(q_conj(a), b)
    v = math.sqrt(r[0] ** 2 + r[1] ** 2 + r[2] ** 2)
    return 2.0 * math.atan2(v, abs(r[3]))


def q_slerp(a, b, t):
    d = sum(x * y for x, y in zip(a, b))
    if d < 0.0:
        b = tuple(-c for c in b)
        d = -d
    if d > 0.9995:
        return q_normalize(tuple(x + t * (y - x) for x, y in zip(a, b)))
    theta0 = math.acos(min(1.0, d))
    sin0 = math.sin(theta0)
    s0 = math.cos(theta0 * t) - d * math.sin(theta0 * t) / sin0
    s1 = math.sin(theta0 * t) / sin0
    return q_normalize(tuple(s0 * x + s1 * y for x, y in zip(a, b)))


def q_rotate_towards(a, b, max_angle):
    """Gira a hacia b como mucho max_angle [rad] por el camino corto."""
    ang = q_angle(a, b)
    if ang <= max_angle or ang < 1e-9:
        return tuple(b)
    return q_slerp(a, b, max_angle / ang)


def q_rotate_vec(q, v):
    """Rota el vector v con el cuaternion unitario q."""
    qv = (v[0], v[1], v[2], 0.0)
    r = q_mul(q_mul(q, qv), q_conj(q))
    return (r[0], r[1], r[2])


# ------------------------------------------------------------ gate de pose


@dataclass
class GateLimits:
    ws_min: tuple = (0.25, -0.30, 0.15)  # caja de trabajo en el marco base [m]
    ws_max: tuple = (0.65, 0.30, 0.65)
    max_lin_speed: float = 0.10  # m/s
    max_ang_speed: float = 0.5  # rad/s
    max_tilt: float = math.radians(30.0)  # respecto a la orientacion al armar
    max_lead_lin: float = 0.02  # m, adelanto maximo del objetivo sobre la pose medida
    max_lead_ang: float = math.radians(10.0)
    input_timeout: float = 0.10  # s sin mensajes -> mantener posicion
    measured_timeout: float = 0.30  # s sin pose medida -> fallo
    force_limit: float = 0.0  # N, 0 = desactivado
    wrench_timeout: float = 0.30  # s sin fuerza -> fallo (si force_limit > 0)


class TeleopGateCore:
    """Filtra la pose objetivo del teleop. No sabe nada de ROS.

    Estados: DISARMED, WAITING_INPUT, TRACKING, HOLD_TIMEOUT, FAULT.
    Se arranca desarmado y hay que llamar a arm() explicitamente.
    """

    DISARMED = "DISARMED"
    WAITING = "WAITING_INPUT"
    TRACKING = "TRACKING"
    HOLD = "HOLD_TIMEOUT"
    FAULT = "FAULT"

    def __init__(self, limits=None):
        self.lim = limits or GateLimits()
        self.armed = False
        self.state = self.DISARMED
        self.reason = ""
        self.cmd_p = None
        self.cmd_q = None
        self.ref_q = None
        self.in_p = None
        self.in_q = None
        self.last_in_t = None
        self.meas_p = None
        self.meas_q = None
        self.meas_t = None
        self.force_norm = 0.0
        self.force_t = None

    # ---- entradas
    def set_measured(self, p, q, t):
        if is_finite_seq(p) and is_finite_seq(q):
            self.meas_p = tuple(p)
            self.meas_q = q_normalize(q)
            self.meas_t = t

    def set_force(self, force_norm, t):
        if math.isfinite(force_norm):
            self.force_norm = force_norm
            self.force_t = t

    def push_input(self, p, q, t):
        """Devuelve None si se acepta o un texto con el motivo del rechazo."""
        if len(p) != 3 or not is_finite_seq(p):
            return "posicion no valida"
        try:
            qn = q_normalize(q)
        except ValueError as exc:
            return str(exc)
        self.in_p = tuple(p)
        self.in_q = qn
        self.last_in_t = t
        return None

    def measured_fresh(self, now):
        return self.meas_t is not None and (now - self.meas_t) <= self.lim.measured_timeout

    def _force_fresh(self, now):
        return self.force_t is not None and (now - self.force_t) <= self.lim.wrench_timeout

    # ---- armado
    def arm(self, now):
        if not self.measured_fresh(now):
            return False, "no hay pose medida reciente"
        if not inside_box(self.meas_p, self.lim.ws_min, self.lim.ws_max):
            return False, "la pose actual esta fuera de la caja de trabajo"
        if self.lim.force_limit > 0.0 and not self._force_fresh(now):
            return False, "limite de fuerza activo pero no llega la fuerza medida"
        self.cmd_p, self.cmd_q = self.meas_p, self.meas_q
        self.ref_q = self.meas_q
        self.last_in_t = None  # exige un mensaje nuevo despues de armar
        self.armed = True
        self.state = self.WAITING
        self.reason = ""
        return True, "armado"

    def _freeze(self, now):
        if self.measured_fresh(now):
            self.cmd_p, self.cmd_q = self.meas_p, self.meas_q

    def disarm(self, now, reason="solicitado"):
        self._freeze(now)
        self.armed = False
        self.state = self.DISARMED
        self.reason = reason

    def _fault(self, now, reason):
        self._freeze(now)
        self.armed = False
        self.state = self.FAULT
        self.reason = reason

    # ---- ciclo
    def step(self, now, dt):
        """Devuelve (p, q) a publicar o None si todavia no hay nada que publicar."""
        if self.cmd_p is None:
            return None
        if not self.armed:
            return self.cmd_p, self.cmd_q

        if not self.measured_fresh(now):
            self._fault(now, "POSE_MEDIDA_CADUCADA")
            return self.cmd_p, self.cmd_q

        if self.lim.force_limit > 0.0:
            if not self._force_fresh(now):
                self._fault(now, "FUERZA_CADUCADA")
                return self.cmd_p, self.cmd_q
            if self.force_norm > self.lim.force_limit:
                self._fault(now, "LIMITE_DE_FUERZA")
                return self.cmd_p, self.cmd_q

        fresh = self.last_in_t is not None and (now - self.last_in_t) <= self.lim.input_timeout
        if not fresh:
            if self.state == self.TRACKING:
                self.cmd_p, self.cmd_q = self.meas_p, self.meas_q
                self.state = self.HOLD
            return self.cmd_p, self.cmd_q

        if self.state != self.TRACKING:
            # (re)enganche: se continua desde donde esta el robot
            self.cmd_p, self.cmd_q = self.meas_p, self.meas_q
            self.state = self.TRACKING

        dt = min(max(dt, 0.0), 0.05)
        des_p = clamp_box(self.in_p, self.lim.ws_min, self.lim.ws_max)
        des_q = q_rotate_towards(self.ref_q, self.in_q, self.lim.max_tilt)

        new_p = move_towards(self.cmd_p, des_p, self.lim.max_lin_speed * dt)
        new_q = q_rotate_towards(self.cmd_q, des_q, self.lim.max_ang_speed * dt)

        # el objetivo no se aleja mas de max_lead de la pose medida (acota la fuerza)
        new_p = move_towards(self.meas_p, new_p, self.lim.max_lead_lin)
        new_q = q_rotate_towards(self.meas_q, new_q, self.lim.max_lead_ang)

        self.cmd_p, self.cmd_q = new_p, new_q
        return self.cmd_p, self.cmd_q

    def status_text(self):
        return f"{self.state}:{self.reason}" if self.reason else self.state


# ------------------------------------------------------- fuerza para el haptico


class LowPass:
    """Filtro paso bajo de primer orden para vectores."""

    def __init__(self, cutoff_hz):
        self.fc = cutoff_hz
        self.y = None

    def reset(self):
        self.y = None

    def update(self, x, dt):
        if self.y is None or self.fc <= 0.0:
            self.y = list(x)
            return tuple(self.y)
        rc = 1.0 / (2.0 * math.pi * self.fc)
        a = max(dt, 1e-6) / (max(dt, 1e-6) + rc)
        self.y = [yi + a * (xi - yi) for yi, xi in zip(self.y, x)]
        return tuple(self.y)


class WrenchProcessor:
    """Quita el sesgo, filtra y prepara la fuerza para el haptico.

    feed() devuelve (contact, haptic), ambos de 6 componentes:
      contact: fuerza fisica en N tras quitar sesgo y filtrar (para el vigilante)
      haptic:  fuerza escalada, con zona muerta y saturada (para el Omni)
    """

    def __init__(self, lpf_hz=20.0, deadband_n=0.5, scale=0.1, max_force_n=1.5,
                 sign=1.0, publish_torque=False):
        self.lpf = LowPass(lpf_hz)
        self.deadband = deadband_n
        self.scale = scale
        self.max_force = max_force_n
        self.sign = sign
        self.publish_torque = publish_torque
        self.bias = [0.0] * 6
        self.zeroing = False
        self._zsum = [0.0] * 6
        self._zn = 0
        self._zt = 0.0
        self._zdur = 1.0

    def begin_zeroing(self, duration_s=1.0):
        self.zeroing = True
        self._zsum = [0.0] * 6
        self._zn = 0
        self._zt = 0.0
        self._zdur = max(duration_s, 0.1)

    def feed(self, wrench6, dt):
        if len(wrench6) != 6 or not is_finite_seq(wrench6):
            return None
        if self.zeroing:
            self._zsum = [s + w for s, w in zip(self._zsum, wrench6)]
            self._zn += 1
            self._zt += dt
            if self._zt >= self._zdur and self._zn >= 3:
                self.bias = [s / self._zn for s in self._zsum]
                self.zeroing = False
                self.lpf.reset()
        corrected = [w - b for w, b in zip(wrench6, self.bias)]
        contact = self.lpf.update(corrected, dt)
        return contact, self._haptic(contact)

    def _haptic(self, contact):
        f = contact[:3]
        n = v_norm(f)
        if n <= self.deadband:
            fh = (0.0, 0.0, 0.0)
        else:
            fh = v_scale(f, (n - self.deadband) / n)
        fh = v_scale(fh, self.scale * self.sign)
        nh = v_norm(fh)
        if nh > self.max_force > 0.0:
            fh = v_scale(fh, self.max_force / nh)
        if self.publish_torque:
            th = v_scale(contact[3:], self.scale * self.sign)
        else:
            th = (0.0, 0.0, 0.0)
        return tuple(fh) + tuple(th)
