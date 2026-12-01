"""Lógica pura de teleoperación Omni -> FR3 (SIN dependencias de ROS).

Todo lo que decide qué se publica (mapeo, clutch, timeouts, saturación,
rampas, rotaciones) vive aquí para poder testearlo con pytest sin ROS.
El nodo ROS (teleop_node.py) solo convierte mensajes y llama a TeleopCore.

Convenciones:
  * Cuaterniones en orden ROS: (x, y, z, w), Hamilton.
  * R_omni_to_base: v_base = R @ v_omni  (vectores, no puntos con offset: el
    mapeo es RELATIVO, así que el origen del Omni no importa).
  * Tiempos en segundos de un reloj MONÓTONO (time.monotonic() en el nodo).
    No se usan los stamps de las cabeceras: vienen de dos PCs cuyos relojes
    pueden no estar sincronizados.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Sequence, Tuple

import numpy as np

EPS_NORM = 1e-6
# Estados de /teleop/status en los que teleop_gate está ARMADO.
GATE_ARMED_STATES = ('WAITING_INPUT', 'TRACKING', 'HOLD_TIMEOUT')
# Fuerza pico del Geomagic Touch ~3.3 N (continua ~0.88 N). Protección fija del
# dispositivo. El límite de uso se ajusta solo en wrench_feedback (PC del robot).
HARD_MAX_FORCE_N = 3.3


# ----------------------------------------------------------------------------
# Utilidades numéricas
# ----------------------------------------------------------------------------
def all_finite(*values) -> bool:
    """True si todos los valores (escalares o arrays) son finitos."""
    try:
        return all(bool(np.all(np.isfinite(np.asarray(v, dtype=float)))) for v in values)
    except (TypeError, ValueError):
        return False


def as_vec3(v: Sequence[float]) -> Optional[np.ndarray]:
    a = np.asarray(v, dtype=float).reshape(-1)
    if a.shape != (3,) or not all_finite(a):
        return None
    return a


def normalize_quat(q: Sequence[float]) -> Optional[np.ndarray]:
    """Normaliza (x,y,z,w). Devuelve None si hay NaN/inf o norma ~0."""
    a = np.asarray(q, dtype=float).reshape(-1)
    if a.shape != (4,) or not all_finite(a):
        return None
    n = float(np.linalg.norm(a))
    if n < EPS_NORM or not math.isfinite(n):
        return None
    return a / n


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Producto de Hamilton a*b en orden (x,y,z,w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R: np.ndarray) -> np.ndarray:
    """Matriz de rotación -> cuaternión (x,y,z,w), método de Shepperd."""
    R = np.asarray(R, dtype=float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = normalize_quat([x, y, z, w])
    assert q is not None
    return q


def quat_from_axis_angle(axis: Sequence[float], angle: float) -> np.ndarray:
    ax = np.asarray(axis, dtype=float)
    n = np.linalg.norm(ax)
    if n < EPS_NORM or abs(angle) < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    ax = ax / n
    s = math.sin(angle / 2.0)
    return np.array([ax[0] * s, ax[1] * s, ax[2] * s, math.cos(angle / 2.0)])


def quat_to_axis_angle(q: np.ndarray) -> Tuple[np.ndarray, float]:
    """Devuelve (eje unitario, ángulo en [0, pi]) eligiendo el camino corto."""
    q = np.asarray(q, dtype=float)
    if q[3] < 0:
        q = -q
    w = min(1.0, max(-1.0, float(q[3])))
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-9:
        return np.array([1.0, 0.0, 0.0]), 0.0
    return q[:3] / s, angle


def quat_angle_between(a: np.ndarray, b: np.ndarray) -> float:
    """Ángulo (rad, [0, pi]) de la rotación que lleva a -> b."""
    d = abs(float(np.dot(a, b)))
    d = min(1.0, d)
    return 2.0 * math.acos(d)


def quat_slerp(a: np.ndarray, b: np.ndarray, t: float) -> np.ndarray:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    d = float(np.dot(a, b))
    if d < 0.0:          # camino corto
        b = -b
        d = -d
    if d > 0.9995:       # casi iguales: nlerp
        out = a + t * (b - a)
        return out / np.linalg.norm(out)
    theta0 = math.acos(min(1.0, d))
    theta = theta0 * t
    s0 = math.sin(theta0 - theta) / math.sin(theta0)
    s1 = math.sin(theta) / math.sin(theta0)
    out = s0 * a + s1 * b
    return out / np.linalg.norm(out)


def scale_rotation(q: np.ndarray, s: float) -> np.ndarray:
    """Escala el ángulo de una rotación (eje-ángulo) por s."""
    axis, angle = quat_to_axis_angle(q)
    return quat_from_axis_angle(axis, angle * s)


def swing_twist(q: np.ndarray, axis: np.ndarray) -> Tuple[np.ndarray, float]:
    """Descompone q = swing * twist. Devuelve (swing, ángulo del twist en (-pi, pi]).

    twist es el giro alrededor de `axis` (unitario) y swing el resto (la inclinación).
    """
    q = q if q[3] >= 0 else -q
    proj = float(np.dot(q[:3], axis))
    twist = normalize_quat([*(axis * proj), q[3]])
    if twist is None:                       # inclinación de 180°: no hay giro propio definido
        return q, 0.0
    return quat_mul(q, quat_conj(twist)), 2.0 * math.atan2(proj, float(q[3]))


def same_hemisphere(q_ref: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Devuelve q o -q para que dot(q_ref, q) >= 0 (evita saltos de signo)."""
    return q if float(np.dot(q_ref, q)) >= 0.0 else -q


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) @ Ry(pitch) @ Rx(roll)  (convención ROS / tf2)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def validate_rotation_matrix(R: Sequence, tol: float = 1e-3) -> np.ndarray:
    """Acepta 3x3 o lista de 9 (fila a fila). Exige ortonormal y det=+1.

    Seguridad: una matriz con det=-1 (reflexión) invertiría un eje y haría
    que el robot se moviera en espejo respecto a la mano -> se rechaza.
    """
    M = np.asarray(R, dtype=float)
    if M.size != 9:
        raise ValueError('La rotación Omni->base debe tener 9 elementos')
    M = M.reshape(3, 3)
    if not all_finite(M):
        raise ValueError('La rotación Omni->base contiene NaN/inf')
    if not np.allclose(M @ M.T, np.eye(3), atol=tol):
        raise ValueError('La rotación Omni->base no es ortonormal')
    if abs(np.linalg.det(M) - 1.0) > tol:
        raise ValueError('La rotación Omni->base tiene det != +1 (¿reflexión?)')
    return M


def saturate_norm(v: np.ndarray, max_norm: float) -> np.ndarray:
    """Satura la NORMA del vector conservando la dirección."""
    n = float(np.linalg.norm(v))
    if n <= max_norm or n < EPS_NORM:
        return np.array(v, dtype=float)
    return np.asarray(v, dtype=float) * (max_norm / n)


# ----------------------------------------------------------------------------
# Filtros
# ----------------------------------------------------------------------------
class PoseEma:
    """EMA de posición + orientación (nlerp con control de hemisferio).

    alpha = 1.0 -> sin filtro. alpha pequeño -> más suave y MÁS RETRASO.
    """

    def __init__(self, alpha: float):
        if not (0.0 < alpha <= 1.0):
            raise ValueError('ema_alpha debe estar en (0, 1]')
        self.alpha = alpha
        self.p: Optional[np.ndarray] = None
        self.q: Optional[np.ndarray] = None

    def reset(self) -> None:
        self.p = None
        self.q = None

    def update(self, p: np.ndarray, q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        if self.p is None or self.q is None:
            self.p, self.q = p.copy(), q.copy()
        else:
            a = self.alpha
            self.p = (1 - a) * self.p + a * p
            qq = same_hemisphere(self.q, q)
            mix = (1 - a) * self.q + a * qq
            self.q = mix / np.linalg.norm(mix)
        return self.p.copy(), self.q.copy()


class ForceRamp:
    """Limita la velocidad de SUBIDA del módulo de la fuerza (N/s).

    Decisión de seguridad: las BAJADAS son instantáneas (quitar fuerza
    nunca es peligroso); solo la subida está limitada. La dirección no se
    limita (con la fuerza acotada y LPF de 20 Hz aguas arriba no hace falta).
    """

    def __init__(self, rise_rate_nps: float):
        if rise_rate_nps <= 0:
            raise ValueError('force_rise_rate_nps debe ser > 0')
        self.rate = rise_rate_nps
        self.mag = 0.0

    def reset(self) -> None:
        self.mag = 0.0

    def step(self, f_des: np.ndarray, dt: float) -> np.ndarray:
        dt = max(0.0, dt)
        m_des = float(np.linalg.norm(f_des))
        if m_des < EPS_NORM:
            self.mag = 0.0
            return np.zeros(3)
        allowed = min(m_des, self.mag + self.rate * dt)
        out = np.asarray(f_des, dtype=float) * (allowed / m_des)
        self.mag = allowed
        return out


class PoseRateLimiter:
    """Limita la velocidad lineal/angular del objetivo publicado.

    Defensa en profundidad: el gate ya limita a 0.10 m/s y 0.5 rad/s, pero
    si el gate fallase, el objetivo que sale de este nodo tampoco da saltos.
    """

    def __init__(self, max_lin_mps: float, max_ang_radps: float):
        if max_lin_mps <= 0 or max_ang_radps <= 0:
            raise ValueError('Los límites de velocidad deben ser > 0')
        self.v = max_lin_mps
        self.w = max_ang_radps
        self.p: Optional[np.ndarray] = None
        self.q: Optional[np.ndarray] = None

    def reset(self, p: np.ndarray, q: np.ndarray) -> None:
        self.p, self.q = p.copy(), q.copy()

    def step(self, p_des: np.ndarray, q_des: np.ndarray, dt: float):
        if self.p is None or self.q is None:
            self.reset(p_des, q_des)
            return self.p.copy(), self.q.copy()
        dt = max(0.0, dt)
        dp = p_des - self.p
        n = float(np.linalg.norm(dp))
        max_step = self.v * dt
        if n > max_step:
            self.p = self.p + dp * (max_step / n)
        else:
            self.p = p_des.copy()
        q_des = same_hemisphere(self.q, q_des)
        ang = quat_angle_between(self.q, q_des)
        max_ang = self.w * dt
        if ang > max_ang and ang > 1e-12:
            self.q = quat_slerp(self.q, q_des, max_ang / ang)
        else:
            self.q = q_des.copy()
        return self.p.copy(), self.q.copy()


# ----------------------------------------------------------------------------
# Parámetros y máquina de estados
# ----------------------------------------------------------------------------
@dataclass
class TeleopParams:
    position_scale: float = 0.5
    rot_scale: float = 0.5
    orientation_mode: str = 'fixed'          # 'fixed' | 'relative'
    R_omni_to_base: np.ndarray = field(default_factory=lambda: np.eye(3))
    units_scale: float = 1.0                 # unidades del driver -> m
    ema_alpha: float = 1.0
    force_rise_rate_nps: float = 5.0
    haptic_sign: float = 1.0
    omni_timeout_s: float = 0.05
    measured_timeout_s: float = 0.3
    wrench_timeout_s: float = 0.2
    measured_jump_m: float = 0.05
    measured_jump_rad: float = 0.35
    max_divergence_m: float = 0.05
    max_divergence_rad: float = 0.35
    max_lin_speed_mps: float = 0.10
    max_ang_speed_radps: float = 0.5
    omni_max_abs_position_m: float = 0.5
    max_dt_s: float = 0.05                   # dt máximo considerado por paso
    status_timeout_s: float = 0.5            # frescura de /teleop/status
    reindex_keep_m: float = 0.02             # al enganchar, conservar el último objetivo
    reindex_keep_rad: float = 0.175          # si está así de cerca de la pose medida
    # Modo fino. El modo grueso usa position_scale, rot_scale y max_lin_speed_mps
    fine_position_scale: float = 0.3
    fine_rot_scale: float = 0.4
    fine_max_lin_speed_mps: float = 0.05
    start_fine: bool = False                 # modo al arrancar
    # Dirección de la punta del lápiz en SU marco. Con ella, girar el lápiz sobre
    # sí mismo gira la herramienta sobre su eje z. [0, 0, 0] = sin separar ese giro.
    wrist_axis: np.ndarray = field(default_factory=lambda: np.zeros(3))
    # Rotación [r, p, y] (rad, marco del robot) que se aplica al EJE de las inclinaciones.
    # El lápiz apunta hacia delante y la herramienta hacia abajo: con pitch = +90°,
    # mover la punta del lápiz a un lado inclina la herramienta hacia ese lado.
    tilt_frame_rpy: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def validate(self) -> None:
        def pos(name):
            v = getattr(self, name)
            if not (isinstance(v, (int, float)) and math.isfinite(v) and v > 0):
                raise ValueError(f'{name} debe ser finito y > 0 (es {v})')
        for n in ('position_scale', 'units_scale', 'omni_timeout_s',
                  'measured_timeout_s', 'wrench_timeout_s', 'measured_jump_m',
                  'measured_jump_rad', 'max_divergence_m', 'max_divergence_rad',
                  'max_lin_speed_mps', 'max_ang_speed_radps',
                  'omni_max_abs_position_m', 'force_rise_rate_nps', 'max_dt_s',
                  'status_timeout_s', 'fine_position_scale', 'fine_max_lin_speed_mps'):
            pos(n)
        for n, top in (('reindex_keep_m', self.max_divergence_m),
                       ('reindex_keep_rad', self.max_divergence_rad)):
            v = getattr(self, n)
            if not (math.isfinite(v) and 0.0 <= v <= top):
                raise ValueError(f'{n} debe estar en [0, {top}] (es {v})')
        if not (math.isfinite(self.rot_scale) and self.rot_scale >= 0):
            raise ValueError('rot_scale debe ser >= 0')
        if not (math.isfinite(self.fine_rot_scale) and self.fine_rot_scale >= 0):
            raise ValueError('fine_rot_scale debe ser >= 0')
        if self.orientation_mode not in ('fixed', 'relative'):
            raise ValueError("orientation_mode debe ser 'fixed' o 'relative'")
        if not (0.0 < self.ema_alpha <= 1.0):
            raise ValueError('ema_alpha debe estar en (0, 1]')
        if self.haptic_sign not in (1.0, -1.0, 1, -1):
            raise ValueError('haptic_sign debe ser +1 o -1')
        axis = as_vec3(self.wrist_axis)
        if axis is None:
            raise ValueError('wrist_axis necesita 3 valores finitos')
        n_axis = float(np.linalg.norm(axis))
        self.wrist_axis = axis / n_axis if n_axis > EPS_NORM else np.zeros(3)
        tilt = as_vec3(self.tilt_frame_rpy)
        if tilt is None:
            raise ValueError('tilt_frame_rpy necesita 3 valores finitos')
        self.tilt_frame_rpy = tilt
        self.R_omni_to_base = validate_rotation_matrix(self.R_omni_to_base)


class State(Enum):
    WAIT_DATA = 'WAIT_DATA'   # faltan datos frescos -> NO se publica objetivo
    HOLD = 'HOLD'             # se publica la pose objetivo mantenida
    ENGAGED = 'ENGAGED'       # clutch pulsado: el objetivo sigue al stylus


@dataclass
class StepResult:
    publish_target: bool
    target_p: Optional[np.ndarray]
    target_q: Optional[np.ndarray]
    force_omni: np.ndarray          # fuerza a enviar al Omni (ya con todas las puertas)
    force_preview: np.ndarray       # fuerza calculada SIN la puerta del clutch (diagnóstico)
    state: State
    events: List[str]


class TeleopCore:
    """Máquina de estados del clutch + mapeo + fuerza.

    Reglas de seguridad implementadas:
      * Sin datos del Omni (<omni_timeout) y measured_pose (<measured_timeout)
        frescos -> WAIT_DATA, no se publica objetivo y fuerza = 0.
      * Al recuperar datos se arranca en HOLD con objetivo = pose MEDIDA
        (cero adelanto: el robot no se mueve).
      * Con el gate no armado (o sin status fresco), el objetivo en HOLD SIGUE a
        la pose medida: al armar el robot no se mueve. Al armar o desarmar se
        vuelve a HOLD en la pose medida y hay que soltar y pulsar. Sin status
        fresco no se puede enganchar.
      * Al enganchar se parte del último objetivo si está cerca de la pose
        medida (no se acumula deriva); si no, de la pose medida.
      * Para enganchar hace falta un FLANCO de pulsación: tras arrancar o tras
        cualquier fallo hay que soltar y volver a pulsar (re-indexado).
      * Salto de measured_pose o divergencia objetivo-medida -> HOLD en la
        pose medida y exigir soltar+pulsar.
    """

    def __init__(self, params: TeleopParams):
        params.validate()
        self.p = params
        self.R = params.R_omni_to_base
        self.qR = matrix_to_quat(self.R)
        self.q_tilt = matrix_to_quat(rpy_to_matrix(*params.tilt_frame_rpy))
        self.ema = PoseEma(params.ema_alpha)
        self.ramp = ForceRamp(params.force_rise_rate_nps)
        self.limiter = PoseRateLimiter(params.max_lin_speed_mps, params.max_ang_speed_radps)

        self.state = State.WAIT_DATA
        self.require_release = True     # hay que ver el clutch suelto antes de enganchar
        self.button_pressed = False
        self.button_seen = False        # aún no ha llegado ningún mensaje del botón
        self.back_pressed: Optional[bool] = None   # segundo botón; None = sin mensajes
        self._back_for_gripper = False  # la pulsación en curso puede mover la pinza
        self._chord_done = False        # ya se cambió de modo en esta pulsación
        self._events: List[str] = []    # avisos pendientes para el siguiente step()
        self.fine = bool(params.start_fine)
        self._apply_speed()

        self.omni_p = None
        self.omni_q = None
        self.omni_t: Optional[float] = None
        self.meas_p = None
        self.meas_q = None
        self.meas_t: Optional[float] = None
        self.wrench_f = None
        self.wrench_t: Optional[float] = None
        self._pending_jump: Optional[str] = None

        self.hold_p = None
        self.hold_q = None
        self.omni_p0 = None
        self.omni_q0 = None
        self.robot_p0 = None
        self.robot_q0 = None
        self.twist = 0.0                # giro acumulado del lápiz sobre su eje desde el enganche
        self.last_step_t: Optional[float] = None
        self.gate_status = ''
        self.status_t: Optional[float] = None
        self.gate_armed = False

    # ------------------------------------------------------------ entradas
    def update_status(self, text: str, t: float) -> None:
        """Texto de /teleop/status: 'ESTADO' o 'ESTADO:motivo'."""
        self.gate_status = str(text).split(':', 1)[0].strip()
        self.status_t = t

    def update_omni(self, p_raw, q_raw, t: float) -> Optional[str]:
        """Devuelve None si se acepta, o el motivo del rechazo."""
        p = as_vec3(p_raw)
        q = normalize_quat(q_raw)
        if p is None:
            return 'posición del Omni no finita o mal formada'
        if q is None:
            return 'cuaternión del Omni no normalizable'
        p = p * self.p.units_scale
        if np.any(np.abs(p) > self.p.omni_max_abs_position_m):
            # Si llega en mm y units_scale=1, valores de ~100 caen aquí.
            return (f'posición del Omni implausible {p.round(3).tolist()} m '
                    '(¿units_scale mal? ¿mm en vez de m?)')
        if self.omni_t is None or (t - self.omni_t) > self.p.omni_timeout_s:
            self.ema.reset()   # tras un hueco no mezclamos con datos viejos
        self.omni_p, self.omni_q = self.ema.update(p, q)
        self.omni_t = t
        return None

    def update_button(self, pressed: bool, t: float) -> None:
        """Botón del clutch (front)."""
        rising = bool(pressed) and not self.button_pressed
        self.button_pressed = bool(pressed)
        self.button_seen = True
        if rising and self.back_pressed:
            self._chord()

    def update_back(self, pressed: bool, t: float) -> bool:
        """Segundo botón (back). True => hay que ordenar abrir/cerrar la pinza.

        La pinza actúa al SOLTAR, y solo si durante la pulsación no se tocó el
        clutch. Pulsar los dos botones a la vez cambia de modo.
        """
        pressed = bool(pressed)
        before, self.back_pressed = self.back_pressed, pressed
        if pressed and before is not True:
            # Sin haberlo visto antes suelto no se mueve la pinza
            self._back_for_gripper = before is False
            self._chord_done = False
            if self.button_pressed:
                self._chord()
            return False
        if not pressed and before is True:
            toggle, self._back_for_gripper = self._back_for_gripper, False
            return toggle
        return False

    def _chord(self) -> None:
        """Los dos botones a la vez: cambia de modo con el robot desenganchado."""
        self._back_for_gripper = False
        if self._chord_done:
            return
        self._chord_done = True
        if self.state == State.ENGAGED:
            # Mantener lo último publicado: cambiar la escala enganchado daría un salto
            self.hold_p, self.hold_q = self.limiter.p.copy(), self.limiter.q.copy()
            self.state = State.HOLD
        self.require_release = True
        self.fine = not self.fine
        self._apply_speed()
        self._events.append(f'Modo {self.mode_name}: suelta los botones y pulsa el clutch')

    @property
    def mode_name(self) -> str:
        return 'FINO' if self.fine else 'GRUESO'

    def _apply_speed(self) -> None:
        self.limiter.v = (self.p.fine_max_lin_speed_mps if self.fine
                          else self.p.max_lin_speed_mps)

    def update_measured(self, p_raw, q_raw, t: float) -> Optional[str]:
        p = as_vec3(p_raw)
        q = normalize_quat(q_raw)
        if p is None or q is None:
            return 'measured_pose con NaN/inf o cuaternión no normalizable'
        if self.meas_p is not None:
            jump = float(np.linalg.norm(p - self.meas_p))
            ajump = quat_angle_between(self.meas_q, q)
            if jump > self.p.measured_jump_m or ajump > self.p.measured_jump_rad:
                self._pending_jump = (f'measured_pose saltó {jump * 100:.1f} cm / '
                                      f'{math.degrees(ajump):.1f}° entre mensajes')
        self.meas_p, self.meas_q, self.meas_t = p, q, t
        return None

    def update_wrench(self, f_raw, t: float) -> Optional[str]:
        f = as_vec3(f_raw)
        if f is None:
            return 'haptic_wrench con NaN/inf'
        self.wrench_f, self.wrench_t = f, t
        return None

    # ------------------------------------------------------------ helpers
    def _fresh(self, t_data: Optional[float], now: float, timeout: float) -> bool:
        return t_data is not None and 0.0 <= (now - t_data) <= timeout

    def _hold_at_measured(self) -> None:
        self.hold_p, self.hold_q = self.meas_p.copy(), self.meas_q.copy()
        self.limiter.reset(self.hold_p, self.hold_q)

    def _mapped_target(self) -> Tuple[np.ndarray, np.ndarray]:
        dp_omni = self.omni_p - self.omni_p0
        p_scale = self.p.fine_position_scale if self.fine else self.p.position_scale
        p_t = self.robot_p0 + p_scale * (self.R @ dp_omni)
        if self.p.orientation_mode == 'fixed':
            q_t = self.robot_q0.copy()
        else:
            q_t = self._mapped_orientation()
        return p_t, normalize_quat(q_t)

    def _mapped_orientation(self) -> np.ndarray:
        """Orientación objetivo en modo 'relative'.

        La inclinación del lápiz se aplica respecto a la sala (marco base del robot):
        dq_b = qR * dq_o * qR^-1. El giro del lápiz sobre su propio eje se separa y
        se aplica sobre el eje z de la HERRAMIENTA, para que no mueva todo el brazo.
        """
        scale = self.p.fine_rot_scale if self.fine else self.p.rot_scale
        local = quat_mul(quat_conj(self.omni_q0), self.omni_q)   # en el marco del lápiz
        axis = self.p.wrist_axis
        if np.any(axis):
            local, angle = swing_twist(local, axis)
            # continuidad: el lápiz gira más de 180° en cada sentido
            self.twist += math.remainder(angle - self.twist, 2.0 * math.pi)
        dq_o = quat_mul(quat_mul(self.omni_q0, local), quat_conj(self.omni_q0))
        dq_b = quat_mul(quat_mul(self.qR, dq_o), quat_conj(self.qR))
        dq_b = quat_mul(quat_mul(self.q_tilt, dq_b), quat_conj(self.q_tilt))
        q_t = quat_mul(scale_rotation(dq_b, scale), self.robot_q0)
        if np.any(axis):
            q_t = quat_mul(q_t, quat_from_axis_angle([0.0, 0.0, 1.0], scale * self.twist))
        return q_t

    def force_from_wrench(self, f_base: np.ndarray) -> np.ndarray:
        """fr3_link0 -> marco del Omni (inversa del mapeo: R^T), signo y saturación."""
        f_omni = self.p.haptic_sign * (self.R.T @ f_base)
        return saturate_norm(f_omni, HARD_MAX_FORCE_N)

    # ------------------------------------------------------------ paso
    def step(self, now: float) -> StepResult:
        events, self._events = self._events, []
        dt = 0.0 if self.last_step_t is None else now - self.last_step_t
        dt = min(max(dt, 0.0), self.p.max_dt_s)
        self.last_step_t = now
        zero = np.zeros(3)

        omni_ok = self._fresh(self.omni_t, now, self.p.omni_timeout_s)
        meas_ok = self._fresh(self.meas_t, now, self.p.measured_timeout_s)
        wrench_ok = self._fresh(self.wrench_t, now, self.p.wrench_timeout_s)

        preview = self.force_from_wrench(self.wrench_f) if wrench_ok else zero.copy()

        # 1) Falta de datos -> no publicar nada (el gate mantiene la pose)
        if not (omni_ok and meas_ok):
            if self.state != State.WAIT_DATA:
                why = []
                if not omni_ok:
                    why.append('Omni')
                if not meas_ok:
                    why.append('measured_pose')
                events.append(f'Datos no frescos ({", ".join(why)}): dejo de publicar '
                              'objetivo; habrá que soltar y re-pulsar el clutch')
            self.state = State.WAIT_DATA
            self.require_release = True
            self._pending_jump = None
            self.ramp.reset()
            return StepResult(False, None, None, zero, preview, self.state, events)

        # 2) Recuperación de datos -> HOLD en la pose medida
        if self.state == State.WAIT_DATA:
            self._hold_at_measured()
            self.state = State.HOLD
            self._pending_jump = None
            events.append('Datos frescos: publico objetivo = pose medida (HOLD)')

        # 3) Salto en measured_pose -> re-indexar
        if self._pending_jump is not None:
            events.append(self._pending_jump + ' -> HOLD en pose medida; suelta y '
                          're-pulsa el clutch para re-indexar')
            self._pending_jump = None
            self._hold_at_measured()
            self.state = State.HOLD
            self.require_release = True

        # 4) Estado del gate: armar o desarmar obliga a re-indexar desde la medida
        status_ok = self._fresh(self.status_t, now, self.p.status_timeout_s)
        armed = status_ok and self.gate_status in GATE_ARMED_STATES
        if armed != self.gate_armed:
            self.gate_armed = armed
            self._hold_at_measured()
            self.state = State.HOLD
            self.require_release = True
            events.append('Gate armado: objetivo = pose medida; suelta y pulsa el clutch'
                          if armed else
                          'Gate no armado o sin status: HOLD en la pose medida; '
                          'suelta y pulsa el clutch')

        # 5) Clutch
        # Sin ningún mensaje del botón no se sabe si está suelto
        if self.button_seen and not self.button_pressed:
            self.require_release = False
        if not status_ok:
            self.require_release = True
        if self.state == State.ENGAGED and not self.button_pressed:
            # Mantener EXACTAMENTE lo último publicado (sin saltos)
            self.hold_p, self.hold_q = self.limiter.p.copy(), self.limiter.q.copy()
            self.state = State.HOLD
            events.append('Clutch suelto: mantengo la última pose objetivo')
        elif self.state == State.ENGAGED and not status_ok:
            self._hold_at_measured()
            self.state = State.HOLD
            events.append('Sin /teleop/status fresco -> HOLD en pose medida')
        elif (self.state == State.HOLD and self.button_pressed
              and not self.require_release):
            self.omni_p0, self.omni_q0 = self.omni_p.copy(), self.omni_q.copy()
            self.twist = 0.0
            keep = (float(np.linalg.norm(self.hold_p - self.meas_p)) <= self.p.reindex_keep_m
                    and quat_angle_between(self.hold_q, self.meas_q) <= self.p.reindex_keep_rad)
            if keep:
                self.robot_p0, self.robot_q0 = self.hold_p.copy(), self.hold_q.copy()
            else:
                self.robot_p0, self.robot_q0 = self.meas_p.copy(), self.meas_q.copy()
            self.state = State.ENGAGED
            events.append('Clutch pulsado: indexado desde '
                          + ('el último objetivo' if keep else 'la pose medida'))

        # Gate no armado: el objetivo mantenido sigue al robot
        if self.state == State.HOLD and not self.gate_armed:
            self._hold_at_measured()

        # 6) Objetivo deseado y limitador de velocidad
        if self.state == State.ENGAGED:
            p_des, q_des = self._mapped_target()
        else:
            p_des, q_des = self.hold_p, self.hold_q
        p_out, q_out = self.limiter.step(p_des, q_des, dt)

        # 7) Divergencia objetivo vs pose medida
        div = float(np.linalg.norm(p_out - self.meas_p))
        adiv = quat_angle_between(q_out, self.meas_q)
        if div > self.p.max_divergence_m or adiv > self.p.max_divergence_rad:
            events.append(f'Objetivo a {div * 100:.1f} cm / {math.degrees(adiv):.1f}° de la '
                          'pose medida (¿gate desarmado? ¿contacto?) -> HOLD en pose '
                          'medida; suelta y re-pulsa el clutch')
            self._hold_at_measured()
            self.state = State.HOLD
            self.require_release = True
            p_out, q_out = self.hold_p.copy(), self.hold_q.copy()

        # 8) Validación final (nunca publicar basura)
        q_out = normalize_quat(q_out)
        if q_out is None or not all_finite(p_out):
            events.append('Objetivo inválido (NaN/inf) -> no publico')
            self.state = State.WAIT_DATA
            self.require_release = True
            self.ramp.reset()
            return StepResult(False, None, None, zero, preview, self.state, events)

        # 9) Fuerza: solo con clutch enganchado y wrench fresco
        if self.state == State.ENGAGED and wrench_ok:
            force = self.ramp.step(preview, dt)
        else:
            self.ramp.reset()
            force = zero.copy()

        return StepResult(True, p_out, q_out, force, preview, self.state, events)
