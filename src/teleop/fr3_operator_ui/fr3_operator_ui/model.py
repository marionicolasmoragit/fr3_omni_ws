"""Logica de la interfaz SIN ROS ni Qt (se puede probar con pytest).

Convierte los datos crudos de la teleoperacion (Snapshot) en lo que ve el operador
(View): una fase con su color, frases en lenguaje llano, la lista de comprobaciones,
y si se puede activar el control. Todo el texto que lee el medico sale de aqui.
"""
import math
import re
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

G = 9.81

# Estados de teleop_gate (fr3_teleop_support/safety.py)
ARMED_STATES = ("WAITING_INPUT", "TRACKING", "HOLD_TIMEOUT")

# Tiempos maximos sin datos para considerar algo "conectado" [s]
STATUS_FRESH_S = 1.0        # el gate publica su estado a 10 Hz
MEASURED_FRESH_S = 0.5
FORCE_FRESH_S = 0.5
GRIPPER_FRESH_S = 2.0
OMNI_STATE_FRESH_S = 7.0    # omni_teleop escribe su estado en el log cada 5 s

# Frases para cada motivo de parada del gate: (titulo, que ha pasado y que hacer)
FAULT_TEXT = {
    "LIMITE_DE_FUERZA": (
        "Fuerza excesiva: el robot se ha detenido",
        "El robot ha notado más fuerza de la permitida ({limit:.0f} N, como {kg} kg de peso) "
        "y se ha quedado quieto. Cuando sea seguro, active el control y retírese despacio."),
    "FUERZA_CADUCADA": (
        "Se ha perdido la medida de fuerza",
        "El robot se ha quedado quieto. No reactive el control: avise al técnico."),
    "POSE_MEDIDA_CADUCADA": (
        "Se ha perdido la posición del robot",
        "El robot se ha quedado quieto. No reactive el control: avise al técnico."),
}

# Respuestas de /teleop_gate/enable traducidas
ARM_ERRORS = {
    "no hay pose medida reciente":
        "No llega la posición del robot. Avise al técnico.",
    "la pose actual esta fuera de la caja de trabajo":
        "El robot está fuera de la zona de trabajo permitida. "
        "Pida al técnico que lo recoloque.",
    "limite de fuerza activo pero no llega la fuerza medida":
        "No llega la medida de fuerza del robot. Avise al técnico.",
}

_STATS_RE = re.compile(r"^\[(WAIT_DATA|HOLD|ENGAGED)\] \[(FINO|GRUESO)\]")
_STATE_RE = re.compile(r"^Estado: (WAIT_DATA|HOLD|ENGAGED)\b")
_MODE_RE = re.compile(r"\b[Mm]odo (FINO|GRUESO)\b")


def grams(force_n: float) -> int:
    """Fuerza en N expresada como el peso equivalente en gramos (redondeado a 10 g)."""
    return int(round(force_n / G * 1000.0 / 10.0)) * 10


def translate_arm_reply(success: bool, message: str) -> str:
    if success:
        return "Control activado."
    return ARM_ERRORS.get(message.strip(), f"No se ha podido activar: {message}")


def parse_omni_log(msg: str) -> Tuple[Optional[str], Optional[str]]:
    """Extrae (estado, modo) de una linea del log de omni_teleop. None si no aparece."""
    m = _STATS_RE.match(msg)
    if m:
        return m.group(1), m.group(2)
    state = mode = None
    m = _STATE_RE.match(msg)
    if m:
        state = m.group(1)
    m = _MODE_RE.search(msg)
    if m:
        mode = m.group(1)
    return state, mode


_RATE_RE = re.compile(r"\] in: omni (\d+) Hz")


def parse_omni_health(msg: str) -> Tuple[Optional[int], Optional[bool]]:
    """(Hz de pose del Omni, bloqueado por dos emisores) de una linea del log. None si no dice."""
    m = _RATE_RE.search(msg)
    if m:                                   # linea periodica: refleja la situacion actual
        return int(m.group(1)), "INHIBIDO" in msg
    if "publicadores en" in msg:
        return None, True
    if msg.startswith("omni_teleop listo"):  # programa recien arrancado
        return None, False
    return None, None


@dataclass
class Snapshot:
    """Ultimos datos recibidos. Los *_t son instantes monotonos de llegada (None = nunca)."""
    gate_status: Optional[str] = None
    gate_status_t: Optional[float] = None
    measured_p: Optional[Tuple[float, float, float]] = None
    measured_t: Optional[float] = None
    contact_force: float = 0.0
    contact_t: Optional[float] = None
    gripper_width: Optional[float] = None
    gripper_t: Optional[float] = None
    omni_publishers: int = 0                      # publicadores de la pose del Omni (driver)
    omni_rate: Optional[int] = None               # Hz de pose que recibe omni_teleop
    omni_rate_t: Optional[float] = None
    clutch_pressed: Optional[bool] = None         # boton delantero (/arm/front)
    omni_state: Optional[str] = None              # WAIT_DATA | HOLD | ENGAGED (omni_teleop)
    omni_state_t: Optional[float] = None
    omni_mode: Optional[str] = None               # FINO | GRUESO
    omni_inhibited: bool = False
    teleop_publishers: int = 0                    # publicadores de /teleop/target_pose_raw
    controller_ready: bool = False                # alguien escucha /target_pose (CRISP)
    # Configuracion (se intenta leer de teleop_gate; si no, valores del YAML)
    ws_min: Tuple[float, float, float] = (0.20, -0.60, 0.15)
    ws_max: Tuple[float, float, float] = (0.80, 0.60, 1.00)
    force_limit: float = 10.0
    open_width: float = 0.078
    fine_scale: float = 0.3
    coarse_scale: float = 1.0


@dataclass
class Check:
    key: str
    label: str
    ok: bool
    detail: str
    critical: bool = True


@dataclass
class View:
    phase: str                 # NO_COMM | NOT_READY | PAUSED | ACTIVE_IDLE | ACTIVE_MOVING | FAULT
    title: str
    subtitle: str
    checks: List[Check]
    armed: bool
    can_activate: bool
    activate_hint: str
    can_calibrate: bool
    force: float
    force_ratio: float
    force_level: str           # none | low | mid | high
    force_text: str
    gripper: Optional[str]     # abierta | cerrada | None
    gripper_mm: Optional[float]
    mode: Optional[str]        # FINO | GRUESO | None
    mode_text: str
    clutch: Optional[bool]
    moving: bool
    position: Optional[Tuple[float, float, float]]
    edge_warning: Optional[str]
    warnings: List[str] = field(default_factory=list)


def _fresh(t, now, max_age):
    return t is not None and (now - t) <= max_age


def build_checks(s: Snapshot, now: float) -> List[Check]:
    # Lo mejor es lo que dice omni_teleop que le llega; si no esta en marcha, solo se
    # puede saber si el driver esta publicando
    if _fresh(s.omni_rate_t, now, OMNI_STATE_FRESH_S):
        omni_ok = s.omni_rate > 0
    else:
        omni_ok = s.omni_publishers > 0
    teleop_ok = s.teleop_publishers > 0 and not s.omni_inhibited
    comm_ok = _fresh(s.gate_status_t, now, STATUS_FRESH_S)
    pose_ok = _fresh(s.measured_t, now, MEASURED_FRESH_S)
    force_ok = _fresh(s.contact_t, now, FORCE_FRESH_S)
    grip_ok = _fresh(s.gripper_t, now, GRIPPER_FRESH_S)
    if s.omni_inhibited:
        teleop_detail = "Hay dos programas enviando órdenes. Avise al técnico."
    elif teleop_ok:
        teleop_detail = "En marcha"
    else:
        teleop_detail = "No está en marcha. Avise al técnico."
    return [
        Check("omni", "Mando háptico", omni_ok,
              "Conectado" if omni_ok else "No envía datos. Revise el cable USB del mando."),
        Check("teleop", "Programa del mando", teleop_ok, teleop_detail),
        Check("comm", "Conexión con el robot", comm_ok,
              "Correcta" if comm_ok else "Sin datos. Revise el cable de red."),
        Check("pose", "Posición del robot", pose_ok,
              "Recibida" if pose_ok else "No llega la posición del robot."),
        Check("controller", "Control del brazo", s.controller_ready,
              "Listo" if s.controller_ready else "El control del brazo no está en marcha."),
        Check("force", "Sensor de fuerza", force_ok,
              "Funcionando" if force_ok else "No llega la medida de fuerza."),
        Check("gripper", "Pinza", grip_ok,
              "Lista" if grip_ok else "Sin datos: la pinza no responderá.", critical=False),
    ]


def edge_warning(p, lo, hi, margin=0.03) -> Optional[str]:
    if p is None:
        return None
    names = (("detrás", "delante"), ("a la derecha", "a la izquierda"), ("abajo", "arriba"))
    for c, l, h, (n_lo, n_hi) in zip(p, lo, hi, names):
        if c - l < margin:
            return f"Cerca del límite de la zona de trabajo ({n_lo}). El robot no pasará de ahí."
        if h - c < margin:
            return f"Cerca del límite de la zona de trabajo ({n_hi}). El robot no pasará de ahí."
    return None


def build_view(s: Snapshot, now: float) -> View:
    checks = build_checks(s, now)
    by = {c.key: c for c in checks}
    critical_bad = [c for c in checks if c.critical and not c.ok]
    comm_ok = by["comm"].ok
    status = s.gate_status or ""
    state, _, reason = status.partition(":")
    armed = comm_ok and state in ARMED_STATES
    warnings = []

    # ---- movimiento: estado de omni_teleop si se conoce; si no, el boton delantero
    omni_state = s.omni_state if _fresh(s.omni_state_t, now, OMNI_STATE_FRESH_S) else None
    if omni_state is not None:
        engaged = omni_state == "ENGAGED"
    else:
        engaged = bool(s.clutch_pressed) and by["omni"].ok and by["teleop"].ok
    moving = armed and engaged

    # ---- fuerza
    f = s.contact_force if by["force"].ok else 0.0
    ratio = f / s.force_limit if s.force_limit > 0 else 0.0
    if f < 1.0:
        level, ftext = "none", "Sin contacto"
    elif ratio < 0.5:
        level, ftext = "low", f"Contacto suave · unos {grams(f)} g"
    elif ratio < 0.8:
        level, ftext = "mid", f"Contacto moderado · unos {grams(f)} g"
    else:
        level, ftext = "high", f"Contacto fuerte · unos {grams(f)} g"
    if not by["force"].ok:
        ftext = "Sin medida de fuerza"

    # ---- pinza
    gripper = gripper_mm = None
    if by["gripper"].ok and s.gripper_width is not None:
        gripper_mm = s.gripper_width * 1000.0
        gripper = "abierta" if s.gripper_width >= 0.5 * s.open_width else "cerrada"

    # ---- precision
    mode = s.omni_mode
    if mode == "FINO":
        mode_text = f"Movimientos pequeños: el robot recorre el {s.fine_scale * 100:.0f} % que su mano."
    elif mode == "GRUESO":
        mode_text = f"Movimientos amplios: el robot recorre el {s.coarse_scale * 100:.0f} % que su mano."
    else:
        mode_text = "Desconocido hasta que arranque el programa del mando."

    # ---- fase
    can_activate = False
    hint = ""
    if not comm_ok and s.gate_status_t is None:
        phase = "NOT_READY"
        title = "ESPERANDO AL ROBOT"
        subtitle = "Todavía no hay conexión con el ordenador del robot. Pida al técnico que lo ponga en marcha."
        hint = "Esperando al robot."
    elif not comm_ok:
        phase = "NO_COMM"
        title = "SIN CONEXIÓN CON EL ROBOT"
        subtitle = ("El robot se queda quieto en su última posición. "
                    "Ante cualquier peligro, pulse la seta de emergencia.")
        hint = "Sin conexión con el robot."
    elif state == "FAULT":
        phase = "FAULT"
        t, d = FAULT_TEXT.get(reason, ("Parada de seguridad",
                                       f"El robot se ha detenido ({reason}). Avise al técnico."))
        title = t.upper()
        subtitle = d.format(limit=s.force_limit,
                            kg=f"{s.force_limit / G:.1f}".replace(".", ","))
    elif armed:
        if moving:
            phase = "ACTIVE_MOVING"
            title = "EL ROBOT SIGUE SU MANO"
            subtitle = "Suelte el botón delantero del mando para dejar el robot quieto."
        else:
            phase = "ACTIVE_IDLE"
            title = "CONTROL ACTIVO · ROBOT QUIETO"
            subtitle = ("Mantenga pulsado el botón delantero del mando para mover el robot.")
            if omni_state == "WAIT_DATA" or not by["omni"].ok:
                subtitle = "El mando no envía datos: el robot se mantiene quieto."
    else:
        if critical_bad:
            phase = "NOT_READY"
            title = "SISTEMA NO PREPARADO"
            subtitle = "Falta: " + ", ".join(c.label.lower() for c in critical_bad) + "."
        else:
            phase = "PAUSED"
            title = "ROBOT EN PAUSA"
            subtitle = "El robot está quieto. Mantenga pulsado «Activar control» para empezar."

    if phase in ("PAUSED", "FAULT") and not armed:
        if critical_bad:
            hint = "Falta: " + ", ".join(c.label.lower() for c in critical_bad) + "."
        elif s.clutch_pressed:
            hint = "Suelte el botón delantero del mando antes de activar."
        elif phase == "FAULT" and reason in ("FUERZA_CADUCADA", "POSE_MEDIDA_CADUCADA"):
            hint = "Avise al técnico antes de reactivar."
        else:
            can_activate = True
    elif phase == "NOT_READY" and not hint:
        hint = subtitle

    if armed and not by["omni"].ok:
        warnings.append("El mando háptico no responde: el robot se mantiene quieto.")
    if armed and not by["gripper"].ok:
        warnings.append("La pinza no responde.")
    if s.omni_inhibited:
        warnings.append("Programa del mando bloqueado por seguridad (dos emisores). Avise al técnico.")

    p = s.measured_p if by["pose"].ok else None
    return View(
        phase=phase, title=title, subtitle=subtitle, checks=checks, armed=armed,
        can_activate=can_activate, activate_hint=hint,
        can_calibrate=comm_ok and not armed and by["force"].ok,
        force=f, force_ratio=min(max(ratio, 0.0), 1.2), force_level=level, force_text=ftext,
        gripper=gripper, gripper_mm=gripper_mm, mode=mode, mode_text=mode_text,
        clutch=s.clutch_pressed, moving=moving, position=p,
        edge_warning=edge_warning(p, s.ws_min, s.ws_max) if armed else None,
        warnings=warnings,
    )


class EventTracker:
    """Genera el historial en lenguaje llano comparando vistas consecutivas.

    Devuelve listas de (nivel, texto) con nivel en info | ok | warn | error.
    """

    PHASE_EVENTS = {
        "NO_COMM": ("error", "Conexión con el robot perdida."),
        "NOT_READY": ("warn", "Sistema no preparado."),
        "PAUSED": ("info", "Robot en pausa."),
        "ACTIVE_IDLE": ("ok", "Control activo. Robot quieto."),
        "ACTIVE_MOVING": ("ok", "El robot sigue su mano."),
    }

    def __init__(self):
        self.prev: Optional[View] = None
        self.prev_force_level = "none"

    def update(self, v: View):
        out = []
        p = self.prev
        if p is None:
            self.prev = v
            return [("info", "Interfaz iniciada.")]
        if v.phase != p.phase:
            if v.phase == "FAULT":
                out.append(("error", f"{v.title.capitalize()}. {v.subtitle}"))
            elif {v.phase, p.phase} != {"ACTIVE_IDLE", "ACTIVE_MOVING"}:   # sin ruido
                out.append(self.PHASE_EVENTS[v.phase])
        for c, pc in zip(v.checks, p.checks):
            if c.ok != pc.ok:
                if c.ok:
                    out.append(("ok", f"{c.label}: {c.detail.lower()}."))
                else:
                    out.append(("error" if c.critical else "warn", f"{c.label}: {c.detail}"))
        if v.gripper and p.gripper and v.gripper != p.gripper:
            out.append(("info", f"Pinza {v.gripper}."))
        if v.mode and p.mode and v.mode != p.mode:
            out.append(("info", "Modo de precisión: " +
                         ("PRECISO." if v.mode == "FINO" else "AMPLIO.")))
        if v.force_level == "high" and self.prev_force_level != "high":
            out.append(("warn", f"Fuerza de contacto alta ({v.force:.1f} N)."))
        self.prev_force_level = v.force_level
        self.prev = v
        return out


def fmt_duration(seconds: float) -> str:
    seconds = max(0, int(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f"{h:d}:{m:02d}:{s:02d}" if h else f"{m:02d}:{s:02d}"


def finite_vec(v) -> bool:
    return v is not None and all(math.isfinite(c) for c in v)
