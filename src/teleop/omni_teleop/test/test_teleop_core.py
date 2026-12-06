"""Tests de la lógica pura (sin ROS). Ejecutar: python3 -m pytest -q test/"""
import math

import numpy as np
import pytest

from omni_teleop.teleop_core import (
    HARD_MAX_FORCE_N,
    ForceRamp, PoseEma, PoseRateLimiter, State, TeleopCore, TeleopParams,
    matrix_to_quat, normalize_quat, quat_angle_between, quat_from_axis_angle,
    quat_mul, quat_to_matrix, rpy_to_matrix, saturate_norm, scale_rotation,
    validate_rotation_matrix,
)

DT = 0.005          # 200 Hz
Q_ID = np.array([0.0, 0.0, 0.0, 1.0])
Q_DOWN = np.array([1.0, 0.0, 0.0, 0.0])   # típico FR3: efector mirando abajo
P_ROBOT = np.array([0.4, 0.0, 0.3])


def make_core(**kw):
    defaults = dict(max_lin_speed_mps=100.0, max_ang_speed_radps=100.0)  # sin limitar salvo test
    defaults.update(kw)
    return TeleopCore(TeleopParams(**defaults))


class Sim:
    """Pequeño arnés: alimenta datos a 200 Hz y llama a step()."""

    def __init__(self, core, t0=100.0, button_msg=True):
        self.c = core
        self.t = t0
        self.omni_p = np.zeros(3)
        self.omni_q = Q_ID.copy()
        self.meas_p = P_ROBOT.copy()
        self.meas_q = Q_DOWN.copy()
        self.wrench = None
        self.send_omni = True
        self.send_meas = True
        self.status = 'TRACKING'       # None = no llega /teleop/status
        self.wrist = None              # articulaciones de la muñeca (modo 'wrist')
        if button_msg:                 # el driver ya ha publicado el clutch suelto
            self.c.update_button(False, t0)

    def tick(self, n=1):
        r = None
        for _ in range(n):
            self.t += DT
            if self.send_omni:
                self.c.update_omni(self.omni_p, self.omni_q, self.t)
            if self.wrist is not None:
                self.c.update_wrist(self.wrist, self.t)
            if self.send_meas:
                self.c.update_measured(self.meas_p, self.meas_q, self.t)
            if self.status is not None:
                self.c.update_status(self.status, self.t)
            if self.wrench is not None:
                self.c.update_wrench(self.wrench, self.t)
            r = self.c.step(self.t)
        return r

    def press(self, v=True):
        self.c.update_button(v, self.t)


# ---------------------------------------------------------------- rotaciones
def test_quat_normalize_and_reject():
    q = normalize_quat([0, 0, 0, 2])
    assert np.allclose(q, Q_ID)
    assert normalize_quat([0, 0, 0, 0]) is None
    assert normalize_quat([float('nan'), 0, 0, 1]) is None
    assert normalize_quat([float('inf'), 0, 0, 1]) is None
    assert normalize_quat([1, 2, 3]) is None


def test_matrix_quat_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = normalize_quat(rng.normal(size=4))
        q2 = matrix_to_quat(quat_to_matrix(q))
        assert quat_angle_between(q, q2) < 1e-6


def test_rpy_matches_axis_angle():
    R = rpy_to_matrix(0, 0, math.pi / 2)
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])
    q = matrix_to_quat(R)
    assert quat_angle_between(q, quat_from_axis_angle([0, 0, 1], math.pi / 2)) < 1e-9


def test_validate_rotation_rejects_reflection_and_garbage():
    validate_rotation_matrix(np.eye(3).reshape(-1).tolist())
    with pytest.raises(ValueError):
        validate_rotation_matrix(np.diag([1, 1, -1]))       # reflexión
    with pytest.raises(ValueError):
        validate_rotation_matrix(np.eye(3) * 2)              # no ortonormal
    with pytest.raises(ValueError):
        validate_rotation_matrix([1, 0, 0])                  # tamaño
    with pytest.raises(ValueError):
        validate_rotation_matrix([float('nan')] * 9)


def test_scale_rotation():
    q = quat_from_axis_angle([0, 0, 1], math.radians(60))
    q2 = scale_rotation(q, 0.5)
    assert abs(quat_angle_between(Q_ID, q2) - math.radians(30)) < 1e-9


# ---------------------------------------------------------------- filtros
def test_saturate_norm_keeps_direction():
    v = saturate_norm(np.array([3.0, 4.0, 0.0]), 1.5)
    assert abs(np.linalg.norm(v) - 1.5) < 1e-12
    assert np.allclose(v / np.linalg.norm(v), [0.6, 0.8, 0])
    assert np.allclose(saturate_norm(np.array([0.1, 0, 0]), 1.5), [0.1, 0, 0])


def test_force_ramp_rise_limited_fall_instant():
    r = ForceRamp(5.0)
    target = np.array([0.0, 0.0, 1.0])
    out = [np.linalg.norm(r.step(target, DT)) for _ in range(100)]
    # pendiente <= 5 N/s -> 0.025 N por paso de 5 ms
    assert np.all(np.diff([0.0] + out) <= 5.0 * DT + 1e-12)
    assert abs(out[-1] - 1.0) < 1e-9     # alcanza el objetivo (0.2 s)
    assert np.allclose(r.step(np.zeros(3), DT), 0)   # bajada instantánea
    assert np.linalg.norm(r.step(target, DT)) <= 5.0 * DT + 1e-12  # vuelve a rampa


def test_pose_rate_limiter():
    lim = PoseRateLimiter(0.1, 0.5)
    lim.reset(np.zeros(3), Q_ID)
    p, q = lim.step(np.array([1.0, 0, 0]), quat_from_axis_angle([0, 0, 1], 1.0), 0.01)
    assert abs(np.linalg.norm(p) - 0.001) < 1e-12
    assert abs(quat_angle_between(Q_ID, q) - 0.005) < 1e-9


def test_ema():
    e = PoseEma(0.5)
    e.update(np.zeros(3), Q_ID)
    p, _ = e.update(np.ones(3), Q_ID)
    assert np.allclose(p, 0.5)
    with pytest.raises(ValueError):
        PoseEma(0.0)


# ---------------------------------------------------------------- parámetros
@pytest.mark.parametrize('kw', [
    dict(position_scale=0.0), dict(position_scale=float('nan')),
    dict(orientation_mode='abc'), dict(ema_alpha=1.5), dict(haptic_sign=0.5),
    dict(omni_timeout_s=-1),
    dict(R_omni_to_base=np.diag([1, -1, 1])),
])
def test_params_validation(kw):
    with pytest.raises(ValueError):
        TeleopCore(TeleopParams(**kw))


# ---------------------------------------------------------------- máquina de estados
def test_no_publish_without_data():
    c = make_core()
    r = c.step(1.0)
    assert not r.publish_target and r.state == State.WAIT_DATA
    s = Sim(c)
    s.send_meas = False
    r = s.tick(5)
    assert not r.publish_target      # Omni sí, measured no -> nada


def test_hold_at_measured_on_start_and_no_motion_without_clutch():
    s = Sim(make_core())
    r = s.tick()
    assert r.publish_target and r.state == State.HOLD
    assert np.allclose(r.target_p, P_ROBOT)
    s.omni_p = np.array([0.05, 0, 0])
    r = s.tick(10)
    assert np.allclose(r.target_p, P_ROBOT)   # sin clutch no se mueve


def test_index_scale_and_rotation_mapping():
    # Omni x -> base -y (yaw -90°)
    R = rpy_to_matrix(0, 0, -math.pi / 2)
    s = Sim(make_core(R_omni_to_base=R, position_scale=0.5))
    s.omni_p = np.array([0.10, 0.02, 0.0])     # offset arbitrario del Omni
    s.tick()
    s.press()
    r = s.tick()
    assert r.state == State.ENGAGED
    assert np.allclose(r.target_p, P_ROBOT)    # sin movimiento -> p_robot0
    s.omni_p = np.array([0.14, 0.02, 0.0])     # +4 cm en x del Omni
    r = s.tick()
    assert np.allclose(r.target_p, P_ROBOT + [0, -0.02, 0], atol=1e-9)  # 0.5*4cm en -y
    assert quat_angle_between(r.target_q, Q_DOWN) < 1e-9                # fixed


def test_release_holds_last_target_and_reindex_on_press():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.04, 0, 0])
    r = s.tick()
    held = r.target_p.copy()
    assert np.allclose(held, P_ROBOT + [0.02, 0, 0])
    s.press(False)
    r = s.tick()
    assert r.state == State.HOLD and np.allclose(r.target_p, held)
    s.omni_p = np.array([-0.10, 0, 0])          # se mueve el stylus suelto
    r = s.tick(5)
    assert np.allclose(r.target_p, held)        # no sigue
    # el robot llega al objetivo mantenido
    s.meas_p = held.copy()
    s.tick()
    s.press()
    r = s.tick()
    assert r.state == State.ENGAGED
    assert np.allclose(r.target_p, held)        # re-indexado: sin salto
    s.omni_p = np.array([-0.08, 0, 0])
    r = s.tick()
    assert np.allclose(r.target_p, held + [0.01, 0, 0])


def test_clutch_already_pressed_at_start_requires_release():
    s = Sim(make_core())
    s.press()
    r = s.tick(5)
    assert r.state == State.HOLD
    s.press(False)
    s.tick()
    s.press()
    assert s.tick().state == State.ENGAGED


def test_late_button_message_does_not_engage():
    s = Sim(make_core(), button_msg=False)
    s.tick(3)                                    # hay pose antes que botón
    s.press()                                    # el primer mensaje llega ya pulsado
    assert s.tick(3).state == State.HOLD
    s.press(False)
    s.tick()
    s.press()
    assert s.tick().state == State.ENGAGED


def test_omni_timeout_stops_publishing_and_requires_reindex():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.send_omni = False
    r = s.tick(9)                 # 45 ms: todavía fresco
    assert r.publish_target
    r = s.tick(3)                 # 60 ms > 50 ms
    assert not r.publish_target and r.state == State.WAIT_DATA
    assert np.allclose(r.force_omni, 0)
    s.send_omni = True
    r = s.tick()
    assert r.state == State.HOLD   # clutch sigue pulsado, pero NO engancha
    r = s.tick(5)
    assert r.state == State.HOLD
    s.press(False)
    s.tick()
    s.press()
    assert s.tick().state == State.ENGAGED


def test_measured_timeout():
    s = Sim(make_core())
    s.tick()
    s.send_meas = False
    r = s.tick(int(0.29 / DT))
    assert r.publish_target
    r = s.tick(4)
    assert not r.publish_target


def test_nan_inputs_rejected():
    c = make_core()
    nan = float('nan')
    assert c.update_omni([nan, 0, 0], Q_ID, 1.0) is not None
    assert c.update_omni([0, 0, 0], [0, 0, 0, 0], 1.0) is not None
    assert c.update_omni([0, 0, 0], [nan, 0, 0, 1], 1.0) is not None
    assert c.update_measured([0, 0, float('inf')], Q_ID, 1.0) is not None
    assert c.update_wrench([nan, 0, 0], 1.0) is not None
    assert c.omni_t is None and c.meas_t is None and c.wrench_t is None


def test_units_plausibility_rejects_mm():
    c = make_core(units_scale=1.0)
    assert c.update_omni([120.0, 30.0, -40.0], Q_ID, 1.0) is not None   # mm sin escalar
    c2 = make_core(units_scale=0.001)
    assert c2.update_omni([120.0, 30.0, -40.0], Q_ID, 1.0) is None
    assert np.allclose(c2.omni_p, [0.12, 0.03, -0.04])


def test_measured_jump_reindexes():
    s = Sim(make_core())
    s.tick()
    s.press()
    assert s.tick().state == State.ENGAGED
    s.meas_p = P_ROBOT + [0.06, 0, 0]        # salto de 6 cm
    r = s.tick()
    assert r.state == State.HOLD
    assert any('saltó' in e for e in r.events)
    assert np.allclose(r.target_p, s.meas_p)
    assert s.tick(3).state == State.HOLD     # hace falta soltar y pulsar


def test_divergence_reindexes():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    # el robot no sigue (gate desarmado): el objetivo se aleja
    s.omni_p = np.array([0.08, 0, 0])        # objetivo +4 cm (ok)
    assert s.tick().state == State.ENGAGED
    s.omni_p = np.array([0.12, 0, 0])        # +6 cm > 5 cm
    r = s.tick()
    assert r.state == State.HOLD
    assert np.allclose(r.target_p, P_ROBOT)


def test_rate_limiter_inside_core():
    s = Sim(make_core(max_lin_speed_mps=0.1, max_divergence_m=1.0))
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.2, 0, 0])         # pide +10 cm de golpe
    r = s.tick()
    assert np.linalg.norm(r.target_p - P_ROBOT) <= 0.1 * DT + 1e-12


def test_orientation_relative():
    s = Sim(make_core(orientation_mode='relative', rot_scale=0.5,
                      R_omni_to_base=rpy_to_matrix(0, 0, math.pi / 2)))
    s.tick()
    s.press()
    s.tick()
    # el stylus gira 40° sobre su eje x (marco Omni) -> base: eje y, 20°
    s.omni_q = quat_from_axis_angle([1, 0, 0], math.radians(40))
    r = s.tick()
    expected = quat_mul(quat_from_axis_angle([0, 1, 0], math.radians(20)), Q_DOWN)
    assert quat_angle_between(r.target_q, expected) < 1e-9
    assert abs(np.linalg.norm(r.target_q) - 1) < 1e-12


# ---------------------------------------------------------------- fuerza
def test_force_rotation_sign_and_gating():
    R = rpy_to_matrix(0, 0, -math.pi / 2)   # Omni x -> base -y
    s = Sim(make_core(R_omni_to_base=R, haptic_sign=-1.0, force_rise_rate_nps=1e6))
    s.wrench = np.array([0.0, -1.0, 0.0])   # fuerza en -y de la base
    r = s.tick()
    assert np.allclose(r.force_omni, 0)     # clutch suelto -> 0
    assert np.allclose(r.force_preview, [-1.0, 0, 0])   # R^T(-y)=+x, signo -1
    s.press()
    r = s.tick()
    assert np.allclose(r.force_omni, [-1.0, 0, 0])
    s.press(False)
    assert np.allclose(s.tick().force_omni, 0)


def test_force_saturation_and_ramp_in_core():
    s = Sim(make_core(force_rise_rate_nps=50.0))
    s.wrench = np.array([0.0, 0.0, 9.0])
    s.tick()
    s.press()
    mags = [np.linalg.norm(s.tick().force_omni) for _ in range(100)]
    assert max(mags) <= HARD_MAX_FORCE_N + 1e-12
    assert np.all(np.diff([0.0] + mags) <= 50.0 * DT + 1e-9)
    assert abs(mags[-1] - HARD_MAX_FORCE_N) < 1e-9


def test_wrench_timeout_zero_force():
    s = Sim(make_core(force_rise_rate_nps=1e6))
    s.wrench = np.array([0.0, 0.0, 1.0])
    s.tick()
    s.press()
    assert np.linalg.norm(s.tick().force_omni) > 0.9
    s.wrench = None                         # deja de llegar
    r = s.tick(int(0.19 / DT))
    assert np.linalg.norm(r.force_omni) > 0.9
    r = s.tick(4)                           # > 0.2 s
    assert np.allclose(r.force_omni, 0)
    assert r.publish_target                 # la pose sigue publicándose


# ---------------------------------------------------------------- gate y re-indexado
@pytest.mark.parametrize('status', ['DISARMED', 'DISARMED:solicitado', 'FAULT:LIMITE_DE_FUERZA'])
def test_not_armed_target_follows_measured_after_release(status):
    s = Sim(make_core())
    s.status = status
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.08, 0, 0])
    r = s.tick()
    assert r.state == State.ENGAGED             # se puede probar con el gate desarmado
    s.press(False)
    r = s.tick()
    assert np.allclose(r.target_p, P_ROBOT)     # no guarda el objetivo desplazado
    s.meas_p = P_ROBOT + [0.0, 0.03, 0.0]       # alguien mueve el robot a mano
    r = s.tick()
    assert np.allclose(r.target_p, s.meas_p)


def test_arming_while_clutch_pressed_disengages():
    s = Sim(make_core())
    s.status = 'DISARMED'
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.08, 0, 0])
    s.tick()
    s.status = 'WAITING_INPUT'
    r = s.tick()
    assert r.state == State.HOLD and np.allclose(r.target_p, P_ROBOT)
    assert s.tick(5).state == State.HOLD        # hay que soltar y pulsar
    s.press(False)
    s.tick()
    s.press()
    assert s.tick().state == State.ENGAGED


def test_disarm_or_fault_while_engaged_drops_to_measured():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.04, 0, 0])
    s.tick()
    s.status = 'FAULT:POSE_MEDIDA_CADUCADA'
    r = s.tick()
    assert r.state == State.HOLD and np.allclose(r.target_p, P_ROBOT)


def test_hold_timeout_status_counts_as_armed():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.status = 'HOLD_TIMEOUT'
    assert s.tick(3).state == State.ENGAGED


def test_without_status_cannot_engage():
    s = Sim(make_core())
    s.status = None
    s.tick()
    s.press()
    assert s.tick(5).state == State.HOLD
    s.press(False)
    s.tick()
    s.press()
    assert s.tick().state == State.HOLD


def test_status_loss_while_engaged():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.status = None
    r = s.tick(int(0.49 / DT))
    assert r.state == State.ENGAGED
    r = s.tick(4)
    assert r.state == State.HOLD and np.allclose(r.target_p, P_ROBOT)


def test_reengage_keeps_near_target_without_drift():
    s = Sim(make_core())
    s.tick()
    for _ in range(10):                          # el robot queda 5 mm corto cada vez
        s.press()
        r = s.tick()
        assert np.allclose(r.target_p, P_ROBOT)
        s.omni_p = np.array([0.03, 0, 0])
        s.tick()
        s.meas_p = P_ROBOT + [0.010, 0, 0]
        s.tick()
        s.omni_p = np.zeros(3)
        s.tick()
        s.meas_p = P_ROBOT + [0.005, 0, 0]
        s.tick()
        s.press(False)
        s.tick()


def test_reengage_far_target_uses_measured():
    s = Sim(make_core())
    s.tick()
    s.press()
    s.tick()
    s.omni_p = np.array([0.08, 0, 0])            # objetivo +4 cm, robot quieto
    s.tick()
    s.press(False)
    s.tick()
    s.press()
    r = s.tick()
    assert r.state == State.ENGAGED and np.allclose(r.target_p, P_ROBOT)


# ---------------------------------------------------------------- pinza
def test_back_moves_gripper_on_press_only():
    s = Sim(make_core())
    assert s.c.update_back(False, s.t) is False
    assert s.c.update_back(True, s.t) is True
    assert s.c.update_back(True, s.t) is False       # mantenido: no repite
    assert s.c.update_back(False, s.t) is False


def test_first_back_message_pressed_does_not_move_gripper():
    s = Sim(make_core())
    assert s.c.update_back(True, s.t) is False
    s.c.update_back(False, s.t)
    assert s.c.update_back(True, s.t) is True


# ---------------------------------------------------------------- giro del lápiz
TIP = np.array([0.0, 0.0, -1.0])
Q_PEN = quat_from_axis_angle([1, 0, 0], math.radians(-25))     # lápiz inclinado, como al cogerlo
Q_ROBOT = quat_mul(quat_from_axis_angle([0, 1, 0], 0.3), Q_DOWN)
R_OMNI = rpy_to_matrix(math.pi / 2, 0.0, -math.pi / 2)


def wrist_sim(**kw):
    params = dict(orientation_mode='relative', rot_scale=1.0, wrist_axis=TIP,
                  R_omni_to_base=R_OMNI, max_divergence_rad=10.0)
    s = Sim(make_core(**{**params, **kw}))
    s.omni_q, s.meas_q = Q_PEN.copy(), Q_ROBOT.copy()
    s.tick()
    s.press()
    s.tick()
    return s


def rotate_pen(s, deg):
    """Gira el lápiz sobre su propio eje (marco local)."""
    s.omni_q = quat_mul(Q_PEN, quat_from_axis_angle(TIP, math.radians(deg)))
    return s.tick(5)                       # el limitador de velocidad necesita varios pasos


@pytest.mark.parametrize('deg', [40, -40])
def test_pen_roll_rotates_only_about_tool_axis(deg):
    r = rotate_pen(wrist_sim(), deg)
    expected = quat_mul(Q_ROBOT, quat_from_axis_angle([0, 0, 1], math.radians(deg)))
    assert quat_angle_between(r.target_q, expected) < 1e-6
    z = quat_to_matrix(r.target_q)[:, 2]
    assert np.allclose(z, quat_to_matrix(Q_ROBOT)[:, 2])       # la herramienta no se inclina


def test_pen_roll_beyond_180_degrees_is_continuous():
    s = wrist_sim(rot_scale=0.4)
    for deg in range(0, 261, 10):
        r = rotate_pen(s, deg)
    expected = quat_mul(Q_ROBOT, quat_from_axis_angle([0, 0, 1], math.radians(0.4 * 260)))
    assert quat_angle_between(r.target_q, expected) < 1e-6


def test_pen_tilt_is_still_applied_in_room_frame():
    s = wrist_sim()
    pen_axis = quat_to_matrix(Q_PEN) @ TIP
    tilt_axis = np.cross(pen_axis, [1.0, 0.0, 0.0])
    tilt_axis /= np.linalg.norm(tilt_axis)                      # perpendicular al lápiz
    s.omni_q = quat_mul(quat_from_axis_angle(tilt_axis, math.radians(20)), Q_PEN)
    r = s.tick()
    expected = quat_mul(quat_from_axis_angle(R_OMNI @ tilt_axis, math.radians(20)), Q_ROBOT)
    assert quat_angle_between(r.target_q, expected) < 1e-6


def test_wrist_axis_validation():
    with pytest.raises(ValueError):
        TeleopCore(TeleopParams(wrist_axis=[1.0, 0.0]))


@pytest.mark.parametrize('room_axis,tool_axis', [
    ([0, 0, 1], [1, 0, 0]),     # punta del lápiz a un lado -> la herramienta se inclina de lado
    ([0, 1, 0], [0, 1, 0]),     # punta arriba/abajo -> igual que antes
])
def test_tilt_frame_for_tool_pointing_down(room_axis, tool_axis):
    s = wrist_sim(tilt_frame_rpy=[0.0, math.pi / 2, 0.0], wrist_axis=[0.0, 0.0, 0.0])
    omni_axis = R_OMNI.T @ np.array(room_axis, dtype=float)
    s.omni_q = quat_mul(quat_from_axis_angle(omni_axis, math.radians(20)), Q_PEN)
    r = s.tick(5)
    expected = quat_mul(quat_from_axis_angle(tool_axis, math.radians(20)), Q_ROBOT)
    assert quat_angle_between(r.target_q, expected) < 1e-6


def test_tilt_to_the_left_moves_tool_tip_to_the_left():
    s = Sim(make_core(orientation_mode='relative', rot_scale=1.0, R_omni_to_base=R_OMNI,
                      tilt_frame_rpy=[0.0, math.pi / 2, 0.0], max_divergence_rad=10.0))
    s.omni_q, s.meas_q = Q_PEN.copy(), Q_DOWN.copy()
    s.tick()
    s.press()
    s.tick()
    left = quat_from_axis_angle(R_OMNI.T @ [0, 0, 1], math.radians(20))   # punta a la izquierda
    s.omni_q = quat_mul(left, Q_PEN)
    tip = quat_to_matrix(s.tick(5).target_q)[:, 2]
    assert tip[1] > 0.3 and tip[2] < -0.9 and abs(tip[0]) < 1e-6


# ---------------------------------------------------------------- modo muñeca
def joint_sim(**kw):
    params = dict(orientation_mode='wrist', rot_scale=1.0, max_divergence_rad=10.0)
    s = Sim(make_core(**{**params, **kw}))
    s.meas_q = Q_DOWN.copy()
    s.wrist = np.array([0.3, -0.2, 1.0])
    s.tick()
    s.press()
    s.tick()
    return s


@pytest.mark.parametrize('joint,axis', [(0, [1, 0, 0]), (1, [0, 1, 0]), (2, None)])
def test_each_wrist_joint_moves_a_single_rotation(joint, axis):
    s = joint_sim()
    s.wrist = s.wrist + np.eye(3)[joint] * math.radians(30)
    r = s.tick(5)
    q = quat_from_axis_angle(axis if axis else [0, 0, 1], math.radians(30))
    expected = quat_mul(q, Q_DOWN) if axis else quat_mul(Q_DOWN, q)
    assert quat_angle_between(r.target_q, expected) < 1e-6
    if axis is None:                                   # girar el lápiz no inclina
        assert np.allclose(quat_to_matrix(r.target_q)[:, 2], [0, 0, -1])


def test_wrist_mode_ignores_stylus_pose_orientation():
    s = joint_sim()
    s.omni_q = quat_from_axis_angle([0, 0, 1], 1.0)    # p. ej. al girar la base del Omni
    assert quat_angle_between(s.tick(5).target_q, Q_DOWN) < 1e-6


def test_wrist_signs_and_reindex_without_jump():
    s = joint_sim(wrist_signs=[-1.0, 0.0, 1.0])
    s.wrist = s.wrist + [math.radians(20), math.radians(25), 0.0]
    r = s.tick(5)
    expected = quat_mul(quat_from_axis_angle([1, 0, 0], math.radians(-20)), Q_DOWN)
    assert quat_angle_between(r.target_q, expected) < 1e-6
    s.meas_q = r.target_q.copy()
    s.press(False)
    s.tick()
    s.wrist = s.wrist + [0.5, 0.0, 0.0]                # recolocar la muñeca suelto
    s.tick()
    s.press()
    assert quat_angle_between(s.tick().target_q, r.target_q) < 1e-6


def test_wrist_mode_needs_fresh_joints():
    s = joint_sim()
    s.wrist = None
    r = s.tick(int(0.1 / DT))
    assert r.state == State.WAIT_DATA and not r.publish_target

