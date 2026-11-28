import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from fr3_teleop_support import safety as s  # noqa: E402

IDENT = (0.0, 0.0, 0.0, 1.0)


def rotz(angle):
    return (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0))


def make_core(**kw):
    lim = s.GateLimits(**kw)
    core = s.TeleopGateCore(lim)
    return core


def feed_measured(core, p, q, t):
    core.set_measured(p, q, t)


class TestMath(unittest.TestCase):
    def test_q_angle_and_rotate_towards(self):
        self.assertAlmostEqual(s.q_angle(IDENT, rotz(0.5)), 0.5, places=9)
        q = s.q_rotate_towards(IDENT, rotz(1.0), 0.25)
        self.assertAlmostEqual(s.q_angle(IDENT, q), 0.25, places=6)
        # si ya esta dentro del limite, devuelve el destino
        q2 = s.q_rotate_towards(IDENT, rotz(0.1), 0.25)
        self.assertAlmostEqual(s.q_angle(q2, rotz(0.1)), 0.0, places=9)

    def test_q_angle_shortest_path(self):
        q = rotz(0.3)
        qneg = tuple(-c for c in q)
        self.assertAlmostEqual(s.q_angle(IDENT, qneg), 0.3, places=9)

    def test_move_towards_and_box(self):
        p = s.move_towards((0, 0, 0), (1, 0, 0), 0.25)
        self.assertEqual(p, (0.25, 0.0, 0.0))
        self.assertEqual(s.move_towards((0, 0, 0), (0.1, 0, 0), 0.25), (0.1, 0, 0))
        self.assertEqual(s.clamp_box((2, -2, 0.5), (0, -1, 0), (1, 1, 1)), (1, -1, 0.5))
        self.assertTrue(s.inside_box((0.5, 0, 0.5), (0, -1, 0), (1, 1, 1)))
        self.assertFalse(s.inside_box((1.5, 0, 0.5), (0, -1, 0), (1, 1, 1)))

    def test_quaternion_validation(self):
        with self.assertRaises(ValueError):
            s.q_normalize((0, 0, 0, 0))
        with self.assertRaises(ValueError):
            s.q_normalize((float("nan"), 0, 0, 1))
        qn = s.q_normalize((0, 0, 0, 2))
        self.assertEqual(qn, (0.0, 0.0, 0.0, 1.0))

    def test_rotate_vec(self):
        v = s.q_rotate_vec(rotz(math.pi / 2), (1.0, 0.0, 0.0))
        self.assertAlmostEqual(v[0], 0.0, places=9)
        self.assertAlmostEqual(v[1], 1.0, places=9)


class TestGate(unittest.TestCase):
    def setUp(self):
        self.p0 = (0.4, 0.0, 0.4)
        self.core = make_core()

    def arm(self, t=0.0):
        feed_measured(self.core, self.p0, IDENT, t)
        return self.core.arm(t)

    def test_starts_disarmed_and_silent(self):
        self.assertIsNone(self.core.step(0.0, 0.005))
        self.assertEqual(self.core.state, "DISARMED")

    def test_arm_requires_fresh_measured_pose(self):
        ok, msg = self.core.arm(0.0)
        self.assertFalse(ok)
        feed_measured(self.core, self.p0, IDENT, 0.0)
        ok, _ = self.core.arm(1.0)  # caducada (1 s > 0.3 s)
        self.assertFalse(ok)
        ok, _ = self.core.arm(0.1)
        self.assertTrue(ok)

    def test_arm_refused_outside_workspace(self):
        feed_measured(self.core, (1.5, 0.0, 0.4), IDENT, 0.0)
        ok, msg = self.core.arm(0.0)
        self.assertFalse(ok)
        self.assertIn("caja", msg)

    def test_arm_waits_for_new_input(self):
        self.assertTrue(self.arm()[0])
        self.core.push_input(self.p0, IDENT, -1.0)  # mensaje anterior al armado
        self.core.last_in_t = None
        p, q = self.core.step(0.01, 0.005)
        self.assertEqual(p, self.p0)
        self.assertEqual(self.core.state, "WAITING_INPUT")

    def test_tracking_is_speed_limited(self):
        self.assertTrue(self.arm()[0])
        target = (0.45, 0.0, 0.4)  # 5 cm mas lejos
        t = 0.0
        feed_measured(self.core, self.p0, IDENT, t)
        self.core.push_input(target, IDENT, t)
        p, _ = self.core.step(t, 0.005)
        # 0.10 m/s * 0.005 s = 0.5 mm por ciclo
        self.assertAlmostEqual(p[0] - self.p0[0], 0.0005, places=6)
        self.assertEqual(self.core.state, "TRACKING")

    def test_lead_limit_when_robot_does_not_follow(self):
        self.assertTrue(self.arm()[0])
        target = (0.60, 0.0, 0.4)
        t = 0.0
        for _ in range(2000):  # 10 s simulados
            t += 0.005
            feed_measured(self.core, self.p0, IDENT, t)  # el robot no se mueve
            self.core.push_input(target, IDENT, t)
            p, _ = self.core.step(t, 0.005)
        # nunca mas de 2 cm por delante de la pose medida
        self.assertLessEqual(s.v_norm(s.v_sub(p, self.p0)), 0.02 + 1e-9)

    def test_workspace_clamp(self):
        lim = s.GateLimits(max_lin_speed=10.0, max_lead_lin=10.0)
        core = s.TeleopGateCore(lim)
        core.set_measured(self.p0, IDENT, 0.0)
        core.arm(0.0)
        t = 0.0
        for _ in range(200):
            t += 0.005
            core.set_measured(self.p0, IDENT, t)
            core.push_input((3.0, 0.0, 0.4), IDENT, t)
            p, _ = core.step(t, 0.005)
        self.assertAlmostEqual(p[0], lim.ws_max[0], places=9)

    def test_tilt_limit(self):
        lim = s.GateLimits(max_ang_speed=100.0, max_lead_ang=3.0)
        core = s.TeleopGateCore(lim)
        core.set_measured(self.p0, IDENT, 0.0)
        core.arm(0.0)
        t = 0.0
        for _ in range(400):
            t += 0.005
            core.set_measured(self.p0, IDENT, t)
            core.push_input(self.p0, rotz(math.radians(90.0)), t)
            _, q = core.step(t, 0.005)
        self.assertLessEqual(s.q_angle(IDENT, q), lim.max_tilt + 1e-6)

    def test_input_timeout_holds_at_measured_pose(self):
        self.assertTrue(self.arm()[0])
        t = 0.0
        for _ in range(40):
            t += 0.005
            feed_measured(self.core, self.p0, IDENT, t)
            self.core.push_input((0.45, 0.0, 0.4), IDENT, t)
            self.core.step(t, 0.005)
        self.assertEqual(self.core.state, "TRACKING")
        # el robot se ha movido un poco y dejan de llegar mensajes
        moved = (0.41, 0.0, 0.4)
        t += 0.5
        feed_measured(self.core, moved, IDENT, t)
        p, _ = self.core.step(t, 0.005)
        self.assertEqual(self.core.state, "HOLD_TIMEOUT")
        self.assertEqual(p, moved)

    def test_resume_after_hold_starts_from_measured(self):
        self.assertTrue(self.arm()[0])
        t = 0.0
        feed_measured(self.core, self.p0, IDENT, t)
        self.core.push_input((0.45, 0.0, 0.4), IDENT, t)
        self.core.step(t, 0.005)
        t += 0.5
        feed_measured(self.core, self.p0, IDENT, t)
        self.core.step(t, 0.005)
        self.assertEqual(self.core.state, "HOLD_TIMEOUT")
        pos = (0.42, 0.0, 0.4)
        t += 0.1
        feed_measured(self.core, pos, IDENT, t)
        self.core.push_input((0.5, 0.0, 0.4), IDENT, t)
        p, _ = self.core.step(t, 0.005)
        self.assertEqual(self.core.state, "TRACKING")
        self.assertLess(abs(p[0] - pos[0]), 0.001)

    def test_stale_measured_pose_faults(self):
        self.assertTrue(self.arm()[0])
        p, _ = self.core.step(5.0, 0.005)  # sin pose medida nueva
        self.assertEqual(self.core.state, "FAULT")
        self.assertFalse(self.core.armed)
        self.assertIn("POSE_MEDIDA", self.core.reason)

    def test_force_limit_faults_and_freezes_at_measured(self):
        core = make_core(force_limit=10.0)
        core.set_measured(self.p0, IDENT, 0.0)
        core.set_force(1.0, 0.0)
        self.assertTrue(core.arm(0.0)[0])
        t = 0.0
        pressed = (0.40, 0.0, 0.38)
        for _ in range(10):
            t += 0.005
            core.set_measured(pressed, IDENT, t)
            core.set_force(1.0, t)
            core.push_input((0.40, 0.0, 0.30), IDENT, t)
            core.step(t, 0.005)
        t += 0.005
        core.set_measured(pressed, IDENT, t)
        core.set_force(12.0, t)
        p, _ = core.step(t, 0.005)
        self.assertEqual(core.state, "FAULT")
        self.assertEqual(core.reason, "LIMITE_DE_FUERZA")
        self.assertEqual(p, pressed)  # objetivo = pose medida: la fuerza del muelle cae a ~0
        # una vez en fallo, no vuelve a seguir al teleop
        t += 0.005
        core.set_measured(pressed, IDENT, t)
        core.set_force(0.0, t)
        core.push_input((0.40, 0.0, 0.30), IDENT, t)
        p2, _ = core.step(t, 0.005)
        self.assertEqual(p2, pressed)

    def test_force_guard_needs_force_data(self):
        core = make_core(force_limit=10.0)
        core.set_measured(self.p0, IDENT, 0.0)
        ok, msg = core.arm(0.0)
        self.assertFalse(ok)
        core.set_force(0.0, 0.0)
        self.assertTrue(core.arm(0.0)[0])
        core.set_measured(self.p0, IDENT, 1.0)
        core.step(1.0, 0.005)  # la fuerza esta caducada
        self.assertEqual(core.reason, "FUERZA_CADUCADA")

    def test_invalid_input_rejected(self):
        self.assertTrue(self.arm()[0])
        self.assertIsNotNone(self.core.push_input((float("nan"), 0, 0), IDENT, 0.0))
        self.assertIsNotNone(self.core.push_input((0, 0, 0), (0, 0, 0, 0), 0.0))
        self.assertIsNone(self.core.push_input((0.4, 0, 0.4), IDENT, 0.0))

    def test_disarm_freezes_at_measured(self):
        self.assertTrue(self.arm()[0])
        moved = (0.41, 0.0, 0.4)
        feed_measured(self.core, moved, IDENT, 0.1)
        self.core.disarm(0.1)
        p, _ = self.core.step(0.1, 0.005)
        self.assertEqual(p, moved)
        self.assertEqual(self.core.state, "DISARMED")


class TestWrench(unittest.TestCase):
    def test_deadband_scale_and_saturation(self):
        wp = s.WrenchProcessor(lpf_hz=0.0, deadband_n=0.5, scale=0.1, max_force_n=1.5)
        contact, haptic = wp.feed([0.3, 0, 0, 0, 0, 0], 0.01)
        self.assertEqual(haptic[:3], (0.0, 0.0, 0.0))  # dentro de la zona muerta
        contact, haptic = wp.feed([10.5, 0, 0, 0, 0, 0], 0.01)
        self.assertAlmostEqual(haptic[0], 1.0, places=9)  # (10.5-0.5)*0.1
        contact, haptic = wp.feed([100.0, 0, 0, 0, 0, 0], 0.01)
        self.assertAlmostEqual(haptic[0], 1.5, places=9)  # saturado
        self.assertAlmostEqual(contact[0], 100.0, places=9)  # la fuerza fisica no se satura

    def test_direction_preserved_on_saturation(self):
        wp = s.WrenchProcessor(lpf_hz=0.0, deadband_n=0.0, scale=1.0, max_force_n=1.0)
        _, haptic = wp.feed([3.0, 4.0, 0.0, 0, 0, 0], 0.01)
        self.assertAlmostEqual(haptic[0], 0.6, places=9)
        self.assertAlmostEqual(haptic[1], 0.8, places=9)

    def test_sign_and_torque_zeroed(self):
        wp = s.WrenchProcessor(lpf_hz=0.0, deadband_n=0.0, scale=0.1, max_force_n=5.0, sign=-1.0)
        _, haptic = wp.feed([10.0, 0, 0, 1.0, 1.0, 1.0], 0.01)
        self.assertAlmostEqual(haptic[0], -1.0, places=9)
        self.assertEqual(haptic[3:], (0.0, 0.0, 0.0))

    def test_zeroing_removes_bias(self):
        wp = s.WrenchProcessor(lpf_hz=0.0, deadband_n=0.0, scale=1.0, max_force_n=100.0)
        wp.begin_zeroing(0.5)
        for _ in range(60):
            wp.feed([2.0, -1.0, 0.5, 0, 0, 0], 0.01)
        self.assertFalse(wp.zeroing)
        contact, _ = wp.feed([2.0, -1.0, 0.5, 0, 0, 0], 0.01)
        self.assertAlmostEqual(contact[0], 0.0, places=9)
        contact, _ = wp.feed([5.0, -1.0, 0.5, 0, 0, 0], 0.01)
        self.assertAlmostEqual(contact[0], 3.0, places=9)

    def test_lowpass_converges(self):
        lp = s.LowPass(10.0)
        y = None
        for _ in range(500):
            y = lp.update([1.0], 0.005)
        self.assertAlmostEqual(y[0], 1.0, places=3)

    def test_invalid_wrench_ignored(self):
        wp = s.WrenchProcessor()
        self.assertIsNone(wp.feed([float("nan")] * 6, 0.01))
        self.assertIsNone(wp.feed([0.0] * 5, 0.01))


if __name__ == "__main__":
    unittest.main()
