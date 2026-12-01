from fr3_operator_ui.model import (EventTracker, Snapshot, build_view, grams,
                                   parse_omni_health, parse_omni_log,
                                   translate_arm_reply)

NOW = 100.0


def ready(**kw):
    s = Snapshot(gate_status="DISARMED", gate_status_t=NOW, measured_p=(0.5, 0.0, 0.5),
                 measured_t=NOW, contact_force=0.2, contact_t=NOW, gripper_width=0.078,
                 gripper_t=NOW, omni_publishers=1, clutch_pressed=False, omni_state="HOLD",
                 omni_state_t=NOW, omni_mode="FINO", teleop_publishers=1, controller_ready=True)
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def test_paused_ready_can_activate():
    v = build_view(ready(), NOW)
    assert v.phase == "PAUSED" and v.can_activate and not v.armed


def test_clutch_pressed_blocks_activation():
    v = build_view(ready(clutch_pressed=True), NOW)
    assert not v.can_activate and "Suelte" in v.activate_hint


def test_missing_omni_not_ready():
    v = build_view(ready(omni_publishers=0), NOW)
    assert v.phase == "NOT_READY" and not v.can_activate


def test_gripper_missing_is_not_blocking():
    v = build_view(ready(gripper_t=None), NOW)
    assert v.phase == "PAUSED" and v.can_activate


def test_no_comm_when_status_stale():
    v = build_view(ready(gate_status_t=NOW - 5), NOW)
    assert v.phase == "NO_COMM" and not v.can_activate


def test_armed_idle_and_moving():
    assert build_view(ready(gate_status="TRACKING"), NOW).phase == "ACTIVE_IDLE"
    v = build_view(ready(gate_status="TRACKING", omni_state="ENGAGED"), NOW)
    assert v.phase == "ACTIVE_MOVING" and v.moving


def test_moving_fallback_to_clutch_without_omni_log():
    v = build_view(ready(gate_status="TRACKING", omni_state_t=None, clutch_pressed=True), NOW)
    assert v.moving


def test_force_fault_text_and_reactivation():
    v = build_view(ready(gate_status="FAULT:LIMITE_DE_FUERZA"), NOW)
    assert v.phase == "FAULT" and "FUERZA" in v.title and v.can_activate


def test_lost_pose_fault_blocks_reactivation():
    v = build_view(ready(gate_status="FAULT:POSE_MEDIDA_CADUCADA"), NOW)
    assert v.phase == "FAULT" and not v.can_activate


def test_force_levels():
    assert build_view(ready(contact_force=0.5), NOW).force_level == "none"
    assert build_view(ready(contact_force=3.0), NOW).force_level == "low"
    assert build_view(ready(contact_force=6.0), NOW).force_level == "mid"
    assert build_view(ready(contact_force=9.0), NOW).force_level == "high"


def test_edge_warning_only_when_armed():
    s = ready(measured_p=(0.79, 0.0, 0.5))
    assert build_view(s, NOW).edge_warning is None
    s.gate_status = "TRACKING"
    assert "delante" in build_view(s, NOW).edge_warning


def test_parse_omni_log():
    assert parse_omni_log("[HOLD] [FINO] in: omni 1000 Hz") == ("HOLD", "FINO")
    assert parse_omni_log("Estado: ENGAGED") == ("ENGAGED", None)
    assert parse_omni_log("Modo GRUESO: suelta los botones y pulsa el clutch") == (None, "GRUESO")
    assert parse_omni_log("omni_teleop listo: 200 Hz, modo FINO, escala") == (None, "FINO")
    assert parse_omni_log("otra cosa") == (None, None)


def test_translations_and_grams():
    assert "zona de trabajo" in translate_arm_reply(
        False, "la pose actual esta fuera de la caja de trabajo")
    assert grams(9.81) == 1000


def test_event_tracker():
    t = EventTracker()
    t.update(build_view(ready(), NOW))
    ev = t.update(build_view(ready(gate_status="FAULT:LIMITE_DE_FUERZA"), NOW))
    assert ev and ev[0][0] == "error"
    t.update(build_view(ready(gate_status="TRACKING"), NOW))
    assert t.update(build_view(ready(gate_status="TRACKING", omni_state="ENGAGED"), NOW)) == []


def test_omni_rate_from_teleop_log_has_priority():
    s = ready(omni_rate=0, omni_rate_t=NOW)
    assert build_view(s, NOW).phase == "NOT_READY"
    assert build_view(ready(omni_publishers=0, omni_rate=480, omni_rate_t=NOW), NOW).phase == "PAUSED"


def test_old_omni_rate_falls_back_to_publishers():
    assert build_view(ready(omni_rate=0, omni_rate_t=NOW - 30), NOW).phase == "PAUSED"


def test_parse_omni_health_inhibit_is_not_permanent():
    line = "[HOLD] [FINO] in: omni 480 Hz, measured 200 Hz"
    assert parse_omni_health(line) == (480, False)
    assert parse_omni_health(line + " | INHIBIDO") == (480, True)
    assert parse_omni_health("2 publicadores en /teleop/target_pose_raw (debe haber 1).") == (None, True)
    assert parse_omni_health("omni_teleop listo: 200 Hz, modo FINO") == (None, False)
    assert parse_omni_health("Estado: HOLD") == (None, None)

