"""Testes de sanidade das constantes do firmware e do modelo físico."""

import math
from scara_sim import DYNAMIC_PARAMS, PROTOCOL_CONFIG, ROBOT_CONFIG


def test_geometry_matches_firmware() -> None:
    assert ROBOT_CONFIG.l1_mm == 228.0
    assert ROBOT_CONFIG.l2_mm == 136.5
    assert math.isclose(ROBOT_CONFIG.r_max_mm, 364.5)
    assert math.isclose(ROBOT_CONFIG.r_min_mm, 91.5)
    assert ROBOT_CONFIG.min_tool_radius_mm == 100.0


def test_step_scales_and_protocol() -> None:
    assert math.isclose(ROBOT_CONFIG.steps_per_mm_z, 1600.0)
    assert ROBOT_CONFIG.control_loop_hz == 100
    assert PROTOCOL_CONFIG.version == 2
    assert PROTOCOL_CONFIG.baud_rate == 921600


def test_dynamic_params_positive() -> None:
    assert DYNAMIC_PARAMS.m1_kg > 0.0
    assert DYNAMIC_PARAMS.m2_kg > 0.0
    assert DYNAMIC_PARAMS.m3_kg > 0.0
    assert DYNAMIC_PARAMS.gravity_m_s2 > 9.0
