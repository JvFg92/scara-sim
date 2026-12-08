"""Testes unitários do planejamento de trajetória e da camada de segurança."""

import math
import numpy as np
from scara_sim import (
    ElbowBranch,
    Fault,
    JointLimits,
    JointState,
    SafetyMonitor,
    TrajectoryPlanner,
)


def test_quintic_joint_trajectory_boundaries_and_safety() -> None:
    planner = TrajectoryPlanner()
    monitor = SafetyMonitor()
    q0 = JointState(0.0, 0.5, 20.0)
    q1 = JointState(0.6, 1.1, 80.0)

    traj = planner.plan_joint_ptp(q0, q1, duration_s=4.0)
    assert np.allclose(traj.q[0], q0.as_array(), atol=1e-9)
    assert np.allclose(traj.q[-1], q1.as_array(), atol=1e-9)
    assert np.allclose(traj.q_dot[0], np.zeros(3), atol=1e-9)
    assert np.allclose(traj.q_dot[-1], np.zeros(3), atol=1e-9)

    verdict = monitor.validate_trajectory(traj.t, traj.q, traj.q_dot)
    assert verdict.ok, verdict.message


def test_cartesian_linear_path_is_straight_and_safe() -> None:
    planner = TrajectoryPlanner()
    monitor = SafetyMonitor()
    p0 = (260.0, -40.0, 20.0)
    p1 = (200.0, 120.0, 70.0)

    traj = planner.plan_cartesian_linear(p0, p1, duration_s=3.5, branch=ElbowBranch.DOWN)
    assert np.allclose(traj.xyz[0], p0, atol=1e-5)
    assert np.allclose(traj.xyz[-1], p1, atol=1e-5)

    # Verifica colinearidade no plano XY
    v_line = np.array(p1[:2]) - np.array(p0[:2])
    v_line /= np.linalg.norm(v_line)
    for pt in traj.xyz[:, :2]:
        rel = pt - np.array(p0[:2])
        perp = abs(rel[0] * v_line[1] - rel[1] * v_line[0])
        assert perp < 1e-4

    verdict = monitor.validate_trajectory(traj.t, traj.q, traj.q_dot)
    assert verdict.ok, verdict.message


def test_safety_detects_all_critical_faults() -> None:
    monitor = SafetyMonitor()
    limits = JointLimits.default()
    cur = JointState(0.0, 0.8, 30.0)

    # 1. BAD_SETPOINT (NaN)
    assert monitor.check_setpoint(JointState(math.nan, 0.8, 30.0), cur, limits).fault == Fault.BAD_SETPOINT

    # 2. OUT_OF_LIMITS
    v_lim = monitor.check_setpoint(JointState(3.0, 0.8, 30.0), cur, limits)
    assert v_lim.fault == Fault.OUT_OF_LIMITS and v_lim.joint == 0

    # 3. SETPOINT_JUMP
    v_jmp = monitor.check_setpoint(JointState(0.5, 0.8, 30.0), cur, limits)
    assert v_jmp.fault == Fault.SETPOINT_JUMP and v_jmp.joint == 0

    # 4. INSIDE_BASE (cotovelo dobrado aproximando TCP da coluna central r < 100 mm)
    wide = JointLimits(-math.pi, math.pi, -math.pi, math.pi, 0.0, 150.0)
    cur_near = JointState(0.0, 2.90, 30.0)
    want_in = JointState(0.0, 3.00, 30.0)
    assert monitor.check_setpoint(want_in, cur_near, wide).fault == Fault.INSIDE_BASE

    # 5. TCP_SPEED
    monitor.reset_tool_monitor()
    v_spd = monitor.check_tool_tick(cur, np.array([2.5, 0.0, 0.0]), dt_s=0.01)
    assert v_spd.fault == Fault.TCP_SPEED


def test_multi_waypoint_chaining() -> None:
    planner = TrajectoryPlanner()
    wps = [(260.0, 0.0, 20.0), (220.0, 100.0, 60.0), (180.0, 80.0, 20.0)]
    traj = planner.plan_waypoints(wps, mode="cartesian", segment_duration_s=2.0)
    assert math.isclose(traj.duration_s, 4.0, rel_tol=1e-6)
    assert np.allclose(traj.xyz[0], wps[0], atol=1e-5)
    assert np.allclose(traj.xyz[-1], wps[-1], atol=1e-5)
