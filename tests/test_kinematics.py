"""Testes unitários da cinemática direta, inversa e Jacobiano do SCARA."""

import math
import numpy as np
from scara_sim import ElbowBranch, JointState, ROBOT_CONFIG, ScaraKinematics


def test_forward_kinematics_known_poses() -> None:
    kin = ScaraKinematics()
    # Braço totalmente estendido ao longo de +X
    p = kin.forward(0.0, 0.0, 25.0)
    assert np.allclose(p, [ROBOT_CONFIG.l1_mm + ROBOT_CONFIG.l2_mm, 0.0, 25.0], atol=1e-9)

    # Ombro em 0, cotovelo em +90 deg
    p90 = kin.forward(0.0, math.pi / 2.0, 10.0)
    assert np.allclose(p90, [ROBOT_CONFIG.l1_mm, ROBOT_CONFIG.l2_mm, 10.0], atol=1e-9)


def test_inverse_forward_roundtrip_both_branches() -> None:
    kin = ScaraKinematics()
    target = (220.0, 110.0, 45.0)
    for branch in (ElbowBranch.DOWN, ElbowBranch.UP):
        res = kin.inverse(*target, branch=branch)
        assert res.reachable and res.joints is not None
        p_check = kin.forward(res.joints.q1, res.joints.q2, res.joints.z_mm)
        assert np.allclose(p_check, target, atol=1e-6)


def test_unreachable_targets_rejected() -> None:
    kin = ScaraKinematics()
    assert not kin.inverse(400.0, 0.0, 0.0).reachable
    assert not kin.inverse(50.0, 0.0, 0.0).reachable


def test_jacobian_matches_numerical_and_manipulability() -> None:
    kin = ScaraKinematics()
    q1, q2, z = 0.45, -0.85, 30.0
    J_ana = kin.jacobian(q1, q2)
    J_num = kin.numerical_jacobian(q1, q2, z)
    assert np.allclose(J_ana, J_num, atol=1e-6)
    assert math.isclose(abs(np.linalg.det(J_ana)), kin.manipulability(q2), rel_tol=1e-9)
    assert math.isclose(kin.manipulability(0.0), 0.0, abs_tol=1e-12)


def test_inverse_nearest_selects_closest_branch() -> None:
    kin = ScaraKinematics()
    ref = JointState(q1=0.6, q2=-0.9, z_mm=20.0)
    p = kin.forward(ref.q1, ref.q2, ref.z_mm)
    sol = kin.inverse_nearest(float(p[0]), float(p[1]), float(p[2]), q_ref=ref)
    assert sol.reachable and sol.joints is not None
    assert sol.branch == ElbowBranch.UP
