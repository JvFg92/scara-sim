"""Testes unitários do modelo dinâmico de Euler–Lagrange do SCARA."""

import math
import numpy as np
from scara_sim import DYNAMIC_PARAMS, ScaraDynamics


def test_inertia_matrix_symmetric_positive_definite() -> None:
    dyn = ScaraDynamics()
    for q2 in np.linspace(-math.pi, math.pi, 13):
        M = dyn.inertia_matrix(float(q2))
        assert np.allclose(M, M.T, atol=1e-12)
        eigvals = np.linalg.eigvalsh(M)
        assert np.all(eigvals > 0.0)


def test_passivity_skew_symmetry_mdot_minus_2c() -> None:
    """Verifica a propriedade fundamental: (M_dot - 2C) é antissimétrica."""
    dyn = ScaraDynamics()
    q2, q1d, q2d = 0.72, 1.35, -0.85
    M_dot = dyn.inertia_matrix_dot(q2, q2d)
    C = dyn.coriolis_matrix(q2, q1d, q2d)
    S = M_dot - 2.0 * C
    assert np.allclose(S + S.T, np.zeros((3, 3)), atol=1e-12)


def test_static_gravity_only_in_z() -> None:
    dyn = ScaraDynamics()
    res = dyn.inverse_dynamics(
        q_si=np.array([0.4, -0.6, 0.05]),
        q_dot_si=np.zeros(3),
        q_ddot_si=np.zeros(3),
    )
    assert math.isclose(res.total[0], 0.0, abs_tol=1e-12)
    assert math.isclose(res.total[1], 0.0, abs_tol=1e-12)
    assert math.isclose(res.total[2], DYNAMIC_PARAMS.m3_kg * DYNAMIC_PARAMS.gravity_m_s2, rel_tol=1e-12)


def test_forward_inverse_dynamics_consistency() -> None:
    dyn = ScaraDynamics()
    q = np.array([0.3, 0.9, 0.08])
    qd = np.array([0.5, -0.7, 0.02])
    qdd = np.array([1.2, -1.8, 0.4])

    eff = dyn.inverse_dynamics(q, qd, qdd, include_friction=True)
    qdd_rec = dyn.forward_dynamics(q, qd, eff.total, include_friction=True)
    assert np.allclose(qdd_rec, qdd, atol=1e-10)
