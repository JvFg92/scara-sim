"""Modelagem dinâmica analítica do manipulador SCARA RRP via Euler–Lagrange.

Implementa as equações de movimento no Sistema Internacional (SI):

.. math::

    \\boldsymbol{\\tau} = M(\\mathbf{q})\\ddot{\\mathbf{q}}
    + C(\\mathbf{q}, \\dot{\\mathbf{q}})\\dot{\\mathbf{q}}
    + \\mathbf{g}(\\mathbf{q}) + B\\dot{\\mathbf{q}}

onde :math:`\\mathbf{q} = [q_1\\;(\\text{rad}),\\; q_2\\;(\\text{rad}),\\; z\\;(\\text{m})]^T`
e :math:`\\boldsymbol{\\tau} = [\\tau_1\\;(\\text{N}\\cdot\\text{m}),\\;
\\tau_2\\;(\\text{N}\\cdot\\text{m}),\\; f_z\\;(\\text{N})]^T`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np

from .config import DYNAMIC_PARAMS, ROBOT_CONFIG, DynamicParams, RobotConfig


@dataclass(frozen=True)
class EffortBreakdown:
    """Decomposição dos esforços generalizados por termo físico.

    Attributes:
        inertial: Parcela inercial :math:`M(q)\\ddot{q}` (N·m, N·m, N).
        coriolis: Parcela de Coriolis e centrífuga :math:`C(q,\\dot{q})\\dot{q}` (N·m, N·m, N).
        gravity: Parcela gravitacional :math:`g(q)` (N·m, N·m, N).
        friction: Parcela de atrito viscoso :math:`B\\dot{q}` (N·m, N·m, N).
        total: Esforço total :math:`\\boldsymbol{\\tau}` requerido pelos atuadores.
    """

    inertial: np.ndarray
    coriolis: np.ndarray
    gravity: np.ndarray
    friction: np.ndarray
    total: np.ndarray


class ScaraDynamics:
    """Modelo dinâmico inverso e direto do SCARA (Euler–Lagrange).

    Args:
        robot_cfg: Parâmetros geométricos (:math:`L_1, L_2` convertidos para metros).
        dyn_params: Parâmetros inerciais, gravitacionais e de atrito no SI.
    """

    def __init__(
        self,
        robot_cfg: RobotConfig = ROBOT_CONFIG,
        dyn_params: DynamicParams = DYNAMIC_PARAMS,
    ) -> None:
        self.robot_cfg = robot_cfg
        self.p = dyn_params
        self.l1_m = robot_cfg.l1_mm / 1000.0
        self.l2_m = robot_cfg.l2_mm / 1000.0

        # Constantes inerciais agrupadas
        self.alpha = (
            self.p.i1_kg_m2
            + self.p.i2_kg_m2
            + self.p.m1_kg * self.p.lc1_m**2
            + (self.p.m2_kg + self.p.m3_kg) * self.l1_m**2
            + self.p.m2_kg * self.p.lc2_m**2
            + self.p.m3_kg * self.l2_m**2
        )
        self.beta = (self.p.m2_kg * self.p.lc2_m + self.p.m3_kg * self.l2_m) * self.l1_m
        self.delta = self.p.i2_kg_m2 + self.p.m2_kg * self.p.lc2_m**2 + self.p.m3_kg * self.l2_m**2
        self.B = np.diag([self.p.b1_nms_rad, self.p.b2_nms_rad, self.p.b3_ns_m]).astype(float)

    def inertia_matrix(self, q2: float) -> np.ndarray:
        """Retorna a matriz de inércia simétrica definida positiva :math:`M(q) \\in \\mathbb{R}^{3 \\times 3}`."""
        c2 = math.cos(q2)
        m11 = self.alpha + 2.0 * self.beta * c2
        m12 = self.delta + self.beta * c2
        m22 = self.delta
        return np.array(
            [
                [m11, m12, 0.0],
                [m12, m22, 0.0],
                [0.0, 0.0, self.p.m3_kg],
            ],
            dtype=float,
        )

    def inertia_matrix_dot(self, q2: float, q2_dot: float) -> np.ndarray:
        """Retorna a derivada temporal :math:`\\dot{M}(q, \\dot{q})` (para verificação de passividade)."""
        h = -self.beta * math.sin(q2)
        return np.array(
            [
                [2.0 * h * q2_dot, h * q2_dot, 0.0],
                [h * q2_dot, 0.0, 0.0],
                [0.0, 0.0, 0.0],
            ],
            dtype=float,
        )

    def coriolis_matrix(self, q2: float, q1_dot: float, q2_dot: float) -> np.ndarray:
        """Retorna a matriz de Coriolis e centrífuga :math:`C(q, \\dot{q})` via símbolos de Christoffel.

        Satisfaz a propriedade fundamental de antissimetria :math:`(\\dot{M} - 2C)^T = -(\\dot{M} - 2C)`.
        """
        h = -self.beta * math.sin(q2)
        return np.array(
            [
                [h * q2_dot, h * (q1_dot + q2_dot), 0.0],
                [-h * q1_dot, 0.0, 0.0],
                [0.0, 0.0, 0.0],
            ],
            dtype=float,
        )

    def gravity_vector(self) -> np.ndarray:
        """Retorna o vetor gravitacional :math:`\\mathbf{g}(q) = [0, 0, m_3 g]^T`."""
        return np.array([0.0, 0.0, self.p.m3_kg * self.p.gravity_m_s2], dtype=float)

    def friction_vector(self, q_dot_si: np.ndarray) -> np.ndarray:
        """Retorna os esforços de atrito viscoso :math:`B\\dot{\\mathbf{q}}`."""
        return self.B @ np.asarray(q_dot_si, dtype=float)

    def inverse_dynamics(
        self,
        q_si: np.ndarray,
        q_dot_si: np.ndarray,
        q_ddot_si: np.ndarray,
        include_friction: bool = True,
    ) -> EffortBreakdown:
        """Calcula a dinâmica inversa no SI (:math:`z` em metros).

        Args:
            q_si: ``[q1 (rad), q2 (rad), z (m)]``.
            q_dot_si: ``[q1_dot (rad/s), q2_dot (rad/s), z_dot (m/s)]``.
            q_ddot_si: ``[q1_ddot (rad/s²), q2_ddot (rad/s²), z_ddot (m/s²)]``.
            include_friction: Se ``True``, soma o termo viscoso :math:`B\\dot{q}`.

        Returns:
            Instância de :class:`EffortBreakdown` com cada parcela e o total.
        """
        q = np.asarray(q_si, dtype=float)
        qd = np.asarray(q_dot_si, dtype=float)
        qdd = np.asarray(q_ddot_si, dtype=float)

        M = self.inertia_matrix(float(q[1]))
        C = self.coriolis_matrix(float(q[1]), float(qd[0]), float(qd[1]))
        inertial = M @ qdd
        coriolis = C @ qd
        gravity = self.gravity_vector()
        friction = self.friction_vector(qd) if include_friction else np.zeros(3, dtype=float)
        total = inertial + coriolis + gravity + friction

        return EffortBreakdown(
            inertial=inertial,
            coriolis=coriolis,
            gravity=gravity,
            friction=friction,
            total=total,
        )

    def inverse_dynamics_mm(
        self,
        q_mm: np.ndarray,
        q_dot_mm: np.ndarray,
        q_ddot_mm: np.ndarray,
        include_friction: bool = True,
    ) -> EffortBreakdown:
        """Atalho da dinâmica inversa aceitando o eixo Z nas unidades do firmware (mm, mm/s, mm/s²)."""
        scale = np.array([1.0, 1.0, 1e-3], dtype=float)
        return self.inverse_dynamics(
            np.asarray(q_mm, dtype=float) * scale,
            np.asarray(q_dot_mm, dtype=float) * scale,
            np.asarray(q_ddot_mm, dtype=float) * scale,
            include_friction=include_friction,
        )

    def forward_dynamics(
        self,
        q_si: np.ndarray,
        q_dot_si: np.ndarray,
        tau: np.ndarray,
        include_friction: bool = True,
    ) -> np.ndarray:
        """Calcula a aceleração articular :math:`\\ddot{\\mathbf{q}}` a partir dos esforços :math:`\\boldsymbol{\\tau}`."""
        q = np.asarray(q_si, dtype=float)
        qd = np.asarray(q_dot_si, dtype=float)
        tau_arr = np.asarray(tau, dtype=float)

        M = self.inertia_matrix(float(q[1]))
        C = self.coriolis_matrix(float(q[1]), float(qd[0]), float(qd[1]))
        rhs = tau_arr - (C @ qd) - self.gravity_vector()
        if include_friction:
            rhs = rhs - self.friction_vector(qd)
        return np.linalg.solve(M, rhs)

    def kinetic_and_potential_energy(self, q_si: np.ndarray, q_dot_si: np.ndarray) -> Tuple[float, float]:
        """Retorna as energias cinética :math:`K` e potencial :math:`U` em Joules."""
        q = np.asarray(q_si, dtype=float)
        qd = np.asarray(q_dot_si, dtype=float)
        M = self.inertia_matrix(float(q[1]))
        K = 0.5 * float(qd.T @ M @ qd)
        U = float(self.p.m3_kg * self.p.gravity_m_s2 * q[2])
        return K, U
