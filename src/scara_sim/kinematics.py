"""Cinemática direta, inversa, Jacobiano geométrico e manipulabilidade do SCARA.

Espelha fielmente as equações e o referencial matemático de ``Kinematics.hpp``:
:math:`q_1` em radianos a partir de :math:`+X` em torno do eixo :math:`Z` da base,
:math:`q_2` em radianos relativo ao elo 1 e :math:`z` em milímetros.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional, Tuple

import numpy as np

from .config import ROBOT_CONFIG, RobotConfig


class ElbowBranch(IntEnum):
    """Seleção de ramo da solução analítica de cinemática inversa.

    Attributes:
        DOWN: Configuração *elbow-down* (:math:`q_2 \\ge 0`).
        UP: Configuração *elbow-up* (:math:`q_2 \\le 0`).
    """

    DOWN = 1
    UP = -1


@dataclass(frozen=True)
class JointState:
    """Pose articular no referencial matemático do firmware.

    Attributes:
        q1: Ângulo do ombro em radianos.
        q2: Ângulo relativo do cotovelo em radianos.
        z_mm: Altura do eixo prismático Z em milímetros.
    """

    q1: float
    q2: float
    z_mm: float

    def as_array(self) -> np.ndarray:
        """Retorna ``[q1, q2, z_mm]`` como vetor NumPy."""
        return np.array([self.q1, self.q2, self.z_mm], dtype=float)


@dataclass(frozen=True)
class IKResult:
    """Resultado da resolução da cinemática inversa analítica.

    Attributes:
        reachable: ``True`` se o ponto cartesiano pertence ao espaço de trabalho.
        joints: Solução articular :class:`JointState`, ou ``None`` se inalcançável.
        branch: Ramo do cotovelo utilizado na solução.
        reason: Mensagem explicativa quando ``reachable`` for ``False``.
    """

    reachable: bool
    joints: Optional[JointState]
    branch: ElbowBranch
    reason: str = ""


def wrap_angle(angle_rad: float) -> float:
    """Normaliza um ângulo em radianos para o intervalo :math:`[-\\pi, \\pi]`."""
    return float((angle_rad + math.pi) % (2.0 * math.pi) - math.pi)


class ScaraKinematics:
    """Modelo cinemático completo do robô SCARA RRP.

    Args:
        config: Configuração geométrica do manipulador. Por padrão utiliza
            :data:`scara_sim.config.ROBOT_CONFIG`.
    """

    def __init__(self, config: RobotConfig = ROBOT_CONFIG) -> None:
        self.cfg = config

    def forward(self, q1: float, q2: float, z_mm: float) -> np.ndarray:
        """Calcula a posição cartesiana :math:`(x, y, z)` do TCP em mm.

        .. math::

            x = L_1 \\cos(q_1) + L_2 \\cos(q_1 + q_2), \\quad
            y = L_1 \\sin(q_1) + L_2 \\sin(q_1 + q_2), \\quad
            z = z_{\\text{mm}}
        """
        s = q1 + q2
        x = self.cfg.l1_mm * math.cos(q1) + self.cfg.l2_mm * math.cos(s)
        y = self.cfg.l1_mm * math.sin(q1) + self.cfg.l2_mm * math.sin(s)
        return np.array([x, y, z_mm], dtype=float)

    def forward_frames(self, q1: float, q2: float, z_mm: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Retorna as coordenadas 3D ``(p_ombro, p_cotovelo, p_tcp)`` em mm.

        Útil para renderização 3D e verificação de interferência geométrica.
        """
        p0 = np.array([0.0, 0.0, z_mm], dtype=float)
        p1 = np.array(
            [self.cfg.l1_mm * math.cos(q1), self.cfg.l1_mm * math.sin(q1), z_mm],
            dtype=float,
        )
        p2 = self.forward(q1, q2, z_mm)
        return p0, p1, p2

    def inverse(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        branch: ElbowBranch = ElbowBranch.DOWN,
        eps: float = 1e-9,
    ) -> IKResult:
        """Resolve a cinemática inversa analítica para :math:`(x, y, z)` em mm.

        Args:
            x_mm: Coordenada X desejada do TCP em mm.
            y_mm: Coordenada Y desejada do TCP em mm.
            z_mm: Coordenada Z desejada do TCP em mm.
            branch: Ramo desejado (:attr:`ElbowBranch.DOWN` ou :attr:`ElbowBranch.UP`).
            eps: Tolerância numérica nas fronteiras de alcance.

        Returns:
            Instância de :class:`IKResult`.
        """
        l1 = self.cfg.l1_mm
        l2 = self.cfg.l2_mm
        r2 = x_mm * x_mm + y_mm * y_mm
        r = math.sqrt(r2)

        if r > l1 + l2 + eps:
            return IKResult(False, None, branch, f"Fora do alcance máximo ({r:.2f} > {l1 + l2:.2f} mm).")
        if r < abs(l1 - l2) - eps:
            return IKResult(False, None, branch, f"Dentro da zona morta interna ({r:.2f} < {abs(l1 - l2):.2f} mm).")

        c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        c2 = max(-1.0, min(1.0, c2))
        s2 = float(branch) * math.sqrt(max(0.0, 1.0 - c2 * c2))

        q2 = wrap_angle(math.atan2(s2, c2))
        q1 = wrap_angle(math.atan2(y_mm, x_mm) - math.atan2(l2 * s2, l1 + l2 * c2))
        return IKResult(True, JointState(q1=q1, q2=q2, z_mm=float(z_mm)), branch)

    def inverse_nearest(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        q_ref: JointState,
        preferred_branch: ElbowBranch = ElbowBranch.DOWN,
    ) -> IKResult:
        """Escolhe o ramo da cinemática inversa mais próximo de ``q_ref``."""
        sol_a = self.inverse(x_mm, y_mm, z_mm, preferred_branch)
        other = ElbowBranch.UP if preferred_branch == ElbowBranch.DOWN else ElbowBranch.DOWN
        sol_b = self.inverse(x_mm, y_mm, z_mm, other)

        if not sol_a.reachable and not sol_b.reachable:
            return sol_a
        if sol_a.reachable and not sol_b.reachable:
            return sol_a
        if sol_b.reachable and not sol_a.reachable:
            return sol_b

        assert sol_a.joints is not None and sol_b.joints is not None
        dist_a = abs(wrap_angle(sol_a.joints.q1 - q_ref.q1)) + abs(wrap_angle(sol_a.joints.q2 - q_ref.q2))
        dist_b = abs(wrap_angle(sol_b.joints.q1 - q_ref.q1)) + abs(wrap_angle(sol_b.joints.q2 - q_ref.q2))
        return sol_a if dist_a <= dist_b else sol_b

    def jacobian(self, q1: float, q2: float) -> np.ndarray:
        """Calcula o Jacobiano geométrico :math:`J(q) \\in \\mathbb{R}^{3 \\times 3}`.

        Mapeia :math:`[\\dot{q}_1, \\dot{q}_2, \\dot{z}]^T` (rad/s, rad/s, mm/s)
        em :math:`[\\dot{x}, \\dot{y}, \\dot{z}]^T` (mm/s).
        """
        s = q1 + q2
        s1, c1 = math.sin(q1), math.cos(q1)
        s12, c12 = math.sin(s), math.cos(s)
        l1, l2 = self.cfg.l1_mm, self.cfg.l2_mm
        return np.array(
            [
                [-l1 * s1 - l2 * s12, -l2 * s12, 0.0],
                [l1 * c1 + l2 * c12, l2 * c12, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

    def numerical_jacobian(self, q1: float, q2: float, z_mm: float = 0.0, eps: float = 1e-6) -> np.ndarray:
        """Calcula o Jacobiano por diferenças finitas centrais para validação cruzada."""
        q_base = np.array([q1, q2, z_mm], dtype=float)
        J_num = np.zeros((3, 3), dtype=float)
        for i in range(3):
            dq = np.zeros(3, dtype=float)
            dq[i] = eps
            p_plus = self.forward(*(q_base + dq))
            p_minus = self.forward(*(q_base - dq))
            J_num[:, i] = (p_plus - p_minus) / (2.0 * eps)
        return J_num

    def tool_velocity(self, q1: float, q2: float, q1_dot: float, q2_dot: float, z_dot_mm_s: float) -> np.ndarray:
        """Calcula a velocidade linear do TCP :math:`\\mathbf{v} = J(q)\\dot{\\mathbf{q}}` em mm/s."""
        return self.jacobian(q1, q2) @ np.array([q1_dot, q2_dot, z_dot_mm_s], dtype=float)

    def manipulability(self, q2: float) -> float:
        """Calcula o índice de manipulabilidade :math:`|\\det J| = L_1 L_2 |\\sin q_2|` em mm²."""
        return self.cfg.l1_mm * self.cfg.l2_mm * abs(math.sin(q2))
