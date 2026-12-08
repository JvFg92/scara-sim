"""Camada de segurança do host (espelho de ``Safety.hpp`` e ``Protocol.hpp``).

Permite pré-validar trajetórias inteiras antes do envio ao ESP32 e monitorar
setpoints em tempo real com os mesmos códigos de falha do firmware.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional

import numpy as np

from .config import ROBOT_CONFIG, RobotConfig
from .kinematics import JointState, ScaraKinematics


class Fault(IntEnum):
    """Códigos de falha idênticos a ``Protocol::Fault`` em ``Protocol.hpp``."""

    NONE = 0
    ESTOP = 1
    WATCHDOG = 2
    BAD_SETPOINT = 3
    OUT_OF_LIMITS = 4
    SETPOINT_JUMP = 5
    INSIDE_BASE = 6
    TCP_SPEED = 7
    TCP_ACCEL = 8
    SWITCH_NOT_FOUND = 9
    NOT_CALIBRATED = 10
    SAVE_FAILED = 11


JOINT_NAMES = ("shoulder", "elbow", "z")


@dataclass(frozen=True)
class JointLimits:
    """Limites macios de curso das juntas no referencial matemático (rad, rad, mm).

    Attributes:
        shoulder_min_rad: Limite inferior do ombro em rad.
        shoulder_max_rad: Limite superior do ombro em rad.
        elbow_min_rad: Limite inferior do cotovelo em rad.
        elbow_max_rad: Limite superior do cotovelo em rad.
        z_min_mm: Limite inferior do eixo Z em mm.
        z_max_mm: Limite superior do eixo Z em mm.
    """

    shoulder_min_rad: float
    shoulder_max_rad: float
    elbow_min_rad: float
    elbow_max_rad: float
    z_min_mm: float
    z_max_mm: float

    @classmethod
    def default(cls, config: RobotConfig = ROBOT_CONFIG) -> "JointLimits":
        """Retorna os limites nominais de simulação definidos em :class:`RobotConfig`."""
        return cls(
            shoulder_min_rad=-config.default_q1_limit_rad,
            shoulder_max_rad=config.default_q1_limit_rad,
            elbow_min_rad=-config.default_q2_limit_rad,
            elbow_max_rad=config.default_q2_limit_rad,
            z_min_mm=config.default_z_min_mm,
            z_max_mm=config.default_z_max_mm,
        )


@dataclass(frozen=True)
class SafetyVerdict:
    """Resultado de uma verificação de segurança.

    Attributes:
        fault: Código de falha (:attr:`Fault.NONE` se seguro).
        joint: Índice da junta envolvida (0=ombro, 1=cotovelo, 2=Z) ou ``None``.
        message: Descrição legível da ocorrência.
        sample_index: Índice da amostra onde a falha ocorreu (em trajetórias).
    """

    fault: Fault = Fault.NONE
    joint: Optional[int] = None
    message: str = "OK"
    sample_index: Optional[int] = None

    @property
    def ok(self) -> bool:
        """Retorna ``True`` quando nenhuma falha foi detectada."""
        return self.fault == Fault.NONE


class SafetyMonitor:
    """Validador de setpoints e trajetórias espelhando ``Robot::Safety``.

    Args:
        config: Configuração do robô (:data:`scara_sim.config.ROBOT_CONFIG`).
    """

    RADIUS_TOLERANCE_MM: float = 0.1

    def __init__(self, config: RobotConfig = ROBOT_CONFIG) -> None:
        self.cfg = config
        self.kin = ScaraKinematics(config)
        self._last_v_tcp: Optional[np.ndarray] = None

    def reset_tool_monitor(self) -> None:
        """Reinicia o histórico de velocidade do TCP usado no cálculo de aceleração."""
        self._last_v_tcp = None

    def check_setpoint(
        self,
        setpoint: JointState,
        current: JointState,
        limits: JointLimits,
    ) -> SafetyVerdict:
        """Valida um setpoint individual contra todas as regras do ``Safety.hpp``."""
        vals = (setpoint.q1, setpoint.q2, setpoint.z_mm)
        cur = (current.q1, current.q2, current.z_mm)
        if not all(math.isfinite(v) for v in vals):
            return SafetyVerdict(Fault.BAD_SETPOINT, None, "Setpoint contém NaN ou infinito.")

        bounds = (
            (limits.shoulder_min_rad, limits.shoulder_max_rad),
            (limits.elbow_min_rad, limits.elbow_max_rad),
            (limits.z_min_mm, limits.z_max_mm),
        )
        for i, (v, (lo, hi)) in enumerate(zip(vals, bounds)):
            if not (lo == 0.0 and hi == 0.0) and (v < lo - 1e-6 or v > hi + 1e-6):
                return SafetyVerdict(
                    Fault.OUT_OF_LIMITS,
                    i,
                    f"Junta {JOINT_NAMES[i]} fora dos limites ({v:.3f} fora de [{lo:.3f}, {hi:.3f}]).",
                )

        max_leads = (
            self.cfg.max_setpoint_lead_s * self.cfg.max_speed_rad_s_shoulder,
            self.cfg.max_setpoint_lead_s * self.cfg.max_speed_rad_s_elbow,
            self.cfg.max_setpoint_lead_s * self.cfg.max_speed_mm_s_z,
        )
        for i, (v, c, lead) in enumerate(zip(vals, cur, max_leads)):
            if abs(v - c) > lead + 1e-6:
                return SafetyVerdict(
                    Fault.SETPOINT_JUMP,
                    i,
                    f"Salto excessivo na junta {JOINT_NAMES[i]} (|{v - c:.3f}| > {lead:.3f}).",
                )

        p_want = self.kin.forward(setpoint.q1, setpoint.q2, setpoint.z_mm)
        p_now = self.kin.forward(current.q1, current.q2, current.z_mm)
        r_want = math.hypot(float(p_want[0]), float(p_want[1]))
        r_now = math.hypot(float(p_now[0]), float(p_now[1]))
        if r_want < self.cfg.min_tool_radius_mm and r_want < r_now - self.RADIUS_TOLERANCE_MM:
            return SafetyVerdict(
                Fault.INSIDE_BASE,
                None,
                f"TCP dentro do raio mínimo da base ({r_want:.1f} < {self.cfg.min_tool_radius_mm:.1f} mm).",
            )

        return SafetyVerdict()

    def check_tool_tick(
        self,
        q: JointState,
        q_dot: np.ndarray,
        dt_s: float,
    ) -> SafetyVerdict:
        """Verifica velocidade e aceleração instantâneas do TCP via Jacobiano."""
        v = self.kin.tool_velocity(q.q1, q.q2, float(q_dot[0]), float(q_dot[1]), float(q_dot[2]))
        speed = float(np.linalg.norm(v))
        last = self._last_v_tcp
        self._last_v_tcp = v

        if speed > self.cfg.max_tcp_speed_mm_s + 1e-6:
            return SafetyVerdict(
                Fault.TCP_SPEED,
                None,
                f"Velocidade do TCP excedida ({speed:.1f} > {self.cfg.max_tcp_speed_mm_s:.1f} mm/s).",
            )
        if last is not None and dt_s > 0.0:
            accel = float(np.linalg.norm(v - last)) / dt_s
            if accel > self.cfg.max_tcp_accel_mm_s2 + 1e-6:
                return SafetyVerdict(
                    Fault.TCP_ACCEL,
                    None,
                    f"Aceleração do TCP excedida ({accel:.1f} > {self.cfg.max_tcp_accel_mm_s2:.1f} mm/s²).",
                )
        return SafetyVerdict()

    def validate_trajectory(
        self,
        t: np.ndarray,
        q: np.ndarray,
        q_dot: np.ndarray,
        limits: Optional[JointLimits] = None,
    ) -> SafetyVerdict:
        """Pré-valida todas as amostras de uma trajetória planejada."""
        lim = limits if limits is not None else JointLimits.default(self.cfg)
        self.reset_tool_monitor()

        n = len(t)
        if n == 0:
            return SafetyVerdict(Fault.BAD_SETPOINT, None, "Trajetória vazia.")

        prev_q = JointState(float(q[0, 0]), float(q[0, 1]), float(q[0, 2]))
        for k in range(n):
            cur_q = JointState(float(q[k, 0]), float(q[k, 1]), float(q[k, 2]))
            v_sp = self.check_setpoint(cur_q, prev_q, lim)
            if not v_sp.ok:
                return SafetyVerdict(v_sp.fault, v_sp.joint, v_sp.message, sample_index=k)

            dt = float(t[k] - t[k - 1]) if k > 0 else self.cfg.dt_s
            v_tool = self.check_tool_tick(cur_q, q_dot[k], dt)
            if not v_tool.ok:
                return SafetyVerdict(v_tool.fault, v_tool.joint, v_tool.message, sample_index=k)

            prev_q = cur_q

        return SafetyVerdict()
