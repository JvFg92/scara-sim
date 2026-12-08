"""Planejamento de trajetórias no espaço das juntas e no espaço cartesiano.

Gera séries temporais amostradas em :math:`100\\text{ Hz}` (compatíveis com
``CONTROL_LOOP_HZ`` do firmware ESP32) utilizando polinômio de 5º grau
(*minimum-jerk*), já enriquecidas com cinemática direta, velocidade do TCP,
manipulabilidade e esforços dinâmicos de Euler–Lagrange.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Optional, Sequence, Tuple

import numpy as np

from .config import DYNAMIC_PARAMS, ROBOT_CONFIG, DynamicParams, RobotConfig
from .dynamics import ScaraDynamics
from .kinematics import ElbowBranch, JointState, ScaraKinematics


def quintic_time_scaling(t: np.ndarray, duration_s: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Avalia o perfil polinomial de 5º grau :math:`s(t), \\dot{s}(t), \\ddot{s}(t)`.

    Garante :math:`s(0)=0`, :math:`s(T)=1` e velocidade/aceleração nulas nas extremidades.
    """
    if duration_s <= 0.0:
        raise ValueError("duration_s deve ser estritamente positivo.")
    tau = np.clip(t / duration_s, 0.0, 1.0)
    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    s_dot = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / duration_s
    s_ddot = (60.0 * tau - 180.0 * tau**2 + 120.0 * tau**3) / (duration_s**2)
    return s, s_dot, s_ddot


@dataclass(frozen=True)
class Trajectory:
    """Trajetória completa amostrada no tempo com cinemática e dinâmica associadas.

    Attributes:
        t: Vetor de instantes de tempo em segundos, formato ``(N,)``.
        q: Posições articulares ``[q1 (rad), q2 (rad), z (mm)]``, formato ``(N, 3)``.
        q_dot: Velocidades articulares ``[rad/s, rad/s, mm/s]``, formato ``(N, 3)``.
        q_ddot: Acelerações articulares ``[rad/s², rad/s², mm/s²]``, formato ``(N, 3)``.
        xyz: Posição cartesiana do TCP ``[x, y, z]`` em mm, formato ``(N, 3)``.
        v_tcp: Velocidade linear do TCP ``[vx, vy, vz]`` em mm/s, formato ``(N, 3)``.
        tau: Esforços dinâmicos ``[tau1 (N·m), tau2 (N·m), fz (N)]``, formato ``(N, 3)``.
        manipulability: Índice :math:`|\\det J|` em mm², formato ``(N,)``.
    """

    t: np.ndarray
    q: np.ndarray
    q_dot: np.ndarray
    q_ddot: np.ndarray
    xyz: np.ndarray
    v_tcp: np.ndarray
    tau: np.ndarray
    manipulability: np.ndarray

    @property
    def duration_s(self) -> float:
        """Duração total da trajetória em segundos."""
        return float(self.t[-1] - self.t[0]) if len(self.t) > 1 else 0.0

    def __len__(self) -> int:
        return len(self.t)


class TrajectoryPlanner:
    """Planejador de trajetórias articulares e cartesianas para o SCARA.

    Args:
        robot_cfg: Parâmetros geométricos e de velocidade do robô.
        dyn_params: Parâmetros dinâmicos para cálculo de torque ao longo da trajetória.
    """

    # Pico de velocidade normalizada do polinômio quíntico: max(s_dot * T) = 15/8 = 1.875
    QUINTIC_PEAK_VEL_FACTOR: float = 1.875

    def __init__(
        self,
        robot_cfg: RobotConfig = ROBOT_CONFIG,
        dyn_params: DynamicParams = DYNAMIC_PARAMS,
    ) -> None:
        self.cfg = robot_cfg
        self.kin = ScaraKinematics(robot_cfg)
        self.dyn = ScaraDynamics(robot_cfg, dyn_params)

    def _enrich(self, t: np.ndarray, q: np.ndarray, q_dot: np.ndarray, q_ddot: np.ndarray) -> Trajectory:
        """Calcula FK, velocidade do TCP, manipulabilidade e dinâmica inversa para cada amostra."""
        n = len(t)
        xyz = np.zeros((n, 3), dtype=float)
        v_tcp = np.zeros((n, 3), dtype=float)
        tau = np.zeros((n, 3), dtype=float)
        manip = np.zeros(n, dtype=float)

        for k in range(n):
            q1, q2, z = float(q[k, 0]), float(q[k, 1]), float(q[k, 2])
            xyz[k] = self.kin.forward(q1, q2, z)
            v_tcp[k] = self.kin.tool_velocity(q1, q2, float(q_dot[k, 0]), float(q_dot[k, 1]), float(q_dot[k, 2]))
            manip[k] = self.kin.manipulability(q2)
            tau[k] = self.dyn.inverse_dynamics_mm(q[k], q_dot[k], q_ddot[k]).total

        return Trajectory(
            t=t,
            q=q,
            q_dot=q_dot,
            q_ddot=q_ddot,
            xyz=xyz,
            v_tcp=v_tcp,
            tau=tau,
            manipulability=manip,
        )

    def estimate_joint_duration(
        self,
        q_start: JointState,
        q_end: JointState,
        speed_fraction: float = 0.75,
    ) -> float:
        """Estima uma duração segura em segundos respeitando os limites de cada junta."""
        frac = max(0.1, min(1.0, speed_fraction))
        dq = np.abs(q_end.as_array() - q_start.as_array())
        v_max = np.array(
            [
                self.cfg.max_speed_rad_s_shoulder,
                self.cfg.max_speed_rad_s_elbow,
                self.cfg.max_speed_mm_s_z,
            ],
            dtype=float,
        ) * frac
        t_needed = float(np.max(self.QUINTIC_PEAK_VEL_FACTOR * dq / v_max))
        return max(0.5, t_needed)

    def plan_joint_ptp(
        self,
        q_start: JointState,
        q_end: JointState,
        duration_s: Optional[float] = None,
        dt_s: Optional[float] = None,
    ) -> Trajectory:
        """Planeja trajetória ponto a ponto no espaço das juntas com polinômio de 5º grau."""
        dt = self.cfg.dt_s if dt_s is None else dt_s
        dur = self.estimate_joint_duration(q_start, q_end) if duration_s is None else duration_s
        n_steps = max(2, int(round(dur / dt)) + 1)
        t = np.linspace(0.0, dur, n_steps)

        s, s_dot, s_ddot = quintic_time_scaling(t, dur)
        q0 = q_start.as_array()
        dq = q_end.as_array() - q0

        q = q0[None, :] + s[:, None] * dq[None, :]
        q_dot = s_dot[:, None] * dq[None, :]
        q_ddot = s_ddot[:, None] * dq[None, :]
        return self._enrich(t, q, q_dot, q_ddot)

    def plan_cartesian_linear(
        self,
        p_start_mm: Sequence[float],
        p_end_mm: Sequence[float],
        duration_s: Optional[float] = None,
        dt_s: Optional[float] = None,
        branch: ElbowBranch = ElbowBranch.DOWN,
    ) -> Trajectory:
        """Planeja trajetória cartesiana retilínea com perfil de 5º grau e IK contínua."""
        p0 = np.asarray(p_start_mm, dtype=float)
        p1 = np.asarray(p_end_mm, dtype=float)
        dp = p1 - p0
        dist_mm = float(np.linalg.norm(dp))

        dt = self.cfg.dt_s if dt_s is None else dt_s
        if duration_s is None:
            v_tcp_target = 0.6 * self.cfg.max_tcp_speed_mm_s
            dur = max(0.5, self.QUINTIC_PEAK_VEL_FACTOR * dist_mm / v_tcp_target)
        else:
            dur = duration_s

        n_steps = max(2, int(round(dur / dt)) + 1)
        t = np.linspace(0.0, dur, n_steps)
        s, _, _ = quintic_time_scaling(t, dur)

        q = np.zeros((n_steps, 3), dtype=float)
        for k in range(n_steps):
            pt = p0 + s[k] * dp
            ik = self.kin.inverse(float(pt[0]), float(pt[1]), float(pt[2]), branch=branch)
            if not ik.reachable or ik.joints is None:
                raise ValueError(f"Ponto cartesiano inalcançável no passo {k}: {pt.tolist()} ({ik.reason})")
            q[k] = ik.joints.as_array()

        # Garante continuidade angular sem saltos de +/- 2*pi
        q[:, 0] = np.unwrap(q[:, 0])
        q[:, 1] = np.unwrap(q[:, 1])

        q_dot = np.gradient(q, t, axis=0)
        q_ddot = np.gradient(q_dot, t, axis=0)
        return self._enrich(t, q, q_dot, q_ddot)

    def plan_waypoints(
        self,
        waypoints_xyz_mm: Sequence[Sequence[float]],
        mode: Literal["cartesian", "joint"] = "cartesian",
        segment_duration_s: Optional[float] = None,
        dt_s: Optional[float] = None,
        branch: ElbowBranch = ElbowBranch.DOWN,
    ) -> Trajectory:
        """Encadeia múltiplos waypoints cartesianos em uma trajetória contínua única."""
        if len(waypoints_xyz_mm) < 2:
            raise ValueError("São necessários pelo menos 2 waypoints.")

        segments = []
        t_offset = 0.0
        for idx in range(len(waypoints_xyz_mm) - 1):
            p_a = waypoints_xyz_mm[idx]
            p_b = waypoints_xyz_mm[idx + 1]
            if mode == "cartesian":
                seg = self.plan_cartesian_linear(p_a, p_b, duration_s=segment_duration_s, dt_s=dt_s, branch=branch)
            else:
                ik_a = self.kin.inverse(float(p_a[0]), float(p_a[1]), float(p_a[2]), branch=branch)
                ik_b = self.kin.inverse(float(p_b[0]), float(p_b[1]), float(p_b[2]), branch=branch)
                if not ik_a.reachable or ik_a.joints is None or not ik_b.reachable or ik_b.joints is None:
                    raise ValueError(f"Waypoint inalcançável no segmento {idx} -> {idx + 1}.")
                seg = self.plan_joint_ptp(ik_a.joints, ik_b.joints, duration_s=segment_duration_s, dt_s=dt_s)

            sl = slice(1, None) if idx > 0 else slice(None)
            segments.append(
                (
                    seg.t[sl] + t_offset,
                    seg.q[sl],
                    seg.q_dot[sl],
                    seg.q_ddot[sl],
                    seg.xyz[sl],
                    seg.v_tcp[sl],
                    seg.tau[sl],
                    seg.manipulability[sl],
                )
            )
            t_offset += seg.duration_s

        return Trajectory(
            t=np.concatenate([s[0] for s in segments]),
            q=np.vstack([s[1] for s in segments]),
            q_dot=np.vstack([s[2] for s in segments]),
            q_ddot=np.vstack([s[3] for s in segments]),
            xyz=np.vstack([s[4] for s in segments]),
            v_tcp=np.vstack([s[5] for s in segments]),
            tau=np.vstack([s[6] for s in segments]),
            manipulability=np.concatenate([s[7] for s in segments]),
        )
