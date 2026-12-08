"""Gera figuras de validação (300 DPI) e resumo numérico do robô SCARA.

Executa uma trajetória 3D completa (100 Hz), valida todas as regras de
segurança (SafetyMonitor), calcula os esforços dinâmicos (Euler–Lagrange)
e compara a referência com a telemetria do MockScaraLink (protocolo v2).
"""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from scara_sim import (
    ElbowBranch,
    MockScaraLink,
    ROBOT_CONFIG,
    SafetyMonitor,
    ScaraDynamics,
    ScaraKinematics,
    TrajectoryPlanner,
)

ROOT = Path(__file__).resolve().parents[1]
FIG_DIR = ROOT / "figures"

plt.rcParams.update(
    {
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 10,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "grid.linestyle": "--",
        "legend.fontsize": 9,
        "savefig.dpi": 300,
    }
)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)

    kin = ScaraKinematics()
    dyn = ScaraDynamics()
    planner = TrajectoryPlanner()
    safety = SafetyMonitor()

    # Trajetória 3D de validação (pick-and-place em linha reta cartesiana)
    waypoints = [
        [280.0, 0.0, 40.0],
        [260.0, -70.0, 90.0],
        [260.0, -70.0, 25.0],
        [190.0, 130.0, 90.0],
        [190.0, 130.0, 25.0],
        [250.0, 40.0, 70.0],
    ]
    traj = planner.plan_waypoints(
        waypoints,
        mode="cartesian",
        segment_duration_s=2.2,
        branch=ElbowBranch.DOWN,
    )
    verdict = safety.validate_trajectory(traj.t, traj.q, traj.q_dot)
    assert verdict.ok, f"Trajetória reprovada na segurança: {verdict.message}"

    # Simulação via protocolo binário v2 no MockScaraLink (100 Hz)
    link = MockScaraLink()
    link.connect()
    link._q = traj.q[0].tolist()
    link._target = traj.q[0].tolist()
    link.send_arm(True)
    link.send_home(0x07)

    q_meas = np.zeros_like(traj.q)
    xyz_meas = np.zeros_like(traj.xyz)
    for k in range(len(traj)):
        link.send_setpoint(float(traj.q[k, 0]), float(traj.q[k, 1]), float(traj.q[k, 2]))
        link.step(ROBOT_CONFIG.dt_s)
        tel, _, _ = link.get_snapshot()
        q_meas[k] = [tel.q1, tel.q2, tel.z_mm]
        xyz_meas[k] = kin.forward(tel.q1, tel.q2, tel.z_mm)
    link.disconnect()

    # Decomposição dinâmica (Euler–Lagrange)
    n = len(traj)
    tau_iner = np.zeros((n, 3))
    tau_cor = np.zeros((n, 3))
    tau_grav = np.zeros((n, 3))
    tau_fric = np.zeros((n, 3))
    for k in range(n):
        eff = dyn.inverse_dynamics_mm(traj.q[k], traj.q_dot[k], traj.q_ddot[k])
        tau_iner[k] = eff.inertial
        tau_cor[k] = eff.coriolis
        tau_grav[k] = eff.gravity
        tau_fric[k] = eff.friction

    v_tcp_norm = np.linalg.norm(traj.v_tcp, axis=1)
    track_err_mm = np.linalg.norm(traj.xyz - xyz_meas, axis=1)

    # ------------------------------------------------------------------
    # FIGURA 1: Espaço de Trabalho, Zona Proibida e Trajetória 3D
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(11.5, 4.8))
    ax1 = fig.add_subplot(1, 2, 1)
    theta = np.linspace(0.0, 2.0 * math.pi, 200)
    ax1.plot(ROBOT_CONFIG.r_max_mm * np.cos(theta), ROBOT_CONFIG.r_max_mm * np.sin(theta), "g--", lw=1.5, label=f"Alcance máx ({ROBOT_CONFIG.r_max_mm:.1f} mm)")
    ax1.fill(ROBOT_CONFIG.min_tool_radius_mm * np.cos(theta), ROBOT_CONFIG.min_tool_radius_mm * np.sin(theta), color="#d62728", alpha=0.22, label=f"Zona proibida INSIDE_BASE (< {ROBOT_CONFIG.min_tool_radius_mm:.0f} mm)")
    ax1.plot(traj.xyz[:, 0], traj.xyz[:, 1], color="#1f77b4", lw=2.2, label="Trajetória Planejada")
    ax1.plot(xyz_meas[:, 0], xyz_meas[:, 1], color="#ff7f0e", linestyle=":", lw=1.8, label="Telemetria Mock v2")
    wps_arr = np.array(waypoints)
    ax1.scatter(wps_arr[:, 0], wps_arr[:, 1], color="#2ca02c", s=45, zorder=5, label="Waypoints")
    ax1.set_aspect("equal", "box")
    ax1.set_xlabel("X [mm]")
    ax1.set_ylabel("Y [mm]")
    ax1.set_title("Envelope de Trabalho e Projeção XY")
    ax1.legend(loc="lower left", fontsize=8)

    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    ax2.plot(traj.xyz[:, 0], traj.xyz[:, 1], traj.xyz[:, 2], color="#1f77b4", lw=2.2, label="Planejada 3D")
    ax2.plot(xyz_meas[:, 0], xyz_meas[:, 1], xyz_meas[:, 2], color="#ff7f0e", linestyle="--", lw=1.4, label="Executada (Mock)")
    ax2.scatter(wps_arr[:, 0], wps_arr[:, 1], wps_arr[:, 2], color="#2ca02c", s=35)
    ax2.set_xlabel("X [mm]")
    ax2.set_ylabel("Y [mm]")
    ax2.set_zlabel("Z [mm]")
    ax2.set_title("Trajetória 3D do TCP (Pick-and-Place)")
    ax2.legend(loc="upper right", fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig1_workspace_trajectory_3d.png")
    plt.close(fig)

    # ------------------------------------------------------------------
    # FIGURA 2: Cinemática, Velocidade do TCP e Rastreamento
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.0), sharex=True)

    ax = axes[0]
    ax.plot(traj.t, np.degrees(traj.q[:, 0]), label=r"$q_1$ planejado [°]", lw=1.8)
    ax.plot(traj.t, np.degrees(traj.q[:, 1]), label=r"$q_2$ planejado [°]", lw=1.8)
    ax.plot(traj.t, traj.q[:, 2], label=r"$z$ planejado [mm]", lw=1.8)
    ax.set_ylabel("Posição Articular")
    ax.set_title("Validação Cinemática e Rastreamento via Protocolo Binário v2 (100 Hz)")
    ax.legend(loc="upper right", ncol=3)

    ax = axes[1]
    ax.plot(traj.t, v_tcp_norm, color="#1f77b4", lw=2.0, label=r"$\|v_{\mathrm{TCP}}\|$ [mm/s]")
    ax.axhline(ROBOT_CONFIG.max_tcp_speed_mm_s, color="#d62728", linestyle="--", lw=1.4, label=f"Limite TCP_SPEED ({ROBOT_CONFIG.max_tcp_speed_mm_s:.0f} mm/s)")
    ax.set_ylabel("Velocidade TCP [mm/s]")
    ax.legend(loc="upper right")

    ax = axes[2]
    ax.plot(traj.t, track_err_mm, color="#2ca02c", lw=1.8, label="Erro de rastreamento TCP (Mock vs. Ref) [mm]")
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel("Erro TCP [mm]")
    ax.legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig2_kinematics_tracking.png")
    plt.close(fig)

    # ------------------------------------------------------------------
    # FIGURA 3: Dinâmica de Euler–Lagrange (Torques e Força Z)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.0), sharex=True)

    ax = axes[0]
    ax.plot(traj.t, traj.tau[:, 0], color="#1f77b4", lw=2.0, label=r"$\tau_1$ total [N·m]")
    ax.plot(traj.t, tau_iner[:, 0], linestyle="--", lw=1.3, label="Inercial")
    ax.plot(traj.t, tau_cor[:, 0], linestyle=":", lw=1.3, label="Coriolis/Centrífuga")
    ax.set_ylabel(r"$\tau_1$ Ombro [N·m]")
    ax.set_title("Dinâmica Inversa do SCARA (Euler–Lagrange) ao Longo da Trajetória")
    ax.legend(loc="upper right", ncol=3)

    ax = axes[1]
    ax.plot(traj.t, traj.tau[:, 1], color="#ff7f0e", lw=2.0, label=r"$\tau_2$ total [N·m]")
    ax.plot(traj.t, tau_iner[:, 1], linestyle="--", lw=1.3, label="Inercial")
    ax.plot(traj.t, tau_cor[:, 1], linestyle=":", lw=1.3, label="Coriolis/Centrífuga")
    ax.set_ylabel(r"$\tau_2$ Cotovelo [N·m]")
    ax.legend(loc="upper right", ncol=3)

    ax = axes[2]
    ax.plot(traj.t, traj.tau[:, 2], color="#2ca02c", lw=2.0, label=r"$f_z$ total [N]")
    ax.plot(traj.t, tau_grav[:, 2], linestyle="--", lw=1.3, label=r"Gravidade ($m_3 g$)")
    ax.plot(traj.t, tau_iner[:, 2], linestyle=":", lw=1.3, label=r"Inercial ($m_3 \ddot{z}$)")
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$f_z$ Eixo Z [N]")
    ax.legend(loc="upper right", ncol=3)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig3_dynamics_torques.png")
    plt.close(fig)

    print("=" * 72)
    print(" RESUMO QUANTITATIVO DA VALIDAÇÃO SCARA (100 Hz)")
    print("=" * 72)
    print(f" Amostras: {n} | Duração: {traj.duration_s:.2f} s | Segurança: {verdict.message}")
    print(f" Velocidade máx TCP: {np.max(v_tcp_norm):.2f} mm/s (limite: {ROBOT_CONFIG.max_tcp_speed_mm_s:.0f} mm/s)")
    print(f" Erro rastreamento TCP (RMS / máx): {np.sqrt(np.mean(track_err_mm**2)):.2f} / {np.max(track_err_mm):.2f} mm")
    print(f" Pico |tau1|: {np.max(np.abs(traj.tau[:, 0])):.4f} N.m | Pico |tau2|: {np.max(np.abs(traj.tau[:, 1])):.4f} N.m | Pico |fz|: {np.max(np.abs(traj.tau[:, 2])):.3f} N")
    print(f" Manipulabilidade mín |det J|: {np.min(traj.manipulability):.1f} mm^2")
    print("=" * 72)
    for p in sorted(FIG_DIR.glob("*.png")):
        print(f" [OK] {p}")


if __name__ == "__main__":
    main()
