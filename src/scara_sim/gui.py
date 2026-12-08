"""Aplicação gráfica dedicada e animação 3D do robô SCARA em Dear PyGui.

Integra em uma única janela:

* Viewport 3D interativo (projeção perspectiva em NumPy sobre ``dpg.drawlist``);
* Controle de conexão (Simulador Mock ESP32 ou UART real ``921600`` baud);
* Comandos de Cinemática Direta (FK), Cinemática Inversa (IK) e Trajetória 3D;
* Validação de segurança (``SafetyMonitor``) e gráficos em tempo real de
  cinemática, velocidade do TCP e esforços dinâmicos (Euler–Lagrange).
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Deque, List, Optional, Tuple

import dearpygui.dearpygui as dpg
import numpy as np

from .config import DYNAMIC_PARAMS, PROTOCOL_CONFIG, ROBOT_CONFIG, DynamicParams, RobotConfig
from .dynamics import ScaraDynamics
from .kinematics import ElbowBranch, JointState, ScaraKinematics
from .link import MockScaraLink, ScaraLinkBase, SerialScaraLink
from .protocol import ControlMode, RobotState
from .safety import Fault, SafetyMonitor
from .trajectory import Trajectory, TrajectoryPlanner


class Camera3D:
    """Câmera orbital perspectiva leve para projeção 3D em ``dpg.drawlist``."""

    def __init__(self, width: float = 680.0, height: float = 460.0) -> None:
        self.width = width
        self.height = height
        self.yaw_deg = 42.0
        self.pitch_deg = 28.0
        self.distance = 820.0
        self.fov_scale = 760.0
        self.target = np.array([80.0, 0.0, 50.0], dtype=float)

    def project(self, point_mm: np.ndarray) -> Optional[Tuple[float, float]]:
        """Projeta um ponto 3D ``(x, y, z)`` em mm para coordenadas 2D de tela."""
        yaw = math.radians(self.yaw_deg)
        pitch = math.radians(self.pitch_deg)

        # Vetor da câmera olhando para self.target
        cam_pos = self.target + self.distance * np.array(
            [
                math.cos(pitch) * math.cos(yaw),
                math.cos(pitch) * math.sin(yaw),
                math.sin(pitch),
            ],
            dtype=float,
        )
        forward = self.target - cam_pos
        forward /= np.linalg.norm(forward)

        world_up = np.array([0.0, 0.0, 1.0], dtype=float)
        right = np.cross(forward, world_up)
        norm_r = np.linalg.norm(right)
        if norm_r < 1e-6:
            right = np.array([1.0, 0.0, 0.0], dtype=float)
        else:
            right /= norm_r
        up = np.cross(right, forward)

        rel = np.asarray(point_mm, dtype=float) - cam_pos
        zc = float(np.dot(rel, forward))
        if zc <= 10.0:
            return None
        xc = float(np.dot(rel, right))
        yc = float(np.dot(rel, up))

        sx = self.width * 0.5 + (xc / zc) * self.fov_scale
        sy = self.height * 0.5 - (yc / zc) * self.fov_scale
        return (sx, sy)


class ScaraApp:
    """Aplicação principal Dear PyGui para simulação 3D e controle do SCARA."""

    HISTORY_LEN: int = 300

    def __init__(
        self,
        robot_cfg: RobotConfig = ROBOT_CONFIG,
        dyn_params: DynamicParams = DYNAMIC_PARAMS,
    ) -> None:
        self.cfg = robot_cfg
        self.kin = ScaraKinematics(robot_cfg)
        self.dyn = ScaraDynamics(robot_cfg, dyn_params)
        self.planner = TrajectoryPlanner(robot_cfg, dyn_params)
        self.safety = SafetyMonitor(robot_cfg)
        self.camera = Camera3D(width=680.0, height=460.0)

        self.link: ScaraLinkBase = MockScaraLink(robot_cfg)
        self.link.connect()

        # Estado de trajetória ativa e alvo fantasma
        self.planned_traj: Optional[Trajectory] = None
        self.running_traj: bool = False
        self.traj_index: int = 0
        self.ghost_joints: Optional[JointState] = None
        self.tcp_trail: Deque[np.ndarray] = deque(maxlen=250)

        # Históricos para gráficos em tempo real
        self._t0 = time.monotonic()
        self.hist_t: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_q1: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_q2: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_z: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_tau1: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_tau2: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_fz: Deque[float] = deque(maxlen=self.HISTORY_LEN)
        self.hist_vtcp: Deque[float] = deque(maxlen=self.HISTORY_LEN)

        self._prev_q: Optional[np.ndarray] = None
        self._prev_qd: np.ndarray = np.zeros(3, dtype=float)
        self._last_frame_t = time.monotonic()
        self._sim_accum = 0.0

    # ------------------------------------------------------------------
    # Callbacks de Conexão, Segurança, Cinemática e Trajetória
    # ------------------------------------------------------------------
    def _on_connect_toggle(self) -> None:
        if self.link.connected:
            self.running_traj = False
            self.link.disconnect()
            dpg.set_value("txt_log", "Desconectado.")
            return

        mode = dpg.get_value("combo_conn_mode")
        if mode == "Simulador Mock (ESP32)":
            self.link = MockScaraLink(self.cfg)
            self.link.connect()
        else:
            port = dpg.get_value("inp_serial_port").strip()
            try:
                self.link = SerialScaraLink(port, PROTOCOL_CONFIG.baud_rate, self.cfg)
                self.link.connect()
            except Exception as exc:
                dpg.set_value("txt_log", f"Erro ao abrir {port}: {exc}")
                return

    def _on_arm_toggle(self) -> None:
        _, status, _ = self.link.get_snapshot()
        self.link.send_arm(not status.armed)

    def _on_home(self) -> None:
        self.link.send_mode(ControlMode.NORMAL)
        self.link.send_home(0x07)

    def _on_estop(self) -> None:
        self.running_traj = False
        self.link.send_estop(True)

    def _on_fault_reset(self) -> None:
        self.link.send_fault_reset()

    def _on_send_fk(self) -> None:
        q1 = math.radians(float(dpg.get_value("sld_q1")))
        q2 = math.radians(float(dpg.get_value("sld_q2")))
        z_mm = float(dpg.get_value("sld_z"))
        self.ghost_joints = JointState(q1, q2, z_mm)
        self.link.send_mode(ControlMode.NORMAL)
        self.link.send_setpoint(q1, q2, z_mm)

    def _on_solve_ik(self, send_to_robot: bool = False) -> None:
        x = float(dpg.get_value("inp_ik_x"))
        y = float(dpg.get_value("inp_ik_y"))
        z = float(dpg.get_value("inp_ik_z"))
        branch = ElbowBranch.DOWN if dpg.get_value("combo_branch") == "Elbow Down (+)" else ElbowBranch.UP
        res = self.kin.inverse(x, y, z, branch=branch)
        if not res.reachable or res.joints is None:
            dpg.set_value("txt_ik_status", f"Inalcançável: {res.reason}")
            return

        j = res.joints
        w = self.kin.manipulability(j.q2)
        self.ghost_joints = j
        dpg.set_value(
            "txt_ik_status",
            f"OK | q1={math.degrees(j.q1):.1f} deg, q2={math.degrees(j.q2):.1f} deg, z={j.z_mm:.1f} mm | w={w:.0f}",
        )
        if send_to_robot:
            self.link.send_mode(ControlMode.NORMAL)
            self.link.send_setpoint(j.q1, j.q2, j.z_mm)

    def _on_plan_demo_traj(self) -> None:
        tel, _, limits = self.link.get_snapshot()
        p_now = self.kin.forward(tel.q1, tel.q2, tel.z_mm)
        mode = "cartesian" if dpg.get_value("combo_traj_mode") == "Cartesiana (Linha Reta)" else "joint"
        dur_seg = float(dpg.get_value("sld_seg_dur"))
        branch = ElbowBranch.DOWN if dpg.get_value("combo_branch") == "Elbow Down (+)" else ElbowBranch.UP

        waypoints = [
            p_now.tolist(),
            [260.0, -60.0, 90.0],
            [260.0, -60.0, 25.0],
            [200.0, 120.0, 90.0],
            [200.0, 120.0, 25.0],
            [250.0, 40.0, 70.0],
        ]
        try:
            traj = self.planner.plan_waypoints(waypoints, mode=mode, segment_duration_s=dur_seg, branch=branch)
        except Exception as exc:
            dpg.set_value("txt_traj_status", f"Erro no planejamento: {exc}")
            return

        verdict = self.safety.validate_trajectory(traj.t, traj.q, traj.q_dot, limits=limits)
        if not verdict.ok:
            self.planned_traj = None
            dpg.set_value("txt_traj_status", f"BLOQUEADA ({verdict.fault.name}): {verdict.message}")
            return

        self.planned_traj = traj
        self.traj_index = 0
        tau_max = np.max(np.abs(traj.tau), axis=0)
        v_max = float(np.max(np.linalg.norm(traj.v_tcp, axis=1)))
        dpg.set_value(
            "txt_traj_status",
            f"SEGURA | {len(traj)} pts ({traj.duration_s:.1f}s) | "
            f"v_max={v_max:.1f} mm/s | |tau|max=({tau_max[0]:.2f}, {tau_max[1]:.2f} N.m, {tau_max[2]:.1f} N)",
        )

    def _on_run_traj(self) -> None:
        if self.planned_traj is None:
            self._on_plan_demo_traj()
        if self.planned_traj is None:
            return
        _, status, _ = self.link.get_snapshot()
        if not status.armed:
            self.link.send_arm(True)
        if status.homed_mask != 0x07:
            self.link.send_home(0x07)
        self.link.send_mode(ControlMode.NORMAL)
        self.tcp_trail.clear()
        self.traj_index = 0
        self.running_traj = True

    def _on_stop_traj(self) -> None:
        self.running_traj = False

    # ------------------------------------------------------------------
    # Renderização 3D no drawlist
    # ------------------------------------------------------------------
    def _draw_line_3d(
        self,
        p1: np.ndarray,
        p2: np.ndarray,
        color: Tuple[int, int, int, int],
        thickness: float = 2.0,
    ) -> None:
        s1 = self.camera.project(p1)
        s2 = self.camera.project(p2)
        if s1 is not None and s2 is not None:
            dpg.draw_line(s1, s2, color=color, thickness=thickness, parent="canvas_3d")

    def _draw_circle_3d(
        self,
        radius_mm: float,
        z_mm: float,
        color: Tuple[int, int, int, int],
        segments: int = 48,
        thickness: float = 1.5,
    ) -> None:
        pts = []
        for k in range(segments + 1):
            ang = 2.0 * math.pi * k / segments
            pts.append(np.array([radius_mm * math.cos(ang), radius_mm * math.sin(ang), z_mm], dtype=float))
        for k in range(segments):
            self._draw_line_3d(pts[k], pts[k + 1], color=color, thickness=thickness)

    def _draw_arm(self, joints: JointState, is_ghost: bool = False) -> None:
        p0, p1, p2 = self.kin.forward_frames(joints.q1, joints.q2, joints.z_mm)
        p_base = np.array([0.0, 0.0, 0.0], dtype=float)
        p_col_top = np.array([0.0, 0.0, 170.0], dtype=float)
        p_tool_tip = np.array([p2[0], p2[1], max(0.0, p2[2] - 25.0)], dtype=float)

        if is_ghost:
            c1, c2, cj, ct = (230, 170, 50, 110), (230, 170, 50, 90), (230, 170, 50, 120), (255, 190, 60, 140)
            thick = 3.0
        else:
            c1, c2, cj, ct = (45, 165, 240, 255), (90, 210, 140, 255), (240, 240, 245, 255), (240, 80, 70, 255)
            thick = 6.0
            self._draw_line_3d(p_base, p_col_top, color=(120, 125, 135, 255), thickness=8.0)

        self._draw_line_3d(p0, p1, color=c1, thickness=thick)
        self._draw_line_3d(p1, p2, color=c2, thickness=thick - 1.0)
        self._draw_line_3d(p2, p_tool_tip, color=ct, thickness=3.0)

        for pt, col, rad in ((p0, cj, 6.0), (p1, cj, 5.5), (p2, ct, 5.0)):
            s = self.camera.project(pt)
            if s is not None:
                dpg.draw_circle(s, rad, color=col, fill=col, parent="canvas_3d")

    def _render_scene(self, actual_q: JointState) -> None:
        dpg.delete_item("canvas_3d", children_only=True)

        self.camera.yaw_deg = float(dpg.get_value("sld_cam_yaw"))
        self.camera.pitch_deg = float(dpg.get_value("sld_cam_pitch"))
        self.camera.distance = float(dpg.get_value("sld_cam_dist"))

        # Grade do plano Z = 0
        for g in range(-400, 401, 100):
            self._draw_line_3d(np.array([g, -400.0, 0.0]), np.array([g, 400.0, 0.0]), (60, 65, 75, 110), 1.0)
            self._draw_line_3d(np.array([-400.0, g, 0.0]), np.array([400.0, g, 0.0]), (60, 65, 75, 110), 1.0)

        # Eixos globais X (vermelho), Y (verde), Z (azul)
        o = np.zeros(3)
        self._draw_line_3d(o, np.array([140.0, 0.0, 0.0]), (235, 75, 75, 255), 2.5)
        self._draw_line_3d(o, np.array([0.0, 140.0, 0.0]), (75, 220, 110, 255), 2.5)
        self._draw_line_3d(o, np.array([0.0, 0.0, 140.0]), (75, 150, 245, 255), 2.5)

        # Envelope de trabalho (verde) e zona proibida INSIDE_BASE (vermelho)
        self._draw_circle_3d(self.cfg.r_max_mm, 0.0, (70, 190, 110, 130), segments=64, thickness=1.5)
        self._draw_circle_3d(self.cfg.min_tool_radius_mm, 0.0, (230, 75, 75, 180), segments=40, thickness=2.0)

        # Trajetória planejada (verde)
        if self.planned_traj is not None:
            pts = self.planned_traj.xyz
            step = max(1, len(pts) // 160)
            for k in range(0, len(pts) - step, step):
                self._draw_line_3d(pts[k], pts[k + step], (80, 225, 130, 170), 2.0)

        # Rastro real do TCP (ciano)
        if len(self.tcp_trail) >= 2:
            trail_list = list(self.tcp_trail)
            for k in range(len(trail_list) - 1):
                self._draw_line_3d(trail_list[k], trail_list[k + 1], (70, 220, 245, 200), 2.0)

        # Braço fantasma + braço real
        if self.ghost_joints is not None:
            self._draw_arm(self.ghost_joints, is_ghost=True)
        self._draw_arm(actual_q, is_ghost=False)

    # ------------------------------------------------------------------
    # Loop Principal (100 Hz simulação / streaming + 60 FPS UI)
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        dt_frame = min(0.05, now - self._last_frame_t)
        self._last_frame_t = now
        self._sim_accum += dt_frame

        dt_ctrl = self.cfg.dt_s  # 0.01 s (100 Hz)
        while self._sim_accum >= dt_ctrl:
            self._sim_accum -= dt_ctrl
            if self.running_traj and self.planned_traj is not None:
                if self.traj_index < len(self.planned_traj):
                    q_sp = self.planned_traj.q[self.traj_index]
                    self.ghost_joints = JointState(float(q_sp[0]), float(q_sp[1]), float(q_sp[2]))
                    self.link.send_setpoint(float(q_sp[0]), float(q_sp[1]), float(q_sp[2]))
                    self.traj_index += 1
                else:
                    self.running_traj = False
            if isinstance(self.link, MockScaraLink):
                self.link.step(dt_ctrl)

        tel, status, _ = self.link.get_snapshot()
        actual_q = JointState(tel.q1, tel.q2, tel.z_mm)
        p_tcp = self.kin.forward(tel.q1, tel.q2, tel.z_mm)
        self.tcp_trail.append(p_tcp)

        # Estimativa de velocidade, aceleração e esforços dinâmicos em tempo real
        q_vec = actual_q.as_array()
        if self._prev_q is not None and dt_frame > 1e-4:
            qd = (q_vec - self._prev_q) / dt_frame
            qdd = (qd - self._prev_qd) / dt_frame
        else:
            qd = np.zeros(3, dtype=float)
            qdd = np.zeros(3, dtype=float)
        self._prev_q = q_vec
        self._prev_qd = qd

        v_tcp = float(np.linalg.norm(self.kin.tool_velocity(tel.q1, tel.q2, qd[0], qd[1], qd[2])))
        eff = self.dyn.inverse_dynamics_mm(q_vec, qd, qdd).total

        t_rel = now - self._t0
        self.hist_t.append(t_rel)
        self.hist_q1.append(math.degrees(tel.q1))
        self.hist_q2.append(math.degrees(tel.q2))
        self.hist_z.append(tel.z_mm)
        self.hist_tau1.append(float(eff[0]))
        self.hist_tau2.append(float(eff[1]))
        self.hist_fz.append(float(eff[2]))
        self.hist_vtcp.append(v_tcp)

        # Atualiza textos e gráficos
        dpg.set_value(
            "txt_status",
            f"Estado: {status.state.name} | Armed: {status.armed} | Homed: 0x{status.homed_mask:02X} | Fault: {status.fault.name}",
        )
        dpg.set_value(
            "txt_pose",
            f"TCP: X={p_tcp[0]:.1f}  Y={p_tcp[1]:.1f}  Z={p_tcp[2]:.1f} mm | "
            f"q1={math.degrees(tel.q1):.1f} deg  q2={math.degrees(tel.q2):.1f} deg | "
            f"|v_TCP|={v_tcp:.1f} mm/s",
        )
        if self.link.logs:
            dpg.set_value("txt_log", "\n".join(self.link.logs[-6:]))

        t_list = list(self.hist_t)
        dpg.set_value("ser_q1", [t_list, list(self.hist_q1)])
        dpg.set_value("ser_q2", [t_list, list(self.hist_q2)])
        dpg.set_value("ser_z", [t_list, list(self.hist_z)])
        dpg.set_value("ser_tau1", [t_list, list(self.hist_tau1)])
        dpg.set_value("ser_tau2", [t_list, list(self.hist_tau2)])
        dpg.set_value("ser_fz", [t_list, list(self.hist_fz)])
        dpg.fit_axis_data("ax_t_joints")
        dpg.fit_axis_data("ax_t_dyn")

        self._render_scene(actual_q)

    # ------------------------------------------------------------------
    # Construção da Interface Dear PyGui
    # ------------------------------------------------------------------
    def run(self) -> None:
        """Inicializa o viewport Dear PyGui e executa o loop principal."""
        dpg.create_context()
        dpg.create_viewport(title="SCARA 3D — Cinemática, Dinâmica, Trajetória e Controle ESP32", width=1280, height=820)

        with dpg.window(tag="main_window", no_title_bar=True, no_resize=True, no_move=True):
            with dpg.group(horizontal=True):
                # Coluna Esquerda: Controles
                with dpg.child_window(width=460, height=790):
                    dpg.add_text("1. Conexão e Segurança (ESP32 v2)", color=(110, 200, 255))
                    dpg.add_combo(
                        ["Simulador Mock (ESP32)", "Serial UART (921600 baud)"],
                        default_value="Simulador Mock (ESP32)",
                        tag="combo_conn_mode",
                        width=240,
                    )
                    dpg.add_input_text(label="Porta", default_value="/dev/ttyUSB0", tag="inp_serial_port", width=180)
                    with dpg.group(horizontal=True):
                        dpg.add_button(label="Conectar / Desconectar", callback=lambda: self._on_connect_toggle())
                        dpg.add_button(label="ARM / DISARM", callback=lambda: self._on_arm_toggle())
                        dpg.add_button(label="HOME", callback=lambda: self._on_home())
                    with dpg.group(horizontal=True):
                        dpg.add_button(label="E-STOP", callback=lambda: self._on_estop())
                        dpg.add_button(label="RESET FAULT", callback=lambda: self._on_fault_reset())
                    dpg.add_text("Estado: --", tag="txt_status", color=(240, 210, 110))
                    dpg.add_text("TCP: --", tag="txt_pose")
                    dpg.add_separator()

                    dpg.add_text("2. Cinemática Direta (FK — Juntas)", color=(110, 200, 255))
                    dpg.add_slider_float(label="q1 [deg]", tag="sld_q1", default_value=0.0, min_value=-135.0, max_value=135.0)
                    dpg.add_slider_float(label="q2 [deg]", tag="sld_q2", default_value=35.0, min_value=-145.0, max_value=145.0)
                    dpg.add_slider_float(label="z [mm]", tag="sld_z", default_value=40.0, min_value=0.0, max_value=150.0)
                    dpg.add_button(label="Enviar Setpoint (FK)", callback=lambda: self._on_send_fk())
                    dpg.add_separator()

                    dpg.add_text("3. Cinemática Inversa (IK — Cartesiano)", color=(110, 200, 255))
                    dpg.add_input_float(label="X [mm]", tag="inp_ik_x", default_value=240.0, step=10.0)
                    dpg.add_input_float(label="Y [mm]", tag="inp_ik_y", default_value=80.0, step=10.0)
                    dpg.add_input_float(label="Z [mm]", tag="inp_ik_z", default_value=60.0, step=5.0)
                    dpg.add_combo(["Elbow Down (+)", "Elbow Up (-)"], default_value="Elbow Down (+)", tag="combo_branch", width=180)
                    with dpg.group(horizontal=True):
                        dpg.add_button(label="Preview IK", callback=lambda: self._on_solve_ik(False))
                        dpg.add_button(label="Mover (IK)", callback=lambda: self._on_solve_ik(True))
                    dpg.add_text("--", tag="txt_ik_status", wrap=430)
                    dpg.add_separator()

                    dpg.add_text("4. Planejamento de Trajetória 3D (100 Hz)", color=(110, 200, 255))
                    dpg.add_combo(
                        ["Cartesiana (Linha Reta)", "Espaço das Juntas (PTP)"],
                        default_value="Cartesiana (Linha Reta)",
                        tag="combo_traj_mode",
                        width=240,
                    )
                    dpg.add_slider_float(label="Duração/trecho [s]", tag="sld_seg_dur", default_value=2.0, min_value=0.8, max_value=5.0)
                    with dpg.group(horizontal=True):
                        dpg.add_button(label="Planejar & Validar", callback=lambda: self._on_plan_demo_traj())
                        dpg.add_button(label="Executar 3D", callback=lambda: self._on_run_traj())
                        dpg.add_button(label="Parar", callback=lambda: self._on_stop_traj())
                    dpg.add_text("--", tag="txt_traj_status", wrap=430)
                    dpg.add_separator()

                    dpg.add_text("Log do Controlador", color=(180, 180, 190))
                    dpg.add_text("", tag="txt_log", wrap=430)

                # Coluna Direita: Viewport 3D + Gráficos em Tempo Real
                with dpg.child_window(width=790, height=790):
                    dpg.add_text("Visualização 3D Interativa (Azul/Verde=Real | Âmbar=Alvo | Vermelho=Zona Proibida)", color=(110, 200, 255))
                    with dpg.group(horizontal=True):
                        dpg.add_slider_float(label="Azimute", tag="sld_cam_yaw", default_value=42.0, min_value=-180.0, max_value=180.0, width=150)
                        dpg.add_slider_float(label="Elevação", tag="sld_cam_pitch", default_value=28.0, min_value=5.0, max_value=85.0, width=150)
                        dpg.add_slider_float(label="Zoom", tag="sld_cam_dist", default_value=820.0, min_value=400.0, max_value=1400.0, width=150)
                    dpg.add_drawlist(width=760, height=430, tag="canvas_3d")

                    with dpg.tab_bar():
                        with dpg.tab(label="Juntas (q1, q2, z)"):
                            with dpg.plot(height=250, width=-1):
                                dpg.add_plot_legend()
                                dpg.add_plot_axis(dpg.mvXAxis, label="Tempo [s]", tag="ax_t_joints")
                                with dpg.plot_axis(dpg.mvYAxis, label="deg / mm"):
                                    dpg.add_line_series([], [], label="q1 [deg]", tag="ser_q1")
                                    dpg.add_line_series([], [], label="q2 [deg]", tag="ser_q2")
                                    dpg.add_line_series([], [], label="z [mm]", tag="ser_z")
                        with dpg.tab(label="Dinâmica (Euler–Lagrange)"):
                            with dpg.plot(height=250, width=-1):
                                dpg.add_plot_legend()
                                dpg.add_plot_axis(dpg.mvXAxis, label="Tempo [s]", tag="ax_t_dyn")
                                with dpg.plot_axis(dpg.mvYAxis, label="N.m / N"):
                                    dpg.add_line_series([], [], label="tau1 [N.m]", tag="ser_tau1")
                                    dpg.add_line_series([], [], label="tau2 [N.m]", tag="ser_tau2")
                                    dpg.add_line_series([], [], label="fz [N]", tag="ser_fz")

        dpg.set_primary_window("main_window", True)
        dpg.setup_dearpygui()
        dpg.show_viewport()

        try:
            while dpg.is_dearpygui_running():
                self._tick()
                dpg.render_dearpygui_frame()
        finally:
            self.link.disconnect()
            dpg.destroy_context()


def launch_gui() -> None:
    """Ponto de entrada para iniciar a aplicação 3D em Dear PyGui."""
    ScaraApp().run()
