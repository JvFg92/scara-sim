"""Camada de comunicação com o firmware ESP32 (Serial real + Simulador Mock).

Fornece uma interface unificada (:class:`ScaraLinkBase`) consumida pela
aplicação Dear PyGui (Fase 5), permitindo alternar sem esforço entre:

* :class:`MockScaraLink`: réplica local do firmware (``MotionProfile``,
  ``Machine.hpp`` e ``Safety.hpp``) trafegando frames binários v2.
* :class:`SerialScaraLink`: conexão UART real a ``921600`` baud via ``pyserial``.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from abc import ABC, abstractmethod
from typing import List, Optional

from .config import PROTOCOL_CONFIG, ROBOT_CONFIG, RobotConfig
from .kinematics import JointState
from .protocol import (
    NO_JOINT,
    ControlMode,
    DeviceInfoPacket,
    EstopCmd,
    FrameParser,
    HomingCmd,
    JogDirection,
    JointId,
    JointSetpointPacket,
    JointTelemetryPacket,
    MessageId,
    RobotState,
    SafetyCmd,
    StatusFaultPacket,
    encode_frame,
    pack_joint_limits,
    unpack_joint_limits,
)
from .safety import Fault, JointLimits, SafetyMonitor


class ScaraLinkBase(ABC):
    """Interface comum para comunicação com o robô SCARA (real ou simulado)."""

    def __init__(self, config: RobotConfig = ROBOT_CONFIG) -> None:
        self.cfg = config
        self._lock = threading.Lock()
        self._seq = 0
        self.connected = False
        self.telemetry = JointTelemetryPacket(0, 0.0, 0.6, 40.0, 0)
        self.status = StatusFaultPacket(
            state=RobotState.DISARMED,
            homed_mask=0,
            fault=Fault.NONE,
            fault_joint=NO_JOINT,
            armed=False,
            mode=ControlMode.NORMAL,
            calibrated_mask=0x07,
        )
        self.limits = JointLimits.default(config)
        self.device_info: Optional[DeviceInfoPacket] = None
        self.logs: List[str] = []

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _append_log(self, msg: str) -> None:
        with self._lock:
            self.logs.append(msg)
            if len(self.logs) > 200:
                self.logs = self.logs[-200:]

    @abstractmethod
    def connect(self) -> None:
        """Abre a conexão com o controlador."""

    @abstractmethod
    def disconnect(self) -> None:
        """Encerra a conexão com segurança."""

    @abstractmethod
    def _send_raw(self, frame: bytes) -> None:
        """Envia um frame binário já codificado."""

    def send_arm(self, armed: bool) -> None:
        cmd = SafetyCmd.ARM if armed else SafetyCmd.DISARM
        self._send_raw(encode_frame(MessageId.SAFETY_CONTROL, struct.pack("<B", int(cmd))))

    def send_mode(self, mode: ControlMode) -> None:
        self._send_raw(encode_frame(MessageId.MODE_CONTROL, struct.pack("<B", int(mode))))

    def send_home(self, joint_mask: int = 0x07) -> None:
        self._send_raw(encode_frame(MessageId.HOMING_CONTROL, struct.pack("<BB", int(HomingCmd.HOME), joint_mask)))

    def send_fault_reset(self) -> None:
        self._send_raw(encode_frame(MessageId.HOMING_CONTROL, struct.pack("<BB", int(HomingCmd.FAULT_RESET), 0)))

    def send_estop(self, engage: bool = True) -> None:
        cmd = EstopCmd.ENGAGE if engage else EstopCmd.RELEASE
        self._send_raw(encode_frame(MessageId.ESTOP, struct.pack("<B", int(cmd))))

    def send_setpoint(self, q1: float, q2: float, z_mm: float) -> int:
        seq = self._next_seq()
        pkt = JointSetpointPacket(q1=q1, q2=q2, z_mm=z_mm, seq=seq)
        self._send_raw(encode_frame(MessageId.JOINT_SETPOINT, pkt.pack()))
        return seq

    def send_jog(self, joint: JointId, direction: JogDirection, speed_percent: int = 100) -> None:
        seq = self._next_seq()
        payload = struct.pack("<BBBB", int(joint), int(direction), max(0, min(100, speed_percent)), seq)
        self._send_raw(encode_frame(MessageId.JOINT_JOG, payload))

    def send_heartbeat(self) -> None:
        self._send_raw(encode_frame(MessageId.HEARTBEAT, b""))

    def request_device_info(self) -> None:
        self._send_raw(encode_frame(MessageId.DEVICE_INFO, b""))

    def request_limits(self) -> None:
        self._send_raw(encode_frame(MessageId.JOINT_LIMITS, b""))

    def get_snapshot(self) -> tuple[JointTelemetryPacket, StatusFaultPacket, JointLimits]:
        """Retorna cópia thread-safe de ``(telemetry, status, limits)``."""
        with self._lock:
            return self.telemetry, self.status, self.limits


class MockScaraLink(ScaraLinkBase):
    """Simulador local do firmware ESP32 operando sobre o protocolo binário v2.

    Decodifica os mesmos frames enviados por :class:`ScaraLinkBase`, aplica o
    perfil de velocidade de ``MotionProfile.hpp`` e executa as verificações de
    ``SafetyMonitor`` a cada passo ``step(dt_s)``.
    """

    def __init__(self, config: RobotConfig = ROBOT_CONFIG) -> None:
        super().__init__(config)
        self._parser = FrameParser()
        self._safety = SafetyMonitor(config)
        self._start_t = time.monotonic()
        self._q = [0.0, 0.6, 40.0]
        self._qd = [0.0, 0.0, 0.0]
        self._target = list(self._q)
        self._seq_echo = 0
        self._armed = False
        self._estop = False
        self._homed_mask = 0
        self._mode = ControlMode.NORMAL
        self._fault = Fault.NONE
        self._fault_joint = NO_JOINT
        self._state = RobotState.DISARMED

    def connect(self) -> None:
        self.connected = True
        self.device_info = DeviceInfoPacket(3, PROTOCOL_CONFIG.version, 0)
        self._publish()
        self._append_log("[MOCK] Conectado ao simulador local do firmware SCARA v2.")

    def disconnect(self) -> None:
        self.connected = False
        self._armed = False
        self._state = RobotState.DISARMED
        self._publish()

    def _send_raw(self, frame: bytes) -> None:
        if not self.connected:
            return
        for msg_id, payload in self._parser.feed(frame):
            self._handle_fw_frame(msg_id, payload)

    def _handle_fw_frame(self, msg_id: int, payload: bytes) -> None:
        if msg_id == MessageId.SAFETY_CONTROL and len(payload) == 1:
            cmd = SafetyCmd(payload[0])
            if cmd == SafetyCmd.ARM and not self._estop and self._fault == Fault.NONE:
                self._armed = True
                self._state = RobotState.IDLE if self._homed_mask == 0x07 else RobotState.BOOT
                self._append_log("[MOCK] Robô ARMADO.")
            else:
                self._armed = False
                self._state = RobotState.DISARMED
                self._qd = [0.0, 0.0, 0.0]
                self._target = list(self._q)
                self._append_log("[MOCK] Robô DESARMADO.")
        elif msg_id == MessageId.ESTOP and len(payload) == 1:
            cmd = EstopCmd(payload[0])
            self._estop = cmd == EstopCmd.ENGAGE
            if self._estop:
                self._armed = False
                self._state = RobotState.ESTOP
                self._fault = Fault.ESTOP
                self._qd = [0.0, 0.0, 0.0]
                self._target = list(self._q)
                self._append_log("[MOCK] E-STOP ACIONADO.")
        elif msg_id == MessageId.MODE_CONTROL and len(payload) == 1:
            self._mode = ControlMode(payload[0])
            if self._armed and self._fault == Fault.NONE:
                if self._mode == ControlMode.CALIBRATE:
                    self._state = RobotState.CALIBRATING
                else:
                    self._state = RobotState.IDLE if self._homed_mask == 0x07 else RobotState.BOOT
        elif msg_id == MessageId.HOMING_CONTROL and len(payload) == 2:
            cmd = HomingCmd(payload[0])
            mask = payload[1]
            if cmd == HomingCmd.HOME and self._armed:
                self._homed_mask |= mask & 0x07
                self._state = RobotState.IDLE if self._homed_mask == 0x07 else RobotState.BOOT
                self._append_log(f"[MOCK] Homing concluído (mask=0x{self._homed_mask:02X}).")
            elif cmd == HomingCmd.FAULT_RESET:
                self._estop = False
                self._fault = Fault.NONE
                self._fault_joint = NO_JOINT
                self._armed = False
                self._state = RobotState.DISARMED
                self._safety.reset_tool_monitor()
                self._append_log("[MOCK] Falha/E-Stop resetado (robô em DISARMED).")
        elif msg_id == MessageId.JOINT_SETPOINT and len(payload) == 13:
            sp = JointSetpointPacket.unpack(payload)
            if self._armed and self._state in (RobotState.IDLE, RobotState.MOVING) and self._mode == ControlMode.NORMAL:
                verdict = self._safety.check_setpoint(
                    JointState(sp.q1, sp.q2, sp.z_mm),
                    JointState(*self._q),
                    self.limits,
                )
                if not verdict.ok:
                    self._fault = verdict.fault
                    self._fault_joint = NO_JOINT if verdict.joint is None else verdict.joint
                    self._armed = False
                    self._state = RobotState.FAULT
                    self._qd = [0.0, 0.0, 0.0]
                    self._target = list(self._q)
                    self._append_log(f"[MOCK] FAULT {verdict.fault.name}: {verdict.message}")
                else:
                    self._target = [sp.q1, sp.q2, sp.z_mm]
                    self._seq_echo = sp.seq
                    self._state = RobotState.MOVING
        elif msg_id == MessageId.DEVICE_INFO:
            self.device_info = DeviceInfoPacket(3, PROTOCOL_CONFIG.version, 0)
        elif msg_id == MessageId.JOINT_LIMITS:
            self.limits = unpack_joint_limits(pack_joint_limits(self.limits))
        self._publish()

    def step(self, dt_s: float) -> None:
        """Avança a simulação interna do firmware em ``dt_s`` segundos."""
        if not self.connected:
            return
        if self._armed and self._state in (RobotState.IDLE, RobotState.MOVING):
            v_caps = (
                self.cfg.max_speed_rad_s_shoulder,
                self.cfg.max_speed_rad_s_elbow,
                self.cfg.max_speed_mm_s_z,
            )
            a_caps = tuple(v / self.cfg.speed_ramp_time_s for v in v_caps)
            moving = False
            for i in range(3):
                err = self._target[i] - self._q[i]
                v_brake = math.sqrt(2.0 * a_caps[i] * abs(err))
                v_want = math.copysign(min(v_caps[i], v_brake), err) if abs(err) > 1e-6 else 0.0
                max_dv = a_caps[i] * dt_s
                self._qd[i] += max(-max_dv, min(max_dv, v_want - self._qd[i]))
                delta = self._qd[i] * dt_s
                if abs(delta) >= abs(err):
                    self._q[i] = self._target[i]
                    self._qd[i] = 0.0
                else:
                    self._q[i] += delta
                    moving = True
            self._state = RobotState.MOVING if moving else RobotState.IDLE
        self._publish()

    def _publish(self) -> None:
        ts_ms = int((time.monotonic() - self._start_t) * 1000.0)
        with self._lock:
            self.telemetry = JointTelemetryPacket(ts_ms, self._q[0], self._q[1], self._q[2], self._seq_echo)
            self.status = StatusFaultPacket(
                state=self._state,
                homed_mask=self._homed_mask,
                fault=self._fault,
                fault_joint=self._fault_joint,
                armed=self._armed,
                mode=self._mode,
                calibrated_mask=0x07,
            )


class SerialScaraLink(ScaraLinkBase):
    """Cliente UART real (``921600`` baud) para comunicação direta com o ESP32."""

    def __init__(self, port: str, baudrate: int = PROTOCOL_CONFIG.baud_rate, config: RobotConfig = ROBOT_CONFIG) -> None:
        super().__init__(config)
        self.port = port
        self.baudrate = baudrate
        self._ser = None
        self._stop_evt = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._hb_thread: Optional[threading.Thread] = None
        self._tx_lock = threading.Lock()
        self._parser = FrameParser()

    def connect(self) -> None:
        import serial  # importação tardia para manter o módulo testável sem hardware

        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
        self.connected = True
        self._stop_evt.clear()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True)
        self._rx_thread.start()
        self._hb_thread.start()
        self.request_device_info()
        self.request_limits()
        self._append_log(f"[SERIAL] Conectado em {self.port} @ {self.baudrate} baud.")

    def disconnect(self) -> None:
        self._stop_evt.set()
        self.connected = False
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _send_raw(self, frame: bytes) -> None:
        if not self.connected or self._ser is None:
            return
        with self._tx_lock:
            self._ser.write(frame)

    def _hb_loop(self) -> None:
        while not self._stop_evt.is_set():
            self.send_heartbeat()
            self._stop_evt.wait(0.15)  # bem abaixo do LINK_TIMEOUT_MS = 500 ms

    def _rx_loop(self) -> None:
        while not self._stop_evt.is_set() and self._ser is not None:
            try:
                chunk = self._ser.read(256)
            except Exception:
                break
            if not chunk:
                continue
            for msg_id, payload in self._parser.feed(chunk):
                self._dispatch(msg_id, payload)

    def _dispatch(self, msg_id: int, payload: bytes) -> None:
        with self._lock:
            if msg_id == MessageId.JOINT_TELEMETRY and len(payload) == 17:
                self.telemetry = JointTelemetryPacket.unpack(payload)
            elif msg_id == MessageId.STATUS_FAULT and len(payload) == 7:
                self.status = StatusFaultPacket.unpack(payload)
            elif msg_id == MessageId.JOINT_LIMITS and len(payload) == 24:
                self.limits = unpack_joint_limits(payload)
            elif msg_id == MessageId.DEVICE_INFO and len(payload) == 3:
                self.device_info = DeviceInfoPacket.unpack(payload)
            elif msg_id == MessageId.DEVICE_LOG and len(payload) >= 2:
                text = payload[1:].decode("utf-8", errors="replace")
                self.logs.append(f"[ESP32] {text}")
