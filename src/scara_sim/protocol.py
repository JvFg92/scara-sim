"""Contrato binário serial v2 compatível com ``Protocol.hpp`` e ``Link.cpp``.

Formato do frame no barramento UART (``921600`` baud, little-endian):
``[0xA5, 0x5A, msg_id, length, payload..., crc_lo, crc_hi]``, onde o CRC é
``CRC-16/CCITT-FALSE`` (polinômio ``0x1021``, valor inicial ``0xFFFF``)
calculado sobre ``[msg_id, length] + payload``.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import List, Tuple

from .config import PROTOCOL_CONFIG
from .safety import Fault, JointLimits


class MessageId(IntEnum):
    """Identificadores de mensagem idênticos a ``Protocol::Message``."""

    JOINT_TELEMETRY = 0x03
    STATUS_FAULT = 0x04
    HOMING_CONTROL = 0x05
    ESTOP = 0x06
    DEVICE_INFO = 0x07
    SAFETY_CONTROL = 0x09
    MODE_CONTROL = 0x0A
    JOINT_JOG = 0x0B
    JOINT_LIMITS = 0x0D
    DEVICE_LOG = 0x0E
    JOINT_SETPOINT = 0x10
    HEARTBEAT = 0x11


class RobotState(IntEnum):
    """Estados da máquina de controle idênticos a ``Protocol::RobotState``."""

    BOOT = 0
    HOMING = 1
    IDLE = 2
    MOVING = 3
    FAULT = 4
    ESTOP = 5
    DISARMED = 6
    CALIBRATING = 7


class SafetyCmd(IntEnum):
    DISARM = 0
    ARM = 1


class ControlMode(IntEnum):
    NORMAL = 0
    CALIBRATE = 1


class JogDirection(IntEnum):
    STOP = 0
    POSITIVE = 1
    NEGATIVE = 2


class JointId(IntEnum):
    SHOULDER = 0
    ELBOW = 1
    Z = 2


class HomingCmd(IntEnum):
    HOME = 0
    CALIBRATE_SPAN = 1
    ABORT = 2
    FAULT_RESET = 3
    FORGET = 4


class EstopCmd(IntEnum):
    RELEASE = 0
    ENGAGE = 1


NO_JOINT: int = 0xFF


@dataclass(frozen=True)
class JointSetpointPacket:
    """Payload de ``JOINT_SETPOINT`` (13 bytes: ``<fffB``)."""

    q1: float
    q2: float
    z_mm: float
    seq: int = 0

    def pack(self) -> bytes:
        return struct.pack("<fffB", self.q1, self.q2, self.z_mm, self.seq & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> "JointSetpointPacket":
        q1, q2, z_mm, seq = struct.unpack("<fffB", data)
        return cls(q1=q1, q2=q2, z_mm=z_mm, seq=seq)


@dataclass(frozen=True)
class JointTelemetryPacket:
    """Payload de ``JOINT_TELEMETRY`` (17 bytes: ``<IfffB``)."""

    timestamp_ms: int
    q1: float
    q2: float
    z_mm: float
    seq_echo: int

    def pack(self) -> bytes:
        return struct.pack("<IfffB", self.timestamp_ms & 0xFFFFFFFF, self.q1, self.q2, self.z_mm, self.seq_echo & 0xFF)

    @classmethod
    def unpack(cls, data: bytes) -> "JointTelemetryPacket":
        ts, q1, q2, z_mm, seq_echo = struct.unpack("<IfffB", data)
        return cls(timestamp_ms=ts, q1=q1, q2=q2, z_mm=z_mm, seq_echo=seq_echo)


@dataclass(frozen=True)
class StatusFaultPacket:
    """Payload de ``STATUS_FAULT`` (7 bytes: ``<BBBBBBB``)."""

    state: RobotState
    homed_mask: int
    fault: Fault
    fault_joint: int
    armed: bool
    mode: ControlMode
    calibrated_mask: int

    def pack(self) -> bytes:
        return struct.pack(
            "<BBBBBBB",
            int(self.state),
            self.homed_mask & 0xFF,
            int(self.fault),
            self.fault_joint & 0xFF,
            1 if self.armed else 0,
            int(self.mode),
            self.calibrated_mask & 0xFF,
        )

    @classmethod
    def unpack(cls, data: bytes) -> "StatusFaultPacket":
        st, homed, flt, flt_j, armed, mode, calib = struct.unpack("<BBBBBBB", data)
        return cls(
            state=RobotState(st),
            homed_mask=homed,
            fault=Fault(flt),
            fault_joint=flt_j,
            armed=bool(armed),
            mode=ControlMode(mode),
            calibrated_mask=calib,
        )


@dataclass(frozen=True)
class DeviceInfoPacket:
    """Payload de ``DEVICE_INFO`` (3 bytes: ``<BBB``)."""

    joint_count: int
    fw_major: int
    fw_minor: int

    def pack(self) -> bytes:
        return struct.pack("<BBB", self.joint_count, self.fw_major, self.fw_minor)

    @classmethod
    def unpack(cls, data: bytes) -> "DeviceInfoPacket":
        jc, maj, mn = struct.unpack("<BBB", data)
        return cls(joint_count=jc, fw_major=maj, fw_minor=mn)


def pack_joint_limits(limits: JointLimits) -> bytes:
    """Empacota :class:`JointLimits` em 24 bytes (``<ffffff``)."""
    return struct.pack(
        "<ffffff",
        limits.shoulder_min_rad,
        limits.shoulder_max_rad,
        limits.elbow_min_rad,
        limits.elbow_max_rad,
        limits.z_min_mm,
        limits.z_max_mm,
    )


def unpack_joint_limits(data: bytes) -> JointLimits:
    """Desempacota 24 bytes (``<ffffff``) em :class:`JointLimits`."""
    s_min, s_max, e_min, e_max, z_min, z_max = struct.unpack("<ffffff", data)
    return JointLimits(s_min, s_max, e_min, e_max, z_min, z_max)


def crc16_ccitt_false(data: bytes, init: int = 0xFFFF) -> int:
    """Calcula CRC-16/CCITT-FALSE idêntico à função ``crc16`` de ``Link.cpp``."""
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_id: MessageId, payload: bytes = b"") -> bytes:
    """Monta um frame binário completo pronto para transmissão na UART."""
    if len(payload) > PROTOCOL_CONFIG.max_payload:
        raise ValueError(f"Payload excede MAX_PAYLOAD ({len(payload)} > {PROTOCOL_CONFIG.max_payload}).")
    body = bytes([int(msg_id), len(payload)]) + payload
    crc = crc16_ccitt_false(body)
    return bytes([PROTOCOL_CONFIG.frame_magic0, PROTOCOL_CONFIG.frame_magic1]) + body + struct.pack("<H", crc)


class FrameParser:
    """Máquina de estados incremental para extrair frames válidos de um fluxo de bytes."""

    def __init__(self) -> None:
        self._state = 0
        self._msg_id = 0
        self._length = 0
        self._payload = bytearray()
        self._crc0 = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        """Alimenta bytes recebidos e retorna lista de tuplas ``(msg_id, payload)`` válidas."""
        frames: List[Tuple[int, bytes]] = []
        m0, m1 = PROTOCOL_CONFIG.frame_magic0, PROTOCOL_CONFIG.frame_magic1

        for b in data:
            if self._state == 0:
                if b == m0:
                    self._state = 1
            elif self._state == 1:
                if b == m1:
                    self._state = 2
                else:
                    self._state = 1 if b == m0 else 0
            elif self._state == 2:
                self._msg_id = b
                self._state = 3
            elif self._state == 3:
                self._length = b
                self._payload.clear()
                self._state = 5 if b == 0 else 4
            elif self._state == 4:
                self._payload.append(b)
                if len(self._payload) == self._length:
                    self._state = 5
            elif self._state == 5:
                self._crc0 = b
                self._state = 6
            elif self._state == 6:
                expected = self._crc0 | (b << 8)
                body = bytes([self._msg_id, self._length]) + bytes(self._payload)
                if crc16_ccitt_false(body) == expected:
                    frames.append((self._msg_id, bytes(self._payload)))
                self._state = 0

        return frames
