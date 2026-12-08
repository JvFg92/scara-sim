"""Testes unitários do protocolo binário v2 e do simulador Mock ESP32."""

import math
from scara_sim import (
    Fault,
    FrameParser,
    JointSetpointPacket,
    MessageId,
    MockScaraLink,
    RobotState,
    crc16_ccitt_false,
    encode_frame,
)


def test_wire_sizes_and_crc_parser() -> None:
    sp = JointSetpointPacket(q1=0.25, q2=-0.5, z_mm=60.0, seq=7)
    raw_payload = sp.pack()
    assert len(raw_payload) == 13  # static_assert(sizeof(JointSetpoint) == 13)

    frame = encode_frame(MessageId.JOINT_SETPOINT, raw_payload)
    assert frame[:2] == b"\xA5\x5A"
    assert len(frame) == 13 + 6

    parser = FrameParser()
    # Simula ruído antes do frame e entrega fragmentada
    out = parser.feed(b"\x00\xFF" + frame[:5])
    assert out == []
    out = parser.feed(frame[5:])
    assert len(out) == 1
    msg_id, payload = out[0]
    assert msg_id == MessageId.JOINT_SETPOINT
    decoded = JointSetpointPacket.unpack(payload)
    assert math.isclose(decoded.q1, 0.25, rel_tol=1e-6)
    assert math.isclose(decoded.q2, -0.5, rel_tol=1e-6)
    assert math.isclose(decoded.z_mm, 60.0, rel_tol=1e-6)
    assert decoded.seq == 7


def test_corrupted_crc_is_dropped() -> None:
    frame = bytearray(encode_frame(MessageId.HEARTBEAT, b""))
    frame[-1] ^= 0xFF
    assert FrameParser().feed(bytes(frame)) == []
    assert crc16_ccitt_false(b"123456789") == 0x29B1  # vetor padrão CCITT-FALSE


def test_mock_link_state_machine_and_motion() -> None:
    link = MockScaraLink()
    link.connect()
    _, st, _ = link.get_snapshot()
    assert st.state == RobotState.DISARMED

    link.send_arm(True)
    link.send_home(0x07)
    _, st, _ = link.get_snapshot()
    assert st.state == RobotState.IDLE and st.homed_mask == 0x07

    # Envia setpoint seguro e avança 1 segundo de simulação (100 ticks de 10 ms)
    link.send_setpoint(0.1, 0.7, 45.0)
    for _ in range(100):
        link.step(0.01)
    tel, st, _ = link.get_snapshot()
    assert math.isclose(tel.q1, 0.1, abs_tol=1e-3)
    assert math.isclose(tel.q2, 0.7, abs_tol=1e-3)
    assert math.isclose(tel.z_mm, 45.0, abs_tol=1e-2)
    assert st.state == RobotState.IDLE

    # E-Stop desarma e trava até FAULT_RESET
    link.send_estop(True)
    _, st, _ = link.get_snapshot()
    assert st.state == RobotState.ESTOP and st.fault == Fault.ESTOP
    link.send_fault_reset()
    _, st, _ = link.get_snapshot()
    assert st.state == RobotState.DISARMED and st.fault == Fault.NONE
