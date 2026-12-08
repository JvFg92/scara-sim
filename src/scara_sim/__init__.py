"""Pacote de modelagem, simulação 3D e controle do robô SCARA (ESP32)."""

from .config import (
    DYNAMIC_PARAMS,
    PROTOCOL_CONFIG,
    ROBOT_CONFIG,
    DynamicParams,
    ProtocolConfig,
    RobotConfig,
)
from .dynamics import EffortBreakdown, ScaraDynamics
from .kinematics import ElbowBranch, IKResult, JointState, ScaraKinematics, wrap_angle
from .link import MockScaraLink, ScaraLinkBase, SerialScaraLink
from .protocol import (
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
    crc16_ccitt_false,
    encode_frame,
)
from .safety import Fault, JointLimits, SafetyMonitor, SafetyVerdict
from .trajectory import Trajectory, TrajectoryPlanner, quintic_time_scaling

__all__ = [
    "RobotConfig",
    "DynamicParams",
    "ProtocolConfig",
    "ROBOT_CONFIG",
    "DYNAMIC_PARAMS",
    "PROTOCOL_CONFIG",
    "ElbowBranch",
    "JointState",
    "IKResult",
    "ScaraKinematics",
    "wrap_angle",
    "EffortBreakdown",
    "ScaraDynamics",
    "Fault",
    "JointLimits",
    "SafetyVerdict",
    "SafetyMonitor",
    "Trajectory",
    "TrajectoryPlanner",
    "quintic_time_scaling",
    "MessageId",
    "RobotState",
    "SafetyCmd",
    "ControlMode",
    "JogDirection",
    "JointId",
    "HomingCmd",
    "EstopCmd",
    "JointSetpointPacket",
    "JointTelemetryPacket",
    "StatusFaultPacket",
    "DeviceInfoPacket",
    "crc16_ccitt_false",
    "encode_frame",
    "FrameParser",
    "ScaraLinkBase",
    "MockScaraLink",
    "SerialScaraLink",
]
