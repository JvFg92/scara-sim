"""Parâmetros físicos, cinemáticos, dinâmicos, de segurança e protocolo do SCARA.

As constantes geométricas, escalas de passo, limites de velocidade/aceleração,
regras de segurança e parâmetros do protocolo serial espelham diretamente os
arquivos ``Config.hpp`` e ``Protocol.hpp`` do firmware ESP32.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotConfig:
    """Especificidades mecânicas, cinemáticas e de segurança do robô SCARA RRP.

    Todas as grandezas seguem exatamente as unidades adotadas pelo firmware
    (milímetros para comprimentos/Z, radianos para ângulos de junta e segundos
    para tempo), facilitando a validação cruzada com o controlador embarcado.

    Attributes:
        l1_mm: Comprimento do elo 1 (ombro ao cotovelo) em mm.
        l2_mm: Comprimento do elo 2 (cotovelo ao TCP) em mm.
        coupling_ratio: Fator de acoplamento mecânico ombro-cotovelo (0.0 neste robô).
        microsteps: Fator de micropasso configurado nos drivers de motor de passo.
        full_steps_per_90_shoulder: Passos completos por 90 graus no ombro.
        full_steps_per_90_elbow: Passos completos por 90 graus no cotovelo.
        full_steps_per_mm_z: Passos completos por milímetro no eixo Z.
        speed_scale: Multiplicador global sobre as velocidades de referência.
        control_loop_hz: Frequência da malha de controle do firmware em Hz.
        telemetry_hz: Frequência de publicação de telemetria em Hz.
        speed_ramp_time_s: Tempo de rampa para atingir a velocidade máxima em s.
        limit_margin_rad: Margem de segurança dos fins de curso rotativos em rad.
        limit_margin_mm: Margem de segurança dos fins de curso do eixo Z em mm.
        max_setpoint_lead_s: Avanço máximo permitido do setpoint em segundos.
        max_tcp_speed_mm_s: Velocidade máxima permitida no TCP em mm/s.
        max_tcp_accel_mm_s2: Aceleração máxima permitida no TCP em mm/s².
        min_tool_radius_mm: Raio mínimo de proteção contra colisão na base em mm.
        default_q1_limit_rad: Limite simétrico padrão de :math:`q_1` para simulação em rad.
        default_q2_limit_rad: Limite simétrico padrão de :math:`q_2` para simulação em rad.
        default_z_min_mm: Limite inferior padrão do eixo Z para simulação em mm.
        default_z_max_mm: Limite superior padrão do eixo Z para simulação em mm.
    """

    l1_mm: float = 228.0
    l2_mm: float = 136.5
    coupling_ratio: float = 0.0

    microsteps: float = 16.0
    full_steps_per_90_shoulder: float = 1050.0
    full_steps_per_90_elbow: float = 800.0
    full_steps_per_mm_z: float = 100.0

    speed_scale: float = 2.0
    control_loop_hz: int = 100
    telemetry_hz: int = 30
    speed_ramp_time_s: float = 0.2

    limit_margin_rad: float = 0.035
    limit_margin_mm: float = 2.0
    max_setpoint_lead_s: float = 0.5

    max_tcp_speed_mm_s: float = 250.0
    max_tcp_accel_mm_s2: float = 2500.0
    min_tool_radius_mm: float = 100.0

    # Limites nominais usados no modo simulação (sobrescritos por JOINT_LIMITS no hardware)
    default_q1_limit_rad: float = math.radians(135.0)
    default_q2_limit_rad: float = math.radians(145.0)
    default_z_min_mm: float = 0.0
    default_z_max_mm: float = 150.0

    @property
    def dt_s(self) -> float:
        """Período da malha de controle :math:`\\Delta t = 1 / f_c` em segundos."""
        return 1.0 / float(self.control_loop_hz)

    @property
    def steps_per_rad_shoulder(self) -> float:
        """Resolução do ombro em micropassos por radiano."""
        return self.full_steps_per_90_shoulder * self.microsteps / (math.pi / 2.0)

    @property
    def steps_per_rad_elbow(self) -> float:
        """Resolução do cotovelo em micropassos por radiano."""
        return self.full_steps_per_90_elbow * self.microsteps / (math.pi / 2.0)

    @property
    def steps_per_mm_z(self) -> float:
        """Resolução do eixo Z em micropassos por milímetro."""
        return self.full_steps_per_mm_z * self.microsteps

    @property
    def steps_per_s_ceiling(self) -> float:
        """Teto rígido de pulsos/s imposto pelo periférico RMT (256 símbolos/tick)."""
        return 0.75 * 256.0 * float(self.control_loop_hz)

    @property
    def max_speed_steps_shoulder(self) -> float:
        """Velocidade máxima do ombro em passos/s."""
        return min(100.0 * self.microsteps * self.speed_scale, self.steps_per_s_ceiling)

    @property
    def max_speed_steps_elbow(self) -> float:
        """Velocidade máxima do cotovelo em passos/s."""
        return min(100.0 * self.microsteps * self.speed_scale, self.steps_per_s_ceiling)

    @property
    def max_speed_steps_z(self) -> float:
        """Velocidade máxima do eixo Z em passos/s."""
        return min(800.0 * self.microsteps * self.speed_scale, self.steps_per_s_ceiling)

    @property
    def max_speed_rad_s_shoulder(self) -> float:
        """Velocidade máxima do ombro em rad/s."""
        return self.max_speed_steps_shoulder / self.steps_per_rad_shoulder

    @property
    def max_speed_rad_s_elbow(self) -> float:
        """Velocidade máxima do cotovelo em rad/s."""
        return self.max_speed_steps_elbow / self.steps_per_rad_elbow

    @property
    def max_speed_mm_s_z(self) -> float:
        """Velocidade máxima do eixo Z em mm/s."""
        return self.max_speed_steps_z / self.steps_per_mm_z

    @property
    def r_min_mm(self) -> float:
        """Raio mínimo cinemático :math:`|L_1 - L_2|` em mm."""
        return abs(self.l1_mm - self.l2_mm)

    @property
    def r_max_mm(self) -> float:
        """Alcance máximo cinemático :math:`L_1 + L_2` em mm."""
        return self.l1_mm + self.l2_mm


@dataclass(frozen=True)
class DynamicParams:
    """Parâmetros inerciais no Sistema Internacional (SI) para a dinâmica do SCARA.

    Valores nominais adotados para um manipulador SCARA de bancada compatível com
    :math:`L_1 = 0{,}228\\text{ m}` e :math:`L_2 = 0{,}1365\\text{ m}`. Podem ser
    ajustados conforme medições experimentais do protótipo físico.

    Attributes:
        m1_kg: Massa do elo 1 (braço superior) em kg.
        m2_kg: Massa do elo 2 (antebraço) em kg.
        m3_kg: Massa do conjunto prismático Z + ferramenta + carga útil em kg.
        lc1_m: Distância do eixo do ombro ao centro de massa do elo 1 em m.
        lc2_m: Distância do eixo do cotovelo ao centro de massa do elo 2 em m.
        i1_kg_m2: Momento de inércia do elo 1 em torno do seu CM (eixo Z) em kg·m².
        i2_kg_m2: Momento de inércia do elo 2 em torno do seu CM (eixo Z) em kg·m².
        b1_nms_rad: Coeficiente de atrito viscoso da junta 1 em N·m·s/rad.
        b2_nms_rad: Coeficiente de atrito viscoso da junta 2 em N·m·s/rad.
        b3_ns_m: Coeficiente de atrito viscoso do eixo prismático Z em N·s/m.
        gravity_m_s2: Aceleração gravitacional padrão em m/s².
    """

    m1_kg: float = 0.85
    m2_kg: float = 0.55
    m3_kg: float = 0.45
    lc1_m: float = 0.114
    lc2_m: float = 0.068
    i1_kg_m2: float = 0.0042
    i2_kg_m2: float = 0.0014
    b1_nms_rad: float = 0.02
    b2_nms_rad: float = 0.015
    b3_ns_m: float = 0.50
    gravity_m_s2: float = 9.80665


@dataclass(frozen=True)
class ProtocolConfig:
    """Constantes do contrato binário de comunicação serial (``Protocol.hpp``).

    Attributes:
        version: Versão major do protocolo exigida pelo host.
        device_name: Identificador nominal do dispositivo.
        baud_rate: Taxa de comunicação UART em bps.
        frame_magic0: Primeiro byte de sincronismo (``0xA5``).
        frame_magic1: Segundo byte de sincronismo (``0x5A``).
        max_payload: Tamanho máximo do payload em bytes.
        link_timeout_ms: Tempo limite do watchdog enquanto armado em ms.
        jog_timeout_ms: Tempo limite sem atualização de jog para parada automática em ms.
    """

    version: int = 2
    device_name: str = "ScaraArm"
    baud_rate: int = 921600
    frame_magic0: int = 0xA5
    frame_magic1: int = 0x5A
    max_payload: int = 255
    link_timeout_ms: int = 500
    jog_timeout_ms: int = 300


ROBOT_CONFIG = RobotConfig()
DYNAMIC_PARAMS = DynamicParams()
PROTOCOL_CONFIG = ProtocolConfig()
