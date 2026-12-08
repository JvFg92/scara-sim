# SCARA — Simulação Cinemática, Dinâmica, Trajetória e Controle 3D (ESP32)

Aplicação dedicada em Python (gerenciada com **`uv`**) para modelagem, simulação 3D interativa em **Dear PyGui**, validação de segurança e comunicação serial binária (v2, `921600` baud) com o firmware **ESP32** do robô **SCARA RRP** ($L_1 = 228.0\text{ mm}$, $L_2 = 136.5\text{ mm}$).

- **Documentação Técnica (Sphinx):** [https://jvfg92.github.io/scara-sim/](https://jvfg92.github.io/scara-sim/)
- **Relatório Técnico Completo:** [`REPORT.md`](REPORT.md)
- 
## Recursos Implementados

- **Cinemática Direta, Inversa e Jacobiano (`kinematics.py`):** FK exata, IK analítica (*Elbow-Down* e *Elbow-Up*), Jacobiano geométrico $J(q)$ e manipulabilidade $|\det J| = L_1 L_2 |\sin q_2|$.
- **Dinâmica de Euler–Lagrange (`dynamics.py`):** Matriz de inércia $M(q)$, Coriolis/centrífuga $C(q, \dot{q})$ (com verificação de antissimetria de $\dot{M} - 2C$), gravidade $g(q)$ e atrito viscoso $B\dot{q}$.
- **Planejamento de Trajetória (`trajectory.py`):** Interpolação no espaço das juntas e cartesiana (linha reta) com escalonamento polinomial de 5º grau (*minimum-jerk*) a `100 Hz`.
- **Segurança (`safety.py`):** Espelho fiel de `Safety.hpp` (`BAD_SETPOINT`, `OUT_OF_LIMITS`, `SETPOINT_JUMP`, `INSIDE_BASE`, `TCP_SPEED`, `TCP_ACCEL`).
- **Comunicação Serial v2 + Simulador Mock (`protocol.py`, `link.py`):** Frames `[0xA5, 0x5A, ID, LEN, PAYLOAD, CRC16-CCITT-FALSE]` compatíveis com `Protocol.hpp` e `Link.cpp`, com *heartbeat* automático (`150 ms`) para o watchdog do ESP32.
- **Interface e Animação 3D (`gui.py`, `main.py`):** Viewport 3D interativo em Dear PyGui com câmera orbital, braço real + fantasma, envelope de trabalho, zona proibida e gráficos em tempo real.

## Execução Rápida

```bash
# 1. Instalar dependências (incluindo pytest e Sphinx)
uv sync --group dev

# 2. Rodar testes unitários (19 testes)
uv run pytest -v

# 3. Gerar figuras de validação (300 DPI)
uv run python scripts/generate_figures.py

# 4. Abrir a aplicação dedicada com animação 3D em Dear PyGui
uv run python main.py

# 5. Compilar e visualizar a documentação Sphinx localmente
uv run sphinx-build -b html docs/source docs/build/html
uv run python -m http.server 8000 --directory docs/build/html
```

## Figuras de Validação

![Envelope e Trajetória 3D](figures/fig1_workspace_trajectory_3d.png)
![Cinemática e Rastreamento](figures/fig2_kinematics_tracking.png)
![Dinâmica de Euler-Lagrange](figures/fig3_dynamics_torques.png)

## Demonstração em Vídeo (Animação 3D)

[![Assistir Demonstração 3D do SCARA](media/scara_preview.png)](https://jvfg92.github.io/scara-sim/validation.html)

> **[Assistir ao vídeo embarcado na página de Validação do Sphinx](https://jvfg92.github.io/scara-sim/validation.html)**
