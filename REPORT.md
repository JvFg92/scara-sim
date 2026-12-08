# Relatório Técnico — Simulação, Dinâmica e Controle 3D do Robô SCARA (ESP32)

> **Documentação da API (Sphinx):** `https://jvfg92.github.io/scara-sim/`

## 1. Especificidades do Manipulador SCARA

O sistema modela e controla um manipulador **SCARA RRP** de 3 graus de liberdade ($q_1$ ombro, $q_2$ cotovelo, $z$ eixo prismático vertical), cujas constantes espelham diretamente `Config.hpp` e `Protocol.hpp` do firmware embarcado em **ESP32**:

| Parâmetro | Valor | Origem no Firmware |
| :--- | :--- | :--- |
| Comprimentos dos elos ($L_1 / L_2$) | `228.0 mm` / `136.5 mm` | `Config.hpp` |
| Alcance cinemático ($r_{\min} \dots r_{\max}$) | `91.5 mm` a `364.5 mm` | `Kinematics.hpp` |
| Raio mínimo seguro (`INSIDE_BASE`) | `100.0 mm` | `Safety.hpp` |
| Limites do TCP (`TCP_SPEED` / `TCP_ACCEL`) | `250.0 mm/s` / `2500.0 mm/s²` | `Safety.hpp` |
| Malha de controle / Telemetria | `100 Hz` / `30 Hz` | `Controller.cpp` |
| Protocolo Serial UART | `921600 baud`, v2, `CRC-16/CCITT-FALSE` | `Protocol.hpp` / `Link.cpp` |

## 2. Modelagem Cinemática e Dinâmica

A cinemática direta, o Jacobiano geométrico e a equação dinâmica de Euler–Lagrange no Sistema Internacional são dados por:

```math
x = L_1 \cos q_1 + L_2 \cos(q_1 + q_2), \qquad y = L_1 \sin q_1 + L_2 \sin(q_1 + q_2), \qquad z = z
```

```math
\boldsymbol{\tau} = M(\mathbf{q})\ddot{\mathbf{q}} + C(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) + B\dot{\mathbf{q}}
```

A consistência do modelo foi verificada via `pytest` (19 testes), incluindo precisão de $10^{-6}$ no ciclo IK/FK, concordância do Jacobiano analítico contra diferenças finitas e antissimetria exata de $\dot{M} - 2C$.

## 3. Validação Integrada e Resultados

Os gráficos gerados por `scripts/generate_figures.py` comprovam:
1. **Respeito ao envelope de trabalho e zona proibida:** toda a trajetória cartesiana 3D permanece entre $r = 100\text{ mm}$ e $r = 364.5\text{ mm}$.
2. **Suavidade e segurança a 100 Hz:** o perfil polinomial quíntico mantém $\|v_{\text{TCP}}\|$ abaixo do teto de `250 mm/s` e permite rastreamento contínuo no `MockScaraLink` sem disparar `SETPOINT_JUMP`.
3. **Esforços dinâmicos:** o eixo $Z$ sustenta continuamente a parcela gravitacional $m_3 g$, enquanto $\tau_1$ e $\tau_2$ concentram os esforços inerciais e de Coriolis nas acelerações e desacelerações.

![Envelope e Trajetória 3D](figures/fig1_workspace_trajectory_3d.png)
![Cinemática e Rastreamento](figures/fig2_kinematics_tracking.png)
![Dinâmica de Euler-Lagrange](figures/fig3_dynamics_torques.png)

## Demonstração em Vídeo (Animação 3D)

[![Assistir Demonstração 3D do SCARA](media/scara_preview.png)](https://jvfg92.github.io/scara-sim/validation.html)

> **[Assistir ao vídeo embarcado na página de Validação do Sphinx](https://jvfg92.github.io/scara-sim/validation.html)**
