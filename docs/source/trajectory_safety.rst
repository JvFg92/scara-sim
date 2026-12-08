Planejamento de Trajetória e Segurança
======================================

Perfil Polinomial de 5º Grau (Minimum-Jerk)
-------------------------------------------

Para evitar choques mecânicos e perda de passo nos motores de passo em malha aberta,
o planejador emprega escalonamento temporal quíntico em :math:`\tau = t / T \in [0, 1]`:

.. math::

   s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad
   \dot{s}(0) = \dot{s}(T) = 0, \qquad
   \ddot{s}(0) = \ddot{s}(T) = 0

As trajetórias são amostradas a :math:`100\text{ Hz}` (:math:`\Delta t = 0{,}01\text{ s}`)
e suportam tanto interpolação no **espaço das juntas** quanto **linha reta cartesiana**
com cinemática inversa contínua e cálculo acoplado dos torques de Euler–Lagrange.

Regras de Segurança (Espelho do Firmware)
-----------------------------------------

Antes do envio pela UART (e continuamente durante a execução), a classe
:class:`scara_sim.safety.SafetyMonitor` aplica exatamente as verificações definidas
em ``Safety.hpp``:

* ``BAD_SETPOINT``: rejeita qualquer coordenada ``NaN`` ou infinita.
* ``OUT_OF_LIMITS``: garante :math:`q_i \in [q_{i,\min}, q_{i,\max}]` dentro das margens calibradas.
* ``SETPOINT_JUMP``: bloqueia saltos maiores que :math:`0{,}5\text{ s}` à velocidade máxima da junta.
* ``INSIDE_BASE``: impede a aproximação do TCP à coluna central (:math:`r < 100{,}0\text{ mm}`).
* ``TCP_SPEED`` e ``TCP_ACCEL``: monitora :math:`\|J(q)\dot{q}\| \le 250\text{ mm/s}` e :math:`\|\dot{v}_{\text{TCP}}\| \le 2500\text{ mm/s}^2`.
