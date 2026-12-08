Validação Numérica e Gráficos
=============================

Os gráficos abaixo são gerados automaticamente por ``scripts/generate_figures.py``
a partir da simulação integrada a :math:`100\text{ Hz}` (cinemática, trajetória
cartesiana quíntica, dinâmica de Euler–Lagrange, camada de segurança e
comunicação binária v2 via ``MockScaraLink``).

Envelope de Trabalho e Trajetória 3D
------------------------------------

.. figure:: ../../figures/fig1_workspace_trajectory_3d.png
   :width: 95%
   :align: center

   Envelope de trabalho do SCARA (:math:`R_{\max} = 364{,}5\text{ mm}`), zona proibida
   ``INSIDE_BASE`` (:math:`r < 100{,}0\text{ mm}`) e trajetória 3D de validação.

Cinemática, Velocidade do TCP e Rastreamento
--------------------------------------------

.. figure:: ../../figures/fig2_kinematics_tracking.png
   :width: 95%
   :align: center

   Evolução das juntas :math:`(q_1, q_2, z)`, velocidade linear do TCP em relação
   ao limite ``TCP_SPEED`` (:math:`250\text{ mm/s}`) e erro de rastreamento via protocolo v2.

Dinâmica Inversa (Euler–Lagrange)
---------------------------------

.. figure:: ../../figures/fig3_dynamics_torques.png
   :width: 95%
   :align: center

   Decomposição dos esforços generalizados :math:`(\tau_1, \tau_2, f_z)` em parcelas
   inercial, Coriolis/centrífuga e gravitacional.
