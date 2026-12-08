Validação Numérica, Gráficos e Vídeo 3D
=======================================

Demonstração em Vídeo (Animação 3D em Dear PyGui)
-------------------------------------------------

Execução da aplicação dedicada em **Dear PyGui** mostrando a cinemática direta/inversa,
o planejamento de trajetória 3D a :math:`100\text{ Hz}`, o envelope de trabalho, a zona
proibida ``INSIDE_BASE`` (:math:`r < 100{,}0\text{ mm}`) e os gráficos em tempo real:

.. raw:: html

   <video width="100%" controls controlsList="nodownload" disablePictureInPicture oncontextmenu="return false;" poster="scara_preview.png" style="border-radius: 6px; border: 1px solid #ddd; margin-bottom: 16px;">
     <source src="scara_demo.mp4" type="video/mp4">
     Seu navegador não suporta a reprodução de vídeo HTML5.
   </video>

Gráficos de Validação (300 DPI)
-------------------------------

Os gráficos abaixo são gerados automaticamente por ``scripts/generate_figures.py``
a partir da simulação integrada a :math:`100\text{ Hz}` (cinemática, trajetória
cartesiana quíntica, dinâmica de Euler–Lagrange, camada de segurança e
comunicação binária v2 via ``MockScaraLink``).

Envelope de Trabalho e Trajetória 3D
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. figure:: ../../figures/fig1_workspace_trajectory_3d.png
   :width: 95%
   :align: center

   Envelope de trabalho do SCARA (:math:`R_{\max} = 364{,}5\text{ mm}`), zona proibida
   ``INSIDE_BASE`` (:math:`r < 100{,}0\text{ mm}`) e trajetória 3D de validação.

Cinemática, Velocidade do TCP e Rastreamento
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. figure:: ../../figures/fig2_kinematics_tracking.png
   :width: 95%
   :align: center

   Evolução das juntas :math:`(q_1, q_2, z)`, velocidade linear do TCP em relação
   ao limite ``TCP_SPEED`` (:math:`250\text{ mm/s}`) e erro de rastreamento via protocolo v2.

Dinâmica Inversa (Euler–Lagrange)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. figure:: ../../figures/fig3_dynamics_torques.png
   :width: 95%
   :align: center

   Decomposição dos esforços generalizados :math:`(\tau_1, \tau_2, f_z)` em parcelas
   inercial, Coriolis/centrífuga e gravitacional.
