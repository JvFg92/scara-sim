Modelagem Cinemática e Dinâmica do SCARA
========================================

Cinemática Direta e Inversa
---------------------------

No referencial matemático do firmware (:math:`q_1` absoluto em radianos a partir de
:math:`+X`, :math:`q_2` relativo ao elo 1 em radianos e :math:`z` em milímetros),
a posição do TCP é dada por:

.. math::

   x = L_1 \cos q_1 + L_2 \cos(q_1 + q_2), \qquad
   y = L_1 \sin q_1 + L_2 \sin(q_1 + q_2), \qquad
   z = z_{\text{mm}}

Para uma meta :math:`(x, y, z)` dentro da coroa circular
:math:`|L_1 - L_2| \le \sqrt{x^2 + y^2} \le L_1 + L_2`, a cinemática inversa analítica
possui dois ramos (:math:`\sigma = +1` para *elbow-down* e :math:`\sigma = -1` para *elbow-up*):

.. math::

   c_2 = \frac{x^2 + y^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad
   q_2 = \operatorname{atan2}\!\left(\sigma\sqrt{1 - c_2^2},\; c_2\right)

.. math::

   q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(L_2 \sin q_2,\; L_1 + L_2 \cos q_2)

Jacobiano Geométrico e Singularidades
-------------------------------------

Diferenciando a cinemática direta, obtém-se o Jacobiano geométrico:

.. math::

   J(\mathbf{q}) =
   \begin{bmatrix}
      -L_1 \sin q_1 - L_2 \sin(q_1 + q_2) & -L_2 \sin(q_1 + q_2) & 0 \\
       L_1 \cos q_1 + L_2 \cos(q_1 + q_2) &  L_2 \cos(q_1 + q_2) & 0 \\
      0 & 0 & 1
   \end{bmatrix}

O índice de manipulabilidade :math:`w(\mathbf{q}) = |\det J(\mathbf{q})| = L_1 L_2 |\sin q_2|`
anula-se em :math:`q_2 = 0` (extensão máxima) e :math:`q_2 = \pm\pi` (dobramento total).

Equação Dinâmica (Euler–Lagrange)
---------------------------------

Em unidades do Sistema Internacional (:math:`l_1, l_2, z` em metros), a equação
dinâmica do manipulador SCARA RRP é:

.. math::

   \boldsymbol{\tau} = M(\mathbf{q})\ddot{\mathbf{q}}
   + C(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}}
   + \mathbf{g}(\mathbf{q}) + B\dot{\mathbf{q}}

Definindo as constantes inerciais agrupadas:

.. math::

   \alpha = I_1 + I_2 + m_1 l_{c1}^2 + (m_2 + m_3)l_1^2 + m_2 l_{c2}^2 + m_3 l_2^2, \quad
   \beta = (m_2 l_{c2} + m_3 l_2) l_1, \quad
   \delta = I_2 + m_2 l_{c2}^2 + m_3 l_2^2

e :math:`h(q_2) = -\beta\sin q_2`, têm-se as matrizes:

.. math::

   M(\mathbf{q}) =
   \begin{bmatrix}
      \alpha + 2\beta\cos q_2 & \delta + \beta\cos q_2 & 0 \\
      \delta + \beta\cos q_2  & \delta                 & 0 \\
      0                       & 0                      & m_3
   \end{bmatrix},
   \quad
   C(\mathbf{q}, \dot{\mathbf{q}}) =
   \begin{bmatrix}
      h\,\dot{q}_2   & h(\dot{q}_1 + \dot{q}_2) & 0 \\
      -h\,\dot{q}_1  & 0                        & 0 \\
      0              & 0                        & 0
   \end{bmatrix},
   \quad
   \mathbf{g}(\mathbf{q}) =
   \begin{bmatrix}
      0 \\ 0 \\ m_3 g
   \end{bmatrix}
