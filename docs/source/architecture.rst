Arquitetura e Especificidades do Robô SCARA
===========================================

O manipulador modelado possui arquitetura **RRP** (duas juntas rotativas coplanares
:math:`q_1, q_2` e uma junta prismática vertical :math:`z`) controlada por firmware
em **ESP32** com malha de passo em :math:`100\\text{ Hz}` e telemetria a :math:`30\\text{ Hz}`.

Parâmetros Geométricos e de Segurança
-------------------------------------

.. list-table:: Constantes extraídas de ``Config.hpp`` e ``Protocol.hpp``
   :header-rows: 1
   :widths: 35 25 40

   * - Parâmetro
     - Valor
     - Observação
   * - Elo 1 (:math:`L_1`) / Elo 2 (:math:`L_2`)
     - ``228.0 mm`` / ``136.5 mm``
     - Alcance cinemático: :math:`91{,}5\\text{ mm}` a :math:`364{,}5\\text{ mm}`
   * - Raio mínimo seguro (:math:`r_{\\min}`)
     - ``100.0 mm``
     - Proteção contra colisão com a coluna central (``INSIDE_BASE``)
   * - Velocidade / Aceleração máxima TCP
     - ``250.0 mm/s`` / ``2500.0 mm/s²``
     - Monitoramento via Jacobiano (``TCP_SPEED`` / ``TCP_ACCEL``)
   * - Comunicação Serial
     - ``921600 baud`` (v2)
     - Frames ``0xA5 0x5A`` + ``CRC-16/CCITT-FALSE`` + Watchdog ``500 ms``
