# Lua da Rover-1 · da missão à corrente de cada roda

O Lua roda na **CubeOrange+**. Durante o docking, a **Raspberry** usa o mapa e a odometria FAST-LIO para decidir quanto o rover deve avançar e girar. A **Cube** executa os controladores do ArduRover, e o Lua converte suas saídas em comandos para os quatro controladores de motor DJI C620. Em MANUAL, o Lua recebe o comando diretamente do rádio. Essa divisão permite investigar separadamente um erro de localização, um comando de direção incorreto e uma roda que deixou de responder.

Esta análise de 16/12/2026 descreve o perfil `r2612-manual-can` na árvore de trabalho, incluindo a alteração de tração parcial sobre o commit `471a435c08`. Os valores da Cube citados abaixo vêm da leitura de **14/12/2026**. [Perfil CAN](../../companion/cube/can/) · [Parâmetros lidos da Cube](../../Parameters/2026-12-14/CAN-bancada/Rover-1_CAN_MANUAL.param)

## 1. Caminho do comando e das medições

```mermaid
flowchart LR
    L["MID360 e IMU"] --> F["FAST-LIO na Raspberry"]
    F --> D["Executor de docking na Raspberry"]
    F --> V["Ponte ExternalNav"]
    V --> E["EKF3 na Cube"]
    S["fastlio-source.lua"] -->|seleciona as fontes| E
    D -->|comando GUIDED| A["ArduRover na Cube"]
    E --> A
    A -->|avanço e giro| M["mixer.lua"]
    R["Rádio em MANUAL"] --> M
    M -->|referência esquerda e direita| C["can_speed.lua e can_esc.lua"]
    C -->|corrente pelo CAN2| W["C620 e motores"]
    W -->|rotação, corrente e temperatura| C
    C --> T["Log da Cube e telemetria MAVLink"]
```

### Exemplo de alocação

`wheelTargets(t, s)` calcula **esquerda = t + s** e **direita = t − s**, em que `t` é o avanço e `s` é o giro, já na convenção do mixer. Se o valor absoluto de um dos lados ultrapassar 1, o mixer divide os dois pelo maior valor absoluto. Isso preserva a proporção da curva. Por exemplo, `t=0,40` e `s=0,10` dão `0,50` à esquerda e `0,30` à direita. Com `ESC_MODE=0` e `ESC_RPM=400`, equivalem a referências de **200 e 120 rpm de roda**, antes dos filtros e limitadores. Comando e rotação medida podem diferir durante a aceleração ou sob carga. [Mistura dos comandos](../../companion/cube/can/modules/mixer.lua) · [Controle das rodas](../../companion/cube/can/modules/can_speed.lua)

### Associação entre ID e roda

O driver usa `SERVOx_FUNCTION` para identificar os IDs que devem ter motor (função 70, 73 ou 74). A divisão entre lados no CAN vem de **`ESC_LMASK`**. O bit de menor peso representa o ID 1. Com a máscara **6** e `ESC_REV=0`, a leitura de bancada corresponde à tabela abaixo. O lado indica a alocação lógica. A posição dianteira ou traseira e o sentido físico dependem da montagem. [Função `refresh_maps`](../../companion/cube/can/modules/can_esc.lua)

| ID do C620 | Quadro de retorno | Função SERVO lida | Lado no CAN | Feedback em 14/12 |
| --- | --- | --- | --- | --- |
| 1 | `0x201` | 73 | Direito | Recebido |
| 2 | `0x202` | 74 | Esquerdo | Recebido |
| 3 | `0x203` | 74 | Esquerdo | Ausente |
| 4 | `0x204` | 73 | Direito | Recebido |

Para esses quatro IDs, a Cube envia **um quadro `0x200` com quatro campos de corrente**. A leitura de bancada indica CAN2 a 1 Mbit/s, driver 2, protocolo 10 (Scripting). O perfil suprime os pulsos de MAIN 1 a 4 enquanto o driver roda. Nesse pacote, desligar `ESC_CAN` desativa a propulsão. O retorno ao PWM requer o perfil correspondente. [Driver CAN](../../companion/cube/can/modules/can_esc.lua) · [Procedimento e cópias de bancada](../../Parameters/2026-12-14/CAN-bancada/RESULTADO.txt)

## 2. Quem comanda em cada modo

| Modo em operação normal (`SCR_USER1=0`) | Comportamento do Lua |
| --- | --- |
| **MANUAL (0)** | Lê diretamente RC3 para avanço e RC1 para giro. Usa os trims e as zonas mortas desses canais. `RC3_REVERSED` participa do sinal do avanço. No CAN, o comando manual segue imediatamente para o mixer. |
| **AUTO (10)** | Lê avanço e giro do ArduRover. `ESC_STRIM` permite acrescentar correção de direção proporcional ao avanço. Nos últimos 0,5 m de um waypoint que pede alinhamento, o fator aplicado ao avanço cai linearmente de 1 para 0,25. Se o mixer observar a missão no estado *finalizada* ainda em AUTO, envia referência zero e solicita MANUAL. |
| **GUIDED (15)** | Lê avanço e giro do ArduRover a cada 20 ms nominais. Cada lado sobe até 1 unidade normalizada/s e desce até 2/s. Uma inversão passa primeiro pelo zero. Neutro simultâneo, valor inválido ou parada de emergência zeram a referência de imediato. O executor na Raspberry solicita os movimentos de entrada e saída do dock e a parada em HOLD. |
| **STEERING (3)** | Quando há um alvo de rumo criado pelo Lua, controla o giro no lugar. Quando o operador seleciona STEERING sem esse alvo, usa as saídas do ArduRover. |
| **HOLD (4)** | Envia avanço e giro zero em operação normal. Ensaios de sintonia selecionados explicitamente também usam HOLD e podem acionar os motores. |
| **ACRO (1), SIMPLE (7), CIRCLE (9) e RTL (11)** | Encaminha a saída dos controladores do ArduRover ao mixer. Em CIRCLE há também uma rotina de sintonia que pode assumir a direção. Os modos sem tratamento explícito recebem referência zero. |

**Quando um waypoint pode provocar giro.** Neste perfil, o campo de altitude de um waypoint comum também codifica rumo em graus. O valor `−1` significa passagem livre. Ao detectar avanço real de índice em AUTO, o Lua pode solicitar STEERING e apontar para o rumo do waypoint anterior. O alinhamento é aceito após três amostras, a intervalos nominais de 200 ms, com erro de rumo até 2° e velocidade de giro até 2°/s. Na manobra comum, o sucesso solicita HOLD. Se esgotar cerca de 15 s, a rotina solicita AUTO. A lógica ignora HOME, retrocessos de índice e a transição para os comandos de docking `NAV_GUIDED_ENABLE` (92) e `NAV_SCRIPT_TIME` (42702, parâmetros 42 e 0). O alinhamento de waypoint e o seguimento do eixo P2–destino são controladores distintos. [Alinhamento na Cube](../../companion/cube/can/modules/yaw_align.lua) · [Executor do eixo na Raspberry](../../mid360/mapa_web/executar_xy.py)

## 3. Funções e módulos do perfil CAN

| Arquivo e funções de referência | Responsabilidade |
| --- | --- |
| [rover.lua](../../companion/cube/can/rover.lua) · `load_next`, `start_tasks`, `update` | Verifica conflitos com alocadores antigos, carrega um módulo por chamada para limitar o uso de memória e agenda as tarefas. Executa o mixer antes do driver quando ambos vencem no mesmo ciclo. O resumo de boot enumera 13 módulos no conjunto completo. |
| [rover_common.lua](../../companion/cube/can/modules/rover_common.lua) | Compartilha modos, seletores de sintonia, relógio, limites e referência ao driver. É carregado antes da lista dos 13 módulos. |
| [mixer.lua](../../companion/cube/can/modules/mixer.lua) · `MX.step`, `MX.apply`, `guidedMode` | Escolhe a entrada segundo modo e armamento, calcula referências por lado e aplica a rampa de GUIDED. |
| [can_state.lua](../../companion/cube/can/modules/can_state.lua) · `healthy`, `all_healthy`, `reset_wheel_control`, `send_group` | Mantém parâmetros, medidas, estado dos controladores e tempos de validade. Codifica os valores de corrente no quadro CAN. |
| [can_esc.lua](../../companion/cube/can/modules/can_esc.lua) · `drain`, `accept_frame`, `prearm`, `D.step`, `safe_stop` | Abre o barramento, filtra quadros, usa o retorno válido mais recente de cada ID no ciclo, acompanha falhas e informa a autorização auxiliar de armamento. Em falha interna do driver ativo, repete o envio de corrente zero e mantém a supressão de PWM. |
| [can_speed.lua](../../companion/cube/can/modules/can_speed.lua) · `update_command`, `run_control`, `wheel_pi`, `traction` | Converte a rotação medida no rotor para rpm da roda usando `ESC_GEAR`. Calcula e limita a corrente de cada roda. Possui pré-filtro, limitação da integral em saturação, reforço de partida e controle de tração entre rodas do mesmo lado. |
| [can_report.lua](../../companion/cube/can/modules/can_report.lua) · `write_log`, `send_gcs`, `report_rx` | Registra amostras por motor no log `DJIC`, alimenta a telemetria de ESCs e informa contadores de recepção para diagnóstico. |
| [yaw_align.lua](../../companion/cube/can/modules/yaw_align.lua), [pid.lua](../../companion/cube/can/modules/pid.lua) e [functions.lua](../../companion/cube/can/modules/functions.lua) | Detectam a passagem de waypoint, calculam o menor erro angular e o comando de giro. O PID genérico tem limites de saída e integral. A malha de rpm das rodas tem implementação própria em `can_speed.lua`. |
| [gain_banks.lua](../../companion/cube/can/modules/gain_banks.lua) · `GB.sync` | Com o rover desarmado, sincroniza os bancos `CANT_C_*` e `CANT_P_*` com os ganhos de direção, velocidade e `CRUISE_THROTTLE` do perfil selecionado. |
| [autotune.lua](../../companion/cube/can/modules/autotune.lua), [yaw_tune.lua](../../companion/cube/can/modules/yaw_tune.lua) e [circle-tune.lua](../../companion/cube/can/modules/circle-tune.lua) | Implementam identificação por excitação alternada e ensaios de sintonia de rumo ou de direção em círculo. |
| [quicktune_params.lua](../../companion/cube/can/modules/quicktune_params.lua), [quicktune.lua](../../companion/cube/can/modules/quicktune.lua) e [can_wheeltune.lua](../../companion/cube/can/modules/can_wheeltune.lua) | Registram os parâmetros `RTUN_*`, ajustam as malhas do ArduRover e identificam ganhos individuais dos motores, respectivamente. O lançador carrega os dois módulos de ensaio sob demanda, com a Cube desarmada. |

**Seleção de ensaios.** `SCR_USER1=0` seleciona operação normal. Os valores 1, 2 e 3 selecionam QuickTune, sintonia de rumo em HOLD e sintonia em CIRCLE, respectivamente. O valor 4 seleciona sintonia de rodas no solo e o 5 seleciona rodas suspensas, uma de cada vez. O QuickTune também pode ser solicitado pela função auxiliar configurada em `RTUN_RC_FUNC`, se habilitado. Os ensaios podem alterar ganhos persistentes. [Seleção e carregamento das rotinas](../../companion/cube/can/rover.lua)

## 4. Parâmetros que explicam a resposta das rodas

| Parâmetro | Valor lido em 14/12 | Efeito |
| --- | --- | --- |
| `SCR_USER5` / `SCR_USER1` | 2 / 0 | Perfil Rover e operação normal. |
| `ESC_CAN` / `ESC_MODE` | 1 / 0 | CAN selecionado, com controle de velocidade por roda. No modo 1, o comando normalizado é proporcional à corrente até o limite configurado. |
| `ESC_RPM` / `ESC_GEAR` / `ESC_CUR` | 400 rpm / 19,2032 / 10 A | Rotação de referência de roda a comando pleno, relação rotor/roda e limite de corrente por motor. |
| `ESC_P` / `ESC_I` / `ESC_D` / `ESC_FF` | 0,03 / 0,30 / 0 / 0 | Ganhos compartilhados da malha de rpm. Ganhos individuais P, I ou FF de valor zero herdam o compartilhado correspondente. |
| `MIXER_FREQ` / `ESC_ACC` | 50 Hz / 0 | Frequência pedida pelo mixer em AUTO e outros modos reguláveis. O valor zero de `ESC_ACC` desliga a rampa adicional em rpm/s. A rampa de GUIDED continua no mixer. O ciclo nominal do driver CAN é de 5 ms (200 Hz). |
| `RC1_DZ` / `RC3_DZ` / `THRO_INV` | 30 µs / 30 µs / 1 | Zonas mortas de giro e avanço em MANUAL. `THRO_INV` ajusta o sinal do avanço vindo do ArduRover. |
| `ESC_OPT` / `ESC_GCS_HZ` | 9 / 4 Hz | A máscara 9 habilita o log `DJIC` (bit 0) e a tração parcial manual (bit 3). `ESC_GCS_HZ` solicita a frequência das amostras para a estação de solo. |

**O que acontece se o ESC 3 perder comunicação?** Com esses parâmetros, em MANUAL armado com rádio válido, cada motor configurado precisa ter enviado feedback há **menos de 100 ms** para poder receber corrente. Ao perder o ID 3, seu campo no quadro fica em zero. Os IDs 1, 2 e 4 podem continuar respondendo. Se o ID 3 voltar enquanto há comando, precisa ver avanço e direção no neutro para voltar a participar. Em AUTO, GUIDED e nas sintonias, o controle exige feedback recente de todos os motores esperados e de todos os ESCs já detectados. Com a chave de segurança bloqueada ou a parada de emergência ativa, o driver zera as correntes. Um comando do mixer sem renovação por mais de **500 ms** zera a referência dos lados. Referência zero ainda pode produzir corrente de frenagem enquanto a roda gira. [Validade e controle por roda](../../companion/cube/can/modules/can_speed.lua)

## 5. FAST-LIO, EKF3 e scripts auxiliares

A ponte Python na Raspberry alinha a pose ao referencial da Cube e envia `VISION_POSITION_ESTIMATE` e, quando disponível, `VISION_SPEED_ESTIMATE` por MAVLink. Na Cube, `fastlio-source.lua` avalia a saúde da odometria visual e seleciona o conjunto de fontes do EKF3. A autorização de docking é renovada pela função auxiliar 307 e vale por **3 s**, em GUIDED armado. [Ponte de odometria](../../mid360/mapa_web/fastlio_externalnav.py) · [Pedido da fonte de docking](../../mid360/mapa_web/externalnav_dock.py) · [Seletor na Cube](../../companion/cube/fastlio-source.lua)

| Conjunto do EKF3 | Quando o seletor o usa | Fonte horizontal e rumo no perfil lido |
| --- | --- | --- |
| 1 | Na partida ou enquanto a odometria externa ainda não está pronta, salvo retenção do conjunto 2 durante o docking. | Posição e velocidade XY por GPS, rumo por bússola. |
| 2 | Docking autorizado com FAST-LIO pronto, ou FAST-LIO pronto sem GPS estável. Durante um pedido de docking válido, mantém o conjunto 2 já selecionado. | Posição XY, velocidade XY e rumo por ExternalNav. |
| 3 | Fora do docking com FAST-LIO pronto e GPS primário com fix 3D estável. | Posição XY por GPS, velocidade XY por ExternalNav, rumo por bússola. |

O seletor usa uma janela de 2 s para disponibilizar o LiDAR e outra para confirmar o GPS. Tolera interrupções breves de até 700 ms na saúde da odometria. A cada 500 ms publica `LIO_SET` (1, 2 ou 3) e `LIO_DOCK` (1 quando há pedido válido, odometria pronta e conjunto 2 selecionado). Ler `LIO_SET=2` isoladamente não confirma que uma manobra começou. [Implementação do seletor](../../companion/cube/fastlio-source.lua) · [Configuração dos conjuntos](../../companion/cube/fastlio-source.param)

No cartão da Cube, `system-start.lua` registra parâmetros históricos `BATT_SOC*` e sinaliza a inicialização. A cópia de simulação registra `BATT_SOC_ALLOC` para o alocador PWM. Em Gazebo/SITL, `Rover/scripts/rover-controlallocation.lua` transforma comandos do ArduRover em pulsos calibrados por canal. O receptor `lidar_odometry.lua` desse diretório valida pacotes `DATA64` e publica `LIO_X/Y/Z/YAW` para observação. Para manutenção, há ainda uma cópia do alocador PWM da Cube anterior à migração CAN. [Script de partida lido do cartão](../../backups/cube_antes_can_20261214_170824/APM/scripts/system-start.lua) · [Perfil PWM de simulação](../../scripts/rover-controlallocation.lua) · [Receptor DATA64](../../scripts/lidar_odometry.lua) · [Alocador PWM anterior da Cube](../../companion/cube/rover-controlallocation.lua)

## 6. Como interpretar a telemetria

| Pergunta | Sinais que respondem |
| --- | --- |
| O comando chegou ao driver em modo velocidade? | `ESC_TGT_L` e `ESC_TGT_R` mostram as referências em rpm dos dois lados. Observe também modo, armamento e RC1/RC3 em MANUAL. |
| Uma roda recebeu esforço e respondeu? | Para a roda 1, compare `ESC1_ICMD` (corrente solicitada, A), `ESC1_I` (corrente medida, A) e `ESC1_RPM` (rpm da roda com sinal). Os mesmos sufixos existem para os demais IDs. A telemetria padrão `ESC_TELEMETRY_1_TO_4` informa o módulo da rotação do **rotor**. |
| O ESC está enviando dados agora? | Confira a evolução do contador por ID em `ESC_TELEMETRY_1_TO_4`. A mensagem de diagnóstico `ESC rx` também mostra quadros por ID em janelas de 5 s quando o rover está desarmado e falta um motor esperado desde a detecção inicial. Um último valor exibido no QGroundControl pode continuar na tela após a perda. |
| O que foi pedido e medido durante a manobra? | No log da Cube, filtre `DJIC` por `Id`. Compare `Tgt` com `Rpm` e `CurD` com `CurM`. Para a fonte de localização, acompanhe `LIO_SET` e `LIO_DOCK`. |

**Validação.** Em 16/12/2026, no PC com Lua 5.3, passaram os cinco cenários do perfil CAN (`docking`, `manual-speed`, `manual-current`, `no-bus` e `can-disabled`). Também passaram o teste de transições de missão do perfil anterior da Cube, os 27 testes do alocador PWM de simulação e o teste do receptor DATA64. Na bancada física de 14/12, a Cube permaneceu desarmada por 210 s após ativar `ESC_OPT=9`. Os 840 pacotes de telemetria confirmaram comunicação dos IDs 1, 2 e 4. O registro deixa pendente a confirmação do giro, do sentido de cada roda e da resposta sob carga com esse perfil. [Cenários CAN](../../tests/can_sim.lua) · [Comandos para repetir os testes no PC](CUBE_CAN.md) · [Relatório da bancada](../../Parameters/2026-12-14/CAN-bancada/RESULTADO.txt)
