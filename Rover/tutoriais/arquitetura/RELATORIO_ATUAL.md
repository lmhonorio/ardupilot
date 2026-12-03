# Relatório dos scripts Python e da arquitetura atual

Data: **16/11/2026**. Escopo: código próprio do projeto em `Rover/` neste PC,
com ênfase em `python/`, `companion/` e `mid360/`. Não é uma auditoria de todos
os programas Python do sistema operacional, de outros projetos ou de bibliotecas
baixadas. O [inventário por arquivo](INVENTARIO_PYTHON.md) complementa este relatório.

A análise usa os pontos de entrada, configurações, funções e serviços encontrados
no código. Descrever uma função implementada não significa que ela esteja em
execução nem que tenha sido validada no veículo real.

## Distribuição atual

| Local | Componente | Situação verificada nesta sessão |
| --- | --- | --- |
| PC `192.168.0.161` | Mosquitto `rover-mqtt` | Ativo; testes locais e pela Raspberry aprovados |
| PC | Dashboard: client, hikvision, rtmp | Containers já ativos, preservados |
| PC | MQTT antigo `argo-dashboard-mqtt-1` | Parado; conflitaria na porta 1883 |
| PC | Gerenciamento de missão/docking | Código Python local; não iniciado nesta sessão |
| PC | RViz, Gazebo/SITL | Encerrados anteriormente; não reiniciados nesta instalação |
| Raspberry `192.168.0.155` | Imagem `rover-companion:jazzy` | Instalada; contém FAST-LIO e aplicação companion |
| Raspberry | Container `rover-companion` | Parado na consulta Docker |
| Raspberry | Driver MID360, adaptador e FAST-LIO do teste independente | Containers encerrados/removidos na parada solicitada; imagem e configurações mantidas |
| Raspberry/LiDAR | Enlace físico testado | MID360 `192.168.1.161`, Pi Ethernet `192.168.1.50/24` |

Os IPs são os observados nesta sessão. A instalação de rede persistente foi
preparada separadamente; não houve teste de persistência após reboot nesta etapa.
A presença do código no PC não obriga sua execução nele: a imagem companion
inclui cópia da aplicação para executar na Raspberry.

## Arquitetura: três configurações de uso

### 1. Simulação inteiramente local

```mermaid
flowchart LR
  G[Gazebo: física e sensores] -->|LiDAR, IMU, câmera / ROS 2| P[Percepção Python e FAST-LIO]
  G <-->|plugin de simulação| A[ArduPilot SITL e Lua]
  P --> M[Mission Manager / docking]
  M <-->|MAVLink por UDP| V[MAVProxy]
  V <--> A
  V <--> Q[QGroundControl]
  P --> R[RViz no PC]
```

`ros2/service.sh` seleciona os processos: `gazebo`, `sitl`, `mavros`,
`fastlio`, `glim`, `mapa`, `mapa2d`, `camera`, `lidar`, `mission-manager`,
`mission-start` e operações independentes de docking. O serviço MAVROS existe
como opção, mas o controlador de missão/docking usa MAVProxy como transporte.

Os serviços ROS 2 atuais utilizam o ambiente Jazzy/Python do projeto; comandos
antigos ROS 1/Python 3.8 não descrevem necessariamente os pontos de entrada atuais.
O controle de motores e a alocação Lua ficam no ArduPilot, não no RViz nem no MQTT.

### 2. Simulação no PC, gerenciamento na Raspberry

```mermaid
flowchart LR
  PC[PC: Gazebo, SITL, MAVProxy] -->|sensores ROS 2 / DDS| PI[Raspberry: container rover-companion]
  PC <-->|telemetria MAVLink UDP 14600| PI
  C[PC: pedido de missão / status] <-->|serviços e tópicos ROS 2| PI
  PI -->|mapa e odometria ROS 2| R[RViz no PC]
```

`companion/stack.py` supervisiona MAVProxy, entrada/adaptação de sensores,
FAST-LIO, mapa 3D, desvio opcional e gerenciador. Espera nuvem e odometria recentes
antes de iniciar o gerenciador. Se um filho falhar, encerra os demais de forma
coordenada. O perfil `simulation.yaml` seleciona entrada MAVLink UDP, QR opcional
(desligado no perfil examinado), desvio desligado e recarga simulada.

`mission_remote.py` copia o arquivo de missão para o destino remoto e chama o
serviço. O caminho fornecido ao gerenciador precisa existir no computador/container
onde ele roda. A aceitação do pedido é assíncrona: o resultado operacional aparece
em `/mission_manager/status` e `events.jsonl`.

### 3. Teste independente do MID360 real

```mermaid
flowchart LR
  L[MID360 físico] -->|Ethernet: pontos e IMU| D[Pi: rover-mid360]
  D --> T[Pi: adaptador de timestamps C++]
  T --> F[Pi: FAST-LIO C++]
  D -->|IMU| F
  F -->|resultados serializados via SSH| B[PC: receber_resultados.py]
  B --> N[ROS 2 local: nuvem, odometria, TF, trajetória]
  B --> MAP[mapa_pc.py: acumulação visual limitada]
  N --> R[RViz]
  MAP --> R
```

Os containers físicos são `rover-mid360`, `rover-mid360-adapter` e
`rover-mid360-fastlio`, com a mesma imagem de base. São distintos do container
integrado `rover-companion`. O teste usa domínio ROS 21 local na Pi; a ponte
republica no domínio 23 local do PC. A comunicação entre máquinas nesse teste
é SSH, não descoberta DDS pela LAN nem MQTT.

Tópicos do PC: `/lio_pi/cloud_registered`, `/lio_pi/odometry`, `/lio_pi/path`
e `/lio_pi/map_pc`; referencial `camera_init`. O PC acumula uma representação
visual da nuvem registrada; não reexecuta a estimação FAST-LIO nesse modo.
Fechar RViz encerra a visualização, mas o FAST-LIO na Raspberry pode continuar.
A parada completa é feita pelo script específico do teste.

O teste físico não manda comandos ao autopiloto, não habilita missões e não
substitui automaticamente os tópicos da solução integrada.

## Funções dos scripts Python

Os caminhos abaixo são relativos a `Rover/`. Bibliotecas auxiliares são importadas
pelos executáveis principais; não devem ser iniciadas como serviços separados.

### Gerenciamento de missão e recarga — `python/mission_manager/`

| Arquivos | Responsabilidade |
| --- | --- |
| `manager.py` | Mantém telemetria, coordena solicitações, missão, docking, saída, cancelamento e recuperação; publica estado e eventos |
| `start_mission.py` | Cliente que entrega um arquivo ao serviço do gerenciador; não controla motores diretamente |
| `policy.py` | Máquina de estados operacional e avaliação de bateria; separa política do transporte |
| `files.py`, `mission.py` | Importam missões, verificam leitura de volta e vinculam a solicitação à missão exata por identificação/hash |
| `perception.py` | Combina observação LiDAR com QR opcional e calibração |
| `geometry.py`, `geometry_worker.py` | Coordenadas da estação, envelope do veículo, ajuste de geometria e verificação de área ocupada; worker não envia comandos |
| `motion.py` | Operações de aproximação, alinhamento, entrada e saída; comandos de velocidade/yaw em GUIDED, verificação de telemetria e obstáculos |
| `charging.py` | Simula recarga ajustando o estimador de bateria do SITL; não implementa um carregador físico |
| `clock_sync.py` | Relaciona tempos de boot MAVLink com relógio ROS usando TIMESYNC |

Estados: ESPERA, PREPARAR_MISSAO, MISSAO, DOCKING_SOLICITADO, ALINHAMENTO,
APROXIMACAO, ESTACIONADO, RECARGA, RECARGA_CONCLUIDA, SAIDA e FALHA.
O estacionamento é confirmado com geometria final, parada e desarmamento.
A saída integrada atual recua **3 m desde a posição estacionada**, sem giro
obrigatório de 180/360 graus antes de começar a missão. Não confundir com os
scripts de saída visual independentes, que preservam outras opções/estratégias.

Interfaces encontradas: `/mission_manager/start_file` (StartMission),
`start`, `dock`, `bind`, `reconcile`, `cancel` (Trigger) e tópico
`/mission_manager/status` (String JSON). Em FALHA, é necessário corrigir a causa
antes de reconciliar; uma resposta de serviço aceita não garante conclusão.

### Docking visual independente — `python/docking/`

| Arquivos | Responsabilidade |
| --- | --- |
| `aguardar_docking.py` | Observa modo/proximidade e coordena disparo da tentativa; não equivale ao gerenciador integrado |
| `entrar_container.py` | Entrada visual: QR, alinhamento, aproximação, frenagem e desarmamento |
| `sair_container.py`, `controle_saida.py` | Saída em ré e lógica de alinhamento/giro da rotina visual independente |
| `volta_e_docking.py` | Ensaio que executa volta em AUTO e transfere para docking em GUIDED |
| `observar_qr.py` | Diagnóstico visual somente leitura |
| `busca_qr.py` | Recuperação do QR com orientação e aproximação limitada |
| `relative_pose.py` | Pose relativa ao marcador, considerando câmera e pan/tilt |
| `pose_tracker.py` | Consistência temporal das estimativas de pose |
| `qr_refinement.py` | Refinamento subpixel do marcador |
| `visual_alignment.py` | Controle geométrico de alinhamento, separação de giro/translação e decisão de frenagem |

Esses programas podem atuar em GUIDED via MAVProxy. Não rode um controlador
independente ao mesmo tempo que o Mission Manager; os lançadores incluem locks
para evitar comandos concorrentes.

### Docking LiDAR independente — `python/docking_lidar/`

`entrar_lidar.py` e `sair_lidar.py` são pontos de entrada. `sensores.py` recebe
MID360/odometria, `geometria.py` ajusta superfícies 3D do container, `referencia.py`
fornece estimativa inicial e referência de recuo, `movimentos.py` executa manobras
e verificações, `alinhamento.py` contém controle geométrico preservado para esse
fluxo. `analisar_nuvem.py` apenas diagnostica o ajuste, sem atuar.

### SLAM e mapas — `python/slam/`

| Arquivos | Responsabilidade |
| --- | --- |
| `fast_lio/run_fast_lio.py` | Prepara e inicia FAST-LIO, adapta dados conforme perfil, publica resultados e pode encaminhar pose ao Lua via MAVProxy |
| `glim/run_glim.py` | Prepara GLIM CPU/ROS 2 como alternativa; não envia comandos MAVLink |
| `slam_mid360_3d.py` | Mapa voxel 3D e nuvem local recente compensada pelo movimento para docking |
| `slam_mid360_2d.py` | Projeção/slice do LiDAR e TF contínua do FAST-LIO para slam_toolbox |
| `map_io.py` | Exportação de OccupancyGrid para PGM/YAML |
| `install_backend.py`, `*/install_*.py` | Entradas de instalação; não são estimadores nem serviços de navegação |

FAST-LIO e GLIM executam seus núcleos em código nativo/C++; os scripts Python
fazem preparação, transporte e supervisão. Não se deve chamar a acumulação
visual de nuvens de fechamento de laços. Este relatório não afirma que um backend
de fechamento de laços esteja ativo no teste físico atual.

### Desvio de obstáculos — `python/obstacle_avoidance/`

`projection.py` calcula distâncias setoriais preservando desconhecidos;
`processor.py` publica LaserScan de 72 setores; `mavlink_bridge.py` encaminha
medidas recentes por uma saída dedicada do MAVProxy. `manager.py` supervisiona
os dois processos. O planejamento/desvio depende também dos parâmetros do
ArduPilot e de dados recentes. Instalar esses arquivos não habilita o desvio.

### Missões e ajuste — `python/missions/`

`geometry.py` gera círculo e quadrado circunscrito parametrizados; `run.py`
executa ensaios, coleta resultados e aplica propostas limitadas de ajuste.
`analysis.py` calcula erros de seguimento e critérios de melhoria;
`mavproxy_link.py` implementa transações MAVLink por UDP/MAVProxy;
`report.py` e `plot_report.py` produzem relatórios/gráficos. Não confundir esse
programa experimental de tuning com o gerenciador de operação contínua.

### Sensores e utilitários comuns

- `camera/read_ros_camera.py`: recebe imagens ROS 2, apresenta visualização e diagnóstico.
- `lidar/read_ros_lidar.py`: recebe/mostra nuvem ROS; `view_lidar.py`: abre nuvem previamente salva.
- `common/ros2_runtime.py`: camada ROS 2 para os controladores síncronos MAVLink, relógio, QoS e feedback.
- `common/ros_cloud.py`, `cloud3d.py`: leitura de nuvem, projeções, transformações e voxels.
- `common/docking_stations.py`: cadastro das estações/eixos de entrada, seleção e conversões geográficas.
- `common/docking_camera.py`, `qr_detector.py`: entrada calibrada de câmera e detecção/decodificação QR.
- `common/hardware.py`: calibração explícita do hardware, separada dos padrões do simulador.

### Preparação de simulação — `python/simulation/`

`prepare_ros_argo_lua.py` prepara instância isolada SITL e parâmetros/Lua;
`read_sensors.py` lê sensores do cenário Classic sem ROS;
`generate_qr.py` gera textura do marcador. No subdiretório `ros2/`,
`prepare_assets.py` converte assets para Harmonic, `prepare_sitl.py` isola EEPROM
/logs, `clock_bridge.py` publica tempo simulado, `patch_fast_lio.py` aplica ajuste
de transporte ao port ROS 2 e `validate_stack.py` executa validação integrada.
Os arquivos `ros2/launch/*.py` descrevem inicialização, não controle de trajetória.

### Supervisão remota — `companion/`

`stack.py` é o supervisor descrito acima. `check_local.py` detecta controladores
locais concorrentes, `health.py` faz healthcheck, `mavlink_relay.py` retransmite
saída MAVProxy para outro host, `network_probe.py` verifica entrega/idade de
mensagens e `mission_remote.py` envia o arquivo e solicita execução remota.

### Ensaio físico separado — `mid360/`

| Arquivos | Responsabilidade |
| --- | --- |
| `descobrir.py` | Observa ARP/UDP Livox e faz consulta ARP opcional |
| `rede.py` | Endereço Ethernet temporário com detecção de conflito |
| `configurar_eth0.py` | Configuração persistente Netplan da Ethernet com IP do sensor por parâmetro |
| `testar.py` | Mede recepção, timestamps, layout e validade de pontos/IMU |
| `enviar.py`, `receber.py` | Ponte SSH da aquisição para visualização; pode descartar quadros antigos e não deve alimentar o estimador |
| `fast_lio_local/enviar_teste.py`, `receber_teste.py` | Transporte específico dos dados completos para o ensaio com estimador no PC |
| `fast_lio_local/executar.py` | Supervisiona o ensaio com FAST-LIO local |
| `fast_lio_raspberry/enviar_resultados.py` | Envia somente resultados da estimação na Pi |
| `fast_lio_raspberry/receber_resultados.py` | Republica resultados e TF no PC |
| `fast_lio_raspberry/mapa_pc.py` | Acumula mapa visual com limite de pontos e voxelização |
| `fast_lio_raspberry/visualizar.py` | Supervisiona ponte e RViz; fechar visualização não encerra a estimação na Pi |
| `*/verificar.py` | Confere cadência, continuidade temporal e valores das entradas/saídas |

### Testes e documentação

`python/tests/`, `python/missions/tests/` e `mid360/test_configurar_eth0.py`
contêm testes unitários, smoke tests e ensaios de integração. Alguns testes de
validação comandam SITL: não são todos observadores passivos. Não foram executados
novamente para este relatório. `tutoriais/gerar_cheat_sheet.py` gera o PDF de comandos.
O novo `mqtt/testar.py` é um cliente de teste MQTT 3.1.1 sem dependências externas.

## MQTT na arquitetura

Atualização em 17/11/2026: acesso anônimo habilitado; o broker não exige mais
usuário/senha. Os resultados de autenticação relatados ao final são históricos
da configuração original de 16/11.

O broker novo é infraestrutura independente: cliente → broker → assinantes.
Ele não inicia ROS, não recebe automaticamente telemetria e não traduz tópicos
em comandos de missão. O código examinado em `python/` e `companion/` não tem
integração MQTT implementada. ROS 2/DDS continua sendo o transporte de sensores,
mapas e serviços; MAVLink/MAVProxy continua sendo o transporte de controle do veículo.

Para integrar posteriormente, será necessário um adaptador explícito com formato
versionado de mensagens, correlação pedido/resultado e tratamento de reconexão.
Não se deve tratar mensagem MQTT recebida como missão concluída.

## Limites do perfil real

O perfil `companion/config/real.yaml` ainda declara `hardware_configured: false`.
`stack.py` recusa a operação nesse estado. Ele prevê conexão serial do autopiloto,
driver Livox real, calibrações e envelope próprios e desabilita recarga simulada.
O teste independente do sensor não remove esse bloqueio nem comprova a operação
integrada no rover real. Simulação de carga no SITL não aciona um carregador físico.

## Evidências desta etapa

O broker foi validado com autenticação, rejeição de anônimo/senha incorreta e
publicação/assinatura a partir do PC e da Raspberry. Uma mensagem retida sobreviveu
a reinício do container. Configuração Docker prevê reinício com o host, mas não
houve reboot do PC para testar isso. Consulte [MQTT](../mqtt/README.md).

O restante deste documento resulta de inspeção do código/configuração e consulta
Docker. Não foram iniciadas missões, docking, simulador ou FAST-LIO para escrevê-lo.
Resultados históricos dos ensaios LiDAR permanecem nos tutoriais respectivos.
