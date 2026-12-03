# Rede do projeto: arquitetura e tutorial de migração

Data: 19/11/2026. **Proposta, não instalada.** Este documento não ativa VPN,
não muda endereços nem configurações dos serviços existentes. Os IPs 10.77.0.x
abaixo são exemplos reservados para o planejamento, não endereços acessíveis hoje.

## 1. Arquitetura proposta

```mermaid
flowchart TB
  subgraph VPN["Rede virtual do projeto — exemplo 10.77.0.0/24"]
    PC["PC — 10.77.0.1\nRViz, QGroundControl, comandos de missão\nConversor MJPEG → RTSP"]
    PI["Raspberry — 10.77.0.2\nDocker: FAST-LIO, percepção, docking\nGerenciador, MAVProxy e MAVROS"]
    PHONE["Samsung — 10.77.0.3\nServidor MJPEG :8080"]
    PC <-->|"ROS 2: status, serviços, odometria, nuvem reduzida"| PI
    PI -->|"MAVLink unicast"| PC
    PHONE -->|"MJPEG original para QGroundControl"| PC
    PHONE -->|"MJPEG para AprilTag"| PI
  end
  LIDAR["MID360 — 192.168.1.161"] <-->|"Ethernet direta; Pi eth0 192.168.1.50"| PI
  CUBE["Cube / ArduPilot real"] <-->|"USB por identificador estável"| PI
  WIFI["Wi-Fi / roteador\nConectividade física; IPs podem variar"] -.-> VPN
```

A VPN fornece endereços estáveis sobre uma rede física que já funciona. Não
transforma a Ethernet do LiDAR em uma rede virtual nem exige VPN no sensor.
A câmera não executa ROS: fornece HTTP pelo túnel. Um Discovery Server, proposto
na Raspberry, coordena descoberta DDS; os dados ROS circulam entre os participantes.
O servidor de descoberta não é um retransmissor de nuvens de pontos.

## 2. Dois perfis de execução

| Item | Simulação distribuída | Rover real |
| --- | --- | --- |
| Autopiloto | SITL no PC | Cube por USB na Pi |
| Ambiente | Gazebo no PC | Ambiente físico |
| LiDAR/IMU | Sensores simulados enviados à Pi | MID360 local na Pi |
| Câmera de docking | Tópico da câmera simulada | Samsung MJPEG/AprilTag |
| FAST-LIO e gerenciamento | Docker da Pi, perfil simulado | Docker da Pi, perfil físico |
| Relógio dos algoritmos ROS | `use_sim_time=true`, `/clock` do Gazebo | `use_sim_time=false` |
| Domínio ROS proposto | 0 | 20 |
| Descoberta proposta | Servidor próprio da simulação | Servidor próprio do real |
| MAVLink de entrada do gerenciamento | Porta dedicada à simulação | Porta dedicada ao real |

```mermaid
flowchart LR
  subgraph PC[PC — simulação]
    G[Gazebo] <-->|Conexão local| S[SITL]
    S <--> M[MAVProxy]
    Q[QGroundControl]
    M <--> Q
    R[RViz e comandos ROS]
  end
  subgraph PI[Raspberry — perfil de simulação]
    F[FAST-LIO e percepção]
    C[Gerenciador e docking]
    F --> C
  end
  G -->|"VPN: nuvem, IMU, câmera e clock"| F
  M <-->|"VPN: MAVLink"| C
  C <-->|"VPN: serviços e status"| R
```

Mundos, modelos, física e controle Lua não mudam por causa da rede. Os adaptadores
selecionam as fontes e o relógio. O backend físico MJPEG não deve receber relógio
simulado; a seleção de câmera e detector precisa corresponder ao perfil.

**Não usar apenas `ROS_DOMAIN_ID` como proteção.** Com certos modos/versões do
Fast DDS Discovery Server, a separação convencional por domínio não se aplica.
Usar servidores de descoberta independentes e portas, perfis e destinos MAVLink
separados; validar a ausência de comunicação cruzada. Na implantação inicial,
executar apenas um perfil de controle de cada vez. Não conectar a Cube ao perfil
simulado nem o SITL ao perfil real.

## 3. Situação atual e endereços propostos

| Equipamento/serviço | Atual, conforme últimos testes | Proposto |
| --- | --- | --- |
| PC Wi-Fi | 192.168.0.161 | VPN 10.77.0.1 |
| Pi Wi-Fi / SSH | rover@192.168.0.155 | rover@10.77.0.2 |
| Samsung MJPEG | 192.168.0.190:8080 | 10.77.0.3:8080 |
| Pi Ethernet | 192.168.1.50/24 | Manter |
| MID360 Ethernet | 192.168.1.161 | Manter, parametrizado |
| RTSP no PC | :9001/samsung | Mesmo caminho, PC pela VPN |
| Teste independente MID360 | Domínio 21, localhost na Pi | Manter separado ou expor por ponte explícita |

A faixa virtual precisa ser escolhida sem conflito com redes físicas existentes.
O plano 10.77.0.x pressupõe uma VPN que permita escolher esses endereços; provedores
gerenciados podem atribuir outra faixa. Nesse caso, registrar os endereços reais.

## 4. Configuração central a implementar

Propor um arquivo `Rover/config/rede.yaml` e um gerador/validador. **Eles ainda não
existem por causa deste tutorial.** O exemplo abaixo não é carregado pelos scripts atuais:

```yaml
version: 1
hosts:
  pc: {vpn_ip: 10.77.0.1}
  raspberry: {vpn_ip: 10.77.0.2, ssh_user: rover}
  samsung: {vpn_ip: 10.77.0.3}
lidar:
  interface: eth0
  host_ip: 192.168.1.50
  sensor_ip: 192.168.1.161
  prefix: 24
camera:
  mjpeg_port: 8080
  mjpeg_path: /stream.mjpg
video:
  rtsp_port: 9001
  rtsp_path: /samsung
profiles:
  simulation:
    ros_domain_id: 0
    discovery_port: 11811
    manager_mavlink_port: 14610
    use_sim_time: true
    autopilot: sitl
    camera: gazebo
  real:
    ros_domain_id: 20
    discovery_port: 11812
    manager_mavlink_port: 14600
    use_sim_time: false
    autopilot: usb
    camera: samsung
```

Os valores de portas são uma proposta de separação, não os defaults atuais.
O gerador produziria configurações DDS, `.env` do Compose, cadastro do driver
Livox, URL do vídeo e parâmetros dos lançadores. Deve validar conflitos, fazer
backup e oferecer comparação antes de aplicar. Calibração de câmera, extrínsecos,
estações e parâmetros de controle continuam em seus arquivos específicos.
Chaves privadas de VPN/SSH não devem ser incluídas no cadastro versionado.

## 5. O que mudar nos scripts existentes

| Arquivo | Alteração planejada |
| --- | --- |
| `Rover/sim_gz1rover.sh` | Preservar o encaminhamento atual para `ros2/sitl.sh` |
| `Rover/ros2/sitl.sh` | Ler destinos/portas do perfil; substituir saídas fixas para 192.168.0.131; preservar loopback onde PC fala consigo mesmo |
| `Rover/companion/config/simulation.yaml` | Sincronizar porta MAVLink do gerenciamento com a porta enviada pelo SITL |
| `Rover/companion/telemetria/compose.yaml` | Destino QGroundControl unicast pela VPN, variáveis DDS e dispositivo USB parametrizados |
| `Rover/companion/config/docking_apriltag.yaml` | URL virtual do Samsung; preservar calibração |
| `Rover/rtsp/samsung.env` | Fonte HTTP pelo IP virtual do celular |
| `Rover/mid360/mid360.json` e configuração de rede | Endereços locais do sensor e host derivados do cadastro |
| Inicializadores/visualizadores ROS | Domínio e descoberta correspondentes ao perfil |
| Scripts SSH/deploy | Usuário e endereço da Pi derivados do cadastro |

O `ros2/sitl.sh` já aceita `--companion-host` ou `ROVER_COMPANION_HOST`.
Isso resolve parte da parametrização, mas não todas as saídas fixas nem a
separação de portas. Exemplo **somente após a VPN e o perfil estarem preparados**:

```bash
cd ~/ardupilot/Rover
ROVER_COMPANION_HOST=10.77.0.2 ./sim_gz1rover.sh --help
```

## 6. Tutorial de implantação futura

### Etapa 1 — escolher como estabelecer a VPN

Para WireGuard administrado pelo projeto, definir endereços virtuais, pares,
chaves e um endpoint físico alcançável. Instalar clientes Linux no PC/Pi e cliente
Android no Samsung. Preferir rotas apenas para a rede do projeto, sem redirecionar
toda a internet do celular.

**O túnel não elimina a descoberta inicial do endpoint.** WireGuard puro precisa
saber onde encontrar pelo menos um par. Ao trocar de roteador, pode ser necessário
atualizar esse endpoint ou usar nome resolvível/serviço de coordenação. Um servidor
alcançável pela internet ou uma VPN gerenciada pode automatizar essa parte, mas
acrescenta dependências externas. Para funcionamento local sem internet, planejar
explicitamente a descoberta local ou usar um roteador dedicado ao projeto.

Se o PC atuar como hub para Pi e Samsung, configurar encaminhamento e permissões
entre pares; estar conectado ao mesmo hub não garante comunicação entre eles.
Também verificar se o aplicativo de câmera atende na interface VPN do Android.

### Etapa 2 — validar o túnel antes do ROS

Após configurar a VPN, executar no PC (endereços ilustrativos):

```bash
ping -c 3 10.77.0.2
ssh rover@10.77.0.2 hostname
curl --max-time 3 -o /dev/null -w '%{http_code}\n' \
  http://10.77.0.3:8080/stream.mjpg
```

O MJPEG é contínuo: HTTP 200 com recebimento de dados seguido de timeout de três
segundos é esperado nesse comando. Testar também Pi → Samsung, não apenas PC → Samsung.

### Etapa 3 — configurar ROS 2 sobre a VPN

Usar Fast DDS consistente entre os participantes e configurar Discovery Server
por perfil na Pi. Exemplos de ambiente dos clientes **após instalar/configurar
os servidores e confirmar compatibilidade com a versão DDS instalada**:

```bash
# Perfil REAL — PC e containers participantes da Pi:
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=20
export ROS_DISCOVERY_SERVER=10.77.0.2:11812
```

Para simulação usar domínio 0 e servidor separado na porta 11811. O XML DDS deve
anunciar endereços alcançáveis pelo túnel, permitir tráfego local entre processos
da Pi e evitar usar a Ethernet do sensor como caminho para o PC. Containers com
rede host usam a rede do host, mas ainda precisam receber o ambiente/XML correto.

`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` sozinho não escolhe a interface VPN.
`ROS_LOCALHOST_ONLY=1` impede a participação remota: manter nos testes isolados
ou alterar deliberadamente ao expô-los. O serviço MID360 atual usa essa restrição.

A descoberta não transporta os dados: liberar também a comunicação DDS entre
pares. Avaliar MTU, fragmentação, buffers e QoS em nuvens grandes. Para ferramentas
como `ros2 topic list`/daemon, configurar Super Client quando exigido pelo Discovery
Server; reiniciar o daemon após mudar de perfil. Um tópico ausente da listagem
não prova, sozinho, que o publicador parou.

### Etapa 4 — MAVLink e vídeo

No perfil real, manter um único MAVProxy como dono da porta USB. MAVROS recebe
seu encaminhamento e envia ao QGroundControl por unicast. Broadcast UDP usado
atualmente não deve ser pressuposto na VPN. Para um PC virtual 10.77.0.1, o destino
MAVROS seria `udp://:14558@10.77.0.1:14550`. Vários QGroundControls simultâneos exigem
saídas explícitas adicionais, sem disputar os comandos do veículo.

No PC, o conversor lê `http://10.77.0.3:8080/stream.mjpg` e mantém a publicação
`rtsp://10.77.0.1:9001/samsung`. No próprio PC continua válido usar
`rtsp://127.0.0.1:9001/samsung`. Vídeo original para QGroundControl não passa pelo ROS.

### Etapa 5 — validar por perfil

1. Confirmar SSH e vídeo entre os pares virtuais.
2. Testar LiDAR/IMU localmente na Pi, depois FAST-LIO local.
3. Confirmar odometria, imagem comprimida e nuvem reduzida no RViz do PC.
4. Confirmar HEARTBEAT e leitura de parâmetro MAVLink sem movimentar o rover.
5. Testar serviços de status e seleção correta de fonte/relógio.
6. Testar simulação sem acesso à USB física; confirmar isolamento de mensagens.
7. Mudar de roteador e verificar recuperação do túnel e dos serviços.
8. Testar perda de VPN: o controle deve detectar comandos/dados vencidos e seguir
   a política de parada/failsafe definida. Não presumir que isso já está validado.

FAST-LIO fica local para que a rede não carregue obrigatoriamente toda a nuvem
bruta. No modo simulado, porém, a nuvem bruta nasce no PC e precisa atravessar a
rede até a Pi: essa diferença de carga deve fazer parte dos testes.

### Etapa 6 — operação e reversão

Iniciar rede física → VPN → descoberta → sensores/SITL → processamento → gerenciamento
→ visualizadores. Antes de trocar real/simulado, encerrar os controladores e ativar
somente o perfil escolhido. Para reverter a migração, parar os serviços que usam
IPs virtuais, restaurar os arquivos de configuração salvos e reiniciar com os
endereços físicos originais. Não derrubar a única conexão SSH durante configuração
remota sem um caminho de recuperação local.

## 7. Limites desta entrega

Este tutorial e seus diagramas foram criados; a VPN, o gerador central e a migração
dos perfis **não foram implementados nem testados**. Os serviços atuais continuam
usando seus endereços existentes. Detecção de AprilTag não substitui calibração,
e a arquitetura de rede não comissiona automaticamente o docking real.

## Referências

- [WireGuard: interfaces, endpoints, chaves e keepalive](https://www.wireguard.com/quickstart/).
- [Fast DDS: Discovery Server e comportamento dos domínios](https://fast-dds.docs.eprosima.com/en/3.x/fastdds/discovery/discovery_server.html).
- [ROS 2 com Discovery Server, incluindo ferramentas CLI](https://fast-dds.docs.eprosima.com/en/latest/fastdds/ros2/discovery_server/ros2_discovery_server.html).
