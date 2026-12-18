# Integração de uma IHM externa com a Rover-1

**Guia do desenvolvedor · ROS 2 Jazzy · 16/12/2026**

Para o rover físico com mapScan, implemente a IHM como **cliente do MAVROS da Raspberry no domínio ROS 2 20**. A IHM carrega a missão de inspeção na Cube, acompanha o percurso em AUTO e mostra a bateria. Na estação, a Raspberry assume em GUIDED, executa o docking com FAST-LIO e confirma o resultado em HOLD. O MQTT é opcional para aplicações externas.

## Onde cada parte roda

| Local | O que instalar ou encontrar |
| --- | --- |
| Computador da IHM | Cliente ROS 2 Jazzy, cliente MAVROS e tipos de mensagens. SSH permite ler o resultado detalhado e solicitar docking avulso. Em uma IHM web, guarde a chave no backend e autorize apenas as operações necessárias na Pi. A própria IHM pode usar rclpy ou rclcpp. |
| Raspberry da Rover-1 | MAVROS ligado à Cube, FAST-LIO, observador rover-missao-dock e executor rover-docking-xy. O mapa ativo e a geometria das estações ficam aqui. |
| Cube | Executa a missão gravada em AUTO, fornece telemetria e confirma armamento e mudanças de modo. |
| PC de operação | Hospeda o mapScan para criar ou cadastrar mapas e o broker MQTT da bancada. Uma missão já carregada pode fazer o docking com esse PC desligado quando o mapa já está na Raspberry. |

**Dois perfis de integração.** As páginas 2 a 6 descrevem o rover físico com o executor de mapa. A página 7 descreve a API de outro componente, o Mission Manager integrado, para instalações que expõem esse serviço. Identifique qual controlador está em operação antes de habilitar os botões. Use um único responsável por dar comandos ao veículo.

## Roteiro

| Página | Funcionalidade |
| --- | --- |
| 2 | Preparar o PC e descobrir o rover na rede |
| 3 | Ler bateria e decidir se a inspeção pode sair |
| 4 | Importar, gravar e conferir a missão na Cube |
| 5 | Iniciar a inspeção e entrar no docking |
| 6 | Reconhecer a estação, sair em ré e iniciar a próxima missão |
| 7 | Usar start_file nas instalações com Mission Manager |
| 8 | Homologar a IHM, diagnosticar falhas e consultar as fontes |
| 9 | Converter um .plan de inspeção simples em WPL no PC da IHM |

<!-- page -->

# 2. Preparar o computador da IHM

**Local:** PC da IHM, Ubuntu 24.04, usuário da aplicação. Os comandos desta página funcionam em qualquer diretório. Em outro sistema operacional, o cliente ROS pode rodar em um backend Linux da IHM com acesso à LAN. O navegador pode continuar no computador do operador.

**Instalação única.** Habilite o repositório APT oficial do ROS 2 para Ubuntu Noble conforme a [instalação oficial do Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Depois execute:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-mavros ros-jazzy-mavros-msgs \
  ros-jazzy-rmw-fastrtps-cpp openssh-client libnss-mdns jq
```

**Em cada terminal** da IHM, ou como ambiente do serviço que inicia seu backend:

```bash
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=20
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export PI=rover@Rover-1.local
```

| Recurso | Endereço ou domínio do projeto |
| --- | --- |
| LAN de operação | Wi-Fi Rover_docker_1 ou Ethernet no mesmo roteador, rede 192.168.1.0/24. O PC da IHM recebe seu próprio endereço por DHCP. |
| Raspberry | Rover-1.local por mDNS. Último IP documentado 192.168.1.93. SSH TCP 22, chave do usuário autorizado. |
| Controle e sensores | Domínio 20 para estado, bateria, missão e comandos MAVROS. Domínio 21 para FAST-LIO na Pi. A IHM opera no 20. O perfil de simulação normalmente usa 0. |
| MQTT opcional | Broker do PC 192.168.1.186, TCP 1883. O projeto fornece o broker. Os comandos de missão e a bateria deste guia têm interface ROS 2. Uma IHM apenas MQTT precisa de uma ponte de aplicação. Para diagnóstico opcional, instale mosquitto-clients no PC da IHM. |

**Verificação de leitura.** Conecte no SSID correto e confirme que a Cube publica estado. No SSH use a conta/chave provisionada para a instalação. O ROS 2 descobre os participantes via DDS/UDP. Duas máquinas com o mesmo domínio ainda precisam de comunicação IP entre si, multicast de descoberta ou pares DDS configurados, e tráfego UDP permitido nas duas direções.

```bash
getent hosts Rover-1.local
ssh -o BatchMode=yes -o ConnectTimeout=5 "$PI" hostname
ros2 topic info /mavros/state --verbose
ros2 topic echo /mavros/state mavros_msgs/msg/State \
  --qos-reliability best_effort --once
ros2 service list -t | grep -E '/mavros/mission|/mavros/set_mode|/mission_manager'
```

Espere **connected: true** em mensagens novas. Se o nome local falhar, confirme o IP atual no DHCP. O domínio 20 pode conter mais de um veículo: para esta configuração de nomes absolutos, confirme que há um único rover pretendido nesse domínio e apenas um servidor por serviço de comando.

<!-- page -->

# 3. Bateria e disponibilidade para despacho

**Local:** PC da IHM, domínio 20. Leia a bateria pelo MAVROS da Pi. Na tela, mostre percentual, tensão, idade da amostra e o estado do enlace. Uma leitura mantida em cache após a queda do Wi-Fi deve expirar. [Campos e unidades de BatteryState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/BatteryState.msg)

```bash
ros2 topic info /mavros/battery --verbose
ros2 topic echo /mavros/battery sensor_msgs/msg/BatteryState \
  --qos-reliability best_effort --once
```

| Campo | Interpretação na IHM |
| --- | --- |
| percentage | Fração de 0 a 1. Uma leitura de 0,39 representa 39%. Rejeite NaN, valores fora da faixa e amostras vencidas. |
| voltage / current | Volts e ampères. Em BatteryState, corrente negativa indica descarga. A disponibilidade depende do monitor usado na Cube. |
| location / present | Identifique a bateria de tração homologada. No MAVROS, BATTERY_STATUS de ID 0 pode aparecer como id0. Uma origem vazia ou ambígua requer identificação antes do despacho automático. |
| header.stamp | Horário da amostra ROS. Guarde também a hora monotônica da última recepção na IHM. Sincronize os relógios do PC e da Pi para conferir a idade da origem. |

**Exemplo de regra para o botão “Iniciar inspeção”.** No perfil mapScan, o limite de SOC é uma política da IHM. O exemplo adota SOC mínimo de 30% e idade inferior a 5 s, em linha com os padrões do Mission Manager. Configure o mínimo para cobrir a inspeção, o retorno e a reserva da operação. Recalcule no clique e novamente depois de sair do dock.

```python
import math

def bateria_apta(msg, idade_recepcao_s, idade_origem_s, minimo_pct=30):
    p = msg.percentage
    return (msg.present and msg.location == "id0"
            and math.isfinite(p) and 0 <= p <= 1
            and 0 <= idade_recepcao_s < 5 and 0 <= idade_origem_s < 5
            and 100 * p >= minimo_pct)
```

A função pressupõe que id0 foi confirmado como a bateria de tração. Use uma assinatura contínua com QoS de sensores (best effort, volatile) e um temporizador local que expire a disponibilidade mesmo quando nenhuma nova mensagem chega. Exiba “bateria desconhecida” e bloqueie o despacho em perda de telemetria.

**Bateria suficiente é só uma das condições.** Para oferecer despacho, confirme também enlace recente, rover parado em HOLD, missão e destino válidos, ausência de outra manobra e condição de saída da estação. Se houver conector físico, confirme liberação pelo carregador ou pelo operador. “Estacionado” e HOLD descrevem posição e modo. Confirmar recarga elétrica requer medição de corrente ou sinal do carregador validado na instalação. Marque como “recarga desconhecida” quando essa informação faltar.

<!-- page -->

# 4. Carregar e conferir a missão de inspeção

**Local:** PC da IHM, domínio 20. Prepare o plano para a área real e transfira com o rover parado em HOLD, idealmente desarmado. O upload completo substitui a missão armazenada. Conserve a cópia anterior da missão e bloqueie edições concorrentes durante a transferência.

**Estrutura esperada pelo docking embarcado.** O índice 0 da lista da Cube é HOME. Coloque os waypoints de inspeção a partir de 1, depois um waypoint de aproximação em área que o FAST-LIO reconheça no mapa da estação. Como último item, use **MAV_CMD_NAV_GUIDED_ENABLE (92)**, param1=1, demais parâmetros e coordenadas zero, autocontinue=true. O observador escolhe a estação cadastrada mais próxima no mapa ativo. O arquivo do projeto Missions/new_docker_10.plan mostra o marcador isolado. Os pontos de Missions/new_argo.plan, sozinhos, formam uma inspeção sem esse marcador.

**Arquivo local WPL.** No diretório que contém seu arquivo validado inspecao.waypoints, use QGC WPL 110 com 12 colunas separadas por tabulação, incluindo HOME. A chamada abaixo grava apenas a lista de missão na Cube.

```bash
ros2 run mavros mav --mavros-ns /mavros --verbose wp load \
  --qgc-wpl --no-fence --no-rally ./inspecao.waypoints
ros2 service call /mavros/mission/pull mavros_msgs/srv/WaypointPull '{}'
ros2 topic echo /mavros/mission/waypoints mavros_msgs/msg/WaypointList \
  --qos-durability transient_local --once
```

Se o publicador anunciar durabilidade volatile, abra o echo com essa durabilidade em outro terminal antes de solicitar o pull. Compare quantidade, sequência, comando, frame, coordenadas e parâmetros com os itens esperados; HOME pode ser atualizado pela Cube. Confira o último 92. Se a confirmação se perder, leia da Cube antes de tentar novo upload.

**Arquivo QGroundControl .plan.** O exemplo da página 9 converte um plano simples no próprio PC. No QGroundControl, abra o plano na vista Plan e use Upload após confirmar o veículo. Na LAN documentada, o link QGC usa porta UDP local 14550 e destino Raspberry 14558; a IHM ROS usa DDS. Para importação pela própria IHM, leia o JSON e monte a lista abaixo. O leitor QGroundControlPlan da CLI MAVROS instalada neste PC está sem implementação. Para planos com Survey, cerca, rally ou saltos, use o QGC para processá-los ou implemente e valide esses recursos antes de anunciar suporte no importador.

| Origem no .plan de SimpleItem | Contrato ROS para a IHM |
| --- | --- |
| mission.plannedHomePosition | Construa o item HOME no índice 0. Para inspeção nova, o primeiro waypoint executável no rover é o índice 1. |
| mission.items, em ordem | Cada SimpleItem vira mavros_msgs/msg/Waypoint com frame, command, autocontinue, param1…4 e x_lat/y_long/z_alt vindos das sete posições de params. Trate null segundo o comando ou recuse o arquivo. |
| Lista validada | Chame /mavros/mission/push com mavros_msgs/srv/WaypointPush, start_index=0 e waypoints=[…]. Exija success=true e wp_transfered igual ao número enviado. Faça pull e compare a lista efetivamente recebida. |

**No perfil Lua CAN da Rover-1**, a altitude de um waypoint comum pode codificar alinhamento de rumo. O valor −1 permite passagem livre. Antes de enviar um roteiro criado em outro editor, revise essa convenção com quem preparou a inspeção.

<!-- page -->

# 5. Iniciar a inspeção e entrar no docking

**Partida fora da estação.** Com bateria apta, missão conferida, rover parado, posição e rumo disponíveis para o AUTO e autorização do operador, selecione o primeiro item executável. Use a política de armamento da instalação. Para armamento pela IHM, ofereça ação explícita, aguarde o retorno e confira armed=true. Mantenha a autoridade do rádio.

```bash
ros2 service call /mavros/mission/set_current mavros_msgs/srv/WaypointSetCurrent \
  '{wp_seq: 1}'
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool '{value: true}'
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \
  "{base_mode: 0, custom_mode: 'AUTO'}"
```

Confirme o índice em /mavros/mission/waypoints e o modo real em /mavros/state. A resposta mode_sent=true indica envio do pedido. A inspeção está em execução quando a Cube confirma AUTO armado e o índice progride. Para acompanhar passagem de waypoints, assine /mavros/mission/reached (mavros_msgs/msg/WaypointReached, campo wp_seq).

**Entrada automática no fim da inspeção.** Ao chegar armado em AUTO ao item 92, a Raspberry compara a nuvem com o mapa ativo, seleciona o destino cadastrado mais próximo e cria uma ordem. O executor solicita GUIDED, acompanha o eixo da estação e solicita HOLD ao final. A detecção visual da tag ao vivo é dispensável nesse fluxo. Após o upload, a sequência embarcada prossegue mesmo se a IHM for fechada.

**Botão opcional “Entrar agora”.** Para entrada avulsa, mantenha o rover fora da estação, com mapa/estação verificados e sem ordem em curso. Solicite GUIDED de forma explícita em um rover armado e aguarde confirmação em /mavros/state. O backend da IHM pode chamar o comando existente na Raspberry por SSH:

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \
  "{base_mode: 0, custom_mode: 'GUIDED'}"
# Após confirmar GUIDED e armed=true:
ssh -T "$PI" 'docker exec rover-missao-dock \
  /opt/rover/Rover/companion/entrypoint.sh \
  python /opt/mapa/missao_tag.py --mais-proxima'
```

**Como confirmar a entrega.** A chamada avulsa devolve JSON com id. Para a missão automática, registre o id anterior e acompanhe a nova ordem. Leia na Pi o estado persistido pelo executor. Correlacione id, kind=docking, map_id e tag_id com a operação. O estado segue recebida → executando → concluída ou interrompida. Só mostre “docking concluído” com o resultado da ordem correta e HOLD confirmado. Uma recuperação de localização também pode usar HOLD durante a manobra.

```bash
ssh "$PI" 'cat ~/rover_apriltag/docking-xy/status.json' | jq \
  '{id,kind,state,stage,map_id,tag_id,hold_confirmed,xy_error_cm,message}'
```

<!-- page -->

# 6. Sair em ré e despachar a próxima missão

No perfil físico, **HOLD → AUTO tem dois efeitos possíveis**. Com o rover reconhecido no ponto de recarga, a Raspberry solicita GUIDED e inicia a saída em ré. Fora do dock, AUTO pode iniciar ou retomar imediatamente a missão da Cube. A IHM deve distinguir esses estados antes de enviar o primeiro AUTO.

**1 · Confirmar a estação.** Exija o rover parado em HOLD, mapa ativo com parede e ponto de recarga cadastrados, FAST-LIO recente e corredor de saída livre. O monitor procura uma única estação, três registros consecutivos estáveis e a posição a até 20 cm da recarga, com rumo compatível (até 20°). Para inspeção de bancada, veja a mensagem de reconhecimento recente. A verificação por ID abaixo localiza a estação mais próxima e informa a distância; isoladamente, não confirma que o rover está dentro.

```bash
ssh "$PI" 'docker logs --since 3m --tail 40 rover-missao-dock'
# Exemplo de consulta passiva para a estação de ID 0:
ssh -T "$PI" 'docker exec rover-missao-dock \
  /opt/rover/Rover/companion/entrypoint.sh \
  python /opt/mapa/missao_tag.py --verificar 0'
```

O log de reconhecimento é emitido quando a condição muda. O software atual não expõe um tópico ROS contínuo “dentro do dock” nesse perfil. Se a IHM perdeu o contexto e não dispõe de reconhecimento contemporâneo confiável, peça confirmação local antes de oferecer saída. Em recuperação da conexão, descarte o estado antigo da tela.

**2 · Solicitar a saída.** Verifique a bateria e a liberação do carregador. Com o rover armado em HOLD, envie AUTO **uma vez**. A Raspberry precisa ter observado a transição de modo. Confirme nova ordem kind=saida, GUIDED e a progressão “ré até P1”, “ré até P2” e “ré até 1 m além de P2”. A parada fica a 4 m do destino de recarga (P1 a 1 m e P2 a 3 m).

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \
  "{base_mode: 0, custom_mode: 'AUTO'}"
ssh "$PI" 'cat ~/rover_apriltag/docking-xy/status.json' | jq \
  '{id,kind,state,stage,message}'
```

**3 · Confirmar que liberou a estação.** Aguarde state="saída concluída" para a nova ordem e mode=HOLD recente da Cube. Em ausência de GUIDED, ordem inesperada ou perda de localização, suspenda o despacho. Na operação supervisionada, o operador pode assumir pelo rádio. A Cube pode iniciar a navegação nativa enquanto está em AUTO; a falta de reconhecimento dentro da estação pode produzir avanço indevido.

**4 · Iniciar a nova inspeção.** Ainda em HOLD e com o rover parado fora do dock, carregue e confira o novo plano (p. 4), selecione wp_seq=1 e reavalie bateria e armamento. Somente então envie o **segundo AUTO** (p. 5) e confirme o progresso da nova missão. Enquanto a saída estiver em curso, mantenha bloqueado o botão que troca a missão.

**Cancelamento.** Para a ordem ativa identificada pelo seu id, o comando disponível na Pi é ordem_xy.py cancelar ID. Exemplo no PC da IHM, substituindo ID pelo identificador hexadecimal retornado:

```bash
ssh "$PI" 'docker exec rover-docking-xy /opt/rover/Rover/companion/entrypoint.sh \
  python /opt/mapa/ordem_xy.py cancelar ID'
```

Confirme a interrupção no status e no modo da Cube. Para intervenção imediata, o operador pode assumir MANUAL pelo rádio. Em reconexão, consulte telemetria e ordem antes de liberar qualquer nova ação.

<!-- page -->

# 7. Instalações com a API Mission Manager

Use esta página quando **/mission_manager/start_file estiver anunciado**, o backend tiver sido configurado para aquele rover e o executor de docking selecionado for o Mission Manager. Ele oferece upload, saída de estação, início em AUTO e retorno ao dock em uma única solicitação. O contrato de missão é diferente do usado pelo observador de mapa. No perfil real, o modelo padrão do repositório exige comissionamento de hardware e a opção --no-simulate-charge.

**Instalação extra no PC da IHM.** Com o repositório do projeto em ~/ardupilot e Jazzy já carregado, compile só a interface de serviço. Use o diretório do workspace da IHM e carregue o overlay também no processo que executa a interface.

```bash
sudo apt install python3-colcon-common-extensions ros-jazzy-rosidl-default-generators
mkdir -p ~/ihm_ws/src
cp -r ~/ardupilot/Rover/ros2/src/rover_mission_interfaces ~/ihm_ws/src/
cd ~/ihm_ws
colcon build --packages-select rover_mission_interfaces
source install/local_setup.bash
ros2 service type /mission_manager/start_file
ros2 interface show rover_mission_interfaces/srv/StartMission
```

**Perfil e arquivo.** No terminal do PC, use o domínio da implantação (20 para o perfil real configurado; 0 no SITL padrão). O serviço recebe caminho absoluto visível **dentro do container**. O utilitário do projeto copia o arquivo local via SSH, atribui nome por hash e chama start_file. Substitua o caminho por um arquivo de missão válido para a instalação.

```bash
cd ~/ardupilot/Rover
/usr/bin/python3 companion/mission_remote.py ./inspecao.plan --remote "$PI"
# Para um arquivo já colocado no volume /missions do container:
ros2 service call /mission_manager/start_file rover_mission_interfaces/srv/StartMission \
  "{mission_file: '/missions/inspecao.plan'}"
```

Escolha **uma** das duas chamadas por pedido. O importador aceita .plan de SimpleItem ou QGC WPL 110: HOME, primeiro waypoint no índice 1 e último waypoint no cone frontal de 45°, a mais de 0,7 m e menos de 8 m do centro da estação cadastrada. Os comandos aceitos após HOME são 16, 17, 19, 93 e 178. O último deve ser 16. Use um arquivo específico para este perfil, sem o marcador 92 usado nas páginas 4 e 5.

```bash
ros2 topic echo /mission_manager/status --once --full-length
# Somente para solicitar entrada avulsa neste perfil:
ros2 service call /mission_manager/dock std_srvs/srv/Trigger '{}'
```

Leia String.data como JSON. Para sugerir missão, examine fresh, state, inside, busy, pending e battery.{operational_soc,minimum,real_fresh,source}. Aqui o SOC já está em **0–100**. Aceitação na fila vem em success/message; o resultado chega em state, last_request e last_error. O pedido em HOLD, parado, com bateria suficiente e inside=true leva a SAIDA → PREPARAR_MISSAO → MISSAO. Ao concluir o waypoint vinculado, a entrada ocorre automaticamente. A chamada dock acima é para entrada avulsa, armado, a menos de 8 m, em ESPERA ou MISSAO. Use /mission_manager/cancel para parar e /mission_manager/reconcile após corrigir uma FALHA (ambos std_srvs/srv/Trigger). Em hardware, ESTACIONADO confirma estacionamento; a recarga simulada de 15 s pertence ao SITL.

<!-- page -->

# 8. Homologação da IHM e diagnóstico

| Situação observada | Conduta da aplicação |
| --- | --- |
| DDS sem tópicos ou serviços | Confira SSID, domínio 20, RMW, relógios e isolamento de clientes no roteador. Verifique a rede com SSH e a visibilidade do publicador com ros2 topic info --verbose. A rede da IHM precisa alcançar a WLAN da Pi, não a porta cabeada do MID360. |
| ACK aceito, mas modo igual | Aguarde heartbeat novo e verifique /mavros/statustext/recv. Exiba o modo observado. Não reenvie automaticamente armamento, AUTO, dock ou uma missão depois de timeout. |
| AUTO sem transferência para GUIDED | Confira armed, current_seq, último item 92 com param1=1, mapa ativo, nuvem atual e logs do observador. Verifique se o rover realmente estava dentro ou fora da estação conforme o botão escolhido. |
| Cube em HOLD durante a aproximação | Leia stage, state e id da ordem. HOLD pode indicar recuperação, medição final ou interrupção. Use o resultado terminal correspondente à ordem. |
| SOC desconhecido, vencido ou de outra bateria | Bloqueie o despacho. Exiba a última leitura com sua idade. Reabra a autorização somente após uma amostra válida da bateria identificada. |
| Comando existente no simulador ausente na Pi | Identifique o perfil em operação. O executor mapScan é acionado por item de missão e publica o resultado em arquivo. start_file exige o Mission Manager ativo e sua interface instalada no cliente. |

**Critérios de aceite para o desenvolvedor.** Verifique primeiro a descoberta, a leitura de bateria e o GPS sem acionar o veículo. No ambiente de ensaio, teste SOC abaixo/acima do mínimo, NaN, queda do enlace e duplo clique. Confira o upload com leitura de volta antes de autorizar AUTO. Registre horário, rover, arquivo/hash da missão, pedido, resposta e id da ordem. O ensaio de ciclo deve distinguir entrada concluída, saída concluída em HOLD e início da próxima inspeção. Depois de reiniciar a IHM, a tela deve recuperar o estado e aguardar decisão para qualquer novo comando.

**Validação desta edição.** Em um domínio ROS 2 isolado no PC, um servidor de teste recebeu 3 itens por WPL, devolveu 3 no pull, confirmou seleção de índice, modo simulado e leitura de bateria de 39%. Passaram também 11 testes de software de ciclo e saída do dock e sete casos da regra de bateria. A Raspberry não respondeu pelo nome cadastrado nem pelo último IP e seus serviços não apareceram na descoberta local do domínio 20 durante a preparação. A última bancada CAN (14/12/2026) registrou feedback dos ESCs 1, 2 e 4; AUTO e GUIDED exigiam o conjunto completo. Confirme a condição atual dos quatro motores antes de homologar movimento no veículo.

## Fontes para manutenção

- [Rede e endpoints do rover](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/tutoriais/rede/REDE_DO_ROVER.md) · [Containers e domínios da telemetria](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/companion/telemetria/compose.yaml)
- [Observador dos itens de missão](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/mid360/mapa_web/missao_tag.py) · [Critérios da saída em ré](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/mid360/mapa_web/saida_dock.py) · [Estados das ordens](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/mid360/mapa_web/ordem_xy.py)
- [Serviços do Mission Manager](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/python/mission_manager/manager.py) · [Validação de missão](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/python/mission_manager/mission.py) · [Validade e limite de bateria](https://github.com/lmhonorio/ardupilot/blob/roverCitenel/Rover/python/mission_manager/policy.py)
- [Instalação do ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Definição de BatteryState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/BatteryState.msg) · [Publicação de bateria no MAVROS](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/sys_status.cpp)

<!-- page -->

# 9. Exemplo de importador .plan para a IHM

**Adaptador local de referência.** Para inspeções simples com retorno ao dock, o código converte arquivos .plan em WPL tabulado para o comando da página 4. Cole o bloco em plano_para_wpl.py no PC da IHM. O exemplo aceita waypoint, início/fim de vídeo e marcador final de docking. Rejeita campos indefinidos, comandos fora desse subconjunto e planos com cerca ou rally. A aplicação também deve validar as coordenadas contra a área de inspeção aprovada antes do upload.

```python
import csv
import json
import math
import sys

def numeros(v, n):
    return (isinstance(v, list) and len(v) == n and
            all(type(x) in (int, float) and math.isfinite(x) for x in v))

def posicao(x, y):
    return -90 <= x <= 90 and -180 <= y <= 180

with open(sys.argv[1], encoding="utf-8-sig") as f:
    plano = json.load(f)
cerca = plano.get("geoFence", {})
if (plano.get("fileType") != "Plan" or cerca.get("circles") or
        cerca.get("polygons") or plano.get("rallyPoints", {}).get("points")):
    raise ValueError("Use um plano de missao simples; confira cerca e rally")
missao = plano["mission"]
home = missao["plannedHomePosition"]
if not numeros(home, 3) or not posicao(*home[:2]):
    raise ValueError("HOME invalido")
linhas = [[0, 1, 0, 16, 0, 0, 0, 0, *home, 1]]
for seq, item in enumerate(missao["items"], 1):
    cmd, frame, p = item["command"], item["frame"], item["params"]
    if (item.get("type") != "SimpleItem" or item.get("autoContinue") is not True
            or type(cmd) is not int or cmd not in (16, 92, 2500, 2501)
            or type(frame) is not int or not numeros(p, 7)):
        raise ValueError(f"Item {seq}: formato ou comando fora do exemplo")
    if cmd == 16 and (frame not in (0, 3, 5, 6) or not posicao(*p[4:6])):
        raise ValueError(f"Waypoint {seq} invalido")
    if cmd == 92 and (seq != len(missao["items"]) or p != [1,0,0,0,0,0,0]):
        raise ValueError("Use o marcador 92 final com param1=1")
    linhas.append([seq, 0, frame, cmd, *p, 1])
if linhas[-1][3] != 92:
    raise ValueError("Falta o marcador de docking")
print("QGC WPL 110")
csv.writer(sys.stdout, delimiter="\t", lineterminator="\n").writerows(linhas)
```

```bash
python3 plano_para_wpl.py ./inspecao.plan > ./inspecao.waypoints
```

Continue para o upload apenas se a conversão retornar código zero. O arquivo resultante contém só a missão. Coordenadas de HOME e waypoints pertencem ao local para o qual o plano foi preparado.
