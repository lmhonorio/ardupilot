# Rover-1 · referência rápida

**Rover físico com mapScan · 16/12/2026.** A Cube executa a inspeção em **AUTO**. Na chegada à estação, a Raspberry usa o mapa e o LiDAR para conduzir a entrada em **GUIDED**. A Cube confirma a parada em **HOLD**.

## Quem faz o quê

```mermaid
flowchart LR
  ihm["PC da IHM<br/>envia missão e lê bateria"] <-->|ROS 2 · domínio 20| pi["Raspberry<br/>MAVROS e executor de docking"]
  lidar["MID360"] -->|nuvem e IMU| lio["FAST-LIO na Raspberry"]
  lio -->|odometria local| pi
  pi <-->|MAVLink| cube["Cube<br/>missão, modo e motores"]
  pc["PC de operação · mapScan"] -->|salva mapa e estações via SSH| pi
```

## Endereços do projeto

| Elemento | Endereço adotado | Para que serve |
| --- | --- | --- |
| Rede do rover | `Rover_docker_1` · `192.168.1.1` | Wi-Fi e roteador. O PC da IHM recebe IP próprio por DHCP. |
| Raspberry | `rover@Rover-1.local` · SSH 22 | IP Wi-Fi cadastrado: `192.168.1.93`. Prefira o nome ao conectar. |
| LiDAR cabeado | MID360 `192.168.1.121` | Ligado diretamente à Ethernet da Pi, `192.168.1.50`. |
| PC de operação | `192.168.1.186` | mapScan em `http://127.0.0.1:8765` no próprio PC. Broker MQTT opcional na porta TCP 1883. |
| QGroundControl | PC UDP `14550` → Pi UDP `14558` | No link UDP do QGC, destino `192.168.1.93:14558`. |
| Câmeras | Samsung `192.168.1.161:8080` · dock `192.168.1.5` | Vídeo do rover em `/stream.mjpg` quando ativo. Imagem da estação em `/docker`. |

**Domínios ROS 2.** Use **20** na IHM para telemetria e missão. O FAST-LIO usa **21** na Raspberry. O visualizador local usa **23**, configurado pelo lançador. O perfil padrão de simulação usa **0**.

## Primeira conexão

No **PC da IHM**, em qualquer diretório, abra um terminal com ROS 2 Jazzy e os pacotes MAVROS instalados. Conecte à rede do rover e execute:

```bash
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=20 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic echo /mavros/state --qos-reliability best_effort --once
```

Uma mensagem nova com `connected: true` confirma o enlace com a Cube. Leia também `mode` e `armed`. Se não chegar mensagem, confira o Wi-Fi, o domínio e a resposta de `ssh rover@Rover-1.local hostname`.

<!-- page -->

# Da primeira leitura à próxima inspeção

Os comandos ROS abaixo usam o terminal da IHM preparado na frente da folha. Para preparar o mapa, use o PC de operação com o repositório do projeto.

## Ver se há bateria para sair

```bash
ros2 topic echo /mavros/battery --qos-reliability best_effort --once
```

`percentage: 0.39` significa **39%**. Confirme a bateria de tração e a idade da leitura. Como exemplo de política da IHM, libere o despacho com **pelo menos 30%** e amostra de **menos de 5 s**. Com valor desconhecido ou vencido, mantenha o despacho bloqueado. Ajuste a reserva à duração da inspeção e do retorno.

## Abrir o mapScan e preparar a estação

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh --navegar
```

Com o MID360 parado durante a inicialização, abra no navegador do **PC de operação** `http://127.0.0.1:8765`. Em **Ao vivo**, confirme nuvem e pose recentes. Para cadastrar a estação, calibre a parede, marque o ponto de recarga e use **Salvar mapa por ID** e informe os IDs do mapa e da tag da estação. Aguarde a confirmação na Raspberry. O executor usa esse mapa mesmo depois que a IHM é fechada.

## Carregar a inspeção e entrar no dock

Com o rover parado em **HOLD**, preserve o plano anterior. Abra o arquivo `.plan` na vista **Plan** do QGroundControl e use **Upload**. Use **Download** e confira a sequência gravada na Cube. Para retorno automático, coloque após o waypoint de aproximação o item final **NAV_GUIDED_ENABLE (92)**, com `param1=1` e demais campos de parâmetros e coordenadas em zero.

**Partindo fora da estação**, confirme o primeiro item executável, bateria e armamento antes de selecionar **AUTO**. Ao atingir o item 92, a Raspberry localiza o rover, escolhe a estação mais próxima no mapa e assume **GUIDED**. Consulte a ordem pelo terminal do PC com chave SSH e `jq`:

```bash
ssh rover@Rover-1.local 'cat ~/rover_apriltag/docking-xy/status.json' | \
  jq '{id,kind,state,stage,message}'
```

Só confirme **entrada concluída** quando a ordem desta tentativa indicar `kind=docking`, `state=concluída` e a Cube informar **HOLD**. Durante a recuperação de localização também pode aparecer HOLD.

## Sair do dock para outra inspeção

Com a estação reconhecida pelo FAST-LIO, o carregador liberado e o corredor livre, parta de **HOLD armado** e selecione **AUTO uma vez**. A Raspberry assume GUIDED e recua por P1 (1 m), P2 (3 m) e mais 1 m, até ficar a 4 m do destino de recarga. No mesmo comando de consulta acima, aguarde a nova ordem `kind=saida`, `state=saída concluída` e o **HOLD** da Cube.

Já fora, carregue e confira a próxima missão, selecione o primeiro waypoint e reavalie bateria e armamento. O **próximo AUTO** inicia a inspeção. Se o rover estiver dentro e a estação não for reconhecida, mantenha HOLD: ao receber AUTO a Cube pode avançar pela missão existente. Para assumir o movimento, selecione MANUAL pelo rádio e confirme o modo na telemetria.

**Para integrar esses botões à IHM**, consulte os tipos de serviço, o upload via ROS e o perfil alternativo `/mission_manager/start_file` no [guia completo de integração](mission_manager/GUIA_INTEGRACAO_IHM.pdf).
