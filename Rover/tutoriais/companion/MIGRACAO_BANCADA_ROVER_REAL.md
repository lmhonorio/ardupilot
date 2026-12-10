# 1. Roteiro de migração — bancada para rover real

Edição de 01/12/2026 • Projeto Rover • Roteiro de comissionamento A4

Use este roteiro para montar o rover, validar os sensores, cadastrar a estação e executar o docking a partir de uma missão do QGroundControl. Marque cada etapa após o ensaio correspondente.

Responsável: ____________________  Veículo: ____________________
Data de início: _________________  Revisão do software: ___________

## O que já foi verificado

- Na Raspberry Pi 5, o detector do Samsung identificou o AprilTag 0. Com a Cube em MANUAL e o rover parado, o FAST-LIO localizou o alvo a 4,66 m. O resíduo do registro das nuvens foi de 3,5 cm. Essa medida expressa o ajuste entre nuvens.
- Em dois ensaios isolados com Cube e sensores emulados, uma única imagem com atraso de 0,9 s ou 3 s foi suficiente para concluir AUTO → GUIDED → HOLD. O erro final simulado ficou em cerca de 2 cm.
- A precisão de parada do veículo físico deve ser medida no piso. A aprovação da recarga elétrica exige ensaio com carregador, contatos e intertravamentos.

## Como usar o roteiro

Consulte o desenho na seção 2. Para o rover instalado, siga as seções 3 a 8. A seção 8 reúne o cadastro do mapa, o último comando do QGroundControl, o diagnóstico e a parada. As seções 9 a 11 descrevem o perfil opcional do gerenciador por arquivo de missão. A seção 12 trata da recarga física e da liberação. O anexo desenha os fluxos auxiliares e de simulação.

## Sequência e regra de avanço

Inventário → montagem → energia/rede → autopiloto → LiDAR/FAST-LIO → câmera → configuração → atuação → missão → docking → recarga.

[ ] Li e distingui diagnóstico de bancada de validação física.
[ ] Defini uma pessoa para operar a parada e uma área livre para os ensaios.
[ ] Separei uma cópia dos arquivos e parâmetros antes de alterar o rover.

Não saltar etapas bloqueadas. Não desabilitar verificações de armamento apenas para prosseguir. Os números de velocidade e tolerâncias do simulador não são valores aprovados para o veículo real.

Registro de pendências iniciais:
_________________________________________________________________
_________________________________________________________________
_________________________________________________________________

<!-- page -->
# 2. Arquitetura da bancada e do rover

A Cube executa a missão geográfica. Na aproximação final, a Raspberry escolhe o mapa pelo ID da estação e controla o movimento pela posição estimada do MID360. As setas mostram o sentido dos dados e comandos.

![Arquitetura física e lógica do rover, com sensores, Raspberry, armazenamento, PC e Cube](../infograficos/arquitetura_migracao.svg)

## Operação embarcada e ferramentas de bancada

- No PC, a ponte SSH recebe pose e nuvem da Pi. O mapa web usa a porta local 8765. O RViz de visualização usa o domínio ROS 2 23. O mapa cadastrado volta à Pi por SSH. A missão enviada pelo QGC pode prosseguir com o PC desligado.
- Para ensaiar na bancada, Gazebo fornece os sensores simulados e o SITL executa o ArduRover (ver anexo). O MAVProxy encaminha MAVLink ao companion. Consulte tutoriais/companion/TUTORIAL_RAPIDO_REMOTO.md para iniciar esse perfil.
- No PC, o conversor de vídeo pode fornecer RTSP ao QGC na porta 9001. O broker MQTT usa a porta 1883. Esses dois serviços são opcionais para o docking. O perfil mission_manager e a integração elétrica estão nas seções 9 a 12.

<!-- page -->
# 3. Montagem física e alimentação

Faça a montagem com a propulsão sem energia. Para ensaio de direção/tração, use suporte mecanicamente estável e contenção adequada; não dependa do software para impedir movimento.

## Identificar o hardware

[ ] Autopiloto/modelo/serial: ______________________________________
[ ] Bateria: química ______ tensão nominal ______ capacidade ______
[ ] Controladores de motor/modelos: _______________________________
[ ] Regulador da Pi/tensão/corrente nominal: ________________________
[ ] Fonte do LiDAR e especificação do fabricante conferidas.
[ ] Proteção, fusível, conectores e bitolas dimensionados para a carga real.
[ ] Parada física acessível e circuito de corte da tração testado.

Não alimentar MID360 ou Pi diretamente pela bateria sem verificar os requisitos de cada equipamento. Não usar a alimentação USB da Cube como fonte da Pi ou do sensor. O diagrama elétrico e os valores de proteção precisam ser definidos conforme o hardware instalado.

## Fixação e orientação

[ ] Pi protegida, ventilada e com cabos presos contra vibração.
[ ] Cube orientada e montada segundo sua configuração de referência.
[ ] LiDAR fixo, campo de visão livre; suporte sem movimento relativo à base.
[ ] Câmera rigidamente fixada ao rover; lente não troca automaticamente.
[ ] Cabos USB/Ethernet com alívio de tração; teste sem folgas nos conectores.
[ ] Bússola afastada de cabos de potência e componentes magnéticos.

Meça o envelope total, incluindo rodas, sensores, suportes e conectores:
Comprimento ______ m   Largura ______ m   Altura ______ m
Folga lateral requerida ______ m   Folga superior ______ m
Referência da base do rover: ______________________________________

## Aceitação

[ ] Ligar/desligar a eletrônica três vezes sem reinício inesperado da Pi.
[ ] Alimentar os atuadores, ainda sem movimento, sem queda da eletrônica.
[ ] Confirmar parada física independente de Wi-Fi, ROS e QGroundControl.

Resultado: [ ] aprovado  [ ] bloqueado  Data/assinatura: ______________
Observações: ____________________________________________________

<!-- page -->
# 4. Backup, rede e conexão da Cube

## Backup antes de modificar

No QGroundControl, exporte os parâmetros reais. Copie o cartão SD, scripts Lua, arquivos de calibração e configurações Docker. Registre a versão/identificador das imagens; não sobrescreva a única cópia válida.

[ ] Parâmetros salvos em: _________________________________________
[ ] Cópia de APM/scripts: __________________________________________
[ ] Configurações da Pi salvas em: __________________________________

## Confirmar a rede atual — terminal do PC

```bash
cd ~/ardupilot/Rover
PI=$(python3 rede/rede_rover.py ssh)
LIDAR=$(python3 rede/rede_rover.py lidar)
ssh "$PI" "ip -4 route get $LIDAR && ping -c 3 $LIDAR"
ssh "$PI" 'ls -l /dev/serial/by-id/'
ssh "$PI" "docker ps --format '{{.Names}} {{.Status}}'"
```

No perfil Rover_docker_1, a rota exclusiva do MID360 (192.168.1.121) sai pela eth0 (192.168.1.50/32). O Samsung (192.168.1.161, HTTP 8080) usa a WLAN. A rede e os endereços ficam em rede/perfil.local.json no PC. O nome Rover-1.local acompanha mudanças de IP na LAN. Consulte tutoriais/rede/REDE_DO_ROVER.md ao trocar de roteador.

## Telemetria — terminal do PC

```bash
ssh rover@Rover-1.local \
  'cd ~/rover_apriltag/telemetria && docker compose up -d link mavros'
```

No QGroundControl: conexão UDP, porta de escuta 14550. Para destino manual, use o IP Wi-Fi atual da Raspberry e a porta 14558. Consulte esse IP com ssh rover@Rover-1.local 'ip -4 -br addr show wlan0'. Esse caminho dá acesso ao veículo físico; não deixar um SITL concorrente na mesma estação de controle durante os ensaios.

Depois de remover/reconectar USB, executar no PC:

```bash
cd ~/ardupilot/Rover
./companion/telemetria/reconectar.sh
```

O serviço link procura a Cube pelo identificador USB persistente e reabre o MAVProxy quando a serial reaparece. Use o script de reconexão para recuperação manual. Não abrir a serial ao mesmo tempo por outro MAVProxy/MAVROS.

[ ] QGC identifica a placa certa, desarmada, e recebe parâmetros.
[ ] Três reconexões USB testadas, com procedimento de recuperação registrado.
Resultado: [ ] aprovado  [ ] bloqueado  Observações: __________________

<!-- page -->
# 5. Firmware, Lua e preparação do autopiloto

## Compatibilidade antes de instalar controle

O perfil opcional mission_manager das seções 9 a 11 consulta DOCK_LOCK. O docking por mapa da seção 8 usa o item de missão informado pelo MAVROS. O parâmetro existe no código local Rover/Parameters.cpp; não presumir que a imagem oficial instalada na Cube o inclua. Ler os parâmetros reais e confirmar presença e comportamento. Se o parâmetro estiver ausente e o objetivo for usar esse gerenciador, confira o modelo da placa antes de preparar e revisar o firmware correspondente. Nunca gravar binário SITL na placa física.

[ ] Firmware físico e target conferidos: ____________________________
[ ] DOCK_LOCK presente e semântica validada: ________________________
[ ] Existe procedimento de recuperação e backup antes de gravar firmware.

## Calibração pelo QGroundControl

[ ] Orientação da placa e acelerômetros calibrados com o rover montado.
[ ] Bússola calibrada e interferência dos motores avaliada.
[ ] Rádio/controle manual, neutros e troca de modos calibrados.
[ ] Monitor de bateria comparado com medição externa confiável.
[ ] GPS/EKF e referência de posição coerentes antes de missão geográfica.
[ ] Failsafes de rádio, enlace e bateria definidos e testados em etapas.

A bancada apresentou Hardware safety switch, 3D Accel calibration needed, Compass not calibrated e Radio failsafe on. Corrigir as causas atuais; não simplesmente remover essas proteções para armar.

## Instalar os scripts certos

Revise Rover/scripts e seu manual antes de copiar. Com suporte a scripting no firmware, habilite SCR_ENABLE e instale os scripts ativos e modules em APM/scripts no SD. Entre os componentes do projeto estão rover-controlallocation.lua, system-start.lua e lidar_odometry.lua. Excluir backups e variantes antigas da pasta ativa; confirmar todos os módulos usados.

[ ] Scripts ativos registrados: ____________________________________
[ ] Nenhum erro de Lua/memória na inicialização ou durante dez minutos.
[ ] Funções dos servos, neutralidade, polaridade e limites revisados.
[ ] Teste de saída pequena confirma lado esquerdo/direito e sentido de ré.

Não carregar nroverobst.param ou nrover_sem_desvio.param integralmente na placa: são arquivos da simulação. Revisar parâmetros por função, com registro do valor antigo e novo.

Referências: ardupilot.org/rover/docs/common-prearm-safety-checks.html
ardupilot.org/dev/docs/common-lua-scripts.html
Resultado: [ ] aprovado  [ ] bloqueado  Assinatura: ___________________

<!-- page -->
# 6. MID360, FAST-LIO e referenciais

## Conferir o fluxo embarcado do MID360

No PC:

```bash
ssh rover@Rover-1.local \
  'systemctl --user status rover-fast-lio.service --no-pager'
ssh rover@Rover-1.local \
  'docker exec rover-mid360 /opt/rover/Rover/companion/entrypoint.sh python /mid360/testar.py --seconds 120'
```

O serviço de usuário inicia driver, adaptador e FAST-LIO no boot. O diagnóstico usa o domínio 21 e localhost da Pi; não esperar que apareça automaticamente no RViz do domínio 20. Salvar resultado e repetir após aquecimento e com a montagem definitiva. Uma nuvem recebida não prova que posição/tempo estejam corretos.

[ ] Nuvens contínuas, aproximadamente 10 Hz; IMU próxima a 200 Hz.
[ ] Sem pausas recorrentes, dados inválidos ou reconexões do sensor.
[ ] Unidades, sinais, timestamps e intervalo entre pontos conferidos.

## Preparar a calibração física

Para o perfil opcional da seção 9, crie hardware.yaml a partir de companion/config/hardware.example.yaml. Medir base_to_imu e lidar_to_imu_translation em metros, lidar_to_imu_rotation como rotação LiDAR → IMU. O sistema usa base ROS FLU: x para frente, y à esquerda, z para cima. Não confundir os eixos com MAVLink NED/FRD.

A implementação atual exige imu_axes_aligned_to_base. Não declarar true para contornar uma montagem desalinhada. Rever o transformador antes de usar essa montagem. Conferir a origem/extrínsecos nativos do MID360 para não aplicar transformação duas vezes.

[ ] Extrínsecos medidos e revisados; hardware.yaml salvo.
[ ] Validated marcado somente depois de conferir medições e eixos.
[ ] Perfil real usa CustomMsg Livox e preserva os tempos por ponto.

## Validar FAST-LIO sem tração

Usar primeiro o procedimento independente em tutoriais/mid360/fast_lio_raspberry. Deixar o sensor parado na inicialização; depois deslocar manualmente um percurso medido. Conferir avanço, esquerda/direita, giro e escala. Retornar ao ponto inicial e medir deriva. Não chamar essa deriva de erro GPS.

Percurso ______ m  Erro final ______ m  Erro angular ______ graus
[ ] O mapa não dobra/duplica paredes nem gira com o veículo parado.
[ ] Transformação base/IMU/LiDAR confirmada no RViz.

Para visualizar a nuvem e a pose no PC, mantenha o serviço embarcado ativo e abra o RViz:
```bash
cd ~/ardupilot/Rover
./mid360/fast_lio_raspberry/visualizar.sh
```
Resultado: [ ] aprovado  [ ] bloqueado  Observações: __________________

<!-- page -->
# 7. Samsung, AprilTag e estação física

## Câmera e calibração

[ ] Samsung rigidamente fixado, alimentação contínua e app sem suspensão.
[ ] Resolução/lente/zoom/orientação iguais na calibração e no docking.
[ ] Impressão do tabuleiro em 100%, quadrados medidos em 25 mm.
[ ] Capturadas 25–40 vistas nítidas, com posições e inclinações variadas.
[ ] Intrínsecos K e distorção D calculados e conferidos em imagens separadas.
[ ] T_base_camera medido e validado; atraso máximo da câmera medido.

Tabuleiro: companion/config/calibracao/tabuleiro_9x6_25mm_A4.pdf. Usar 9 × 6 cantos internos e lado 0,025 m. O tabuleiro foi gerado, mas não existe um calibrador automático completo entregue por este roteiro. Usar ferramenta de calibração OpenCV/ROS compatível com as imagens; registrar a ferramenta, resultados e dados usados.

No arquivo docking_apriltag.yaml, K, D e T_base_camera atuais são exemplos. latency_bound_s precisa de medição, e validated deve permanecer false até concluir a verificação. Detectar ID 0 não valida distância ou pose.

## Preparar a estação real

[ ] AprilTag tag36h11, ID 0, quadrado preto medido: ______ m.
[ ] Papel rígido/plano, impressão sem redimensionamento ou reflexo excessivo.
[ ] Comprimento/largura/altura internos: ______ / ______ / ______ m.
[ ] Ponto final do rover e referência da estação marcados no piso.
Para o perfil mission_manager com cadastro geográfico:
[ ] P4 e P2 medidos a 4 m e 2 m da entrada, no mesmo eixo.
[ ] GPS real cadastrado; removidas coordenadas de container_gravel_plane.
[ ] T_station_tag representa o centro/orientação reais da etiqueta.

Registrar erro admissível: lateral ______ m; longitudinal ______ m; yaw ______ graus.
O orçamento deve caber na folga mecânica: considerar largura do rover, incerteza da pose e margem, não apenas erro de reprojeção. Se GPS não posiciona dentro da área de aquisição visual, aumentar a área livre ou melhorar a referência de aproximação; não reduzir cegamente tolerâncias.

## Conferência visual no PC

```bash
cd ~/ardupilot/Rover
./companion/telemetria/ver_imagem.sh
```

Com o rover parado, conferir poses em distâncias e ângulos conhecidos, incluindo as bordas da entrada. Observar perda de tag, iluminação e atraso. No docking por missão, uma leitura válida identifica a estação enquanto o rover está parado. Após a projeção do destino, o avanço e a frenagem dependem da localização pelo FAST-LIO.

Resultado: [ ] aprovado  [ ] bloqueado  Observações: __________________

<!-- page -->
# 8. Docking por mapa a partir do QGroundControl

## 1 · Cadastrar a estação uma vez, pelo PC

Com o FAST-LIO ativo e o rover parado de frente para a estação, execute no PC:

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh --navegar
```

Abra http://127.0.0.1:8765. Percorra o ambiente para formar o mapa. O mapa conserva as células com retornos estáveis por mais de 10 s. Pare onde a câmera veja o AprilTag e o MID360 veja o fundo e as duas laterais. Em Ao vivo, clique em Calibrar parede do dock. Confira se o contorno verde coincide com a parede do fundo e se a mira rosa fica em frente à tag. Em Salvar mapa por ID, informe o ID impresso e aguarde a confirmação de parede cadastrada. Para a estação 0, a referência é ~/rover_apriltag/docking-xy/mapas/0.xy na Pi. O PC guarda o PLY e o JSON em ~/MapasRover.

## 2 · Conferir sem acionar a tração

Na Raspberry, com o rover parado e a tag visível, use o ID cadastrado:

```bash
docker exec rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh \
  python /opt/mapa/missao_tag.py --verificar 0
```

Confira tag, goal (X,Y), distance e residual, em metros para as medidas espaciais. Esse diagnóstico funciona em MANUAL. Confirme que o caminho direto até a mira está livre. O executor X,Y faz a aproximação sem desvio de obstáculos.

## 3 · Programar e executar a missão

No QGroundControl, em Plan, crie um waypoint de aproximação com visão da estação. Depois dele adicione All commands → Guided enable, com Enable = On (MAVLink 92), como último item. Desmarque o retorno automático ao final, se estiver ativo. Envie a missão, arme o rover e inicie em AUTO.

Ao chegar a esse item, rover-missao-dock confirma a imobilidade pela odometria entre a imagem e a projeção. Uma identificação da tag basta. A Pi abre o mapa desse ID, confirma a parede com o LiDAR e fixa o destino do MID360 sobre o eixo da estação, a 20 cm da parede em X,Y. P2 e P1 ficam a 2,20 m e 1,20 m da parede, respectivamente. Após três registros consecutivos da nuvem, solicita GUIDED. A tag pode sair de vista. O executor usa FAST-LIO e o mapa até parar e confirmar HOLD. Confira separadamente o estado de armamento na tela Fly.

## 4 · Acompanhar, interromper e repetir

Na Pi, acompanhe a identificação no log e a ordem recebida no arquivo de estado:

```bash
docker logs --tail 30 rover-missao-dock
cat ~/rover_apriltag/docking-xy/status.json
```

Se a Cube continuar em AUTO, confira o item ativo, armamento, identificação e mapa com o teste acima. Se já entrou em GUIDED, consulte distance e message no estado da ordem. Para interromper, assuma pelo rádio ou selecione HOLD. Para repetir a mesma missão, recomece em um waypoint anterior ao comando. Registre a distância física no piso ao testar a chegada.

<!-- page -->
# 9. Perfil opcional do gerenciador de missão

Este perfil executa o ciclo por arquivo de missão, com entrada e saída próprias. Para a missão QGC da seção 8 mantenha ativos os serviços embarcados ali descritos. Escolha um único controlador para cada ensaio.

## Organização na Raspberry

Usar uma cópia separada para comissionamento, por exemplo ~/rover_real, com config, data e missions. Preservar ~/rover_companion e ~/rover_apriltag até terminar os ensaios. A imagem com o backend novo é rover-companion:apriltag; a imagem :mavros inclui os serviços de telemetria.

[ ] Copiados e preenchidos: real_apriltag.yaml, hardware.yaml, livox.yaml,
mid360.json, envelope.json, docking_apriltag.yaml e cadastro de estações.
[ ] Diretórios de logs persistentes e espaço livre confirmados.

## Evitar duas conexões na mesma serial

Manter o serviço telemetria/link como dono do USB e telemetria/mavros para QGC. No perfil do gerenciador, configurar mavproxy_master: udpin:127.0.0.1:14600. O MAVProxy interno do stack recebe esse encaminhamento local. Não manter /dev/ttyACM0 como master de ambos.

Antes de ativar esse perfil em comissionamento, estacione e desarme. Encerre o observador missao-dock, o executor docking-xy, o serviço camera e os drivers/FAST-LIO embarcados antes de iniciar os equivalentes do gerenciador, para liberar captura, publicadores e portas. O gerenciador AprilTag faz sua própria captura e publicação de debug.

## Valores que precisam ser conferidos no perfil

- profile: real; hardware_configured somente true depois das etapas anteriores.
- docking_vision_config: /config/docking_apriltag.yaml; no_qr: false.
- calibration_file: /config/hardware.yaml; livox_params: /config/livox.yaml.
- envelope_file: /config/envelope.json; dimensões reais, margem e centro.
- livox_topic: /livox/lidar; imu_topic: /livox/imu; xfer_format: 1 no driver integrado.
- ROS_DOMAIN_ID=20; relógio real. O stack configura ROVER_USE_SIM_TIME=false.
- obstacles: false para ensaio inicial em área livre. Isso não oferece desvio autônomo; validar essa função separadamente antes de ambiente com obstáculos.

## Validar plano sem executar os serviços — na Pi

Após criar ~/rover_real/config e preencher os arquivos:

```bash
cd ~/rover_real
docker run --rm -v "$PWD/config:/config:ro" \
  rover-companion:apriltag python companion/stack.py \
  --config /config/real_apriltag.yaml --check
```

--check apenas imprime o plano e confere partes do perfil; não comprova calibração nem funcionamento físico. Conferir veículo real, ausência de simulate-charge e master UDP local. O gerenciador exige firmware compatível com DOCK_LOCK. Não trocar flags para contornar bloqueios.

Resultado: [ ] aprovado  [ ] bloqueado  Revisor: ______________________

<!-- page -->
# 10. Perfil opcional · Início supervisionado

Execute após conferir a montagem, os sensores e o perfil da seção 9. Propulsão inicialmente isolada; manter possibilidade de parada física. Não iniciar Gazebo/SITL no mesmo fluxo.

## Início integrado — terminal na Raspberry

O comando abaixo usa a pasta ~/rover_real preparada na etapa anterior. Não cria calibrações nem instala firmware. Não tem reinício automático.

```bash
cd ~/rover_real
mkdir -p data missions
docker run --rm --name rover-real --network host --ipc host \
  -e ROS_DOMAIN_ID=20 -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -e ROVER_CONFIG=/config/real_apriltag.yaml \
  -v "$PWD/config:/config:ro" -v "$PWD/data:/data" \
  -v "$PWD/missions:/missions:ro" \
  rover-companion:apriltag stack
```

Mantenha esse terminal aberto para os logs. Link/MAVROS da telemetria devem estar ativos. A serial não é mapeada aqui porque o perfil usa UDP 14600. O stack espera odometria e nuvem recentes antes de iniciar o gerenciador.

## Verificar no PC

```bash
source /opt/ros/jazzy/setup.bash
source ~/ardupilot/Rover/ros2/install/setup.bash
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic echo /mission_manager/status --once
ros2 topic hz /fast_lio/odometry
ros2 topic hz /rover_slam_3d/local_cloud
```

[ ] Status coerente: veículo parado/desarmado, estação correta, sensores recentes.
[ ] Nenhum comando de missão enviado durante a conferência de sensores.

## Ensaios progressivos de atuação

[ ] Rodas contidas: saída pequena, neutro, ré, giro e parada conferidos.
[ ] Área livre: controle manual em baixa velocidade, parada repetível.
[ ] GUIDED supervisionado: avanço curto/recuo sem oscilação ou inversão.
[ ] AUTO: segmento curto e depois curva, sem docking automático ainda.

Definir velocidade de ensaio ______ m/s; distância máxima de parada ______ m.
Não começar com 1,5 m/s ou velocidades herdadas da simulação. Aumentar apenas após medir resposta. Se houver oscilação, ajustar uma variável por vez e registrar antes/depois; não tentar corrigir dinâmica instável com docking.

Resultado: [ ] aprovado  [ ] bloqueado  Observações: __________________

<!-- page -->
# 11. Perfil opcional · Missão por arquivo e saída

Antes da missão integrada, validar aproximação e frenagem em área aberta. O serviço start_file pode iniciar missão e o ciclo automático: não usá-lo como simples carregador de arquivo quando a estação ainda não foi validada.

## Estação sem carga elétrica conectada

[ ] Área livre; dimensões/folgas físicas cabem no envelope configurado.
[ ] Aproximação ao eixo da estação sem contato com as paredes.
[ ] Entrada lenta, parada no alvo e desarmamento confirmados externamente.
[ ] QR antigo não usado como identidade; AprilTag e cadastro reais conferidos.
[ ] Perda de tag/nuvem e atraso levam à resposta de parada prevista.
[ ] Saída de ré testada com área traseira livre; confirmar estratégia atual antes de executar (projeto: 3 m, sem giro forçado).

Executar pelo menos cinco ciclos supervisionados, incluindo desvios laterais e angulares dentro da área validada. Limites devem ser definidos pelas folgas medidas, não pelos resultados de uma única entrada.

Ensaio | erro lateral | erro longitudinal | erro yaw | parada/saída OK
1      | ____________ | _________________ | ________ | _____________
2      | ____________ | _________________ | ________ | _____________
3      | ____________ | _________________ | ________ | _____________
4      | ____________ | _________________ | ________ | _____________
5      | ____________ | _________________ | ________ | _____________

## Enviar arquivo físico depois de aprovar docking

Criar missão com coordenadas do local real. A interface StartMission deve estar instalada no PC. O caminho passado é visto pelo container da Pi, não é o caminho do PC.

```bash
scp /CAMINHO/ABSOLUTO/missao_real.plan \
  rover@Rover-1.local:rover_real/missions/
ros2 service call /mission_manager/start_file \
  rover_mission_interfaces/srv/StartMission \
  "{mission_file: '/missions/missao_real.plan'}"
```

Substituir o caminho de exemplo antes de executar. Solicitação aceita não é missão concluída: acompanhar /mission_manager/status e events.jsonl nos logs persistentes. Se entrar em FALHA, corrigir a causa antes de reconcile; não repetir start indefinidamente.

[ ] Missão curta concluída; aproximação, entrada e desarmamento registrados.
[ ] Nova missão enquanto estacionado testa saída antes de navegar.
Resultado: [ ] aprovado  [ ] bloqueado  Assinatura: ___________________

<!-- page -->
# 12. Recarga real, parada e liberação

## A recarga elétrica ainda requer implementação

O perfil real não deve usar reset artificial de bateria nem simulate-charge. Estacionar/desarmar não demonstra carregamento. O adaptador atual permanece ESTACIONADO após docking físico; integração do carregador e confirmação elétrica ainda precisam ser desenvolvidas e testadas.

[ ] Carregador compatível com química, tensão, corrente e BMS.
[ ] Contatos protegidos; polaridade e proteção contra curto revisadas.
[ ] Confirmação independente de encaixe/contato e corrente de carga.
[ ] Intertravamento impede movimento com contatos energizados.
[ ] Saída exige desligamento do carregador confirmado, não só comando enviado.
[ ] Critérios de carga concluída, temperatura e falha definidos.
[ ] Percentual de bateria validado contra medidas reais, sem sobrescrita simulada.

Não liberar ciclo autônomo de recarga enquanto houver qualquer item pendente.

## Parar o gerenciador opcional (seções 9 a 11)

Se a rede estiver funcionando e o gerenciador responder, solicitar cancelamento e confirmar parada/HOLD. Este serviço não substitui a parada física:

```bash
ros2 service call /mission_manager/cancel std_srvs/srv/Trigger '{}'
ros2 topic echo /mission_manager/status --once
```

Em seguida, confirmar veículo parado/desarmado pelo QGC e observação local. Só então encerrar os processos, mantendo telemetria durante a parada:

```bash
ssh rover@Rover-1.local 'docker stop -t 60 rover-real'
ssh rover@Rover-1.local \
  'cd ~/rover_apriltag/telemetria && docker compose down'
```

Em risco ou perda de comunicação: usar a parada física previamente testada. Encerrar um container não garante que o último comando do autopiloto tenha sido cancelado.

## Liberação por nível

[ ] Nível 1: telemetria e sensores, sem autonomia física.
[ ] Nível 2: navegação física supervisionada e parada validada.
[ ] Nível 3: docking/saída supervisionados repetíveis, sem carga elétrica.
[ ] Nível 4: recarga real e intertravamentos implementados/validados.

Responsável: __________________ Data: __________ Nível liberado: _____
Pendências impeditivas: ___________________________________________
_________________________________________________________________

Documentos de apoio em Rover/tutoriais: mid360/MAPA_WEB.md; rede/REDE_DO_ROVER.md;
telemetria/README.md; docking_apriltag/README.md; mission_manager/TUTORIAL.md;
lua/README.pt-BR.md; mid360/fast_lio_raspberry/README.md.

A VPN pode ser migrada posteriormente conforme o tutorial de rede. Repetir os ensaios de perda de comunicação depois dessa mudança. Este PDF é um roteiro de comissionamento, não um relatório de ensaios físicos realizados.

<!-- page -->
# Anexo · Fluxos de simulação e serviços auxiliares

Use a figura da página 2 para o docking físico por AprilTag. Os fluxos abaixo mostram onde ficam os demais componentes quando cada função é escolhida. As setas indicam o sentido da solicitação ou do vídeo. A telemetria e os resultados dos serviços também retornam ao operador.

![Fluxos de simulação, gerenciador por arquivo, waypoint geográfico e vídeo na LAN](../infograficos/perfis_migracao.svg)

## Três diferenças que afetam a operação

- Bancada. Gazebo também publica os sensores simulados para os nós ROS 2 da Pi. RViz e a chamada do gerenciador ficam no PC. No veículo físico, a Pi recebe os dados diretamente do MID360 e do Samsung.
- Navegação. Ir via AUTO prepara um waypoint geográfico executado pela Cube. O serviço rover-mapa-auto acompanha o último waypoint e aplica seu perfil de curva. No docking por tag, rover-docking-xy acompanha o alvo em metros no mapa FAST-LIO e pede HOLD na chegada.
- Rede e supervisão. O serviço rover-wifi gerencia a preferência de WLAN. O serviço de usuário rover-fast-lio inicia o conjunto Livox no boot, e o link serial vigia a reconexão da Cube. Ferramentas externas podem usar o broker MQTT do PC na porta 1883. Os serviços de docking usam ROS 2, MAVLink e os mapas persistidos na Pi.
