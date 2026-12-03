# Histórico de versões do rover

## 03/12/2026 · Docking em três etapas e seleção do melhor GPS no MAVROS

**Commit** `feat(rover): alinha o docking em três etapas e seleciona o melhor GPS`

**Revisão de base** `7b9b8c1300` na branch `roverCitenel`.

### Mudanças para o operador

- **Entrada no dock.** Quando a missão em AUTO chega ao item final de docking, a Raspberry identifica o AprilTag e carrega o mapa da estação. Em cada carga, projeta dois pontos sobre a reta que parte da tag e passa pelo destino, no lado da entrada. Em GUIDED, o rover visita o ponto a 5 m do destino, passa pelo de 3 m e segue até o ponto de recarga. Ao parar, a Cube confirma HOLD. O botão **Ir até o AprilTag** usa a mesma sequência. A interface mostra os pontos de aproximação e a etapa em execução. [Operação pelo mapa e pelo QGroundControl](mid360/MAPA_WEB.md)
- **Home no destino.** Durante a navegação por FAST-LIO, a Pi solicita à Cube que defina o Home no ponto final e confere a resposta em `HOME_POSITION`. Usa as coordenadas geográficas cadastradas ou projeta o ponto a partir do fix, do rumo e da pose atuais. Isso permite acompanhar a distância no QGroundControl e muda o destino de RTL. Sem referência geográfica, o aplicativo mostra a distância em X,Y e a navegação continua pelo mapa.
- **Seleção de GPS.** O MAVROS compara as amostras recentes de GPS1 e GPS2 por tipo de fix, precisão horizontal, HDOP e número de satélites. Os tópicos de posição bruta e contagem de satélites acompanham o receptor escolhido, identificado em `/mavros/global_position/raw/receiver`. A posição global é a estimativa da Cube.
- **Cadastro e retomada do mapa.** O mapa por ID guarda o ponto de recarga X,Y mesmo sem GPS e registra o motivo da ausência das coordenadas geográficas. Uma ordem X,Y avulsa preserva o cadastro da estação. O aplicativo pode retomar uma cópia recente da coleta quando confirma a mesma sessão FAST-LIO e montagem. O raio mínimo de aquisição passou de 60 cm para 50 cm.

### Verificação desta versão

| Ambiente | Resultado |
| --- | --- |
| Testes automatizados no PC | 61 aprovados antes do commit. Foram 43 na suíte do mapa web, 14 de docking AprilTag/MJPEG e 4 de integração AprilTag. O teste cinemático do mapa percorreu as três etapas a partir de quatro poses iniciais. |
| ArduRover SITL | O simulador confirmou em `HOME_POSITION` as coordenadas enviadas para o destino. |
| MAVROS com dois receptores simulados | Selecionou o GPS2 com fix 3D, trocou para o GPS1 com RTK, voltou ao GPS2 ao perder o GPS1 e indicou ausência de fix ao perder ambos. |
| Raspberry e Cube físicas | Em HOLD, o GPS1 informou zero satélites e o MAVROS publicou os 23 satélites do GPS2 com fix 3D. A precisão da parada e do alinhamento após o percurso em três etapas ainda precisa ser medida no rover em movimento. |

## 03/12/2026 · `7b9b8c1300` · Docking por mapa e câmera Samsung sob demanda

**Base de comparação.** O commit `00432c514f`, de 13/11/2026, já continha a aquisição do MID360 físico, o FAST-LIO na Raspberry e o gerenciador de missões.

**Estágio.** A aquisição de vídeo sob demanda foi implantada no PC e na Raspberry Pi 5 e testada com o Samsung. O docking por mapa concluiu a sequência de modos em simulação. No rover físico, a identificação da estação e a localização do destino foram verificadas com o veículo parado. A repetibilidade da chegada e a recarga elétrica continuam em comissionamento.

### O que mudou para o operador

| Componente | Mudança desde a base e efeito na operação |
| --- | --- |
| Mapa e MID360 | O serviço de boot inicia o driver, o adaptador e o FAST-LIO na Pi. No PC, o mapa web recebe pose e nuvem por SSH, mostra o caminho percorrido e conserva células com retornos estáveis por mais de 10 s. O operador calibra a parede do fundo, confere o contorno na nuvem e salva o mapa pelo ID da estação. A referência fica persistida na Pi para uso em outras missões. [Operação do mapa](mid360/MAPA_WEB.md) |
| Missão pelo QGroundControl | O operador acrescenta **Guided enable = On** (MAVLink 92) depois do waypoint de aproximação, como último item. Com a Cube armada em AUTO e o rover parado, a Pi identifica a tag, abre o mapa correspondente e confirma a parede com o MID360. Fixa o destino X,Y a 50 cm do centro da parede na direção do rover. Depois de confirmar a localização, solicita GUIDED, comanda avanço e giro pelo MAVROS e solicita HOLD ao parar. A condução usa o FAST-LIO e o mapa. O PC pode ser desligado após o envio da missão. Esse percurso direto requer caminho livre. [Manual de migração, seção 8](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |
| Gerenciador por arquivo | O perfil físico ganhou uma opção de percepção por AprilTag e MJPEG, com cadastro de estação, verificação de identidade e parâmetros de calibração. Esse gerenciador tem seu próprio ciclo de entrada e saída. No fluxo de missão pelo QGroundControl descrito acima, quem observa o item 92 e entrega o destino ao executor é o serviço embarcado `rover-missao-dock`. [Perfis e arquitetura](companion/MIGRACAO_BANCADA_ROVER_REAL.pdf) |
| Rede e telemetria | O perfil de rede reúne os endereços do Samsung, da Pi, do MID360 e do PC. O LiDAR usa Ethernet direta e o celular usa Wi-Fi. A Pi acompanha a disponibilidade das redes cadastradas e a reconexão USB da Cube. O QGroundControl recebe MAVLink no PC pela porta UDP 14550. A folha de consulta reúne endereços, portas e comandos de diagnóstico. [Rede do rover](rede/REDE_DO_ROVER.md) · [Cheat sheet](CHEAT_SHEET.pdf) |

### Mudança mais recente · Ciclo de uso da câmera

Antes, o serviço de imagem abria o MJPEG ao iniciar e o conversor RTSP tentava ler o Samsung continuamente. Agora o aplicativo do telefone pode manter o servidor HTTP disponível com a transmissão desligada.

1. **Aquisição.** Quando o docking, a calibração do mapa ou um diagnóstico pede imagem, o leitor consulta `GET /mjpeg/status`. Se necessário, envia `POST /mjpeg/on` e abre `/stream.mjpg` no mesmo host e porta. O publicador ROS da Pi também atende assinantes da imagem marcada ou dos cantos da tag. [Leitor MJPEG](../python/docking_apriltag/camera.py) · [Publicador ROS](../python/docking_apriltag/publicar_imagem.py)
2. **Visualização no QGroundControl.** O primeiro leitor do caminho RTSP `/samsung` inicia o FFmpeg no PC. Os leitores seguintes compartilham a captura. Ao sair o último leitor RTSP, o MediaMTX aguarda dois segundos e encerra o conversor. [Configuração do MediaMTX](../rtsp/mediamtx.yml)
3. **Liberação.** O consumidor fecha a própria conexão e consulta a contagem de clientes no telefone. Com zero clientes, pede `POST /mjpeg/off`. Assim o operador pode fechar o vídeo no PC enquanto a Raspberry ainda lê a câmera. No docking por mapa, depois de fixar o destino, a missão pode prosseguir com a câmera desligada. [Conversor do PC](../rtsp/converter.sh)

### Resultados e limites conhecidos

Na geração do mapa web, cada varredura passou a descartar retornos com distância horizontal inferior a 60 cm do MID360, antes de contar a estabilidade das células. O corte acompanha a pose de aquisição e vale também para o PLY, o mapa enviado à Pi e a nuvem acumulada publicada pelo aplicativo. O teste de regressão cobre sensor deslocado da IMU, retorno elevado, limite de 60 cm e deslocamento do veículo. Os 37 testes da suíte do mapa passaram. Em cinco varreduras reais, o filtro descartou de 122 a 136 retornos internos por varredura. Nenhum deles entrou no mapa de teste.

| Verificação | Resultado registrado |
| --- | --- |
| Testes automatizados no ensaio da câmera | 54 aprovados. São 14 do módulo AprilTag/MJPEG, 4 de integração e imagem AprilTag e 36 do mapa web, localização e ordens X,Y. O teste de dois leitores verifica que o primeiro pode fechar e que o último desliga o servidor. [Teste do ciclo da câmera](../python/docking_apriltag/tests/test_camera_power.py) |
| Samsung, PC e Pi físicos · 03/12 | O PC recebeu MJPEG a 1088 × 1088 e RTSP a 640 × 640. O telefone informou dois clientes simultâneos. Após fechar o leitor do PC, restou um cliente na Pi. Ao terminar a leitura da Pi, o telefone informou `enabled: false` e `clients: 0`. Um assinante ROS recebeu a imagem JPEG marcada. O ensaio verificou a liberação do stream. O ganho de autonomia da bateria ainda precisa ser medido. |
| Docking com Cube e sensores emulados · 01/12 | Duas execuções, cada uma com uma única imagem, com atrasos de 0,9 s e 3 s. Ambas concluíram AUTO → GUIDED → HOLD com erro final estimado de aproximadamente 2 cm. [Registro no manual](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |
| Docking físico | Com a Cube em MANUAL e o rover imóvel, a Pi identificou o ID 0 e localizou o alvo a 4,66 m. O resíduo de 3,5 cm mede o ajuste entre nuvens. Também houve tentativa interrompida com a mensagem `Rumo incompatível perto do dock`. Falta repetir a aproximação física com diferentes posições iniciais e medir, no piso, a posição e o rumo após HOLD. |
| Recarga | O gerenciador dispõe de recarga simulada no SITL. Para aprovar a recarga física, ainda faltam confirmação de contato, medição de corrente e validação do intertravamento antes da saída. [Critérios de liberação](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |

### Como reproduzir as suítes de testes

No PC com ROS 2 Jazzy e as dependências Python do projeto, execute em um terminal Bash. Essas suítes usam dados de teste e um servidor HTTP local para exercitar o ciclo da câmera.

```bash
cd ~/ardupilot/Rover
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/python:$PWD/mid360/mapa_web:$PYTHONPATH"
/usr/bin/python3 -m unittest discover -s python/docking_apriltag/tests
/usr/bin/python3 -m unittest discover -s python/tests -p 'test_apriltag*'
/usr/bin/python3 -m unittest discover -s mid360/mapa_web
```

## Como registrar os próximos commits

Acrescente a entrada mais nova no topo com a data, o título e a revisão de base. Descreva o comportamento anterior, a mudança observável e os componentes envolvidos. Registre separadamente o que passou em teste automatizado, em simulação e no veículo físico, incluindo falhas e medidas. Na entrada seguinte, o hash já existente pode identificar o commit anterior sem exigir que um commit contenha o próprio hash.
