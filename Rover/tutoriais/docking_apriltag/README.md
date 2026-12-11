# Docking com LiDAR + AprilTag e câmera MJPEG na Raspberry

Implementação: **18/11/2026**. O backend novo integra a identificação AprilTag
à percepção do **Mission Manager**, utilizada tanto na entrada quanto na saída.
A câmera é lida diretamente por HTTP na Raspberry; não precisa passar pelo
servidor RTSP ou MQTT do PC.

**Situação da entrega:** imagem `rover-companion:apriltag` instalada na Raspberry
`rover@192.168.0.155`; testes ARM64 aprovados e câmera MJPEG acessada de dentro
do container (172 imagens em 20 segundos no primeiro ensaio). Nenhum AprilTag
estava visível. Não foi executada manobra no rover real: faltam calibração da
câmera/montagem e levantamento físico da estação.

## Arquitetura

```mermaid
flowchart LR
  C[Celular: HTTP MJPEG] -->|stream.mjpg| V[Pi: leitura e AprilTag]
  CFG[YAML: URL, calibracao, estacoes e tags] --> V
  L[MID360 / FAST-LIO] --> P[Pi: percepcao LiDAR]
  V --> F[Identidade e fusao com verificacoes]
  P --> F
  F --> M[Mission Manager: entrada e saida]
  M <-->|MAVProxy / MAVLink| A[ArduPilot e Lua]
```

O fluxo integrado preserva GUIDED, controle de alinhamento, verificação de espaço
com LiDAR, parada/desarmamento ao concluir entrada e saída de ré de 3 m sem giro
obrigatório. O AprilTag identifica a estação e fornece pose métrica; ele não
substitui os controles de perda de telemetria, geometria e colisão já existentes.
Não há alteração automática de parâmetros no veículo pelo diagnóstico/instalador.

## Arquivo único de câmera e cadastro

[Configuração](../../companion/config/docking_apriltag.yaml):
`Rover/companion/config/docking_apriltag.yaml`.

| Campo | Como preencher |
| --- | --- |
| `camera.url` | URL completa, no perfil atual `http://192.168.1.161:8080/stream.mjpg` |
| `family` | Família impressa, inicialmente exemplo `tag36h11` |
| `camera.width`, `height` | Resolução efetiva; observada 1088 × 1088 |
| `camera.K`, `D` | Intrínsecos e distorção medidos na mesma resolução, orientação, lente, zoom e recorte |
| `camera.T_base_camera` | Transformação óptica da câmera para a base do rover, medida com câmera fixa |
| `camera.latency_bound_s` | Limite superior medido do atraso captura/codificação/rede, inicialmente `null` |
| `stations[].name` | Identificação única da estação |
| `approach_gps_4m`, `approach_gps_2m` | GPS dos dois pontos externos alinhados com a entrada, a 4 m e 2 m dela |
| `dimensions_m` | Comprimento, largura e altura livres internos |
| `tags[].id` | ID numérico AprilTag, único no cadastro |
| `tags[].size_m` | Lado do quadrado preto impresso, em metros; exclui a margem branca |
| `tags[].T_station_tag` | Localização e orientação da tag relativamente ao alvo da estação |
| `validated` | Manter `false` até medir e conferir todos os valores de câmera, tags e estação |

Para mudar de rede, altere `camera.url`. Se mudar o IP da Raspberry, altere também
`ROVER_REMOTE` nas chamadas SSH. Se mudar câmera, orientação, zoom, resolução ou
posição da montagem, é necessário rever a calibração, não apenas a URL.

Os valores numéricos de K/D e extrínsecos no arquivo são **exemplos**. Os GPS são
do cenário antigo de simulação, não uma estação física cadastrada em campo.
A primeira estação recebeu **tag36h11, ID 0, quadrado preto de 0,16 m**.
Arquivos para impressão: [PDF A4](../../companion/config/apriltags/tag36h11_0_A4.pdf)
e [PNG](../../companion/config/apriltags/tag36h11_0.png). Imprima o PDF a **100%**,
sem ajustar à página, e confira os **160 mm** com régua. A posição física da tag
no YAML ainda deve ser medida; o cadastro atual a coloca no fundo da estação.
É possível cadastrar várias estações e várias tags por estação. Observações de
tags de outra estação não autorizam a manobra da estação selecionada.

### Convenção de coordenadas

Todas as transformações são matrizes rígidas 4×4; `T_A_B` transforma coordenadas
do referencial B para A (`p_A = T_A_B * p_B`). Translações em metros.

- Base do rover: **FLU**, X à frente, Y à esquerda, Z para cima.
- Câmera óptica: X à direita da imagem, Y para baixo, Z para a frente da lente.
- Estação: origem no ponto desejado da base do rover ao estacionar; X no sentido
  de entrada, Y à esquerda de quem entra, Z para cima. Coordenadas GPS do alvo
  são calculadas pelos pontos de aproximação e comprimento interno.
- Tag: origem no centro do quadrado; X à direita da impressão, Y para cima,
  Z saindo da face impressa. A orientação de impressão corresponde ao ID detectado.

O exemplo põe a tag no fundo, a X=0,5 m, Y=0, Z=0,5 m em relação ao alvo. A matriz
orienta sua face para a entrada. Isso deve ser substituído pela montagem medida.
A composição é `T_base_station = T_base_camera * T_camera_tag * inverse(T_station_tag)`.
O adaptador entrega `forward`, `right` e `normal_yaw` na convenção já esperada pelo
controle do projeto; o usuário não precisa inverter sinais no YAML.

## Instalar no Docker da Raspberry

Para instalar novamente ou atualizar, execute no PC:

```bash
cd ~/ardupilot/Rover
ROVER_REMOTE=rover@192.168.0.155 ./companion/apriltag/deploy.sh
```

O instalador:

1. Envia somente os módulos/arquivos necessários para `~/rover_apriltag/source`.
2. Constrói `rover-companion:apriltag` sobre a imagem ARM64 já instalada
   `rover-companion:jazzy`, sem recompilar FAST-LIO ou Livox.
3. Executa os testes do módulo durante a construção da imagem.
4. Copia os YAML de exemplo apenas se ainda não existirem no destino.
5. Executa diagnóstico de câmera por 20 s, **sem conectar MAVLink ou mover o rover**.

A imagem base precisa existir na Pi. A instalação não substitui a tag `:jazzy`,
não altera a simulação e não inicia a pilha de controle. A imagem derivada contém
os módulos novos do gerenciador e o supervisor atualizado.

Na Raspberry, edite:

```bash
nano ~/rover_apriltag/config/docking_apriltag.yaml
```

Repita o diagnóstico:

```bash
cd ~/rover_apriltag
docker compose run --rm diagnostic
```

Para exigir uma tag cadastrada visível:

```bash
cd ~/rover_apriltag
docker compose run --rm diagnostic python -m docking_apriltag.diagnostico \
  --config /config/docking_apriltag.yaml --seconds 20 --require-tag
```

O resultado informa imagens recebidas, IDs detectados, IDs cadastrados observados,
calibração validada e erros. **Receber imagem não é confirmar uma tag ou a pose.**
Com `validated: false`, o diagnóstico detecta IDs, mas não apresenta pose métrica
como se estivesse calibrada. Não exige ROS camera_info nem juntas pan/tilt.

O Docker abre a URL diretamente da Pi: o celular deve permitir acesso a partir
dela, sem isolamento de clientes no Wi-Fi. A câmera deve estar rigidamente
montada no rover; um celular segurado à mão invalida os extrínsecos.

## Gerar uma tag de exemplo

No PC:

```bash
cd ~/ardupilot/Rover
PYTHONPATH=python /usr/bin/python3 -m docking_apriltag.gerar_tag \
  --config companion/config/docking_apriltag.yaml --id 0 --output /tmp/tag0.png \
  --pdf /tmp/tag0_A4.pdf
```

Imprima o quadrado **preto** com o tamanho cadastrado, sem redimensionamento
inadvertido. Preserve margem branca. A rotina informa o tamanho total incluindo
a margem. Para uso real, confirme família/ID e meça a impressão final.

## Ativar no gerenciador integrado após calibração

Este passo depende do comissionamento do rover real já previsto no projeto:
USB/UART, MAVProxy, IMU/LiDAR, relógio real, envelope e dispositivos de recarga.
A criação da imagem não confirma esses requisitos. Não altere
`hardware_configured: false` apenas para ignorar um erro.

O novo perfil de exemplo é `companion/config/real_apriltag.yaml`, derivado do
perfil real existente. Ele seleciona:

```yaml
docking_vision_config: /config/docking_apriltag.yaml
```

No diretório da pilha integrada da Pi (`~/rover_companion`, na instalação atual),
coloque o YAML **calibrado** em `config/docking_apriltag.yaml`, e uma cópia do
perfil real já comissionado como `config/real_apriltag.yaml`, adicionando a chave
acima. Use o diretório realmente montado em `/config` caso tenha sido personalizado.
O cadastro deste YAML substitui `--estacoes` para esse backend.

Crie `compose.apriltag.yaml` ao lado do Compose integrado:

```yaml
services:
  companion:
    image: rover-companion:apriltag
    environment:
      ROVER_CONFIG: /config/real_apriltag.yaml
```

Então, na Pi, com a configuração real validada:

```bash
cd ~/rover_companion
docker compose -f compose.yaml -f compose.apriltag.yaml up -d
docker compose -f compose.yaml -f compose.apriltag.yaml logs -f
```

Essa chamada inicia a pilha integrada real: não execute em paralelo o teste
independente do MID360 ou outro controlador de docking usando o mesmo sensor/rover.
A opção seleciona AprilTag e não inicia o decodificador QR. O supervisor adiciona
`--vision-config /config/docking_apriltag.yaml` ao gerenciador; não combina com
`--no-qr`. É necessário `use_sim_time=false` para essa câmera física.

O gerenciador mantém as interfaces ROS 2 de início de missão, docking,
reconciliação e cancelamento existentes. O estado da percepção visual aparece
em `lidar_diagnostic.visual` dentro de `/mission_manager/status`.

Os scripts experimentais `python/docking/entrar_container.py` e
`sair_container.py` continuam como implementação QR antiga. **Para o sistema
novo, use o Mission Manager com o perfil AprilTag**, incluindo sua entrada e
saída integradas. Não dispare ambos os controladores.

## Como é feita a fusão

- LiDAR continua obrigatório, com controle de idade, RMS e quantidade de pontos.
- A identidade deve corresponder a uma tag cadastrada na estação selecionada;
  ausência ou expiração impede obter a pose necessária à manobra.
- A pose usa tamanho real, intrínsecos/distorção, extrínsecos e posição cadastrada
  da tag. Tags pequenas, ambiguidade planar, erro de reprojeção e discordância
  entre tags ou com LiDAR são rejeitados.
- Durante movimento, a referência métrica continua no LiDAR. A imagem serve para
  identificação/verificação; não se mistura uma pose visual atrasada ao comando.
- Após permanecer parado durante o limite de atraso medido mais 0,3 s, a correção
  visual é aceita apenas com épocas próximas e concordância geométrica. Peso
  máximo 15%, correção limitada a 1,5 cm por eixo e 0,5 grau por observação.
- Perda visual durante entrada/saída faz o controle parar e aguardar recuperação
  conforme os timeouts existentes; não há avanço cego usando somente imagem antiga.

O HTTP MJPEG atual não fornece timestamp de exposição verificado. O limite
`latency_bound_s` precisa ser medido e revisto se rede/encoder mudarem; idade de
recepção sozinha não comprova latência de captura. Para fusão contínua em movimento,
será necessária câmera com timestamps sincronizados e compensação de movimento.
A implementação não promete precisão de docking antes de ensaio físico calibrado.

## Encerrar

O diagnóstico termina sozinho. Ctrl+C também o encerra.
Para parar a pilha integrada ativada com esse perfil:

```bash
cd ~/rover_companion
docker compose -f compose.yaml -f compose.apriltag.yaml down
```

## Testes e limites da validação

Veja [RESULTADOS_TESTES.md](RESULTADOS_TESTES.md).
Referências: [OpenCV e marcadores](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html),
[pose/calibração](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).

## Comando de docking físico pelo AprilTag

Mantenha o servidor HTTP do aplicativo disponível. Inclua **Start video capture** antes da identificação AprilTag e **Stop video capture** depois que a imagem deixar de ser necessária. O leitor usa o MJPEG já habilitado e aguarda durante uma interrupção. [Comandos MAVLink do Samsung](../rtsp/README.md#samsung-mjpeg-no-qgroundcontrol-sem-ros)

A câmera e o controlador compartilham um único leitor da imagem na Raspberry. O detector publica os quatro cantos do ID selecionado em `/docking/apriltag_<id>/pixels` no domínio 20. A Raspberry associa esses cantos a uma varredura recente de `/mid360/points`, seleciona os retornos projetados dentro do marcador e ajusta o plano. A câmera identifica a tag; a distância vem da nuvem. O comando exige calibração para associar pixels e raios do MID360. O controlador usa o mapa e a odometria do FAST-LIO no domínio 21 da mesma Raspberry. O PC dispara o comando por SSH e mostra o resultado. O MAVROS transmite velocidades e pedidos de modo à Cube.

Nesta montagem foi observado **tag36h11, ID 0**. A meta é colocar o **centro de medição do MID360** a 0,20 m do plano impresso, sobre o eixo de entrada. A tolerância de conclusão é ±1,5 cm na distância, ±2,5 cm no desvio lateral e ±3° no rumo. São tolerâncias sobre as medições; a precisão física depende da calibração.

No arquivo `~/rover_apriltag/config/docking_apriltag.yaml` da Raspberry, registre as medidas reais da câmera, da tag e do vão da estação. Preencha também `docking.lidar_in_base_m` (XYZ do centro do MID360 na mesma base FLU da câmera), `floor_z_m` (Z do piso no mapa corrigido) e `protected_height_m` (altura total protegida acima do piso). O planejador usa o raio de 0,60 m do rover. A entrada informada de 0,50 m não comporta o diâmetro de proteção de 1,20 m. A grade de 15 cm ainda acrescenta margem de discretização. A meta de 0,20 m também coloca a parede de fundo dentro do raio de 0,60 m. O comando recusa essa geometria antes de solicitar GUIDED.

No **desktop**, para conferir os pré-requisitos com o rover armado em qualquer modo inicial, inclusive MANUAL:

```bash
cd ~/ardupilot/Rover
./companion/telemetria/dock.sh 0 --verificar
```

Com a estação visível, espaço livre e cadastro físico validado, execute um novo pedido:

```bash
cd ~/ardupilot/Rover
./companion/telemetria/dock.sh 0
```

O pedido exige o rover armado, três observações consistentes do ID, mapa e odometria recentes e caminho pelo piso observado. Se a Cube já estiver em GUIDED, a Raspberry usa o modo atual. Nos demais modos, solicita GUIDED uma vez e aguarda a confirmação antes de comandar velocidades. O A* contorna obstáculos na aproximação externa. No corredor final, o controlador verifica a folga em linha reta e a identificação do AprilTag e o plano medido pelo LiDAR a cada avanço. Uma obstrução ou perda de medida na entrada interrompe a manobra. A parada exige medidas sucessivas dentro da tolerância e odometria estacionária; ao terminar, o controlador pede HOLD.

O rover desarmado recusa o pedido. Desarmar durante a manobra encerra o docking; se a Cube continuar em GUIDED e desarmada, a Raspberry solicita HOLD. Rearmar exige um novo pedido de docking. Sair de GUIDED pelo rádio durante o controle também encerra o pedido e preserva o modo escolhido. Não use simultaneamente o controle de destino do mapa web ou outro controlador de GUIDED. Com a calibração de exemplo, o comando recusa movimento.
