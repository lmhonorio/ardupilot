# AprilTag na imagem ROS 2 e ArduPilot no QGroundControl

A Raspberry `rover@192.168.0.154` executa três serviços Docker separados:

- `camera`: lê o MJPEG do celular, detecta AprilTags e publica JPEG marcado, somente com assinantes. Não atua no rover.
- `link`: MAVProxy é o único processo que abre o USB da Cube; encaminha MAVLink para MAVROS e disponibiliza outro link UDP local.
- `mavros`: fornece tópicos/serviços ROS 2 e encaminha MAVLink ao QGroundControl.

```text
Celular HTTP → detector AprilTag → /docking/debug/image/compressed → PC
Cube USB ↔ MAVProxy ↔ MAVROS ↔ QGroundControl (UDP 14550)
                  ↔ UDP local 14600 (reservado para gerenciador)
```

## Instalar ou atualizar pelo PC

A imagem base `rover-companion:jazzy` deve existir na Raspberry.

```bash
cd ~/ardupilot/Rover
./companion/telemetria/deploy.sh
```

O arquivo existente de calibração na Raspberry é preservado. A instalação não arma o veículo, envia missão nem inicia o docking. Os três serviços reiniciam com o Docker após reboot; `docker compose down` desativa essa inicialização até o próximo `up -d`.

## Ver a imagem neste PC

```bash
cd ~/ardupilot/Rover
./companion/telemetria/ver_imagem.sh
```

O script abre uma nova janela RViz no domínio **20**, com o display Image
já configurado para `/docking/debug/image/compressed` e QoS Best Effort.
No RViz Jazzy instalado aqui, o transporte é escolhido pelo sufixo
`/compressed` do tópico. Não selecione apenas o tópico base nem procure uma
opção separada de Transport Hint. Uma janela RViz que já estava aberta no
domínio 0 não muda de domínio ao exportar variáveis em outro terminal.

Verde: ID cadastrado; laranja: outro ID. A identificação pode ser visualizada
sem calibração, mas isso não habilita pose métrica nem docking.

Para verificar recepção por linha de comando:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic hz /docking/debug/image/compressed
```

A imagem usada no controle mantém a resolução original. A visualização tem
largura máxima de 640 px, qualidade JPEG 75 e limite 5 Hz; a frequência real
depende da câmera e rede. O primeiro assinante da imagem ou dos cantos de uma tag ativa o MJPEG. Quando sai o último assinante, a Raspberry fecha a captura e pede para desligar se o celular informar zero clientes. Feche o RViz ou interrompa também os comandos `ros2 topic hz/echo` que assinam esses tópicos.

## QGroundControl neste ou em outro PC

Abra QGroundControl e habilite conexão automática UDP, porta 14550. O endereço padrão usa broadcast até descobrir o primeiro GCS; depois se fixa nesse cliente. Para mudar de computador, reinicie `mavros` ou escolha um destino explícito:

```bash
ssh rover@192.168.0.154
cd ~/rover_apriltag/telemetria
# Substitua pelo IP do computador que executa QGroundControl:
GCS_URL='udp://:14558@192.168.0.161:14550' docker compose up -d mavros
```

Para persistir, grave `GCS_URL=udp://:14558@192.168.0.161:14550` no arquivo `.env` desse diretório. Alternativamente, configure uma conexão UDP manual no QGroundControl apontando para `192.168.0.154:14558`. Não se trata de um servidor TCP. Broadcast pode ser bloqueado pelo isolamento Wi-Fi do roteador; nesse caso use unicast.

A conexão dá ao QGroundControl acesso normal à placa, inclusive comandos. Use em rede confiável. Não é necessário ROS no computador que usa apenas QGroundControl.

## Iniciar, consultar e parar

Execute no PC:

```bash
ssh rover@192.168.0.154 'cd ~/rover_apriltag/telemetria && docker compose up -d'
ssh rover@192.168.0.154 'cd ~/rover_apriltag/telemetria && docker compose ps'
ssh rover@192.168.0.154 'cd ~/rover_apriltag/telemetria && docker compose logs --tail=50 mavros camera link'
# Parar todos os três serviços:
ssh rover@192.168.0.154 'cd ~/rover_apriltag/telemetria && docker compose down'
```

## Configuração e convivência com docking

Na Raspberry: `~/rover_apriltag/config/docking_apriltag.yaml`. Ajuste `camera.url` ao mudar a rede. Parâmetros opcionais:

```yaml
debug_image:
  topic: /docking/debug/image/compressed
  width: 640
  hz: 5
  jpeg_quality: 75
```

Reinicie `camera` depois de editar. Os valores padrão acima também funcionam se o bloco não existir.

O gerenciador com backend AprilTag agora reutiliza suas detecções para publicar o mesmo tópico, em uma thread separada com fila de uma imagem. Antes de iniciar esse gerenciador, pare o serviço independente `camera` para evitar dois detectores/publicadores. No gerenciador, há imagem marcada quando a percepção de uma estação está ativa. O timestamp é de processamento, não exposição; não use esse tópico de debug para fusão de sensores.

Não inicie outro MAVProxy diretamente no mesmo USB. Para uma futura execução do gerenciador físico junto desses serviços, seu perfil deve usar `mavproxy_master: udpin:127.0.0.1:14600`; o MAVProxy da telemetria continua dono da serial. Isso não comissiona automaticamente o rover: calibração, geometria, hardware e carregador precisam ser configurados. O perfil de simulação não foi alterado.

Referência do encaminhamento: https://github.com/mavlink/mavros/blob/ros2/docs/connection_urls.md

## Validação realizada em 18/11/2026

- 9 testes do detector/calibração/câmera passaram no build ARM64 da Raspberry.
- 4 testes locais passaram: JPEG/dimensionamento/fila/assinantes e integração do backend com o gerenciador.
- Imagem real do celular recebida na Raspberry e publicada por DDS até este PC: 45 imagens em uma janela de 20 s; 640 × 640; cerca de 50 kB/JPEG. AprilTag ID 0 identificado e marcado em verde. Houve timeout inicial do celular e recuperação automática. Frequência observada de aproximadamente 2,24 Hz nesta janela, abaixo do limite de 5 Hz.
- MAVROS identificou a Cube Orange+ com ArduRover 4.7.2 e recebeu HEARTBEAT.
- `/mavros/state` recebido no PC: `connected: true`, `armed: false`, `mode: HOLD`.
- Pacote MAVLink 2 recebido no PC na porta 14550, origem `192.168.0.155:14558`.
- Nenhuma missão, comando de movimento ou armamento foi enviado. A placa indica pendências de calibração de acelerômetro/bússola, rádio e chave de segurança; essas pendências não impedem a visualização de telemetria.
- Docking físico continua dependente de calibração e comissionamento. Não foi validado movimento físico neste teste.
- Teste bidirecional pela rede: o PC solicitou a leitura do parâmetro de índice 0 via `192.168.0.155:14558` e recebeu `FORMAT_VERSION=16`, total de 935 parâmetros. Nenhum parâmetro foi alterado. O teste inicial pelo nome `SYSID_THISMAV` não respondeu; a leitura por índice confirmou o caminho de ida e volta. MAVROS reiniciado após o teste para liberar novamente a descoberta do QGroundControl.

## Reconexão automática da Cube

O serviço Docker `link` inicia com a Raspberry e pode aguardar a placa mesmo com o USB desconectado. Configure `ARDUPILOT_DEVICE` em `~/rover_apriltag/telemetria/.env` na Raspberry com o caminho da interface principal da Cube em `/dev/serial/by-id/` (final `-if00`). Esse nome acompanha a placa quando o Linux troca o número de `ttyACM`. Ao substituir a placa física, atualize esse identificador e aplique com `docker compose up -d link` nesse diretório.

O supervisor verifica a presença da serial e escuta uma saída MAVLink local exclusiva. Aguarda até 30 segundos pelo primeiro heartbeat. Se o USB mudar, o MAVProxy encerrar ou o heartbeat da APM ficar ausente por 10 segundos depois de conectado, ele fecha o processo antigo e tenta novamente após 2 segundos. Enquanto o cabo estiver fora, verifica a presença do dispositivo a cada segundo.

Para acompanhar pelo desktop:

```bash
ssh rover@192.168.0.154 'cd ~/rover_apriltag/telemetria && docker compose logs -f --tail=30 link'
```

A mensagem `HEARTBEAT confirmado da APM` confirma a recuperação da telemetria na Raspberry. Ctrl+C fecha a leitura do log. Neste desktop, o QGroundControl usa um link UDP manual para `192.168.0.154:14558`.
