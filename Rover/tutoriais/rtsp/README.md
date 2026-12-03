# Servidor RTSP no PC

Instalado em **17/11/2026**: MediaMTX v1.21.4 em Docker (`rover-rtsp`).
Configuração e comandos em `Rover/rtsp/`. A imagem está fixada por digest.

| Campo | Valor |
| --- | --- |
| Host na LAN | `192.168.1.186` (endereço atual do PC) |
| Porta | `9001/TCP` |
| Transporte RTP | TCP intercalado na conexão RTSP |
| Usuário/senha | Não exigidos |
| Exemplo de URL | `rtsp://192.168.1.186:9001/mqtt` |
| Reinício | Automático com Docker, salvo se parado explicitamente |

Quem alcança a porta pode publicar e ler os streams. Não há TLS nem gravação.
Não foram alterados MQTT, RTMP do dashboard, ROS ou os serviços da Raspberry.
Somente a porta 9001 deste container está publicada; RTMP/HLS/WebRTC/SRT/MoQ,
API, métricas e playback estão desabilitados.

## Enviar a câmera do celular

No aplicativo, selecione o modo **cliente/publicador RTSP** e envie para:

```text
rtsp://192.168.1.186:9001/mqtt
```

Selecione transporte TCP, preferencialmente vídeo H.264, e deixe credenciais
vazias. O celular deve alcançar o PC pela rede Wi-Fi. Um aplicativo que apenas
cria seu próprio servidor RTSP no celular não publica automaticamente neste
servidor; nesse caso seria necessário configurar a captura daquela URL como fonte.
Para o Samsung servido por HTTP, use o caminho sob demanda `/samsung` descrito abaixo.

No VLC, abra a mesma URL como fluxo de rede, enquanto o celular estiver transmitindo.
Se necessário, habilite RTP sobre RTSP/TCP no player. O navegador comum não abre
RTSP diretamente. Sem publicador, o caminho não tem vídeo e pode retornar 404.

## Comandos neste PC

```bash
cd ~/ardupilot/Rover
./rtsp/control.sh status
./rtsp/control.sh logs
./rtsp/control.sh down
./rtsp/control.sh up
```

`down` para somente este servidor; `up` inicia novamente. Ctrl+C fecha apenas
os logs. O Docker está habilitado para iniciar com o PC. Reboot do PC não foi
executado como parte da validação.

## Vídeo sintético para testar o player

```bash
cd ~/ardupilot/Rover
./rtsp/control.sh test-video
```

Enquanto o comando estiver rodando, abra no VLC:

```text
rtsp://192.168.1.186:9001/teste
```

Ctrl+C encerra a geração do vídeo; o servidor permanece ativo. O gerador usa
FFmpeg dentro do container, sem exigir instalação no host. Não deixa uma câmera
sendo transmitida em segundo plano.

Para inspecionar um stream ativo (troque `mqtt` pelo caminho desejado):

```bash
docker exec rover-rtsp ffprobe -v error -rtsp_transport tcp \
  -show_streams rtsp://127.0.0.1:9001/mqtt
```

## Validação

Foi publicada uma fonte sintética H.264 de 640×360 a 15 fps, com leitura pelo
endereço LAN do PC. Não representa teste da câmera real do celular. O stream de
validação tem duração limitada e não fica ativo após o teste. O leitor confirmou
38 frames H.264. O teste a partir da Raspberry não pôde ser realizado porque
ela estava inacessível por SSH; o acesso pelo celular ainda precisa ser testado.

Referências oficiais: [instalação MediaMTX](https://mediamtx.org/docs/kickoff/install),
[configuração](https://mediamtx.org/docs/references/configuration-file).

## Visualizador Python neste PC

```bash
cd ~/ardupilot/Rover
/usr/bin/python3 rtsp/visualizar.py
```

Abre uma janela para `rtsp://127.0.0.1:9001/mqtt`. Mesmo sem publicador, a janela
aparece com uma mensagem de espera. Ao receber frames, mostra o vídeo; se a fonte
cair, tenta reconectar. Para sair: **Q**, **Esc**, fechar a janela ou **Ctrl+C**.
Não encerra o servidor nem a transmissão do celular. Este visualizador mostra
somente imagem, sem áudio ou gravação.

Para usar outro endereço:

```bash
/usr/bin/python3 rtsp/visualizar.py rtsp://192.168.1.186:9001/mqtt
```

Para validar recepção sem interface gráfica:

```bash
/usr/bin/python3 rtsp/visualizar.py --sem-janela --duration 15
```

O diagnóstico imprime quantidade de frames e conexões; com duração limitada e
nenhum frame, termina com código 1. `--retry 2` define o intervalo entre tentativas.
Usa OpenCV/NumPy do `/usr/bin/python3`, já disponíveis neste PC, com FFmpeg/TCP.
Não use o Python do Conda sem essas dependências. O script limpa somente variáveis
gráficas herdadas do Snap que poderiam conflitar com as bibliotecas do sistema.

Validação em 17/11/2026: fonte sintética H.264 interrompida e reiniciada,
30 frames decodificados e 2 conexões bem-sucedidas em 22 segundos; janela sem
fonte aberta/encerrada em ensaio de 3 segundos. Esses resultados não comprovam
que o celular esteja publicando.

## Samsung MJPEG no QGroundControl (sem ROS)

Ao abrir `/samsung`, o MediaMTX solicita o MJPEG do celular por HTTP e inicia o FFmpeg. Vários leitores RTSP compartilham uma captura. Ao fechar o último leitor, o conversor encerra após dois segundos, consulta os clientes no celular e pede para desligar quando a câmera fica livre. A Pi pode continuar usando o MJPEG durante esse intervalo.

No QGroundControl deste PC, configure Settings → Video (ou General → Video):

- Video Source: **RTSP Video Stream**.
- URL: **rtsp://127.0.0.1:9001/samsung**.
- Aspect Ratio: **1.0** (imagem quadrada atual).
- Disabled When Disarmed: **desmarcado**.

Em outro computador da mesma rede, substitua `127.0.0.1` pelo IP deste PC
(atualmente `192.168.1.186`). O transporte RTSP do servidor é TCP.

```bash
cd ~/ardupilot/Rover
# Deixar o servidor disponível para receber leitores:
./rtsp/control.sh up
./rtsp/control.sh status
./rtsp/control.sh logs
# Encerrar o servidor:
./rtsp/control.sh down
```

Edite `rtsp/samsung.env` para alterar endereço, resolução ou taxa de saída. Aplique com `./rtsp/control.sh up`. Para liberar apenas a câmera, desconecte o vídeo no QGroundControl ou feche o visualizador.

Validado em 18/11/2026: ffprobe confirmou H.264, 640 × 640, 10 fps no endereço
RTSP. O teste de recepção pelo PC é separado da configuração da interface do
QGroundControl; a interface precisa receber a URL acima.
