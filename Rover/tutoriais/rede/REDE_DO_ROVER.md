# Rede do rover físico

O arquivo de implantação deste PC é `~/ardupilot/Rover/rede/perfil.local.json`. Ele contém a senha do Wi-Fi. O arquivo tem permissão 600 e está excluído do Git. Use `rede/perfil.exemplo.json` para distribuir o modelo. A autenticação SSH usa a chave do operador.

| Elemento | Acesso no perfil Rover_docker_1 |
| --- | --- |
| Roteador | 192.168.1.1, DHCP no Wi-Fi |
| Raspberry | `ssh rover@Rover-1.local`, IP recebido 192.168.1.93 |
| PC de operação | 192.168.1.186 no Wi-Fi |
| Celular Samsung | `http://192.168.1.161:8080/stream.mjpg` |
| Ethernet da Raspberry | 192.168.1.50/32 |
| MID360 no cabo | 192.168.1.121, com rota exclusiva pela eth0 |
| MAVROS ↔ QGroundControl | Raspberry UDP 14558, PC UDP 14550. No QGroundControl, use porta local 14550 e destino 192.168.1.93:14558 |
| MQTT no PC | `192.168.1.186:1883` |
| Vídeo para o QGroundControl | `rtsp://127.0.0.1:9001/samsung` neste PC, `rtsp://192.168.1.186:9001/samsung` em outro computador da LAN |
| Mapa no PC | `http://127.0.0.1:8765` |

O MID360 e o Wi-Fi usam a mesma numeração. A Ethernet tem uma rota para um único destino, o MID360. O Linux alcança o celular, o PC e o gateway pela WLAN. Reserve no roteador os IPs dos clientes que precisam permanecer estáveis e exclua os finais **50 e 121** do pool DHCP. O campo `ip_wifi` registra o endereço recebido. Os scripts usam `raspberry.host`, com preferência por um nome local resolvido por mDNS.

## Atualizar endereços dos aplicativos

No PC, com o rover estacionado e desarmado, edite o perfil e reaplique. A aplicação remota pode reiniciar câmera e MAVROS. O Wi-Fi e o serviço de controle de missão são configurados separadamente.

```bash
cd ~/ardupilot/Rover
nano rede/perfil.local.json
python3 rede/aplicar_enderecos.py --raspberry
./rtsp/control.sh up
```

O comando atualiza os links UDP **nRover** e **Rover1** cadastrados do QGroundControl neste PC, a saída UDP do MAVROS na Pi, a origem de vídeo do conversor RTSP, o URL do detector AprilTag e os endereços de destino do driver Livox. Se o QGroundControl mantiver a conexão anterior na tela, reconecte o link nRover (ou Rover1 nas instalações antigas). Para trocar de **sensor físico**, confira também o endereço configurado no próprio sensor e a rota Ethernet antes de reiniciar o driver. Os campos MQTT, RTSP e mapa registram portas de serviços em execução. Alterar a porta de escuta de um servidor também exige alterar a configuração desse servidor.

Os comandos de acesso da telemetria, docking, mapas, FAST-LIO e mission manager leem o perfil. `ROVER_REMOTE` tem precedência quando já está exportado. Para usar os dados do novo perfil e verificar a conexão, no PC:

```bash
cd ~/ardupilot/Rover
unset ROVER_REMOTE
python3 rede/rede_rover.py ssh
ssh "$(python3 rede/rede_rover.py ssh)" 'ip -br -4 addr; ip -4 route'
```

Para SITL com companion remoto, informe o host somente quando escolher essa topologia:

```bash
cd ~/ardupilot/Rover
ROVER_COMPANION_HOST="$(python3 rede/rede_rover.py host)" ./sim_1_gzrover.sh --foreground
```

## Prioridade e reconexão do Wi-Fi da Raspberry

Em `rede/perfil.local.json`, a primeira entrada de `wifi.redes` tem preferência. Nesta instalação a ordem é **Rover_docker_1** e depois **GrinADV**. Para acrescentar uma rede conhecida, adicione um objeto com `ssid` e `senha` à lista e reaplique o perfil pelo procedimento abaixo. Respeite as maiúsculas e os sublinhados do SSID.

O serviço `rover-wifi.service` inicia no boot. Na reserva, procura periodicamente a rede preferida e troca quando consegue se associar. A troca interrompe o SSH por alguns instantes. A Pi recebe um novo endereço por DHCP em cada rede. No PC, `ssh rover@Rover-1.local` funciona quando ambos estão na mesma LAN com mDNS. O MAVROS continua enviando para o IP do PC definido no perfil. Para operar o QGroundControl na reserva, esse destino precisa ser alcançável a partir dela.

O monitor verifica a associação, o IPv4 e o gateway de `wlan0`. Se a associação voltar sem endereço utilizável, tenta renovar o DHCP após cerca de 15 s e reconfigurar a interface após cerca de 40 s. Se a falha persistir por cerca de 75 s, reinicia o serviço de associação e solicita DHCP novamente. Os tempos são aproximados e dependem da varredura e do roteador.

Para verificar no terminal da Raspberry:

```bash
systemctl is-enabled rover-wifi.service
systemctl is-active rover-wifi.service
sudo wpa_cli -i wlan0 status | grep -E '^(ssid|wpa_state|ip_address)='
ip -br -4 addr show wlan0
journalctl -u rover-wifi.service -f
```

Na rede preferida, se a Pi se associar em 2,4 GHz, o monitor procura a banda de 5 GHz do mesmo SSID a cada três minutos. Solicita a troca quando o sinal de 5 GHz chega a −67 dBm ou melhor. O serviço usa `iw` para desativar a economia de energia da WLAN ao iniciar. Na Raspberry, `iw dev wlan0 link` mostra a frequência e a taxa negociada, e `iw dev wlan0 get power_save` mostra o estado de economia de energia. Em uma instalação nova do Ubuntu, o pacote é `iw`.

## Horário da Raspberry na rede de bancada

O PC publica NTP pela porta UDP 123 da interface do rover. O contêiner consulta referências públicas pela conexão de internet do PC. Ele fornece a hora corrigida mesmo quando o relógio do próprio desktop tem um desvio. O FAST-LIO continua sendo processado na Pi.

No PC de operação, com Docker Compose e o Wi-Fi do rover conectados, use o endereço de `pc.ip` do perfil local. Nesta bancada ele é `192.168.1.186`.

```bash
cd ~/ardupilot/Rover
export ROVER_NTP_BIND_IP=192.168.1.186
docker compose -f rede/ntp/compose.yaml up -d --build
docker exec rover-ntp chronyc tracking
```

Confirme `Leap status: Normal`. Para outra rede, atualize o endereço de publicação e a sub-rede autorizada em `rede/ntp/chrony.conf`. Se mudar de PC, ajuste também o nome `grin.local` em `rede/ntp/rover-timesyncd.conf`.

Para instalar a preferência de horário na Raspberry, copie o arquivo a partir do PC. Faça a primeira sincronização com o rover parado e desarmado, pois um relógio muito atrasado pode avançar vários dias durante uma coleta.

```bash
cd ~/ardupilot/Rover
scp rede/ntp/rover-timesyncd.conf rover@Rover-1.local:rover-timesyncd.conf
```

No terminal da Raspberry:

```bash
sudo install -D -m 644 ~/rover-timesyncd.conf /etc/systemd/timesyncd.conf.d/70-rover.conf
sudo systemctl restart systemd-timesyncd
timedatectl timesync-status
timedatectl show -p NTPSynchronized
```

A leitura esperada é `NTPSynchronized=yes`. No PC, confira em paralelo se continuam chegando dados atuais:

```bash
curl -fsS http://127.0.0.1:8765/status | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d["fresh"], d["age"], d["pose_wait"])'
```

No mapScan, a ponte SSH aguarda a confirmação do PC para enviar o lote seguinte. Enquanto aguarda, a Raspberry guarda o par mais recente de nuvem e odometria com a mesma marca de tempo. A trajetória ROS só atravessa a ponte do mapScan quando há um assinante no PC. Mesmo com esse controle, um enlace cujo atraso excede o limite de navegação pode mostrar a posição como desatualizada.

## Acertar o relógio da Raspberry pela Cube na inicialização

A unidade `rover-hora-cube.service` lê UTC em `/mavros/time_reference` no contêiner MAVROS da Raspberry. A cada boot, ela aguarda três referências recentes e coerentes da Cube e um heartbeat desarmado. Se o MAVROS ou a hora válida ainda estiverem indisponíveis, o systemd tenta novamente. O ajuste é feito no relógio do Linux e vale também para os contêineres. A unidade encerra após confirmar a hora. O NTP pode continuar disciplinando o relógio durante a operação.

Para instalar em outra Raspberry com a pilha de telemetria implantada, execute no PC:

```bash
cd ~/ardupilot/Rover
scp -r companion/telemetria/relogio rover@Rover-1.local:~/relogio-cube
ssh -t rover@Rover-1.local 'sudo bash ~/relogio-cube/instalar.sh'
```

A instalação habilita o serviço para o próximo boot. Na Raspberry, use estes comandos para verificar a diferença sem alterar a hora e consultar o resultado da inicialização:

```bash
python3 /usr/local/lib/rover-hora-cube/sincronizar.py --verificar
systemctl is-enabled rover-hora-cube.service
journalctl -b -u rover-hora-cube.service --no-pager
```

## Trocar o Wi-Fi da Pi novamente

1. No PC, edite a lista ordenada `wifi.redes` no perfil privado. Mantenha acesso ao roteador atual e ao novo durante a mudança. A Pi obtém o gateway via DHCP.
2. Ainda conectado ao **endereço atual** da Pi, copie o perfil com permissão 600 e o instalador. O exemplo usa o nome local enquanto ele resolve para o equipamento atual.

   ```bash
   cd ~/ardupilot/Rover
   chmod 600 rede/perfil.local.json
   scp -p rede/perfil.local.json rover@Rover-1.local:perfil-wifi-temporario.json
   ssh rover@Rover-1.local 'mkdir -p ~/rede-rover'
   scp rede/{wifi_pi.py,vigiar_wifi.py,rover-wifi.service} rover@Rover-1.local:rede-rover/
   ssh -t rover@Rover-1.local 'sudo python3 ~/rede-rover/wifi_pi.py < ~/perfil-wifi-temporario.json; rc=$?; rm -f ~/perfil-wifi-temporario.json; exit "$rc"'
   ```

3. Anote o **nome do temporizador** e o caminho de backup exibidos. A conexão troca após três segundos. Pelo novo Wi-Fi, reconecte, confira a rota do sensor e a do celular, e cancele o retorno automático **em até cinco minutos**. Substitua o nome de exemplo pelo impresso na sua execução.

   ```bash
   ssh rover@Rover-1.local
   ip -br -4 addr
   ip route get 192.168.1.121
   ip route get 192.168.1.161
   sudo systemctl stop NOME_DO_TEMPORIZADOR.timer
   ```

   Se a Pi ficar inacessível, o temporizador restaura o Netplan anterior. Para recuperação pelo console, cada backup em `/var/backups/rover-wifi-*/` contém `restaurar.sh`. Aplique novamente os endereços dos aplicativos no PC após confirmar a troca.

## Migrar o transporte para 5G

Mantenha a Ethernet do MID360 no rover. Quando houver conectividade roteada entre o PC e a Raspberry, altere `raspberry.host` para o IP ou DNS acessível pelo túnel, `pc.ip` para o endereço do PC alcançável pela Raspberry e `camera.ip` para o endereço que fornece MJPEG. Reaplique os endereços dos aplicativos. O perfil pode ser selecionado por `ROVER_NETWORK_CONFIG=/caminho/privado/perfil.json`.

O nome `Rover-1.local` é para a LAN. Em 5G com CGNAT, use um túnel com endereços roteáveis entre os participantes. O MQTT e o RTSP atuais permitem acesso na LAN; mantenha esses serviços dentro da rede privada ao usar 5G. Para tópicos ROS 2 acessados diretamente entre hosts, valide descoberta e transporte DDS através do túnel. O mapa web traz a nuvem por SSH. A implantação atual foi testada no Wi-Fi.
