# MQTT neste computador

Instalação e testes: **16/11/2026**. Broker Eclipse Mosquitto 2.0.22,
container `rover-mqtt`, separado do dashboard e dos serviços do rover.

| Campo | Valor |
| --- | --- |
| Host para Raspberry/outros computadores | `192.168.0.161` (IP atual deste PC) |
| Host neste PC | `127.0.0.1` |
| Porta | `1883/TCP` |
| Protocolo | MQTT TCP, sem TLS |
| Usuário | Não necessário |
| Senha | Não necessária |
| Conexão anônima | Habilitada |
| Reinício | `unless-stopped`; Docker habilitado na inicialização |
| Persistência | Volume Docker `rover-mqtt_data` |

Atualização em **17/11/2026**: autenticação removida a pedido do usuário.
Não preencha usuário nem senha nos clientes. Qualquer dispositivo que alcance
`192.168.0.161:1883` pode publicar e assinar tópicos. O tráfego continua sem TLS.
Os arquivos antigos de credenciais foram preservados, mas não são usados pelo broker.

## Operar

A partir de `~/ardupilot/Rover`:

```bash
./mqtt/control.sh status
./mqtt/control.sh logs
./mqtt/control.sh test
./mqtt/control.sh test --host 192.168.0.161

# Encerrar somente o broker (preserva dados).
./mqtt/control.sh down

# Iniciar novamente.
./mqtt/control.sh up
```

Fechar os logs com Ctrl+C não encerra o broker. O reinício automático não
significa ligar novamente um container que você parou explicitamente.
Não use `docker compose down -v` se quiser preservar os dados.

## Conectar um cliente

No MQTT Explorer ou outro cliente MQTT, configure host e porta
conforme a tabela. Publique, por exemplo, `ola` em `rover/teste` e assine
`rover/#`. Clientes anônimos podem ler/escrever tópicos; ainda não há separação de
permissões por dispositivo.

Para clientes de linha de comando já instalados, em dois terminais:

```bash
mosquitto_sub -h 192.168.0.161 -p 1883 -t 'rover/teste' -v
```

```bash
mosquitto_pub -h 192.168.0.161 -p 1883 -t 'rover/teste' -m 'ola'
```

Esses exemplos são para um cliente
que tenha `mosquitto_pub/sub`; a instalação feita aqui disponibiliza o broker
em Docker e o teste Python independente de bibliotecas MQTT.

## Integração e coexistência

O MQTT ainda **não está conectado** ao Mission Manager, ROS 2, FAST-LIO ou
ArduPilot. Publicar em um tópico não inicia missão nem movimenta o rover.
Um adaptador explícito MQTT ↔ serviços/status ROS 2 seria uma etapa posterior.

O container antigo `argo-dashboard-mqtt-1` continua parado. Ele também usa a
porta 1883: não o inicie simultaneamente com `rover-mqtt`. Os outros serviços
do dashboard foram preservados. Não foi habilitada a porta WebSocket 9001.
O endereço do PC não foi fixado por esta instalação; se mudar no DHCP, atualize
os clientes. O listener está publicado nas interfaces do host na porta 1883.

## Testes da instalação original (16/11/2026)

- Autenticação e publicação/assinatura em `127.0.0.1`: aprovado.
- Mesmo teste usando `192.168.0.161` no PC: aprovado.
- Publicação/assinatura originadas na Raspberry `192.168.0.155`: aprovado.
- Acesso anônimo e senha incorreta recusados nos três testes.
- Mensagem retida recuperada após `docker restart rover-mqtt`: aprovado;
  tópico de teste removido ao final.
- Inicialização após reboot do PC: configurada, mas não testada com reboot.

O script `mqtt/testar.py` testa apenas um tópico aleatório em `rover/teste/`.
Não executa ações de missão, docking ou controle.

Referências: [imagem oficial](https://hub.docker.com/_/eclipse-mosquitto),
[configuração Mosquitto](https://mosquitto.org/man/mosquitto-conf-5.html).

## Teste da configuração sem senha (17/11/2026)

`mqtt/testar.py` agora conecta anonimamente, assina um tópico aleatório e
confirma publicação/recebimento sem credenciais.

Para acompanhar todos os tópicos comuns no console deste PC:

```bash
docker exec -it rover-mqtt mosquitto_sub -h 127.0.0.1 -t '#' -v
```

Ctrl+C encerra somente a assinatura.
