# Ethernet persistente para MID360 ligado diretamente à Raspberry

Código: [configurar_eth0.py](../../mid360/configurar_eth0.py).
Execute **na Raspberry**, com Ubuntu, Netplan e systemd-networkd.
O programa recebe o IP que **já está configurado no LiDAR**. Ele não altera
o IP do sensor: configura a Ethernet da Raspberry para alcançar essa faixa.

Exemplo atual:

| Equipamento/interface | Endereço |
| --- | --- |
| MID360 | `192.168.1.161` |
| Raspberry, `eth0` | `192.168.1.50/24` |
| Raspberry, Wi-Fi/SSH | Último endereço conhecido: `192.168.0.155` |

O sensor continua precisando de alimentação externa. Não há roteador entre
sensor e `eth0`. O Wi-Fi fornece o acesso SSH e a comunicação com o PC.

## Copiar e configurar

No PC, ajuste o destino SSH caso ele tenha mudado:

```bash
cd ~/ardupilot/Rover
ssh rover@192.168.0.155 'mkdir -p ~/mid360'
scp mid360/configurar_eth0.py rover@192.168.0.155:mid360/
ssh rover@192.168.0.155
```

Na Raspberry, escolha o endereço real do LiDAR. O parâmetro pode mudar
em cada instalação:

```bash
LIDAR_IP=192.168.1.161

# Prévia: não altera nenhum arquivo nem interface.
/usr/bin/python3 ~/mid360/configurar_eth0.py --lidar-ip "$LIDAR_IP"

# Grava e aplica a configuração persistente.
sudo /usr/bin/python3 ~/mid360/configurar_eth0.py --lidar-ip "$LIDAR_IP" --apply
```

Por padrão, a Raspberry usa o endereço terminado em **.50** na mesma rede
`/24` do LiDAR. Os IPs precisam ser diferentes. Para escolher também o IP da Pi:

```bash
sudo /usr/bin/python3 ~/mid360/configurar_eth0.py \
  --lidar-ip 192.168.1.161 --host-ip 192.168.1.60 --prefix 24 --apply
```

Use `/usr/bin/python3` do sistema, que deve ter `yaml` (pacote `python3-yaml`,
normalmente instalado com Netplan). Não execute o instalador dentro do container.
Desligue os serviços do LiDAR antes de trocar sua faixa.

## O que a rotina faz

- Valida IPs, máscara, colisão entre IP da Pi e do sensor e sobreposição com outras interfaces.
- Cria `/etc/netplan/99-mid360-direct.yaml`, sem modificar os arquivos de Wi-Fi.
- Desabilita DHCP e anúncios IPv6 em `eth0`; não instala gateway nem DNS nela.
- Usa `optional: true` para a inicialização não esperar pelo cabo do LiDAR.
- Valida a configuração combinada em diretório temporário antes de instalar.
- Guarda a versão anterior desse arquivo em `/var/backups/mid360-netplan/`.
- Recarrega networkd e reconfigura somente `eth0`; tenta restaurar o arquivo anterior se a aplicação falhar.

Configurações preexistentes incompatíveis, como endereço estático adicional,
rotas, regras de correspondência ou bridge na Ethernet, são recusadas para revisão.
O endereço fica configurado após reiniciar, mesmo sem o sensor ligado.
Não é necessário reiniciar para a aplicação inicial.

O driver Livox precisa usar o **mesmo IP do sensor** em `lidar_configs` e o
**IP da Raspberry** nos campos de destino `host_net_info` de `mid360.json`.
Este instalador não altera esse JSON, não muda o firmware/IP do sensor e não
inicia FAST-LIO ou serviços do rover. Para os endereços atuais `.161`/`.50`,
o JSON já usado no teste é compatível. Outra faixa exige atualizar o JSON local
enviado pelo `control.sh up`, além da rede.

## Conferir

Na Raspberry:

```bash
ip -4 addr show dev eth0
ip route get 192.168.1.161
ping -I eth0 -c 3 192.168.1.161
networkctl status eth0 --no-pager
```

A rota ao LiDAR deve usar `eth0`, origem `192.168.1.50`. A rota padrão do PC/SSH
deve continuar no Wi-Fi. Para confirmar persistência, repita a verificação depois
de uma reinicialização quando não houver testes em execução.

`control.sh down` continua encerrando somente o driver. Não use `network-down`
para desfazer Netplan: esse comando pertence à configuração temporária antiga.
Ao instalar com os mesmos endereços, a rotina remove o registro temporário antigo
em `~/mid360/run/network.json`, impedindo que ele remova o endereço persistente.

## Desfazer

Pelo Wi-Fi ou console da Raspberry, se foi a primeira instalação:

```bash
sudo rm /etc/netplan/99-mid360-direct.yaml
sudo netplan generate
sudo networkctl reload
sudo networkctl reconfigure eth0
```

Se estiver desfazendo uma atualização de configuração, restaure o arquivo do
diretório de backup indicado pela rotina no lugar de removê-lo. Os arquivos
anteriores do sistema voltam a determinar o comportamento da Ethernet.

## Validação realizada

Testes automatizados locais cobrem parâmetros inválidos, mudança de faixa,
reaplicação, preservação do Wi-Fi, recusa de rotas preexistentes e geração real
dos arquivos networkd pelo Netplan em diretório temporário:

```bash
cd ~/ardupilot/Rover/mid360
/usr/bin/python3 -m unittest -v test_configurar_eth0.py
```

A instalação e a persistência após reiniciar a Raspberry **ainda não foram
validadas**: `192.168.0.155` estava inacessível por SSH durante a preparação.
