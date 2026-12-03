#!/usr/bin/env python3
"""Configura eth0 persistente para LiDAR direto (Ubuntu/Netplan/networkd)."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import yaml

FILENAME = '99-mid360-direct.yaml'
HEADER = '# Gerenciado por mid360/configurar_eth0.py\n'


def addresses(lidar_ip, host_ip=None, prefix=24):
    lidar = ipaddress.IPv4Address(lidar_ip)
    net = ipaddress.IPv4Network('{}/{}'.format(lidar, prefix), strict=False)
    private = any(net.subnet_of(ipaddress.IPv4Network(n)) for n in
                  ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
    if not private or prefix > 30:
        raise ValueError('Use uma sub-rede IPv4 privada com hosts utilizaveis (prefixo ate /30).')
    if host_ip is None:
        if prefix != 24:
            raise ValueError('Para mascara diferente de /24, informe --host-ip.')
        host = net.network_address + 50
    else:
        host = ipaddress.IPv4Address(host_ip)
    if any(ip not in net or ip in (net.network_address, net.broadcast_address)
           for ip in (host, lidar)) or host == lidar:
        raise ValueError('Pi e LiDAR precisam de IPs distintos e utilizaveis na mesma sub-rede.')
    return str(host), net


def configuration(host, prefix):
    return {'network': {'version': 2, 'ethernets': {'eth0': {
        'renderer': 'networkd', 'dhcp4': False, 'dhcp6': False,
        'accept-ra': False, 'link-local': [], 'optional': True,
        'addresses': ['{}/{}'.format(host, prefix)]}}}}


def read_netplan(root):
    data = subprocess.check_output(['netplan', 'get', '--root-dir', str(root)], text=True)
    return yaml.safe_load(data) or {}


def generate(root):
    # Invoke the generator directly: staging must not reload host udev/systemd.
    executable = next((p for p in ('/usr/libexec/netplan/generate', '/usr/lib/netplan/generate')
                       if Path(p).is_file()), None)
    if executable is None:
        raise ValueError('Gerador Netplan nao encontrado; requer Ubuntu com Netplan instalado.')
    subprocess.run([executable, '--root-dir', str(root)], check=True)


def validate_merge(base, merged, expected):
    before = base.get('network', {})
    after = merged.get('network', {})
    eth = after.get('ethernets', {}).get('eth0', {})
    if eth != expected['network']['ethernets']['eth0']:
        raise ValueError('eth0 tem configuracoes adicionais (match, rotas, DNS, enderecos etc.). '
                         'Revise o Netplan antes de usar esta rotina.')
    for data in (before, after):
        for kind in ('bonds', 'bridges', 'vlans'):
            for value in data.get(kind, {}).values():
                if 'eth0' in value.get('interfaces', []) or value.get('link') == 'eth0':
                    raise ValueError('eth0 participa de bridge/bond/VLAN; revisao manual necessaria.')
        for name, value in data.get('ethernets', {}).items():
            if name != 'eth0' and ('match' in value or value.get('set-name') == 'eth0'):
                raise ValueError('Outro perfil Ethernet usa match/set-name; confira qual gerencia eth0.')
    # All settings outside eth0 must remain identical after the overlay.
    for data in (before, after):
        data.setdefault('ethernets', {}).pop('eth0', None)
    if before != after:
        raise ValueError('A configuracao alteraria outra interface; operacao cancelada.')


def check_routes(network):
    rows = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr'], text=True))
    for row in rows:
        if row['ifname'] in ('eth0', 'lo'):
            continue
        for addr in row.get('addr_info', []):
            other = ipaddress.ip_network('{}/{}'.format(addr['local'], addr['prefixlen']), strict=False)
            if network.overlaps(other):
                raise ValueError('Faixa do LiDAR sobrepoe a interface {}: {}'.format(row['ifname'], other))
    connection = os.environ.get('SSH_CONNECTION', '').split()
    if connection:
        route = json.loads(subprocess.check_output(['ip', '-j', 'route', 'get', connection[0]], text=True))
        if any(r.get('dev') == 'eth0' for r in route):
            raise ValueError('SSH usa eth0. Execute pelo Wi-Fi ou console local.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--lidar-ip', required=True, help='IP ja configurado no sensor; nao altera o sensor')
    p.add_argument('--host-ip', help='IP da Raspberry; padrao: .50 na faixa /24 do LiDAR')
    p.add_argument('--prefix', type=int, default=24, help='Mascara em bits; padrao 24')
    p.add_argument('--apply', action='store_true', help='Gravar e aplicar na Raspberry (exige sudo)')
    a = p.parse_args()
    host, net = addresses(a.lidar_ip, a.host_ip, a.prefix)
    config = configuration(host, a.prefix)
    content = HEADER + yaml.safe_dump(config, sort_keys=False)
    print(content, end='')
    print('LiDAR: {}; Raspberry: {}/{}; sem gateway/DNS na eth0.'.format(a.lidar_ip, host, a.prefix))
    if not a.apply:
        print('Previa apenas. Execute na Raspberry com sudo e --apply para instalar.')
        return
    if os.geteuid() != 0:
        raise ValueError('--apply exige sudo na Raspberry.')
    if not Path('/sys/class/net/eth0').exists():
        raise ValueError('Interface eth0 ausente.')
    subprocess.run(['systemctl', 'is-active', '--quiet', 'systemd-networkd'], check=True)
    check_routes(net)
    target = Path('/etc/netplan') / FILENAME
    if target.exists() and not target.read_text().startswith(HEADER):
        raise ValueError('Arquivo de destino nao pertence a esta rotina; nao sera sobrescrito.')
    previous = target.read_bytes() if target.exists() else None
    with tempfile.TemporaryDirectory(prefix='mid360-netplan-') as temp:
        root = Path(temp)
        for directory in ('lib/netplan', 'etc/netplan', 'run/netplan'):
            src = Path('/') / directory
            if src.exists():
                shutil.copytree(src, root / directory)
        staged = root / 'etc/netplan' / FILENAME
        staged.parent.mkdir(parents=True, exist_ok=True)
        staged.unlink(missing_ok=True)
        base = read_netplan(root)
        staged.write_text(content)
        staged.chmod(0o600)
        validate_merge(base, read_netplan(root), config)
        generate(root)
        backup = Path('/var/backups/mid360-netplan') / (time.strftime('%Y%m%d-%H%M%S') + '-' + str(os.getpid()))
        backup.mkdir(parents=True, mode=0o700)
        if previous is not None:
            (backup / FILENAME).write_bytes(previous)
            (backup / FILENAME).chmod(0o600)
        else:
            (backup / 'SEM_ARQUIVO_ANTERIOR').touch()
        try:
            shutil.copyfile(staged, target)
            target.chmod(0o600)
            generate('/')
            subprocess.run(['networkctl', 'reload'], check=True)
            subprocess.run(['networkctl', 'reconfigure', 'eth0'], check=True)
        except Exception:
            if previous is None:
                target.unlink(missing_ok=True)
            else:
                target.write_bytes(previous)
            generate('/')
            subprocess.run(['networkctl', 'reload'], check=False)
            subprocess.run(['networkctl', 'reconfigure', 'eth0'], check=False)
            raise
    # Retire ownership of the old temporary alias, so network-down cannot remove it.
    state = Path(__file__).resolve().parent / 'run/network.json'
    if state.exists():
        record = json.loads(state.read_text())
        if record == {'interface': 'eth0', 'address': '{}/{}'.format(host, a.prefix)}:
            state.unlink()
    print('Persistido em {}. Backup: {}'.format(target, backup))
    print('Confira: ip -4 addr show eth0; ping -I eth0 -c 3 {}'.format(a.lidar_ip))
    print('Nao alterou mid360.json nem iniciou driver/FAST-LIO.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        raise SystemExit('Falha: {}'.format(error))
