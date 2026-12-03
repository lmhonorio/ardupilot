"""Atualiza consumidores do perfil, preservando os parâmetros de calibração."""
import argparse
import ipaddress
import json
from pathlib import Path
import re
import shlex
import socket
import subprocess

from rede_rover import endpoints, perfil

ROOT = Path(__file__).resolve().parents[1]


def substituir(path, pattern, value):
    source = path.read_text()
    result, n = re.subn(pattern, lambda m: m[1] + value, source, flags=re.M)
    if n != 1:
        raise ValueError(f"Esperava um campo em {path}, encontrei {n}")
    if source != result:
        path.write_text(result)


def camera(path, url):
    substituir(path, r"^(  url: ).*$", json.dumps(url))


def mid360(path, ep):
    text = path.read_text()
    conf = json.loads(text)
    info = conf["MID360"]["host_net_info"]
    for name in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip", "log_data_ip"):
        if info.get(name):
            info[name] = ep["eth0"]
    conf["lidar_configs"][0]["ip"] = ep["lidar"]
    if json.loads(text) != conf:
        path.write_text(json.dumps(conf, indent=2) + "\n")


def qground(ip, port, local_port):
    for path in (Path.home()/".config").glob("QGroundControl*/QGroundControl.ini"):
        text = path.read_text()
        links = {name: link for link, name in re.findall(
            r"^(Link\d+)\\name=(Rover1|nRover)$", text, re.M
        ) if f"{link}\\type=1" in text.splitlines()}
        for name, link in links.items():
            substituir(path, rf"^({link}\\host0=).*$", ip)
            substituir(path, rf"^({link}\\port0=).*$", str(port))
            substituir(path, rf"^({link}\\port=).*$", str(local_port))
            if name == "Rover1" and "nRover" in links and f"{links['nRover']}\\auto=true" in text.splitlines():
                substituir(path, rf"^({link}\\auto=).*$", "false")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--raspberry", action="store_true", help="Aplicar também à instalação física existente")
    a = p.parse_args()
    ep = endpoints()
    url = ep["camera"]
    ip = socket.gethostbyname(ep["host"])
    cfg = perfil()
    pc = ipaddress.IPv4Address(cfg["pc"]["ip"])
    port = cfg["servicos"]["qground_udp"]
    local_port = cfg["servicos"]["qground_pc_udp"]
    if not all(isinstance(n, int) and 1 <= n <= 65535 for n in (port, local_port)):
        raise ValueError("Confira as portas UDP do QGroundControl")
    camera(ROOT/"companion/config/docking_apriltag.yaml", url)
    substituir(ROOT/"rtsp/samsung.env", r"^(SOURCE_URL=).*$", url)
    mid360(ROOT/"mid360/mid360.json", ep)
    qground(ip, port, local_port)
    if a.raspberry:
        # Pass only public, validated endpoints. Keep the private profile on the PC.
        remote = ep["ssh"]
        subprocess.run(["scp", "-q", str(ROOT/"mid360/rede.py"), remote+":mid360/rede.py"], check=True)
        script = """import json,re,sys
from pathlib import Path
url, host, sensor, gcs_url = sys.argv[1:]
root=Path.home()/'rover_apriltag'
for file in [root/'config/docking_apriltag.yaml',root/'source/companion/config/docking_apriltag.yaml']:
    text=file.read_text()
    result,n=re.subn(r'^(  url: ).*$',lambda m: m[1]+json.dumps(url),text,flags=re.M)
    if n!=1: raise ValueError(f'Campo URL inválido em {file}')
    if text!=result: file.write_text(result)
file=Path.home()/'mid360/mid360.json'
data=json.loads(file.read_text())
before=json.dumps(data)
for key,value in data['MID360']['host_net_info'].items():
    if key.endswith('_ip') and value: data['MID360']['host_net_info'][key]=host
data['lidar_configs'][0]['ip']=sensor
if before!=json.dumps(data):
    file.write_text(json.dumps(data,indent=2)+'\\n')
    print('Endereço do driver alterado; após configurar a Ethernet, reinicie rover-mid360.')
envfile = root/'telemetria/.env'
text = envfile.read_text() if envfile.exists() else ''
lines = [line for line in text.splitlines() if not line.startswith('GCS_URL=')]
lines.append('GCS_URL='+gcs_url)
result = '\\n'.join(lines)+'\\n'
if text != result: envfile.write_text(result)
"""
        command = shlex.join(["python3", "-", url, ep["eth0"], ep["lidar"], f"udp://:{port}@{pc}:{local_port}"])
        subprocess.run(["ssh", "-T", remote, command], input=script, text=True, check=True)
        subprocess.run(["ssh", "-T", remote, "cd ~/rover_apriltag/telemetria && docker compose up -d --no-deps mavros && docker compose restart camera"], check=True)
    print(f"SSH {ep['ssh']} | QGroundControl {ip} | câmera {url}")


if __name__ == "__main__":
    main()
