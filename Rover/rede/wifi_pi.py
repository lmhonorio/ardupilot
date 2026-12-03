"""Aplica o perfil Wi-Fi na Pi. Executar como root com o JSON em stdin."""
import ipaddress
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

import yaml


def run(*args):
    subprocess.run(args, check=True)


def main():
    os.umask(0o077)
    cfg = json.load(sys.stdin)
    wifi = cfg["wifi"]
    aps = {}
    for item in wifi.get("redes", [wifi]):
        ssid, senha = item["ssid"], item["senha"]
        if not 1 <= len(ssid.encode()) <= 32 or ssid in aps or not 8 <= len(senha.encode()) <= 63:
            raise ValueError("Confira SSID único e senha WPA de cada rede")
        aps[ssid] = {"password": senha}
    if not aps:
        raise ValueError("Cadastre ao menos uma rede em wifi.redes")
    sources = Path(__file__).resolve().parent
    install = {Path("/usr/local/lib/rover/vigiar_wifi.py"): sources/"vigiar_wifi.py",
               Path("/etc/systemd/system/rover-wifi.service"): sources/"rover-wifi.service"}
    for source in install.values():
        if not source.is_file():
            raise ValueError(f"Arquivo necessário junto ao instalador: {source.name}")
    host = ipaddress.IPv4Address(cfg["mid360"]["ip_eth0_raspberry"])
    sensor = ipaddress.IPv4Address(cfg["mid360"]["ip"])
    if sensor == host:
        raise ValueError("Sensor e Ethernet exigem endereços distintos")
    folder = Path("/etc/netplan")
    saved = Path(tempfile.mkdtemp(prefix="rover-wifi-", dir="/var/backups"))
    originals = sorted(folder.glob("*.yaml"))
    for file in originals:
        shutil.copy2(file, saved / file.name)
    target = folder / "99-rover-rede.yaml"
    cloud = Path("/etc/cloud/cloud.cfg.d/99-rover-wifi-network.cfg")
    restore_cloud = ""
    if cloud.parent.is_dir():
        if cloud.exists():
            shutil.copy2(cloud, saved / cloud.name)
            restore_cloud = f"cp -p {saved / cloud.name} {cloud}\n"
        else:
            restore_cloud = f"rm -f {cloud}\n"
    # Use a host route for the cabled sensor even when Wi-Fi uses the same /24.
    network = {"version": 2, "ethernets": {"eth0": {
        "renderer": "networkd", "dhcp4": False, "dhcp6": False, "accept-ra": False,
        "link-local": [], "optional": True, "addresses": [f"{host}/32"],
        "routes": [{"to": f"{sensor}/32", "scope": "link"}]}},
        "wifis": {"wlan0": {"renderer": "networkd", "optional": True,
        "dhcp4": True, "regulatory-domain": "BR",
        "access-points": aps}}}
    restore_monitor = ""
    for dest in install:
        if dest.exists():
            shutil.copy2(dest, saved / dest.name)
            restore_monitor += f"cp -p {saved / dest.name} {dest}\n"
        else:
            restore_monitor += f"rm -f {dest}\n"
    was_enabled = subprocess.run(["systemctl", "is-enabled", "--quiet", "rover-wifi.service"]).returncode == 0
    was_active = subprocess.run(["systemctl", "is-active", "--quiet", "rover-wifi.service"]).returncode == 0
    rollback = saved / "restaurar.sh"
    rollback.write_text(f"#!/bin/sh\nset -eu\nsystemctl disable --now rover-wifi.service || true\nrm -f {target}\ncp -p {saved}/*.yaml {folder}/\n"
                        + restore_cloud + restore_monitor + "systemctl daemon-reload\nnetplan apply\n"
                        + ("systemctl enable rover-wifi.service\n" if was_enabled else "")
                        + ("systemctl start rover-wifi.service\n" if was_active else ""))
    rollback.chmod(0o700)
    timer = "rover-wifi-rollback-" + str(time.time_ns())
    run("systemd-run", "--quiet", "--unit="+timer, "--on-active=5min", str(rollback))
    try:
        if cloud.parent.is_dir():
            cloud.write_text("network: {config: disabled}\n")
        for file in originals:
            data = yaml.safe_load(file.read_text()) or {}
            net = data.get("network", {})
            changed = False
            for table, iface in (("wifis", "wlan0"), ("ethernets", "eth0")):
                if iface in net.get(table, {}):
                    del net[table][iface]
                    if not net[table]:
                        del net[table]
                    changed = True
            if changed:
                file.write_text(yaml.safe_dump(data))
        target.write_text(yaml.safe_dump({"network": network}, sort_keys=False))
        target.chmod(0o600)
        run("netplan", "generate")
        for dest, source in install.items():
            dest.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
            shutil.copyfile(source, dest)
            dest.chmod(0o644)
        run("systemctl", "daemon-reload")
        run("systemctl", "enable", "rover-wifi.service")
        # Run independently of this SSH connection.
        run("systemd-run", "--quiet", "--unit="+timer+"-apply", "--on-active=3s", "/bin/sh", "-ec",
            "netplan apply && systemctl restart rover-wifi.service")
        print(timer, saved, flush=True)
    except Exception:
        run(str(rollback))
        run("systemctl", "stop", timer+".timer")
        raise


if __name__ == "__main__":
    main()
