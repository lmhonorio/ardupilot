"""Endereços do perfil de rede do rover. A CLI publica apenas endpoints."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent


def perfil():
    path = os.environ.get("ROVER_NETWORK_CONFIG")
    local = HERE / "perfil.local.json"
    file = Path(path) if path else local if local.exists() else HERE / "perfil.exemplo.json"
    return json.loads(file.read_text())


def endpoints():
    cfg = perfil()
    rb = cfg["raspberry"]
    host = rb["host"] or str(ipaddress.IPv4Address(rb["ip_wifi"]))
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9.-]*", host) or not re.fullmatch(r"[a-z_][a-z0-9_-]*", rb["usuario"]):
        raise ValueError("Confira o host e o usuário SSH")
    cam = cfg["camera"]
    if not cam["caminho"].startswith("/") or not 1 <= cam["porta"] <= 65535:
        raise ValueError("Confira a porta e o caminho MJPEG")
    return {"ssh": rb["usuario"]+"@"+host, "host": host,
            "camera": f'http://{ipaddress.IPv4Address(cam["ip"])}:{cam["porta"]}{cam["caminho"]}',
            "lidar": str(ipaddress.IPv4Address(cfg["mid360"]["ip"])),
            "eth0": str(ipaddress.IPv4Address(cfg["mid360"]["ip_eth0_raspberry"]))}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("campo", choices=("ssh", "host", "camera", "lidar", "eth0"))
    print(endpoints()[p.parse_args().campo])
