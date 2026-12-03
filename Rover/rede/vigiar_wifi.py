"""Supervisiona somente wlan0 do rover (Netplan, wpa_supplicant e networkd)."""
import json
from pathlib import Path
import subprocess
import time

import yaml


def run(*cmd):
    proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          text=True, timeout=12)
    return proc.stdout.rstrip("\r\n") if proc.returncode == 0 else ""


def wpa(*args):
    return run("wpa_cli", "-i", "wlan0", *args)


def campos(text):
    return dict(line.split("=", 1) for line in text.splitlines() if "=" in line)


def redes_configuradas():
    found = {}
    for line in wpa("list_networks").splitlines()[1:]:
        parts = line.split("\t")
        if len(parts) == 4 and parts[0].isdigit():
            found[parts[1]] = (parts[0], parts[3])
    return found


def gateway_ok():
    routes = json.loads(run("ip", "-j", "-4", "route", "show", "default", "dev", "wlan0") or "[]")
    addrs = json.loads(run("ip", "-j", "-4", "addr", "show", "dev", "wlan0") or "[]")
    if not routes or not any(a["scope"] == "global" for d in addrs for a in d["addr_info"]):
        return False
    gw = routes[0].get("gateway")
    if not gw:
        return False
    if subprocess.run(["ping", "-I", "wlan0", "-c", "1", "-W", "1", gw],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
        return True
    neigh = json.loads(run("ip", "-j", "neigh", "show", "to", gw, "dev", "wlan0") or "[]")
    return any(n.get("lladdr") and set(n.get("state", ())) &
               {"REACHABLE", "STALE", "DELAY", "PROBE", "PERMANENT"} for n in neigh)


def visiveis():
    result = set()
    for line in wpa("scan_results").splitlines()[1:]:
        parts = line.split("\t", 4)
        if len(parts) == 5:
            result.add(parts[4])
    return result


def main():
    cfg = yaml.safe_load(Path("/etc/netplan/99-rover-rede.yaml").read_text())
    order = list(cfg["network"]["wifis"]["wlan0"]["access-points"])
    print("Prioridade Wi-Fi:", " > ".join(order), flush=True)
    bad_since = None
    last_ssid = None
    attempts = {}
    stage = 0
    while True:
        now = time.monotonic()
        configured = redes_configuradas()
        for priority, name in enumerate(reversed(order), 1):
            if name in configured:
                idx, _ = configured[name]
                if wpa("get_network", idx, "priority") != str(priority):
                    wpa("set_network", idx, "priority", str(priority))
        state = campos(wpa("status"))
        ssid = state.get("ssid") if state.get("wpa_state") == "COMPLETED" else None
        if ssid != last_ssid:
            print("Associação:", ssid or "desconectada", flush=True)
            last_ssid = ssid
        if ssid and gateway_ok():
            bad_since, stage = None, 0
        else:
            if bad_since is None:
                bad_since = now
            elapsed = now - bad_since
            if elapsed >= 75:
                print("Wi-Fi sem conectividade: reiniciando a associação e o DHCP de wlan0", flush=True)
                run("systemctl", "restart", "netplan-wpa-wlan0.service")
                run("networkctl", "reconfigure", "wlan0")
                bad_since, stage = now, 0
            elif ssid and elapsed >= 40 and stage < 2:
                print("Reconfigurando DHCP em wlan0", flush=True)
                run("networkctl", "reconfigure", "wlan0")
                stage = 2
            elif ssid and elapsed >= 15 and stage < 1:
                print("Renovando DHCP em wlan0", flush=True)
                run("networkctl", "renew", "wlan0")
                stage = 1
        if ssid != order[0]:
            wpa("scan")
            time.sleep(4)
            visible = visiveis()
            for name in order:
                if name == ssid:
                    break
                if name not in visible or name not in configured:
                    continue
                idx, flags = configured[name]
                if "DISABLED" in flags or now - attempts.get(name, -1e9) < 45:
                    continue
                attempts[name] = now
                print("Tentando associação a", name, flush=True)
                if wpa("select_network", idx) == "OK":
                    # select_network temporarily disables all other configured SSIDs.
                    wpa("enable_network", "all")
                break
        time.sleep(8)


if __name__ == "__main__":
    main()
