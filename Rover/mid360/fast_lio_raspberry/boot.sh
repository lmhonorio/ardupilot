#!/usr/bin/env bash
# Executado na Raspberry pelo serviço de usuário rover-fast-lio.
set -euo pipefail
cd "$(dirname -- "$0")"
sensor=$(python3 -c 'import json; print(json.load(open("../mid360.json"))["lidar_configs"][0]["ip"])')
ping -I eth0 -c 1 -W 2 "$sensor" >/dev/null || {
  echo "Aguardando o MID360 ($sensor) na eth0." >&2
  exit 1
}
docker compose -f ../compose.yaml up -d driver
docker compose up -d adapter fastlio
docker exec rover-mid360-fastlio timeout 30 /opt/rover/Rover/companion/entrypoint.sh \
  python3 /test/verificar.py --docking --seconds 9
