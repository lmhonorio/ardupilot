#!/usr/bin/env bash
# Executado na Raspberry pelo serviço de usuário rover-fast-lio.
set -euo pipefail
cd "$(dirname -- "$0")"
sensor=$(python3 -c 'import json; print(json.load(open("../mid360.json"))["lidar_configs"][0]["ip"])')
ping -I eth0 -c 1 -W 2 "$sensor" >/dev/null || {
  echo "Aguardando o MID360 ($sensor) na eth0." >&2
  exit 1
}
docker compose -f ../compose.yaml up -d --no-recreate driver
docker compose up -d --no-recreate adapter fastlio
docker exec rover-mid360-fastlio timeout 30 /opt/rover/Rover/companion/entrypoint.sh \
  ros2 topic echo /lio_pi/odometry nav_msgs/msg/Odometry --once --qos-reliability best_effort --field header.stamp
