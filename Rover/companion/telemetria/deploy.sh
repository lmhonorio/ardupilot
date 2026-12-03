#!/usr/bin/env bash
# Deploy camera visualization and telemetry only (no mission/control stack).
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/../.." && pwd)
remote=${ROVER_REMOTE:-$(python3 "$(dirname -- "${BASH_SOURCE[0]}")/../../rede/rede_rover.py" ssh)}
[[ "$remote" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || exit 2
archive=$(mktemp --suffix=.tar.gz)
trap 'rm -f "$archive"' EXIT
tar --exclude=__pycache__ -C "$root" -czf "$archive" python/common python/docking_apriltag python/mission_manager mid360/mapa_web companion/stack.py companion/config/docking_apriltag.yaml companion/apriltag companion/telemetria
ssh "$remote" 'mkdir -p ~/rover_apriltag/source ~/rover_apriltag/config ~/rover_apriltag/telemetria'
scp "$archive" "$remote:rover_apriltag/update.tar.gz"
ssh "$remote" 'set -e
cd ~/rover_apriltag
tar -xzf update.tar.gz -C source
docker build -f source/companion/apriltag/Dockerfile -t rover-companion:apriltag source
docker build -f source/companion/telemetria/Dockerfile -t rover-companion:mavros source
if [ ! -e config/docking_apriltag.yaml ]; then cp source/companion/config/docking_apriltag.yaml config/; fi
cp source/companion/telemetria/compose.yaml source/companion/telemetria/vigiar_link.py telemetria/
cd telemetria
docker compose up -d'
