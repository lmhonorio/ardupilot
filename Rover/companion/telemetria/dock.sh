#!/usr/bin/env bash
# Execute no desktop. O controlador e os dois domínios ROS rodam na Raspberry.
set -euo pipefail
if [[ $# -lt 1 || $# -gt 2 || ! $1 =~ ^[0-9]+$ || ( $# == 2 && $2 != --verificar ) ]]; then
    echo 'Uso: dock.sh ID [--verificar]' >&2
    exit 2
fi
remote=${ROVER_REMOTE:-$(python3 "$(dirname -- "${BASH_SOURCE[0]}")/../../rede/rede_rover.py" ssh)}
[[ "$remote" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || exit 2
exec ssh -T -o BatchMode=yes -o ConnectTimeout=20 -o IPQoS=none "$remote" \
    "cd ~/rover_apriltag/telemetria && docker compose run --rm -T --no-deps --name rover-docking-apriltag docking python -u -m docking_apriltag.entrar $1 ${2:-}"
