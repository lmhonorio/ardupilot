#!/usr/bin/env bash
# Re-resolve the stable USB by-id after unplug/replug; leave camera running.
set -euo pipefail
remote=${ROVER_REMOTE:-$(python3 "$(dirname -- "${BASH_SOURCE[0]}")/../../rede/rede_rover.py" ssh)}
[[ "$remote" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || exit 2
ssh -o ConnectTimeout=6 "$remote" 'set -e
cd ~/rover_apriltag/telemetria
docker compose up -d --force-recreate link
docker compose restart mavros'
