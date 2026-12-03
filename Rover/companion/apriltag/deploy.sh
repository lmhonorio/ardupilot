#!/usr/bin/env bash
# Run on the PC. Builds and diagnoses only; never starts vehicle control.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
rover_root=$(cd "$here/../.." && pwd)
remote=${ROVER_REMOTE:-$(python3 "$(dirname -- "${BASH_SOURCE[0]}")/../../rede/rede_rover.py" ssh)}
[[ "$remote" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || exit 2
archive=$(mktemp --suffix=.tar.gz)
trap 'rm -f "$archive"' EXIT
tar --exclude='__pycache__' --exclude='*.pyc' -C "$rover_root" -czf "$archive" \
  python/common python/docking_apriltag python/mission_manager \
  companion/stack.py companion/config/docking_apriltag.yaml companion/config/real_apriltag.yaml companion/config/apriltags \
  companion/apriltag/Dockerfile companion/apriltag/compose.yaml
ssh -o ConnectTimeout=6 "$remote" 'mkdir -p ~/rover_apriltag/source ~/rover_apriltag/config'
scp "$archive" "$remote:rover_apriltag/source.tar.gz"
ssh "$remote" 'set -e
  cd ~/rover_apriltag
  tar -xzf source.tar.gz -C source
  docker image inspect rover-companion:jazzy >/dev/null
  docker build -f source/companion/apriltag/Dockerfile -t rover-companion:apriltag source
  cp source/companion/apriltag/compose.yaml compose.yaml
  # Do not overwrite already measured camera/tag calibration on redeployment.
  if [ ! -e config/docking_apriltag.yaml ]; then
    cp source/companion/config/docking_apriltag.yaml config/docking_apriltag.yaml
  fi
  if [ ! -e config/real_apriltag.yaml ]; then
    cp source/companion/config/real_apriltag.yaml config/real_apriltag.yaml
  fi
  mkdir -p config/apriltags
  cp source/companion/config/apriltags/* config/apriltags/
  docker compose run --rm diagnostic'
