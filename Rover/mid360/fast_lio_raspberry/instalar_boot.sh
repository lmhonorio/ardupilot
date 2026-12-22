#!/usr/bin/env bash
# Execute no PC, após instalar o driver, o adaptador e o FAST-LIO na Raspberry.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
remote=${ROVER_REMOTE:-$(python3 "$here/../../rede/rede_rover.py" ssh)}
[[ "$remote" =~ ^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$ ]] || exit 2
ssh "$remote" 'test -r ~/mid360/compose.yaml && test -r ~/mid360/fast_lio_raspberry/compose.yaml && mkdir -p ~/.config/systemd/user'
scp "$here"/{boot.sh,monitor_relogio.py,verificar.py,compose.yaml} "$remote:mid360/fast_lio_raspberry/"
scp "$here/../compose.yaml" "$remote:mid360/"
scp "$here/rover-fast-lio.service" "$remote:.config/systemd/user/rover-fast-lio.service"
ssh "$remote" 'set -e; loginctl enable-linger; systemctl --user daemon-reload; systemctl --user enable --now rover-fast-lio.service'
