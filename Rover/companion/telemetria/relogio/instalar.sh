#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
install -D -m 0644 sincronizar.py /usr/local/lib/rover-hora-cube/sincronizar.py
install -D -m 0644 rover-hora-cube.service /etc/systemd/system/rover-hora-cube.service
systemctl daemon-reload
systemctl enable rover-hora-cube.service
