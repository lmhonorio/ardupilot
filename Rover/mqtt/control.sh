#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
case "${1:-status}" in
  up) docker compose -f "$here/compose.yaml" up -d ;;
  down) docker compose -f "$here/compose.yaml" down ;;
  status) docker compose -f "$here/compose.yaml" ps ;;
  logs) docker compose -f "$here/compose.yaml" logs --tail 50 -f ;;
  test) shift; exec /usr/bin/python3 "$here/testar.py" "$@" ;;
  *) echo 'Uso: control.sh {up|down|status|logs|test [--host IP]}'; exit 2 ;;
esac
