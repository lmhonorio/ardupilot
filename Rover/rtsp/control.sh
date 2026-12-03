#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
case "${1:-status}" in
  up) docker compose -f "$here/compose.yaml" up -d --remove-orphans ;;
  down) docker compose -f "$here/compose.yaml" down ;;
  status) docker compose -f "$here/compose.yaml" ps ;;
  logs) docker compose -f "$here/compose.yaml" logs --tail 50 -f ;;
  test-video)
    exec docker exec -it rover-rtsp ffmpeg -hide_banner -loglevel warning \
      -re -f lavfi -i testsrc2=size=640x360:rate=15 \
      -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
      -g 15 -an -rtsp_transport tcp -f rtsp rtsp://127.0.0.1:9001/teste ;;
  *) echo 'Uso: control.sh {up|down|status|logs|test-video}'; exit 2 ;;
esac
