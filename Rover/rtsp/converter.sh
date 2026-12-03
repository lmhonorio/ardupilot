#!/bin/sh
set -eu
# MediaMTX invokes this hook for the first RTSP reader and interrupts it after the last.
origin=${SOURCE_URL#*://}
control="${SOURCE_URL%%://*}://${origin%%/*}/mjpeg"
child=
status() { wget -Y off -T 2 -qO - "$control/status"; }
post() { wget -Y off -T 2 -qO /dev/null --post-data='' "$control/$1"; }
release() {
  trap '' INT TERM HUP
  if [ -n "$child" ]; then
    kill -TERM "$child" 2>/dev/null || true
    wait "$child" 2>/dev/null || true
  fi
  for delay in 0.3 0.5 1 1; do
    sleep "$delay"
    state=$(status) || continue
    if echo "$state" | grep -Eq '"enabled"[[:space:]]*:[[:space:]]*false'; then return; fi
    if echo "$state" | grep -Eq '"clients"[[:space:]]*:[[:space:]]*0[[:space:]]*[,}]'; then
      if post off; then return; fi
    fi
  done
}
trap release EXIT
trap 'exit 0' INT TERM HUP
state=$(status)
if ! echo "$state" | grep -Eq '"enabled"[[:space:]]*:[[:space:]]*true'; then post on; fi
ffmpeg -nostats -hide_banner -loglevel warning -nostdin \
  -rw_timeout 5000000 -use_wallclock_as_timestamps 1 \
  -f mpjpeg -i "$SOURCE_URL" \
  -map 0:v:0 -an \
  -vf "fps=${VIDEO_FPS:-10},scale=${VIDEO_WIDTH:-640}:-2" \
  -c:v libx264 -threads 2 -preset ultrafast -tune zerolatency \
  -pix_fmt yuv420p -crf "${VIDEO_CRF:-23}" \
  -g "${VIDEO_FPS:-10}" -keyint_min "${VIDEO_FPS:-10}" -sc_threshold 0 -bf 0 \
  -f rtsp -rtsp_transport tcp rtsp://127.0.0.1:9001/samsung &
child=$!
wait "$child"
