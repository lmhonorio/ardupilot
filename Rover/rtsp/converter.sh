#!/bin/sh
set -eu
# A reader can use an already enabled stream. Only the MAVLink camera sends POST.
origin=${SOURCE_URL#*://}
control="${SOURCE_URL%%://*}://${origin%%/*}/mjpeg"
enabled() {
  wget -Y off -T 2 -qO - "$control/status" | grep -Eq '"enabled"[[:space:]]*:[[:space:]]*true'
}
while ! enabled; do sleep 1; done
exec ffmpeg -nostats -hide_banner -loglevel warning -nostdin \
  -rw_timeout 5000000 -use_wallclock_as_timestamps 1 \
  -f mpjpeg -i "$SOURCE_URL" \
  -map 0:v:0 -an \
  -vf "fps=${VIDEO_FPS:-10},scale=${VIDEO_WIDTH:-640}:-2" \
  -c:v libx264 -threads 2 -preset ultrafast -tune zerolatency \
  -pix_fmt yuv420p -crf "${VIDEO_CRF:-23}" \
  -g "${VIDEO_FPS:-10}" -keyint_min "${VIDEO_FPS:-10}" -sc_threshold 0 -bf 0 \
  -f rtsp -rtsp_transport tcp rtsp://127.0.0.1:9001/samsung
