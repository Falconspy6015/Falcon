#!/usr/bin/env bash
set -e

PID_FILE="/tmp/ffmpeg_record.pid"
OUT_DIR="$HOME/Videos/Screencasts"
mkdir -p "$OUT_DIR"

if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    kill -INT "$(cat "$PID_FILE")"
    rm -f "$PID_FILE"
    echo "Recording stopped. Saved in $OUT_DIR"
else
    RES=$(xdpyinfo | awk '/dimensions:/ {print $2; exit}')
    RES=${RES:-1920x1080}
    OUT_FILE="$OUT_DIR/recording_$(date +%Y-%m-%d_%H-%M-%S).mp4"
    nohup ffmpeg -y -video_size "$RES" -framerate 30 -f x11grab -i "${DISPLAY:-:0}" \
        -c:v libx264 -preset ultrafast -pix_fmt yuv420p "$OUT_FILE" >/tmp/ffmpeg_record.log 2>&1 &
    echo $! > "$PID_FILE"
    echo "Recording started ($RES) -> $OUT_FILE"
fi
