#!/usr/bin/env bash
# Greenlight OS — One-Command Bench Incident Snapshot & Interactive HTML Report
#
# Triggers a manual bookmark on the live bench CMU (`glctl mark <reason>`), captures a webcam
# frame alongside the CMU's ±35s Flight Recorder incident bundle (events + raw H.264 video ring
# + hardware snapshot), renders the interactive HTML waterfall, and prints clickable URLs.
#
# Usage: ./scripts/bench-snapshot.sh [reason]

set -euo pipefail
RAW_REASON="${1:-manual_snapshot}"
REASON="$(printf '%s' "$RAW_REASON" | tr -c 'A-Za-z0-9_.-' '_' | sed 's/^_*//; s/_*$//')"
[ -n "$REASON" ] || REASON="manual_snapshot"
REPO_DIR="${REPO_DIR:-$(cd "$(dirname "$0")/.." && pwd)}"
CMU_IP="${CMU_IP:?Set CMU_IP=<bench-cmu-ip> before running bench-snapshot.sh}"
CMU_PORT="${CMU_PORT:-2323}"
GREENLIGHT_RECORDER_DIR="${GREENLIGHT_RECORDER_DIR:-$REPO_DIR/dist/recorder}"
INC_ROOT="$GREENLIGHT_RECORDER_DIR/incidents"
GREENLIGHT_PREVIEW_URL="${GREENLIGHT_PREVIEW_URL:-}"

mkdir -p "$INC_ROOT"
BEFORE=$(ls -1t "$INC_ROOT" 2>/dev/null | head -n 1 || true)

echo "Triggering Flight Recorder mark '${REASON}' on ${CMU_IP}..."
python3 - "$CMU_IP" "$CMU_PORT" "$REASON" <<'PY'
import socket, sys, time
ip, port, reason = sys.argv[1], int(sys.argv[2]), sys.argv[3]
s = socket.create_connection((ip, port), timeout=5.0)
time.sleep(0.2)
s.sendall(f"glctl mark {reason}\n".encode())
time.sleep(0.3)
s.close()
PY

TMP_CAM="$(mktemp -t gl_snap_cam.XXXXXX.jpg)"
trap 'rm -f "$TMP_CAM"' EXIT
ffmpeg -y -f avfoundation -framerate 30 -video_size 1280x720 -i 0 -frames:v 1 "$TMP_CAM" >/dev/null 2>&1 || true

echo "Waiting for 4s post-trigger incident bundle to mirror from CMU..."
NEW_INC=""
for i in $(seq 1 16); do
  LATEST=$(ls -1t "$INC_ROOT" 2>/dev/null | head -n 1 || true)
  if [ -n "$LATEST" ] && [ "$LATEST" != "$BEFORE" ] && [ -f "$INC_ROOT/$LATEST/index.html" ]; then
    NEW_INC="$LATEST"
    break
  fi
  sleep 0.75
done

if [ -z "$NEW_INC" ]; then
  echo "Warning: collector did not receive a new incident within 12s. Check collector daemon & /tmp/recorder.log on CMU." >&2
  exit 1
fi

if [ -s "$TMP_CAM" ]; then
  cp -f "$TMP_CAM" "$INC_ROOT/$NEW_INC/webcam.jpg"
  python3 "$REPO_DIR/scripts/glrec-report.py" "$INC_ROOT/$NEW_INC" >/dev/null
fi

echo "=== INCIDENT READY ==="
echo "  Path:     ${INC_ROOT}/${NEW_INC}/index.html"
if [ -n "$GREENLIGHT_PREVIEW_URL" ]; then
  BASE="${GREENLIGHT_PREVIEW_URL%/}"
  echo "  URL:      ${BASE}/incidents/${NEW_INC}/"
  echo "  All:      ${BASE}/"
fi
