#!/usr/bin/env python3
"""
Greenlight OS — Standardized Push-Button UART2 HIL Bench Runner (#66)

Runs deterministic, zero-flash-write hardware-in-the-loop verification against
a clean `bench=0` Mazda Connect Gen-1 bench CMU over UART2 (115200 8N1) without
requiring telnet or bench-only kernel builds.

All lab/network parameters are supplied via CLI flags or environment variables
(zero hardcoded private IPs, hostnames, serial devices, MACs, or credentials):
  GL_BENCH_UART       Serial UART2 path (e.g. /dev/ttyUSB0)
  GL_BENCH_CMU_IP     Temporary eth0 CIDR configured AFTER Gate 1 cold-eth0 check
  GL_BENCH_PROBE_URL  HTTP base URL serving ARMv7 probes (drag_60fps, ab_wire_prof,
                      glrec_stat, udp_send) and the generated gate script
  GL_BENCH_IFACE      Wireless AP interface on CMU (default: wlan0)
  GL_BENCH_OUT_DIR    Output directory for logs + summary.json

Profiles:
  smoke  Fast ~75 s 5-gate regression check (Zero-Brick, Wi-Fi/AC_VO, RG16 cam,
         GC2000 60 fps + hot-screen, Siri + knob coalescing)
  full   Full 6-gate release verification including sustained wireless CarPlay soak
  cprxd  Focused pure-GPL-3.0 wireless CarPlay receiver parity gate (#67 cprxd oracle)
"""

import argparse
import functools
import http.server
import ipaddress
import json
import os
import re
import select
import shlex
import shutil
import socketserver
import sys
import tempfile
import termios
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple


DEFAULT_BAUD = 115200
MAX_UART_LINE_BYTES = 220

_RE_IFACE = re.compile(r"^[A-Za-z0-9_.-]{1,15}$")
_RE_CMU_PATH = re.compile(r"^/[A-Za-z0-9_./-]+$")
_RE_SHA256 = re.compile(r"^[0-9a-f]{64}$")
_RE_PROBE_URL = re.compile(r"^https?://[A-Za-z0-9._:/-]+$")


def validate_iface(iface: str) -> str:
    if not _RE_IFACE.fullmatch(iface):
        raise ValueError(f"invalid interface name: {iface!r}")
    return iface


def validate_expect_sha(path: str, sha: str) -> Tuple[str, str]:
    sha_l = sha.lower()
    if not _RE_CMU_PATH.fullmatch(path) or ".." in path.split("/"):
        raise ValueError(f"invalid expected binary path: {path!r}")
    if not _RE_SHA256.fullmatch(sha_l):
        raise ValueError(f"invalid expected SHA-256 hex: {sha!r}")
    return path, sha_l


def validate_cmu_ip(val: str) -> str:
    if "/" not in val:
        raise ValueError(f"cmu_ip must include CIDR prefix (e.g. 192.0.2.99/24): {val!r}")
    iface = ipaddress.ip_interface(val)
    return str(iface)


def validate_host_ip(val: str) -> str:
    addr = ipaddress.ip_address(val)
    return str(addr)


def validate_probe_url(url: str) -> str:
    trimmed = url.rstrip("/")
    if not _RE_PROBE_URL.fullmatch(trimmed):
        raise ValueError(f"invalid probe URL: {url!r}")
    return trimmed


def validate_durations(drag_sec: int, soak_sec: int) -> Tuple[int, int]:
    if drag_sec <= 0 or drag_sec > 600:
        raise ValueError(f"drag_sec must be in 1..600, got {drag_sec}")
    if soak_sec < 0 or soak_sec > 3600:
        raise ValueError(f"soak_sec must be in 0..3600, got {soak_sec}")
    return drag_sec, soak_sec


STAGE_FILES = ("drag_60fps", "ab_wire_prof", "glrec_stat", "udp_send", "hil_gates.sh")


def build_stage_commands(cmu_ip: str, probe_url: str) -> List[str]:
    """Return UART2-safe (<220B) eth0 carrier-wait + probe staging commands."""
    cmds = ["mkdir -p /tmp/hil"]
    if cmu_ip:
        cmu_ip_v = validate_cmu_ip(cmu_ip)
        cmds.append(f"ip addr add {shlex.quote(cmu_ip_v)} dev eth0 2>/dev/null; ip link set eth0 up")
        cmds.append(
            "i=0; while [ $i -lt 16 ]; do grep -q '^1$' /sys/class/net/eth0/carrier 2>/dev/null && break; "
            "usleep 500000 2>/dev/null || sleep 1; i=$((i+1)); done"
        )
        cmds.append("echo ETH0_CARRIER=$(cat /sys/class/net/eth0/carrier 2>/dev/null || echo 0)")
    probe_url_v = validate_probe_url(probe_url)
    for f in STAGE_FILES:
        url_q = shlex.quote(f"{probe_url_v}/{f}")
        dst_q = shlex.quote(f"/tmp/hil/{f}")
        tag = f.replace(".", "_")
        cmds.append(f"wget -q -O {dst_q} {url_q} && chmod +x {dst_q}; echo STAGE_RC_{tag}=$?")
    return cmds


def verify_stage_output(stage_text: str) -> Tuple[bool, str]:
    """Verify every staged probe exited 0 (fail-fast before executing hil_gates.sh)."""
    carrier = parse_scalar(stage_text, "ETH0_CARRIER")
    failed: List[str] = []
    for f in STAGE_FILES:
        tag = f.replace(".", "_")
        rc = parse_scalar(stage_text, f"STAGE_RC_{tag}")
        if rc != "0":
            failed.append(f"{f}(rc={rc or 'MISSING'})")
    if failed:
        return False, f"eth0_carrier={carrier} failed={','.join(failed)}"
    return True, f"eth0_carrier={carrier} staged={len(STAGE_FILES)}/{len(STAGE_FILES)}"


def build_gate1_commands() -> List[str]:
    """Return UART2-safe (<220B) Gate 1 Zero-Brick + Audio + Direct BlueZ D-Bus commands."""
    return [
        "echo ETH0_COLD=$(cat /sys/class/net/eth0/operstate 2>/dev/null)",
        "echo CMDLINE=$(cat /proc/cmdline)",
        "echo MMCBLK=$(ls /dev/mmcblk* 2>/dev/null | wc -l)",
        "echo MTD=$(ls /dev/mtd* 2>/dev/null | wc -l)",
        "echo OOPS=$(dmesg | grep -icE 'oops|BUG:|Call Trace|kernel panic')",
        "echo BOOT_VOL_HUD=$(awk '/^\\[[0-5]?[0-9]\\./' /tmp/greenlightd.log 2>/dev/null | grep -ic 'VOL_HUD')",
        "echo BTCTL_COUNT=$( (ps 2>/dev/null | grep '[b]luetoothctl'; grep 'GREENLIGHT_BLUEZ_PTY' /tmp/greenlightd.log 2>/dev/null) | wc -l )",
        "echo BLUEZ_DBUS_READY=$(grep 'GREENLIGHT_BLUEZ_DBUS_READY' /tmp/greenlightd.log 2>/dev/null | wc -l)",
        "dd if=/dev/zero bs=4096 count=48 2>/dev/null | aplay -q -D hw:0,0 -f S16_LE -r 48000 -c 2; echo APLAY_RC=$?",
        "arecord -q -D plughw:0,0 -f S16_LE -r 16000 -c 1 -d 1 /tmp/hil_mic.wav; echo ARECORD_RC=$?; rm -f /tmp/hil_mic.wav",
    ]


def build_gate_script(
    profile: str,
    iface: str,
    drag_sec: int,
    soak_sec: int,
    expect_shas: List[Tuple[str, str]],
) -> str:
    """Render the POSIX sh gate script executed on the bench CMU (BusyBox ash)."""
    iface_v = validate_iface(iface)
    drag_v, soak_v = validate_durations(drag_sec, soak_sec)
    validated_shas = [validate_expect_sha(p, h) for p, h in expect_shas]

    sha_lines = [
        f"check_sha {shlex.quote(path)} {shlex.quote(expected)}"
        for path, expected in validated_shas
    ]
    sha_block = "\n".join(sha_lines) if sha_lines else 'echo "NO_EXPECTED_SHAS_CONFIGURED"'

    run_cam = "1" if profile in ("smoke", "full") else "0"
    run_ui = "1" if profile in ("smoke", "full") else "0"
    run_soak = "1" if profile in ("full", "cprxd") and soak_v > 0 else "0"

    return rf"""#!/bin/sh
set -u

IFACE={shlex.quote(iface_v)}
DRAG_SEC={shlex.quote(str(drag_v))}
SOAK_SEC={shlex.quote(str(soak_v))}
RUN_CAM={shlex.quote(run_cam)}
RUN_UI={shlex.quote(run_ui)}
RUN_SOAK={shlex.quote(run_soak)}
REC_FILE=$(ls /tmp/greenlight-recorder/sessions/*/events.glrec 2>/dev/null | head -n 1)
REC_ACTIVE=0
[ -n "$REC_FILE" ] && [ -r "$REC_FILE" ] && REC_ACTIVE=1

check_sha() {{
  P="$1"
  EXP="$2"
  GOT=$(sha256sum "$P" 2>/dev/null | awk '{{print $1}}')
  if [ "$GOT" = "$EXP" ]; then
    echo "SHA_MATCH path=$P sha=$GOT"
  else
    echo "SHA_MISMATCH path=$P expected=$EXP got=${{GOT:-MISSING}}"
  fi
}}

fd_count_for_pid() {{
  P="$1"
  if [ -n "$P" ] && [ -d "/proc/$P/fd" ]; then
    ls "/proc/$P/fd" 2>/dev/null | wc -l | awk '{{print $1+0}}'
  else
    echo 0
  fi
}}

sta_metrics() {{
  iw dev "$IFACE" station dump 2>/dev/null | awk '
    /rx packets:/ {{ rxp=$3 }}
    /tx packets:/ {{ txp=$3 }}
    /tx retries:/ {{ txr=$3 }}
    /tx failed:/ {{ txf=$3 }}
    /signal avg:/ {{ sig=$3 }}
    /beacon interval:/ {{ bi=$3 }}
    /connected time:/ {{ ct=$3 }}
    /rx bitrate:/ {{ $1=$2=""; br=$0; sub(/^ +/,"",br) }}
    END {{ printf "rxp=%s txp=%s txr=%s txf=%s sig=%s bi=%s conn=%s br=\"%s\"\n", rxp+0, txp+0, txr+0, txf+0, sig, bi+0, ct+0, br }}
  '
}}

proc_snap() {{
  TAG="$1"
  echo "PROC_SNAP tag=$TAG uptime=$(cut -d' ' -f1 /proc/uptime)"
  for name in greenlightd greenlight-vpu greenlight-carplay-rx greenlight-v4l2-cam greenlight-recorder; do
    p=$(pidof "$name" 2>/dev/null | awk '{{print $1}}')
    if [ "$name" = "greenlight-carplay-rx" ] && [ -z "$p" ]; then
      p=$(pidof cprxd 2>/dev/null | awk '{{print $1}}')
    fi
    if [ -n "$p" ]; then
      fds=$(fd_count_for_pid "$p")
      rss=$(awk '/VmRSS:/{{print $2}}' "/proc/$p/status" 2>/dev/null || echo 0)
      echo "PROC_ROW tag=$TAG name=$name pid=$p fds=$fds rss_kb=$rss"
    else
      echo "PROC_ROW tag=$TAG name=$name pid=0 fds=0 rss_kb=0"
    fi
  done
}}

echo "=== GATE2_START ==="
echo "RECORDER_ACTIVE=$REC_ACTIVE"
{sha_block}
echo "SLEEP_AUTH=$(cat /sys/kernel/debug/ieee80211/phy0/wlcore/sleep_auth 2>/dev/null || echo ERR)"
echo "HOSTAPD_BEACON_INT=$(grep '^beacon_int=' /tmp/hostapd.conf /etc/hostapd.conf 2>/dev/null | head -n 1 | cut -d= -f2)"
echo "HOSTAPD_UAPSD=$(grep '^uapsd_advertisement_enabled=' /tmp/hostapd.conf /etc/hostapd.conf 2>/dev/null | head -n 1 | cut -d= -f2)"
echo "HOSTAPD_AP_EDCA_COUNT=$(grep -c '^tx_queue_data[0-3]_' /tmp/hostapd.conf /etc/hostapd.conf 2>/dev/null | head -n 1 || true)"
grep -h 'WIFI_AUTO_CHANNEL' /run/greenlight/wifi-auto-channel /tmp/*.log 2>/dev/null | head -n 2 || true

i=0
while [ "$i" -lt 35 ]; do
  if grep -qE 'stage=(screen_first_idr|first_idr|carplay_first_frame_rx)|SCREEN_FIRST_IDR' /tmp/carplay-rx.log 2>/dev/null; then
    break
  fi
  sleep 1
  i=$((i + 1))
done
echo "CARPLAY_LIVE_WAITED=$i"
RX_PID=$(pidof greenlight-carplay-rx 2>/dev/null | awk '{{print $1}}')
[ -z "$RX_PID" ] && RX_PID=$(pidof cprxd 2>/dev/null | awk '{{print $1}}')
echo "RX_PID=${{RX_PID:-0}}"

glctl view carplay >/dev/null 2>&1 || true
sleep 1
STA_B=$(sta_metrics)
if [ "$REC_ACTIVE" = "1" ]; then
  REC_B=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
else
  REC_B=0
fi
/tmp/hil/ab_wire_prof "$IFACE" $((DRAG_SEC + 1)) > /tmp/hil/wire_g2.out 2>&1 &
WPID=$!
usleep 200000 2>/dev/null || sleep 1
/tmp/hil/drag_60fps "$DRAG_SEC" 60
wait "$WPID" 2>/dev/null || true
STA_A=$(sta_metrics)
echo "G2_STA_BEFORE $STA_B"
echo "G2_STA_AFTER $STA_A"
cat /tmp/hil/wire_g2.out
if [ "$REC_ACTIVE" = "1" ]; then
  REC_E=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
  /tmp/hil/glrec_stat "$REC_FILE" "$REC_B" "$REC_E"
else
  echo "GLREC_SKIPPED reason=recorder_disabled"
fi
echo "--- CPRXD_TELEMETRY_START ---"
grep -E '^BOOT_STAGE ' /tmp/carplay-rx.log 2>/dev/null | head -n 120 || true
grep -E 'LIFE +cprxd\]' /tmp/carplay-rx.log 2>/dev/null | grep -v 'SCREEN_CADENCE' | head -n 120 || true
grep -E 'LIFE +cprxd\].*SCREEN_CADENCE' /tmp/carplay-rx.log 2>/dev/null | tail -n 10 || true
echo "--- CPRXD_TELEMETRY_END ---"
echo "CPRXD_ERROR_COUNT=$(grep -E 'ERROR cprxd\]|CARPLAY_MFI_ERROR|CARPLAY_PAIR_VERIFY_FAIL|SCREEN_ERROR:|BT_ERROR:' /tmp/carplay-rx.log 2>/dev/null | wc -l | awk '{{print $1+0}}')"
echo "CPRXD_AUDIO_TRIMS=$(grep -iE 'Trimmed src buffer|Missing audio|trims=[1-9]|audio_trims=[1-9]' /tmp/carplay-rx.log 2>/dev/null | wc -l | awk '{{print $1+0}}')"
echo "=== GATE2_END ==="

if [ "$RUN_CAM" = "1" ]; then
  echo "=== GATE3_START ==="
  media-ctl -d /dev/media0 -p 2>/dev/null | awk '/ipu2_ic_prpvf/{{p=1}} p{{print}} /^$/{{if(p) p=0}}' | head -n 20 || true
  v4l2-ctl -d /dev/video6 --get-fmt-video 2>/dev/null || true
  grep -E 'V4L2_CAM_(RG16|FMT|STREAMON):' /tmp/v4l2_cam.log 2>/dev/null | tail -n 6 || true
  [ -S /run/greenlight/camera.sock ] && echo "CAM_SOCK=1" || echo "CAM_SOCK=0"
  GD_PID=$(pidof greenlightd 2>/dev/null | awk '{{print $1}}')
  CAM_PID=$(pidof greenlight-v4l2-cam 2>/dev/null | awk '{{print $1}}')
  echo "G3_FD_BEFORE gd=$(fd_count_for_pid "$GD_PID") cam=$(fd_count_for_pid "$CAM_PID")"
  M3=$(wc -l < /tmp/greenlightd.log)
  C3=$(wc -l < /tmp/v4l2_cam.log 2>/dev/null || echo 0)
  for c in 1 2; do
    glctl reverse 1 >/dev/null 2>&1; sleep 3
    glctl reverse 0 >/dev/null 2>&1; sleep 3
  done
  GD_PID_A=$(pidof greenlightd 2>/dev/null | awk '{{print $1}}')
  CAM_PID_A=$(pidof greenlight-v4l2-cam 2>/dev/null | awk '{{print $1}}')
  echo "G3_FD_AFTER gd=$(fd_count_for_pid "$GD_PID_A") cam=$(fd_count_for_pid "$CAM_PID_A")"
  tail -n +$((M3 + 1)) /tmp/greenlightd.log | grep -E 'REVERSE_STATE:|UI_FPS:|VIP_CAM_PWR_EN|EGL.*ERR' || true
  tail -n +$((C3 + 1)) /tmp/v4l2_cam.log 2>/dev/null | tail -n 10 || true
  echo "G3_EGL_ERRORS=$(grep -icE 'EGL.*ERR|eglCreateImage.*fail|GL_ERROR' /tmp/greenlightd.log 2>/dev/null || true)"
  echo "=== GATE3_END ==="
fi

if [ "$RUN_UI" = "1" ]; then
  echo "=== GATE4_START ==="
  glctl view carplay >/dev/null 2>&1; sleep 2
  glctl home >/dev/null 2>&1; sleep 2
  glctl view carplay >/dev/null 2>&1; sleep 2
  glctl home >/dev/null 2>&1; sleep 2
  M4A=$(wc -l < /tmp/greenlightd.log)
  sleep 10
  echo "G4_HOME_STEADY_MISSED=$(tail -n +$((M4A + 1)) /tmp/greenlightd.log | grep -c 'missed_vsync=[1-9]' || true)"
  M4B=$(wc -l < /tmp/greenlightd.log)
  for k in 1 2 3 4; do glctl vol 1 >/dev/null 2>&1; usleep 220000 2>/dev/null || true; done
  for k in 1 2 3 4; do glctl vol -1 >/dev/null 2>&1; usleep 220000 2>/dev/null || true; done
  sleep 4
  echo "G4_HOME_VOL_MISSED=$(tail -n +$((M4B + 1)) /tmp/greenlightd.log | grep -c 'missed_vsync=[1-9]' || true)"
  glctl view settings >/dev/null 2>&1; sleep 2
  M4C=$(wc -l < /tmp/greenlightd.log)
  for k in 1 2 3; do glctl knob 1 >/dev/null 2>&1; usleep 220000 2>/dev/null || true; done
  sleep 4
  tail -n +$((M4C + 1)) /tmp/greenlightd.log | grep 'UI_FPS:' || true
  echo "G4_SETTINGS_MISSED=$(tail -n +$((M4C + 1)) /tmp/greenlightd.log | grep -c 'missed_vsync=[1-9]' || true)"
  RX4=$(wc -l < /tmp/carplay-rx.log)
  glctl view carplay >/dev/null 2>&1; sleep 2
  glctl home >/dev/null 2>&1; sleep 2
  glctl view carplay >/dev/null 2>&1; sleep 2
  TD=$(tail -n +$((RX4 + 1)) /tmp/carplay-rx.log | grep -icE 'setup_screen|SCREEN_SETUP|teardown|disconnect|SESSION_DISCONNECTED|first_idr|SCREEN_FIRST_IDR' || true)
  echo "G4_HOT_SCREEN_TEARDOWNS=$TD"
  echo "=== GATE4_END ==="
fi

echo "=== GATE5_START ==="
echo "RECORDER_ACTIVE=$REC_ACTIVE"
glctl view carplay >/dev/null 2>&1; sleep 1
RX5=$(wc -l < /tmp/carplay-rx.log)
/tmp/hil/ab_wire_prof "$IFACE" 7 > /tmp/hil/wire_g5.out 2>&1 &
WPID=$!
usleep 200000 2>/dev/null || true
/tmp/hil/udp_send 49877 '{{"v":1,"ts_ms":1,"cmd":{{"type":"send_hid","action":{{"kind":"siriVoicePulse"}}}}}}'
sleep 2
/tmp/hil/drag_60fps 4 60
wait "$WPID" 2>/dev/null || true
cat /tmp/hil/wire_g5.out
echo "G5_LIFE_LINES=$(tail -n +$((RX5 + 1)) /tmp/carplay-rx.log | grep -c 'LIFE' || true)"
echo "G5_BACKPRESSURE=$(tail -n +$((RX5 + 1)) /tmp/carplay-rx.log | grep -c 'CARPLAY_MIC_TX_BACKPRESSURE' || true)"
echo "G5_EV_TIMEOUTS=$(tail -n +$((RX5 + 1)) /tmp/carplay-rx.log | grep -c 'CARPLAY_EVENTS_INFLIGHT_TIMEOUT' || true)"
echo "G5_AUDIO_TRIMS=$(tail -n +$((RX5 + 1)) /tmp/carplay-rx.log | grep -icE 'Trimmed src buffer|Missing audio|trims=[1-9]|audio_trims=[1-9]' || true)"
echo "G5_CPRXD_ERRORS=$(tail -n +$((RX5 + 1)) /tmp/carplay-rx.log | grep -cE 'ERROR cprxd\]|CARPLAY_MFI_ERROR|CARPLAY_PAIR_VERIFY_FAIL|SCREEN_ERROR:|BT_ERROR:' || true)"
sleep 1
if [ "$REC_ACTIVE" = "1" ]; then
  BK=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
else
  BK=0
fi
i=0
while [ "$i" -lt 30 ]; do
  /tmp/hil/udp_send 49876 "K 0 0 0 0 0 1"
  i=$((i + 1))
done
sleep 1
echo "--- G5_KNOB_BURST ---"
if [ "$REC_ACTIVE" = "1" ]; then
  EK=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
  /tmp/hil/glrec_stat "$REC_FILE" "$BK" "$EK" | grep -E 'GLREC_COUNTS|EV_RTT'
else
  echo "GLREC_SKIPPED reason=recorder_disabled"
fi
echo "=== GATE5_END ==="

if [ "$RUN_SOAK" = "1" ]; then
  echo "=== GATE6_START ==="
  echo "RECORDER_ACTIVE=$REC_ACTIVE"
  glctl view carplay >/dev/null 2>&1; sleep 1
  T0=$(cut -d. -f1 /proc/uptime)
  RX6=$(wc -l < /tmp/carplay-rx.log)
  if [ "$REC_ACTIVE" = "1" ]; then
    REC6B=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
  else
    REC6B=0
  fi
  STA6B=$(sta_metrics)
  proc_snap "SOAK_START"
  while true; do
    TNOW=$(cut -d. -f1 /proc/uptime)
    EL=$((TNOW - T0))
    [ "$EL" -ge "$SOAK_SEC" ] && break
    /tmp/hil/drag_60fps 10 60
    REM=$((SOAK_SEC - ($(cut -d. -f1 /proc/uptime) - T0)))
    [ "$REM" -le 0 ] && break
    SLEEP_STEP=35
    [ "$REM" -lt "$SLEEP_STEP" ] && SLEEP_STEP="$REM"
    sleep "$SLEEP_STEP"
  done
  STA6A=$(sta_metrics)
  proc_snap "SOAK_END"
  echo "G6_ELAPSED=$(($(cut -d. -f1 /proc/uptime) - T0))"
  echo "G6_STA_BEFORE $STA6B"
  echo "G6_STA_AFTER $STA6A"
  if [ "$REC_ACTIVE" = "1" ]; then
    REC6E=$(wc -c < "$REC_FILE" 2>/dev/null || echo 0)
    /tmp/hil/glrec_stat "$REC_FILE" "$REC6B" "$REC6E"
  else
    echo "GLREC_SKIPPED reason=recorder_disabled"
  fi
  echo "G6_DISCONNECTS=$(tail -n +$((RX6 + 1)) /tmp/carplay-rx.log | grep -icE 'disconnect|SESSION_DISCONNECTED|teardown|session.*closed|rtsp.*closed' || true)"
  echo "G6_AUDIO_TRIMS=$(tail -n +$((RX6 + 1)) /tmp/carplay-rx.log | grep -icE 'Trimmed src buffer|Missing audio|trims=[1-9]|audio_trims=[1-9]' || true)"
  echo "G6_CPRXD_ERRORS=$(tail -n +$((RX6 + 1)) /tmp/carplay-rx.log | grep -cE 'ERROR cprxd\]|CARPLAY_MFI_ERROR|CARPLAY_PAIR_VERIFY_FAIL|SCREEN_ERROR:|BT_ERROR:' || true)"
  echo "G6_SCREEN_CADENCE=$(grep -cE 'LIFE +cprxd\].*SCREEN_CADENCE' /tmp/carplay-rx.log 2>/dev/null || true)"
  echo "G6_SUPERVISE_RESTARTS=$(grep -hic 'starting (attempt=[2-9]' /tmp/*.log 2>/dev/null | awk '{{s+=$1}} END{{print s+0}}')"
  echo "G6_DMESG_OOPS=$(dmesg | grep -icE 'oops|BUG:|Call Trace|panic' || true)"
  echo "=== GATE6_END ==="
fi
"""


def parse_kv_line(text: str, prefix: str) -> Dict[str, str]:
    """Extract key=value pairs from the first line starting with prefix."""
    for line in text.splitlines():
        s = line.strip()
        if s.startswith(prefix):
            return dict(re.findall(r'([A-Za-z0-9_]+)=("[^"]*"|\S+)', s))
    return {}


def parse_scalar(text: str, key: str) -> Optional[str]:
    m = re.search(rf"^{re.escape(key)}=(.*)$", text, re.MULTILINE)
    return m.group(1).strip() if m else None


def _slice_section(text: str, start_marker: str, end_marker: str) -> Optional[str]:
    s = text.find(start_marker)
    if s < 0:
        return None
    e = text.find(end_marker, s + len(start_marker))
    if e < 0:
        return None
    return text[s:e]


def _is_recorder_disabled(section: str) -> bool:
    rec = parse_scalar(section, "RECORDER_ACTIVE")
    if rec == "0":
        return True
    if rec == "1":
        return False
    return bool(re.search(r"^GLREC_SKIPPED\b", section, re.MULTILINE))


def _check_soak_fd_leaks(g6_sec: str, recorder_optional: bool = False) -> Tuple[bool, List[str]]:
    start_rows: Dict[str, Tuple[int, int]] = {}
    end_rows: Dict[str, Tuple[int, int]] = {}
    for line in g6_sec.splitlines():
        if not line.strip().startswith("PROC_ROW "):
            continue
        kv = dict(re.findall(r"([A-Za-z0-9_]+)=(\S+)", line))
        tag = kv.get("tag")
        name = kv.get("name")
        pid_s = kv.get("pid")
        fds_s = kv.get("fds")
        if not (tag and name and pid_s and fds_s and pid_s.isdigit() and fds_s.isdigit()):
            continue
        pair = (int(pid_s), int(fds_s))
        if tag == "SOAK_START":
            start_rows[name] = pair
        elif tag == "SOAK_END":
            end_rows[name] = pair

    issues: List[str] = []
    if not start_rows:
        issues.append("missing_SOAK_START")
    if not end_rows:
        issues.append("missing_SOAK_END")
    if issues:
        return False, issues

    all_names = sorted(set(start_rows.keys()) | set(end_rows.keys()))
    checked = 0
    for name in all_names:
        if name not in start_rows or name not in end_rows:
            issues.append(f"{name}:missing_snapshot")
            continue
        s_pid, s_fd = start_rows[name]
        e_pid, e_fd = end_rows[name]
        # In slim bench=0 images greenlight-recorder is intentionally disabled (pid=0 at both ends).
        if recorder_optional and name == "greenlight-recorder" and s_pid == 0 and e_pid == 0:
            continue
        checked += 1
        if s_pid <= 0 or e_pid <= 0:
            issues.append(f"{name}:pid_zero({s_pid}->{e_pid})")
        elif e_pid != s_pid:
            issues.append(f"{name}:pid_restarted({s_pid}->{e_pid})")
        if s_fd <= 0 or e_fd <= 0:
            issues.append(f"{name}:fds_zero({s_fd}->{e_fd})")
        elif e_fd > s_fd + 1:
            issues.append(f"{name}:fd_leak({s_fd}->{e_fd})")
    if checked == 0:
        issues.append("no_active_daemons_checked")
    return (len(issues) == 0), issues


_RE_BOOT_STAGE = re.compile(
    r"^BOOT_STAGE\s+stage=([A-Za-z0-9_.-]+)\s+ts_us=(\d+)(?:\s+detail=(\S+))?"
)
_RE_CPRXD_LIFE = re.compile(
    r"^\[\s*(\d+)\.(\d{3})s\s+LIFE\s+cprxd\]\s+([A-Z0-9_]+)(?::\s*(.*))?$"
)


def parse_cprxd_milestones(text: str) -> Dict[str, object]:
    """Parse pure-GPL-3.0 cprxd [LIFE] and column-0 BOOT_STAGE milestones."""
    boot_stages: Dict[str, Dict[str, object]] = {}
    life_events: Dict[str, Dict[str, object]] = {}
    bt_coex_states: List[str] = []
    cadence_count = 0
    last_cadence = ""

    for raw in text.splitlines():
        line = raw.strip()
        if not line:
            continue
        m_bs = _RE_BOOT_STAGE.match(line)
        if m_bs:
            stage, ts_us_s, detail = m_bs.group(1), m_bs.group(2), m_bs.group(3) or ""
            boot_stages.setdefault(stage, {"ts_us": int(ts_us_s), "detail": detail})
            continue
        m_life = _RE_CPRXD_LIFE.match(line)
        if m_life:
            ts_ms = int(m_life.group(1)) * 1000 + int(m_life.group(2))
            event = m_life.group(3)
            detail = (m_life.group(4) or "").strip()
            life_events.setdefault(event, {"ts_ms": ts_ms, "detail": detail})
            if event == "BT_COEX":
                m_st = re.search(r"\bstate=([01])\b", detail)
                if m_st:
                    bt_coex_states.append(m_st.group(1))
            elif event == "SCREEN_CADENCE":
                cadence_count += 1
                last_cadence = detail

    milestones_seen = {
        "DAEMON_START": "DAEMON_START" in life_events,
        "bt_page_sent": "bt_page_sent" in boot_stages,
        "iap2_wifi_sent": "iap2_wifi_sent" in boot_stages,
        "mdns_ctrl_found": "mdns_ctrl_found" in boot_stages,
        "rtsp_accept": "rtsp_accept" in boot_stages,
        "pair_verify_ok": "pair_verify_ok" in boot_stages,
        "SCREEN_FIRST_IDR": (
            "SCREEN_FIRST_IDR" in life_events
            or "screen_first_idr" in boot_stages
            or "first_idr" in boot_stages
        ),
        "BT_COEX": "0" in bt_coex_states,
        "SCREEN_CADENCE": cadence_count > 0,
    }

    def _delta_ms(a: str, b: str) -> Optional[float]:
        if a in boot_stages and b in boot_stages:
            return round((int(boot_stages[b]["ts_us"]) - int(boot_stages[a]["ts_us"])) / 1000.0, 2)
        return None

    idr_stage = "screen_first_idr" if "screen_first_idr" in boot_stages else "first_idr"
    deltas_ms = {
        "bt_page_to_iap2_wifi_ms": _delta_ms("bt_page_sent", "iap2_wifi_sent"),
        "rtsp_to_pair_verify_ms": _delta_ms("rtsp_accept", "pair_verify_ok"),
        "rtsp_to_first_idr_ms": _delta_ms("rtsp_accept", idr_stage),
    }

    return {
        "seen": milestones_seen,
        "boot_stages": boot_stages,
        "life_events": life_events,
        "bt_coex_states": bt_coex_states,
        "screen_cadence_count": cadence_count,
        "last_screen_cadence": last_cadence,
        "deltas_ms": deltas_ms,
    }


def evaluate_gates(
    g1_text: str,
    suite_text: str,
    profile: str,
    expect_shas: List[Tuple[str, str]],
    max_touch_p50_ms: float = 12.0,
    max_touch_p95_ms: float = 25.0,
    require_cold_eth0: bool = False,
    expect_soak: bool = False,
    require_bt_handoff: bool = False,
) -> Dict[str, object]:
    """Evaluate strict fail-closed PASS/FAIL verdicts from verbatim UART gate transcripts."""
    gates: List[Dict[str, object]] = []

    def add_gate(name: str, passed: bool, detail: str) -> None:
        gates.append({"name": name, "passed": bool(passed), "detail": detail})

    # --- Gate 1: Zero-Brick + Audio + Boot Vol HUD + Direct BlueZ D-Bus (#64) ---
    eth0_cold = parse_scalar(g1_text, "ETH0_COLD")
    cmdline = parse_scalar(g1_text, "CMDLINE") or ""
    mmcblk = parse_scalar(g1_text, "MMCBLK")
    mtd = parse_scalar(g1_text, "MTD")
    oops = parse_scalar(g1_text, "OOPS")
    aplay_rc = parse_scalar(g1_text, "APLAY_RC")
    arecord_rc = parse_scalar(g1_text, "ARECORD_RC")
    boot_vol_hud = parse_scalar(g1_text, "BOOT_VOL_HUD")
    btctl_count = parse_scalar(g1_text, "BTCTL_COUNT")
    bluez_dbus_ready = parse_scalar(g1_text, "BLUEZ_DBUS_READY")

    eth0_ok = (not require_cold_eth0) or (eth0_cold == "down")
    add_gate(
        "g1_zero_brick",
        bool(cmdline)
        and mmcblk == "0"
        and mtd == "0"
        and oops == "0"
        and "bench=1" not in cmdline
        and eth0_ok,
        f"mmcblk={mmcblk} mtd={mtd} oops={oops} eth0_cold={eth0_cold} cmdline={cmdline}",
    )
    add_gate(
        "g1_audio_pcm",
        aplay_rc == "0" and arecord_rc == "0",
        f"aplay_rc={aplay_rc} arecord_rc={arecord_rc}",
    )
    add_gate(
        "g1_zero_boot_vol_hud",
        boot_vol_hud == "0",
        f"BOOT_VOL_HUD={boot_vol_hud}",
    )
    dbus_ready_ok = bool(bluez_dbus_ready and bluez_dbus_ready.isdigit() and int(bluez_dbus_ready) >= 1)
    add_gate(
        "g1_bluez_dbus_zero_btctl",
        btctl_count == "0" and dbus_ready_ok,
        f"BTCTL_COUNT={btctl_count} BLUEZ_DBUS_READY={bluez_dbus_ready}",
    )

    g2_sec = _slice_section(suite_text, "=== GATE2_START ===", "=== GATE2_END ===")
    cprxd_milestones: Dict[str, object] = parse_cprxd_milestones("")
    if expect_shas:
        if g2_sec is None:
            add_gate("g2_expected_shas", False, "GATE2 section missing/truncated")
        else:
            mismatches = re.findall(r"^SHA_MISMATCH .*", g2_sec, re.MULTILINE)
            matches = re.findall(r"^SHA_MATCH .*", g2_sec, re.MULTILINE)
            add_gate(
                "g2_expected_shas",
                len(mismatches) == 0 and len(matches) == len(expect_shas),
                f"matched={len(matches)}/{len(expect_shas)} mismatches={len(mismatches)}",
            )

    # --- Gate 2: Wi-Fi Silicon Parity + Wire AC_VO + Touch RTT + cprxd [LIFE]/BOOT_STAGE ---
    if g2_sec is None:
        add_gate("g2_wifi_silicon_discipline", False, "GATE2 section missing/truncated")
        add_gate("g2_touch_rtt_and_acvo", False, "GATE2 section missing/truncated")
        add_gate("g2_cprxd_lifecycle_and_zero_errors", False, "GATE2 section missing/truncated")
    else:
        sleep_auth = parse_scalar(g2_sec, "SLEEP_AUTH")
        beacon_int = parse_scalar(g2_sec, "HOSTAPD_BEACON_INT")
        uapsd = parse_scalar(g2_sec, "HOSTAPD_UAPSD")
        add_gate(
            "g2_wifi_silicon_discipline",
            sleep_auth == "0" and beacon_int == "40" and uapsd == "0",
            f"sleep_auth={sleep_auth} beacon_int={beacon_int} uapsd={uapsd}",
        )

        ac_vo_seen = bool(re.search(r"FLOW v[46] TCP .* tx_tos=\{[^}]*0xc0:", g2_sec))
        g2_rec_disabled = _is_recorder_disabled(g2_sec)
        ev_rtt_m = re.search(
            r"EV_RTT: n=(\d+) avg=([0-9.]+)ms p50=([0-9.]+)ms p95=([0-9.]+)ms .* max=([0-9.]+)ms",
            g2_sec,
        )
        wire_rtt_best: Optional[Tuple[int, float, float, float]] = None
        for ln in g2_sec.splitlines():
            if not re.search(r"FLOW v[46] TCP .* tx_tos=\{[^}]*0xc0:", ln):
                continue
            wm = re.search(
                r"wire_rtt\(n=(\d+),p50=([0-9.]+)ms,p95=([0-9.]+)ms,p99=([0-9.]+)ms,max=([0-9.]+)ms\)",
                ln,
            )
            if wm:
                cand = (int(wm.group(1)), float(wm.group(2)), float(wm.group(3)), float(wm.group(5)))
                if wire_rtt_best is None or cand[0] > wire_rtt_best[0]:
                    wire_rtt_best = cand
        if ev_rtt_m:
            ev_n = int(ev_rtt_m.group(1))
            p50 = float(ev_rtt_m.group(3))
            p95 = float(ev_rtt_m.group(4))
            mx = float(ev_rtt_m.group(5))
            add_gate(
                "g2_touch_rtt_and_acvo",
                ac_vo_seen and ev_n >= 50 and p50 <= max_touch_p50_ms and p95 <= max_touch_p95_ms,
                f"ac_vo_wire={ac_vo_seen} src=ev_rtt n={ev_n} p50={p50:.2f}ms p95={p95:.2f}ms max={mx:.2f}ms",
            )
        elif g2_rec_disabled and wire_rtt_best is not None:
            w_n, w_p50, w_p95, w_mx = wire_rtt_best
            add_gate(
                "g2_touch_rtt_and_acvo",
                ac_vo_seen and w_n >= 20 and w_p50 <= max_touch_p50_ms and w_p95 <= max_touch_p95_ms,
                f"ac_vo_wire={ac_vo_seen} src=wire_rtt n={w_n} p50={w_p50:.2f}ms p95={w_p95:.2f}ms max={w_mx:.2f}ms",
            )
        else:
            missing_reason = "wire_rtt missing (recorder disabled)" if g2_rec_disabled else "EV_RTT missing"
            add_gate("g2_touch_rtt_and_acvo", False, f"ac_vo_wire={ac_vo_seen} {missing_reason}")

        cprx_sec = _slice_section(g2_sec, "--- CPRXD_TELEMETRY_START ---", "--- CPRXD_TELEMETRY_END ---")
        cprx_errs = parse_scalar(g2_sec, "CPRXD_ERROR_COUNT")
        cprx_trims = parse_scalar(g2_sec, "CPRXD_AUDIO_TRIMS")
        if cprx_sec is None:
            add_gate("g2_cprxd_lifecycle_and_zero_errors", False, "CPRXD_TELEMETRY section missing/truncated")
        else:
            cprxd_milestones = parse_cprxd_milestones(cprx_sec)
            seen = cprxd_milestones["seen"]
            required = [
                "DAEMON_START",
                "rtsp_accept",
                "pair_verify_ok",
                "SCREEN_FIRST_IDR",
                "BT_COEX",
            ]
            if require_bt_handoff:
                required.extend(["bt_page_sent", "iap2_wifi_sent", "mdns_ctrl_found"])
            missing = [k for k in required if not seen.get(k)]
            present = [k for k, v in seen.items() if v]
            add_gate(
                "g2_cprxd_lifecycle_and_zero_errors",
                len(missing) == 0 and cprx_errs == "0" and cprx_trims == "0",
                f"errors={cprx_errs} audio_trims={cprx_trims} cadence={cprxd_milestones['screen_cadence_count']} missing={missing} seen={present} deltas={cprxd_milestones['deltas_ms']}",
            )

    # --- Gate 3: RG16 DMABUF Rear Camera + FD Leaks ---
    if profile in ("smoke", "full"):
        g3_sec = _slice_section(suite_text, "=== GATE3_START ===", "=== GATE3_END ===")
        if g3_sec is None:
            add_gate("g3_rg16_dmabuf_camera", False, "GATE3 section missing/truncated")
        else:
            cam_sock = parse_scalar(g3_sec, "CAM_SOCK")
            egl_err = parse_scalar(g3_sec, "G3_EGL_ERRORS")
            rg16_v4l2_ctl = ("ARGB8888_1X32/800x480" in g3_sec) and ("'RGBP'" in g3_sec)
            fmt_lines = [ln for ln in g3_sec.splitlines() if re.search(r"\bV4L2_CAM_FMT:", ln)]
            if rg16_v4l2_ctl:
                rg16_fmt = True
                rg16_src = "v4l2_ctl"
            elif fmt_lines:
                latest_fmt = fmt_lines[-1]
                rg16_fmt = bool(
                    re.search(r"\b800x480\b", latest_fmt)
                    and re.search(r"\bsizeimage=768000\b", latest_fmt)
                    and re.search(r"\bfmt=RGBP\b", latest_fmt)
                    and re.search(r"\brg16=1\b", latest_fmt)
                    and re.search(r"\bdeint=(?:vdic_60p|weave_30i)\b", latest_fmt)
                )
                rg16_src = "cam_fmt" if rg16_fmt else "cam_fmt_bad"
            else:
                rg16_cam_log = any(
                    re.search(r"\bV4L2_CAM_(?:WARM_DMA|FRAME):", ln)
                    and re.search(r"\bbytes=768000\b", ln)
                    and re.search(r"\bdeint=(?:vdic_60p|weave_30i)\b", ln)
                    for ln in g3_sec.splitlines()
                )
                rg16_fmt = rg16_cam_log
                rg16_src = "cam_log" if rg16_cam_log else "none"
            fd_b = parse_kv_line(g3_sec, "G3_FD_BEFORE")
            fd_a = parse_kv_line(g3_sec, "G3_FD_AFTER")
            gd_b = int(fd_b["gd"]) if fd_b.get("gd", "").isdigit() else 0
            cam_b = int(fd_b["cam"]) if fd_b.get("cam", "").isdigit() else 0
            gd_a = int(fd_a["gd"]) if fd_a.get("gd", "").isdigit() else 0
            cam_a = int(fd_a["cam"]) if fd_a.get("cam", "").isdigit() else 0
            fd_clean = gd_b > 0 and cam_b > 0 and gd_a == gd_b and cam_a == cam_b
            add_gate(
                "g3_rg16_dmabuf_camera",
                cam_sock == "1" and rg16_fmt and egl_err == "0" and fd_clean,
                f"cam_sock={cam_sock} rg16_fmt={rg16_fmt}({rg16_src}) egl_err={egl_err} fd_before={fd_b} fd_after={fd_a}",
            )

    # --- Gate 4: GC2000 60fps + Hot-Screen ---
    if profile in ("smoke", "full"):
        g4_sec = _slice_section(suite_text, "=== GATE4_START ===", "=== GATE4_END ===")
        if g4_sec is None:
            add_gate("g4_gc2000_60fps_and_hot_screen", False, "GATE4 section missing/truncated")
        else:
            home_m = parse_scalar(g4_sec, "G4_HOME_STEADY_MISSED")
            home_vol_m = parse_scalar(g4_sec, "G4_HOME_VOL_MISSED")
            set_m = parse_scalar(g4_sec, "G4_SETTINGS_MISSED")
            td = parse_scalar(g4_sec, "G4_HOT_SCREEN_TEARDOWNS")
            add_gate(
                "g4_gc2000_60fps_and_hot_screen",
                home_m == "0" and home_vol_m == "0" and set_m == "0" and td == "0",
                f"home_steady_missed={home_m} home_vol_missed={home_vol_m} settings_missed={set_m} hot_screen_teardowns={td}",
            )

    # --- Gate 5: Siri Duplex Mic + Zero Backpressure/Trims + Knob Coalescing ---
    g5_sec = _slice_section(suite_text, "=== GATE5_START ===", "=== GATE5_END ===")
    if g5_sec is None:
        add_gate("g5_siri_and_knob_coalescing", False, "GATE5 section missing/truncated")
    else:
        bp = parse_scalar(g5_sec, "G5_BACKPRESSURE")
        ev_to = parse_scalar(g5_sec, "G5_EV_TIMEOUTS")
        trims = parse_scalar(g5_sec, "G5_AUDIO_TRIMS")
        g5_err = parse_scalar(g5_sec, "G5_CPRXD_ERRORS")
        g5_rec_disabled = _is_recorder_disabled(g5_sec)
        knob_m = re.search(
            r"--- G5_KNOB_BURST ---.*?GLREC_COUNTS hid_udp=(\d+) ev_tx=(\d+) ev_rx=(\d+) ev_rx_err=(\d+)",
            g5_sec,
            re.S,
        )
        if knob_m:
            k_hid = int(knob_m.group(1))
            k_tx = int(knob_m.group(2))
            k_rx = int(knob_m.group(3))
            k_err = int(knob_m.group(4))
            knob_ok = k_hid >= 20 and k_tx > 0 and k_rx > 0 and k_tx <= k_hid and k_err == 0
            knob_detail = f"hid_udp={k_hid}->ev_tx={k_tx},ev_rx={k_rx},err={k_err}"
        elif g5_rec_disabled:
            knob_ok = True
            knob_detail = "skipped:recorder_disabled"
        else:
            knob_ok = False
            knob_detail = "knob_stats_missing"
        add_gate(
            "g5_siri_and_knob_coalescing",
            bp == "0" and ev_to == "0" and trims == "0" and g5_err == "0" and knob_ok,
            f"backpressure={bp} timeouts={ev_to} trims={trims} cprxd_err={g5_err} knob=({knob_detail})",
        )

    # --- Gate 6: Sustained Wireless CarPlay Soak ---
    if expect_soak or "=== GATE6_START ===" in suite_text:
        g6_sec = _slice_section(suite_text, "=== GATE6_START ===", "=== GATE6_END ===")
        if g6_sec is None:
            add_gate("g6_sustained_soak_zero_leaks", False, "GATE6 section missing or truncated")
        else:
            disc = parse_scalar(g6_sec, "G6_DISCONNECTS")
            trims6 = parse_scalar(g6_sec, "G6_AUDIO_TRIMS")
            err6 = parse_scalar(g6_sec, "G6_CPRXD_ERRORS")
            el6_s = parse_scalar(g6_sec, "G6_ELAPSED")
            cad6_s = parse_scalar(g6_sec, "G6_SCREEN_CADENCE")
            restarts = parse_scalar(g6_sec, "G6_SUPERVISE_RESTARTS")
            oops6 = parse_scalar(g6_sec, "G6_DMESG_OOPS")
            g6_rec_disabled = _is_recorder_disabled(g6_sec)
            proc_ok, proc_issues = _check_soak_fd_leaks(g6_sec, recorder_optional=g6_rec_disabled)
            el6 = int(el6_s) if el6_s and el6_s.isdigit() else 0
            cad6_ok = (el6 < 35) or bool(cad6_s and cad6_s.isdigit() and int(cad6_s) >= 1)
            add_gate(
                "g6_sustained_soak_zero_leaks",
                disc == "0" and trims6 == "0" and err6 == "0" and restarts == "0" and oops6 == "0" and proc_ok and cad6_ok,
                f"elapsed={el6_s}s cadence={cad6_s} disconnects={disc} trims={trims6} cprxd_err={err6} restarts={restarts} oops={oops6} proc_issues={proc_issues}",
            )

    passed_all = all(g["passed"] for g in gates)
    return {
        "profile": profile,
        "overall_pass": passed_all,
        "passed_count": sum(1 for g in gates if g["passed"]),
        "total_count": len(gates),
        "cprxd_milestones": cprxd_milestones,
        "gates": gates,
    }


class UartSession:
    """Blocking termios UART2 runner with 16-byte pacing and <220B line safety."""

    def __init__(self, device: str, baud: int = DEFAULT_BAUD):
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
        try:
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            speed = getattr(termios, f"B{baud}")
            attrs[4] = speed
            attrs[5] = speed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 1
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            self.drain()
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def drain(self) -> None:
        while select.select([self.fd], [], [], 0.05)[0]:
            if not os.read(self.fd, 4096):
                break

    def send_line(self, cmd: str) -> None:
        if len(cmd.encode("utf-8")) > MAX_UART_LINE_BYTES:
            raise ValueError(f"UART command exceeds {MAX_UART_LINE_BYTES}B safety limit: {cmd[:60]}...")
        data = (cmd + "\n").encode("utf-8")
        for i in range(0, len(data), 16):
            os.write(self.fd, data[i : i + 16])
            time.sleep(0.015)

    def run_commands(self, cmds: List[str], marker: str, timeout_s: float) -> str:
        # Echo-safe marker split prevents premature match on TTY command echo.
        split_marker = f"{marker[:4]}''{marker[4:]}"
        for c in cmds:
            self.send_line(c)
            time.sleep(0.25)
        self.send_line(f"echo {split_marker}")
        out = bytearray()
        deadline = time.time() + timeout_s
        token = marker.encode("utf-8")
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], 0.2)
            if r:
                chunk = os.read(self.fd, 8192)
                if chunk:
                    out.extend(chunk)
                    if token in out:
                        break
        return out.decode("utf-8", errors="replace")


class ReusableTCPServer(socketserver.TCPServer):
    allow_reuse_address = True


def start_ephemeral_http(serve_dir: Path, bind_addr: str = "0.0.0.0", port: int = 0) -> Tuple[socketserver.TCPServer, int]:
    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:
            pass

    qhandler = functools.partial(QuietHandler, directory=str(serve_dir))
    httpd = ReusableTCPServer((bind_addr, port), qhandler)
    actual_port = httpd.server_address[1]
    t = threading.Thread(target=httpd.serve_forever, daemon=True)
    t.start()
    return httpd, actual_port


def _expect_value_error(fn, *args) -> None:
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError(f"expected ValueError for {fn.__name__}{args!r}")


def run_selftest() -> int:
    """Offline unit tests for input validation, script rendering, and fail-closed gates."""
    # 1. Injection & malformed input validation (P1-1)
    _expect_value_error(validate_iface, "wlan0;rm -rf /")
    _expect_value_error(validate_iface, "wlan0$(id)")
    _expect_value_error(validate_iface, "a" * 16)
    _expect_value_error(validate_expect_sha, "/bin/ok;id", "a" * 64)
    _expect_value_error(validate_expect_sha, "relative/path", "a" * 64)
    _expect_value_error(validate_expect_sha, "/bin/../etc/passwd", "a" * 64)
    _expect_value_error(validate_expect_sha, "/bin/ok", "not-a-sha")
    _expect_value_error(validate_cmu_ip, "192.0.2.99")  # missing /prefix
    _expect_value_error(validate_cmu_ip, "192.0.2.99/24;id")
    _expect_value_error(validate_host_ip, "192.0.2.1;id")
    _expect_value_error(validate_probe_url, "http://192.0.2.1:8080/p;id")
    _expect_value_error(validate_probe_url, "file:///etc/passwd")
    _expect_value_error(validate_durations, 0, 10)
    _expect_value_error(validate_durations, 10, -1)

    assert validate_cmu_ip("192.0.2.99/24") == "192.0.2.99/24"
    assert validate_host_ip("192.0.2.10") == "192.0.2.10"
    assert validate_probe_url("http://192.0.2.10:8080/probes/") == "http://192.0.2.10:8080/probes"

    # 2. Script rendering & UART2 Gate 1 / staging line-length discipline
    for g1_cmd in build_gate1_commands():
        assert len(g1_cmd.encode("utf-8")) <= MAX_UART_LINE_BYTES, f"Gate 1 line too long: {g1_cmd!r}"
    stage_cmds = build_stage_commands("192.0.2.99/24", "http://192.0.2.10:8080")
    for s_cmd in stage_cmds:
        assert len(s_cmd.encode("utf-8")) <= MAX_UART_LINE_BYTES, f"Stage line too long: {s_cmd!r}"
    assert any("/sys/class/net/eth0/carrier" in c for c in stage_cmds), stage_cmds
    assert any("STAGE_RC_hil_gates_sh=$?" in c for c in stage_cmds), stage_cmds

    stage_ok_log = "\n".join(
        [
            "wget -q -O /tmp/hil/drag_60fps http://192.0.2.10:8080/drag_60fps && chmod +x /tmp/hil/drag_60fps; echo STAGE_RC_drag_60fps=$?",
            "ETH0_CARRIER=1",
            "STAGE_RC_drag_60fps=0",
            "STAGE_RC_ab_wire_prof=0",
            "STAGE_RC_glrec_stat=0",
            "STAGE_RC_udp_send=0",
            "STAGE_RC_hil_gates_sh=0",
        ]
    )
    ok_st, detail_st = verify_stage_output(stage_ok_log)
    assert ok_st is True, detail_st
    assert verify_stage_output(stage_ok_log.replace("STAGE_RC_drag_60fps=0", "STAGE_RC_drag_60fps=1"))[0] is False
    assert verify_stage_output(stage_ok_log.replace("STAGE_RC_hil_gates_sh=0", ""))[0] is False
    assert verify_stage_output("STAGE_RC_drag_60fps=$?\n")[0] is False

    script = build_gate_script(
        profile="full",
        iface="wlan0",
        drag_sec=10,
        soak_sec=180,
        expect_shas=[("/bin/greenlightd", "a" * 64)],
    )
    assert "GATE2_START" in script and "GATE6_START" in script
    assert "check_sha /bin/greenlightd " in script

    # 3. Positive full-profile evaluation (pure-GPL-3.0 cprxd + #64 direct BlueZ D-Bus)
    sample_g1 = "\n".join([
        "ETH0_COLD=down",
        "CMDLINE=console=ttymxc1,115200 cma=128M quiet rdinit=/init",
        "MMCBLK=0",
        "MTD=0",
        "OOPS=0",
        "BOOT_VOL_HUD=0",
        "APLAY_RC=0",
        "ARECORD_RC=0",
        "BTCTL_COUNT=0",
        "BLUEZ_DBUS_READY=1",
    ])
    sample_suite = "\n".join([
        "=== GATE2_START ===",
        f"SHA_MATCH path=/bin/greenlightd sha={'a' * 64}",
        "SLEEP_AUTH=0",
        "HOSTAPD_BEACON_INT=40",
        "HOSTAPD_UAPSD=0",
        "FLOW v6 TCP lport=41255 rport=50815 tx_pkts=600 tx_tos={0xc0:600} rx_tos={0x00:600}",
        "EV_RTT: n=284 avg=7.10ms p50=6.20ms p95=11.10ms p99=31.00ms max=52.00ms (>25ms=4 >40ms=1 >70ms=0)",
        "--- CPRXD_TELEMETRY_START ---",
        "[    4.120s LIFE  cprxd] DAEMON_START: version=0.1.0 neon=true iface=wlan0 hci=hci0 rtsp_port=7000",
        "BOOT_STAGE stage=bt_page_sent ts_us=5100000 detail=AA:BB:CC:DD:EE:FF",
        "BOOT_STAGE stage=iap2_wifi_sent ts_us=5850000 detail=AA:BB:CC:DD:EE:FF",
        "BOOT_STAGE stage=mdns_ctrl_found ts_us=7200000 detail=iPhone",
        "BOOT_STAGE stage=rtsp_accept ts_us=7350000 detail=[fe80::1]:51000",
        "[    7.351s LIFE  cprxd] BT_COEX: state=0 reason=rtsp_accept path=/sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state",
        "BOOT_STAGE stage=pair_verify_ok ts_us=7420000 detail=CTRL-0001",
        "BOOT_STAGE stage=screen_first_idr ts_us=7890000 detail=24576B",
        "[    7.890s LIFE  cprxd] SCREEN_FIRST_IDR: bytes=24576",
        "[   37.900s LIFE  cprxd] SCREEN_CADENCE: frames=1800 dt_p50_ms=16.6 dt_p95_ms=17.2 dt_p99_ms=18.0 dt_max_ms=22.4 gt25=0 gt35=0 gt50=0",
        "--- CPRXD_TELEMETRY_END ---",
        "CPRXD_ERROR_COUNT=0",
        "CPRXD_AUDIO_TRIMS=0",
        "=== GATE2_END ===",
        "=== GATE3_START ===",
        "[fmt:ARGB8888_1X32/800x480@1/30 field:seq-bt]",
        "Pixel Format : 'RGBP' (16-bit RGB 5-6-5)",
        "CAM_SOCK=1",
        "G3_FD_BEFORE gd=45 cam=10",
        "G3_FD_AFTER gd=45 cam=10",
        "G3_EGL_ERRORS=0",
        "=== GATE3_END ===",
        "=== GATE4_START ===",
        "G4_HOME_STEADY_MISSED=0",
        "G4_HOME_VOL_MISSED=0",
        "G4_SETTINGS_MISSED=0",
        "G4_HOT_SCREEN_TEARDOWNS=0",
        "=== GATE4_END ===",
        "=== GATE5_START ===",
        "G5_BACKPRESSURE=0",
        "G5_EV_TIMEOUTS=0",
        "G5_AUDIO_TRIMS=0",
        "G5_CPRXD_ERRORS=0",
        "--- G5_KNOB_BURST ---",
        "GLREC_COUNTS hid_udp=29 ev_tx=14 ev_rx=14 ev_rx_err=0 vpu_idr=0 vpu_lag1=0 vpu_lag2p=0 vpu_lag_max=0",
        "=== GATE5_END ===",
        "=== GATE6_START ===",
        "PROC_ROW tag=SOAK_START name=greenlightd pid=106 fds=45 rss_kb=21500",
        "PROC_ROW tag=SOAK_END name=greenlightd pid=106 fds=45 rss_kb=21500",
        "G6_ELAPSED=180",
        "G6_DISCONNECTS=0",
        "G6_AUDIO_TRIMS=0",
        "G6_CPRXD_ERRORS=0",
        "G6_SCREEN_CADENCE=6",
        "G6_SUPERVISE_RESTARTS=0",
        "G6_DMESG_OOPS=0",
        "=== GATE6_END ===",
    ])
    res_ok = evaluate_gates(
        sample_g1,
        sample_suite,
        "full",
        [("/bin/greenlightd", "a" * 64)],
        require_cold_eth0=True,
        expect_soak=True,
        require_bt_handoff=True,
    )
    assert res_ok["overall_pass"] is True, res_ok
    assert res_ok["passed_count"] == res_ok["total_count"] == 12, res_ok
    ms = res_ok["cprxd_milestones"]
    assert all(ms["seen"].values()), ms
    assert ms["deltas_ms"]["bt_page_to_iap2_wifi_ms"] == 750.0, ms
    assert ms["deltas_ms"]["rtsp_to_pair_verify_ms"] == 70.0, ms
    assert ms["deltas_ms"]["rtsp_to_first_idr_ms"] == 540.0, ms

    # 3b. Smoke cold-boot (~11 s post-IDR, BEFORE first 30 s SCREEN_CADENCE) MUST PASS Gate 2!
    smoke_no_cadence = evaluate_gates(
        sample_g1,
        sample_suite.replace("SCREEN_CADENCE:", "OTHER_CADENCE:").split("=== GATE6_START ===")[0],
        "smoke",
        [("/bin/greenlightd", "a" * 64)],
        require_cold_eth0=True,
        expect_soak=False,
    )
    assert smoke_no_cadence["overall_pass"] is True, smoke_no_cadence
    assert smoke_no_cadence["cprxd_milestones"]["seen"]["SCREEN_CADENCE"] is False

    # 3c. Slim bench=0 profile: no greenlight-recorder (wire_rtt fallback, optional knob/soak recorder)
    #     AND no v4l2-ctl/media-ctl (V4L2_CAM_WARM_DMA / V4L2_CAM_FRAME bytes=768000 + deint proof).
    slim_suite = "\n".join([
        "=== GATE2_START ===",
        "RECORDER_ACTIVE=0",
        f"SHA_MATCH path=/bin/greenlightd sha={'a' * 64}",
        "SLEEP_AUTH=0",
        "HOSTAPD_BEACON_INT=40",
        "HOSTAPD_UAPSD=0",
        "FLOW v6 TCP lport=7000 rport=50800 tx_pkts=10 tx_tos={0xc0:10} rx_tos={0x00:10} wire_rtt(n=3,p50=2.00ms,p95=3.00ms,p99=3.00ms,max=3.00ms)",
        "FLOW v6 TCP lport=41255 rport=50815 tx_pkts=600 tx_tos={0xc0:600} rx_tos={0x00:600} wire_rtt(n=240,p50=4.80ms,p95=10.20ms,p99=14.10ms,max=19.50ms)",
        "GLREC_SKIPPED reason=recorder_disabled",
        "--- CPRXD_TELEMETRY_START ---",
        "[    4.120s LIFE  cprxd] DAEMON_START: version=0.1.0 neon=true iface=wlan0 hci=hci0 rtsp_port=7000",
        "BOOT_STAGE stage=rtsp_accept ts_us=7350000 detail=[fe80::1]:51000",
        "[    7.351s LIFE  cprxd] BT_COEX: state=0 reason=rtsp_accept path=/sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state",
        "BOOT_STAGE stage=pair_verify_ok ts_us=7420000 detail=CTRL-0001",
        "BOOT_STAGE stage=screen_first_idr ts_us=7890000 detail=24576B",
        "[    7.890s LIFE  cprxd] SCREEN_FIRST_IDR: bytes=24576",
        "--- CPRXD_TELEMETRY_END ---",
        "CPRXD_ERROR_COUNT=0",
        "CPRXD_AUDIO_TRIMS=0",
        "=== GATE2_END ===",
        "=== GATE3_START ===",
        "CAM_SOCK=1",
        "G3_FD_BEFORE gd=45 cam=10",
        "G3_FD_AFTER gd=45 cam=10",
        "V4L2_CAM_WARM_DMA: dma=480 published_seq=12 bytes=768000 ipc=1 held=0 deint=vdic_60p fps_x10=599",
        "G3_EGL_ERRORS=0",
        "=== GATE3_END ===",
        "=== GATE4_START ===",
        "G4_HOME_STEADY_MISSED=0",
        "G4_HOME_VOL_MISSED=0",
        "G4_SETTINGS_MISSED=0",
        "G4_HOT_SCREEN_TEARDOWNS=0",
        "=== GATE4_END ===",
        "=== GATE5_START ===",
        "RECORDER_ACTIVE=0",
        "G5_BACKPRESSURE=0",
        "G5_EV_TIMEOUTS=0",
        "G5_AUDIO_TRIMS=0",
        "G5_CPRXD_ERRORS=0",
        "--- G5_KNOB_BURST ---",
        "GLREC_SKIPPED reason=recorder_disabled",
        "=== GATE5_END ===",
        "=== GATE6_START ===",
        "RECORDER_ACTIVE=0",
        "PROC_ROW tag=SOAK_START name=greenlightd pid=106 fds=45 rss_kb=21500",
        "PROC_ROW tag=SOAK_START name=greenlight-recorder pid=0 fds=0 rss_kb=0",
        "PROC_ROW tag=SOAK_END name=greenlightd pid=106 fds=45 rss_kb=21500",
        "PROC_ROW tag=SOAK_END name=greenlight-recorder pid=0 fds=0 rss_kb=0",
        "G6_ELAPSED=180",
        "GLREC_SKIPPED reason=recorder_disabled",
        "G6_DISCONNECTS=0",
        "G6_AUDIO_TRIMS=0",
        "G6_CPRXD_ERRORS=0",
        "G6_SCREEN_CADENCE=6",
        "G6_SUPERVISE_RESTARTS=0",
        "G6_DMESG_OOPS=0",
        "=== GATE6_END ===",
    ])
    res_slim = evaluate_gates(
        sample_g1,
        slim_suite,
        "full",
        [("/bin/greenlightd", "a" * 64)],
        require_cold_eth0=True,
        expect_soak=True,
    )
    assert res_slim["overall_pass"] is True, res_slim
    assert res_slim["passed_count"] == res_slim["total_count"] == 12, res_slim
    # Also accept V4L2_CAM_FRAME with weave_30i in Gate 3 without v4l2-ctl.
    res_weave = evaluate_gates(
        sample_g1,
        slim_suite.replace(
            "V4L2_CAM_WARM_DMA: dma=480 published_seq=12 bytes=768000 ipc=1 held=0 deint=vdic_60p fps_x10=599",
            "V4L2_CAM_FRAME: seq=12 dma=450 bytes=768000 sig=1 slot=0 deint=weave_30i fps_x10=299",
        ),
        "full",
        [("/bin/greenlightd", "a" * 64)],
        expect_soak=True,
    )
    assert res_weave["overall_pass"] is True, res_weave
    # Repeat-run slim bench=0 Gate 3: V4L2_CAM_FMT rg16=1 with ZERO WARM_DMA/FRAME lines MUST PASS!
    res_fmt_only = evaluate_gates(
        sample_g1,
        slim_suite.replace(
            "V4L2_CAM_WARM_DMA: dma=480 published_seq=12 bytes=768000 ipc=1 held=0 deint=vdic_60p fps_x10=599",
            "V4L2_CAM_FMT: dev=/dev/video6 800x480 bpl=1600 sizeimage=768000 field=1 fmt=RGBP rg16=1 deint=vdic_60p",
        ),
        "full",
        [("/bin/greenlightd", "a" * 64)],
        expect_soak=True,
    )
    assert res_fmt_only["overall_pass"] is True, res_fmt_only
    # _is_recorder_disabled must honor explicit RECORDER_ACTIVE=1 even if GLREC_SKIPPED appears as substring.
    assert _is_recorder_disabled("RECORDER_ACTIVE=1\nGLREC_SKIPPED reason=other\n") is False
    assert _is_recorder_disabled("RECORDER_ACTIVE=0\n") is True
    assert _is_recorder_disabled("note: GLREC_SKIPPED inline\n") is False
    assert _is_recorder_disabled("GLREC_SKIPPED reason=recorder_disabled\n") is True

    # 4. Fail-closed negative tests (P1-2 + #64 BlueZ D-Bus + GPL-3.0 cprxd + slim bench=0)
    def failed_set(g1: str, st: str, exp_soak: bool = True, req_bt: bool = False) -> set:
        r = evaluate_gates(
            g1,
            st,
            "full",
            [("/bin/greenlightd", "a" * 64)],
            expect_soak=exp_soak,
            require_bt_handoff=req_bt,
        )
        assert r["overall_pass"] is False, f"expected fail: {r}"
        return {g["name"] for g in r["gates"] if not g["passed"]}

    assert "g1_zero_brick" in failed_set(sample_g1.replace("CMDLINE=console=ttymxc1,115200 cma=128M quiet rdinit=/init", "CMDLINE="), sample_suite)
    assert "g1_zero_brick" in failed_set(sample_g1.replace("rdinit=/init", "bench=1 rdinit=/init"), sample_suite)
    assert "g1_bluez_dbus_zero_btctl" in failed_set(sample_g1.replace("BTCTL_COUNT=0", "BTCTL_COUNT=1"), sample_suite)
    assert "g1_bluez_dbus_zero_btctl" in failed_set(sample_g1.replace("BLUEZ_DBUS_READY=1", "BLUEZ_DBUS_READY=0"), sample_suite)
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("CPRXD_ERROR_COUNT=0", "CPRXD_ERROR_COUNT=1"))
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("CPRXD_AUDIO_TRIMS=0", "CPRXD_AUDIO_TRIMS=1"))
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("DAEMON_START:", "OTHER_EVENT:"))
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("stage=pair_verify_ok", "stage=other"))
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("BT_COEX: state=0", "BT_COEX: state=1"))
    assert "g2_cprxd_lifecycle_and_zero_errors" in failed_set(sample_g1, sample_suite.replace("stage=iap2_wifi_sent", "stage=other"), req_bt=True)
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("G6_SCREEN_CADENCE=6", "G6_SCREEN_CADENCE=0"))
    assert "g3_rg16_dmabuf_camera" in failed_set(sample_g1, sample_suite.replace("G3_FD_AFTER gd=45 cam=10", "G3_FD_AFTER gd=49 cam=10"))
    assert "g3_rg16_dmabuf_camera" in failed_set(sample_g1, sample_suite.replace("G3_FD_BEFORE gd=45 cam=10", "G3_FD_BEFORE gd=0 cam=10").replace("G3_FD_AFTER gd=45 cam=10", "G3_FD_AFTER gd=0 cam=10"))
    assert "g4_gc2000_60fps_and_hot_screen" in failed_set(sample_g1, sample_suite.replace("G4_HOME_VOL_MISSED=0", "G4_HOME_VOL_MISSED=1"))
    assert "g5_siri_and_knob_coalescing" in failed_set(sample_g1, sample_suite.replace("ev_tx=14 ev_rx=14", "ev_tx=0 ev_rx=0"))
    assert "g5_siri_and_knob_coalescing" in failed_set(sample_g1, sample_suite.replace("hid_udp=29 ev_tx=14", "hid_udp=29 ev_tx=35"))
    assert "g5_siri_and_knob_coalescing" in failed_set(sample_g1, sample_suite.replace("G5_CPRXD_ERRORS=0", "G5_CPRXD_ERRORS=1"))
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("=== GATE6_END ===", ""))
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.split("=== GATE6_START ===")[0], exp_soak=True)
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("tag=SOAK_END name=greenlightd pid=106 fds=45", "tag=SOAK_END name=greenlightd pid=209 fds=45"))
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("tag=SOAK_END name=greenlightd pid=106 fds=45", "tag=SOAK_END name=greenlightd pid=106 fds=0"))
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("PROC_ROW tag=SOAK_END name=greenlightd pid=106 fds=45 rss_kb=21500\n", ""))
    assert "g6_sustained_soak_zero_leaks" in failed_set(sample_g1, sample_suite.replace("G6_CPRXD_ERRORS=0", "G6_CPRXD_ERRORS=2"))
    # Slim bench=0 fail-closed negatives
    assert "g2_touch_rtt_and_acvo" in failed_set(sample_g1, slim_suite.replace("p95=10.20ms", "p95=31.00ms"))
    assert "g2_touch_rtt_and_acvo" in failed_set(sample_g1, re.sub(r" wire_rtt\([^)]*\)", "", slim_suite))
    assert "g3_rg16_dmabuf_camera" in failed_set(sample_g1, slim_suite.replace("bytes=768000", "bytes=576000"))
    assert "g3_rg16_dmabuf_camera" in failed_set(sample_g1, slim_suite.replace("deint=vdic_60p", "deint=none"))
    # Latest V4L2_CAM_FMT rg16=0/UYVY MUST fail closed even if earlier rg16=1 + WARM_DMA lines exist!
    assert "g3_rg16_dmabuf_camera" in failed_set(
        sample_g1,
        slim_suite.replace(
            "CAM_SOCK=1",
            "V4L2_CAM_FMT: dev=/dev/video6 800x480 bpl=1600 sizeimage=768000 field=1 fmt=RGBP rg16=1 deint=vdic_60p\n"
            "V4L2_CAM_FMT: dev=/dev/video6 720x480 bpl=1440 sizeimage=691200 field=1 fmt=UYVY rg16=0 deint=weave_30i\n"
            "CAM_SOCK=1",
        ),
    )
    assert "g5_siri_and_knob_coalescing" in failed_set(sample_g1, slim_suite.replace("G5_CPRXD_ERRORS=0", "G5_CPRXD_ERRORS=1"))
    assert "g6_sustained_soak_zero_leaks" in failed_set(
        sample_g1,
        slim_suite.replace("tag=SOAK_START name=greenlight-recorder pid=0", "tag=SOAK_START name=greenlight-recorder pid=199"),
    )
    assert "g6_sustained_soak_zero_leaks" in failed_set(
        sample_g1,
        slim_suite.replace("name=greenlightd pid=106 fds=45", "name=greenlightd pid=0 fds=0"),
    )

    print("BENCH_HIL_SMOKE_SELFTEST_OK (14 input-validation + 4 stage + slim bench=0 + 30 fail-closed negative checks passed)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Greenlight OS UART2 HIL bench verification harness (#66)")
    ap.add_argument("--selftest", action="store_true", help="Run offline parser/evaluator self-tests and exit")
    ap.add_argument("--dry-run", action="store_true", help="Render gate script into --out-dir without opening UART")
    ap.add_argument("--uart", default=os.environ.get("GL_BENCH_UART", ""), help="UART2 serial device path")
    ap.add_argument("--cmu-ip", default=os.environ.get("GL_BENCH_CMU_IP", ""), help="Temporary eth0 CIDR (set after cold-eth0 check)")
    ap.add_argument("--probe-url", default=os.environ.get("GL_BENCH_PROBE_URL", ""), help="HTTP base URL serving ARMv7 probes")
    ap.add_argument("--serve-probes-dir", default="", help="Local directory containing ARMv7 probes to serve over ephemeral HTTP")
    ap.add_argument("--host-ip", default=os.environ.get("GL_BENCH_HOST_IP", ""), help="Host IP reachable from CMU when using --serve-probes-dir")
    ap.add_argument("--iface", default=os.environ.get("GL_BENCH_IFACE", "wlan0"), help="CMU Wi-Fi AP interface")
    ap.add_argument("--profile", choices=("smoke", "full", "cprxd"), default="smoke")
    ap.add_argument("--drag-sec", type=int, default=10, help="Duration of Gate 2 60 Hz CarPlay drag (seconds)")
    ap.add_argument("--soak-sec", type=int, default=180, help="Duration of Gate 6 soak in full/cprxd profile (seconds)")
    ap.add_argument("--out-dir", default=os.environ.get("GL_BENCH_OUT_DIR", "./dist/hil-latest"))
    ap.add_argument("--expect-sha", action="append", default=[], help="Expected CMU binary SHA as /path=sha256 (repeatable)")
    ap.add_argument("--max-touch-p50-ms", type=float, default=12.0)
    ap.add_argument("--max-touch-p95-ms", type=float, default=25.0)
    ap.add_argument("--require-cold-eth0", action="store_true", help="Fail Gate 1 unless eth0 is down before staging")
    ap.add_argument("--require-bt-handoff", action="store_true", help="Require cold-boot BT->Wi-Fi stages (bt_page_sent, iap2_wifi_sent, mdns_ctrl_found)")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()

    try:
        iface = validate_iface(args.iface)
        drag_sec, soak_sec = validate_durations(args.drag_sec, args.soak_sec)
        cmu_ip = validate_cmu_ip(args.cmu_ip) if args.cmu_ip else ""
        host_ip = validate_host_ip(args.host_ip) if args.host_ip else ""
        probe_url = validate_probe_url(args.probe_url) if args.probe_url else ""
        expect_shas: List[Tuple[str, str]] = []
        for item in args.expect_sha:
            if "=" not in item:
                raise ValueError(f"--expect-sha must be /path=sha256, got: {item}")
            p, h = item.split("=", 1)
            expect_shas.append(validate_expect_sha(p, h))
    except ValueError as exc:
        ap.error(str(exc))

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    script_text = build_gate_script(args.profile, iface, drag_sec, soak_sec, expect_shas)
    script_path = out_dir / "hil_gates.sh"
    script_path.write_text(script_text, encoding="utf-8")

    if args.dry_run:
        print(f"DRY_RUN_OK: wrote {script_path} ({len(script_text)} bytes) profile={args.profile}")
        return 0

    if not args.uart:
        ap.error("--uart (or GL_BENCH_UART) is required unless --selftest or --dry-run is set")

    httpd = None
    tmp_serve_dir: Optional[Path] = None

    try:
        if args.serve_probes_dir:
            if not host_ip:
                ap.error("--host-ip (or GL_BENCH_HOST_IP) is required with --serve-probes-dir")
            tmp_serve_dir = Path(tempfile.mkdtemp(prefix="gl-hil-http-"))
            for bin_name in ("drag_60fps", "ab_wire_prof", "glrec_stat", "udp_send"):
                src = Path(args.serve_probes_dir) / bin_name
                if not src.is_file():
                    ap.error(f"Missing ARMv7 probe binary: {src}")
                shutil.copy2(src, tmp_serve_dir / bin_name)
            shutil.copy2(script_path, tmp_serve_dir / "hil_gates.sh")
            httpd, port = start_ephemeral_http(tmp_serve_dir)
            probe_url = validate_probe_url(f"http://{host_ip}:{port}")
        elif not probe_url:
            ap.error("Provide either --serve-probes-dir + --host-ip or --probe-url")

        uart = UartSession(args.uart)
        try:
            g1_out = uart.run_commands(build_gate1_commands(), "HIL_G1_DONE", timeout_s=20.0)
            (out_dir / "gate1.log").write_text(g1_out, encoding="utf-8")

            stage_cmds = build_stage_commands(cmu_ip, probe_url)
            stage_out = uart.run_commands(stage_cmds, "HIL_STAGE_DONE", timeout_s=35.0)
            (out_dir / "stage.log").write_text(stage_out, encoding="utf-8")
            stage_ok, stage_detail = verify_stage_output(stage_out)
            if not stage_ok:
                print(f"ERROR: probe staging failed ({stage_detail}); see {out_dir / 'stage.log'}", file=sys.stderr)
                return 1

            expect_soak = args.profile in ("full", "cprxd") and soak_sec > 0
            suite_timeout = 180.0 + (soak_sec + 60.0 if expect_soak else 0.0)
            suite_out = uart.run_commands(["/tmp/hil/hil_gates.sh"], "HIL_SUITE_COMPLETE", timeout_s=suite_timeout)
            (out_dir / "suite.log").write_text(suite_out, encoding="utf-8")
        finally:
            uart.close()

        summary = evaluate_gates(
            g1_out,
            suite_out,
            args.profile,
            expect_shas,
            max_touch_p50_ms=args.max_touch_p50_ms,
            max_touch_p95_ms=args.max_touch_p95_ms,
            require_cold_eth0=args.require_cold_eth0,
            expect_soak=expect_soak,
            require_bt_handoff=args.require_bt_handoff,
        )
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(summary, indent=2))
        return 0 if summary["overall_pass"] else 1
    finally:
        if httpd is not None:
            httpd.shutdown()
            httpd.server_close()
        if tmp_serve_dir is not None:
            shutil.rmtree(tmp_serve_dir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
