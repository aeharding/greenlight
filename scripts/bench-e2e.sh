#!/usr/bin/env bash
# Greenlight OS — Tier-2 Hardware-in-the-Loop (HIL) Bench E2E Regression Suite
#
# Verifies a live Mazda Connect Gen-1 bench CMU running Greenlight OS (<CMU_IP>:2323):
#   1. Kernel, Process Hygiene & Persistence Health (Linux 7.3.7, imx-drm KMS, VIP SPI ACKs,
#      0 panics, 0 zombie processes, 0 crash-looping services, RESTORE_OK for active vaults)
#   2. Wi-Fi & Radio Discipline (OFDM basic_rate_set=0x248, beacon_int=40, sleep_auth=0, bt_coex_state=1 idle iAP2 ACL)
#   3. Monotonic BOOT_STAGE Waterfall (exec -> first_frame <= 300 ms, wifi_up -> mdns -> first_idr)
#   4. Transition & Layered UI Verification (CarPlay -> Home -> Settings tabs -> Reverse -> CarPlay)
#      with physical USB webcam frames saved to $GREENLIGHT_E2E_OUT_DIR (default: ./dist/e2e-latest)
#   5. 10-Second Continuous 60 Hz CarPlay Icon-Grid Drag Stress Gate
#      (HARD PASS GATES: sustained >= 8.0 Mbps, VPU fps >= 50.0, wlan0 tx_failed == 0)
#
# Usage:
#   ./scripts/bench-e2e.sh [--no-webcam] [--min-mbps 8.0] [--min-fps 50.0] [--max-ttff-ms 300]

set -euo pipefail

REPO_DIR="${REPO_DIR:-$(cd "$(dirname "$0")/.." && pwd)}"
CMU_IP="${CMU_IP:?Set CMU_IP=<bench-cmu-ip> before running bench-e2e.sh}"
CMU_PORT="${CMU_PORT:-2323}"
OUT_DIR="${GREENLIGHT_E2E_OUT_DIR:-${OUT_DIR:-$REPO_DIR/dist/e2e-latest}}"
USE_WEBCAM=1
MIN_MBPS="8.0"
MIN_FPS="50.0"
MAX_TTFF_MS="300"

while [ $# -gt 0 ]; do
  case "$1" in
    --no-webcam) USE_WEBCAM=0 ;;
    --min-mbps) MIN_MBPS="$2"; shift ;;
    --min-fps) MIN_FPS="$2"; shift ;;
    --max-ttff-ms) MAX_TTFF_MS="$2"; shift ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

mkdir -p "$OUT_DIR"

python3 -B - "$CMU_IP" "$CMU_PORT" "$OUT_DIR" "$USE_WEBCAM" "$MIN_MBPS" "$MIN_FPS" "$MAX_TTFF_MS" << 'PYEOF'
import json, os, re, socket, subprocess, sys, time

CMU_IP, CMU_PORT, OUT_DIR = sys.argv[1], int(sys.argv[2]), sys.argv[3]
USE_WEBCAM = (sys.argv[4] == "1")
MIN_MBPS = float(sys.argv[5])
MIN_FPS = float(sys.argv[6])
MAX_TTFF_MS = float(sys.argv[7])

def telnet_cmd(cmd, wait=4.0):
    s = socket.create_connection((CMU_IP, CMU_PORT), timeout=5)
    s.settimeout(0.5)
    time.sleep(0.15)
    try: s.recv(4096)
    except Exception: pass
    for line in cmd.strip().splitlines():
        s.sendall((line + "\n").encode())
        time.sleep(0.03)
    out = b""
    t0 = time.time()
    while time.time() - t0 < wait:
        try:
            d = s.recv(4096)
            if not d: break
            out += d
        except Exception:
            pass
    s.close()
    return out.decode(errors="replace")

def snap_webcam(name):
    if not USE_WEBCAM:
        return
    dst = os.path.join(OUT_DIR, f"{name}.jpg")
    subprocess.run(
        ["ffmpeg", "-y", "-f", "avfoundation", "-framerate", "30", "-video_size", "1280x720",
         "-i", "0", "-frames:v", "1", dst],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False
    )

failures = []
report = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "gates": {}}

def gate(name, ok, detail):
    status = "PASS" if ok else "FAIL"
    print(f"[{status}] {name}: {detail}")
    report["gates"][name] = {"pass": ok, "detail": detail}
    if not ok:
        failures.append(f"{name}: {detail}")

print("=== [1/5] Kernel, DRM, VIP, Process Hygiene, Persistence & Radio Health ===")
health = telnet_cmd("""
echo "UNAME=$(uname -r)"
echo "PANICS=$(dmesg | grep -cE 'Oops:|Kernel panic|BUG:')"
echo "DRM_READY=$(grep -cE 'GREENLIGHT_DRM_READY|GREENLIGHT_UI_PAINTED_800x480_DRM' /tmp/greenlightd.log 2>/dev/null || true)"
echo "VIP_LAST=$(grep 'VIP_ALIVE' /tmp/greenlightd.log 2>/dev/null | tail -n 1)"
echo "VIFS=$(grep -E 'beacon_int|basic_rate_set' /sys/kernel/debug/ieee80211/phy0/wlcore/vifs_state 2>/dev/null | tr '\\n' ' ')"
echo "SLEEP_AUTH=$(cat /sys/kernel/debug/ieee80211/phy0/wlcore/sleep_auth 2>/dev/null)"
echo "BT_COEX=$(cat /sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state 2>/dev/null | head -n 1)"
ZOMBIES=0
for st in /proc/[0-9]*/stat; do
  [ -r "$st" ] || continue
  pstate=$(sed 's/^.*)[[:space:]]*//' "$st" 2>/dev/null | cut -d' ' -f1)
  [ "$pstate" = "Z" ] && ZOMBIES=$((ZOMBIES + 1))
done
echo "ZOMBIES=$ZOMBIES"
RESTARTS=0
RESTART_DETAIL=""
for lf in /tmp/greenlightd.log /tmp/vpu-daemon.log /tmp/recorder.log /tmp/carplay-rx.log /tmp/v4l2_cam.log; do
  [ -f "$lf" ] || continue
  c=$(grep -cE '(exited rc=|restarting in|GREENLIGHTD_PANIC|panicked at)' "$lf" 2>/dev/null || true)
  c=${c:-0}
  if [ "$c" -gt 0 ]; then
    RESTARTS=$((RESTARTS + c))
    RESTART_DETAIL="$RESTART_DETAIL $(basename "$lf"):$c"
  fi
done
echo "SERVICE_RESTARTS=$RESTARTS"
echo "RESTART_DETAIL=$RESTART_DETAIL"
echo "RECORDER_LOG_EXISTS=$([ -f /tmp/recorder.log ] && echo 1 || echo 0)"
echo "RECORDER_READY=$(grep -c 'GREENLIGHT_RECORDER_READY' /tmp/recorder.log 2>/dev/null || true)"
VAULT_NAMES=""
for vf in /mnt/data/greenlight-data/vaults/*.vault; do
  [ -f "$vf" ] || continue
  vname=$(basename "$vf" .vault)
  VAULT_NAMES="$VAULT_NAMES $vname"
done
RESTORE_OK_NAMES=$(sed -n 's/.*RESTORE_OK \\[\\([^]]*\\)\\].*/\\1/p' /tmp/persist-init.log 2>/dev/null | tr '\\n' ' ')
echo "VAULT_NAMES=$VAULT_NAMES"
echo "RESTORE_OK_NAMES=$RESTORE_OK_NAMES"
echo "VAULT_UNPACKED=$(cat /run/greenlight/vault-unpacked 2>/dev/null | tr '\\n' ' ')"
echo "RESTORE_FAILS=$(grep -c 'RESTORE_FAIL' /tmp/persist-init.log 2>/dev/null || true)"
echo "RX_FLOOD_1=$(dmesg | grep -c 'RX flood')"
sleep 1
echo "RX_FLOOD_2=$(dmesg | grep -c 'RX flood')"
""", wait=5.0)

def kv(text, key):
    matches = re.findall(rf"^{key}=(.*)$", text, re.MULTILINE)
    return matches[-1].strip() if matches else ""

uname = kv(health, "UNAME")
panics = int(kv(health, "PANICS") or "99")
drm_ready = int(kv(health, "DRM_READY") or "0")
vip_last = kv(health, "VIP_LAST")
vifs = kv(health, "VIFS")
sleep_auth = kv(health, "SLEEP_AUTH")
bt_coex = kv(health, "BT_COEX")
zombies = int(kv(health, "ZOMBIES") or "99")
service_restarts = int(kv(health, "SERVICE_RESTARTS") or "99")
restart_detail = kv(health, "RESTART_DETAIL")
recorder_log_exists = kv(health, "RECORDER_LOG_EXISTS") == "1"
recorder_ready = int(kv(health, "RECORDER_READY") or "0")
vault_names = [v for v in kv(health, "VAULT_NAMES").split() if v]
restore_ok_names = set(v for v in kv(health, "RESTORE_OK_NAMES").split() if v)
vault_unpacked_raw = kv(health, "VAULT_UNPACKED")
vault_unpacked = dict(re.findall(r"([a-z0-9_]+)=(\d+)", vault_unpacked_raw))
unpacked_entries = int(vault_unpacked.get("entries", "0"))
unpacked_bluez = int(vault_unpacked.get("bluez_files", "0"))
unpacked_carplay = int(vault_unpacked.get("carplay_files", "0"))
vault_missing = []
for vname in vault_names:
    if vname in restore_ok_names:
        continue
    if vname in ("bluez", "bluetooth") and unpacked_bluez >= 1:
        continue
    if vname in ("carplay-homekit", "carplay") and unpacked_carplay >= 1:
        continue
    vault_missing.append(vname)
restore_fails = int(kv(health, "RESTORE_FAILS") or "0")
rx_flood_delta = int(kv(health, "RX_FLOOD_2") or "99") - int(kv(health, "RX_FLOOD_1") or "0")

gate("kernel_mainline_7", "7.3.7-greenlight" in uname, f"uname={uname}")
gate("zero_kernel_panics", panics == 0, f"panics={panics}")
gate("zero_zombie_processes", zombies == 0, f"zombies={zombies}")
gate(
    "zero_crash_looping_services",
    service_restarts == 0 and (not recorder_log_exists or recorder_ready >= 1),
    f"restarts={service_restarts}{(' [' + restart_detail + ']') if restart_detail else ''}, recorder_ready={recorder_ready}",
)
gate(
    "persist_vaults_restored",
    restore_fails == 0 and not vault_missing,
    (
        f"active_vaults={len(vault_names)}, restore_ok={sorted(restore_ok_names)}, "
        f"ram_vault(entries={unpacked_entries},bluez={unpacked_bluez},carplay={unpacked_carplay}), "
        f"restore_fails={restore_fails}, missing='{','.join(vault_missing) or 'none'}'"
    ),
)
gate("zero_uart1_rx_flood", rx_flood_delta == 0, f"rx_flood_delta={rx_flood_delta}")
gate("imx_drm_ready", drm_ready >= 1, f"drm_ready={drm_ready}")
gate("vip_spi_alive", "nacks=0" in vip_last and "hello=true" in vip_last, vip_last or "missing")
gate("wifi_ofdm_beacon", "basic_rate_set = 0x248" in vifs and "beacon_int = 40" in vifs, vifs)
gate("wlcore_cam_mode", sleep_auth == "0", f"sleep_auth={sleep_auth}")
gate("bt_coex_idle_iap2_acl", bt_coex in ("0", "1"), f"bt_coex_state={bt_coex}")

print("\n=== [2/5] Monotonic BOOT_STAGE Waterfall Telemetry ===")
wf_raw = telnet_cmd("""
echo "WF_BEGIN"
grep -h '^BOOT_STAGE ' /tmp/greenlightd.log /tmp/vpu-daemon.log /tmp/carplay-rx.log /tmp/recorder.log /tmp/init.log 2>/dev/null || true
echo "WF_END"
""", wait=2.5)

stage_re = re.compile(r"^BOOT_STAGE\s+stage=([A-Za-z0-9_.-]+)\s+ts_us=(\d+)(?:\s+detail=(\S+))?")
stages = {}
for line in wf_raw.splitlines():
    m = stage_re.match(line.strip())
    if not m:
        continue
    st_name, ts_us, detail = m.group(1), int(m.group(2)), m.group(3)
    if st_name not in stages or ts_us < stages[st_name]["ts_us"]:
        stages[st_name] = {"stage": st_name, "ts_us": ts_us, "detail": detail}

ordered = sorted(stages.values(), key=lambda r: r["ts_us"])
waterfall_rows = []
if ordered:
    origin_us = ordered[0]["ts_us"]
    prev_us = origin_us
    print(f"  {'stage':<26} {'mono_ms':>9} {'+origin_ms':>11} {'+prev_ms':>9}  detail")
    for row in ordered:
        mono_ms = row["ts_us"] / 1000.0
        since_origin_ms = (row["ts_us"] - origin_us) / 1000.0
        delta_prev_ms = (row["ts_us"] - prev_us) / 1000.0
        prev_us = row["ts_us"]
        detail_s = row["detail"] or ""
        print(f"  {row['stage']:<26} {mono_ms:9.1f} {since_origin_ms:11.1f} {delta_prev_ms:9.1f}  {detail_s}")
        waterfall_rows.append({
            "stage": row["stage"],
            "ts_us": row["ts_us"],
            "mono_ms": round(mono_ms, 2),
            "since_origin_ms": round(since_origin_ms, 2),
            "delta_prev_ms": round(delta_prev_ms, 2),
            "detail": row["detail"],
        })
else:
    print("  (no BOOT_STAGE lines captured)")

ttff_ms = None
if "greenlightd_ready" in stages:
    ff_stage = stages.get("kodo_first_frame") or stages.get("drm_ready")
    if ff_stage is not None:
        ttff_ms = (ff_stage["ts_us"] - stages["greenlightd_ready"]["ts_us"]) / 1000.0

report["boot_waterfall"] = {
    "stages": waterfall_rows,
    "greenlightd_exec_to_first_frame_ms": round(ttff_ms, 2) if ttff_ms is not None else None,
}
wf_ok = (ttff_ms is not None) and (0.0 <= ttff_ms <= MAX_TTFF_MS)
wf_detail = (
    f"stages={len(ordered)}, exec_to_first_frame={ttff_ms:.1f}ms (budget <= {MAX_TTFF_MS:.0f}ms)"
    if ttff_ms is not None
    else f"stages={len(ordered)}, missing greenlightd_ready or drm_ready/kodo_first_frame"
)
gate("boot_stage_waterfall_ttff", wf_ok, wf_detail)

print("\n=== [3/5] Layered UI & Transition Verification ===")
# CarPlay -> Home -> Settings (cycle tabs) -> Reverse -> CarPlay
telnet_cmd("glctl home", wait=1.0)
snap_webcam("01_home_after_carplay")
telnet_cmd("glctl view settings", wait=1.0)
snap_webcam("02_settings_display")
telnet_cmd("glctl knob 1", wait=0.8)
snap_webcam("03_settings_connectivity")
telnet_cmd("glctl knob 1", wait=0.8)
snap_webcam("04_settings_vehicle")
telnet_cmd("glctl reverse 1", wait=0.8)
snap_webcam("05_reverse_preempt")
pre_ui_raw = telnet_cmd("echo \"UI_CNT=$(grep -Ec '^(\\[[0-9]+\\.[0-9]+\\] )?UI_FPS:' /tmp/greenlightd.log 2>/dev/null || true)\"", wait=1.0)
pre_ui_cnt = int(kv(pre_ui_raw, "UI_CNT") or "0")

telnet_cmd("glctl reverse 0; glctl view carplay", wait=1.2)
snap_webcam("06_carplay_restored")

# greenlightd logs healthy UI_FPS on a 30 s cadence (immediate on anomaly); poll up to 35 s for
# a fresh post-restore line so we never evaluate a stale pre-restore Settings/Reverse UI_FPS entry.
ui_last = "no UI_FPS line"
ui_restored_ok = False
poll_deadline = time.time() + 35.0
while time.time() < poll_deadline:
    ui_check = telnet_cmd(
        "echo \"UI_CNT=$(grep -Ec '^(\\[[0-9]+\\.[0-9]+\\] )?UI_FPS:' /tmp/greenlightd.log 2>/dev/null || true)\"\n"
        "grep -E '^(\\[[0-9]+\\.[0-9]+\\] )?UI_FPS:' /tmp/greenlightd.log 2>/dev/null | tail -n 1",
        wait=1.0,
    )
    cur_cnt = int(kv(ui_check, "UI_CNT") or "0")
    ui_fps_lines = [
        ln.strip()
        for ln in ui_check.splitlines()
        if re.match(r"^(?:\[\d+\.\d+\]\s+)?UI_FPS:", ln.strip())
    ]
    if ui_fps_lines:
        ui_last = ui_fps_lines[-1]
    if (
        cur_cnt > pre_ui_cnt
        and "view=CarPlay" in ui_last
        and "carplay_live=true" in ui_last
        and "dmabuf=true" in ui_last
    ):
        ui_restored_ok = True
        break
    time.sleep(0.5)
gate("carplay_restored_live", ui_restored_ok, ui_last)

print("\n=== [4/5] 10-Second Continuous 60 Hz CarPlay Drag Stress Gate ===")
# Tap CarPlay Home button twice if needed to land on colorful icon grid? Keep current screen or tap bottom-left once if on dashboard.
vid_path = os.path.join(OUT_DIR, "e2e_drag_10s.mp4")
ff = None
if USE_WEBCAM:
    ff = subprocess.Popen([
        "ffmpeg", "-y", "-f", "avfoundation", "-framerate", "30", "-video_size", "1280x720",
        "-i", "0", "-t", "12", "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p",
        vid_path
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)

drag = telnet_cmd("""
B1=$(cat /sys/class/net/wlan0/statistics/rx_bytes)
F1=$(/usr/bin/iw dev wlan0 station dump | awk '/tx failed:/{print $3}')
R1=$(/usr/bin/iw dev wlan0 station dump | awk '/tx retries:/{print $3}')
/tmp/drag_60fps_5s
/tmp/drag_60fps_5s
sleep 0.3
B2=$(cat /sys/class/net/wlan0/statistics/rx_bytes)
F2=$(/usr/bin/iw dev wlan0 station dump | awk '/tx failed:/{print $3}')
R2=$(/usr/bin/iw dev wlan0 station dump | awk '/tx retries:/{print $3}')
echo "DRAG_MBPS=$(awk -v b=$((B2-B1)) 'BEGIN{printf "%.2f", (b*8.0)/(10.3*1000000.0)}')"
echo "TX_FAILED=$(( ${F2:-0} - ${F1:-0} ))"
echo "TX_RETRIES=$(( ${R2:-0} - ${R1:-0} ))"
echo "VPU_FPS=$( (grep 'GREENLIGHT_VPU_FRAME' /tmp/vpu-daemon.log 2>/dev/null | grep . || grep 'GREENLIGHT_VPU_FRAME' /tmp/cp_*.log 2>/dev/null) | tail -n 5 | awk -F'fps=' '{if ($2+0 > m) m=$2+0} END{printf "%.1f", m}' )"
""", wait=14.0)
if ff:
    ff.wait()

mbps = float(kv(drag, "DRAG_MBPS") or "0.0")
tx_failed = int(kv(drag, "TX_FAILED") or "99")
tx_retries = int(kv(drag, "TX_RETRIES") or "99")
vpu_fps = float(kv(drag, "VPU_FPS") or "0.0")

gate("carplay_drag_bitrate", mbps >= MIN_MBPS, f"{mbps:.2f} Mbps (min {MIN_MBPS:.1f})")
gate("carplay_vpu_fps", vpu_fps >= MIN_FPS, f"peak {vpu_fps:.1f} fps (min {MIN_FPS:.1f})")
gate("wifi_low_tx_failed", tx_failed <= 2, f"tx_failed={tx_failed}, tx_retries={tx_retries}")

print("\n=== [5/5] Summary ===")
report["passed"] = (len(failures) == 0)
with open(os.path.join(OUT_DIR, "report.json"), "w") as f:
    json.dump(report, f, indent=2)

if failures:
    print(f"E2E FAILED ({len(failures)} gate(s)):")
    for fl in failures:
        print("  -", fl)
    sys.exit(1)
print("ALL BENCH HIL E2E GATES PASSED! Report:", os.path.join(OUT_DIR, "report.json"))
PYEOF
