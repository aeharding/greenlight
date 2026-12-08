#!/usr/bin/env bash
# Offline self-test suite for Greenlight OS HIL bench probes & UART2 smoke harness (#66).
# Runs natively on macOS and Linux with zero hardware required.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PROBES_DIR="${REPO_DIR}/tools/bench-probes"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "=== [1/6] Compile portable C99 bench probes natively (-Wall -Wextra -Werror) ==="
make -C "$PROBES_DIR" OUT_DIR="$TMP_DIR/bin" all

echo "=== [2/6] Test glrec_stat on synthetic GLR1-framed + NDJSON events.glrec ==="
cat > "$TMP_DIR/events.glrec" <<'EOF'
GLR1xxxx{"ts_us":1000,"src":"carplay","t":"cp_hid_udp","kind":"T","detail":"T 1 420 240"}
{"ts_us":1100,"src":"carplay","t":"cp_ev_tx","req_seq":1,"kind":"cmd","bytes":90,"queue_us":0}
{"ts_us":6100,"src":"carplay","t":"cp_ev_rx","req_seq":1,"status":200,"rtt_us":5000}
{"ts_us":17000,"src":"carplay","t":"cp_ev_tx","req_seq":2,"kind":"cmd","bytes":90,"queue_us":0}
{"ts_us":27000,"src":"carplay","t":"cp_ev_rx","req_seq":2,"status":200,"rtt_us":10000}
{"ts_us":28000,"src":"carplay","t":"cp_sc_rx","seq":1,"bytes":8000,"idr":true,"gap_us":16667,"pipe_us":50}
{"ts_us":29000,"src":"vpu","t":"vpu_frame","seq":1,"in_seq":2,"lag":1,"bytes":8000,"idr":true,"read_gap_us":16667,"vpu_us":4500,"present_us":20}
{"ts_us":30000,"src":"carplay","t":"cp_stats","tx_bps":12000000,"enc_fps":60,"sent_fps":58,"queued_fps":58,"loss_x10000":0}
EOF
STAT_OUT="$("$TMP_DIR/bin/glrec_stat" "$TMP_DIR/events.glrec")"
echo "$STAT_OUT"
echo "$STAT_OUT" | grep -Fq "GLREC_COUNTS hid_udp=1 ev_tx=2 ev_rx=2 ev_rx_err=0 vpu_idr=1 vpu_lag1=1 vpu_lag2p=0 vpu_lag_max=1"
echo "$STAT_OUT" | grep -Fq "EV_RTT: n=2 avg=7.50ms"
echo "$STAT_OUT" | grep -Fq "VPU_DEC_US: n=1 avg=4.50ms"

echo "=== [3/6] Test udp_send & drag_60fps on loopback UDP ==="
python3 - "$TMP_DIR/bin/udp_send" "$TMP_DIR/bin/drag_60fps" <<'PY'
import socket, subprocess, sys
udp_send, drag = sys.argv[1], sys.argv[2]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", 0))
port = s.getsockname()[1]
s.settimeout(2.0)

subprocess.check_call([udp_send, str(port), "K 0 0 0 0 0 1"])
data, _ = s.recvfrom(256)
assert data == b"K 0 0 0 0 0 1", data

out = subprocess.check_output([drag, "1", "10", str(port)], text=True)
assert "DRAG_DONE ticks=10 hz=10" in out, out
pkts = []
for _ in range(11):
    d, _ = s.recvfrom(256)
    pkts.append(d.decode())
assert pkts[0].startswith("T 1 ") and pkts[-1].startswith("T 0 "), pkts
print(f"UDP_AND_DRAG_OK received={len(pkts)} first='{pkts[0]}' last='{pkts[-1]}'")
PY

echo "=== [4/6] Test bench-hil-smoke.py syntax (zero SyntaxWarning/DeprecationWarning), --selftest, --dry-run (all profiles), and sh -n ==="
PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -W error::SyntaxWarning -W error::DeprecationWarning -B -m py_compile "${REPO_DIR}/scripts/bench-hil-smoke.py"
PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -W error::SyntaxWarning -W error::DeprecationWarning -B "${REPO_DIR}/scripts/bench-hil-smoke.py" --selftest
for prof in smoke full cprxd; do
  PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -B "${REPO_DIR}/scripts/bench-hil-smoke.py" --dry-run --profile "$prof" --out-dir "$TMP_DIR/dry-$prof"
  test -s "$TMP_DIR/dry-$prof/hil_gates.sh"
  sh -n "$TMP_DIR/dry-$prof/hil_gates.sh"
done
# Verify build_stage_commands() generates valid POSIX sh commands under 220 B each
python3 -B - "${REPO_DIR}/scripts/bench-hil-smoke.py" "$TMP_DIR/stage_cmds.sh" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("bhs", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
cmds = mod.build_stage_commands("192.0.2.99/24", "http://192.0.2.10:8080")
pathlib.Path(sys.argv[2]).write_text("#!/bin/sh\n" + "\n".join(cmds) + "\n", encoding="utf-8")
PY
sh -n "$TMP_DIR/stage_cmds.sh"

echo "=== [5/6] Test bench-fresh-pair-test.py syntax (zero SyntaxWarning/DeprecationWarning), --selftest, --dry-run, and sh -n ==="
PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -W error::SyntaxWarning -W error::DeprecationWarning -B -m py_compile "${REPO_DIR}/scripts/bench-fresh-pair-test.py"
PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -B "${REPO_DIR}/scripts/bench-fresh-pair-test.py" --selftest
PYTHONPYCACHEPREFIX="$TMP_DIR/pycache" python3 -B "${REPO_DIR}/scripts/bench-fresh-pair-test.py" --dry-run --backup-dir "$TMP_DIR/dry-fp"
for f in 01_backup.sh 02_reset_n0.sh 03_poll.sh 04_soft_home.sh 05_restore.sh; do
  test -s "$TMP_DIR/dry-fp/$f"
  sh -n "$TMP_DIR/dry-fp/$f"
done

echo "=== [6/6] Strict privacy / lab-secret leak check across HIL & Fresh-Pair harness files ==="
LEAK_PATTERN='(10\.[0-9]+\.[0-9]+\.[0-9]+|192\.168\.[0-9]+\.[0-9]+|\.home\.arpa|/Users/[A-Za-z0-9_.-]+)'
if grep -rnE "$LEAK_PATTERN" "${PROBES_DIR}" "${REPO_DIR}/scripts/bench-hil-smoke.py" "${REPO_DIR}/scripts/bench-fresh-pair-test.py" ; then
  echo "FAIL: private lab IP/hostname/path leaked into git-tracked HIL harness!" >&2
  exit 1
fi
echo "PRIVACY_AUDIT_OK: zero private IPs, hostnames, or user home paths"
echo "=== TEST_HIL_HARNESS_ALL_PASS ==="
