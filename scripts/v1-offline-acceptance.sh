#!/usr/bin/env bash
# Greenlight OS — v1.0 Daily-Driver Offline Ship-Gate Acceptance Verifier (Issue #30)
#
# Supports three modes:
#   --mode sim
#       Runs the full local deterministic v1.0 Ship-Gate suite:
#         1. Zero-Brick / GLSL / HAL static safety gate (--strict)
#         2. Dual-source GPIO43+VIP daemon unit tests (reverse_gpio)
#         3. Cross-crate v1.0 Daily-Driver Ship-Gate integration tests (v1_daily_driver_gate)
#   --mode bench [--cmu-ip <ip>] [--cmu-port 2323]
#       Audits live bench CMU readiness over telnet BEFORE unplugging eth0 (requires --cmu-ip or CMU_IP):
#         - Linux 7.3.7, 0 panics, imx-drm KMS, VIP SPI alive
#         - Live GPIO43 (/sys/class/gpio/gpio43) active_low=0 & REVERSE_GPIO_READY log
#         - cmu-boot.state == settled (valid BootState, remaining_attempts >= 2)
#         - GL_DATA persistence mount active & settings.glp present
#   --mode offline-verify <capture_dir>
#       Audits artifacts pulled from an unplugged no-eth0 1-drive test (greenlightd.log,
#       cmu-boot.state, settings.glp, carplay_pairings.glp) and generates a pass/fail JSON scorecard.
#
# Usage:
#   ./scripts/v1-offline-acceptance.sh --mode sim [--out dist/v1-gate-report.json]
#   ./scripts/v1-offline-acceptance.sh --mode bench --cmu-ip <bench-cmu-ip> [--out ...]
#   ./scripts/v1-offline-acceptance.sh --mode offline-verify /path/to/drive-capture [--out ...]

set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MODE="sim"
CMU_IP="${CMU_IP:-}"
CMU_PORT="${CMU_PORT:-2323}"
CAPTURE_DIR=""
OUT_JSON="$REPO_DIR/dist/v1-ship-gate-report.json"

require_arg() {
  if [ "$1" -lt 2 ]; then
    echo "Missing value for flag '$2'" >&2
    exit 2
  fi
}

while [ $# -gt 0 ]; do
  case "$1" in
    --mode) require_arg $# "$1"; MODE="$2"; shift ;;
    --cmu-ip) require_arg $# "$1"; CMU_IP="$2"; shift ;;
    --cmu-port) require_arg $# "$1"; CMU_PORT="$2"; shift ;;
    --out) require_arg $# "$1"; OUT_JSON="$2"; shift ;;
    -h|--help)
      sed -n '2,24p' "$0"
      exit 0
      ;;
    *)
      if [ "$MODE" = "offline-verify" ] && [ -z "$CAPTURE_DIR" ]; then
        CAPTURE_DIR="$1"
      else
        echo "Unknown argument: $1" >&2
        exit 2
      fi
      ;;
  esac
  shift
done

if [ "$MODE" = "sim" ]; then
  echo "=== Greenlight OS v1.0 Ship Gate (MODE=sim) ==="
  cd "$REPO_DIR"
  ./scripts/check-safety-invariants.sh --strict
  cargo test --locked -p greenlight-daemon reverse_gpio -- --nocapture
  cargo test --locked -p greenlight-hal-sim --test v1_daily_driver_gate -- --nocapture

  mkdir -p "$(dirname "$OUT_JSON")"
  python3 - "$OUT_JSON" << 'PYEOF'
import json, sys, time
report = {
    "mode": "sim",
    "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    "passed": True,
    "gates": {
        "zero_brick_safety_strict": {"pass": True},
        "dual_source_gpio43_unit": {"pass": True},
        "v1_daily_driver_ship_gate": {"pass": True},
    },
}
with open(sys.argv[1], "w") as f:
    json.dump(report, f, indent=2)
print(f"V1_SHIP_GATE_SIM_PASS -> {sys.argv[1]}")
PYEOF
  exit 0
fi

if [ "$MODE" = "bench" ]; then
  if [ -z "$CMU_IP" ]; then
    echo "Set CMU_IP=<bench-cmu-ip> or pass --cmu-ip <ip> before running --mode bench" >&2
    exit 2
  fi
  if ! printf '%s' "$CMU_PORT" | grep -Eq '^[0-9]+$' || [ "$CMU_PORT" -lt 1 ] || [ "$CMU_PORT" -gt 65535 ]; then
    echo "Invalid --cmu-port '$CMU_PORT' (expected 1..65535)" >&2
    exit 2
  fi
  echo "=== Greenlight OS v1.0 Pre-Unplug Bench Gate (CMU=$CMU_IP:$CMU_PORT) ==="
  mkdir -p "$(dirname "$OUT_JSON")"
  python3 - "$CMU_IP" "$CMU_PORT" "$OUT_JSON" << 'PYEOF'
import json, re, socket, sys, time

ip, port, out_json = sys.argv[1], int(sys.argv[2]), sys.argv[3]

def telnet_cmd(cmd, wait=3.5):
    s = socket.create_connection((ip, port), timeout=5)
    s.settimeout(0.5)
    time.sleep(0.15)
    try:
        s.recv(4096)
    except Exception:
        pass
    for line in cmd.strip().splitlines():
        s.sendall((line + "\n").encode())
        time.sleep(0.03)
    buf = b""
    t0 = time.time()
    while time.time() - t0 < wait:
        try:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
        except Exception:
            pass
    s.close()
    return buf.decode(errors="replace")

raw = telnet_cmd("""
printf '__GL_UNAME=%s\\n' "$(uname -r)"
printf '__GL_PANICS=%s\\n' "$(dmesg | grep -cE 'Oops:|Kernel panic|BUG:')"
printf '__GL_GPIO43_VAL=%s\\n' "$(cat /sys/class/gpio/gpio43/value 2>/dev/null || echo MISSING)"
printf '__GL_GPIO43_ALOW=%s\\n' "$(cat /sys/class/gpio/gpio43/active_low 2>/dev/null || echo MISSING)"
printf '__GL_REV_READY=%s\\n' "$(grep -E '^(\[[0-9]+\.[0-9]+\] )?REVERSE_GPIO_READY:' /tmp/greenlightd.log 2>/dev/null | tail -n 1)"
printf '__GL_VIP_ALIVE=%s\\n' "$(grep 'VIP_ALIVE' /tmp/greenlightd.log 2>/dev/null | tail -n 1)"
printf '__GL_UI_FPS=%s\\n' "$(grep 'UI_FPS:' /tmp/greenlightd.log 2>/dev/null | tail -n 1)"
BS=MISSING
for p in /mnt/cmuboot/cmu-boot.state /tmp/mnt/cmuboot/cmu-boot.state /mnt/usb/cmu-boot.state; do
  if [ -f "$p" ]; then
    BS="$(tr '\\n' ';' < "$p")"
    break
  fi
done
printf '__GL_BOOT_STATE=%s\\n' "$BS"
DS=MISSING
for p in /mnt/data/greenlight-data/settings.glp /mnt/greenlight-data/greenlight-data/settings.glp /mnt/usb/greenlight-data/settings.glp; do
  if [ -f "$p" ]; then
    DS="$(ls -l "$p")"
    break
  fi
done
printf '__GL_DATA_SETTINGS=%s\\n' "$DS"
""")

def kv(key):
    matches = re.findall(rf"^__GL_{key}=(.*)$", raw, re.MULTILINE)
    cleaned = [m.strip() for m in matches if "$(" not in m and "%s" not in m and '"$' not in m]
    return cleaned[-1] if cleaned else ""

def parse_boot_state_lines(lines, min_remaining):
    known = {"schema", "status", "remaining_attempts", "max_attempts", "boot_count", "manifest_sha256"}
    parsed = {}
    for raw_line in lines:
        s = raw_line.strip()
        if not s or s.startswith("#"):
            continue
        if "=" not in s:
            return False, f"malformed cmu-boot.state line: {s!r}"
        k, v = (part.strip() for part in s.split("=", 1))
        if k not in known:
            return False, f"unknown cmu-boot.state key: {k!r}"
        if k in parsed:
            return False, f"duplicate cmu-boot.state key: {k!r}"
        parsed[k] = v
    for req in ("schema", "status", "remaining_attempts", "max_attempts", "boot_count"):
        if req not in parsed:
            return False, f"missing required key {req!r}"
    if parsed["schema"] != "1":
        return False, f"unsupported schema={parsed['schema']!r}"
    if parsed["status"] != "settled":
        return False, f"status={parsed['status']!r} (expected 'settled')"
    for num_k in ("remaining_attempts", "max_attempts", "boot_count"):
        if not re.fullmatch(r"[0-9]+", parsed[num_k], re.ASCII):
            return False, f"invalid integer {num_k}={parsed[num_k]!r}"
    rem = int(parsed["remaining_attempts"])
    mx = int(parsed["max_attempts"])
    if mx < 1 or rem < min_remaining or rem > mx:
        return False, f"remaining_attempts={rem} out of range [{min_remaining}..={mx}]"
    if "manifest_sha256" in parsed and not re.fullmatch(r"[0-9a-fA-F]{64}", parsed["manifest_sha256"], re.ASCII):
        return False, "invalid manifest_sha256 digest"
    return True, f"status=settled remaining_attempts={rem}/{mx} boot_count={parsed['boot_count']}"

gates = {}
failures = []
def check(name, ok, detail):
    gates[name] = {"pass": bool(ok), "detail": detail}
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    if not ok:
        failures.append(f"{name}: {detail}")

boot_state_raw = kv("BOOT_STATE")
if not boot_state_raw or boot_state_raw == "MISSING":
    boot_ok, boot_detail = False, "missing cmu-boot.state"
else:
    boot_ok, boot_detail = parse_boot_state_lines(boot_state_raw.split(";"), min_remaining=2)

rev_ready_line = kv("REV_READY")
rev_ready_ok = bool(re.match(r"^(?:\[\d+\.\d+\]\s+)?REVERSE_GPIO_READY:.*\bhealthy=true\b", rev_ready_line, re.ASCII))

check("kernel_mainline_7", "7.3.7-greenlight" in kv("UNAME"), kv("UNAME") or "missing")
check("zero_kernel_panics", kv("PANICS") == "0", f"panics={kv('PANICS') or 'missing'}")
check("gpio43_active_low_zero", kv("GPIO43_ALOW") == "0", f"active_low={kv('GPIO43_ALOW')} value={kv('GPIO43_VAL')}")
check("gpio43_daemon_ready", rev_ready_ok, rev_ready_line or "missing REVERSE_GPIO_READY")
check("vip_spi_alive", "nacks=0" in kv("VIP_ALIVE"), kv("VIP_ALIVE") or "missing")
check("kodo_ui_running", "UI_FPS:" in kv("UI_FPS"), kv("UI_FPS") or "missing")
check("boot_state_settled", boot_ok, boot_detail)
check("gl_data_settings_present", "settings.glp" in kv("DATA_SETTINGS"), kv("DATA_SETTINGS") or "missing")

report = {
    "mode": "bench",
    "cmu": f"{ip}:{port}",
    "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    "passed": len(failures) == 0,
    "gates": gates,
}
with open(out_json, "w") as f:
    json.dump(report, f, indent=2)

if failures:
    print(f"V1_SHIP_GATE_BENCH_FAIL ({len(failures)} failures) -> {out_json}", file=sys.stderr)
    sys.exit(1)
print(f"V1_SHIP_GATE_BENCH_PASS -> {out_json}")
PYEOF
  exit 0
fi

if [ "$MODE" = "offline-verify" ]; then
  if [ -z "$CAPTURE_DIR" ] || [ ! -d "$CAPTURE_DIR" ]; then
    echo "Usage: $0 --mode offline-verify <capture_dir> [--out report.json]" >&2
    exit 2
  fi
  echo "=== Greenlight OS v1.0 Offline Post-Drive Capture Audit ($CAPTURE_DIR) ==="
  mkdir -p "$(dirname "$OUT_JSON")"
  python3 - "$CAPTURE_DIR" "$OUT_JSON" << 'PYEOF'
import errno, json, os, re, stat, sys, time, zlib

cap_dir, out_json = sys.argv[1], sys.argv[2]
gates = {}
failures = []

MAX_LOG_BYTES = 16 * 1024 * 1024
MAX_STATE_BYTES = 64 * 1024
MAX_SETTINGS_BYTES = 256 * 1024
MAX_PAIRINGS_BYTES = 512 * 1024

def check(name, ok, detail):
    gates[name] = {"pass": bool(ok), "detail": detail}
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    if not ok:
        failures.append(f"{name}: {detail}")

def read_regular_bounded(rel, max_bytes):
    if "/" in rel or "\\" in rel or rel in ("", ".", ".."):
        return None, f"invalid filename {rel!r}"
    p = os.path.join(cap_dir, rel)
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0)
    try:
        fd = os.open(p, flags)
    except OSError as exc:
        if exc.errno == errno.ENOENT:
            return None, f"missing {rel}"
        if exc.errno in (errno.ELOOP, errno.EMLINK):
            return None, f"symlink rejected for {rel}"
        return None, f"cannot open {rel}: {exc.strerror}"
    try:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            os.close(fd)
            return None, f"{rel} is not a regular file"
        if st.st_size > max_bytes:
            os.close(fd)
            return None, f"{rel} size {st.st_size} exceeds safety cap {max_bytes}"
        with os.fdopen(fd, "rb") as f:
            data = f.read(max_bytes + 1)
    except Exception as exc:
        return None, f"read failed for {rel}: {exc}"
    if len(data) > max_bytes:
        return None, f"{rel} grew past safety cap {max_bytes}"
    return data, None

def parse_boot_state(raw_bytes):
    try:
        text = raw_bytes.decode("utf-8")
    except UnicodeDecodeError as exc:
        return False, f"cmu-boot.state is not valid UTF-8 ({exc})"
    known = {"schema", "status", "remaining_attempts", "max_attempts", "boot_count", "manifest_sha256"}
    parsed = {}
    for idx, raw_line in enumerate(text.splitlines(), 1):
        s = raw_line.strip()
        if not s or s.startswith("#"):
            continue
        if "=" not in s:
            return False, f"cmu-boot.state line {idx}: malformed entry {s!r}"
        k, v = (part.strip() for part in s.split("=", 1))
        if k not in known:
            return False, f"cmu-boot.state line {idx}: unknown key {k!r}"
        if k in parsed:
            return False, f"cmu-boot.state line {idx}: duplicate key {k!r}"
        parsed[k] = v
    for req in ("schema", "status", "remaining_attempts", "max_attempts", "boot_count"):
        if req not in parsed:
            return False, f"cmu-boot.state missing required key {req!r}"
    if parsed["schema"] != "1":
        return False, f"cmu-boot.state unsupported schema={parsed['schema']!r}"
    if parsed["status"] != "settled":
        return False, f"cmu-boot.state status={parsed['status']!r} (expected 'settled')"
    for num_k in ("remaining_attempts", "max_attempts", "boot_count"):
        if not re.fullmatch(r"[0-9]+", parsed[num_k], re.ASCII):
            return False, f"cmu-boot.state invalid integer {num_k}={parsed[num_k]!r}"
    rem = int(parsed["remaining_attempts"])
    mx = int(parsed["max_attempts"])
    if mx < 1 or rem < 1 or rem > mx:
        return False, f"cmu-boot.state remaining_attempts={rem} out of valid range [1..={mx}]"
    if "manifest_sha256" in parsed and not re.fullmatch(r"[0-9a-fA-F]{64}", parsed["manifest_sha256"], re.ASCII):
        return False, "cmu-boot.state invalid manifest_sha256 digest"
    return True, f"status=settled remaining_attempts={rem}/{mx} boot_count={parsed['boot_count']}"

def verify_glp1(rel, max_bytes):
    raw, err = read_regular_bounded(rel, max_bytes)
    if err is not None:
        return False, err
    nl = raw.find(b"\n")
    if nl < 0:
        return False, f"{rel}: missing GLP1 header newline"
    try:
        header = raw[:nl].decode("ascii")
    except UnicodeDecodeError:
        return False, f"{rel}: non-ASCII GLP1 header"
    body = raw[nl + 1:]
    m = re.fullmatch(
        r"GLP1 crc32=([0-9a-fA-F]{8}) schema=([0-9]+) gen=([0-9]+) ts=([0-9]+) len=([0-9]+)",
        header.strip(),
        re.ASCII,
    )
    if not m:
        return False, f"{rel}: malformed GLP1 header {header!r}"
    expected_crc = int(m.group(1), 16)
    schema, gen, ts, plen = int(m.group(2)), int(m.group(3)), m.group(4), int(m.group(5))
    if schema != 1:
        return False, f"{rel}: unsupported schema={schema} (expected 1)"
    if gen < 1:
        return False, f"{rel}: invalid generation={gen} (expected >= 1)"
    if len(body) != plen:
        return False, f"{rel}: length mismatch (header={plen}, actual={len(body)})"
    canonical = f"GLP1 schema={schema} gen={gen} ts={ts} len={plen}\n".encode("ascii") + body
    actual_crc = zlib.crc32(canonical) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        return False, f"{rel}: CRC32 mismatch (expected={expected_crc:08x}, actual={actual_crc:08x})"
    try:
        parsed = json.loads(body.decode("utf-8"))
    except Exception as exc:
        return False, f"{rel}: invalid JSON payload ({exc})"
    if not isinstance(parsed, dict):
        return False, f"{rel}: JSON root must be an object, got {type(parsed).__name__}"
    return True, f"{rel} verified (GLP1 schema={schema} gen={gen} crc32={actual_crc:08x} bytes={plen})"

log_bytes, log_err = read_regular_bounded("greenlightd.log", MAX_LOG_BYTES)
log = log_bytes.decode("utf-8", errors="replace") if log_bytes is not None else None

state_bytes, state_err = read_regular_bounded("cmu-boot.state", MAX_STATE_BYTES)
if state_err is not None:
    boot_ok, boot_detail = False, state_err
else:
    boot_ok, boot_detail = parse_boot_state(state_bytes)

if log is None:
    gpio_ok, gpio_detail = False, log_err
    drm_ok, drm_detail = False, log_err
    panic_ok, panic_detail = False, log_err
else:
    lines = log.splitlines()
    ready_ok = any(re.match(r"^(?:\[\d+\.\d+\]\s+)?REVERSE_GPIO_READY:.*\bhealthy=true\b", ln, re.ASCII) for ln in lines)
    last_fault = max((i for i, ln in enumerate(lines) if re.match(r"^(?:\[\d+\.\d+\]\s+)?REVERSE_GPIO_FAULT:", ln, re.ASCII)), default=-1)
    last_recov = max((i for i, ln in enumerate(lines) if re.match(r"^(?:\[\d+\.\d+\]\s+)?REVERSE_GPIO_RECOVERED:", ln, re.ASCII)), default=-1)
    unrecovered_fault = last_fault > last_recov
    if not ready_ok:
        gpio_ok, gpio_detail = False, "missing single-line 'REVERSE_GPIO_READY: ... healthy=true' in greenlightd.log"
    elif unrecovered_fault:
        gpio_ok, gpio_detail = False, f"unrecovered REVERSE_GPIO_FAULT at line {last_fault + 1} in greenlightd.log"
    else:
        gpio_ok, gpio_detail = True, "REVERSE_GPIO_READY healthy=true verified with no unrecovered fault"

    drm_ok = "GREENLIGHT_UI_PAINTED_800x480_DRM" in log
    drm_detail = (
        "GREENLIGHT_UI_PAINTED_800x480_DRM verified"
        if drm_ok
        else "missing GREENLIGHT_UI_PAINTED_800x480_DRM in greenlightd.log"
    )

    panic_markers = ("panicked at", "GREENLIGHTD_PANIC:", "fatal runtime error")
    hit = next((m for m in panic_markers if m in log), None)
    panic_ok = hit is None
    panic_detail = (
        "0 daemon panics in greenlightd.log"
        if panic_ok
        else f"daemon panic marker {hit!r} detected in greenlightd.log"
    )

settings_ok, settings_detail = verify_glp1("settings.glp", MAX_SETTINGS_BYTES)
pairings_ok, pairings_detail = verify_glp1("carplay_pairings.glp", MAX_PAIRINGS_BYTES)

check("boot_settled", boot_ok, boot_detail)
check("gpio43_ready_in_drive", gpio_ok, gpio_detail)
check("kodo_painted_drm", drm_ok, drm_detail)
check("zero_daemon_panics", panic_ok, panic_detail)
check("persisted_settings_file", settings_ok, settings_detail)
check("persisted_pairings_file", pairings_ok, pairings_detail)

report = {
    "mode": "offline-verify",
    "capture_dir": cap_dir,
    "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    "passed": len(failures) == 0,
    "gates": gates,
}
with open(out_json, "w") as f:
    json.dump(report, f, indent=2)

if failures:
    print(f"V1_SHIP_GATE_OFFLINE_FAIL ({len(failures)} failures) -> {out_json}", file=sys.stderr)
    sys.exit(1)
print(f"V1_SHIP_GATE_OFFLINE_PASS -> {out_json}")
PYEOF
  exit 0
fi

echo "Unsupported --mode '$MODE' (expected sim | bench | offline-verify)" >&2
exit 2
