#!/usr/bin/env bash
# Greenlight OS — Dedicated Offline Verification Suite for drive-diag.sh (Drive #9 Track D)
#
# Verifies:
#   1. Syntax & static mount/unmount/lock/session/octal hygiene
#   2. Single boot-NNN persisted across multiple flushes (startup + periodic + Reverse + shutdown)
#      via SESSION_FILE strictly outside STAGE_DIR (/run/greenlight/diag-boot-id)
#   3. Mid-boot restart reuse of diag-boot-id & clean increment on simulated reboot
#   4. Octal-safe rotation & pruning past boot-008/009/010 -> boot-011/012/013
#      (prevents BusyBox 1.35.0 awk "010"+0 == 8 freeze at boot-010!)
#   5. Fail-closed SESSION_FILE symlink & path-traversal rejection
#   6. Shared /run/greenlight/usb-fat32.lock mutual exclusion against concurrent writers
#   7. Active CarPlay/ALSA audio cadence stretching, Reverse-active periodic deferral &
#      single-tick event coalescing (prevents sda1 mount storms during active driving)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
INIT_DIR="${REPO_DIR}/board/mazda-gen1/init"
DIAG_SH="${INIT_DIR}/drive-diag.sh"

TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/greenlight-drive-diag-test.XXXXXX")"
BG_PIDS=""

cleanup_all() {
    local p
    for p in $BG_PIDS; do
        kill -TERM "$p" 2>/dev/null || true
    done
    sleep 0.1 2>/dev/null || true
    for p in $BG_PIDS; do
        kill -KILL "$p" 2>/dev/null || true
    done
    rm -rf "$TMP_ROOT"
}
trap cleanup_all EXIT INT TERM

stop_daemon_bounded() {
    local pid="$1"
    local i=0
    kill -TERM "$pid" 2>/dev/null || true
    while [ "$i" -lt 25 ]; do
        if ! kill -0 "$pid" 2>/dev/null; then
            wait "$pid" 2>/dev/null || true
            return 0
        fi
        sleep 0.1
        i=$((i + 1))
    done
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    return 1
}

PASS=0
FAIL=0

pass() {
    echo "  [PASS] $1"
    PASS=$((PASS + 1))
}

fail() {
    echo "  [FAIL] $1" >&2
    FAIL=$((FAIL + 1))
}

count_boot_dirs() {
    local root="$1"
    local n=0
    for d in "${root}"/boot-[0-9]*; do
        [ -d "$d" ] && n=$((n + 1))
    done
    echo "$n"
}

echo "=== Greenlight OS drive-diag.sh Dedicated Test Suite (Drive #9 Track D) ==="

# Mock lightweight binaries so tests run fast & deterministically on macOS and Linux
MOCK_BIN="${TMP_ROOT}/bin"
mkdir -p "$MOCK_BIN"
cat > "${MOCK_BIN}/usleep" << 'EOF'
#!/bin/sh
# Fast 50ms sleep for deterministic unit test timing
sleep 0.05
EOF
cat > "${MOCK_BIN}/mock-i2cdump.sh" << 'EOF'
#!/bin/sh
echo "00: 00 c8 04 0c 57 00 02 7f"
EOF
cat > "${MOCK_BIN}/mock-codec.sh" << 'EOF'
#!/bin/sh
echo "00: 00 00 00 10 04"
EOF
chmod +x "${MOCK_BIN}/usleep" "${MOCK_BIN}/mock-i2cdump.sh" "${MOCK_BIN}/mock-codec.sh"

# ---------------------------------------------------------------------------
# 1. Syntax & Static Structural Hygiene Audit
# ---------------------------------------------------------------------------
echo "[1/7] POSIX syntax & structural mount/lock/session hygiene"

if sh -n "$DIAG_SH"; then
    pass "sh -n drive-diag.sh passes cleanly"
else
    fail "sh -n drive-diag.sh failed"
fi

if grep -Fq 'SESSION_FILE="${GL_DIAG_SESSION_FILE:-${RUN_DIR}/diag-boot-id}"' "$DIAG_SH" \
    && ! grep -Fq 'SESSION_FILE="${STAGE_DIR}/' "$DIAG_SH"; then
    pass "SESSION_FILE lives in RUN_DIR (/run/greenlight/diag-boot-id), strictly outside STAGE_DIR/"
else
    fail "SESSION_FILE still lives inside STAGE_DIR/ or does not default to \${RUN_DIR}/diag-boot-id!"
fi

if ! grep -Fq 'awk '\''{ print $1 + 0 }'\''' "$DIAG_SH" \
    && grep -Fq 'strip_leading_zeros()' "$DIAG_SH"; then
    pass "Boot directory numeric parsing uses pure-POSIX strip_leading_zeros() (immune to BusyBox 1.35 awk octal 010==8)"
else
    fail "drive-diag.sh still uses octal-buggy awk '\$1 + 0' or lacks strip_leading_zeros()"
fi

if grep -Fq 'run_with_usb_fat32_lock "$USB_FAT32_LOCK"' "$DIAG_SH" \
    && grep -Fq 'mount -o remount,ro "$MNT_DIR"' "$DIAG_SH" \
    && grep -Fq 'umount "$MNT_DIR"' "$DIAG_SH" \
    && ! grep -Fq 'umount -l' "$DIAG_SH"; then
    pass "All block-device mounts serialize via usb-fat32.lock and unmount cleanly without lazy umount -l"
else
    fail "Missing usb-fat32.lock, clean remount,ro + umount, or contains forbidden umount -l"
fi

if grep -Fq 'FLUSH_TICKS=480' "$DIAG_SH" \
    && grep -Fq 'ACTIVE_FLUSH_TICKS="${GL_DIAG_ACTIVE_FLUSH_TICKS:-720}"' "$DIAG_SH"; then
    pass "Default periodic cadence relaxed to 120s idle (480 ticks) / 180s active CarPlay audio (720 ticks)"
else
    fail "Default flush cadence not updated to 480 (120s) / 720 (180s)"
fi

# ---------------------------------------------------------------------------
# 2. Single boot-NNN across multiple flushes (startup + periodic + Reverse + shutdown)
# ---------------------------------------------------------------------------
echo "[2/7] Single boot-NNN across multiple flushes in one CMU boot"

T2="${TMP_ROOT}/t2"
mkdir -p "$T2/usb" "$T2/logs" "$T2/run"
: > "$T2/usb/GREENLIGHT_DRIVE_DIAG"
printf 'boot1 daemon ok\n' > "$T2/logs/greenlightd.log"
printf '0\n' > "$T2/rev"
printf 'state: PREPARED\n' > "$T2/pcm"

PATH="${MOCK_BIN}:${PATH}" \
GL_CMUBOOT_LOCK_DIR="$T2/cmuboot.lock" \
GL_USB_FAT32_LOCK="$T2/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T2/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T2/stage" \
GL_DIAG_ADV_LOG="$T2/adv.log" \
GL_DIAG_HEAVY_CAM="$T2/hcam.txt" \
GL_DIAG_HEAVY_HW="$T2/hhw.txt" \
GL_DIAG_TELEM_LOG="$T2/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T2/rev" \
GL_DIAG_GPIO43_FILE="$T2/no-g43" \
GL_DIAG_SHM_CAM="$T2/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T2/logs" \
GL_DIAG_RUN_DIR="$T2/run" \
GL_DIAG_PCM_STATUS_FILE="$T2/pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
GL_DIAG_POLL_US=50000 \
GL_DIAG_TELEM_TICKS=1 \
GL_DIAG_FLUSH_TICKS=2 \
    sh "$DIAG_SH" --dir "$T2/usb" >/dev/null 2>&1 &
T2_PID=$!
BG_PIDS="${BG_PIDS} ${T2_PID}"

# Let startup + 3+ periodic flushes execute
sleep 0.55
# Trigger Reverse enter -> exit while running
printf '1\n' > "$T2/rev"
sleep 0.35
printf '0\n' > "$T2/rev"
sleep 0.25
stop_daemon_bounded "$T2_PID" || fail "T2 daemon did not exit cleanly on SIGTERM within 2.5s"

T2_LOGS="$T2/usb/greenlight-drive-logs"
T2_BOOT_CNT="$(count_boot_dirs "$T2_LOGS")"
T2_SESS="$(cat "$T2/run/diag-boot-id" 2>/dev/null || true)"
T2_TELEM_LINES="$(wc -l < "$T2_LOGS/boot-001/telemetry.jsonl" 2>/dev/null | tr -d ' \t\r\n' || echo 0)"

if [ "$T2_BOOT_CNT" -eq 1 ] \
    && [ -d "$T2_LOGS/boot-001" ] \
    && [ ! -d "$T2_LOGS/boot-002" ] \
    && [ "$T2_SESS" = "boot-001" ] \
    && [ "$T2_TELEM_LINES" -ge 4 ] \
    && grep -Fq '[startup]' "$T2_LOGS/boot-001/adv7180-regs.txt" \
    && grep -Fq '[reverse_enter]' "$T2_LOGS/boot-001/adv7180-regs.txt" \
    && grep -Fq '[reverse_settled]' "$T2_LOGS/boot-001/adv7180-regs.txt" \
    && grep -Fq '[reverse_exit]' "$T2_LOGS/boot-001/adv7180-regs.txt" \
    && grep -Fq '[shutdown]' "$T2_LOGS/boot-001/adv7180-regs.txt"; then
    pass "Multiple flushes (periodic + Reverse + shutdown) reused ONE boot-001 (rows=${T2_TELEM_LINES}, diag-boot-id=${T2_SESS})"
else
    fail "Expected 1 boot-001 dir across all flushes; got count=${T2_BOOT_CNT} dirs=($(ls -1 "$T2_LOGS" 2>/dev/null | tr '\n' ' ')) sess='${T2_SESS}' rows=${T2_TELEM_LINES}"
fi

# ---------------------------------------------------------------------------
# 3. Mid-boot restart reuses diag-boot-id; simulated reboot increments to boot-002
# ---------------------------------------------------------------------------
echo "[3/7] Mid-boot restart reuse & simulated reboot increment"

printf 'mid-boot restart marker\n' >> "$T2/logs/greenlightd.log"
GL_USB_FAT32_LOCK="$T2/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T2/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T2/stage" \
GL_DIAG_ADV_LOG="$T2/adv.log" \
GL_DIAG_HEAVY_CAM="$T2/hcam.txt" \
GL_DIAG_HEAVY_HW="$T2/hhw.txt" \
GL_DIAG_TELEM_LOG="$T2/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T2/rev" \
GL_DIAG_GPIO43_FILE="$T2/no-g43" \
GL_DIAG_SHM_CAM="$T2/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T2/logs" \
GL_DIAG_RUN_DIR="$T2/run" \
GL_DIAG_PCM_STATUS_FILE="$T2/pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T2/usb" --once >/dev/null 2>&1

T3_CNT_SAME="$(count_boot_dirs "$T2_LOGS")"
if [ "$T3_CNT_SAME" -eq 1 ] \
    && grep -Fq 'mid-boot restart marker' "$T2_LOGS/boot-001/logs/greenlightd.log"; then
    pass "Mid-boot restart with existing diag-boot-id reused boot-001 cleanly"
else
    fail "Mid-boot restart failed to reuse boot-001 (count=${T3_CNT_SAME})"
fi

# Simulate CMU reboot (tmpfs /run/greenlight cleared -> diag-boot-id absent)
rm -f "$T2/run/diag-boot-id" "$T2/telem.jsonl" "$T2/adv.log"
GL_USB_FAT32_LOCK="$T2/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T2/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T2/stage" \
GL_DIAG_ADV_LOG="$T2/adv.log" \
GL_DIAG_HEAVY_CAM="$T2/hcam.txt" \
GL_DIAG_HEAVY_HW="$T2/hhw.txt" \
GL_DIAG_TELEM_LOG="$T2/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T2/rev" \
GL_DIAG_GPIO43_FILE="$T2/no-g43" \
GL_DIAG_SHM_CAM="$T2/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T2/logs" \
GL_DIAG_RUN_DIR="$T2/run" \
GL_DIAG_PCM_STATUS_FILE="$T2/pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T2/usb" --once >/dev/null 2>&1

T3_NEW_SESS="$(cat "$T2/run/diag-boot-id" 2>/dev/null || true)"
if [ "$(count_boot_dirs "$T2_LOGS")" -eq 2 ] \
    && [ -d "$T2_LOGS/boot-002" ] \
    && [ "$T3_NEW_SESS" = "boot-002" ]; then
    pass "Fresh reboot (cleared diag-boot-id) allocated boot-002 and persisted diag-boot-id=boot-002"
else
    fail "Fresh reboot did not allocate boot-002 (sess='${T3_NEW_SESS}', dirs=$(ls -1 "$T2_LOGS" | tr '\n' ' '))"
fi

# ---------------------------------------------------------------------------
# 4. Octal-safe rotation & pruning past boot-008/009/010 -> boot-011/012/013
# ---------------------------------------------------------------------------
echo "[4/7] Octal-safe boot-008/009/010 -> boot-011/012/013 rotation & pruning"

T4="${TMP_ROOT}/t4"
mkdir -p "$T4/usb/greenlight-drive-logs" "$T4/logs" "$T4/run"
: > "$T4/usb/GREENLIGHT_DRIVE_DIAG"
for i in 001 002 003 004 005 006 007 008 009 010; do
    mkdir -p "$T4/usb/greenlight-drive-logs/boot-${i}/logs"
done

for step in 1 2 3; do
    rm -f "$T4/run/diag-boot-id" "$T4/telem.jsonl" "$T4/adv.log"
    GL_USB_FAT32_LOCK="$T4/usb-fat32.lock" \
    GL_DIAG_SESSION_FILE="$T4/run/diag-boot-id" \
    GL_DIAG_STAGE_DIR="$T4/stage" \
    GL_DIAG_ADV_LOG="$T4/adv.log" \
    GL_DIAG_HEAVY_CAM="$T4/hcam.txt" \
    GL_DIAG_HEAVY_HW="$T4/hhw.txt" \
    GL_DIAG_TELEM_LOG="$T4/telem.jsonl" \
    GL_DIAG_REVERSE_FILE="$T4/no-rev" \
    GL_DIAG_GPIO43_FILE="$T4/no-g43" \
    GL_DIAG_SHM_CAM="$T4/no-shm" \
    GL_DIAG_LOG_SRC_DIR="$T4/logs" \
    GL_DIAG_RUN_DIR="$T4/run" \
    GL_DIAG_PCM_STATUS_FILE="$T4/no-pcm" \
    GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
    GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    GL_DIAG_MAX_BOOTS=10 \
        sh "$DIAG_SH" --dir "$T4/usb" --once >/dev/null 2>&1
done

T4_LOGS="$T4/usb/greenlight-drive-logs"
T4_CNT="$(count_boot_dirs "$T4_LOGS")"
if [ "$T4_CNT" -eq 10 ] \
    && [ ! -d "$T4_LOGS/boot-001" ] \
    && [ ! -d "$T4_LOGS/boot-002" ] \
    && [ ! -d "$T4_LOGS/boot-003" ] \
    && [ -d "$T4_LOGS/boot-004" ] \
    && [ -d "$T4_LOGS/boot-009" ] \
    && [ -d "$T4_LOGS/boot-010" ] \
    && [ -d "$T4_LOGS/boot-011" ] \
    && [ -d "$T4_LOGS/boot-012" ] \
    && [ -d "$T4_LOGS/boot-013" ] \
    && [ "$(cat "$T4/run/diag-boot-id" 2>/dev/null || true)" = "boot-013" ]; then
    pass "Rotated cleanly past boot-010 -> boot-011/012/013 and pruned exact oldest boot-001..003"
else
    fail "Octal-safe rotation past boot-010 failed: count=${T4_CNT} dirs=($(ls -1 "$T4_LOGS" | tr '\n' ' '))"
fi

# ---------------------------------------------------------------------------
# 5. Fail-closed SESSION_FILE symlink & path-traversal rejection
# ---------------------------------------------------------------------------
echo "[5/7] Fail-closed SESSION_FILE symlink & path-traversal rejection"

T5="${TMP_ROOT}/t5"
mkdir -p "$T5/usb" "$T5/logs" "$T5/run"
: > "$T5/usb/GREENLIGHT_DRIVE_DIAG"
printf 'UNTOUCHED_DECOY\n' > "$T5/decoy-target"
ln -s "$T5/decoy-target" "$T5/run/sym-boot-id"

GL_USB_FAT32_LOCK="$T5/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T5/run/sym-boot-id" \
GL_DIAG_STAGE_DIR="$T5/stage" \
GL_DIAG_ADV_LOG="$T5/adv.log" \
GL_DIAG_HEAVY_CAM="$T5/hcam.txt" \
GL_DIAG_HEAVY_HW="$T5/hhw.txt" \
GL_DIAG_TELEM_LOG="$T5/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T5/no-rev" \
GL_DIAG_GPIO43_FILE="$T5/no-g43" \
GL_DIAG_SHM_CAM="$T5/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T5/logs" \
GL_DIAG_RUN_DIR="$T5/run" \
GL_DIAG_PCM_STATUS_FILE="$T5/no-pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T5/usb" --once >/dev/null 2>&1

if [ "$(cat "$T5/decoy-target")" = "UNTOUCHED_DECOY" ] \
    && [ -L "$T5/run/sym-boot-id" ] \
    && [ -d "$T5/usb/greenlight-drive-logs/boot-001" ]; then
    pass "Symlinked SESSION_FILE was rejected fail-closed without clobbering decoy target"
else
    fail "Symlinked SESSION_FILE was followed or clobbered decoy target!"
fi

printf '../escape\n' > "$T5/run/bad-boot-id"
GL_USB_FAT32_LOCK="$T5/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T5/run/bad-boot-id" \
GL_DIAG_STAGE_DIR="$T5/stage" \
GL_DIAG_ADV_LOG="$T5/adv2.log" \
GL_DIAG_HEAVY_CAM="$T5/hcam2.txt" \
GL_DIAG_HEAVY_HW="$T5/hhw2.txt" \
GL_DIAG_TELEM_LOG="$T5/telem2.jsonl" \
GL_DIAG_REVERSE_FILE="$T5/no-rev" \
GL_DIAG_GPIO43_FILE="$T5/no-g43" \
GL_DIAG_SHM_CAM="$T5/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T5/logs" \
GL_DIAG_RUN_DIR="$T5/run" \
GL_DIAG_PCM_STATUS_FILE="$T5/no-pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T5/usb" --once >/dev/null 2>&1

if [ ! -e "$T5/usb/escape" ] \
    && [ -d "$T5/usb/greenlight-drive-logs/boot-002" ] \
    && [ "$(cat "$T5/run/bad-boot-id" 2>/dev/null || true)" = "boot-002" ]; then
    pass "Path-traversal SESSION_FILE ('../escape') rejected and replaced cleanly with boot-002"
else
    fail "Path-traversal SESSION_FILE was not rejected cleanly!"
fi

# ---------------------------------------------------------------------------
# 6. Shared /run/greenlight/usb-fat32.lock mutual exclusion
# ---------------------------------------------------------------------------
echo "[6/7] Shared usb-fat32.lock serialization against concurrent writer"

T6="${TMP_ROOT}/t6"
mkdir -p "$T6/usb" "$T6/logs" "$T6/run"
: > "$T6/usb/GREENLIGHT_DRIVE_DIAG"

sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_with_usb_fat32_lock '$T6/usb-fat32.lock' 3 sleep 1.2" &
T6_HOLDER=$!
BG_PIDS="${BG_PIDS} ${T6_HOLDER}"
sleep 0.15

T6_WARN_OUT="$(GL_USB_FAT32_LOCK="$T6/usb-fat32.lock" \
GL_DIAG_LOCK_TIMEOUT_S=0 \
GL_DIAG_SESSION_FILE="$T6/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T6/stage" \
GL_DIAG_ADV_LOG="$T6/adv.log" \
GL_DIAG_HEAVY_CAM="$T6/hcam.txt" \
GL_DIAG_HEAVY_HW="$T6/hhw.txt" \
GL_DIAG_TELEM_LOG="$T6/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T6/no-rev" \
GL_DIAG_GPIO43_FILE="$T6/no-g43" \
GL_DIAG_SHM_CAM="$T6/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T6/logs" \
GL_DIAG_RUN_DIR="$T6/run" \
GL_DIAG_PCM_STATUS_FILE="$T6/no-pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T6/usb" --once 2>&1 || true)"

T6_CONTEND_DIRS="$(count_boot_dirs "$T6/usb/greenlight-drive-logs" 2>/dev/null || echo 0)"
wait "$T6_HOLDER" || true

# Now run after lock release -> must succeed cleanly!
GL_USB_FAT32_LOCK="$T6/usb-fat32.lock" \
GL_DIAG_LOCK_TIMEOUT_S=2 \
GL_DIAG_SESSION_FILE="$T6/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T6/stage" \
GL_DIAG_ADV_LOG="$T6/adv.log" \
GL_DIAG_HEAVY_CAM="$T6/hcam.txt" \
GL_DIAG_HEAVY_HW="$T6/hhw.txt" \
GL_DIAG_TELEM_LOG="$T6/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T6/no-rev" \
GL_DIAG_GPIO43_FILE="$T6/no-g43" \
GL_DIAG_SHM_CAM="$T6/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T6/logs" \
GL_DIAG_RUN_DIR="$T6/run" \
GL_DIAG_PCM_STATUS_FILE="$T6/no-pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
    sh "$DIAG_SH" --dir "$T6/usb" --once >/dev/null 2>&1

if [ "$T6_CONTEND_DIRS" -eq 0 ] \
    && printf '%s' "$T6_WARN_OUT" | grep -Fq 'DRIVE_DIAG_WARN:' \
    && [ -d "$T6/usb/greenlight-drive-logs/boot-001" ]; then
    pass "Shared usb-fat32.lock blocked contending flush cleanly and succeeded after release"
else
    fail "Shared usb-fat32.lock contention check failed (contend_dirs=${T6_CONTEND_DIRS}, warn='${T6_WARN_OUT}')"
fi

# ---------------------------------------------------------------------------
# 7. Active CarPlay audio cadence stretch & Reverse-active periodic deferral
# ---------------------------------------------------------------------------
echo "[7/7] Active audio cadence stretch & Reverse-active periodic flush deferral"

T7="${TMP_ROOT}/t7"
mkdir -p "$T7/usb" "$T7/logs" "$T7/run"
: > "$T7/usb/GREENLIGHT_DRIVE_DIAG"
printf 'state: RUNNING\n' > "$T7/pcm"
printf '0\n' > "$T7/rev"

# Start with PCM RUNNING, idle FLUSH_TICKS=2, ACTIVE_FLUSH_TICKS=100 (stretched while audio runs!).
# Startup flushes once; first_audio_active flushes once on tick 1; then periodic flush MUST NOT fire
# during the next ~0.55s (~10 ticks) even though idle FLUSH_TICKS=2!
PATH="${MOCK_BIN}:${PATH}" \
GL_CMUBOOT_LOCK_DIR="$T7/cmuboot.lock" \
GL_USB_FAT32_LOCK="$T7/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T7/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T7/stage" \
GL_DIAG_ADV_LOG="$T7/adv.log" \
GL_DIAG_HEAVY_CAM="$T7/hcam.txt" \
GL_DIAG_HEAVY_HW="$T7/hhw.txt" \
GL_DIAG_TELEM_LOG="$T7/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T7/rev" \
GL_DIAG_GPIO43_FILE="$T7/no-g43" \
GL_DIAG_SHM_CAM="$T7/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T7/logs" \
GL_DIAG_RUN_DIR="$T7/run" \
GL_DIAG_PCM_STATUS_FILE="$T7/pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
GL_DIAG_POLL_US=50000 \
GL_DIAG_TELEM_TICKS=1 \
GL_DIAG_FLUSH_TICKS=2 \
GL_DIAG_ACTIVE_FLUSH_TICKS=100 \
    sh "$DIAG_SH" --dir "$T7/usb" >/dev/null 2>&1 &
T7_PID=$!
BG_PIDS="${BG_PIDS} ${T7_PID}"

# Wait deterministically for BOTH startup AND first_audio_active flush to finish before writing sentinel
for _w in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
    grep -Fq 'reason=first_audio_active' "$T7/usb/greenlight-drive-logs/boot-001/bt-wifi-alsa.txt" 2>/dev/null && break
    sleep 0.1
done
printf 'SENTINEL_AFTER_AUDIO_START\n' > "$T7/logs/greenlightd.log"
sleep 0.45
# Because ACTIVE_FLUSH_TICKS=100, periodic flush MUST NOT have copied the sentinel yet!
T7_SEEN_DURING_AUDIO=0
if grep -Fq 'SENTINEL_AFTER_AUDIO_START' "$T7/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null; then
    T7_SEEN_DURING_AUDIO=1
fi

# Now switch PCM to PREPARED (idle) -> idle FLUSH_TICKS=2 should flush promptly!
printf 'state: PREPARED\n' > "$T7/pcm"
for _w in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
    grep -Fq 'SENTINEL_AFTER_AUDIO_START' "$T7/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null && break
    sleep 0.1
done
T7_SEEN_WHEN_IDLE=0
if grep -Fq 'SENTINEL_AFTER_AUDIO_START' "$T7/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null; then
    T7_SEEN_WHEN_IDLE=1
fi
stop_daemon_bounded "$T7_PID" || fail "T7 daemon did not exit cleanly on SIGTERM within 2.5s"

if [ "$T7_SEEN_DURING_AUDIO" -eq 0 ] \
    && [ "$T7_SEEN_WHEN_IDLE" -eq 1 ] \
    && [ "$(count_boot_dirs "$T7/usb/greenlight-drive-logs")" -eq 1 ]; then
    pass "Active CarPlay/ALSA audio stretched periodic flush cadence (no mount storm) and resumed when idle"
else
    fail "Active audio cadence stretch failed (during_audio=${T7_SEEN_DURING_AUDIO}, when_idle=${T7_SEEN_WHEN_IDLE})"
fi

# 7b: Reverse-active periodic deferral (starting in Reverse=1 must NOT run periodic flushes while cur_rev=1!)
T7B="${TMP_ROOT}/t7b"
mkdir -p "$T7B/usb" "$T7B/logs" "$T7B/run"
: > "$T7B/usb/GREENLIGHT_DRIVE_DIAG"
printf '1\n' > "$T7B/rev"
printf 'state: PREPARED\n' > "$T7B/pcm"

PATH="${MOCK_BIN}:${PATH}" \
GL_CMUBOOT_LOCK_DIR="$T7B/cmuboot.lock" \
GL_USB_FAT32_LOCK="$T7B/usb-fat32.lock" \
GL_DIAG_SESSION_FILE="$T7B/run/diag-boot-id" \
GL_DIAG_STAGE_DIR="$T7B/stage" \
GL_DIAG_ADV_LOG="$T7B/adv.log" \
GL_DIAG_HEAVY_CAM="$T7B/hcam.txt" \
GL_DIAG_HEAVY_HW="$T7B/hhw.txt" \
GL_DIAG_TELEM_LOG="$T7B/telem.jsonl" \
GL_DIAG_REVERSE_FILE="$T7B/rev" \
GL_DIAG_GPIO43_FILE="$T7B/no-g43" \
GL_DIAG_SHM_CAM="$T7B/no-shm" \
GL_DIAG_LOG_SRC_DIR="$T7B/logs" \
GL_DIAG_RUN_DIR="$T7B/run" \
GL_DIAG_PCM_STATUS_FILE="$T7B/pcm" \
GL_DIAG_I2CDUMP_CMD="${MOCK_BIN}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${MOCK_BIN}/mock-codec.sh" \
GL_DIAG_POLL_US=50000 \
GL_DIAG_TELEM_TICKS=1 \
GL_DIAG_FLUSH_TICKS=2 \
    sh "$DIAG_SH" --dir "$T7B/usb" >/dev/null 2>&1 &
T7B_PID=$!
BG_PIDS="${BG_PIDS} ${T7B_PID}"

# Wait deterministically for startup flush before writing sentinel while Reverse remains active
for _w in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
    [ -f "$T7B/usb/greenlight-drive-logs/boot-001/bt-wifi-alsa.txt" ] && break
    sleep 0.1
done
printf 'SENTINEL_DURING_REVERSE\n' > "$T7B/logs/greenlightd.log"
sleep 0.40
T7B_SEEN_IN_REV=0
if grep -Fq 'SENTINEL_DURING_REVERSE' "$T7B/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null; then
    T7B_SEEN_IN_REV=1
fi
# Exit Reverse -> immediate reverse_exit flush copies sentinel cleanly!
printf '0\n' > "$T7B/rev"
for _w in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
    grep -Fq 'SENTINEL_DURING_REVERSE' "$T7B/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null && break
    sleep 0.1
done
T7B_SEEN_AFTER_REV=0
if grep -Fq 'SENTINEL_DURING_REVERSE' "$T7B/usb/greenlight-drive-logs/boot-001/logs/greenlightd.log" 2>/dev/null; then
    T7B_SEEN_AFTER_REV=1
fi
stop_daemon_bounded "$T7B_PID" || fail "T7B daemon did not exit cleanly on SIGTERM within 2.5s"

if [ "$T7B_SEEN_IN_REV" -eq 0 ] \
    && [ "$T7B_SEEN_AFTER_REV" -eq 1 ] \
    && [ "$(count_boot_dirs "$T7B/usb/greenlight-drive-logs")" -eq 1 ]; then
    pass "Periodic timer flushes deferred while Reverse active (cur_rev=1) and flushed immediately on Reverse exit"
else
    fail "Reverse-active periodic deferral failed (in_rev=${T7B_SEEN_IN_REV}, after_rev=${T7B_SEEN_AFTER_REV})"
fi

echo ""
echo "=== Summary: ${PASS} passed, ${FAIL} failed ==="
[ "$FAIL" -eq 0 ]
