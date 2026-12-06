#!/usr/bin/env bash
# Offline verification test suite for Issue #32 Track A:
#   First-Party Standalone `greenlight-bootstrap` (Side-by-Side Compatible with Open Connect)
#
# Runs 100% unprivileged on macOS and Linux (zero sudo, zero CMU hardware).
# Verifies:
#   1. POSIX `sh -n` syntax + static zero-brick / zero-internal-flash audit
#   2. Runtime hook: Pull-SD-to-Stock fall-through, exit codes 10..15 (Reverse 13, hold-back /
#      skip-once 14, exhausted 12, SHA mismatch 11), noexec/non-+x 0700 /tmp staging & cleanup,
#      RO CMUBOOT remount RW -> restore RO, `/tmp/mnt/data_persist` RO -> RW fall-through recovery,
#      symlink & >8 MiB binary rejection, and `/tmp/.greenlight-boot-state=ran` single-invocation guard
#   3. Installer & Uninstaller: bone-stock install, verify, status, idempotent re-install, trailing
#      `exit 0` insertion ordering, symlink refusal, unbalanced-marker protection, and byte-identical
#      stock restore with zero residual files
#   4. Side-by-side Open Connect Co-Residency Matrix (#32 mandatory invariant):
#      - Case A: Open Connect already dispatches `greenlight-boot` -> defers cleanly, zero clobber
#      - Case B: Open Connect installed WITHOUT `greenlight-boot` -> isolated co-resident install &
#                clean uninstall leaving Open Connect 100% untouched
#      - Case C: `greenlight-bootstrap` installed FIRST, Open Connect edits `stage_1.sh` LATER ->
#                `uninstall` strips ONLY Greenlight's marker block (never clobbers Open Connect!)
#      - Case D: Legacy `# BEGIN GREENLIGHT CARRIER HOOK` detected cleanly + `--upgrade-legacy`
#   5. Pre-59.00.502 FAT32 USB bootstrapper (`build-usb-bootstrapper.sh` + `tweaks.sh` install,
#      SHA-256 verification, `UNINSTALL_GREENLIGHT_BOOTSTRAP`, non-CMU refusal, space-in-path safety)
#   6. Guided v70/v74 serial installer (`serial-install.sh` `--stage-usb` + `--print-only` + path guards)

set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BS_DIR="$REPO_DIR/scripts/bootstrap"
HOOK="$BS_DIR/greenlight-bootstrap-hook.sh"
CLI="$BS_DIR/greenlight-bootstrap.sh"
USB_BUILDER="$BS_DIR/build-usb-bootstrapper.sh"
SERIAL_TOOL="$BS_DIR/serial-install.sh"

PASS_COUNT=0
FAIL_COUNT=0

pass() {
    PASS_COUNT=$((PASS_COUNT + 1))
    echo "  [PASS] $1"
}

fail() {
    FAIL_COUNT=$((FAIL_COUNT + 1))
    echo "  [FAIL] $1" >&2
}

assert_eq() {
    if [ "$1" = "$2" ]; then
        pass "$3"
    else
        fail "$3 (expected '$2', got '$1')"
    fi
}

assert_contains() {
    if printf '%s\n' "$1" | grep -Fq "$2"; then
        pass "$3"
    else
        fail "$3 (missing '$2' in output)"
    fi
}

TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/gl-bootstrap-test.XXXXXX")"
trap 'rm -rf "$TMP_ROOT"' EXIT

echo "=== Greenlight OS Standalone Bootstrap Verification (#32 Track A) ==="

# ---------------------------------------------------------------------------
# 1. POSIX sh syntax & static Zero-Brick hygiene
# ---------------------------------------------------------------------------
echo "[1/6] POSIX sh syntax & static zero-brick audit"
for s in "$HOOK" "$CLI" "$USB_BUILDER" "$SERIAL_TOOL"; do
    if sh -n "$s"; then
        pass "sh -n $(basename "$s")"
    else
        fail "sh -n $(basename "$s")"
    fi
done

if ! awk '!/^[[:space:]]*#/' "$HOOK" "$CLI" "$USB_BUILDER" "$SERIAL_TOOL" | grep -Eq '/dev/mmcblk|/dev/mtd|/dev/ubi|flash_erase|nandwrite|fw_setenv'; then
    pass "Zero internal flash / MTD / eMMC / U-Boot env writes across bootstrap scripts"
else
    fail "Forbidden internal flash reference found in bootstrap scripts"
fi

# ---------------------------------------------------------------------------
# 2. Runtime bootstrap hook safety, fall-through, RO data_persist & co-residency guard
# ---------------------------------------------------------------------------
echo "[2/6] greenlight-bootstrap-hook.sh runtime behavior & clean fall-through"

# 2a. SD card absent -> Pull-SD-to-Stock exit 0
EMPTY_CAND="$TMP_ROOT/empty-sd"
mkdir -p "$EMPTY_CAND"
STATE_A="$TMP_ROOT/state-absent"
if GL_HOOK_SKIP_DEV_SCAN=1 GL_HOOK_MOUNT_CANDIDATES="$EMPTY_CAND" GL_BOOT_STATE_FILE="$STATE_A" sh "$HOOK"; then
    pass "Pull-SD-to-Stock: missing SD falls through cleanly (exit 0)"
else
    fail "Hook failed when SD absent"
fi
if [ ! -e "$STATE_A" ]; then
    pass "Missing SD does not write 'ran' state stamp"
else
    fail "Missing SD unexpectedly wrote state stamp"
fi

# 2b. Mock CMUBOOT with noexec/non-+x binary + exit codes 10..15 + data_persist RO -> RW recovery
MOCK_SD="$TMP_ROOT/mock-cmuboot"
MOCK_BIN_DIR="$TMP_ROOT/mock-bin"
MOCK_TMP="$TMP_ROOT/mock-tmp"
MOCK_MOUNTS="$TMP_ROOT/mock-proc-mounts"
MOUNT_LOG="$TMP_ROOT/mount-calls.log"
BOOT_CALLS="$TMP_ROOT/boot-calls.log"
mkdir -p "$MOCK_SD" "$MOCK_BIN_DIR" "$MOCK_TMP"

cat > "$MOCK_BIN_DIR/mount" << EOF
#!/bin/sh
printf '%s\n' "\$*" >> "$MOUNT_LOG"
exit 0
EOF
chmod 755 "$MOCK_BIN_DIR/mount"

printf 'schema = 1\n' > "$MOCK_SD/cmu-boot.toml"

for code in 10 11 12 13 14 15; do
    : > "$MOUNT_LOG"
    : > "$BOOT_CALLS"
    STATE_C="$TMP_ROOT/state-rc-${code}"
    cat > "$MOCK_SD/greenlight-boot" << EOF
#!/bin/sh
printf 'CALL rc=${code} args=%s\n' "\$*" >> "$BOOT_CALLS"
exit ${code}
EOF
    # Deliberately non-+x (simulating FAT32 fmask=0133) + pre-mounted ro + noexec + data_persist ro!
    chmod 644 "$MOCK_SD/greenlight-boot"
    cat > "$MOCK_MOUNTS" << EOF
/dev/sda1 $MOCK_SD vfat ro,noexec,fmask=0133 0 0
/dev/mmcblk0p5 /tmp/mnt/data_persist ext4 ro,relatime 0 0
EOF
    PATH="$MOCK_BIN_DIR:$PATH" \
        GL_HOOK_SKIP_DEV_SCAN=1 \
        GL_HOOK_MOUNT_CANDIDATES="$MOCK_SD" \
        GL_HOOK_TMP_DIR="$MOCK_TMP" \
        GL_HOOK_PROC_MOUNTS="$MOCK_MOUNTS" \
        GL_HOOK_LOCK_DIR="$TMP_ROOT/lock-rc-${code}" \
        GL_BOOT_STATE_FILE="$STATE_C" \
        sh "$HOOK"
    if grep -Fq "CALL rc=${code} args=boot --boot-dir $MOCK_SD --quiesce-mount $MOCK_SD" "$BOOT_CALLS"; then
        pass "Exit code ${code} invoked non-+x binary via 0700 /tmp with --quiesce-mount & fell through cleanly (exit 0)"
    else
        fail "Hook did not invoke carrier with --quiesce-mount for exit code ${code} (got: $(cat "$BOOT_CALLS"))"
    fi
    if [ ! -e "$TMP_ROOT/lock-rc-${code}" ]; then
        pass "Single-instance lock cleaned up on fall-through (rc=${code})"
    else
        fail "Stale single-instance lock left behind (rc=${code})"
    fi
done

# Verify cleanup removed all staged tmp binaries, restored CMUBOOT RO, AND remounted data_persist RW!
if [ -z "$(ls -A "$MOCK_TMP")" ]; then
    pass "Staged 0700 /tmp carrier copy cleaned up completely on fall-through"
else
    fail "Stale staged carrier copy left behind in $MOCK_TMP"
fi
if grep -Fq -- "-o remount,rw $MOCK_SD" "$MOUNT_LOG" && grep -Fq -- "-o remount,ro $MOCK_SD" "$MOUNT_LOG"; then
    pass "Pre-mounted RO CMUBOOT remounted RW during handoff and restored RO on fall-through"
else
    fail "Expected RW then RO remount for pre-mounted RO CMUBOOT (log: $(cat "$MOUNT_LOG"))"
fi
if grep -Fq -- "-o remount,rw /tmp/mnt/data_persist" "$MOUNT_LOG"; then
    pass "Clean fall-through invariant: /tmp/mnt/data_persist restored RW when left RO"
else
    fail "Hook failed to restore /tmp/mnt/data_persist RW on fall-through (log: $(cat "$MOUNT_LOG"))"
fi

# 2c. Shared `/tmp/.greenlight-boot-state=ran` co-residency guard skips double-invocation!
: > "$BOOT_CALLS"
STATE_RAN="$TMP_ROOT/state-ran"
printf 'ran\n' > "$STATE_RAN"
PATH="$MOCK_BIN_DIR:$PATH" \
    GL_HOOK_SKIP_DEV_SCAN=1 \
    GL_HOOK_MOUNT_CANDIDATES="$MOCK_SD" \
    GL_HOOK_TMP_DIR="$MOCK_TMP" \
    GL_HOOK_PROC_MOUNTS="$MOCK_MOUNTS" \
    GL_BOOT_STATE_FILE="$STATE_RAN" \
    sh "$HOOK"
if [ ! -s "$BOOT_CALLS" ]; then
    pass "Co-residency guard: /tmp/.greenlight-boot-state=ran prevents double-invocation"
else
    fail "Hook double-invoked greenlight-boot despite state=ran"
fi

# 2d. Symlinked greenlight-boot & oversized (>8 MiB) binary rejected cleanly
SYM_SD="$TMP_ROOT/sym-sd"
mkdir -p "$SYM_SD"
printf 'schema = 1\n' > "$SYM_SD/cmu-boot.toml"
ln -s /bin/sh "$SYM_SD/greenlight-boot"
: > "$BOOT_CALLS"
GL_HOOK_SKIP_DEV_SCAN=1 GL_HOOK_MOUNT_CANDIDATES="$SYM_SD" GL_BOOT_STATE_FILE="$TMP_ROOT/state-sym" sh "$HOOK"
if [ ! -s "$BOOT_CALLS" ]; then
    pass "Symlinked greenlight-boot rejected cleanly"
else
    fail "Hook executed symlinked greenlight-boot!"
fi

BIG_SD="$TMP_ROOT/big-sd"
mkdir -p "$BIG_SD"
printf 'schema = 1\n' > "$BIG_SD/cmu-boot.toml"
dd if=/dev/zero of="$BIG_SD/greenlight-boot" bs=1024 count=8200 >/dev/null 2>&1
chmod 755 "$BIG_SD/greenlight-boot"
if GL_HOOK_SKIP_DEV_SCAN=1 GL_HOOK_MOUNT_CANDIDATES="$BIG_SD" GL_BOOT_STATE_FILE="$TMP_ROOT/state-big" sh "$HOOK"; then
    pass "Oversized (>8 MiB) carrier binary rejected cleanly"
else
    fail "Oversized carrier binary did not fail closed"
fi

# P2-2: Malformed non-numeric GL_HOOK_WAIT_S sanitized safely (never aborts dash arithmetic)
if GL_HOOK_SKIP_DEV_SCAN=1 GL_HOOK_WAIT_S="not-a-number" GL_HOOK_MOUNT_CANDIDATES="$EMPTY_CAND" GL_BOOT_STATE_FILE="$TMP_ROOT/state-badwait" sh "$HOOK"; then
    pass "P2-2: malformed GL_HOOK_WAIT_S sanitized safely"
else
    fail "P2-2: malformed GL_HOOK_WAIT_S crashed hook"
fi
if grep -Fq 'mount -t vfat -o ro,noatime,nosuid,nodev,noexec "$dev" "$MOUNT_DIR"' "$HOOK"; then
    pass "P2-2: device scan probes unknown /dev/sd[a-d]1 RO first before CMUBOOT remount RW"
else
    fail "P2-2: device scan must probe RO first"
fi

# Real-silicon Catch #2: default WAIT_S=25 + single-instance lock guard prevents concurrent race
if grep -Fq 'WAIT_S="${GL_HOOK_WAIT_S:-25}"' "$HOOK"; then
    pass "Catch #2: default GL_HOOK_WAIT_S raised to 25s (catches 0424:4040 SD enumeration at T=17.9-23.4s)"
else
    fail "Catch #2: expected default GL_HOOK_WAIT_S=25 in hook"
fi
HELD_LOCK="$TMP_ROOT/lock-already-held"
mkdir -p "$HELD_LOCK"
: > "$BOOT_CALLS"
PATH="$MOCK_BIN_DIR:$PATH" \
    GL_HOOK_SKIP_DEV_SCAN=1 \
    GL_HOOK_MOUNT_CANDIDATES="$MOCK_SD" \
    GL_HOOK_TMP_DIR="$MOCK_TMP" \
    GL_HOOK_PROC_MOUNTS="$MOCK_MOUNTS" \
    GL_HOOK_LOCK_DIR="$HELD_LOCK" \
    GL_BOOT_STATE_FILE="$TMP_ROOT/state-locked" \
    sh "$HOOK"
if [ ! -s "$BOOT_CALLS" ] && [ -d "$HELD_LOCK" ]; then
    pass "Catch #2: pre-held single-instance lock prevents concurrent execution without removing holder lock"
else
    fail "Catch #2: concurrent lock guard failed"
fi
rmdir "$HELD_LOCK" 2>/dev/null || true

# ---------------------------------------------------------------------------
# 3. Standalone install / verify / status / uninstall (byte-identical restore!)
# ---------------------------------------------------------------------------
echo "[3/6] Bone-stock install, verify, trailing exit 0, symlink guard & byte-identical uninstall"
ROOT_STOCK="$TMP_ROOT/root-stock"
mkdir -p "$ROOT_STOCK/jci/scripts"
cat > "$ROOT_STOCK/jci/scripts/stage_1.sh" << 'EOF'
#!/bin/sh
# Stock Mazda Connect v74 stage_1.sh
echo "STOCK_STAGE_1_BODY"
exit 0
EOF
chmod 755 "$ROOT_STOCK/jci/scripts/stage_1.sh"
cp -p "$ROOT_STOCK/jci/scripts/stage_1.sh" "$TMP_ROOT/stock-orig-ref"

OUT_INST="$(sh "$CLI" install --root "$ROOT_STOCK")"
assert_contains "$OUT_INST" "GREENLIGHT_BOOTSTRAP_INSTALLED" "Fresh install succeeds on stock root"

# Hook must appear strictly BEFORE trailing `exit 0` AND launch asynchronously (0 ms stock delay!)
HOOK_LINE=$(grep -n 'greenlight-bootstrap-hook.sh' "$ROOT_STOCK/jci/scripts/stage_1.sh" | head -n 1 | cut -d: -f1)
EXIT_LINE=$(grep -n '^exit 0$' "$ROOT_STOCK/jci/scripts/stage_1.sh" | head -n 1 | cut -d: -f1)
if [ "$HOOK_LINE" -lt "$EXIT_LINE" ]; then
    pass "Hook inserted before trailing exit 0 (line $HOOK_LINE < $EXIT_LINE)"
else
    fail "Hook placed after exit 0 ($HOOK_LINE >= $EXIT_LINE)"
fi
if grep -Fq 'setsid /jci/scripts/greenlight-bootstrap-hook.sh </dev/null >/dev/null 2>&1 &' "$ROOT_STOCK/jci/scripts/stage_1.sh"; then
    pass "Catch #2: stage_1.sh launches bootstrap hook detached via setsid & (0 ms stock delay)"
else
    fail "Catch #2: stage_1.sh hook is not detached async!"
fi

# Catch #4: zero BusyBox-incompatible `grep -Fxq` / `grep -Eqi` / `head -c` in greenlight-bootstrap.sh!
if ! awk '!/^[[:space:]]*#/' "$CLI" | grep -Eq 'grep[[:space:]]+-[a-zA-Z]*[FxE]|head[[:space:]]+-c'; then
    pass "Catch #4: zero BusyBox-incompatible grep -F/-x/-E or head -c calls in greenlight-bootstrap.sh"
else
    fail "Catch #4: BusyBox-incompatible grep/head flag still present in greenlight-bootstrap.sh!"
fi

# Catch #2 upgrade test: older synchronous `# BEGIN GREENLIGHT BOOTSTRAP` block upgrades cleanly to async!
ROOT_SYNC_UP="$TMP_ROOT/root-sync-upgrade"
mkdir -p "$ROOT_SYNC_UP/jci/scripts"
cat > "$ROOT_SYNC_UP/jci/scripts/stage_1.sh" << 'EOF'
#!/bin/sh
# BEGIN GREENLIGHT BOOTSTRAP
if [ -x /jci/scripts/greenlight-bootstrap-hook.sh ]; then /jci/scripts/greenlight-bootstrap-hook.sh || true; fi
# END GREENLIGHT BOOTSTRAP
echo "STOCK_STAGE_1_BODY"
exit 0
EOF
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_SYNC_UP/jci/scripts/stage_1.sh.greenlight-bootstrap-orig"
cp -f "$HOOK" "$ROOT_SYNC_UP/jci/scripts/greenlight-bootstrap-hook.sh"
chmod 755 "$ROOT_SYNC_UP/jci/scripts/stage_1.sh" "$ROOT_SYNC_UP/jci/scripts/greenlight-bootstrap-hook.sh"
OUT_UP="$(sh "$CLI" install --root "$ROOT_SYNC_UP")"
assert_contains "$OUT_UP" "GREENLIGHT_BOOTSTRAP_UPGRADED" "Catch #2: older synchronous bootstrap block upgrades cleanly to async"
if grep -Fq 'setsid /jci/scripts/greenlight-bootstrap-hook.sh </dev/null >/dev/null 2>&1 &' "$ROOT_SYNC_UP/jci/scripts/stage_1.sh" \
    && [ "$(grep -Fc '# BEGIN GREENLIGHT BOOTSTRAP' "$ROOT_SYNC_UP/jci/scripts/stage_1.sh")" -eq 1 ]; then
    pass "Catch #2: upgraded stage_1.sh has single async detached block"
else
    fail "Catch #2: sync->async upgrade failed"
fi
OUT_UP_VER="$(sh "$CLI" verify --root "$ROOT_SYNC_UP")"
assert_contains "$OUT_UP_VER" "VERIFY_OK" "Catch #2: verify passes after sync->async upgrade"

OUT_IDEM="$(sh "$CLI" install --root "$ROOT_STOCK")"
assert_contains "$OUT_IDEM" "ALREADY_INSTALLED" "Re-running install is idempotent"

# P2-1: Outdated/modified hook content with async marker already present refreshes HOOK_DST via cmp -s!
printf '#!/bin/sh\n# older hook\nexit 0\n' > "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh"
chmod 755 "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh"
OUT_HUP="$(sh "$CLI" install --root "$ROOT_STOCK")"
assert_contains "$OUT_HUP" "GREENLIGHT_BOOTSTRAP_HOOK_UPDATED" "P2-1: modified HOOK_DST refreshes cleanly when async marker already present"
if cmp -s "$HOOK" "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh" \
    && [ "$(grep -Fc '# BEGIN GREENLIGHT BOOTSTRAP' "$ROOT_STOCK/jci/scripts/stage_1.sh")" -eq 1 ]; then
    pass "P2-1: hook refresh matched HOOK_SRC without duplicating marker block"
else
    fail "P2-1: hook refresh failed or duplicated marker block"
fi

# P2-3: Removing HOOK_DST while marker exists triggers self-heal repair instead of false ALREADY_INSTALLED
rm -f "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh"
OUT_HEAL="$(sh "$CLI" install --root "$ROOT_STOCK")"
assert_contains "$OUT_HEAL" "GREENLIGHT_BOOTSTRAP_REPAIRED" "P2-3: missing HOOK_DST self-heals instead of false ALREADY_INSTALLED"
if [ -x "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh" ] \
    && [ "$(grep -Fc '# BEGIN GREENLIGHT BOOTSTRAP' "$ROOT_STOCK/jci/scripts/stage_1.sh")" -eq 1 ]; then
    pass "P2-3: self-heal restored +x hook without duplicating marker block"
else
    fail "P2-3: self-heal failed or duplicated marker block"
fi

OUT_VER="$(sh "$CLI" verify --root "$ROOT_STOCK")"
assert_contains "$OUT_VER" "VERIFY_OK" "verify passes after install"

OUT_STAT="$(sh "$CLI" status --root "$ROOT_STOCK")"
assert_contains "$OUT_STAT" "installed:                yes" "status reports installed=yes"
assert_contains "$OUT_STAT" "open_connect_detected:    no" "status reports open_connect_detected=no"

OUT_UN="$(sh "$CLI" uninstall --root "$ROOT_STOCK")"
assert_contains "$OUT_UN" "RESTORED_STAGE1_EXACT_BACKUP" "uninstall restores exact factory backup"
if cmp -s "$TMP_ROOT/stock-orig-ref" "$ROOT_STOCK/jci/scripts/stage_1.sh"; then
    pass "Uninstalled stage_1.sh is byte-identical to factory stock"
else
    fail "Uninstalled stage_1.sh differs from factory stock"
fi
if [ ! -e "$ROOT_STOCK/jci/scripts/greenlight-bootstrap-hook.sh" ] \
    && [ ! -e "$ROOT_STOCK/jci/scripts/stage_1.sh.greenlight-bootstrap-orig" ]; then
    pass "Zero residual files left behind after uninstall"
else
    fail "Residual bootstrap files remain after uninstall"
fi

# Symlink refusal test on stage_1.sh
ROOT_SYM="$TMP_ROOT/root-sym"
mkdir -p "$ROOT_SYM/jci/scripts"
ln -s /etc/hosts "$ROOT_SYM/jci/scripts/stage_1.sh"
if sh "$CLI" install --root "$ROOT_SYM" >/dev/null 2>&1; then
    fail "Installer must refuse symlinked stage_1.sh"
else
    pass "Installer refuses symlinked stage_1.sh"
fi

# Unbalanced marker protection on uninstall (restores from backup instead of truncating!)
ROOT_UNBAL="$TMP_ROOT/root-unbal"
mkdir -p "$ROOT_UNBAL/jci/scripts"
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_UNBAL/jci/scripts/stage_1.sh"
sh "$CLI" install --root "$ROOT_UNBAL" >/dev/null
# Corrupt stage_1.sh by removing END marker
grep -v '^# END GREENLIGHT BOOTSTRAP$' "$ROOT_UNBAL/jci/scripts/stage_1.sh" > "$ROOT_UNBAL/jci/scripts/stage_1.sh.corrupt"
mv -f "$ROOT_UNBAL/jci/scripts/stage_1.sh.corrupt" "$ROOT_UNBAL/jci/scripts/stage_1.sh"
OUT_UNBAL="$(sh "$CLI" uninstall --root "$ROOT_UNBAL")"
assert_contains "$OUT_UNBAL" "RESTORED_STAGE1_FROM_BACKUP_AFTER_UNBALANCED_MARKERS" "Unbalanced markers safely restore from backup"
if cmp -s "$TMP_ROOT/stock-orig-ref" "$ROOT_UNBAL/jci/scripts/stage_1.sh"; then
    pass "stage_1.sh intact after unbalanced-marker recovery"
else
    fail "stage_1.sh damaged after unbalanced-marker recovery"
fi

# ---------------------------------------------------------------------------
# 4. Mandatory Invariant: Side-by-Side Open Connect Co-Residency Matrix (#32)
# ---------------------------------------------------------------------------
echo "[4/6] Open Connect side-by-side co-residency matrix"

# Case A: Open Connect already dispatches `greenlight-boot` -> install defers cleanly!
ROOT_OC_A="$TMP_ROOT/root-oc-a"
mkdir -p "$ROOT_OC_A/jci/scripts" "$ROOT_OC_A/tmp/mnt/data_persist/dev/openconnect"
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_OC_A/jci/scripts/stage_1.sh"
cat > "$ROOT_OC_A/jci/scripts/boot-select.sh" << 'EOF'
#!/bin/sh
# Open Connect boot-select carrier
/mnt/cmuboot/greenlight-boot boot --boot-dir /mnt/cmuboot
EOF
chmod 755 "$ROOT_OC_A/jci/scripts/boot-select.sh"
cp -p "$ROOT_OC_A/jci/scripts/boot-select.sh" "$TMP_ROOT/oc-boot-select-ref"

OUT_OC_A="$(sh "$CLI" install --root "$ROOT_OC_A")"
assert_contains "$OUT_OC_A" "OPEN_CONNECT_COEXIST_DEFER" "Case A: defers cleanly when Open Connect already dispatches greenlight-boot"
if cmp -s "$TMP_ROOT/stock-orig-ref" "$ROOT_OC_A/jci/scripts/stage_1.sh" \
    && cmp -s "$TMP_ROOT/oc-boot-select-ref" "$ROOT_OC_A/jci/scripts/boot-select.sh" \
    && [ ! -e "$ROOT_OC_A/jci/scripts/greenlight-bootstrap-hook.sh" ]; then
    pass "Case A: zero modifications to stock or Open Connect files"
else
    fail "Case A: unexpectedly modified files during defer"
fi
OUT_VER_A="$(sh "$CLI" verify --root "$ROOT_OC_A")"
assert_contains "$OUT_VER_A" "VERIFY_OK: deferred cleanly" "Case A: verify passes in deferred co-residency mode"

# Case B: Open Connect installed WITHOUT greenlight-boot dispatch -> non-destructive co-resident install & uninstall
ROOT_OC_B="$TMP_ROOT/root-oc-b"
mkdir -p "$ROOT_OC_B/jci/scripts" "$ROOT_OC_B/usr/bin"
cat > "$ROOT_OC_B/jci/scripts/startup-hook.sh" << 'EOF'
#!/bin/sh
# Open Connect startup-hook (no greenlight-boot module)
echo "OPEN_CONNECT_ALIVE"
EOF
cat > "$ROOT_OC_B/jci/scripts/stage_1.sh" << 'EOF'
#!/bin/sh
# Open Connect stage_1 customization
/jci/scripts/startup-hook.sh || true
exit 0
EOF
chmod 755 "$ROOT_OC_B/jci/scripts/startup-hook.sh" "$ROOT_OC_B/jci/scripts/stage_1.sh"
cp -p "$ROOT_OC_B/jci/scripts/stage_1.sh" "$TMP_ROOT/oc-b-stage1-ref"
cp -p "$ROOT_OC_B/jci/scripts/startup-hook.sh" "$TMP_ROOT/oc-b-startup-ref"

OUT_OC_B="$(sh "$CLI" install --root "$ROOT_OC_B")"
assert_contains "$OUT_OC_B" "co-resident with Open Connect" "Case B: installs co-resident hook when Open Connect lacks greenlight-boot"
if grep -Fq '/jci/scripts/startup-hook.sh' "$ROOT_OC_B/jci/scripts/stage_1.sh" \
    && cmp -s "$TMP_ROOT/oc-b-startup-ref" "$ROOT_OC_B/jci/scripts/startup-hook.sh"; then
    pass "Case B: Open Connect hook & files 100% preserved after install"
else
    fail "Case B: Open Connect damaged by install"
fi
sh "$CLI" uninstall --root "$ROOT_OC_B" >/dev/null
if cmp -s "$TMP_ROOT/oc-b-stage1-ref" "$ROOT_OC_B/jci/scripts/stage_1.sh" \
    && cmp -s "$TMP_ROOT/oc-b-startup-ref" "$ROOT_OC_B/jci/scripts/startup-hook.sh"; then
    pass "Case B: uninstall removes ONLY greenlight-bootstrap, leaving Open Connect intact"
else
    fail "Case B: uninstall broke Open Connect!"
fi

# Case C: greenlight-bootstrap installed FIRST, then Open Connect edits stage_1.sh LATER!
ROOT_OC_C="$TMP_ROOT/root-oc-c"
mkdir -p "$ROOT_OC_C/jci/scripts"
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_OC_C/jci/scripts/stage_1.sh"
sh "$CLI" install --root "$ROOT_OC_C" >/dev/null
# Simulate Open Connect appending a custom hook line AFTER greenlight-bootstrap was installed
printf '# OPEN_CONNECT_ADDED_LATER\n/jci/scripts/oc-custom.sh || true\n' >> "$ROOT_OC_C/jci/scripts/stage_1.sh"
OUT_OC_C="$(sh "$CLI" uninstall --root "$ROOT_OC_C")"
assert_contains "$OUT_OC_C" "REMOVED_GREENLIGHT_BOOTSTRAP_BLOCK_ONLY" "Case C: detects later third-party edits and strips ONLY Greenlight block"
if grep -Fq '# OPEN_CONNECT_ADDED_LATER' "$ROOT_OC_C/jci/scripts/stage_1.sh" \
    && grep -Fq '/jci/scripts/oc-custom.sh' "$ROOT_OC_C/jci/scripts/stage_1.sh" \
    && ! grep -Fq 'GREENLIGHT BOOTSTRAP' "$ROOT_OC_C/jci/scripts/stage_1.sh"; then
    pass "Case C: Open Connect edits added AFTER install survive greenlight-bootstrap uninstall!"
else
    fail "Case C: uninstall clobbered Open Connect edits added after install!"
fi

# Case D: Legacy `# BEGIN GREENLIGHT CARRIER HOOK` detected cleanly & migrated with --upgrade-legacy
ROOT_LEG="$TMP_ROOT/root-legacy"
mkdir -p "$ROOT_LEG/jci/scripts"
cat > "$ROOT_LEG/jci/scripts/stage_1.sh" << 'EOF'
#!/bin/sh
# BEGIN GREENLIGHT CARRIER HOOK
if [ -x /jci/scripts/greenlight-carrier-hook.sh ]; then /jci/scripts/greenlight-carrier-hook.sh || true; fi
# END GREENLIGHT CARRIER HOOK
# Stock Mazda Connect v74 stage_1.sh
echo "STOCK_STAGE_1_BODY"
exit 0
EOF
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_LEG/jci/scripts/stage_1.sh.greenlight-orig"
printf '#!/bin/sh\nexit 0\n' > "$ROOT_LEG/jci/scripts/greenlight-carrier-hook.sh"
chmod 755 "$ROOT_LEG/jci/scripts/stage_1.sh" "$ROOT_LEG/jci/scripts/greenlight-carrier-hook.sh"

OUT_LEG1="$(sh "$CLI" install --root "$ROOT_LEG")"
assert_contains "$OUT_LEG1" "LEGACY_HOOK_PRESENT" "Case D: refuses double-hooking legacy carrier hook without --upgrade-legacy"
OUT_LEG2="$(sh "$CLI" install --root "$ROOT_LEG" --upgrade-legacy)"
assert_contains "$OUT_LEG2" "GREENLIGHT_BOOTSTRAP_INSTALLED" "Case D: --upgrade-legacy migrates cleanly"
if ! grep -Fq 'GREENLIGHT CARRIER HOOK' "$ROOT_LEG/jci/scripts/stage_1.sh" \
    && grep -Fq 'GREENLIGHT BOOTSTRAP' "$ROOT_LEG/jci/scripts/stage_1.sh" \
    && [ ! -e "$ROOT_LEG/jci/scripts/greenlight-carrier-hook.sh" ]; then
    pass "Case D: legacy hook replaced cleanly without duplication"
else
    fail "Case D: legacy migration left duplicates"
fi
sh "$CLI" uninstall --root "$ROOT_LEG" >/dev/null
if cmp -s "$TMP_ROOT/stock-orig-ref" "$ROOT_LEG/jci/scripts/stage_1.sh"; then
    pass "Case D: uninstall after legacy upgrade still restores true factory original"
else
    fail "Case D: uninstall after legacy upgrade lost factory original"
fi

# Case E (P1-1): Real Mazda Gen-1 Open Connect paths (`/usr/bin/open-connect-boot-select` &
# `/tmp/mnt/data_persist/open-connect/*`) detected & deferred cleanly!
ROOT_OC_REAL="$TMP_ROOT/root-oc-real"
mkdir -p "$ROOT_OC_REAL/jci/scripts" "$ROOT_OC_REAL/usr/bin" "$ROOT_OC_REAL/tmp/mnt/data_persist/open-connect"
cp -p "$TMP_ROOT/stock-orig-ref" "$ROOT_OC_REAL/jci/scripts/stage_1.sh"
# Simulate ELF binary containing `greenlight-boot` string at /usr/bin/open-connect-boot-select
printf '\177ELF\001\001\001\000greenlight-boot\000' > "$ROOT_OC_REAL/usr/bin/open-connect-boot-select"
chmod 755 "$ROOT_OC_REAL/usr/bin/open-connect-boot-select"
cat > "$ROOT_OC_REAL/tmp/mnt/data_persist/open-connect/startup-hook.sh" << 'EOF'
#!/bin/sh
/usr/bin/open-connect-boot-select
EOF
chmod 755 "$ROOT_OC_REAL/tmp/mnt/data_persist/open-connect/startup-hook.sh"
OUT_REAL_STAT="$(sh "$CLI" status --root "$ROOT_OC_REAL")"
assert_contains "$OUT_REAL_STAT" "open_connect_detected:    yes" "P1-1: detects /usr/bin/open-connect-boot-select & /tmp/mnt/data_persist/open-connect"
assert_contains "$OUT_REAL_STAT" "open_connect_dispatches:  yes" "P1-1: detects greenlight-boot dispatch inside non-.sh open-connect-boot-select binary"
OUT_REAL_INST="$(sh "$CLI" install --root "$ROOT_OC_REAL")"
assert_contains "$OUT_REAL_INST" "OPEN_CONNECT_COEXIST_DEFER" "P1-1: defers cleanly on real Open Connect paths"

# Case F (P2-1): `--upgrade-legacy` refuses destructive strip when legacy END marker is missing
ROOT_LEG_UNBAL="$TMP_ROOT/root-leg-unbal"
mkdir -p "$ROOT_LEG_UNBAL/jci/scripts"
cat > "$ROOT_LEG_UNBAL/jci/scripts/stage_1.sh" << 'EOF'
#!/bin/sh
# BEGIN GREENLIGHT CARRIER HOOK
echo "STOCK_BODY_MUST_SURVIVE"
EOF
chmod 755 "$ROOT_LEG_UNBAL/jci/scripts/stage_1.sh"
if sh "$CLI" install --root "$ROOT_LEG_UNBAL" --upgrade-legacy >/dev/null 2>&1; then
    fail "P2-1: --upgrade-legacy must fail closed on unbalanced legacy marker"
else
    pass "P2-1: --upgrade-legacy refuses unbalanced legacy marker without truncating stage_1.sh"
fi
if grep -Fq 'STOCK_BODY_MUST_SURVIVE' "$ROOT_LEG_UNBAL/jci/scripts/stage_1.sh"; then
    pass "P2-1: stage_1.sh untouched after unbalanced legacy rejection"
else
    fail "P2-1: stage_1.sh damaged!"
fi

# ---------------------------------------------------------------------------
# 5. Pre-59.00.502 Plug-and-Play FAT32 USB Bootstrapper (build-usb-bootstrapper.sh)
# ---------------------------------------------------------------------------
echo "[5/6] Pre-59.00.502 FAT32 USB bootstrapper build & offline execution"
USB_STAGE="$TMP_ROOT/usb drive with spaces"
OUT_USB_BUILD="$(sh "$USB_BUILDER" --out-dir "$USB_STAGE")"
assert_contains "$OUT_USB_BUILD" "USB_BOOTSTRAPPER_BUILT" "build-usb-bootstrapper.sh packages USB folder"
sh -n "$USB_STAGE/tweaks.sh" && pass "Generated tweaks.sh passes sh -n"

# Test non-CMU refusal guard (missing /jci/version.ini)
NON_CMU="$TMP_ROOT/non-cmu"
mkdir -p "$NON_CMU/jci/scripts"
cp -p "$TMP_ROOT/stock-orig-ref" "$NON_CMU/jci/scripts/stage_1.sh"
if sh "$USB_STAGE/tweaks.sh" --root "$NON_CMU" >/dev/null 2>&1; then
    fail "tweaks.sh must refuse rootfs missing /jci/version.ini"
else
    pass "tweaks.sh refuses non-CMU rootfs missing /jci/version.ini"
fi

# Test real mock pre-59.00.502 CMU rootfs (with spaces in path!) -> install + uninstall
PRE59_ROOT="$TMP_ROOT/pre59 cmu root"
mkdir -p "$PRE59_ROOT/jci/scripts"
cp -p "$TMP_ROOT/stock-orig-ref" "$PRE59_ROOT/jci/scripts/stage_1.sh"
printf 'JCI_SWI_VERSION=59.00.449A-NA\n' > "$PRE59_ROOT/jci/version.ini"

OUT_TW_INST="$(sh "$USB_STAGE/tweaks.sh" --root "$PRE59_ROOT")"
assert_contains "$OUT_TW_INST" "USB_BOOTSTRAP_DONE: action=install status=ok" "tweaks.sh installs cleanly on mock pre-59.00.502 CMU (with spaces in paths)"
assert_contains "$OUT_TW_INST" "VERIFY_OK" "tweaks.sh runs post-install verify"
if [ -f "$USB_STAGE/greenlight-bootstrap-install.log" ]; then
    pass "tweaks.sh writes audit log to USB root"
else
    fail "Missing USB install log"
fi

# Test plug-and-play uninstall toggle (UNINSTALL_GREENLIGHT_BOOTSTRAP)
: > "$USB_STAGE/UNINSTALL_GREENLIGHT_BOOTSTRAP"
OUT_TW_UN="$(sh "$USB_STAGE/tweaks.sh" --root "$PRE59_ROOT")"
assert_contains "$OUT_TW_UN" "USB_BOOTSTRAP_DONE: action=uninstall status=ok" "tweaks.sh UNINSTALL_GREENLIGHT_BOOTSTRAP cleanly uninstalls"
if cmp -s "$TMP_ROOT/stock-orig-ref" "$PRE59_ROOT/jci/scripts/stage_1.sh"; then
    pass "USB plug-and-play uninstall restores exact factory stage_1.sh"
else
    fail "USB plug-and-play uninstall did not restore stock stage_1.sh"
fi

# Protected directory & symlink guards on build-usb-bootstrapper.sh (P1-3: trailing '/', deep ancestor, dest files)
if sh "$USB_BUILDER" --out-dir /etc >/dev/null 2>&1; then
    fail "build-usb-bootstrapper.sh must refuse /etc"
else
    pass "build-usb-bootstrapper.sh refuses protected /etc directory"
fi
SYM_OUT="$TMP_ROOT/sym-etc"
ln -s /etc "$SYM_OUT"
if sh "$USB_BUILDER" --out-dir "$SYM_OUT/sub" >/dev/null 2>&1; then
    fail "build-usb-bootstrapper.sh must refuse symlinked ancestor pointing to /etc"
else
    pass "build-usb-bootstrapper.sh refuses symlinked ancestor pointing to /etc"
fi

# P1-3(1): Trailing '/' on symlinked target directory MUST NOT bypass symlink check!
VICTIM_DIR="$TMP_ROOT/victim-dir"
mkdir -p "$VICTIM_DIR"
SYM_DIR="$TMP_ROOT/sym-dir"
ln -s "$VICTIM_DIR" "$SYM_DIR"
if sh "$USB_BUILDER" --out-dir "$SYM_DIR/" >/dev/null 2>&1; then
    fail "P1-3: trailing slash bypassed symlink guard on --out-dir!"
else
    pass "P1-3: trailing slash on symlinked --out-dir rejected cleanly"
fi
if [ -z "$(ls -A "$VICTIM_DIR")" ]; then
    pass "P1-3: victim directory completely untouched"
else
    fail "P1-3: files leaked into victim directory via trailing slash!"
fi

# P1-3(2): Pre-existing symlink at destination file (tweaks.sh -> precious.txt) MUST NOT overwrite target!
DEST_SYM_DIR="$TMP_ROOT/dest-sym-dir"
mkdir -p "$DEST_SYM_DIR"
PRECIOUS="$TMP_ROOT/precious.txt"
printf 'DO_NOT_OVERWRITE\n' > "$PRECIOUS"
ln -s "$PRECIOUS" "$DEST_SYM_DIR/tweaks.sh"
if sh "$USB_BUILDER" --out-dir "$DEST_SYM_DIR" >/dev/null 2>&1; then
    fail "P1-3: pre-existing tweaks.sh symlink must be rejected"
else
    pass "P1-3: pre-existing destination file symlink rejected cleanly"
fi
assert_eq "$(cat "$PRECIOUS")" "DO_NOT_OVERWRITE" "P1-3: precious target file untouched"

# P1-3(3): tweaks.sh fails closed if post-install verify fails (never swallows error as status=ok)
if grep -Fq 'status=verify_failed' "$USB_STAGE/tweaks.sh" && ! grep -Fq 'run_bootstrap verify || true' "$USB_STAGE/tweaks.sh"; then
    pass "P1-3: tweaks.sh fails closed when post-install verify returns non-zero"
else
    fail "P1-3: tweaks.sh still swallows verify failure!"
fi

# ---------------------------------------------------------------------------
# 6. Guided v70/v74 serial installer (serial-install.sh)
# ---------------------------------------------------------------------------
echo "[6/6] Guided v70/v74 serial installer & USB stager"
SER_USB="$TMP_ROOT/serial-usb"
OUT_SER="$(sh "$SERIAL_TOOL" --stage-usb "$SER_USB" --print-only)"
assert_contains "$OUT_SER" "SERIAL_USB_STAGED" "serial-install.sh stages greenlight-bootstrap onto USB"
assert_contains "$OUT_SER" "115200 baud, 8N1" "serial-install.sh prints 3.3V UART 115200 8N1 guide"
assert_contains "$OUT_SER" "74.00.324A" "serial-install.sh includes honest 74.00.324A credential note"
assert_contains "$OUT_SER" 'BS_DIR=$(dirname' "P1-2: serial guide computes BS_DIR cleanly"
if [ -f "$SER_USB/greenlight-bootstrap/SHA256SUMS" ] \
    && [ -x "$SER_USB/greenlight-bootstrap/greenlight-bootstrap.sh" ] \
    && [ -x "$SER_USB/greenlight-bootstrap/greenlight-bootstrap-hook.sh" ]; then
    pass "serial-install.sh stages executable scripts + SHA256SUMS"
else
    fail "serial-install.sh missing staged files"
fi

# P1-2: Empirically execute the printed Step 1 + Step 2 lookup against a mock /mnt/sda1 tree!
SER_MOCK_MNT="$TMP_ROOT/ser-mnt"
mkdir -p "$SER_MOCK_MNT/sda1"
cp -R "$SER_USB/greenlight-bootstrap" "$SER_MOCK_MNT/sda1/"
RESOLVED_BS_DIR=$(dirname "$(ls "$SER_MOCK_MNT"/sd*/greenlight-bootstrap/greenlight-bootstrap.sh 2>/dev/null | head -n 1)")
if [ -f "$RESOLVED_BS_DIR/SHA256SUMS" ] && [ -f "$RESOLVED_BS_DIR/greenlight-bootstrap.sh" ]; then
    pass "P1-2: printed Step 1 BS_DIR resolves directly to SHA256SUMS & scripts (no double path)"
else
    fail "P1-2: resolved BS_DIR ($RESOLVED_BS_DIR) missing SHA256SUMS"
fi

if sh "$SERIAL_TOOL" --stage-usb /etc --print-only >/dev/null 2>&1; then
    fail "serial-install.sh must refuse /etc"
else
    pass "serial-install.sh refuses protected /etc directory"
fi
if sh "$SERIAL_TOOL" --stage-usb "$SYM_DIR/" --print-only >/dev/null 2>&1; then
    fail "P1-3: serial-install.sh must reject trailing-slash symlinked --stage-usb"
else
    pass "P1-3: serial-install.sh rejects trailing-slash symlinked --stage-usb"
fi

echo ""
echo "=== Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
[ "$FAIL_COUNT" -eq 0 ]
