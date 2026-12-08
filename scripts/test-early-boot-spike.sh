#!/usr/bin/env bash
# Greenlight OS — Issue #32 Track B Early-Boot Hook & Open Connect Co-Residency Test Suite
#
# Runs 100% unprivileged on macOS and Linux (zero root, zero loop devices, zero bench hardware).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
EARLY_DIR="${REPO_DIR}/scripts/early-boot"
BOOTSTRAP_DIR="${REPO_DIR}/scripts/bootstrap"

PASS_COUNT=0
FAIL_COUNT=0

pass() { printf '  [PASS] %s\n' "$1"; PASS_COUNT=$((PASS_COUNT + 1)); }
fail() { printf '  [FAIL] %s\n' "$1" >&2; FAIL_COUNT=$((FAIL_COUNT + 1)); }

assert_eq() {
    local actual="$1" expected="$2" label="$3"
    if [ "$actual" = "$expected" ]; then
        pass "$label"
    else
        fail "$label (expected='$expected', actual='$actual')"
    fi
}

sha256_file() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | awk '{print $1}'
    else
        shasum -a 256 "$1" | awk '{print $1}'
    fi
}

TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/gl-early-boot-test.XXXXXX")"
trap 'rm -rf "$TMP_ROOT"' EXIT

echo "=== Greenlight OS Early-Boot Spike & Open Connect Co-Residency Tests (#32 Track B) ==="

# ---------------------------------------------------------------------------
# 1. POSIX sh Syntax, Zero-Brick & Public-Repo Hygiene Audit
# ---------------------------------------------------------------------------
echo "[1/7] POSIX sh syntax, zero-brick mmcblk* exclusion & public hygiene"
for f in "${EARLY_DIR}/greenlight-early-hook.sh" \
         "${EARLY_DIR}/install-early-hook.sh" \
         "${EARLY_DIR}/uninstall-early-hook.sh" \
         "${EARLY_DIR}/bench-probe-early-boot.sh" \
         "${BOOTSTRAP_DIR}/greenlight-bootstrap-hook.sh"; do
    if sh -n "$f"; then
        pass "sh -n $(basename "$f")"
    else
        fail "sh -n $(basename "$f")"
    fi
done

if grep -Ev '^[[:space:]]*#' "${EARLY_DIR}/greenlight-early-hook.sh" | grep -Eq 'mmcblk|mtd'; then
    fail "greenlight-early-hook.sh must never reference mmcblk or mtd in executable lines"
else
    pass "greenlight-early-hook.sh strictly excludes mmcblk*/mtd*"
fi

if grep -rnE '10\.94\.|home\.arpa|/Users/' "${EARLY_DIR}" "${REPO_DIR}/docs/early-boot-and-pnp-research.md" "${REPO_DIR}/scripts/test-early-boot-spike.sh" 2>/dev/null | grep -Fv 'grep -rnE' >/dev/null; then
    fail "Track B artifacts contain private IP/hostname/home path!"
else
    pass "Track B artifacts contain zero private IP/hostname/path leaks"
fi

# ---------------------------------------------------------------------------
# 2. Mandatory Open Connect Protected-File Blocklist (Fail-Closed)
# ---------------------------------------------------------------------------
echo "[2/7] Open Connect protected-file blocklist (fail-closed)"
OC_MOCK="${TMP_ROOT}/oc-cmu"
mkdir -p "${OC_MOCK}"/{etc/init.d,etc/ssh,usr/bin,jci/sm,jci/scripts,jci/vui/plugins,tmp/mnt/data_persist/open-connect}
printf '#!/bin/sh\n# /usr/bin/autostart comment line\nmount -t proc proc /proc\n/usr/bin/autostart\n' > "${OC_MOCK}/etc/init.d/rcS"
printf '#!/bin/sh\necho OPEN_CONNECT_AUTOSTART\n' > "${OC_MOCK}/usr/bin/autostart"
printf '#!/bin/sh\nexit 0\n' > "${OC_MOCK}/usr/bin/open-connect-boot-select"
printf '<sm/>\n' > "${OC_MOCK}/jci/sm/sm.conf"
printf '<sm/>\n' > "${OC_MOCK}/jci/sm/sm_WCP.conf"
printf '#!/bin/sh\n' > "${OC_MOCK}/jci/scripts/start_wifi.sh"
printf '#!/bin/sh\n' > "${OC_MOCK}/jci/scripts/jci-fw.sh"
printf 'Port 36000\n' > "${OC_MOCK}/etc/ssh/sshd_config"
chmod 755 "${OC_MOCK}/etc/init.d/rcS" "${OC_MOCK}/usr/bin/autostart" "${OC_MOCK}/usr/bin/open-connect-boot-select"

for protected in \
    "/usr/bin/autostart" \
    "/usr/bin/autostart/" \
    "/usr/bin/./autostart" \
    "/usr/bin/autostart/." \
    "/usr/bin/open-connect-boot-select" \
    "/etc/ssh/sshd_config" \
    "/jci/sm/sm.conf" \
    "/jci/sm/./sm.conf" \
    "/jci/sm/sm_WCP.conf" \
    "/jci/scripts/start_wifi.sh" \
    "/jci/scripts/jci-fw.sh" \
    "/jci/vui/plugins/test.so" \
    "/etc/init.d/../../usr/bin/autostart"; do
    if sh "${EARLY_DIR}/install-early-hook.sh" --root "$OC_MOCK" --target "$protected" >/dev/null 2>&1; then
        fail "install-early-hook.sh MUST reject protected target '$protected'"
    else
        pass "install-early-hook.sh blocks protected target '$protected'"
    fi
    if sh "${EARLY_DIR}/uninstall-early-hook.sh" --root "$OC_MOCK" --target "$protected" >/dev/null 2>&1; then
        fail "uninstall-early-hook.sh MUST reject protected target '$protected'"
    else
        pass "uninstall-early-hook.sh blocks protected target '$protected'"
    fi
done

# ---------------------------------------------------------------------------
# 3. Side-by-Side Open Connect Co-Residency (Install, Placement, Uninstall)
# ---------------------------------------------------------------------------
echo "[3/7] Side-by-side Open Connect co-residency (zero clobbering, pre-autostart placement)"
# P1-2 regression: indented early error-branch `exit 1` BEFORE `/usr/bin/autostart` must NOT capture hook!
printf '#!/bin/sh\n# /usr/bin/autostart comment line\nmount -t proc proc /proc\nif [ ! -d /proc/1 ]; then\n    exit 1\nfi\n/usr/bin/autostart\n' > "${OC_MOCK}/etc/init.d/rcS"
chmod 755 "${OC_MOCK}/etc/init.d/rcS"
RCS_ORIG_SHA="$(sha256_file "${OC_MOCK}/etc/init.d/rcS")"
AUTOSTART_SHA="$(sha256_file "${OC_MOCK}/usr/bin/autostart")"
OC_SEL_SHA="$(sha256_file "${OC_MOCK}/usr/bin/open-connect-boot-select")"
SM_SHA="$(sha256_file "${OC_MOCK}/jci/sm/sm.conf")"

install_out="$(sh "${EARLY_DIR}/install-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS)"
if printf '%s' "$install_out" | grep -Fq "open_connect_co_resident=1"; then
    pass "install-early-hook.sh detected Open Connect co-residency read-only"
else
    fail "install-early-hook.sh did not report open_connect_co_resident=1: $install_out"
fi

# Idempotent 2nd install must not duplicate block
sh "${EARLY_DIR}/install-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS >/dev/null
hits="$(grep -c '^# BEGIN GREENLIGHT EARLY BOOT HOOK$' "${OC_MOCK}/etc/init.d/rcS")"
assert_eq "$hits" "1" "install-early-hook.sh is idempotent"

# Hook MUST be placed AFTER `fi` (NOT inside indented `if ... exit 1; fi`!) and BEFORE `/usr/bin/autostart`!
hook_ln="$(grep -n '^# BEGIN GREENLIGHT EARLY BOOT HOOK$' "${OC_MOCK}/etc/init.d/rcS" | cut -d: -f1)"
fi_ln="$(grep -n '^fi$' "${OC_MOCK}/etc/init.d/rcS" | cut -d: -f1)"
auto_ln="$(grep -n '^/usr/bin/autostart$' "${OC_MOCK}/etc/init.d/rcS" | cut -d: -f1)"
if [ "$hook_ln" -gt "$fi_ln" ] && [ "$hook_ln" -lt "$auto_ln" ]; then
    pass "P1-2: hook placed after early error-branch fi and strictly before /usr/bin/autostart (line $fi_ln < $hook_ln < $auto_ln)"
else
    fail "P1-2: hook misplaced around early exit branch (fi=$fi_ln hook=$hook_ln autostart=$auto_ln)"
fi

# P1-2 regression B: script without autostart but with indented `exit 1` + top-level `exit 0`
printf '#!/bin/sh\nif [ ! -d /proc/1 ]; then\n    exit 1\nfi\nexit 0\n' > "${OC_MOCK}/etc/init.d/rcS-noauto"
chmod 755 "${OC_MOCK}/etc/init.d/rcS-noauto"
sh "${EARLY_DIR}/install-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS-noauto >/dev/null
noa_fi="$(grep -n '^fi$' "${OC_MOCK}/etc/init.d/rcS-noauto" | cut -d: -f1)"
noa_hook="$(grep -n '^# BEGIN GREENLIGHT EARLY BOOT HOOK$' "${OC_MOCK}/etc/init.d/rcS-noauto" | cut -d: -f1)"
noa_exit="$(grep -n '^exit 0$' "${OC_MOCK}/etc/init.d/rcS-noauto" | cut -d: -f1)"
if [ "$noa_hook" -gt "$noa_fi" ] && [ "$noa_hook" -lt "$noa_exit" ]; then
    pass "P1-2: without autostart, hook placed after indented exit branch and before top-level exit 0 ($noa_fi < $noa_hook < $noa_exit)"
else
    fail "P1-2: without autostart, hook misplaced (fi=$noa_fi hook=$noa_hook exit0=$noa_exit)"
fi
sh "${EARLY_DIR}/uninstall-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS-noauto >/dev/null

# Every Open Connect file MUST remain 100% byte-identical!
assert_eq "$(sha256_file "${OC_MOCK}/usr/bin/autostart")" "$AUTOSTART_SHA" "Open Connect /usr/bin/autostart untouched after install"
assert_eq "$(sha256_file "${OC_MOCK}/usr/bin/open-connect-boot-select")" "$OC_SEL_SHA" "Open Connect boot-select untouched after install"
assert_eq "$(sha256_file "${OC_MOCK}/jci/sm/sm.conf")" "$SM_SHA" "Open Connect sm.conf untouched after install"

# Clean uninstall restores rcS byte-identically and leaves Open Connect untouched
sh "${EARLY_DIR}/uninstall-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS >/dev/null
assert_eq "$(sha256_file "${OC_MOCK}/etc/init.d/rcS")" "$RCS_ORIG_SHA" "uninstall-early-hook.sh restores byte-identical rcS"
assert_eq "$(sha256_file "${OC_MOCK}/usr/bin/autostart")" "$AUTOSTART_SHA" "Open Connect /usr/bin/autostart untouched after uninstall"
if [ ! -e "${OC_MOCK}/jci/scripts/greenlight-early-hook.sh" ] && [ ! -e "${OC_MOCK}/etc/init.d/rcS.greenlight-early-orig" ]; then
    pass "uninstall-early-hook.sh removes only Greenlight hook & backup"
else
    fail "uninstall-early-hook.sh left residual Greenlight files"
fi

# Fallback uninstall without .greenlight-early-orig preserves 0755 executable bit!
sh "${EARLY_DIR}/install-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS >/dev/null
rm -f "${OC_MOCK}/etc/init.d/rcS.greenlight-early-orig"
sh "${EARLY_DIR}/uninstall-early-hook.sh" --root "$OC_MOCK" --target /etc/init.d/rcS >/dev/null
if [ -x "${OC_MOCK}/etc/init.d/rcS" ] && ! grep -Fq 'GREENLIGHT EARLY BOOT HOOK' "${OC_MOCK}/etc/init.d/rcS"; then
    pass "uninstall-early-hook.sh awk fallback strips block and preserves 0755 executable bit"
else
    fail "uninstall-early-hook.sh awk fallback failed"
fi

# ---------------------------------------------------------------------------
# 4. Double-Invocation Guard (Early Hook -> Secondary stage_1.sh Hook)
# ---------------------------------------------------------------------------
echo "[4/7] Double-invocation guard & deferred_no_usb handoff"
CMUBOOT_MOCK="${TMP_ROOT}/cmuboot"
HOOK_TMP="${TMP_ROOT}/hook-tmp"
STATE_MOCK="${TMP_ROOT}/boot-state"
RUN_COUNT="${TMP_ROOT}/run-count"
mkdir -p "$CMUBOOT_MOCK" "$HOOK_TMP"
printf 'schema = 1\n' > "${CMUBOOT_MOCK}/cmu-boot.toml"
cat > "${CMUBOOT_MOCK}/greenlight-boot" << EOF
#!/bin/sh
c=0
[ -f "${RUN_COUNT}" ] && c=\$(cat "${RUN_COUNT}")
c=\$((c + 1))
echo "\$c" > "${RUN_COUNT}"
exit 13
EOF
# Non-executable (fmask=0133 FAT32 simulation)
chmod 644 "${CMUBOOT_MOCK}/greenlight-boot"

# Case A: Early hook finds CMUBOOT, executes greenlight-boot (exits 13 Reverse), writes `ran`.
# Secondary stage_1.sh hook MUST skip and NOT invoke greenlight-boot a second time!
GL_EARLY_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "$STATE_MOCK")" "ran" "early hook records state='ran' on fallthrough"
assert_eq "$(cat "$RUN_COUNT")" "1" "early hook staged and invoked non-+x greenlight-boot once"
if [ -z "$(ls -A "$HOOK_TMP")" ]; then
    pass "early hook cleaned up temporary 0700 staged binary"
else
    fail "early hook left temp file in $HOOK_TMP"
fi

GL_HOOK_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_HOOK_TMP_DIR="$HOOK_TMP" GL_HOOK_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    GL_HOOK_LOCK_DIR="${TMP_ROOT}/bs-hook.lock" GL_HOOK_DEFER_LOCK_DIR="${TMP_ROOT}/bs-defer.lock" \
    GL_HOOK_DEFER_LOG="${TMP_ROOT}/bs-defer.log" GL_HOOK_BOOT_LOG="${TMP_ROOT}/bs-boot.log" GL_HOOK_DEFER_MAX_S=0 \
    sh "${BOOTSTRAP_DIR}/greenlight-bootstrap-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "secondary stage_1.sh bootstrap hook skips when state='ran' (zero double-invoke)"

# Case B: Early hook finds NO USB block devices -> records `deferred_no_usb` -> secondary stage_1.sh hook RUNS!
rm -f "$STATE_MOCK" "$RUN_COUNT"
GL_EARLY_MOUNT_CANDIDATES="${TMP_ROOT}/absent" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "$STATE_MOCK")" "deferred_no_usb" "early hook records state='deferred_no_usb' when USB not yet enumerated"
if [ ! -e "$RUN_COUNT" ]; then
    pass "early hook exits cleanly without invoking greenlight-boot when SD/USB absent"
else
    fail "early hook unexpectedly ran greenlight-boot"
fi

GL_HOOK_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_HOOK_TMP_DIR="$HOOK_TMP" GL_HOOK_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    GL_HOOK_LOCK_DIR="${TMP_ROOT}/bs-hook.lock" GL_HOOK_DEFER_LOCK_DIR="${TMP_ROOT}/bs-defer.lock" \
    GL_HOOK_DEFER_LOG="${TMP_ROOT}/bs-defer.log" GL_HOOK_BOOT_LOG="${TMP_ROOT}/bs-boot.log" GL_HOOK_DEFER_MAX_S=0 \
    sh "${BOOTSTRAP_DIR}/greenlight-bootstrap-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "secondary stage_1.sh bootstrap hook runs after deferred_no_usb handoff"
assert_eq "$(cat "$STATE_MOCK")" "ran" "secondary hook transitions state to 'ran'"

# Case C (P1-3 regression): Early staging failure (read-only TMP_EXEC_DIR) emits `deferred_env`,
# NEVER `ran`, so secondary stage_1.sh bootstrap hook still executes greenlight-boot!
rm -f "$STATE_MOCK" "$RUN_COUNT"
RO_TMP="${TMP_ROOT}/ro-tmp"
mkdir -p "$RO_TMP"
chmod 555 "$RO_TMP"
GL_EARLY_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_EARLY_TMP_DIR="$RO_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
chmod 755 "$RO_TMP"
assert_eq "$(cat "$STATE_MOCK")" "deferred_env" "P1-3: early staging failure emits state='deferred_env' (not 'ran')"
if [ ! -e "$RUN_COUNT" ]; then
    pass "P1-3: failed early staging did not invoke greenlight-boot"
else
    fail "P1-3: unexpectedly invoked greenlight-boot on RO tmp"
fi
GL_HOOK_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_HOOK_TMP_DIR="$HOOK_TMP" GL_HOOK_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    GL_HOOK_LOCK_DIR="${TMP_ROOT}/bs-hook.lock" GL_HOOK_DEFER_LOCK_DIR="${TMP_ROOT}/bs-defer.lock" \
    GL_HOOK_DEFER_LOG="${TMP_ROOT}/bs-defer.log" GL_HOOK_BOOT_LOG="${TMP_ROOT}/bs-boot.log" GL_HOOK_DEFER_MAX_S=0 \
    sh "${BOOTSTRAP_DIR}/greenlight-bootstrap-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "P1-3: secondary stage_1.sh hook still executes after early deferred_env"

# ---------------------------------------------------------------------------
# 5. Symlink Rejection & Oversized (>8 MiB) Binary Fail-Closed Guard (P2-1)
# ---------------------------------------------------------------------------
echo "[5/7] Symlink rejection & oversized (>8 MiB) binary fail-closed guard"
rm -f "$STATE_MOCK" "$RUN_COUNT"
SYM_BOOT="${TMP_ROOT}/sym-cmuboot"
mkdir -p "$SYM_BOOT"
printf 'schema = 1\n' > "${SYM_BOOT}/cmu-boot.toml"
ln -s "${CMUBOOT_MOCK}/greenlight-boot" "${SYM_BOOT}/greenlight-boot"
GL_EARLY_MOUNT_CANDIDATES="$SYM_BOOT" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
if [ ! -e "$RUN_COUNT" ]; then
    pass "early hook rejects symlinked greenlight-boot binary"
else
    fail "early hook followed symlinked greenlight-boot binary"
fi

# P2-1: Oversized >8 MiB sparse binary must be rejected with state='invalid_bin'
rm -f "$STATE_MOCK" "$RUN_COUNT"
BIG_BOOT="${TMP_ROOT}/big-cmuboot"
mkdir -p "$BIG_BOOT"
printf 'schema = 1\n' > "${BIG_BOOT}/cmu-boot.toml"
python3 -c "
with open('${BIG_BOOT}/greenlight-boot', 'wb') as f:
    f.write(b'#!/bin/sh\necho ran > ${RUN_COUNT}\n')
    f.truncate(8388609)
"
chmod 755 "${BIG_BOOT}/greenlight-boot"
GL_EARLY_MOUNT_CANDIDATES="$BIG_BOOT" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "$STATE_MOCK")" "invalid_bin" "P2-1: oversized (>8 MiB) binary rejected with state='invalid_bin'"
if [ ! -e "$RUN_COUNT" ]; then
    pass "P2-1: oversized (>8 MiB) binary never executed"
else
    fail "P2-1: oversized (>8 MiB) binary was executed"
fi

# ---------------------------------------------------------------------------
# 6. Zero-Write Bench Probe v2 Sanity, ELF Filter & VBUS/Init Discovery Tests
# ---------------------------------------------------------------------------
echo "[6/7] Zero-write bench-probe-early-boot.sh v2 smoke, ELF-skip & VBUS/init tests"
probe_out="$(sh "${EARLY_DIR}/bench-probe-early-boot.sh")"
if printf '%s' "$probe_out" | grep -Fq "=== PROBE COMPLETE ==="; then
    pass "bench-probe-early-boot.sh completes cleanly read-only"
else
    fail "bench-probe-early-boot.sh did not complete cleanly"
fi

# Hermetic Probe #2 mock rootfs test: verifies NUL-safe /proc/1/cmdline, ELF skip, USB sysfs/GPIO/regulator
PROBE_ROOT="${TMP_ROOT}/probe-root"
mkdir -p \
    "${PROBE_ROOT}/proc/1" \
    "${PROBE_ROOT}/usr/bin" \
    "${PROBE_ROOT}/jci/scripts" \
    "${PROBE_ROOT}/jci/sm" \
    "${PROBE_ROOT}/sys/bus/usb/devices/2-1/power" \
    "${PROBE_ROOT}/sys/class/gpio/USB_VBUS" \
    "${PROBE_ROOT}/sys/class/gpio/Reverse" \
    "${PROBE_ROOT}/sys/class/regulator/regulator.1"

printf '/sbin/init\000--stock-boot\000' > "${PROBE_ROOT}/proc/1/cmdline"
printf 'init\n' > "${PROBE_ROOT}/proc/1/comm"
printf '40.12 9.50\n' > "${PROBE_ROOT}/proc/uptime"
printf 'usbcore.authorized_default=0\n' > "${PROBE_ROOT}/proc/cmdline"
printf '\177ELF\001\001\001\000BINARY_SECRET_PAYLOAD_SHOULD_NOT_DUMP' > "${PROBE_ROOT}/usr/bin/lsusb"
printf '#!/bin/sh\ninsmod /lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko\n' > "${PROBE_ROOT}/jci/scripts/usb_drivers.sh"
printf 'service jciUSBMGR depends=usb_drivers\n' > "${PROBE_ROOT}/jci/sm/sm.conf"
printf '0424\n' > "${PROBE_ROOT}/sys/bus/usb/devices/2-1/idVendor"
printf '2640\n' > "${PROBE_ROOT}/sys/bus/usb/devices/2-1/idProduct"
printf '1\n' > "${PROBE_ROOT}/sys/bus/usb/devices/2-1/authorized"
printf '0\n' > "${PROBE_ROOT}/sys/bus/usb/devices/2-1/authorized_default"
printf 'on\n' > "${PROBE_ROOT}/sys/bus/usb/devices/2-1/power/control"
printf 'out\n' > "${PROBE_ROOT}/sys/class/gpio/USB_VBUS/direction"
printf '1\n' > "${PROBE_ROOT}/sys/class/gpio/USB_VBUS/value"
printf '0\n' > "${PROBE_ROOT}/sys/class/gpio/USB_VBUS/active_low"
printf '1\n' > "${PROBE_ROOT}/sys/class/gpio/Reverse/value"
printf '1\n' > "${PROBE_ROOT}/sys/class/gpio/Reverse/active_low"
printf 'usb_h1_vbus\n' > "${PROBE_ROOT}/sys/class/regulator/regulator.1/name"
printf 'enabled\n' > "${PROBE_ROOT}/sys/class/regulator/regulator.1/state"
printf '5000000\n' > "${PROBE_ROOT}/sys/class/regulator/regulator.1/microvolts"

PROBE_FILE="${TMP_ROOT}/probe2.out"
GL_PROBE_ROOT="$PROBE_ROOT" sh "${EARLY_DIR}/bench-probe-early-boot.sh" > "$PROBE_FILE"

if grep -Fq "pid1_cmdline: /sbin/init --stock-boot" "$PROBE_FILE"; then
    pass "Probe #2 extracts NUL-sanitized /proc/1/cmdline"
else
    fail "Probe #2 missing NUL-sanitized /proc/1/cmdline"
fi
raw_bytes="$(wc -c < "$PROBE_FILE" | tr -d ' ')"
clean_bytes="$(LC_ALL=C tr -d '\0' < "$PROBE_FILE" | wc -c | tr -d ' ')"
assert_eq "$raw_bytes" "$clean_bytes" "Probe #2 output contains zero NUL bytes"

if grep -Fq "lsusb (skipped binary/unreadable)" "$PROBE_FILE" && ! grep -Fq "BINARY_SECRET_PAYLOAD_SHOULD_NOT_DUMP" "$PROBE_FILE"; then
    pass "Probe #2 skips ELF binary /usr/bin/lsusb cleanly"
else
    fail "Probe #2 failed to skip ELF binary /usr/bin/lsusb"
fi

if grep -Fq "usb-storage.ko" "$PROBE_FILE" \
    && grep -Fq "jciUSBMGR depends=usb_drivers" "$PROBE_FILE" \
    && grep -Fq "usb_dev=2-1 vid_pid=0424:2640 auth=1 auth_default=0" "$PROBE_FILE" \
    && grep -Fq "gpio=USB_VBUS dir=out val=1 active_low=0" "$PROBE_FILE" \
    && grep -Fq "regulator=usb_h1_vbus state=enabled uV=5000000" "$PROBE_FILE" \
    && grep -Fq "Reverse/value=1 active_low=1" "$PROBE_FILE"; then
    pass "Probe #2 captures text USB scripts, sm.conf, 0424:2640 auth, GPIO VBUS, regulator & Reverse"
else
    fail "Probe #2 missing expected USB/GPIO/regulator/sm.conf discovery fields"
fi

# ---------------------------------------------------------------------------
# 7. Opt-In GL_EARLY_USB_BRINGUP=1: VID:PID Allowlist, FMVSS 111 & Fallthrough
# ---------------------------------------------------------------------------
echo "[7/7] Opt-in GL_EARLY_USB_BRINGUP=1 (VID:PID allowlist, FMVSS 111 pre-check & fallthrough)"

setup_usb_sysfs_mock() {
    local root="$1"
    rm -rf "$root"
    mkdir -p \
        "${root}/proc" \
        "${root}/devices/virtual/gpio/DO_HOST1_PWR" \
        "${root}/devices/platform/GpioChip/gpio/DO_USB_PWR_EN" \
        "${root}/devices/virtual/gpio/Reverse" \
        "${root}/sys/class/gpio" \
        "${root}/sys/bus/usb/devices/usb1" \
        "${root}/sys/bus/usb/devices/usb2" \
        "${root}/sys/bus/usb/devices/1-1" \
        "${root}/sys/bus/usb/devices/1-1.2" \
        "${root}/sys/bus/usb/devices/2-1" \
        "${root}/sys/bus/usb/devices/2-1.1" \
        "${root}/sys/bus/usb/devices/2-1.1:1.0" \
        "${root}/sys/bus/usb/devices/2-1.3" \
        "${root}/sys/bus/usb/devices/2-1.4" \
        "${root}/sys/bus/usb/devices/2-1.9"

    # Match real Linux 3.0.35 sysfs symlink layout for /sys/class/gpio/*
    ln -s "${root}/devices/virtual/gpio/DO_HOST1_PWR" "${root}/sys/class/gpio/DO_HOST1_PWR"
    ln -s "${root}/devices/platform/GpioChip/gpio/DO_USB_PWR_EN" "${root}/sys/class/gpio/DO_USB_PWR_EN"
    ln -s "${root}/devices/virtual/gpio/Reverse" "${root}/sys/class/gpio/Reverse"

    printf '0\n' > "${root}/devices/virtual/gpio/DO_HOST1_PWR/value"
    printf '0\n' > "${root}/devices/platform/GpioChip/gpio/DO_USB_PWR_EN/value"
    # Stock Park: Reverse value=1, active_low=1
    printf '1\n' > "${root}/devices/virtual/gpio/Reverse/value"
    printf '1\n' > "${root}/devices/virtual/gpio/Reverse/active_low"
    printf 'wl12xx 190732 0 - Live 0x7f3de000\n' > "${root}/proc/modules"

    printf '0\n' > "${root}/sys/bus/usb/devices/usb1/authorized_default"
    printf '0\n' > "${root}/sys/bus/usb/devices/usb2/authorized_default"

    # Bus 1 internal devices (MUST remain untouched)
    printf '0508\n' > "${root}/sys/bus/usb/devices/1-1/idVendor"
    printf 'b002\n' > "${root}/sys/bus/usb/devices/1-1/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/1-1/authorized"
    printf '0424\n' > "${root}/sys/bus/usb/devices/1-1.2/idVendor"
    printf '2530\n' > "${root}/sys/bus/usb/devices/1-1.2/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/1-1.2/authorized"

    # Bus 2 allowlisted center-console hub (0424:2640) & SD reader (0424:4040)
    printf '0424\n' > "${root}/sys/bus/usb/devices/2-1/idVendor"
    printf '2640\n' > "${root}/sys/bus/usb/devices/2-1/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/2-1/authorized"
    printf '0424\n' > "${root}/sys/bus/usb/devices/2-1.1/idVendor"
    printf '4040\n' > "${root}/sys/bus/usb/devices/2-1.1/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/2-1.1/authorized"

    # Bus 2 non-allowlisted devices (Apple USB Ethernet & user flash drive — MUST stay 0!)
    printf '05ac\n' > "${root}/sys/bus/usb/devices/2-1.3/idVendor"
    printf '1402\n' > "${root}/sys/bus/usb/devices/2-1.3/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/2-1.3/authorized"
    printf '0781\n' > "${root}/sys/bus/usb/devices/2-1.4/idVendor"
    printf '5583\n' > "${root}/sys/bus/usb/devices/2-1.4/idProduct"
    printf '0\n'    > "${root}/sys/bus/usb/devices/2-1.4/authorized"

    # Adversarial symlinked authorized attribute -> MUST NOT follow/overwrite decoy!
    printf '0424\n' > "${root}/sys/bus/usb/devices/2-1.9/idVendor"
    printf '4040\n' > "${root}/sys/bus/usb/devices/2-1.9/idProduct"
    printf 'UNTOUCHED_DECOY\n' > "${root}/decoy-auth"
    ln -s "${root}/decoy-auth" "${root}/sys/bus/usb/devices/2-1.9/authorized"
}

USB_SYS="${TMP_ROOT}/usb-sysfs"
MOCK_KO="${TMP_ROOT}/usb-storage.ko"
INSMOD_LOG="${TMP_ROOT}/insmod.log"
MOCK_INSMOD="${TMP_ROOT}/mock-insmod.sh"
printf 'FAKE_KO\n' > "$MOCK_KO"
cat > "$MOCK_INSMOD" << EOF
#!/bin/sh
printf '%s\n' "\$*" >> "${INSMOD_LOG}"
exit 0
EOF
chmod 755 "$MOCK_INSMOD"

# 7a. Default GL_EARLY_USB_BRINGUP=0 MUST NOT touch GPIOs, USB auth, or insmod!
setup_usb_sysfs_mock "$USB_SYS"
rm -f "$STATE_MOCK" "$INSMOD_LOG"
GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="${TMP_ROOT}/absent" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "${USB_SYS}/sys/class/gpio/DO_HOST1_PWR/value")" "0" "default OFF leaves DO_HOST1_PWR untouched"
assert_eq "$(cat "${USB_SYS}/sys/class/gpio/DO_USB_PWR_EN/value")" "0" "default OFF leaves DO_USB_PWR_EN untouched"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1/authorized")" "0" "default OFF leaves 0424:2640 unauthorized"
if [ ! -e "$INSMOD_LOG" ]; then
    pass "default OFF never invokes insmod"
else
    fail "default OFF unexpectedly invoked insmod"
fi

# 7b. FMVSS 111 Reverse pre-check BEFORE early USB bring-up (stock active_low=1 value=0, raw gpio43=1, malformed)
setup_usb_sysfs_mock "$USB_SYS"
printf '0\n' > "${USB_SYS}/devices/virtual/gpio/Reverse/value"
rm -f "$STATE_MOCK" "$INSMOD_LOG" "$RUN_COUNT"
GL_EARLY_USB_BRINGUP=1 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "$STATE_MOCK")" "ran" "FMVSS 111 stock Reverse (active_low=1, val=0) aborts cleanly"
assert_eq "$(cat "${USB_SYS}/sys/class/gpio/DO_USB_PWR_EN/value")" "0" "FMVSS 111 Reverse aborts BEFORE DO_USB_PWR_EN write"
if [ ! -e "$INSMOD_LOG" ] && [ ! -e "$RUN_COUNT" ]; then
    pass "FMVSS 111 Reverse aborts BEFORE insmod and greenlight-boot execution"
else
    fail "FMVSS 111 Reverse failed to abort before bring-up/execution"
fi

# Malformed Reverse/value fails CLOSED!
setup_usb_sysfs_mock "$USB_SYS"
printf 'corrupt\n' > "${USB_SYS}/devices/virtual/gpio/Reverse/value"
rm -f "$STATE_MOCK" "$INSMOD_LOG" "$RUN_COUNT"
GL_EARLY_USB_BRINGUP=1 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
if [ ! -e "$INSMOD_LOG" ] && [ ! -e "$RUN_COUNT" ]; then
    pass "FMVSS 111 malformed Reverse/value fails closed before bring-up/execution"
else
    fail "FMVSS 111 malformed Reverse/value did not fail closed"
fi

# Raw gpio43 (active_low=0, val=1 => Reverse) aborts before bring-up!
setup_usb_sysfs_mock "$USB_SYS"
rm -f "${USB_SYS}/sys/class/gpio/Reverse"
mkdir -p "${USB_SYS}/sys/class/gpio/gpio43"
printf '1\n' > "${USB_SYS}/sys/class/gpio/gpio43/value"
printf '0\n' > "${USB_SYS}/sys/class/gpio/gpio43/active_low"
rm -f "$STATE_MOCK" "$INSMOD_LOG" "$RUN_COUNT"
GL_EARLY_USB_BRINGUP=1 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="$CMUBOOT_MOCK" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
if [ ! -e "$INSMOD_LOG" ] && [ ! -e "$RUN_COUNT" ]; then
    pass "FMVSS 111 raw gpio43 (active_low=0, val=1) aborts before bring-up/execution"
else
    fail "FMVSS 111 raw gpio43 Reverse did not abort"
fi

# 7c. Opt-in GL_EARLY_USB_BRINGUP=1 in Park (SD pulled fallthrough): strict VID:PID allowlist & zero blanket auth!
setup_usb_sysfs_mock "$USB_SYS"
rm -f "$STATE_MOCK" "$INSMOD_LOG"
GL_EARLY_USB_BRINGUP=1 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="${TMP_ROOT}/absent" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
assert_eq "$(cat "$INSMOD_LOG")" "$MOCK_KO" "opt-in bring-up loads zero-dep usb-storage.ko once"
assert_eq "$(cat "${USB_SYS}/sys/class/gpio/DO_HOST1_PWR/value")" "1" "opt-in bring-up sets DO_HOST1_PWR=1"
assert_eq "$(cat "${USB_SYS}/sys/class/gpio/DO_USB_PWR_EN/value")" "1" "opt-in bring-up sets VIP DO_USB_PWR_EN=1"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1/authorized")" "1" "opt-in bring-up authorizes 0424:2640 hub"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1.1/authorized")" "1" "opt-in bring-up authorizes 0424:4040 SD reader"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/usb1/authorized_default")" "0" "usb1 authorized_default remains 0 (no blanket auth)"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/usb2/authorized_default")" "0" "usb2 authorized_default remains 0 (no blanket auth)"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/1-1/authorized")" "0" "Bus 1 device 0508:b002 remains untouched"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/1-1.2/authorized")" "0" "Bus 1 device 0424:2530 remains untouched"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1.3/authorized")" "0" "Bus 2 non-allowlisted 05ac:1402 remains 0 for stock jciUSBMGR"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1.4/authorized")" "0" "Bus 2 non-allowlisted 0781:5583 remains 0 for stock jciUSBMGR"
assert_eq "$(cat "${USB_SYS}/decoy-auth")" "UNTOUCHED_DECOY" "symlinked authorized attribute is never followed"
assert_eq "$(cat "$STATE_MOCK")" "deferred_no_usb" "Pull-SD fallthrough after early USB bring-up exits cleanly"

# 7d. Already-loaded usb_storage in /proc/modules skips redundant insmod
setup_usb_sysfs_mock "$USB_SYS"
printf 'usb_storage 34509 1 - Live 0x7f274000\n' >> "${USB_SYS}/proc/modules"
rm -f "$STATE_MOCK" "$INSMOD_LOG"
GL_EARLY_USB_BRINGUP=1 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="${TMP_ROOT}/absent" GL_EARLY_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
if [ ! -e "$INSMOD_LOG" ]; then
    pass "skips redundant insmod when usb_storage is already loaded in /proc/modules"
else
    fail "invoked insmod despite usb_storage already present in /proc/modules"
fi

# 7e. Multi-tick chained hub -> SD reader (2-1 -> 2-1.1) authorization & late mount handoff
setup_usb_sysfs_mock "$USB_SYS"
rm -rf "${USB_SYS}/sys/bus/usb/devices/2-1.1"
LATE_SD="${TMP_ROOT}/late-cmuboot"
rm -rf "$LATE_SD" "$STATE_MOCK" "$RUN_COUNT" "$INSMOD_LOG"
(
    # Simulate 2-1.1 (0424:4040) enumerating right after 2-1 (0424:2640) is authorized
    _i=0
    while [ "$_i" -lt 60 ]; do
        if [ "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1/authorized" 2>/dev/null || true)" = "1" ]; then
            mkdir -p "${USB_SYS}/sys/bus/usb/devices/2-1.1"
            printf '0424\n' > "${USB_SYS}/sys/bus/usb/devices/2-1.1/idVendor"
            printf '4040\n' > "${USB_SYS}/sys/bus/usb/devices/2-1.1/idProduct"
            printf '0\n'    > "${USB_SYS}/sys/bus/usb/devices/2-1.1/authorized"
            break
        fi
        sleep 0.05
        _i=$((_i + 1))
    done
    # Simulate CMUBOOT mounting right after 2-1.1 (0424:4040) is authorized
    _j=0
    while [ "$_j" -lt 60 ]; do
        if [ "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1.1/authorized" 2>/dev/null || true)" = "1" ]; then
            mkdir -p "$LATE_SD"
            cp "${CMUBOOT_MOCK}/cmu-boot.toml" "$LATE_SD/cmu-boot.toml"
            cp "${CMUBOOT_MOCK}/greenlight-boot" "$LATE_SD/greenlight-boot"
            chmod 644 "$LATE_SD/greenlight-boot"
            break
        fi
        sleep 0.05
        _j=$((_j + 1))
    done
) &
BG_PID=$!
GL_EARLY_USB_BRINGUP=1 GL_EARLY_WAIT_MS=3000 GL_EARLY_SYSFS_ROOT="$USB_SYS" GL_EARLY_USB_STORAGE_KO="$MOCK_KO" GL_EARLY_INSMOD_BIN="$MOCK_INSMOD" \
    GL_EARLY_MOUNT_CANDIDATES="$LATE_SD" GL_EARLY_TMP_DIR="$HOOK_TMP" GL_BOOT_STATE_FILE="$STATE_MOCK" \
    sh "${EARLY_DIR}/greenlight-early-hook.sh"
wait "$BG_PID" || true
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1/authorized")" "1" "multi-tick chain authorized 2-1 (0424:2640)"
assert_eq "$(cat "${USB_SYS}/sys/bus/usb/devices/2-1.1/authorized")" "1" "multi-tick chain authorized late-appearing 2-1.1 (0424:4040)"
assert_eq "$(cat "$RUN_COUNT")" "1" "multi-tick chain staged & invoked greenlight-boot once CMUBOOT mounted"
assert_eq "$(cat "$STATE_MOCK")" "ran" "multi-tick chain recorded state='ran'"
if [ -z "$(ls -A "$HOOK_TMP")" ]; then
    pass "multi-tick chain cleaned up temporary staged binary on fallthrough"
else
    fail "multi-tick chain left temp file in $HOOK_TMP"
fi

echo ""
echo "=== Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
if [ "$FAIL_COUNT" -ne 0 ]; then
    exit 1
fi
