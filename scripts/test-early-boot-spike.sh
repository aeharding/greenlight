#!/usr/bin/env bash
# Greenlight OS — Issue #32 Track B Early-Boot Hook & Open Connect Co-Residency Test Suite
#
# Runs 100% unprivileged on macOS and Linux (zero root, zero loop devices, zero bench hardware).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
EARLY_DIR="${REPO_DIR}/scripts/early-boot"
CARRIER_DIR="${REPO_DIR}/scripts/carrier-hook"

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
echo "[1/6] POSIX sh syntax, zero-brick mmcblk* exclusion & public hygiene"
for f in "${EARLY_DIR}/greenlight-early-hook.sh" \
         "${EARLY_DIR}/install-early-hook.sh" \
         "${EARLY_DIR}/uninstall-early-hook.sh" \
         "${EARLY_DIR}/bench-probe-early-boot.sh" \
         "${CARRIER_DIR}/greenlight-carrier-hook.sh"; do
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
echo "[2/6] Open Connect protected-file blocklist (fail-closed)"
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
echo "[3/6] Side-by-side Open Connect co-residency (zero clobbering, pre-autostart placement)"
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
echo "[4/6] Double-invocation guard & deferred_no_usb handoff"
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
    sh "${CARRIER_DIR}/greenlight-carrier-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "secondary stage_1.sh carrier hook skips when state='ran' (zero double-invoke)"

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
    sh "${CARRIER_DIR}/greenlight-carrier-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "secondary stage_1.sh carrier hook runs after deferred_no_usb handoff"
assert_eq "$(cat "$STATE_MOCK")" "ran" "secondary hook transitions state to 'ran'"

# Case C (P1-3 regression): Early staging failure (read-only TMP_EXEC_DIR) emits `deferred_env`,
# NEVER `ran`, so secondary stage_1.sh carrier hook still executes greenlight-boot!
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
    sh "${CARRIER_DIR}/greenlight-carrier-hook.sh"
assert_eq "$(cat "$RUN_COUNT")" "1" "P1-3: secondary stage_1.sh hook still executes after early deferred_env"

# ---------------------------------------------------------------------------
# 5. Symlink Rejection & Oversized (>8 MiB) Binary Fail-Closed Guard (P2-1)
# ---------------------------------------------------------------------------
echo "[5/6] Symlink rejection & oversized (>8 MiB) binary fail-closed guard"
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
echo "[6/6] Zero-write bench-probe-early-boot.sh v2 smoke, ELF-skip & VBUS/init tests"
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

echo ""
echo "=== Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
if [ "$FAIL_COUNT" -ne 0 ]; then
    exit 1
fi
