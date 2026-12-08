#!/usr/bin/env bash
# Greenlight OS — Offline SD Boot, Settle, Supervisor, Fast-Connect & Carrier Hook Test Suite (#26)
#
# Runs 100% unprivileged on macOS and Linux (zero root, zero loop devices, zero bench hardware).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
INIT_DIR="${REPO_DIR}/board/mazda-gen1/init"
HOOK_DIR="${REPO_DIR}/scripts/carrier-hook"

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

TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/gl-offline-test.XXXXXX")"
trap 'rm -rf "$TMP_ROOT"' EXIT

echo "=== Greenlight OS Offline Runtime & Carrier Hook Verification (#26) ==="

# ---------------------------------------------------------------------------
# 1. Syntax & Static Production-Security Audit
# ---------------------------------------------------------------------------
echo "[1/14] POSIX sh / bash syntax & static security audit"
for f in "${INIT_DIR}/init" "${INIT_DIR}/lib-runtime.sh" "${INIT_DIR}/supervise.sh" \
         "${INIT_DIR}/settle-boot.sh" "${INIT_DIR}/drive-diag.sh" \
         "${HOOK_DIR}/greenlight-carrier-hook.sh" "${HOOK_DIR}/install-carrier-hook.sh" \
         "${HOOK_DIR}/uninstall-carrier-hook.sh"; do
    if sh -n "$f"; then
        pass "sh -n $(basename "$f")"
    else
        fail "sh -n $(basename "$f")"
    fi
done

if bash -n "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && bash -n "${REPO_DIR}/scripts/build-slim-radio-userspace.sh"; then
    pass "bash -n build-cmu-image.sh & build-slim-radio-userspace.sh"
else
    fail "bash -n build-cmu-image.sh or build-slim-radio-userspace.sh"
fi

if grep -Eq 'greenlight\.(bench|telnet|bench_gps)=1' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"; then
    fail "tracked DTS must NOT enable bench/telnet/bench_gps flags"
else
    pass "tracked DTS contains zero bench/telnet/bench_gps bootargs"
fi

if grep -Ev '^[[:space:]]*#' "${INIT_DIR}/init" | grep -Fq 'CST6CDT'; then
    fail "/init must NOT hardcode CST6CDT"
else
    pass "/init does not hardcode Madison CST6CDT timezone"
fi

# P0-3 static guard: /init must NEVER invoke telnetd without -b (no 0.0.0.0/wlan0 wildcard bind)
if grep -Ev '^[[:space:]]*#' "${INIT_DIR}/init" | grep -E '/bin/telnetd[[:space:]]+-' | grep -Fv -- '--help' | grep -Fv -- ' -b ' >/dev/null; then
    fail "/init invokes telnetd without explicit -b bind flag"
else
    pass "P0-3: /init never invokes telnetd without explicit -b eth0 bind"
fi

# P2-4 static guard: build-cmu-image.sh production DTB gate blocks greenlight.bench_overlay=1
if grep -Fq 'greenlight.bench_overlay=1' "${REPO_DIR}/scripts/build-cmu-image.sh"; then
    pass "P2-4: production DTB security gate forbids greenlight.bench_overlay=1"
else
    fail "P2-4: production DTB security gate missing greenlight.bench_overlay=1"
fi

# Real-silicon HIL polish guards: no obsolete Linux 6.x tcp_thin_dupack & bench-e2e.sh VPU/UI_FPS checks
if grep -Fq 'tcp_thin_dupack' "${INIT_DIR}/init"; then
    fail "/init must not write obsolete Linux 6.x-removed tcp_thin_dupack sysctl"
else
    pass "/init omits obsolete tcp_thin_dupack sysctl and guards sysctl writes"
fi

# Milestone #2 Phase 1 (#41) + Drive #7 quiet-channel scan & CarPlay contract static guards
# Avoid `grep -Fq` after pipe under `set -o pipefail` (GNU grep SIGPIPE when match appears early in init).
INIT_NONCOMMENT=$(grep -Ev '^[[:space:]]*#' "${INIT_DIR}/init" || true)
if printf '%s\n' "$INIT_NONCOMMENT" | grep -F 'iw dev wlan0 scan' >/dev/null \
    && ! printf '%s\n' "$INIT_NONCOMMENT" | grep -F 'iw dev wlan0 scan freq' >/dev/null \
    && printf '%s\n' "$INIT_NONCOMMENT" | grep -F 'ip link set wlan0 down' >/dev/null \
    && printf '%s\n' "$INIT_NONCOMMENT" | grep -F 'iw dev wlan0 set type __ap' >/dev/null; then
    pass "Drive #7: /init runs full 2.4 GHz pre-hostapd scan then cleanly brings wlan0 down before __ap"
else
    fail "Drive #7: /init must run full 'iw dev wlan0 scan' (not freq-filtered) and bring wlan0 down before set type __ap"
fi

if grep -Ev '^[[:space:]]*#' "${INIT_DIR}/init" | grep -Fq 'nice -n'; then
    fail "/init must NOT wrap greenlight-recorder in BusyBox 'nice -n' (missing applet crash-loop)"
else
    pass "#41: /init invokes greenlight-recorder directly without BusyBox nice"
fi

if grep -Fq 'GL_HOMEKIT=/var/lib/greenlight/carplay/homekit.bin' "${INIT_DIR}/init" \
    && grep -Fq 'GL_BT_CACHE=/var/lib/greenlight/carplay/bt-last.txt' "${INIT_DIR}/init" \
    && grep -Fq 'GL_BSSID=' "${INIT_DIR}/init" \
    && grep -Fq 'GL_CHANNEL="$cp_channel"' "${INIT_DIR}/init" \
    && grep -Fq 'export GL_OEM_RETURN_TAKE_SCREEN=0' "${INIT_DIR}/init" \
    && grep -Fq 'vault-unpack --phys 0x37ff2000 --scrub' "${INIT_DIR}/init"; then
    pass "#41 / Drive #7 / Drive #9: /init exports GL_HOMEKIT/GL_BT_CACHE/GL_BSSID/dynamic GL_CHANNEL/GL_OEM_RETURN_TAKE_SCREEN=0 and unpacks 0x37ff2000 vault"
else
    fail "#41 / Drive #7 / Drive #9: /init missing CarPlay env contract, dynamic GL_CHANNEL, GL_OEM_RETURN_TAKE_SCREEN=0, or 0x37ff2000 vault-unpack hook"
fi

if grep -Fq 'greenlight,inplace-zreladdr;' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'greenlight-vault@37ff2000' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'startup-delay-us = <70000>;' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'quiet clk_ignore_unused rdinit=/init' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"; then
    pass "#41: DTS has quiet bootargs, inplace-zreladdr, vault@37ff2000, and 70 ms reg_wl12xx delay"
else
    fail "#41: DTS missing fast-boot/vault/inplace-zreladdr properties"
fi

if grep -Fq 'CONFIG_KERNEL_LZ4=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq 'CONFIG_INITRAMFS_COMPRESSION_NONE=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq 'CONFIG_CRYPTO_DEV_FSL_CAAM_RNG_API=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq '# CONFIG_CRYPTO_DEV_FSL_CAAM_RNG_TEST is not set' "${REPO_DIR}/board/mazda-gen1/kernel.fragment"; then
    pass "#41: kernel.fragment enables single-pass LZ4 + CAAM TRNG (with RNG_TEST disabled)"
else
    fail "#41: kernel.fragment missing LZ4 or CAAM TRNG settings"
fi

if grep -Fq 'compatible = "ti,wl1285-st";' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'IMX6QDL_CLK_CKO1_SEL' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'IMX6QDL_CLK_CKO1' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && grep -Fq 'IMX6QDL_CLK_CKIL' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" \
    && ! grep -Ev '^[[:space:]]*(\*|/\*)' "${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts" | grep -Fq '"ext_clock"'; then
    pass "#41 P0-1: DTS configures ti,wl1285-st serdev BT (without shared ext_clock) and 32.768 kHz CKO1->CKIL SLOW_CLK"
else
    fail "#41 P0-1: DTS missing ti,wl1285-st serdev node or 32.768 kHz CKO1->CKIL clock assignment"
fi

if grep -Fq 'CONFIG_SERIAL_DEV_BUS=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq 'CONFIG_SERIAL_DEV_CTRL_TTYPORT=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq 'CONFIG_BT_HCIUART_SERDEV=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment" \
    && grep -Fq 'CONFIG_BT_HCIUART_LL=y' "${REPO_DIR}/board/mazda-gen1/kernel.fragment"; then
    pass "#41 P0-1: kernel.fragment enables SERIAL_DEV_BUS + BT_HCIUART_SERDEV + BT_HCIUART_LL"
else
    fail "#41 P0-1: kernel.fragment missing BT serdev HCILL config options"
fi

if grep -Fq 'release/glctl /preview/glctl' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && grep -Fq 'bt-addr --index 0' "${INIT_DIR}/lib-runtime.sh" \
    && grep -Fq '0008-bluetooth-hci-ll-fast-baud-fw-download.patch' "${REPO_DIR}/scripts/build-cmu-image.sh"; then
    pass "#41/#47/#50: build-cmu-image.sh stages glctl + 0008 hci_ll patch and lib-runtime.sh uses native greenlight-boot bt-addr"
else
    fail "#41/#47/#50: missing glctl, 0008 patch, or native greenlight-boot bt-addr wiring"
fi

if [ ! -e "${REPO_DIR}/board/mazda-gen1/patches/0007-bluetooth-hci-ldisc-ti-set-bdaddr.patch" ] \
    && [ ! -e "${INIT_DIR}/bt-fast-connect.sh" ] \
    && ! grep -Fq 'catplay_mfi' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && grep -Fq 'wl128x-fw-5-sr.bin' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && ! grep -Fq 'wl128x-fw-5-mr.bin' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && ! grep -Fq 'mkfifo' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && ! grep -Fq 'run_btmgmt' "${INIT_DIR}/lib-runtime.sh" \
    && ! grep -Fq 'btattach' "${INIT_DIR}/init" \
    && grep -Fq 'GL_ENABLE_OPENH264' "${REPO_DIR}/tools/greenlight-vpu/greenlight_vpu.cpp"; then
    pass "Phase 1.5 cuts (#50): 0007/bt-fast-connect/btattach/catplay_mfi/wl128x-mr/run_btmgmt/mkfifo removed, wl128x-sr kept, and OpenH264 optional"
else
    fail "Phase 1.5 cuts (#50): legacy dead code still present, wl128x-sr missing, or OpenH264 not optional"
fi

if bash -n "${REPO_DIR}/scripts/bench-e2e.sh" \
    && grep -Fq '/tmp/vpu-daemon.log' "${REPO_DIR}/scripts/bench-e2e.sh" \
    && grep -Fq 'view=CarPlay' "${REPO_DIR}/scripts/bench-e2e.sh"; then
    pass "bench-e2e.sh passes bash -n, checks /tmp/vpu-daemon.log, and polls fresh view=CarPlay UI_FPS"
else
    fail "bench-e2e.sh missing syntax validity, /tmp/vpu-daemon.log, or fresh view=CarPlay UI_FPS poll"
fi

# ---------------------------------------------------------------------------
# 2. parse_cmdline Fail-Closed Production Defaults & Injection Rejection
# ---------------------------------------------------------------------------
echo "[2/14] parse_cmdline fail-closed security & slot/tz/ip parsing"
run_parse() {
    local line="$1"
    local f="${TMP_ROOT}/cmdline"
    printf '%s\n' "$line" > "$f"
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; parse_cmdline '${f}'; printf '%s|%s|%s|%s|%s|%s|%s\n' \"\$GL_BENCH\" \"\$GL_TELNET\" \"\$GL_BENCH_GPS\" \"\$GL_SLOT\" \"\$GL_TZ_CMDLINE\" \"\$GL_BENCH_IP\" \"\$GL_BENCH_GW\""
}

out="$(run_parse "console=ttymxc1,115200 cma=128M loglevel=3 clk_ignore_unused rdinit=/init")"
assert_eq "$out" "0|0|0|a|||" "production default cmdline disables bench, telnet, bench_gps and leaves lab endpoints empty"

out="$(run_parse "console=ttymxc1,115200 greenlight.bench=1")"
assert_eq "$out" "1|0|0|a|||" "greenlight.bench=1 does NOT auto-enable telnet or bench_gps"

out="$(run_parse "greenlight.bench=true greenlight.telnet=yes greenlight.bench_gps=true greenlight.slot=c")"
assert_eq "$out" "0|0|0|a|||" "non-'1' values fail closed"

out="$(run_parse "greenlight.bench=1 greenlight.telnet=1 greenlight.bench_gps=1 greenlight.slot=b greenlight.tz=EST5EDT,M3.2.0,M11.1.0 greenlight.bench_ip=192.0.2.22/24 greenlight.bench_gw=192.0.2.1")"
assert_eq "$out" "1|1|1|b|EST5EDT,M3.2.0,M11.1.0|192.0.2.22/24|192.0.2.1" "explicit opt-in tokens parsed accurately"

out="$(run_parse "root=/dev/sda3 greenlight.tz=../../etc/passwd greenlight.bench_ip=999.0.0.1/24 greenlight.bench_gw=999.0.0.1")"
assert_eq "$out" "0|0|0|b|||" "malicious tz/ip/gw tokens rejected; root=/dev/sda3 selects slot b"

# #41: greenlight.verbose=1 fail-closed opt-in check
printf 'console=ttymxc1,115200 quiet\n' > "${TMP_ROOT}/cmdline_v0"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; parse_cmdline '${TMP_ROOT}/cmdline_v0'; printf '%s' \"\$GL_VERBOSE\"")" "0" "#41: GL_VERBOSE defaults to 0 under quiet production cmdline"
printf 'console=ttymxc1,115200 greenlight.verbose=yes\n' > "${TMP_ROOT}/cmdline_vbad"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; parse_cmdline '${TMP_ROOT}/cmdline_vbad'; printf '%s' \"\$GL_VERBOSE\"")" "0" "#41: non-'1' greenlight.verbose fails closed to 0"
printf 'console=ttymxc1,115200 greenlight.verbose=1\n' > "${TMP_ROOT}/cmdline_v1"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; parse_cmdline '${TMP_ROOT}/cmdline_v1'; printf '%s' \"\$GL_VERBOSE\"")" "1" "#41: explicit greenlight.verbose=1 sets GL_VERBOSE=1"

# ---------------------------------------------------------------------------
# 3. resolve_timezone & read_wifi_psk (including symlink rejection)
# ---------------------------------------------------------------------------
echo "[3/14] resolve_timezone & read_wifi_psk validation"
DATA_MOCK="${TMP_ROOT}/data"
mkdir -p "${DATA_MOCK}/greenlight-data"

tz_default="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; resolve_timezone '' '${DATA_MOCK}'")"
assert_eq "$tz_default" "UTC0" "empty data dir falls back to UTC0"

printf 'PST8PDT,M3.2.0,M11.1.0\n' > "${DATA_MOCK}/greenlight-data/timezone"
tz_data="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; resolve_timezone '' '${DATA_MOCK}'")"
assert_eq "$tz_data" "PST8PDT,M3.2.0,M11.1.0" "persisted GL_DATA timezone loaded"

tz_cmd="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; resolve_timezone 'UTC+5' '${DATA_MOCK}'")"
assert_eq "$tz_cmd" "UTC+5" "cmdline TZ overrides GL_DATA timezone"

rm -f "${DATA_MOCK}/greenlight-data/timezone"
printf 'EST5EDT\n' > "${TMP_ROOT}/real-tz"
ln -s "${TMP_ROOT}/real-tz" "${DATA_MOCK}/greenlight-data/timezone"
tz_sym="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; resolve_timezone '' '${DATA_MOCK}'")"
assert_eq "$tz_sym" "UTC0" "symlinked timezone file rejected"

printf 'MyCarSecretKey2026!\n' > "${DATA_MOCK}/greenlight-data/wifi_psk"
psk_ok="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; read_wifi_psk '${DATA_MOCK}'")"
assert_eq "$psk_ok" "MyCarSecretKey2026!" "valid persisted WPA2 PSK loaded"

printf 'short\n' > "${DATA_MOCK}/greenlight-data/wifi_psk"
psk_bad="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; read_wifi_psk '${DATA_MOCK}'")"
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; validate_wifi_psk \"\$1\"" -- "$psk_bad" \
    && [ "$psk_bad" != "short" ] && [ "$psk_bad" != "greenlight2026" ]; then
    pass "too-short WPA2 PSK rejected and replaced by CSPRNG fallback (${#psk_bad} chars)"
else
    fail "invalid fallback WPA2 PSK: '$psk_bad'"
fi
psk_bad_2="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; read_wifi_psk '${DATA_MOCK}'")"
if [ "$psk_bad" != "$psk_bad_2" ]; then
    pass "fallback CSPRNG WPA2 PSKs are unique per invocation"
else
    fail "fallback WPA2 PSK must not be static"
fi

# ---------------------------------------------------------------------------
# 4. Bluetooth MAC validation & GL_DATA / BlueZ paired-device extraction
# ---------------------------------------------------------------------------
echo "[4/14] validate_bt_mac & find_last_paired_bt_mac"
for bad_mac in "" "00:00:00:00:00:00" "ff:ff:ff:ff:ff:ff" "AA:BB:CC:DD:EE" "AA:BB:CC:DD:EE:GG" "AA:BB:CC:DD:EE:FF;id"; do
    if sh -c ". '${INIT_DIR}/lib-runtime.sh'; validate_bt_mac \"\$1\"" -- "$bad_mac"; then
        fail "validate_bt_mac should reject '$bad_mac'"
    else
        pass "validate_bt_mac rejects '$bad_mac'"
    fi
done

# P1-1 regression: pretty-printed multi-line GLP1 (serde_json::to_vec_pretty) with NEWEST listed FIRST!
python3 - "${DATA_MOCK}/greenlight-data/carplay_pairings.glp" << 'PYEOF'
import json, struct, sys
payload = json.dumps({
    "schema_version": 1,
    "controllers": [
        {"controller_id": "alpha-newest-iphone", "bt_mac": "11:22:33:44:55:66", "last_seen_epoch_s": 1799999999},
        {"controller_id": "zeta-old-iphone", "bt_mac": "aa:bb:cc:dd:ee:ff", "last_seen_epoch_s": 100},
        {"controller_id": "z-no-mac", "bt_mac": None, "last_seen_epoch_s": 1800000000},
    ]
}, indent=2).encode("utf-8")
header = b"GLP1" + struct.pack("<II", len(payload), 0x12345678)
with open(sys.argv[1], "wb") as f:
    f.write(header + payload)
PYEOF

found_mac="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${TMP_ROOT}/empty-bluez'")"
assert_eq "$found_mac" "11:22:33:44:55:66" "P1-1: extracts newest last_seen_epoch_s bt_mac from multi-line pretty GLP1 (newest-first)"

# P1-1: fallback to carplay_pairings.glp.bak when primary is missing
mv "${DATA_MOCK}/greenlight-data/carplay_pairings.glp" "${DATA_MOCK}/greenlight-data/carplay_pairings.glp.bak"
found_bak="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${TMP_ROOT}/empty-bluez'")"
assert_eq "$found_bak" "11:22:33:44:55:66" "P1-1: falls back to carplay_pairings.glp.bak when primary absent"
rm -f "${DATA_MOCK}/greenlight-data/carplay_pairings.glp.bak"
BLUEZ_MOCK="${TMP_ROOT}/bluez"
mkdir -p "${BLUEZ_MOCK}/11:22:33:44:55:66/AA:BB:CC:11:22:33" "${BLUEZ_MOCK}/11:22:33:44:55:66/DE:AD:BE:EF:00:01"
printf '[General]\nPaired=false\n' > "${BLUEZ_MOCK}/11:22:33:44:55:66/AA:BB:CC:11:22:33/info"
printf '[General]\nPaired=true\n[LinkKey]\nKey=0123456789ABCDEF\n' > "${BLUEZ_MOCK}/11:22:33:44:55:66/DE:AD:BE:EF:00:01/info"
found_bz="$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${BLUEZ_MOCK}'")"
assert_eq "$found_bz" "DE:AD:BE:EF:00:01" "falls back to bonded BlueZ /var/lib/bluetooth info file"

# #41: Pre-staged RAM vault /run/greenlight/last-bt-mac & carplay bt-last.txt priority + symlink rejection
RUN_MOCK="${TMP_ROOT}/run_gl"
CP_MOCK="${TMP_ROOT}/carplay_state"
mkdir -p "$RUN_MOCK" "$CP_MOCK"
printf 'aa:11:22:33:44:55\n' > "${CP_MOCK}/bt-last.txt"
found_cp="$(GL_RUN_DIR="$RUN_MOCK" GL_CARPLAY_STATE_DIR="$CP_MOCK" sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${BLUEZ_MOCK}'")"
assert_eq "$found_cp" "AA:11:22:33:44:55" "#41: carplay bt-last.txt overrides BlueZ fallback"
printf 'bb:66:77:88:99:aa\n' > "${RUN_MOCK}/last-bt-mac"
found_vault="$(GL_RUN_DIR="$RUN_MOCK" GL_CARPLAY_STATE_DIR="$CP_MOCK" sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${BLUEZ_MOCK}'")"
assert_eq "$found_vault" "BB:66:77:88:99:AA" "#41: pre-staged vault last-bt-mac takes highest priority"
rm -f "${RUN_MOCK}/last-bt-mac"
ln -s "${CP_MOCK}/bt-last.txt" "${RUN_MOCK}/last-bt-mac"
printf 'cc:dd:ee:ff:00:11\n' > "${TMP_ROOT}/sym-target-mac"
rm -f "${RUN_MOCK}/last-bt-mac" "${CP_MOCK}/bt-last.txt"
ln -s "${TMP_ROOT}/sym-target-mac" "${RUN_MOCK}/last-bt-mac"
found_sym_reject="$(GL_RUN_DIR="$RUN_MOCK" GL_CARPLAY_STATE_DIR="$CP_MOCK" sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_last_paired_bt_mac '${DATA_MOCK}' '${BLUEZ_MOCK}'")"
assert_eq "$found_sym_reject" "DE:AD:BE:EF:00:01" "#41: symlinked last-bt-mac rejected fail-closed"

# #41/#42 P0 + Drive #2 dual-boot BT MAC isolation: wlan0 - 1 w/ borrow + IEEE LAA bit (0x02) + bonded dir
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; compute_bt_mac_from_wlan_mac '0c:d9:c1:8d:89:38'")" "0E:D9:C1:8D:89:37" "#41/#42/Drive #2: compute_bt_mac_from_wlan_mac subtracts 1 + sets IEEE LAA bit (isolated from Stock Mazda)"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; compute_bt_mac_from_wlan_mac '0c:d9:c1:8d:89:00'")" "0E:D9:C1:8D:88:FF" "#41/#42/Drive #2: compute_bt_mac_from_wlan_mac handles 0x00 octet borrow with IEEE LAA bit"
WLAN_ADDR_MOCK="${TMP_ROOT}/wlan0_address"
printf '0c:d9:c1:8d:89:38\n' > "$WLAN_ADDR_MOCK"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_expected_bt_adapter_mac '${BLUEZ_MOCK}' '${WLAN_ADDR_MOCK}'")" "11:22:33:44:55:66" "#41/#42: find_expected_bt_adapter_mac prefers bonded BlueZ adapter dir"
assert_eq "$(sh -c ". '${INIT_DIR}/lib-runtime.sh'; find_expected_bt_adapter_mac '${TMP_ROOT}/empty-bluez' '${WLAN_ADDR_MOCK}'")" "0E:D9:C1:8D:89:37" "#41/#42/Drive #2: find_expected_bt_adapter_mac falls back to LAA wlan0 MAC - 1"

# ---------------------------------------------------------------------------
# 5. Sector-Aligned Partition Discovery & CMUBOOT vs /mnt/usb Deconfliction
# ---------------------------------------------------------------------------
echo "[5/14] Sector-aligned ext4/FAT32 partition discovery & CMUBOOT vs /mnt/usb separation"
python3 - "${TMP_ROOT}" << 'PYEOF'
import os, struct, sys

def make_fat32(path, label):
    buf = bytearray(4096)
    buf[71:82] = label.encode("ascii").ljust(11, b" ")[:11]
    buf[82:87] = b"FAT32"
    buf[510:512] = b"\x55\xaa"
    with open(path, "wb") as f:
        f.write(buf)

def make_ext4(path, label, trailing_garbage=b""):
    buf = bytearray(4096)
    struct.pack_into("<H", buf, 1024 + 56, 0xEF53)
    raw = label.encode("ascii") + b"\x00" + trailing_garbage
    buf[1024 + 120:1024 + 136] = raw.ljust(16, b"\x00")[:16]
    with open(path, "wb") as f:
        f.write(buf)

root = sys.argv[1]
# Case A: SD card on sda1..sda4 (with trailing garbage past NUL in ext4 label), Music USB on sdb1,
# plus forbidden internal flash decoys mmcblk0p1 (eMMC usdhc3!), mmcblk1p1, mtdblock0
dev_a = os.path.join(root, "dev_a")
os.makedirs(dev_a)
make_fat32(os.path.join(dev_a, "sda1"), "CMUBOOT")
make_ext4(os.path.join(dev_a, "sda2"), "GL_SYS_A", b"STALE")
make_ext4(os.path.join(dev_a, "sda3"), "GL_SYS_B")
make_ext4(os.path.join(dev_a, "sda4"), "GL_DATA")
make_fat32(os.path.join(dev_a, "sdb1"), "MY_MUSIC")
make_fat32(os.path.join(dev_a, "mmcblk0p1"), "CMUBOOT")  # internal eMMC usdhc3 decoy!
make_ext4(os.path.join(dev_a, "mmcblk0p2"), "GL_SYS_A")  # internal eMMC decoy!
make_fat32(os.path.join(dev_a, "mmcblk1p1"), "CMUBOOT")  # internal eMMC decoy!
make_ext4(os.path.join(dev_a, "mtdblock0"), "GL_SYS_A")  # internal MTD decoy!

# Case B: Music USB enumerates FIRST on sda1, Greenlight SD card on sdb1..sdb4
dev_b = os.path.join(root, "dev_b")
os.makedirs(dev_b)
make_fat32(os.path.join(dev_b, "sda1"), "CAR_MP3")
make_fat32(os.path.join(dev_b, "sdb1"), "CMUBOOT")
make_ext4(os.path.join(dev_b, "sdb2"), "GL_SYS_A")
make_ext4(os.path.join(dev_b, "sdb3"), "GL_SYS_B")
make_ext4(os.path.join(dev_b, "sdb4"), "GL_DATA")

# Case C: ONLY Greenlight SD card on sda1..sda4, NO external USB drive
dev_c = os.path.join(root, "dev_c")
os.makedirs(dev_c)
make_fat32(os.path.join(dev_c, "sda1"), "CMUBOOT")
make_ext4(os.path.join(dev_c, "sda2"), "GL_SYS_A")
make_ext4(os.path.join(dev_c, "sda3"), "GL_SYS_B")
make_ext4(os.path.join(dev_c, "sda4"), "GL_DATA")

# Case D (P2-3): Two Greenlight SD cards attached (sda + sdb) plus external USB music on sdc1
dev_d = os.path.join(root, "dev_d")
os.makedirs(dev_d)
make_fat32(os.path.join(dev_d, "sda1"), "CMUBOOT")
make_ext4(os.path.join(dev_d, "sda2"), "GL_SYS_A")
make_ext4(os.path.join(dev_d, "sda3"), "GL_SYS_B")
make_ext4(os.path.join(dev_d, "sda4"), "GL_DATA")
make_fat32(os.path.join(dev_d, "sdb1"), "CMUBOOT")
make_ext4(os.path.join(dev_d, "sdb2"), "GL_SYS_A")
make_ext4(os.path.join(dev_d, "sdb3"), "GL_SYS_B")
make_ext4(os.path.join(dev_d, "sdb4"), "GL_DATA")
make_ext4(os.path.join(dev_d, "sdc1"), "FLAC_LIB")

# Case E (P0-2): ONLY internal mmcblk0* present -> MUST discover NOTHING!
dev_e = os.path.join(root, "dev_e")
os.makedirs(dev_e)
make_fat32(os.path.join(dev_e, "mmcblk0p1"), "CMUBOOT")
make_ext4(os.path.join(dev_e, "mmcblk0p2"), "GL_SYS_A")
make_ext4(os.path.join(dev_e, "mmcblk0p4"), "GL_DATA")
PYEOF

run_disc() {
    local d="$1"
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; discover_storage_partitions '${d}'; printf '%s|%s|%s|%s|%s|%s|%s\n' \"\$(basename \"\${GL_BOOT_DEV:-none}\")\" \"\${GL_BOOT_DISK:-none}\" \"\$(basename \"\${GL_SYS_A_DEV:-none}\")\" \"\$(basename \"\${GL_SYS_B_DEV:-none}\")\" \"\$(basename \"\${GL_DATA_DEV:-none}\")\" \"\$(basename \"\${GL_USB_MEDIA_DEV:-none}\")\" \"\${GL_USB_MEDIA_FSTYPE:-none}\""
}

assert_eq "$(run_disc "${TMP_ROOT}/dev_a")" "sda1|sda|sda2|sda3|sda4|sdb1|vfat" "Case A: SD=sda (NUL-stopped ext4 label), Music USB=sdb1 (vfat), mmcblk0/1/mtd ignored"
assert_eq "$(run_disc "${TMP_ROOT}/dev_b")" "sdb1|sdb|sdb2|sdb3|sdb4|sda1|vfat" "Case B: Music USB=sda1 first, SD=sdb1..4 second"
assert_eq "$(run_disc "${TMP_ROOT}/dev_c")" "sda1|sda|sda2|sda3|sda4|none|none" "Case C: No USB music stick -> CMUBOOT never mounted on /mnt/usb"
assert_eq "$(run_disc "${TMP_ROOT}/dev_d")" "sda1|sda|sda2|sda3|sda4|sdc1|ext4" "Case D (P2-3): Two Greenlight SD cards stay bound to sda; USB music=sdc1 (ext4)"
assert_eq "$(run_disc "${TMP_ROOT}/dev_e")" "none|none|none|none|none|none|none" "Case E (P0-2): Internal mmcblk0* strictly ignored even when labeled CMUBOOT/GL_SYS_A"

for bad_dev in /dev/mmcblk0 /dev/mmcblk0p1 /dev/mmcblk1p1 /dev/mtdblock0; do
    if sh -c ". '${INIT_DIR}/lib-runtime.sh'; disk_name_of_part \"\$1\" >/dev/null" -- "$bad_dev"; then
        fail "P0-2: disk_name_of_part must reject $bad_dev"
    else
        pass "P0-2: disk_name_of_part rejects $bad_dev"
    fi
done

# #41 P0-2: is_ext4_mount rejects FAT32 USB sticks shadowing /mnt/data and verifies expected dev
MOUNTS_VFAT="${TMP_ROOT}/mounts-vfat"
MOUNTS_EXT4="${TMP_ROOT}/mounts-ext4"
printf '/dev/sdb1 /mnt/data vfat rw,relatime 0 0\n' > "$MOUNTS_VFAT"
printf '/dev/sda4 /mnt/data ext4 rw,noatime 0 0\n' > "$MOUNTS_EXT4"
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; is_ext4_mount /mnt/data '' '${MOUNTS_VFAT}'"; then
    fail "#41 P0-2: is_ext4_mount must reject vfat mount at /mnt/data"
else
    pass "#41 P0-2: is_ext4_mount rejects vfat USB stick shadowing /mnt/data"
fi
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; is_ext4_mount /mnt/data /dev/sda4 '${MOUNTS_EXT4}'"; then
    pass "#41 P0-2: is_ext4_mount accepts matching ext4 GL_DATA mount"
else
    fail "#41 P0-2: is_ext4_mount failed to accept matching ext4 mount"
fi
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; is_ext4_mount /mnt/data /dev/sdb4 '${MOUNTS_EXT4}'"; then
    fail "#41 P0-2: is_ext4_mount must reject mismatched block device"
else
    pass "#41 P0-2: is_ext4_mount rejects mismatched block device"
fi

# ---------------------------------------------------------------------------
# 6. link_sysroot_overlay Non-Destructive RO Linking (including P0-1 recursion isolation!)
# ---------------------------------------------------------------------------
echo "[6/14] link_sysroot_overlay non-destructive RO linking & P0-1 recursion isolation"
SYS_MOCK="${TMP_ROOT}/mnt_sys"
ROOT_MOCK="${TMP_ROOT}/mock_root"
mkdir -p "${SYS_MOCK}"/{usr/bin,usr/libexec/bluetooth,usr/share/alsa,usr/share/udhcpc,usr/lib/arm-linux-gnueabihf,lib/arm-linux-gnueabihf,etc/ssl/certs}
mkdir -p "${ROOT_MOCK}"/{usr/lib/arm-linux-gnueabihf,lib/arm-linux-gnueabihf,etc}
printf 'vpu-bin\n' > "${SYS_MOCK}/usr/bin/greenlight-vpu"
printf 'bluez-bin\n' > "${SYS_MOCK}/usr/libexec/bluetooth/bluetoothd"
printf 'alsa-cfg\n' > "${SYS_MOCK}/usr/share/alsa/alsa.conf"
printf '#!/bin/sh\nexit 0\n' > "${SYS_MOCK}/usr/share/udhcpc/default.script"
printf 'pem-ca-bundle\n' > "${SYS_MOCK}/etc/ssl/certs/ca-certificates.crt"
printf 'sysroot-libc\n' > "${SYS_MOCK}/lib/arm-linux-gnueabihf/libc.so.6"
printf 'openh264-lib\n' > "${SYS_MOCK}/lib/arm-linux-gnueabihf/libopenh264.so.7"
printf 'sub-lib\n' > "${SYS_MOCK}/usr/lib/arm-linux-gnueabihf/libsub.so"
printf 'zzz-sibling\n' > "${SYS_MOCK}/usr/lib/libzzz_sibling.so"
printf 'ld-sibling\n' > "${SYS_MOCK}/lib/ld-linux-armhf.so.3"
printf 'tampered-passwd\n' > "${SYS_MOCK}/etc/passwd"
printf 'initramfs-libc\n' > "${ROOT_MOCK}/lib/arm-linux-gnueabihf/libc.so.6"
printf 'initramfs-usr-libc\n' > "${ROOT_MOCK}/usr/lib/arm-linux-gnueabihf/libc.so.6"
printf 'initramfs-passwd\n' > "${ROOT_MOCK}/etc/passwd"

sh -c ". '${INIT_DIR}/lib-runtime.sh'; link_sysroot_overlay '${SYS_MOCK}' '${ROOT_MOCK}'"
assert_eq "$(cat "${ROOT_MOCK}/usr/bin/greenlight-vpu")" "vpu-bin" "links usr/bin/greenlight-vpu"
assert_eq "$(cat "${ROOT_MOCK}/usr/libexec/bluetooth/bluetoothd")" "bluez-bin" "links usr/libexec/bluetooth/bluetoothd"
assert_eq "$(cat "${ROOT_MOCK}/usr/share/alsa/alsa.conf")" "alsa-cfg" "links usr/share/alsa/alsa.conf"
assert_eq "$(cat "${ROOT_MOCK}/lib/arm-linux-gnueabihf/libopenh264.so.7")" "openh264-lib" "links missing shared library"
assert_eq "$(cat "${ROOT_MOCK}/lib/arm-linux-gnueabihf/libc.so.6")" "initramfs-libc" "preserves existing initramfs libc.so.6"
assert_eq "$(cat "${ROOT_MOCK}/etc/passwd")" "initramfs-passwd" "never overwrites /etc/passwd from sysroot"
# P0-1 exact regression assertions: siblings sorting AFTER shared subdir MUST land in parent dir!
assert_eq "$(cat "${ROOT_MOCK}/usr/lib/arm-linux-gnueabihf/libsub.so")" "sub-lib" "P0-1: links subdir libsub.so"
assert_eq "$(cat "${ROOT_MOCK}/usr/lib/libzzz_sibling.so")" "zzz-sibling" "P0-1: sibling libzzz_sibling.so lands in parent usr/lib/"
assert_eq "$(cat "${ROOT_MOCK}/lib/ld-linux-armhf.so.3")" "ld-sibling" "P0-1: sibling ld-linux-armhf.so.3 lands in parent lib/"
if [ ! -e "${ROOT_MOCK}/usr/lib/arm-linux-gnueabihf/libzzz_sibling.so" ] && [ ! -L "${ROOT_MOCK}/usr/lib/arm-linux-gnueabihf/libzzz_sibling.so" ]; then
    pass "P0-1: sibling libzzz_sibling.so NOT misplaced inside arm-linux-gnueabihf/"
else
    fail "P0-1: sibling libzzz_sibling.so was misplaced inside arm-linux-gnueabihf/"
fi
# Issue #4 P1-2 & P1-3: ca-certificates.crt MUST be materialized as a regular non-symlink file (O_NOFOLLOW safe)
if [ -f "${ROOT_MOCK}/etc/ssl/certs/ca-certificates.crt" ] && [ ! -L "${ROOT_MOCK}/etc/ssl/certs/ca-certificates.crt" ]; then
    pass "P1-2: link_sysroot_overlay materializes /etc/ssl/certs/ca-certificates.crt as regular non-symlink file"
else
    fail "P1-2: /etc/ssl/certs/ca-certificates.crt missing or symlinked in overlay root"
fi
assert_eq "$(cat "${ROOT_MOCK}/etc/ssl/certs/ca-certificates.crt")" "pem-ca-bundle" "P1-2: ca-certificates.crt contents match sysroot"
assert_eq "$(cat "${ROOT_MOCK}/usr/share/udhcpc/default.script")" "$(printf '#!/bin/sh\nexit 0')" "P1-3: links /usr/share/udhcpc/default.script via usr/share"
# Issue #4 P1-2 adversarial: symlinked ca-certificates.crt in sysroot MUST NOT be copied
SYS_SYM_CA="${TMP_ROOT}/mnt_sys_sym_ca"
ROOT_SYM_CA="${TMP_ROOT}/mock_root_sym_ca"
mkdir -p "${SYS_SYM_CA}/etc/ssl/certs" "${ROOT_SYM_CA}"
ln -s /etc/hosts "${SYS_SYM_CA}/etc/ssl/certs/ca-certificates.crt"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; link_sysroot_overlay '${SYS_SYM_CA}' '${ROOT_SYM_CA}'"
if [ ! -e "${ROOT_SYM_CA}/etc/ssl/certs/ca-certificates.crt" ] && [ ! -L "${ROOT_SYM_CA}/etc/ssl/certs/ca-certificates.crt" ]; then
    pass "P1-2: symlinked ca-certificates.crt in sysroot is rejected fail-closed"
else
    fail "P1-2: symlinked ca-certificates.crt was copied into target root"
fi

# Issue #4 Real-Silicon 0.486 s USB/SD Rail-Drop Survival: RAM-staged postdrive-sta.manifest
SYS_STA="${TMP_ROOT}/mnt_sys_postdrive_sta"
ROOT_STA="${TMP_ROOT}/mock_root_postdrive_sta"
mkdir -p "${SYS_STA}"/{usr/sbin,usr/bin,usr/lib/arm-linux-gnueabihf/xtables,usr/share/udhcpc,lib/arm-linux-gnueabihf,etc/ssl/certs,etc/greenlight}
mkdir -p "${ROOT_STA}"/{lib/arm-linux-gnueabihf,etc}
printf 'initramfs-libc\n' > "${ROOT_STA}/lib/arm-linux-gnueabihf/libc.so.6"
printf 'initramfs-passwd\n' > "${ROOT_STA}/etc/passwd"
printf '#!/bin/sh\necho wpa\n' > "${SYS_STA}/usr/sbin/wpa_supplicant" && chmod 755 "${SYS_STA}/usr/sbin/wpa_supplicant"
printf '#!/bin/sh\necho curl\n' > "${SYS_STA}/usr/bin/curl" && chmod 755 "${SYS_STA}/usr/bin/curl"
printf '#!/bin/sh\necho iw\n' > "${SYS_STA}/usr/bin/iw" && chmod 755 "${SYS_STA}/usr/bin/iw"
printf '#!/bin/sh\necho hostapd\n' > "${SYS_STA}/usr/sbin/hostapd" && chmod 755 "${SYS_STA}/usr/sbin/hostapd"
printf '#!/bin/sh\necho xtables\n' > "${SYS_STA}/usr/sbin/xtables-nft-multi" && chmod 755 "${SYS_STA}/usr/sbin/xtables-nft-multi"
ln -s xtables-nft-multi "${SYS_STA}/usr/sbin/iptables"
printf 'xt-conntrack\n' > "${SYS_STA}/usr/lib/arm-linux-gnueabihf/xtables/libxt_conntrack.so" && chmod 755 "${SYS_STA}/usr/lib/arm-linux-gnueabihf/xtables/libxt_conntrack.so"
printf 'libcurl-so\n' > "${SYS_STA}/lib/arm-linux-gnueabihf/libcurl.so.4" && chmod 755 "${SYS_STA}/lib/arm-linux-gnueabihf/libcurl.so.4"
printf 'libnss-dns-so\n' > "${SYS_STA}/lib/arm-linux-gnueabihf/libnss_dns.so.2" && chmod 755 "${SYS_STA}/lib/arm-linux-gnueabihf/libnss_dns.so.2"
printf 'sysroot-libc\n' > "${SYS_STA}/lib/arm-linux-gnueabihf/libc.so.6" && chmod 755 "${SYS_STA}/lib/arm-linux-gnueabihf/libc.so.6"
printf '#!/bin/sh\nexit 0\n' > "${SYS_STA}/usr/share/udhcpc/default.script" && chmod 755 "${SYS_STA}/usr/share/udhcpc/default.script"
printf 'ca-bundle-pem\n' > "${SYS_STA}/etc/ssl/certs/ca-certificates.crt" && chmod 644 "${SYS_STA}/etc/ssl/certs/ca-certificates.crt"
printf 'non-sta-vpu\n' > "${SYS_STA}/usr/bin/greenlight-vpu" && chmod 755 "${SYS_STA}/usr/bin/greenlight-vpu"
printf 'evil-passwd\n' > "${SYS_STA}/etc/passwd"
ln -s /etc/hosts "${SYS_STA}/usr/bin/sym-evil"
cat > "${SYS_STA}/etc/greenlight/postdrive-sta.manifest" << 'EOF'
# Test manifest including valid STA entries AND adversarial lines that MUST be rejected!
F usr/sbin/wpa_supplicant
F usr/bin/curl
F usr/bin/iw
F usr/sbin/hostapd
F usr/sbin/xtables-nft-multi
L usr/sbin/iptables xtables-nft-multi
F usr/lib/arm-linux-gnueabihf/xtables/libxt_conntrack.so
F lib/arm-linux-gnueabihf/libcurl.so.4
F lib/arm-linux-gnueabihf/libnss_dns.so.2
F lib/arm-linux-gnueabihf/libc.so.6
F usr/share/udhcpc/default.script
F etc/ssl/certs/ca-certificates.crt
F ../escape
F /etc/passwd
F etc/passwd
F usr/bin/sym-evil
F usr/bin/*
L usr/sbin/badlink ../mnt/sys/evil
L usr/sbin/badabs /etc/passwd
EOF

sh -c ". '${INIT_DIR}/lib-runtime.sh'; link_sysroot_overlay '${SYS_STA}' '${ROOT_STA}'"
# Simulate exact Mazda Gen-1 +0.486 s ACC-OFF USB/SD rail drop: /mnt/sys vanishes completely!
rm -rf "${SYS_STA}"

for ram_f in \
    usr/sbin/wpa_supplicant \
    usr/bin/curl \
    usr/bin/iw \
    usr/sbin/hostapd \
    usr/sbin/xtables-nft-multi \
    usr/lib/arm-linux-gnueabihf/xtables/libxt_conntrack.so \
    lib/arm-linux-gnueabihf/libcurl.so.4 \
    lib/arm-linux-gnueabihf/libnss_dns.so.2 \
    usr/share/udhcpc/default.script \
    etc/ssl/certs/ca-certificates.crt; do
    if [ -f "${ROOT_STA}/${ram_f}" ] && [ ! -L "${ROOT_STA}/${ram_f}" ]; then
        pass "Issue #4 RAM-stage: ${ram_f} survives /mnt/sys disappearance as real RAM file"
    else
        fail "Issue #4 RAM-stage: ${ram_f} missing or symlinked after /mnt/sys drop"
    fi
done
if [ -x "${ROOT_STA}/usr/sbin/wpa_supplicant" ] && [ -x "${ROOT_STA}/usr/bin/iw" ] && [ -x "${ROOT_STA}/usr/sbin/hostapd" ] && [ -x "${ROOT_STA}/usr/sbin/iptables" ] && [ "$(readlink "${ROOT_STA}/usr/sbin/iptables")" = "xtables-nft-multi" ]; then
    pass "Issue #4 RAM-stage: executable bits (wpa_supplicant/iw/hostapd/iptables) & relative RAM symlink survive rail drop"
else
    fail "Issue #4 RAM-stage: executable bit or relative symlink broken after rail drop"
fi
assert_eq "$(cat "${ROOT_STA}/lib/arm-linux-gnueabihf/libc.so.6")" "initramfs-libc" "Issue #4 RAM-stage: preserves initramfs libc.so.6"
assert_eq "$(cat "${ROOT_STA}/etc/passwd")" "initramfs-passwd" "Issue #4 RAM-stage: rejects manifest etc/passwd overwrite"
if [ ! -e "${ROOT_STA}/usr/bin/greenlight-vpu" ]; then
    pass "Issue #4 RAM-stage: non-STA binary remained symlink to /mnt/sys (zero unnecessary RAM bloat)"
else
    fail "Issue #4 RAM-stage: non-STA binary unexpectedly copied into RAM"
fi
if [ ! -e "${ROOT_STA}/usr/sbin/badlink" ] && [ ! -L "${ROOT_STA}/usr/sbin/badlink" ] \
    && [ ! -e "${ROOT_STA}/usr/sbin/badabs" ] && [ ! -L "${ROOT_STA}/usr/sbin/badabs" ] \
    && [ ! -f "${ROOT_STA}/usr/bin/sym-evil" ]; then
    pass "Issue #4 RAM-stage: adversarial traversal, symlinked source, glob & cross-dir L entries rejected"
else
    fail "Issue #4 RAM-stage: adversarial manifest entry was not rejected"
fi

# Adversarial: symlinked postdrive-sta.manifest MUST be rejected fail-closed
SYS_SYM_MAN="${TMP_ROOT}/mnt_sys_sym_man"
ROOT_SYM_MAN="${TMP_ROOT}/mock_root_sym_man"
mkdir -p "${SYS_SYM_MAN}/etc/greenlight" "${SYS_SYM_MAN}/usr/bin" "${ROOT_SYM_MAN}"
printf 'real-curl\n' > "${SYS_SYM_MAN}/usr/bin/curl"
printf 'F usr/bin/curl\n' > "${TMP_ROOT}/outside.manifest"
ln -s "${TMP_ROOT}/outside.manifest" "${SYS_SYM_MAN}/etc/greenlight/postdrive-sta.manifest"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; link_sysroot_overlay '${SYS_SYM_MAN}' '${ROOT_SYM_MAN}'"
rm -rf "${SYS_SYM_MAN}"
if [ ! -e "${ROOT_SYM_MAN}/usr/bin/curl" ]; then
    pass "Issue #4 RAM-stage: symlinked postdrive-sta.manifest rejected fail-closed"
else
    fail "Issue #4 RAM-stage: symlinked postdrive-sta.manifest was followed"
fi

# ---------------------------------------------------------------------------
# 7. Real End-to-End settle-boot.sh + Real greenlight-boot Integration
# ---------------------------------------------------------------------------
echo "[7/14] Real greenlight-boot settle gating & atomic state reset"
BOOT_BIN="${CARGO_TARGET_DIR:-${REPO_DIR}/target}/debug/greenlight-boot"
if [ ! -x "$BOOT_BIN" ]; then
    cargo build --manifest-path "${REPO_DIR}/Cargo.toml" -p greenlight-boot --quiet
fi

ART_MOCK="${TMP_ROOT}/artifacts"
CMUBOOT_MOCK="${TMP_ROOT}/cmuboot"
mkdir -p "$ART_MOCK" "$CMUBOOT_MOCK"
python3 - "$ART_MOCK" << 'PYEOF'
import gzip, os, struct, sys
d = sys.argv[1]
# Valid ELF32 ARM header for oc_kexec_jump-hw11.ko
elf = bytearray(64)
elf[0:4] = b"\x7fELF"
elf[4] = 1  # ELFCLASS32
elf[5] = 1  # ELFDATA2LSB
struct.pack_into("<HH", elf, 16, 1, 40)  # ET_REL, EM_ARM
with open(os.path.join(d, "oc_kexec_jump-hw11.ko"), "wb") as f:
    f.write(elf)
# Valid ARM zImage magic (0x016f2818 at offset 36, >= 4096 bytes)
zimg = bytearray(4096)
struct.pack_into("<III", zimg, 36, 0x016F2818, 0, len(zimg))
with open(os.path.join(d, "zImage-7.3.7-greenlight-hw11"), "wb") as f:
    f.write(zimg)
# Valid FDT header (0xd00dfeed + totalsize)
dtb = bytearray(64)
struct.pack_into(">II", dtb, 0, 0xD00DFEED, len(dtb))
with open(os.path.join(d, "imx6q-mazda-cmu.dtb"), "wb") as f:
    f.write(dtb)
# Valid gzip initramfs
with gzip.open(os.path.join(d, "initramfs-hw11.cpio.gz"), "wb") as f:
    f.write(b"070701" + b"0" * 104 + b"TRAILER!!!\x00")
PYEOF

"$BOOT_BIN" pack --artifact-dir "$ART_MOCK" --out-dir "$CMUBOOT_MOCK" --max-unsettled-boots 2 >/dev/null
# Simulate an unsettled boot (boot 1 decremented 2 -> 1 before kexec)
MANIFEST_SHA="$(grep '^manifest_sha256=' "${CMUBOOT_MOCK}/cmu-boot.state" | cut -d= -f2)"
cat > "${CMUBOOT_MOCK}/cmu-boot.state" << EOF
schema=1
status=unsettled
remaining_attempts=1
max_attempts=2
boot_count=1
manifest_sha256=${MANIFEST_SHA}
EOF

HEALTH_MOCK="${TMP_ROOT}/run/healthy"
SETTLED_MOCK="${TMP_ROOT}/run/settled"
mkdir -p "${TMP_ROOT}/run"

# 7a: Unhealthy (missing stamp) MUST refuse settle and leave remaining_attempts=1
if GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=1 GL_BOOT_BIN="$BOOT_BIN" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null 2>&1; then
    fail "settle-boot.sh must fail when health marker is missing"
else
    pass "settle-boot.sh refuses settle when daemon is unhealthy"
fi
assert_eq "$(grep '^remaining_attempts=' "${CMUBOOT_MOCK}/cmu-boot.state")" "remaining_attempts=1" "unhealthy boot leaves remaining_attempts=1"

# 7b: Symlink health stamp MUST fail closed
printf 'status=healthy\n' > "${TMP_ROOT}/decoy-healthy"
ln -s "${TMP_ROOT}/decoy-healthy" "$HEALTH_MOCK"
if GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=1 GL_BOOT_BIN="$BOOT_BIN" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null 2>&1; then
    fail "settle-boot.sh must reject symlinked health marker"
else
    pass "settle-boot.sh rejects symlinked health marker"
fi
rm -f "$HEALTH_MOCK"

# 7c: Legitimate regular health file -> real greenlight-boot settle succeeds & resets attempts to 2!
printf 'status=healthy\nmode=kodo_gles2\nvip_acks=3\nwdi_kicks=2\n' > "$HEALTH_MOCK"
if GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 GL_BOOT_BIN="$BOOT_BIN" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    pass "settle-boot.sh invokes real greenlight-boot settle when healthy"
else
    fail "settle-boot.sh failed on healthy daemon"
fi
assert_eq "$(grep '^status=' "${CMUBOOT_MOCK}/cmu-boot.state")" "status=settled" "cmu-boot.state status reset to settled"
assert_eq "$(grep '^remaining_attempts=' "${CMUBOOT_MOCK}/cmu-boot.state")" "remaining_attempts=2" "cmu-boot.state remaining_attempts restored to 2"
assert_eq "$(grep '^boot_count=' "${CMUBOOT_MOCK}/cmu-boot.state")" "boot_count=1" "cmu-boot.state preserves boot_count=1"

# 7d (#41 / #45 / P0-2): settle-boot.sh refreshes CMUBOOT/greenlight-vault.bin atomically and fail-closed
VAULT_LOG="${TMP_ROOT}/vault-pack-calls.log"
VAULT_DATA_MOCK="${TMP_ROOT}/vault-data-mock"
mkdir -p "${VAULT_DATA_MOCK}/vaults"
printf 'MyCarSecretKey2026!\n' > "${VAULT_DATA_MOCK}/wifi_psk"
printf 'mock-bluez-vault\n' > "${VAULT_DATA_MOCK}/vaults/bluez.vault"
cat > "${TMP_ROOT}/mock-boot-vault.sh" << EOF
#!/bin/sh
echo "\$*" >> "$VAULT_LOG"
if [ "\$1" = "vault-pack" ]; then
    out=""
    while [ \$# -gt 0 ]; do
        if [ "\$1" = "--out" ]; then out="\$2"; shift 2; continue; fi
        shift
    done
    sz="\${MOCK_VAULT_BYTES:-100}"
    if [ -n "\$out" ]; then
        dd if=/dev/zero bs=1 count="\$sz" of="\$out" 2>/dev/null
    fi
fi
exit 0
EOF
chmod +x "${TMP_ROOT}/mock-boot-vault.sh"
rm -f "${CMUBOOT_MOCK}/greenlight-vault.bin" "${CMUBOOT_MOCK}/.greenlight-vault.bin.tmp"
if MOCK_VAULT_BYTES=100 GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 \
    GL_BOOT_BIN="${TMP_ROOT}/mock-boot-vault.sh" GL_VAULT_DATA_DIR="$VAULT_DATA_MOCK" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    v_written_sz=$(wc -c < "${CMUBOOT_MOCK}/greenlight-vault.bin" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
    if grep -Fq "vault-pack --data-dir ${VAULT_DATA_MOCK} --out ${CMUBOOT_MOCK}/.greenlight-vault.bin.tmp" "$VAULT_LOG" \
        && [ "$v_written_sz" = "100" ] && [ ! -e "${CMUBOOT_MOCK}/.greenlight-vault.bin.tmp" ]; then
        pass "#41/#45: settle-boot.sh atomically refreshes CMUBOOT/greenlight-vault.bin via tmp->mv"
    else
        fail "#41/#45: settle-boot.sh vault-pack mismatch (sz=${v_written_sz}): $(cat "$VAULT_LOG")"
    fi
else
    fail "#41/#45: settle-boot.sh failed with mock vault-pack"
fi

# 7d-2 (P0-2): 44 B empty/TZ-only vault MUST NOT clobber an existing populated greenlight-vault.bin!
dd if=/dev/zero bs=1 count=300 of="${CMUBOOT_MOCK}/greenlight-vault.bin" 2>/dev/null
if MOCK_VAULT_BYTES=44 GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 \
    GL_BOOT_BIN="${TMP_ROOT}/mock-boot-vault.sh" GL_VAULT_DATA_DIR="$VAULT_DATA_MOCK" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    v_kept_sz=$(wc -c < "${CMUBOOT_MOCK}/greenlight-vault.bin" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
    if [ "$v_kept_sz" = "300" ] && [ ! -e "${CMUBOOT_MOCK}/.greenlight-vault.bin.tmp" ]; then
        pass "#41 P0-2: degenerate 44 B vault rejected without clobbering existing 300 B vault"
    else
        fail "#41 P0-2: 44 B vault clobbered existing vault (sz=${v_kept_sz})"
    fi
else
    fail "#41 P0-2: settle-boot.sh failed on 44 B vault rejection test"
fi

# 7d-3 (P0-2): existing >256 B vault must NOT be downgraded to <=128 B stub when BlueZ/HomeKit vaults absent
rm -f "${VAULT_DATA_MOCK}/vaults/bluez.vault"
if MOCK_VAULT_BYTES=64 GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 \
    GL_BOOT_BIN="${TMP_ROOT}/mock-boot-vault.sh" GL_VAULT_DATA_DIR="$VAULT_DATA_MOCK" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    v_kept_sz=$(wc -c < "${CMUBOOT_MOCK}/greenlight-vault.bin" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
    assert_eq "$v_kept_sz" "300" "#41 P0-2: populated vault preserved when pairings absent and new pack <=128 B"
else
    fail "#41 P0-2: settle-boot.sh failed on downgrade protection test"
fi

# 7d-4 (P0-2): non-ext4 /mnt/data (FAT32 USB stick) skips vault-pack cleanly
: > "$VAULT_LOG"
printf 'mock-bluez-vault\n' > "${VAULT_DATA_MOCK}/vaults/bluez.vault"
if MOCK_VAULT_BYTES=400 GL_VAULT_CHECK_EXT4=1 GL_MOUNTS_FILE="$MOUNTS_VFAT" \
    GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 \
    GL_BOOT_BIN="${TMP_ROOT}/mock-boot-vault.sh" GL_VAULT_DATA_DIR="$VAULT_DATA_MOCK" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    if ! grep -Fq "vault-pack" "$VAULT_LOG"; then
        pass "#41 P0-2: settle-boot.sh skips vault-pack when /mnt/data is vfat (USB stick)"
    else
        fail "#41 P0-2: settle-boot.sh ran vault-pack against vfat /mnt/data!"
    fi
else
    fail "#41 P0-2: settle-boot.sh failed on vfat /mnt/data skip test"
fi

# 7d-5 (P0-2): empty data dir (settings.glp only, no PSK/pairings/vaults) skips vault-pack
VAULT_EMPTY_MOCK="${TMP_ROOT}/vault-empty-mock"
mkdir -p "$VAULT_EMPTY_MOCK"
printf 'settings-only\n' > "${VAULT_EMPTY_MOCK}/settings.glp"
: > "$VAULT_LOG"
if MOCK_VAULT_BYTES=400 GL_HEALTH_FILE="$HEALTH_MOCK" GL_SETTLED_STAMP="$SETTLED_MOCK" GL_SETTLE_TIMEOUT_S=2 \
    GL_BOOT_BIN="${TMP_ROOT}/mock-boot-vault.sh" GL_VAULT_DATA_DIR="$VAULT_EMPTY_MOCK" \
    sh "${INIT_DIR}/settle-boot.sh" --dir-mode "$CMUBOOT_MOCK" >/dev/null; then
    if ! grep -Fq "vault-pack" "$VAULT_LOG"; then
        pass "#41 P0-2: settle-boot.sh skips vault-pack when GL_DATA lacks credential/pairing files"
    else
        fail "#41 P0-2: settle-boot.sh ran vault-pack on empty GL_DATA!"
    fi
else
    fail "#41 P0-2: settle-boot.sh failed on empty GL_DATA skip test"
fi

# ---------------------------------------------------------------------------
# 8. supervise.sh Crash-Restart, Log Rotation & Clean SIGTERM
# ---------------------------------------------------------------------------
echo "[8/14] supervise.sh crash-restart, bounded log rotation & SIGTERM"
SUP_RUN="${TMP_ROOT}/sup-run"
SUP_LOG="${TMP_ROOT}/sup.log"
CRASH_COUNT="${TMP_ROOT}/crash-count"
cat > "${TMP_ROOT}/crasher.sh" << 'EOF'
#!/bin/sh
c=0
[ -f "$1" ] && c=$(cat "$1")
c=$((c + 1))
echo "$c" > "$1"
echo "012345678901234567890123456789012345678901234567890123456789-run-$c"
exit 42
EOF
chmod +x "${TMP_ROOT}/crasher.sh"

GL_SUPERVISE_RUN_DIR="$SUP_RUN" GL_SUPERVISE_MAX_RESTARTS=2 GL_SUPERVISE_BACKOFF_MAX=1 \
    sh "${INIT_DIR}/supervise.sh" test-crash "$SUP_LOG" 64 -- "${TMP_ROOT}/crasher.sh" "$CRASH_COUNT"
assert_eq "$(cat "$CRASH_COUNT")" "2" "supervise.sh restarted crashing child twice"
if [ -f "${SUP_LOG}.prev" ]; then
    pass "supervise.sh rotated oversized log to .prev"
else
    fail "supervise.sh did not rotate log above max_log_bytes"
fi
if [ ! -e "${SUP_RUN}/test-crash.pid" ] && [ ! -e "${SUP_RUN}/supervise-test-crash.pid" ]; then
    pass "supervise.sh cleaned up PID files on exit"
else
    fail "supervise.sh left stale PID files"
fi

GL_SUPERVISE_RUN_DIR="$SUP_RUN" sh "${INIT_DIR}/supervise.sh" test-term "${TMP_ROOT}/term.log" 4096 -- sleep 30 &
SUP_PID=$!
for _ in 1 2 3 4 5 6 7 8 9 10; do
    [ -f "${SUP_RUN}/test-term.pid" ] && break
    sleep 0.1
done
CHILD_PID="$(cat "${SUP_RUN}/test-term.pid" 2>/dev/null || echo "")"
kill -TERM "$SUP_PID"
wait "$SUP_PID" || true
if [ -n "$CHILD_PID" ] && ! kill -0 "$CHILD_PID" 2>/dev/null; then
    pass "supervise.sh forwarded SIGTERM and terminated child cleanly"
else
    fail "supervise.sh did not terminate child PID '$CHILD_PID'"
fi

# ---------------------------------------------------------------------------
# 9. Cold-Boot WL1285Q BD_ADDR Programming via Native `greenlight-boot bt-addr` (#47/#50)
# ---------------------------------------------------------------------------
echo "[9/14] sync_bt_public_addr native greenlight-boot bt-addr wiring (cold, warm, wlan0-1 fallback)"

if "$BOOT_BIN" --help 2>&1 | grep -Fq "greenlight-boot bt-addr"; then
    pass "#47/#50: real greenlight-boot supports native bt-addr subcommand"
else
    fail "#47/#50: real greenlight-boot missing bt-addr subcommand"
fi

BT_ADDR_LOG="${TMP_ROOT}/bt-pubaddr-calls.log"
cat > "${TMP_ROOT}/mock-boot-btaddr.sh" << EOF
#!/bin/sh
echo "greenlight-boot \$*" >> "$BT_ADDR_LOG"
changed="\${MOCK_BT_CHANGED:-1}"
mac=""
for a in "\$@"; do mac="\$a"; done
echo "BT_ADDR_OK: index=0 addr=\$mac changed=\$changed"
exit 0
EOF
chmod +x "${TMP_ROOT}/mock-boot-btaddr.sh"

# Cold boot (changed=1, bonded BlueZ adapter dir): emits BT_ADDR_OK + BT_BDADDR_PROGRAMMED under </dev/null
: > "$BT_ADDR_LOG"
sync_out="$(MOCK_BT_CHANGED=1 GL_BOOT_BIN="${TMP_ROOT}/mock-boot-btaddr.sh" GL_BT_TEST_NO_SLEEP=1 \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; sync_bt_public_addr '${BLUEZ_MOCK}' '${WLAN_ADDR_MOCK}'" </dev/null)"
if printf '%s\n' "$sync_out" | grep -Fq "BT_ADDR_OK: index=0 addr=11:22:33:44:55:66 changed=1" \
    && printf '%s\n' "$sync_out" | grep -Fq "BT_BDADDR_PROGRAMMED: hci0 addr=11:22:33:44:55:66 target=11:22:33:44:55:66" \
    && grep -Fq "greenlight-boot bt-addr --index 0 --timeout-ms 3000 11:22:33:44:55:66" "$BT_ADDR_LOG"; then
    pass "#47/#50: cold boot invokes greenlight-boot bt-addr with bonded adapter MAC and emits BT_BDADDR_PROGRAMMED"
else
    fail "#47/#50: unexpected cold bt-addr output='$sync_out' log='$(cat "$BT_ADDR_LOG")'"
fi

# Warm boot (changed=0): single call, emits BT_ADDR_OK only (no redundant BT_BDADDR_PROGRAMMED)
: > "$BT_ADDR_LOG"
warm_out="$(MOCK_BT_CHANGED=0 GL_BOOT_BIN="${TMP_ROOT}/mock-boot-btaddr.sh" GL_BT_TEST_NO_SLEEP=1 \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; sync_bt_public_addr '${BLUEZ_MOCK}' '${WLAN_ADDR_MOCK}'" </dev/null)"
if printf '%s\n' "$warm_out" | grep -Fq "BT_ADDR_OK: index=0 addr=11:22:33:44:55:66 changed=0" \
    && ! printf '%s\n' "$warm_out" | grep -Fq "BT_BDADDR_PROGRAMMED"; then
    pass "#47/#50: warm boot matching BD_ADDR completes in single bt-addr call (changed=0)"
else
    fail "#47/#50: unexpected warm bt-addr output='$warm_out' log='$(cat "$BT_ADDR_LOG")'"
fi

# Empty BlueZ dir fallback: derives LAA wlan0 MAC - 1 (0E:D9:C1:8D:89:37) and passes to bt-addr
: > "$BT_ADDR_LOG"
fb_out="$(MOCK_BT_CHANGED=1 GL_BOOT_BIN="${TMP_ROOT}/mock-boot-btaddr.sh" GL_BT_TEST_NO_SLEEP=1 \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; sync_bt_public_addr '${TMP_ROOT}/empty-bluez' '${WLAN_ADDR_MOCK}'" </dev/null)"
if grep -Fq "greenlight-boot bt-addr --index 0 --timeout-ms 3000 0E:D9:C1:8D:89:37" "$BT_ADDR_LOG" \
    && printf '%s\n' "$fb_out" | grep -Fq "BT_BDADDR_PROGRAMMED: hci0 addr=0E:D9:C1:8D:89:37 target=0E:D9:C1:8D:89:37"; then
    pass "#47/#50/Drive #2: empty BlueZ fallback passes dual-boot-isolated LAA wlan0 MAC - 1 to native greenlight-boot bt-addr"
else
    fail "#47/#50/Drive #2: unexpected LAA wlan0-1 fallback output='$fb_out' log='$(cat "$BT_ADDR_LOG")'"
fi

# ---------------------------------------------------------------------------
# 10. Carrier Hook Reversible Install / Fallback / Factory Uninstall (P1-2 & P1-3)
# ---------------------------------------------------------------------------
echo "[10/14] Carrier hook install, Pull-SD-to-Stock, noexec/fmask & byte-identical uninstall"
CMU_MOCK="${TMP_ROOT}/stock-cmu"
mkdir -p "${CMU_MOCK}/jci/scripts"
printf '#!/bin/sh\necho stock-stage1\nexit 0\n' > "${CMU_MOCK}/jci/scripts/stage_1.sh"
chmod 755 "${CMU_MOCK}/jci/scripts/stage_1.sh"
ORIG_SHA="$(sha256_file "${CMU_MOCK}/jci/scripts/stage_1.sh")"

sh "${HOOK_DIR}/install-carrier-hook.sh" --root "$CMU_MOCK" >/dev/null
# Idempotent re-install must not duplicate hook block
sh "${HOOK_DIR}/install-carrier-hook.sh" --root "$CMU_MOCK" >/dev/null
marker_hits="$(grep -c '^# BEGIN GREENLIGHT CARRIER HOOK$' "${CMU_MOCK}/jci/scripts/stage_1.sh")"
assert_eq "$marker_hits" "1" "install-carrier-hook.sh is idempotent"

# P1-3: Hook block must be inserted BEFORE trailing `exit 0` (right after shebang)
hook_line="$(grep -n '^# BEGIN GREENLIGHT CARRIER HOOK$' "${CMU_MOCK}/jci/scripts/stage_1.sh" | cut -d: -f1)"
exit_line="$(grep -n '^exit 0$' "${CMU_MOCK}/jci/scripts/stage_1.sh" | cut -d: -f1)"
if [ "$hook_line" -lt "$exit_line" ]; then
    pass "P1-3: carrier hook inserted before trailing exit 0 (line $hook_line < $exit_line)"
else
    fail "P1-3: carrier hook shadowed by trailing exit 0 (line $hook_line >= $exit_line)"
fi

# P1-3: Missing/removed hook script must NOT make stage_1.sh return non-zero
if sh "${CMU_MOCK}/jci/scripts/stage_1.sh" >/dev/null 2>&1; then
    pass "P1-3: stage_1.sh exits 0 cleanly even when /jci/scripts/greenlight-carrier-hook.sh is absent on host"
else
    fail "P1-3: stage_1.sh exited non-zero when hook binary missing"
fi

# P1-2: Verify carrier hook scans 3-slot USB hub (/dev/sdc1)
if grep -Fq '/dev/sdc1' "${CMU_MOCK}/jci/scripts/greenlight-carrier-hook.sh"; then
    pass "P1-2: carrier hook probes /dev/sdc1 (3-slot USB hub)"
else
    fail "P1-2: carrier hook missing /dev/sdc1 scan"
fi

# Pull-SD-to-Stock fallback: absent SD exits 0 cleanly
if GL_HOOK_MOUNT_CANDIDATES="${TMP_ROOT}/no-sd" GL_HOOK_SKIP_DEV_SCAN=1 \
    sh "${CMU_MOCK}/jci/scripts/greenlight-carrier-hook.sh"; then
    pass "carrier hook falls through cleanly (exit 0) when SD absent"
else
    fail "carrier hook returned non-zero when SD absent"
fi

# P1-2: Non-executable (fmask=0133 / noexec FAT32) greenlight-boot is staged to 0700 tmp, executed, & cleaned up
REV_BOOT="${TMP_ROOT}/rev-cmuboot"
HOOK_TMP="${TMP_ROOT}/hook-tmp"
HOOK_RAN="${TMP_ROOT}/hook-ran-marker"
mkdir -p "$REV_BOOT" "$HOOK_TMP"
printf 'schema = 1\n' > "${REV_BOOT}/cmu-boot.toml"
printf '#!/bin/sh\necho "ran:$*" > "%s"\nexit 13\n' "$HOOK_RAN" > "${REV_BOOT}/greenlight-boot"
chmod 644 "${REV_BOOT}/greenlight-boot"
if GL_HOOK_MOUNT_CANDIDATES="$REV_BOOT" GL_HOOK_TMP_DIR="$HOOK_TMP" GL_HOOK_SKIP_DEV_SCAN=1 GL_BOOT_STATE_FILE="${TMP_ROOT}/carrier-boot-state" \
    sh "${CMU_MOCK}/jci/scripts/greenlight-carrier-hook.sh"; then
    pass "P1-2: carrier hook stages non-+x binary to 0700 tmp and falls through (exit 0) on Reverse exit 13"
else
    fail "P1-2: carrier hook returned non-zero on non-+x Reverse deferral"
fi
if [ -f "$HOOK_RAN" ] && grep -Fq "boot --boot-dir ${REV_BOOT}" "$HOOK_RAN"; then
    pass "P1-2: staged non-+x greenlight-boot executed with exact --boot-dir"
else
    fail "P1-2: staged non-+x greenlight-boot did not execute"
fi
if [ -z "$(ls -A "$HOOK_TMP")" ]; then
    pass "P1-2: temporary 0700 staged binary cleaned up on fallthrough"
else
    fail "P1-2: temporary staged binary left behind in $HOOK_TMP"
fi

# Clean uninstall must restore exact factory SHA-256 and remove hook files
sh "${HOOK_DIR}/uninstall-carrier-hook.sh" --root "$CMU_MOCK" >/dev/null
AFTER_SHA="$(sha256_file "${CMU_MOCK}/jci/scripts/stage_1.sh")"
assert_eq "$AFTER_SHA" "$ORIG_SHA" "uninstall-carrier-hook.sh restores byte-identical factory stage_1.sh"
if [ ! -e "${CMU_MOCK}/jci/scripts/greenlight-carrier-hook.sh" ] && [ ! -e "${CMU_MOCK}/jci/scripts/stage_1.sh.greenlight-orig" ]; then
    pass "uninstall-carrier-hook.sh removes hook script and backup cleanly"
else
    fail "uninstall-carrier-hook.sh left residual files"
fi

# P1-3: Uninstall awk fallback (when .greenlight-orig missing) MUST preserve 0755 executable bit!
sh "${HOOK_DIR}/install-carrier-hook.sh" --root "$CMU_MOCK" >/dev/null
rm -f "${CMU_MOCK}/jci/scripts/stage_1.sh.greenlight-orig"
sh "${HOOK_DIR}/uninstall-carrier-hook.sh" --root "$CMU_MOCK" >/dev/null
if [ -x "${CMU_MOCK}/jci/scripts/stage_1.sh" ] && ! grep -Fq 'GREENLIGHT CARRIER HOOK' "${CMU_MOCK}/jci/scripts/stage_1.sh"; then
    pass "P1-3: uninstall awk fallback strips hook block AND preserves executable bit (0755)"
else
    fail "P1-3: uninstall awk fallback left stage_1.sh non-executable or unstripped"
fi

# ---------------------------------------------------------------------------
# 11. Phase 2 Gate 2A Cold Direct-IBC DTS, CONFIG_KEXEC=y & /init Safety Net (#46)
# ---------------------------------------------------------------------------
echo "[11/14] Direct-IBC cold DTS/Kconfig, gpio106/DO_WDI safety net, CMUBOOT vault & Mesa shader cache (#46)"
DTS_FILE="${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"
KFRAG_FILE="${REPO_DIR}/board/mazda-gen1/kernel.fragment"

if grep -Fq 'MX6QDL_PAD_EIM_D31__GPIO3_IO31' "$DTS_FILE" \
    && grep -Fq 'MX6QDL_PAD_KEY_ROW4__GPIO4_IO15' "$DTS_FILE" \
    && grep -Fq 'MX6QDL_PAD_CSI0_DATA_EN__GPIO5_IO20' "$DTS_FILE" \
    && grep -Fq 'MX6QDL_PAD_CSI0_DAT14__GPIO6_IO00' "$DTS_FILE" \
    && grep -Fq 'MX6QDL_PAD_DISP0_DAT12__GPIO5_IO06' "$DTS_FILE" \
    && grep -Fq 'power-supply = <&reg_lvds_ser>;' "$DTS_FILE" \
    && grep -Fq 'reset-gpios = <&gpio5 6 GPIO_ACTIVE_LOW>;' "$DTS_FILE" \
    && grep -Fq 'line-name = "DO_LVDS_MS";' "$DTS_FILE" \
    && ! grep -Eq '^[[:space:]]*&gpio4[[:space:]]*\{' "$DTS_FILE"; then
    pass "#46: DTS has cold-IBC USB VBUS ALT5, MAX9259 LVDS PWDNB/MS, AIC310x reset-gpios & zero &gpio4 hog"
else
    fail "#46: DTS missing cold-IBC pinmux/regulator/reset-gpios or unexpectedly hogged &gpio4"
fi

if grep -Fq 'CONFIG_HOTPLUG_CPU=y' "$KFRAG_FILE" \
    && grep -Fq 'CONFIG_PM_SLEEP=y' "$KFRAG_FILE" \
    && grep -Fq 'CONFIG_SUSPEND=y' "$KFRAG_FILE" \
    && grep -Fq 'CONFIG_KEXEC=y' "$KFRAG_FILE" \
    && grep -Fq '# CONFIG_CRASH_DUMP is not set' "$KFRAG_FILE" \
    && grep -Fq '# CONFIG_PROC_VMCORE is not set' "$KFRAG_FILE"; then
    pass "#46: kernel.fragment enables CONFIG_KEXEC=y (+PM_SLEEP/SUSPEND/HOTPLUG_CPU) with CRASH_DUMP disabled"
else
    fail "#46: kernel.fragment missing CONFIG_KEXEC=y or CRASH_DUMP lock-off"
fi

if grep -Fq 'export MESA_SHADER_CACHE_DIR=/var/cache/mesa-shader-cache' "${INIT_DIR}/init" \
    && grep -Fq 'export MESA_SHADER_CACHE_MAX_SIZE=32M' "${INIT_DIR}/init" \
    && grep -Fq 'init_cold_gpio_safety /sys/class/gpio' "${INIT_DIR}/init" \
    && grep -Fq 'run_early_wdi_kicker /sys/class/gpio /run/greenlight/healthy' "${INIT_DIR}/init" \
    && grep -Fq 'while [ "$i" -lt 400 ]; do' "${INIT_DIR}/init" \
    && grep -Fq 'unpack_cmuboot_vault_file /mnt/cmuboot/greenlight-vault.bin' "${INIT_DIR}/init" \
    && grep -Fq '/bin/sh </dev/console >/dev/console 2>&1' "${INIT_DIR}/init"; then
    pass "#46: /init wires cold GPIO safety, early WDI kicker, 8s persist-ready, CMUBOOT vault, Mesa cache & UART2 shell"
else
    fail "#46: /init missing one or more Direct-IBC safety-net hooks"
fi

# 11a: init_cold_gpio_safety sets gpio106 (DI_ACC_SENSE) -> in, gpio16 (MFi reset) -> high, and gpio84 (DO_WDI) -> low + initial pulse
GPIO_MOCK="${TMP_ROOT}/mock-gpio"
mkdir -p "${GPIO_MOCK}/gpio106" "${GPIO_MOCK}/gpio16" "${GPIO_MOCK}/gpio84"
printf 'out\n' > "${GPIO_MOCK}/gpio106/direction"
printf 'low\n' > "${GPIO_MOCK}/gpio16/direction"
printf 'in\n' > "${GPIO_MOCK}/gpio84/direction"
printf '0\n' > "${GPIO_MOCK}/gpio84/value"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; init_cold_gpio_safety '${GPIO_MOCK}' 0"
assert_eq "$(cat "${GPIO_MOCK}/gpio106/direction")" "in" "#46: init_cold_gpio_safety forces gpio106 (DI_ACC_SENSE) direction=in"
assert_eq "$(cat "${GPIO_MOCK}/gpio16/direction")" "high" "#46: init_cold_gpio_safety releases gpio16 (MFi 2.0C reset) direction=high"
assert_eq "$(cat "${GPIO_MOCK}/gpio84/direction")" "low" "#46: init_cold_gpio_safety configures gpio84 (DO_WDI) direction=low"
assert_eq "$(cat "${GPIO_MOCK}/gpio84/value")" "0" "#46: init_cold_gpio_safety completes DO_WDI pulse back to 0"

# 11b: run_early_wdi_kicker kicks while unhealthy/symlinked-healthy and yields on regular healthy marker
WDI_HEALTH="${TMP_ROOT}/wdi-healthy"
printf 'x\n' > "${GPIO_MOCK}/gpio84/value"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_early_wdi_kicker '${GPIO_MOCK}' '${WDI_HEALTH}' 0 2 0"
assert_eq "$(cat "${GPIO_MOCK}/gpio84/value")" "0" "#46: run_early_wdi_kicker pulses DO_WDI when healthy marker is absent"

printf 'status=healthy\n' > "${TMP_ROOT}/real-wdi-healthy"
ln -s "${TMP_ROOT}/real-wdi-healthy" "$WDI_HEALTH"
printf 'x\n' > "${GPIO_MOCK}/gpio84/value"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_early_wdi_kicker '${GPIO_MOCK}' '${WDI_HEALTH}' 0 1 0"
assert_eq "$(cat "${GPIO_MOCK}/gpio84/value")" "0" "#46: run_early_wdi_kicker ignores symlinked healthy marker (fail-closed)"

rm -f "$WDI_HEALTH"
printf 'status=healthy\n' > "$WDI_HEALTH"
printf 'untouched\n' > "${GPIO_MOCK}/gpio84/value"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_early_wdi_kicker '${GPIO_MOCK}' '${WDI_HEALTH}' 0 5 0"
assert_eq "$(cat "${GPIO_MOCK}/gpio84/value")" "untouched" "#46: run_early_wdi_kicker yields cleanly once regular healthy marker exists"

# 11c: unpack_cmuboot_vault_file unpacks a real <8192 B greenlight-vault.bin via real greenlight-boot!
VDATA_REAL="${TMP_ROOT}/cmuboot-vdata"
VOUT_BIN="${TMP_ROOT}/cmuboot-greenlight-vault.bin"
VRUN_DST="${TMP_ROOT}/cmuboot-run"
VBT_DST="${TMP_ROOT}/cmuboot-bt"
VCP_DST="${TMP_ROOT}/cmuboot-cp"
mkdir -p "${VDATA_REAL}" "$VRUN_DST" "$VBT_DST" "$VCP_DST"
printf 'DirectIbcSecretKey2026!\n' > "${VDATA_REAL}/wifi_psk"
printf 'CST6CDT,M3.2.0,M11.1.0\n' > "${VDATA_REAL}/timezone"
printf 'AA:BB:CC:DD:EE:11\n' > "${VDATA_REAL}/last_paired_iphone_mac"
"$BOOT_BIN" vault-pack --data-dir "$VDATA_REAL" --out "$VOUT_BIN" >/dev/null
VOUT_SZ="$(wc -c < "$VOUT_BIN" | tr -d ' \t\r\n')"
if [ "$VOUT_SZ" -gt 16 ] && [ "$VOUT_SZ" -lt 8192 ] \
    && GL_BOOT_BIN="$BOOT_BIN" TMPDIR="$TMP_ROOT" sh -c ". '${INIT_DIR}/lib-runtime.sh'; unpack_cmuboot_vault_file '${VOUT_BIN}' '${VRUN_DST}' '${VBT_DST}' '${VCP_DST}'"; then
    pass "#46: unpack_cmuboot_vault_file unpacked real ${VOUT_SZ} B (<8192 B) CMUBOOT vault via greenlight-boot"
else
    fail "#46: unpack_cmuboot_vault_file failed on real ${VOUT_SZ} B CMUBOOT vault"
fi
assert_eq "$(cat "${VRUN_DST}/wifi-psk")" "DirectIbcSecretKey2026!" "#46: CMUBOOT vault restored wifi-psk"
assert_eq "$(cat "${VRUN_DST}/timezone")" "CST6CDT,M3.2.0,M11.1.0" "#46: CMUBOOT vault restored timezone"
assert_eq "$(cat "${VRUN_DST}/last-bt-mac")" "AA:BB:CC:DD:EE:11" "#46: CMUBOOT vault restored last-bt-mac"
if ! ls "${TMP_ROOT}"/.cmuboot-vault.*.bin >/dev/null 2>&1; then
    pass "#46: unpack_cmuboot_vault_file scrubbed and removed temporary 8 KiB pad file"
else
    fail "#46: unpack_cmuboot_vault_file left temporary pad file behind"
fi
ln -s "$VOUT_BIN" "${TMP_ROOT}/sym-vault.bin"
if GL_BOOT_BIN="$BOOT_BIN" TMPDIR="$TMP_ROOT" sh -c ". '${INIT_DIR}/lib-runtime.sh'; unpack_cmuboot_vault_file '${TMP_ROOT}/sym-vault.bin' '${VRUN_DST}' '${VBT_DST}' '${VCP_DST}'"; then
    fail "#46: unpack_cmuboot_vault_file must reject symlinked vault file"
else
    pass "#46: unpack_cmuboot_vault_file rejects symlinked vault file fail-closed"
fi

# 11d: hydrate_mesa_shader_cache copies 3-level regular Mesa cache files and rejects symlinks
MESA_DATA="${TMP_ROOT}/mesa-data"
MESA_DST="${TMP_ROOT}/mesa-ram-cache"
mkdir -p "${MESA_DATA}/greenlight-data/mesa-shader-cache/mesa_shader_cache/ab"
printf 'shader-blob\n' > "${MESA_DATA}/greenlight-data/mesa-shader-cache/mesa_shader_cache/ab/cdef0123"
printf 'foz-index\n' > "${MESA_DATA}/greenlight-data/mesa-shader-cache/index"
ln -s /etc/hosts "${MESA_DATA}/greenlight-data/mesa-shader-cache/mesa_shader_cache/ab/evil-link"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; hydrate_mesa_shader_cache '${MESA_DATA}' '${MESA_DST}'"
assert_eq "$(cat "${MESA_DST}/mesa_shader_cache/ab/cdef0123")" "shader-blob" "#46: hydrate_mesa_shader_cache copies 3-level nested Mesa shader cache file"
assert_eq "$(cat "${MESA_DST}/index")" "foz-index" "#46: hydrate_mesa_shader_cache copies top-level index file"
if [ ! -e "${MESA_DST}/mesa_shader_cache/ab/evil-link" ] && [ ! -L "${MESA_DST}/mesa_shader_cache/ab/evil-link" ]; then
    pass "#46: hydrate_mesa_shader_cache rejects symlinked cache entry fail-closed"
else
    fail "#46: hydrate_mesa_shader_cache copied symlinked cache entry"
fi

# ---------------------------------------------------------------------------
# 12. Phase 2B Split-TOOB boot1 Restore, Crash-Loop Rescue & USB Escape Hatch (#52)
# ---------------------------------------------------------------------------
echo "[12/14] Phase 2B boot1 persistence restore, crash-loop auto-rescue & headless USB escape hatch (#52)"

# 12a: restore_boot1_persistence rejects non-boot1 & symlinked devices fail-closed, accepts valid boot1 image
B1_MOCK_P="${TMP_ROOT}/mock-boot1-persist"
B1_MOCK_LOG="${TMP_ROOT}/mock-boot1-persist.args"
cat > "$B1_MOCK_P" << EOF
#!/bin/sh
printf '%s\n' "\$*" > "$B1_MOCK_LOG"
echo "BOOT1_RESTORE_OK: bytes=524288"
exit 0
EOF
chmod 755 "$B1_MOCK_P"

for bad_b1 in mmcblk0 mmcblk0p1 mmcblk0p2 mmcblk0boot0 mmcblk0rpmb mtd0 ffx00; do
    : > "${TMP_ROOT}/${bad_b1}"
    rm -f "$B1_MOCK_LOG"
    if sh -c ". '${INIT_DIR}/lib-runtime.sh'; restore_boot1_persistence '${TMP_ROOT}/${bad_b1}' '${TMP_ROOT}/b1-shaders' '${TMP_ROOT}/b1-psk' '${TMP_ROOT}/b1-tz' '${B1_MOCK_P}'" >/dev/null 2>&1; then
        fail "#52: restore_boot1_persistence must reject ${bad_b1}"
    elif [ ! -e "$B1_MOCK_LOG" ]; then
        pass "#52: restore_boot1_persistence rejects ${bad_b1} fail-closed"
    else
        fail "#52: restore_boot1_persistence invoked persist on forbidden ${bad_b1}"
    fi
done

: > "${TMP_ROOT}/mmcblk0boot1.img"
ln -s "${TMP_ROOT}/mmcblk0boot1.img" "${TMP_ROOT}/mmcblk0boot1.sym"
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; restore_boot1_persistence '${TMP_ROOT}/mmcblk0boot1.sym' '${TMP_ROOT}/b1-shaders' '${TMP_ROOT}/b1-psk' '${TMP_ROOT}/b1-tz' '${B1_MOCK_P}'" >/dev/null 2>&1; then
    fail "#52: restore_boot1_persistence must reject symlinked boot1 target"
else
    pass "#52: restore_boot1_persistence rejects symlinked boot1 target fail-closed"
fi

rm -f "$B1_MOCK_LOG"
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; restore_boot1_persistence '${TMP_ROOT}/mmcblk0boot1.img' '${TMP_ROOT}/b1-shaders' '${TMP_ROOT}/b1-psk' '${TMP_ROOT}/b1-tz' '${B1_MOCK_P}'" >/dev/null 2>&1; then
    assert_eq "$(cat "$B1_MOCK_LOG")" "restore --boot1-image ${TMP_ROOT}/mmcblk0boot1.img --shader-dir ${TMP_ROOT}/b1-shaders --wifi-psk-out ${TMP_ROOT}/b1-psk --timezone-out ${TMP_ROOT}/b1-tz" \
        "#52: restore_boot1_persistence passes exact locked #54 CLI flags"
else
    fail "#52: restore_boot1_persistence failed on valid mmcblk0boot1.img"
fi

# 12b: supervise.sh --crash-rescue-stock validates numeric window, ignores 2 crashes, triggers on 3rd within 30s, rejects symlinks
RESCUE_MOCK_BOOT="${TMP_ROOT}/mock-rescue-boot"
RESCUE_BOOT_LOG="${TMP_ROOT}/mock-rescue-boot.args"
cat > "$RESCUE_MOCK_BOOT" << EOF
#!/bin/sh
printf '%s\n' "\$*" > "$RESCUE_BOOT_LOG"
exit 0
EOF
chmod 755 "$RESCUE_MOCK_BOOT"
printf 'TOOB' > "${TMP_ROOT}/p2b-ffx00-stock.bin"

if sh "${INIT_DIR}/supervise.sh" greenlightd "${TMP_ROOT}/sup-badwin.log" 65536 --crash-rescue-stock "${TMP_ROOT}/p2b-ffx00-stock.bin" 30s -- /bin/sh -c 'exit 0' >/dev/null 2>&1; then
    fail "#52: supervise.sh must reject non-numeric crash-rescue window '30s'"
else
    pass "#52: supervise.sh rejects non-numeric crash-rescue window '30s' fail-closed"
fi

rm -f "$RESCUE_BOOT_LOG"
GL_SUPERVISE_RUN_DIR="${TMP_ROOT}/sup-r2" GL_SUPERVISE_MAX_RESTARTS=2 GL_SUPERVISE_BACKOFF_MAX=0 GL_BOOT_BIN="$RESCUE_MOCK_BOOT" \
    sh "${INIT_DIR}/supervise.sh" greenlightd "${TMP_ROOT}/sup-r2.log" 65536 --crash-rescue-stock "${TMP_ROOT}/p2b-ffx00-stock.bin" 30 -- /bin/sh -c 'exit 1' >/dev/null 2>&1
if [ ! -e "$RESCUE_BOOT_LOG" ]; then
    pass "#52: supervise.sh 2 crashes do NOT prematurely invoke kexec-stock"
else
    fail "#52: supervise.sh 2 crashes prematurely invoked kexec-stock"
fi

rm -f "$RESCUE_BOOT_LOG"
GL_SUPERVISE_RUN_DIR="${TMP_ROOT}/sup-r3" GL_SUPERVISE_MAX_RESTARTS=3 GL_SUPERVISE_BACKOFF_MAX=0 GL_BOOT_BIN="$RESCUE_MOCK_BOOT" \
    sh "${INIT_DIR}/supervise.sh" greenlightd "${TMP_ROOT}/sup-r3.log" 65536 --crash-rescue-stock "${TMP_ROOT}/p2b-ffx00-stock.bin" 30 -- /bin/sh -c 'exit 1' >/dev/null 2>&1
assert_eq "$(cat "$RESCUE_BOOT_LOG" 2>/dev/null || echo none)" "kexec-stock --ffx00-image ${TMP_ROOT}/p2b-ffx00-stock.bin" \
    "#52: supervise.sh 3 crashes in <=30s invokes exact kexec-stock --ffx00-image rescue"

ln -s "${TMP_ROOT}/p2b-ffx00-stock.bin" "${TMP_ROOT}/p2b-sym-stock.bin"
rm -f "$RESCUE_BOOT_LOG"
GL_SUPERVISE_RUN_DIR="${TMP_ROOT}/sup-rsym" GL_SUPERVISE_MAX_RESTARTS=3 GL_SUPERVISE_BACKOFF_MAX=0 GL_BOOT_BIN="$RESCUE_MOCK_BOOT" \
    sh "${INIT_DIR}/supervise.sh" greenlightd "${TMP_ROOT}/sup-rsym.log" 65536 --crash-rescue-stock "${TMP_ROOT}/p2b-sym-stock.bin" 30 -- /bin/sh -c 'exit 1' >/dev/null 2>&1
if [ ! -e "$RESCUE_BOOT_LOG" ]; then
    pass "#52: supervise.sh rejects symlinked stock rescue image fail-closed"
else
    fail "#52: supervise.sh invoked kexec-stock on symlinked stock image"
fi

# 12c: check_usb_dir_boot_stock triggers on regular boot-stock/greenlight-boot-stock, rejects symlinks & absent stock image
mkdir -p "${TMP_ROOT}/esc-u1" "${TMP_ROOT}/esc-u2" "${TMP_ROOT}/esc-u3"
: > "${TMP_ROOT}/esc-u1/boot-stock"
: > "${TMP_ROOT}/esc-u2/greenlight-boot-stock"
ln -s "${TMP_ROOT}/esc-u1/boot-stock" "${TMP_ROOT}/esc-u3/boot-stock"

if sh -c ". '${INIT_DIR}/lib-runtime.sh'; check_usb_dir_boot_stock '${TMP_ROOT}/esc-u1' '${TMP_ROOT}/p2b-ffx00-stock.bin' '${RESCUE_MOCK_BOOT}' /dev/sdb1" >/dev/null 2>&1; then
    pass "#52: check_usb_dir_boot_stock triggers on regular boot-stock"
else
    fail "#52: check_usb_dir_boot_stock missed regular boot-stock"
fi
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; check_usb_dir_boot_stock '${TMP_ROOT}/esc-u2' '${TMP_ROOT}/p2b-ffx00-stock.bin' '${RESCUE_MOCK_BOOT}' /dev/sdb1" >/dev/null 2>&1; then
    pass "#52: check_usb_dir_boot_stock triggers on regular greenlight-boot-stock"
else
    fail "#52: check_usb_dir_boot_stock missed regular greenlight-boot-stock"
fi
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; check_usb_dir_boot_stock '${TMP_ROOT}/esc-u3' '${TMP_ROOT}/p2b-ffx00-stock.bin' '${RESCUE_MOCK_BOOT}' /dev/sdb1" >/dev/null 2>&1; then
    fail "#52: check_usb_dir_boot_stock must reject symlinked boot-stock"
else
    pass "#52: check_usb_dir_boot_stock rejects symlinked boot-stock fail-closed"
fi
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; check_usb_dir_boot_stock '${TMP_ROOT}/esc-u1' '${TMP_ROOT}/nonexistent-stock.bin' '${RESCUE_MOCK_BOOT}' /dev/sdb1" >/dev/null 2>&1; then
    fail "#52: check_usb_dir_boot_stock must no-op when stock image absent"
else
    pass "#52: check_usb_dir_boot_stock no-ops cleanly when stock image absent (SD-only safe)"
fi

# ---------------------------------------------------------------------------
# 13. Drive #2 Initramfs Camera+BT, Atomic PSK Race Fix, Unlabeled USB Settle & Opt-In Auto-Diag
# ---------------------------------------------------------------------------
echo "[13/14] Drive #2 camera+BT staging, atomic PSK race fix, unlabeled Live-CD USB & opt-in auto-diag"

# 13a: Static wiring checks for in-tree greenlight_v4l2_cam.c, /init, and build-cmu-image.sh
CAM_SRC="${REPO_DIR}/tools/greenlight-v4l2-cam/greenlight_v4l2_cam.c"
CAM_SHM_HDR="${REPO_DIR}/tools/greenlight-v4l2-cam/cam_shm_rgb565.h"
if [ -f "$CAM_SRC" ] \
    && [ -f "$CAM_SHM_HDR" ] \
    && grep -Fq 'SPDX-License-Identifier: GPL-3.0-or-later' "$CAM_SRC" \
    && grep -Fq 'VIDIOC_S_FMT' "$CAM_SRC" \
    && grep -Fq '0x474C5052u' "$CAM_SHM_HDR" \
    && grep -Fq '/dev/shm/greenlight-camera.bgra' "$CAM_SRC"; then
    pass "Drive #2/#5: in-tree GPL-3.0 greenlight_v4l2_cam.c sets VIDIOC_S_FMT & publishes GLPR SHM"
else
    fail "Drive #2/#5: greenlight_v4l2_cam.c / cam_shm_rgb565.h missing required license, VIDIOC_S_FMT, or GLPR SHM contract"
fi

if ! grep -Fq 'i2cset -y -f 1 0x20' "${INIT_DIR}/init" \
    && grep -Fq 'CAMERA_INIT_PRE' "${INIT_DIR}/init" \
    && grep -Fq 'CAMERA_INIT_POST' "${INIT_DIR}/init" \
    && grep -Fq 'GL_BT_ALIAS="Mazda Greenlight" GL_BT_MAC="$cp_bt_mac"' "${INIT_DIR}/init" \
    && grep -Fq 'EXP_BMAC=$(find_expected_bt_adapter_mac /var/lib/bluetooth /sys/class/net/wlan0/address' "${INIT_DIR}/init" \
    && grep -Fq 'ensure_atomic_wifi_psk /run/greenlight/wifi-psk' "${INIT_DIR}/init" \
    && grep -Fq 'drive-diag.sh' "${INIT_DIR}/init" \
    && ! grep -Fq '/usr/bin/v4l2-ctl' "${INIT_DIR}/init"; then
    pass "Drive #2/#5: /init uses driver-owned ADV7182 config (zero racing i2cset, read-only pre/post dump), LAA CARPLAY_IE + GL_BT_MAC/ALIAS, atomic PSK, drive-diag.sh & drops v4l2-ctl"
else
    fail "Drive #2/#5: /init still runs racing i2cset, lacks pre/post dump/BT/PSK/diag wiring, or still calls v4l2-ctl"
fi

BUILD_SH="${REPO_DIR}/scripts/build-cmu-image.sh"
if grep -Fq 'usr/bin/bluetoothctl' "$BUILD_SH" \
    && grep -Fq 'usr/bin/media-ctl' "$BUILD_SH" \
    && grep -Fq 'usr/bin/greenlight-v4l2-cam' "$BUILD_SH" \
    && grep -Fq 'usr/bin/greenlight-persist' "$BUILD_SH" \
    && grep -Fq 'etc/bluetooth/main.conf' "$BUILD_SH" \
    && grep -Fq 'AutoEnable = true' "$BUILD_SH" \
    && grep -Fq 'drive-diag.sh' "$BUILD_SH"; then
    pass "Drive #2: build-cmu-image.sh stages bluetoothctl, main.conf (AutoEnable), media-ctl, greenlight-v4l2-cam, persist & drive-diag.sh"
else
    fail "Drive #2: build-cmu-image.sh missing required RAM initramfs staging or BlueZ main.conf"
fi

# 13b: P0-C race fix — concurrent ensure_atomic_wifi_psk callers observe the EXACT same PSK & 0600 mode
PSK_DIR="${TMP_ROOT}/psk-race"
PSK_FILE="${PSK_DIR}/wifi-psk"
PSK_LOCK="${PSK_DIR}/wifi-psk.lock"
PSK_EMPTY_DATA="${PSK_DIR}/empty-data"
mkdir -p "$PSK_DIR" "$PSK_EMPTY_DATA"
for idx in 1 2 3 4; do
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; ensure_atomic_wifi_psk '${PSK_FILE}' '${PSK_EMPTY_DATA}' '${PSK_LOCK}'" > "${PSK_DIR}/out-${idx}" &
done
wait
PSK_DISK="$(cat "$PSK_FILE" 2>/dev/null || true)"
PSK_MATCH_OK=1
for idx in 1 2 3 4; do
    got="$(cat "${PSK_DIR}/out-${idx}" 2>/dev/null || true)"
    if [ -z "$PSK_DISK" ] || [ "$got" != "$PSK_DISK" ]; then
        PSK_MATCH_OK=0
    fi
done
if [ "$PSK_MATCH_OK" -eq 1 ] && [ ! -d "$PSK_LOCK" ] && ! ls "${PSK_FILE}".tmp.* >/dev/null 2>&1; then
    pass "Drive #2 P0-C: 4 concurrent ensure_atomic_wifi_psk callers converged on identical CSPRNG PSK with clean lock/tmp"
else
    fail "Drive #2 P0-C: concurrent ensure_atomic_wifi_psk diverged or left stale lock/tmp"
fi
PSK_PERM="$(stat -f '%Lp' "$PSK_FILE" 2>/dev/null || stat -c '%a' "$PSK_FILE" 2>/dev/null || echo '')"
assert_eq "$PSK_PERM" "600" "Drive #2 P0-C: ensure_atomic_wifi_psk writes wifi-psk with 0600 permissions"

# 13c: Shared cmuboot-rw.lock mutual exclusion & dead-PID stale lock recovery
RW_LOCK="${TMP_ROOT}/cmuboot-rw.lock"
sh -c ". '${INIT_DIR}/lib-runtime.sh'; acquire_cmuboot_rw_lock '${RW_LOCK}' 10 && sleep 1 && release_cmuboot_rw_lock '${RW_LOCK}'" &
HOLDER_PID=$!
for _ in 1 2 3 4 5 6 7 8 9 10; do
    [ -f "${RW_LOCK}/pid" ] && break
    sleep 0.05
done
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; acquire_cmuboot_rw_lock '${RW_LOCK}' 1" >/dev/null 2>&1; then
    fail "Drive #2: acquire_cmuboot_rw_lock must block/fail while live holder holds lock"
else
    pass "Drive #2: acquire_cmuboot_rw_lock blocks concurrent contender while live holder holds lock"
fi
wait "$HOLDER_PID" || true
if [ ! -d "$RW_LOCK" ]; then
    pass "Drive #2: release_cmuboot_rw_lock cleaned up lock dir cleanly"
else
    fail "Drive #2: lock dir remained after holder exited"
fi
mkdir -p "$RW_LOCK"
printf '999999\n' > "${RW_LOCK}/pid"
if sh -c ". '${INIT_DIR}/lib-runtime.sh'; acquire_cmuboot_rw_lock '${RW_LOCK}' 10 && release_cmuboot_rw_lock '${RW_LOCK}'"; then
    pass "Drive #2: acquire_cmuboot_rw_lock reclaimed stale lock owned by dead PID 999999"
else
    fail "Drive #2: acquire_cmuboot_rw_lock failed to reclaim stale lock"
fi

# 13d: Unlabeled NO NAME single-FAT32 Live-CD USB discovery (Pass 1c) + negative-cached music USB
D2_DEV="${TMP_ROOT}/d2-dev"
D2_SEEN="${TMP_ROOT}/d2-probe.seen"
D2_PROBE_LOG="${TMP_ROOT}/d2-probe.log"
mkdir -p "$D2_DEV"
python3 - "$D2_DEV" << 'PYEOF'
import os, sys
d = sys.argv[1]
def make_fat32(path, label):
    b = bytearray(1024)
    b[82:87] = b"FAT32"
    b[71:82] = label.encode("ascii").ljust(11, b" ")[:11]
    b[510:512] = b"\x55\xaa"
    with open(path, "wb") as f:
        f.write(b)
make_fat32(os.path.join(d, "sda1"), "NO NAME")
make_fat32(os.path.join(d, "sdb1"), "MUSIC")
PYEOF
cat > "${TMP_ROOT}/mock-cmuboot-probe.sh" << EOF
#!/bin/sh
echo "\$1" >> "$D2_PROBE_LOG"
case "\$1" in
    */sda1) exit 0 ;;
    *) exit 1 ;;
esac
EOF
chmod +x "${TMP_ROOT}/mock-cmuboot-probe.sh"
: > "$D2_SEEN"
: > "$D2_PROBE_LOG"
d2_res="$(GL_CMUBOOT_PROBE_CMD="${TMP_ROOT}/mock-cmuboot-probe.sh" sh -c ". '${INIT_DIR}/lib-runtime.sh'; discover_storage_partitions '${D2_DEV}' '${D2_SEEN}'; printf '%s|%s|%s\n' \"\$GL_BOOT_DEV\" \"\$GL_BOOT_DISK\" \"\$GL_USB_MEDIA_DEV\"")"
assert_eq "$d2_res" "${D2_DEV}/sda1|sda|${D2_DEV}/sdb1" "Drive #2: Pass 1c discovers unlabeled NO NAME Live-CD USB as GL_BOOT_DEV & keeps MUSIC on GL_USB_MEDIA_DEV"

# Negative cache: ordinary music-only stick (no cmu-boot.toml) is probed strictly ONCE across repeated polls
D2_MUSIC_ONLY="${TMP_ROOT}/d2-music-only"
D2_SEEN2="${TMP_ROOT}/d2-probe2.seen"
D2_PROBE_LOG2="${TMP_ROOT}/d2-probe2.log"
mkdir -p "$D2_MUSIC_ONLY"
cp "${D2_DEV}/sdb1" "${D2_MUSIC_ONLY}/sdb1"
cat > "${TMP_ROOT}/mock-cmuboot-probe-neg.sh" << EOF
#!/bin/sh
echo "\$1" >> "$D2_PROBE_LOG2"
exit 1
EOF
chmod +x "${TMP_ROOT}/mock-cmuboot-probe-neg.sh"
: > "$D2_SEEN2"
: > "$D2_PROBE_LOG2"
GL_CMUBOOT_PROBE_CMD="${TMP_ROOT}/mock-cmuboot-probe-neg.sh" sh -c ". '${INIT_DIR}/lib-runtime.sh'; discover_storage_partitions '${D2_MUSIC_ONLY}' '${D2_SEEN2}'; discover_storage_partitions '${D2_MUSIC_ONLY}' '${D2_SEEN2}'"
probe_hits="$(wc -l < "$D2_PROBE_LOG2" | tr -d ' \t\r\n')"
assert_eq "$probe_hits" "1" "Drive #2: non-boot FAT32 music stick is negatively cached and probed strictly once"

# 13e: drive-diag.sh opt-in marker gating, Reverse-edge ADV7180 dumps & zero-secret snapshot
DIAG_USB_NO="${TMP_ROOT}/diag-usb-nomarker"
DIAG_USB_SYM="${TMP_ROOT}/diag-usb-symmarker"
DIAG_USB_OK="${TMP_ROOT}/diag-usb-armed"
DIAG_LOGS="${TMP_ROOT}/diag-src-logs"
DIAG_SHM="${TMP_ROOT}/diag-camera.bgra"
DIAG_LOCK="${TMP_ROOT}/diag-cmuboot.lock"
mkdir -p "$DIAG_USB_NO" "$DIAG_USB_SYM" "$DIAG_USB_OK" "$DIAG_LOGS"
: > "${TMP_ROOT}/decoy-diag-marker"
ln -s "${TMP_ROOT}/decoy-diag-marker" "${DIAG_USB_SYM}/GREENLIGHT_DRIVE_DIAG"
: > "${DIAG_USB_OK}/GREENLIGHT_DRIVE_DIAG"

if GL_CMUBOOT_LOCK_DIR="$DIAG_LOCK" sh "${INIT_DIR}/drive-diag.sh" --dir "$DIAG_USB_NO" --once >/dev/null 2>&1 \
    && [ ! -e "${DIAG_USB_NO}/greenlight-drive-logs" ]; then
    pass "Drive #2: drive-diag.sh exits 0 with zero writes when GREENLIGHT_DRIVE_DIAG marker is absent"
else
    fail "Drive #2: drive-diag.sh failed or wrote logs without GREENLIGHT_DRIVE_DIAG marker"
fi

if GL_CMUBOOT_LOCK_DIR="$DIAG_LOCK" sh "${INIT_DIR}/drive-diag.sh" --dir "$DIAG_USB_SYM" --once >/dev/null 2>&1 \
    && [ ! -e "${DIAG_USB_SYM}/greenlight-drive-logs" ]; then
    pass "Drive #2: drive-diag.sh rejects symlinked GREENLIGHT_DRIVE_DIAG marker fail-closed"
else
    fail "Drive #2: drive-diag.sh followed symlinked GREENLIGHT_DRIVE_DIAG marker"
fi

# Populate mock logs + secret decoys + 64B GLPR camera SHM header (demand=0 initially)
printf 'daemon boot ok\n' > "${DIAG_LOGS}/greenlightd.log"
printf '{"dir":"rx","msg_id":"0x01b4","data":"00"}\n' > "${DIAG_LOGS}/greenlight-vip-frames.jsonl"
printf 'V4L2_CAM_START: dev=/dev/video7\n' > "${DIAG_LOGS}/v4l2_cam.log"
printf 'wpa_passphrase=SUPER_SECRET_PSK_DO_NOT_COPY\n' > "${DIAG_LOGS}/hostapd.conf"
printf 'SUPER_SECRET_PSK_DO_NOT_COPY\n' > "${DIAG_LOGS}/wifi-psk"
printf 'SUPER_SECRET_HOMEKIT_DO_NOT_COPY\n' > "${DIAG_LOGS}/homekit.bin"
python3 -c 'import struct,sys; open(sys.argv[1],"wb").write(struct.pack("<8I8I", 0x474c5052, 1, 7, 800, 480, 300, 3, 0, 0,0,0,0,0,0,0,0))' "$DIAG_SHM"

cat > "${TMP_ROOT}/mock-i2cdump.sh" << 'EOF'
#!/bin/sh
echo "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f"
echo "00: 00 c8 04 0c 57 00 02 7f 80 80 00 00 36 7c c0 00"
echo "10: 0d 2c 00 6d 12 00 00 01 93 f1 00 00 00 40 00 00"
EOF
chmod +x "${TMP_ROOT}/mock-i2cdump.sh"

DIAG_STAGE="${TMP_ROOT}/diag-stage"
DIAG_ADV="${TMP_ROOT}/diag-adv.log"
GL_CMUBOOT_LOCK_DIR="$DIAG_LOCK" \
GL_DIAG_STAGE_DIR="$DIAG_STAGE" \
GL_DIAG_ADV_LOG="$DIAG_ADV" \
GL_DIAG_REVERSE_FILE="${TMP_ROOT}/no-rev-file" \
GL_DIAG_GPIO43_FILE="${TMP_ROOT}/no-gpio43-file" \
GL_DIAG_SHM_CAM="$DIAG_SHM" \
GL_DIAG_LOG_SRC_DIR="$DIAG_LOGS" \
GL_DIAG_I2CDUMP_CMD="${TMP_ROOT}/mock-i2cdump.sh" \
GL_DIAG_POLL_US=50000 \
GL_DIAG_FLUSH_TICKS=200 \
    sh "${INIT_DIR}/drive-diag.sh" --dir "$DIAG_USB_OK" >/dev/null 2>&1 &
DIAG_PID=$!

# Wait for initial startup flush
for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
    [ -f "${DIAG_USB_OK}/greenlight-drive-logs/latest/adv7180-regs.txt" ] && break
    sleep 0.1
done
# Flip SHM ProjectionHeader.reserved[0] (camera demand) 0 -> 1 (Reverse enter!)
python3 -c 'import struct,sys; open(sys.argv[1],"wb").write(struct.pack("<8I8I", 0x474c5052, 1, 8, 800, 480, 300, 3, 1, 0,0,0,0,0,0,0,0))' "$DIAG_SHM"
for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25; do
    grep -Fq '[reverse_settled]' "${DIAG_USB_OK}/greenlight-drive-logs/latest/adv7180-regs.txt" 2>/dev/null && break
    sleep 0.1
done
# Flip SHM demand 1 -> 0 (Reverse exit!)
python3 -c 'import struct,sys; open(sys.argv[1],"wb").write(struct.pack("<8I8I", 0x474c5052, 1, 9, 800, 480, 300, 3, 0, 0,0,0,0,0,0,0,0))' "$DIAG_SHM"
for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25; do
    grep -Fq '[reverse_exit]' "${DIAG_USB_OK}/greenlight-drive-logs/latest/adv7180-regs.txt" 2>/dev/null && break
    sleep 0.1
done
kill -TERM "$DIAG_PID" 2>/dev/null || true
wait "$DIAG_PID" || true

DIAG_OUT="${DIAG_USB_OK}/greenlight-drive-logs/latest"
if [ -f "${DIAG_OUT}/dmesg.txt" ] \
    && [ -f "${DIAG_OUT}/camera-pipe.txt" ] \
    && [ -f "${DIAG_OUT}/bt-wifi-alsa.txt" ] \
    && [ -f "${DIAG_OUT}/logs/greenlightd.log" ] \
    && [ -f "${DIAG_OUT}/logs/greenlight-vip-frames.jsonl" ] \
    && [ -f "${DIAG_OUT}/logs/v4l2_cam.log" ]; then
    pass "Drive #2: drive-diag.sh writes complete snapshot (dmesg, camera-pipe, bt-wifi-alsa, service logs & VIP JSONL)"
else
    fail "Drive #2: drive-diag.sh missing expected snapshot output files in ${DIAG_OUT}"
fi

if grep -Fq '[startup]' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null \
    && grep -Fq '[reverse_enter]' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null \
    && grep -Fq '[reverse_settled]' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null \
    && grep -Fq '[reverse_exit]' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null \
    && grep -Fq '[shutdown]' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null \
    && grep -Fq '00: 00 c8 04 0c 57' "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null; then
    pass "Drive #2: drive-diag.sh captures startup, reverse_enter, reverse_settled, reverse_exit & shutdown ADV7180 dumps via SHM demand edge"
else
    fail "Drive #2: drive-diag.sh missed ADV7180 Reverse transition snapshots: $(cat "${DIAG_OUT}/adv7180-regs.txt" 2>/dev/null || true)"
fi

if [ ! -e "${DIAG_OUT}/logs/hostapd.conf" ] \
    && [ ! -e "${DIAG_OUT}/logs/wifi-psk" ] \
    && [ ! -e "${DIAG_OUT}/logs/homekit.bin" ] \
    && ! grep -rn 'SUPER_SECRET' "${DIAG_USB_OK}/greenlight-drive-logs" >/dev/null 2>&1; then
    pass "Drive #2: drive-diag.sh strictly excludes hostapd.conf, wifi-psk & homekit.bin (zero secrets leaked)"
else
    fail "Drive #2: drive-diag.sh leaked secret file or credential content!"
fi

# ---------------------------------------------------------------------------
# 14. Drive #3 Camera FIM + IN_LOCK Snap, Black Free-Run, ALSA ctl/default.conf & Diag Polish
# ---------------------------------------------------------------------------
echo "[14/14] Drive #3 camera FIM + IN_LOCK V-sync snap, black free-run, ALSA ctl/default.conf & diag polish"

# 14a: greenlight_v4l2_cam.c FIM + ADV7182 IN_LOCK snap + cached row RGB565 ping-pong + NTSC std + reserved[2] signal_state
if grep -Fq '0x009819b0' "$CAM_SRC" \
    && grep -Fq '0x08000001' "$CAM_SRC" \
    && grep -Fq 'VIDIOC_SUBSCRIBE_EVENT' "$CAM_SRC" \
    && grep -Fq 'VIDIOC_DQEVENT' "$CAM_SRC" \
    && grep -Fq 'V4L2_BUF_FLAG_ERROR' "$CAM_SRC" \
    && grep -Fq 'V4L2_CAM_RESYNC' "$CAM_SRC" \
    && grep -Fq 'V4L2_CAM_LOCKED' "$CAM_SRC" \
    && grep -Fq 'I2C_SLAVE_FORCE' "$CAM_SRC" \
    && grep -Fq '/dev/i2c-1' "$CAM_SRC" \
    && grep -Fq 'reserved[2]' "$CAM_SRC" \
    && grep -Fq 'line_rgb565' "$CAM_SRC" \
    && grep -Fq 'line_buf' "$CAM_SRC" \
    && grep -Fq 'V4L2_FIELD_SEQ_BT' "$CAM_SRC" \
    && grep -Fq 'VIDIOC_S_STD' "$CAM_SRC" \
    && grep -Fq 'V4L2_STD_NTSC' "$CAM_SRC" \
    && grep -Fq 'poll(' "$CAM_SRC"; then
    pass "Drive #3/#5: greenlight_v4l2_cam.c wires cached row RGB565 ping-pong, NTSC-M std, SEQ_BT/TB, FIM, IN_LOCK snap & reserved[2] state"
else
    fail "Drive #3/#5: greenlight_v4l2_cam.c missing cached line_rgb565/line_buf, NTSC std, FIM, IN_LOCK I2C poll, or reserved[2] telemetry"
fi

# 14b: Kernel patch 0012 owns Stock pure black free-run (0x0c=0x02, 0x0d=0x88; zero blue 0x0c=0x36 & zero /init i2cset!)
ADV_PATCH="${REPO_DIR}/board/mazda-gen1/patches/0012-media-adv7180-adv7182-bt656-4-diff-cvbs.patch"
if [ -f "$ADV_PATCH" ] \
    && grep -Fq 'ADV7180_DEF_VAL_AUTO_EN' "$ADV_PATCH" \
    && grep -Fq 'ADV7180_REG_DEF_VALUE_C, 0x88' "$ADV_PATCH" \
    && ! grep -Fq 'i2cset -y -f 1 0x20' "${INIT_DIR}/init"; then
    pass "Drive #3/#5: kernel patch 0012 owns Stock black free-run (0x0c=0x02, 0x0d=0x88) with zero racing /init i2cset"
else
    fail "Drive #3/#5: missing patch 0012 black free-run registers or /init still runs raw i2cset"
fi

if grep -Fq '/mnt/cmuboot/GREENLIGHT_DRIVE_DIAG' "${INIT_DIR}/init" \
    && grep -Fq '/run/greenlight/drive-diag-armed' "${INIT_DIR}/init"; then
    pass "Drive #3: /init detects regular GREENLIGHT_DRIVE_DIAG in Step 5a-2 and arms verbose CarPlay logging"
else
    fail "Drive #3: /init missing Step 5a-2 GREENLIGHT_DRIVE_DIAG -> /run/greenlight/drive-diag-armed auto-verbose hook"
fi

# 14c: build-cmu-image.sh stages usr/share/alsa/ctl/default.conf (539 B) + fail-closed STAGE gate
ctl_hits="$(grep -Fc 'usr/share/alsa/ctl/default.conf' "$BUILD_SH" || true)"
if [ "$ctl_hits" -ge 2 ]; then
    pass "Drive #3: build-cmu-image.sh stages usr/share/alsa/ctl/default.conf and enforces fail-closed STAGE gate"
else
    fail "Drive #3: build-cmu-image.sh missing usr/share/alsa/ctl/default.conf staging or STAGE gate (hits=${ctl_hits})"
fi

# 14d: drive-diag.sh copies full >512 KiB (900 KiB) VIP JSONL unclipped + BT paired/info/dir listing with zero LinkKey leak
D3_USB="${TMP_ROOT}/d3-diag-usb"
D3_LOGS="${TMP_ROOT}/d3-diag-logs"
D3_BLUEZ="${TMP_ROOT}/d3-diag-bluez"
D3_STAGE="${TMP_ROOT}/d3-diag-stage"
D3_ADV="${TMP_ROOT}/d3-diag-adv.log"
D3_LOCK="${TMP_ROOT}/d3-diag.lock"
mkdir -p "$D3_USB" "$D3_LOGS" "${D3_BLUEZ}/0E:D9:C1:8D:89:37/E4:53:41:B8:C2:05"
: > "${D3_USB}/GREENLIGHT_DRIVE_DIAG"
cat > "${D3_BLUEZ}/0E:D9:C1:8D:89:37/E4:53:41:B8:C2:05/info" << 'EOF'
[General]
Name=Test iPhone
[LinkKey]
Key=DEADBEEFCAFEBABE0123456789ABCDEF
EOF
python3 - "${D3_LOGS}/greenlight-vip-frames.jsonl" << 'PYEOF'
import sys
with open(sys.argv[1], "w") as f:
    f.write('{"ts_ms":100,"marker":"T0_START"}\n')
    pad = '{"ts_ms":50000,"dir":"RX","msg_id":"0x011e","data":"' + ("00" * 30) + '"}\n'
    for _ in range(8500):
        f.write(pad)
    f.write('{"ts_ms":90000,"marker":"T90_END"}\n')
PYEOF
cat > "${TMP_ROOT}/mock-btctl-d3.sh" << 'EOF'
#!/bin/sh
while IFS= read -r line; do
    case "$line" in
        show)
            echo "Controller 0E:D9:C1:8D:89:37 (public)"
            echo "	Name: Mazda Greenlight"
            ;;
        devices)
            echo "Device E4:53:41:B8:C2:05 Test iPhone"
            ;;
        "devices Paired")
            echo "Device E4:53:41:B8:C2:05 Test iPhone"
            ;;
        info\ *)
            mac="${line#info }"
            echo "Device ${mac} (public)"
            echo "	Name: Test iPhone"
            echo "	Paired: yes"
            echo "	Bonded: yes"
            ;;
        quit)
            break
            ;;
    esac
done
EOF
chmod +x "${TMP_ROOT}/mock-btctl-d3.sh"

GL_CMUBOOT_LOCK_DIR="$D3_LOCK" \
GL_DIAG_STAGE_DIR="$D3_STAGE" \
GL_DIAG_ADV_LOG="$D3_ADV" \
GL_DIAG_REVERSE_FILE="${TMP_ROOT}/no-rev-d3" \
GL_DIAG_GPIO43_FILE="${TMP_ROOT}/no-g43-d3" \
GL_DIAG_SHM_CAM="${TMP_ROOT}/no-shm-d3" \
GL_DIAG_LOG_SRC_DIR="$D3_LOGS" \
GL_DIAG_BTCTL_CMD="${TMP_ROOT}/mock-btctl-d3.sh" \
GL_DIAG_BLUEZ_DIR="$D3_BLUEZ" \
GL_DIAG_I2CDUMP_CMD="${TMP_ROOT}/mock-i2cdump.sh" \
    sh "${INIT_DIR}/drive-diag.sh" --dir "$D3_USB" --once >/dev/null 2>&1

D3_VIP_OUT="${D3_USB}/greenlight-drive-logs/latest/logs/greenlight-vip-frames.jsonl"
D3_VIP_SZ="$(wc -c < "$D3_VIP_OUT" 2>/dev/null | tr -d ' \t\r\n' || echo 0)"
if [ "$D3_VIP_SZ" -gt 700000 ] && grep -Fq 'T0_START' "$D3_VIP_OUT" && grep -Fq 'T90_END' "$D3_VIP_OUT"; then
    pass "Drive #3: drive-diag.sh preserves full >512 KiB (${D3_VIP_SZ} B) VIP JSONL from T0_START through T90_END"
else
    fail "Drive #3: drive-diag.sh clipped VIP JSONL (size=${D3_VIP_SZ} B; missing T0_START or T90_END)"
fi

D3_BT_OUT="${D3_USB}/greenlight-drive-logs/latest/bt-wifi-alsa.txt"
if grep -Fq '=== bluetoothctl devices Paired ===' "$D3_BT_OUT" 2>/dev/null \
    && grep -Fq '=== bluetoothctl info E4:53:41:B8:C2:05 ===' "$D3_BT_OUT" 2>/dev/null \
    && grep -Fq 'Paired: yes' "$D3_BT_OUT" 2>/dev/null \
    && grep -Fq '=== /var/lib/bluetooth listing' "$D3_BT_OUT" 2>/dev/null \
    && grep -Fq 'E4:53:41:B8:C2:05' "$D3_BT_OUT" 2>/dev/null \
    && ! grep -rn 'DEADBEEFCAFEBABE' "${D3_USB}/greenlight-drive-logs" >/dev/null 2>&1; then
    pass "Drive #3: drive-diag.sh logs bluetoothctl devices Paired, info <MAC> & BlueZ dir listing with ZERO LinkKey leak"
else
    fail "Drive #3: drive-diag.sh missing BT paired/info/listing diagnostics or leaked LinkKey!"
fi

# ---------------------------------------------------------------------------
# 15. Drive #4 Camera Zero-Roll / No-1s-Reset, VPU Prewarm SPS Compatibility & Retro Gates
# ---------------------------------------------------------------------------
echo "[15/15] Drive #4 camera adi,adv7182 + FIM/0x60 fixes, VPU prewarm SPS compatibility & AGENTS.md retro gates"

DTS_FILE="${REPO_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"
if grep -Fq 'compatible = "adi,adv7182";' "$DTS_FILE" \
    && ! grep -Fq 'compatible = "adi,adv7180";' "$DTS_FILE"; then
    pass "Drive #4: imx6q-mazda-cmu.dts declares compatible = \"adi,adv7182\" (stops adv7180_set_std 0x00=0x50 clobber)"
else
    fail "Drive #4: imx6q-mazda-cmu.dts still declares adi,adv7180 instead of adi,adv7182"
fi

if grep -Fq 'adv7182 1-0020' "${INIT_DIR}/init" \
    && grep -Fq 'adv7180 1-0020' "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_csi1':0[fmt:UYVY8_2X8/720x240@1001/30000 field:alternate]" "${INIT_DIR}/init" \
    && ! grep -Fq 'i2cset -y -f 1 0x20' "${INIT_DIR}/init"; then
    pass "Drive #4/#5: /init auto-detects adv7182/adv7180 entity, sets ipu2_csi1:0 @1001/30000 NTSC-M nominal, & executes zero raw i2cset writes"
else
    fail "Drive #4/#5: /init missing adv7182 entity detect, @1001/30000 CSI nominal, or still runs raw i2cset"
fi

if grep -Fq '0x00981970' "$CAM_SRC" \
    && grep -Fq '0x009819b1' "$CAM_SRC" \
    && grep -Fq '0x009819b2' "$CAM_SRC" \
    && grep -Fq '0x009819b3' "$CAM_SRC" \
    && grep -Fq '0x009819b4' "$CAM_SRC" \
    && ! grep -Fq 'adv7182_reapply_regs' "$CAM_SRC" \
    && ! grep -Fq 'adv7182_write_reg' "$CAM_SRC" \
    && grep -Fq 'cam_resync_policy.h' "$CAM_SRC" \
    && grep -Fq 'V4L2_CAM_FIM_CAP_REACHED' "$CAM_SRC"; then
    pass "Drive #4/#5: greenlight_v4l2_cam.c enables V4L2 Fast Switch (0x00981970), tunes FIM controls, drops ALL raw I2C writes & enforces bounded resync policy"
else
    fail "Drive #4/#5: greenlight_v4l2_cam.c missing Fast Switch/FIM/bounded policy or still contains raw I2C writes"
fi

if command -v cc >/dev/null 2>&1; then
    if cc -std=c11 -Wall -Wextra -Werror -O2 \
        "${REPO_DIR}/tools/greenlight-v4l2-cam/test_cam_resync_policy.c" \
        -o "${TMP_ROOT}/test_cam_resync_policy" >/dev/null 2>&1 \
        && "${TMP_ROOT}/test_cam_resync_policy" >/dev/null 2>&1; then
        pass "Drive #4: tools/greenlight-v4l2-cam/test_cam_resync_policy.c host unit tests PASS"
    else
        fail "Drive #4: tools/greenlight-v4l2-cam/test_cam_resync_policy.c failed to compile or pass"
    fi
fi

if command -v c++ >/dev/null 2>&1; then
    if c++ -std=c++17 -Wall -Wextra -Werror -O2 \
        "${REPO_DIR}/tools/greenlight-vpu/test_sps_policy.cpp" \
        -o "${TMP_ROOT}/test_sps_policy" >/dev/null 2>&1 \
        && "${TMP_ROOT}/test_sps_policy" >/dev/null 2>&1; then
        pass "Drive #4: tools/greenlight-vpu/test_sps_policy.cpp host unit tests PASS (warm prewarmed=1 on compatible 800x480 SPS)"
    else
        fail "Drive #4: tools/greenlight-vpu/test_sps_policy.cpp failed to compile or pass"
    fi
fi

AGENTS_MD="${REPO_DIR}/AGENTS.md"
if grep -Fq 'Bench & Field Regression Gates' "$AGENTS_MD" \
    && grep -qi 'zero-vault' "$AGENTS_MD" \
    && grep -Fq 'bluetoothctl' "$AGENTS_MD" \
    && grep -qi 'unity' "$AGENTS_MD" \
    && grep -qi 'unwrapped' "$AGENTS_MD"; then
    pass "Drive #4: AGENTS.md encodes all 3 Bench & Field Regression Gates (zero-vault smoke, live bluetoothctl+ALSA unity PCM, unwrapped diag logs)"
else
    fail "Drive #4: AGENTS.md missing Bench & Field Regression Gates or one of the 3 retro rules"
fi

if grep -Fq 'ln -sf aplay "$STAGE/usr/bin/arecord"' "$BUILD_SH" \
    && grep -Fq 'ln -sf aplay "$OVL/usr/bin/arecord"' "$BUILD_SH" \
    && grep -Fq 'usr/bin/arecord' "$BUILD_SH" \
    && grep -Fq 'readlink "$STAGE/usr/bin/arecord"' "$BUILD_SH"; then
    pass "Drive #4: build-cmu-image.sh stages 0-byte usr/bin/arecord -> aplay symlink in OVL + RAM initramfs with fail-closed STAGE gate"
else
    fail "Drive #4: build-cmu-image.sh missing usr/bin/arecord -> aplay symlink or fail-closed STAGE gate"
fi

if grep -Fq 'open(dev, O_RDWR | O_NONBLOCK)' "$CAM_SRC" \
    && grep -Fq 'cam_drain_events_nonblocking' "$CAM_SRC" \
    && grep -Fq 'poll(&pfd, 1, 0)' "$CAM_SRC" \
    && grep -Fq 'POLLPRI' "$CAM_SRC"; then
    pass "Drive #4/#6: greenlight_v4l2_cam.c opens capture device O_NONBLOCK & guards VIDIOC_DQEVENT behind non-blocking poll(POLLPRI, 0)"
else
    fail "Drive #4/#6: greenlight_v4l2_cam.c missing O_NONBLOCK open or non-blocking poll(POLLPRI, 0) guard in drain_fim_events"
fi

if grep -Fq '/usr/bin/amixer -D hw:0 sset "PCM" 127' "${INIT_DIR}/init" \
    && grep -Fq '/usr/bin/amixer -D hw:0 sset "Line" 4 unmute' "${INIT_DIR}/init" \
    && ! grep -Fq 'sset "Line" 127' "${INIT_DIR}/init" \
    && ! grep -Fq 'sset "PCM" 127 unmute' "${INIT_DIR}/init"; then
    pass "Drive #4 benchfix: /init configures TLV320 via -D hw:0 with PCM 127 (no invalid unmute) & Stock Line 4 (+4 dB, never Line 127)"
else
    fail "Drive #4 benchfix: /init still uses -c 0 / PCM unmute / Line 127 (+9 dB) instead of -D hw:0 PCM 127 + Line 4 unmute"
fi

# ---------------------------------------------------------------------------
# 16. Drive #5/#6 Camera Stock BT.656-4 Kernel Patch 0012, Zero Racing I2C & 2-Slot RGB565 Ping-Pong SHM
# ---------------------------------------------------------------------------
echo "[16/17] Drive #5/#6 ADV7182 kernel patch 0012 (Stock BT.656-4 + diff-CVBS), zero post-STREAMON I2C & 2-slot RGB565 ping-pong SHM"

if [ -f "$ADV_PATCH" ] \
    && grep -Fq 'ADV7182_EXTENDED_OUTPUT_CONTROL_BT656_4' "$ADV_PATCH" \
    && grep -Fq '0xD5' "$ADV_PATCH" \
    && grep -Fq 'ADV7182_VSYNC_FIELD_CTL_1_BT656_4' "$ADV_PATCH" \
    && grep -Fq '0x02' "$ADV_PATCH" \
    && grep -Fq 'ADV7182_REG_NTSC_V_BIT_BEGIN' "$ADV_PATCH" \
    && grep -Fq 'ADV7182_NTSC_V_BIT_BEGIN_DEFAULT' "$ADV_PATCH" \
    && grep -Fq '0x25' "$ADV_PATCH" \
    && grep -Fq 'ADV7180_NTSC_V_BIT_END_MANUAL_NVEND' "$ADV_PATCH" \
    && grep -Fq '0x4F' "$ADV_PATCH" \
    && ! grep -Fq 'ADV7182_NTSC_V_BIT_END_IMX_VSC2' "$ADV_PATCH" \
    && ! grep -Fq '0x85' "$ADV_PATCH" \
    && grep -Fq 'ADV7182_REG_DRIVE_STRENGTH' "$ADV_PATCH" \
    && grep -Fq 'adi,default-input' "$ADV_PATCH" \
    && grep -Fq 'select_input(state, state->input)' "$ADV_PATCH" \
    && grep -Fq 'adv7180_select_page(state, 0)' "$ADV_PATCH"; then
    pass "Drive #6: kernel patch 0012 sets exact Stock Mazda BT.656-4 (0x04=0xD5, 0x31=0x02 NEWAVMODE=0, 0xE5=0x25, 0xE6=0x4F), black free-run, 0xF4=0x00, adi,default-input diff-CVBS & IRQ page-0 restore"
else
    fail "Drive #6: kernel patch 0012 missing Stock BT.656-4 (0x04=0xD5, 0x31=0x02, 0xE5=0x25, 0xE6=0x4F) / diff-CVBS / page-0 restore hunks or still contains 0x85 NEWAVMODE"
fi

if grep -Fq 'adi,force-bt656-4;' "$DTS_FILE" \
    && grep -Fq 'adi,default-input = <0x0e>;' "$DTS_FILE"; then
    pass "Drive #5/#6: imx6q-mazda-cmu.dts declares adi,force-bt656-4 & adi,default-input = <0x0e> (diff CVBS AIN1/AIN2)"
else
    fail "Drive #5/#6: imx6q-mazda-cmu.dts missing adi,force-bt656-4 or adi,default-input = <0x0e>"
fi

p12_hits="$(grep -Fc '0012-media-adv7180-adv7182-bt656-4-diff-cvbs.patch' "$BUILD_SH" || true)"
if [ "$p12_hits" -ge 2 ] \
    && grep -Fq 'ADV7182_EXTENDED_OUTPUT_CONTROL_BT656_4' "$BUILD_SH" \
    && grep -Fq 'ADV7182_VSYNC_FIELD_CTL_1_BT656_4' "$BUILD_SH" \
    && grep -Fq 'ADV7182_NTSC_V_BIT_BEGIN_DEFAULT' "$BUILD_SH" \
    && grep -Fq '! grep -Fq "ADV7182_NTSC_V_BIT_END_IMX_VSC2"' "$BUILD_SH"; then
    pass "Drive #6: build-cmu-image.sh preflights, applies (--fuzz=0), and fail-closed gates Stock BT.656-4 kernel patch 0012"
else
    fail "Drive #6: build-cmu-image.sh missing Stock BT.656-4 patch 0012 wiring or PATCH_GATE_VIOLATION markers (hits=${p12_hits})"
fi

if grep -Fq 'cam_shm_rgb565.h' "$CAM_SRC" \
    && grep -Fq 'cam_shm_publish_slot' "$CAM_SRC" \
    && grep -Fq 'cam_convert_yuv422_row_to_rgb565' "$CAM_SRC" \
    && grep -Fq 'CAM_SHM_TOTAL_BYTES' "$CAM_SRC" \
    && grep -Fq 'GL_V4L2_CID_IMX_FIM_TOL_MAX, 2500' "$CAM_SRC" \
    && grep -Fq 'fps_x10=%u' "$CAM_SRC" \
    && ! grep -Fq 'adv7182_reapply_regs' "$CAM_SRC" \
    && ! grep -Fq 'adv7182_write_reg' "$CAM_SRC"; then
    pass "Drive #5/#6: greenlight_v4l2_cam.c publishes 2-slot 720x480 RGB565 ping-pong SHM with FIM TOL_MAX=2500, fps_x10 telemetry & ZERO raw I2C writes"
else
    fail "Drive #5/#6: greenlight_v4l2_cam.c missing RGB565 ping-pong SHM, FIM TOL_MAX=2500, fps_x10 telemetry, or still performs raw I2C writes"
fi

if command -v cc >/dev/null 2>&1; then
    if cc -std=c11 -Wall -Wextra -Werror -O2 \
        "${REPO_DIR}/tools/greenlight-v4l2-cam/test_cam_shm_rgb565.c" \
        -o "${TMP_ROOT}/test_cam_shm_rgb565" >/dev/null 2>&1 \
        && "${TMP_ROOT}/test_cam_shm_rgb565" >/dev/null 2>&1; then
        pass "Drive #5/#6: tools/greenlight-v4l2-cam/test_cam_shm_rgb565.c host unit tests PASS (RGB565 LUT, 64B header, 2-slot ping-pong isolation)"
    else
        fail "Drive #5/#6: tools/greenlight-v4l2-cam/test_cam_shm_rgb565.c failed to compile or pass"
    fi
fi

# ---------------------------------------------------------------------------
# 17. Drive #6 /dev/video6 (CSI1->IC_PRP->IC_PRPVF), CKO2 12MHz Pin, Stock Mic Gain & Audio/Clock Diag
# ---------------------------------------------------------------------------
echo "[17/17] Drive #6 /dev/video6 unconditional zero-roll pipeline, CKO2 12MHz pin, Stock mic gain & audio/clock diag"

if grep -Fq '[ -c /dev/video6 ]' "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_csi1':2->'ipu2_csi1 capture':0[0]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_csi1':1->'ipu2_ic_prp':0[1]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_ic_prp':2->'ipu2_ic_prpvf':0[1]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_ic_prpvf':1->'ipu2_ic_prpvf capture':0[1]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_csi1':1[fmt:AYUV8_1X32/720x480@1001/30000 field:seq-bt]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_ic_prp':0[fmt:AYUV8_1X32/720x480 field:seq-bt]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_ic_prpvf':0[fmt:AYUV8_1X32/720x480 field:seq-bt]" "${INIT_DIR}/init" \
    && grep -Fq "'ipu2_ic_prpvf':1[fmt:AYUV8_1X32/720x480 field:seq-bt]" "${INIT_DIR}/init" \
    && grep -Fq '/usr/bin/greenlight-v4l2-cam /dev/video6' "${INIT_DIR}/init" \
    && ! grep -Fq '/usr/bin/greenlight-v4l2-cam /dev/video7' "${INIT_DIR}/init"; then
    pass "Drive #6: /init wires CSI1->IC_PRP->IC_PRPVF (/dev/video6, 720x480 seq-bt), explicitly disables /dev/video7 & launches greenlight-v4l2-cam /dev/video6"
else
    fail "Drive #6: /init missing /dev/video6 CSI1->IC_PRP->IC_PRPVF media-ctl pipeline, /dev/video7 disable, or /dev/video6 launch"
fi

if grep -Fq '#define DEFAULT_DEV "/dev/video6"' "$CAM_SRC" \
    && grep -Fq 'V4L2_FIELD_INTERLACED_BT' "$CAM_SRC" \
    && grep -Fq 'open_v4l_subdev_by_names' "$CAM_SRC" \
    && grep -Fq 'is_v4l_subdev_entry' "$CAM_SRC" \
    && grep -Fq '"ipu2_csi1"' "$CAM_SRC" \
    && grep -Fq '"adv7182 1-0020"' "$CAM_SRC" \
    && grep -Fq 'V4L2_CAM_FIM: standby via=csi_ic' "$CAM_SRC"; then
    pass "Drive #6: greenlight_v4l2_cam.c defaults to /dev/video6 (INTERLACED_BT) with quiet subdev FIM/Fast-Switch fallback & zero warning spam"
else
    fail "Drive #6: greenlight_v4l2_cam.c missing /dev/video6 default, INTERLACED_BT, or subdev FIM/Fast-Switch fallback"
fi

if grep -Fq 'IMX6QDL_CLK_CKO1_SEL' "$DTS_FILE" \
    && grep -Fq 'IMX6QDL_CLK_CKO>,' "$DTS_FILE" \
    && grep -Fq 'IMX6QDL_CLK_CKO1>,' "$DTS_FILE" \
    && grep -Fq 'IMX6QDL_CLK_CKO2_SEL' "$DTS_FILE" \
    && grep -Fq 'IMX6QDL_CLK_CKO2>;' "$DTS_FILE" \
    && grep -Fq 'IMX6QDL_CLK_OSC>;' "$DTS_FILE" \
    && grep -Fq '<12000000>;' "$DTS_FILE" \
    && grep -Fq 'clocks = <&clks IMX6QDL_CLK_CKO2>;' "$DTS_FILE" \
    && grep -Fq 'system-clock-fixed;' "$DTS_FILE" \
    && grep -Fq '*" 57 "*" 201 "*" 198 "*" 200 "*' "$BUILD_SH" \
    && grep -Fq 'must NEVER reparent CKO to CKO2(200)' "$BUILD_SH"; then
    pass "Drive #6: DTS pins CKO2_SEL->OSC @ 12 MHz + binds sound_codec CKO2 (keeping CKO->CKO1->CKIL 32.768 kHz untouched) with DTB gate"
else
    fail "Drive #6: DTS or build-cmu-image.sh missing CKO2 12 MHz pin, sound_codec CKO2 binding, or CKO->CKO1->CKIL safety guard"
fi

if grep -Fq "cset \"name='PGA Capture Volume'\" 0,0" "${INIT_DIR}/init" \
    && grep -Fq "cset \"name='PGA Capture Switch'\" on,on" "${INIT_DIR}/init" \
    && grep -Fq "cset \"name='Left PGA Mixer Line1L Switch'\" on" "${INIT_DIR}/init" \
    && grep -Fq "cset \"name='Right PGA Mixer Line1R Switch'\" on" "${INIT_DIR}/init"; then
    pass "Drive #6: /init sets exact Stock Mazda mic capture gain (PGA 0,0 = 0 dB, PGA Switch on,on, Line1L/1R on)"
else
    fail "Drive #6: /init missing exact Stock Mazda mic capture amixer cset controls"
fi

D6_USB="${TMP_ROOT}/d6-diag-usb"
D6_LOGS="${TMP_ROOT}/d6-diag-logs"
D6_STAGE="${TMP_ROOT}/d6-diag-stage"
D6_ADV="${TMP_ROOT}/d6-diag-adv.log"
D6_LOCK="${TMP_ROOT}/d6-diag.lock"
D6_CLK="${TMP_ROOT}/d6-clk-summary"
mkdir -p "$D6_USB" "$D6_LOGS"
: > "${D6_USB}/GREENLIGHT_DRIVE_DIAG"
cat > "${TMP_ROOT}/mock-codec-i2cdump.sh" << 'EOF'
#!/bin/sh
echo "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f"
echo "00: 00 00 00 10 04 00 00 00 00 00 00 01 00 00 00 00"
EOF
cat > "${TMP_ROOT}/mock-ccosr.sh" << 'EOF'
#!/bin/sh
echo "0x012E008E"
EOF
cat > "$D6_CLK" << 'EOF'
   clock                          enable_cnt  prepare_cnt        rate
   osc                                     5            5    24000000
      cko2_sel                             1            1    24000000
         cko2_podf                         1            1    12000000
            cko2                           1            1    12000000
   ckil                                    1            1       32768
      cko1_sel                             1            1       32768
         cko1                              1            1       32768
            cko                            1            1       32768
   pll4_audio                              1            1   663552000
      ssi1                                 1            1    60322909
   unrelated_gpu_clk                       0            0   528000000
EOF
chmod +x "${TMP_ROOT}/mock-codec-i2cdump.sh" "${TMP_ROOT}/mock-ccosr.sh"

GL_CMUBOOT_LOCK_DIR="$D6_LOCK" \
GL_DIAG_STAGE_DIR="$D6_STAGE" \
GL_DIAG_ADV_LOG="$D6_ADV" \
GL_DIAG_REVERSE_FILE="${TMP_ROOT}/no-rev-d6" \
GL_DIAG_GPIO43_FILE="${TMP_ROOT}/no-g43-d6" \
GL_DIAG_SHM_CAM="${TMP_ROOT}/no-shm-d6" \
GL_DIAG_LOG_SRC_DIR="$D6_LOGS" \
GL_DIAG_I2CDUMP_CMD="${TMP_ROOT}/mock-i2cdump.sh" \
GL_DIAG_CODEC_I2CDUMP_CMD="${TMP_ROOT}/mock-codec-i2cdump.sh" \
GL_DIAG_CCOSR_CMD="${TMP_ROOT}/mock-ccosr.sh" \
GL_DIAG_CLK_SUMMARY="$D6_CLK" \
    sh "${INIT_DIR}/drive-diag.sh" --dir "$D6_USB" --once >/dev/null 2>&1

D6_OUT="${D6_USB}/greenlight-drive-logs/latest"
if grep -Fq '=== TLV320AIC310x I2C dump (i2cdump -y -f 0 0x18 b) ===' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq '00: 00 00 00 10 04' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq '=== CCM_CCOSR (devmem 0x020c4060) ===' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq '0x012E008E' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq '=== clk_summary (cko|ssi1|pll4) ===' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'cko2' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'pll4_audio' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'ssi1' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && ! grep -Fq 'unrelated_gpu_clk' "${D6_OUT}/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'active camera node (/dev/video6:' "${D6_OUT}/camera-pipe.txt" 2>/dev/null; then
    pass "Drive #6: drive-diag.sh logs TLV320 0x18 dump, CCM_CCOSR, filtered cko|ssi1|pll4 clk_summary & /dev/video6 camera pipe"
else
    fail "Drive #6: drive-diag.sh missing TLV320 0x18, CCM_CCOSR, clk_summary, or /dev/video6 camera-pipe diagnostics"
fi

# ---------------------------------------------------------------------------
# 18. Drive #7: Patch 0013 SSI1 Reset, Full-Scan Quiet Wi-Fi Channel,
#     3-Hour Flight-Recorder Logging, Crash Archives & v4l2-cam Timestamps
# ---------------------------------------------------------------------------
echo "[18/18] Drive #7 SSI1 reset, Wi-Fi auto-channel, flight-recorder telemetry & crash archives"

# 18a: Patch 0013 + build-cmu-image.sh fail-closed gate
P0013="${REPO_DIR}/board/mazda-gen1/patches/0013-asoc-fsl-ssi-reset-stale-registers-on-probe.patch"
if [ -f "$P0013" ] \
    && grep -Fq 'fsl_ssi_imx_reset_stale_regs' "$P0013" \
    && grep -Fq 'writel(0, iomem + REG_SSI_SCR);' "$P0013" \
    && grep -Fq 'writel(0, iomem + REG_SSI_STCR);' "$P0013" \
    && grep -Fq 'writel(0, iomem + REG_SSI_SRCR);' "$P0013" \
    && grep -Fq '0013-asoc-fsl-ssi-reset-stale-registers-on-probe.patch' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && grep -Fq 'PATCH_GATE_VIOLATION: 0013' "${REPO_DIR}/scripts/build-cmu-image.sh"; then
    pass "Drive #7: Patch 0013 resets stale i.MX SSI1 Dual-FIFO regs pre-regmap & wired into build-cmu-image.sh gate"
else
    fail "Drive #7: Patch 0013 or build-cmu-image.sh fail-closed gate missing!"
fi

# 18b: select_quiet_wifi_channel() ±20 MHz overlap scoring + tie-break 6 -> 11 -> 1 (center Ch 6 preferred)
# shellcheck source=../board/mazda-gen1/init/lib-runtime.sh
. "${INIT_DIR}/lib-runtime.sh"
D7_GARAGE=$(printf 'BSS f4:1e:57:60:d0:b8(on wlan0)\n\tfreq: 2422\n\tsignal: -55.00 dBm\n\tSSID: Home1\nBSS f6:1e:57:60:e0:b8(on wlan0)\n\tfreq: 2422\n\tsignal: -56.00 dBm\n\tSSID: Home2\n' | select_quiet_wifi_channel)
assert_eq "$D7_GARAGE" "selected=11 ch1=2/-55 ch6=2/-55 ch11=0/none" \
    "Drive #7: Ch 3 (2422 MHz @ -55 dBm) overlaps Ch 1 & Ch 6 (±20 MHz) and selects clean Ch 11"

D7_EMPTY=$(printf '' | select_quiet_wifi_channel)
assert_eq "$D7_EMPTY" "selected=6 ch1=0/none ch6=0/none ch11=0/none" \
    "Drive #9: empty Wi-Fi scan tie-breaks deterministically 6 -> 11 -> 1 to center Ch 6"

D7_TIE16=$(printf 'BSS aa:11:22:33:44:55(on wlan0)\n\tfreq: 2462\n\tsignal: -50.00 dBm\n' | select_quiet_wifi_channel)
assert_eq "$D7_TIE16" "selected=6 ch1=0/none ch6=0/none ch11=1/-50" \
    "Drive #9: Ch 11 congested with Ch 1 & Ch 6 empty tie-breaks 6 -> 11 -> 1 to center Ch 6 (not edge Ch 1)"

D9_TIE111=$(printf 'BSS aa:11:22:33:44:66(on wlan0)\n\tfreq: 2437\n\tsignal: -50.00 dBm\n' | select_quiet_wifi_channel)
assert_eq "$D9_TIE111" "selected=11 ch1=0/none ch6=1/-50 ch11=0/none" \
    "Drive #9: Ch 6 congested with Ch 1 & Ch 11 empty tie-breaks 6 -> 11 -> 1 to Ch 11"

D9_ONLY1=$(printf 'BSS aa:11:22:33:44:66(on wlan0)\n\tfreq: 2437\n\tsignal: -50.00 dBm\nBSS aa:11:22:33:44:77(on wlan0)\n\tfreq: 2462\n\tsignal: -50.00 dBm\n' | select_quiet_wifi_channel)
assert_eq "$D9_ONLY1" "selected=1 ch1=0/none ch6=1/-50 ch11=1/-50" \
    "Drive #9: Ch 6 & Ch 11 congested with Ch 1 clean selects Ch 1"

D7_PICK6=$(printf 'BSS aa:01:02:03:04:05(on wlan0)\n\tfreq: 2462\n\tsignal: -52.00 dBm\nBSS aa:01:02:03:04:06(on wlan0)\n\tfreq: 2412\n\tsignal: -58.00 dBm\nBSS aa:01:02:03:04:07(on wlan0)\n\tfreq: 2437\n\tsignal: -85.00 dBm\n' | select_quiet_wifi_channel)
assert_eq "$D7_PICK6" "selected=6 ch1=1/-58 ch6=1/-85 ch11=1/-52" \
    "Drive #7: Ch 11 & Ch 1 strong vs Ch 6 weak selects Ch 6"

# 18c: /init dynamic Wi-Fi channel wiring & early pre-persist scan ordering
SCAN_LINE=$(grep -n 'iw dev wlan0 scan' "${INIT_DIR}/init" | head -n 1 | cut -d: -f1)
PERSIST_WAIT_LINE=$(grep -n '\[ -f /run/greenlight/persist-ready \]' "${INIT_DIR}/init" | head -n 1 | cut -d: -f1)
if grep -Fq 'channel=${WIFI_CH}' "${INIT_DIR}/init" \
    && grep -Fq '/run/greenlight/wifi-channel' "${INIT_DIR}/init" \
    && grep -Fq '/run/greenlight/wifi-auto-channel' "${INIT_DIR}/init" \
    && grep -Fq 'WIFI_AUTO_CHANNEL:' "${INIT_DIR}/init" \
    && grep -Fq 'WIFI_CH="6"' "${INIT_DIR}/init" \
    && grep -Fq 'cp_channel="6"' "${INIT_DIR}/init" \
    && [ -n "$SCAN_LINE" ] && [ -n "$PERSIST_WAIT_LINE" ] && [ "$SCAN_LINE" -lt "$PERSIST_WAIT_LINE" ]; then
    pass "Drive #9: /init runs early wlan0 scan before persist-ready wait, defaults to Ch 6 & publishes wifi-channel / WIFI_AUTO_CHANNEL"
else
    fail "Drive #9: /init missing early pre-persist scan ordering, Ch 6 default, or WIFI_AUTO_CHANNEL wiring (scan=${SCAN_LINE}, persist=${PERSIST_WAIT_LINE})"
fi

# 18d: supervise.sh crash archives on non-zero exit (never overwritten across rapid restarts)
D7_CRASH_DIR="${TMP_ROOT}/d7-crashes"
D7_SUP_RUN="${TMP_ROOT}/d7-sup-run"
D7_SUP_LOG="${TMP_ROOT}/d7-sup.log"
mkdir -p "$D7_CRASH_DIR" "$D7_SUP_RUN"
cat > "${TMP_ROOT}/d7-mock-dmesg.sh" << 'EOF'
#!/bin/sh
echo "[   12.345] MOCK_DMESG_LINE_FOR_CRASH_ARCHIVE"
EOF
chmod +x "${TMP_ROOT}/d7-mock-dmesg.sh"
GL_SUPERVISE_RUN_DIR="$D7_SUP_RUN" \
GL_SUPERVISE_CRASH_DIR="$D7_CRASH_DIR" \
GL_SUPERVISE_DMESG_CMD="${TMP_ROOT}/d7-mock-dmesg.sh" \
GL_SUPERVISE_MAX_RESTARTS=2 \
GL_SUPERVISE_BACKOFF_MAX=1 \
    sh "${INIT_DIR}/supervise.sh" d7-vpu "$D7_SUP_LOG" 65536 -- /bin/sh -c 'echo "VPU_FATAL_BOOM"; exit 42' >/dev/null 2>&1
D7_CR_COUNT=$(ls -1 "${D7_CRASH_DIR}"/crash-d7-vpu-*.txt 2>/dev/null | wc -l | tr -d ' \t\r\n')
D7_CR_FIRST=$(ls -1 "${D7_CRASH_DIR}"/crash-d7-vpu-*.txt 2>/dev/null | head -n 1 || true)
if [ "$D7_CR_COUNT" -eq 2 ] \
    && [ -n "$D7_CR_FIRST" ] \
    && grep -Fq 'CRASH_ARCHIVE: service=d7-vpu' "$D7_CR_FIRST" \
    && grep -Fq 'exit_code=42' "$D7_CR_FIRST" \
    && grep -Fq 'VPU_FATAL_BOOM' "$D7_CR_FIRST" \
    && grep -Fq 'MOCK_DMESG_LINE_FOR_CRASH_ARCHIVE' "$D7_CR_FIRST"; then
    pass "Drive #7: supervise.sh preserves distinct crash archives (rc + log tail + dmesg tail) on repeated non-zero exits"
else
    fail "Drive #7: supervise.sh crash archive failed (count=${D7_CR_COUNT}, first=${D7_CR_FIRST})"
fi

# Clean rc=0 exit must NOT create a crash archive
D7_CLEAN_CR="${TMP_ROOT}/d7-clean-crashes"
mkdir -p "$D7_CLEAN_CR"
GL_SUPERVISE_RUN_DIR="$D7_SUP_RUN" \
GL_SUPERVISE_CRASH_DIR="$D7_CLEAN_CR" \
GL_SUPERVISE_MAX_RESTARTS=1 \
    sh "${INIT_DIR}/supervise.sh" d7-ok "${TMP_ROOT}/d7-ok.log" 65536 -- /bin/sh -c 'exit 0' >/dev/null 2>&1
if [ -z "$(ls -1 "${D7_CLEAN_CR}"/crash-*.txt 2>/dev/null || true)" ]; then
    pass "Drive #7: supervise.sh does NOT emit crash archive on clean rc=0 exit"
else
    fail "Drive #7: supervise.sh unexpectedly emitted crash archive on rc=0 exit"
fi

# 18e: drive-diag.sh per-boot rotation (boot-001..boot-004 keeping max 3), 4 MiB retention,
#      telemetry.jsonl JSON validity (all 24 fields), zero I2C/BT hammering on periodic ticks,
#      first-audio heavy probe, and immediate crash archive flush!
D7_USB="${TMP_ROOT}/d7-usb"
D7_LOGS="${TMP_ROOT}/d7-logs"
D7_RUN="${TMP_ROOT}/d7-run"
D7_WLCORE="${TMP_ROOT}/d7-wlcore"
D7_THERM="${TMP_ROOT}/d7-thermal"
D7_PCM="${TMP_ROOT}/d7-pcm-status"
D7_AUTOCH="${TMP_ROOT}/d7-wifi-auto-channel"
D7_WIFICH="${TMP_ROOT}/d7-wifi-channel"
D7_CODEC_CNT="${TMP_ROOT}/d7-codec-count"
mkdir -p "$D7_USB" "$D7_LOGS" "$D7_RUN" "${D7_WLCORE}/phy0/wlcore"
: > "${D7_USB}/GREENLIGHT_DRIVE_DIAG"
echo "WIFI_AUTO_CHANNEL: selected=11 ch1=2/-55 ch6=2/-55 ch11=0/none elapsed_ms=185" > "$D7_AUTOCH"
echo "11" > "$D7_WIFICH"
echo "54321" > "$D7_THERM"
echo "state: PREPARED" > "$D7_PCM"
echo "1234" > "${D7_RUN}/greenlightd.pid"
echo "5678" > "${D7_RUN}/greenlight-vpu.pid"
echo "9999" > "${D7_RUN}/supervise-greenlightd.pid"
echo "17" > "${D7_WLCORE}/phy0/wlcore/retry_count"
echo "2" > "${D7_WLCORE}/phy0/wlcore/excessive_retries"
cat > "${D7_WLCORE}/phy0/wlcore/driver_state" << 'EOF'
tx_blocks_available = 40
sg_enabled = 1
ap_fw_ps_map = 0x0
recovery_count = 0
EOF
cat > "${TMP_ROOT}/d7-mock-iw.sh" << 'EOF'
#!/bin/sh
if [ "$3" = "info" ]; then
    echo "Interface wlan0"
    echo "	channel 11 (2462 MHz), width: 20 MHz, center1: 2462 MHz"
    echo "	txpower 20.00 dBm"
elif [ "$3" = "station" ]; then
    echo "Station 96:47:2c:7f:06:71 (on wlan0)"
    echo "	inactive time:	30 ms"
    echo "	rx packets:	21815"
    echo "	tx packets:	8712"
    echo "	tx retries:	26"
    echo "	tx failed:	1"
    echo "	rx drop misc:	0"
    echo "	signal avg:	-50 dBm"
    echo "	rx bitrate:	52.0 MBit/s MCS 5"
fi
EOF
cat > "${TMP_ROOT}/d7-mock-ssi1.sh" << 'EOF'
#!/bin/sh
echo "SCR(0x02028010)=0x0000105b STCR(0x0202801c)=0x0000028d SRCR(0x02028020)=0x0000020d CCM_CCGR5=0x000c0000"
EOF
cat > "${TMP_ROOT}/d7-mock-codec-cnt.sh" << EOF
#!/bin/sh
echo x >> "${D7_CODEC_CNT}"
echo "00: 00 00 00 10 04"
EOF
chmod +x "${TMP_ROOT}/d7-mock-iw.sh" "${TMP_ROOT}/d7-mock-ssi1.sh" "${TMP_ROOT}/d7-mock-codec-cnt.sh"

# Write a >512 KiB (700 KiB) carplay-rx.log to verify 4 MiB unclipped copy (start & end markers preserved!)
python3 - "${D7_LOGS}/carplay-rx.log" << 'PYEOF'
import sys
with open(sys.argv[1], "w") as f:
    f.write("D7_START_MINUTE_ZERO\n")
    f.write(("A" * 1023 + "\n") * 700)
    f.write("D7_END_HOUR_THREE\n")
PYEOF

# Run 4 simulated boots with MAX_BOOTS=3 -> boot-001 must be pruned, boot-002..004 kept!
for b_i in 1 2 3 4; do
    rm -f "${TMP_ROOT}/d7-telem-${b_i}.jsonl"
    GL_CMUBOOT_LOCK_DIR="${TMP_ROOT}/d7.lock" \
    GL_DIAG_STAGE_DIR="${TMP_ROOT}/d7-stage" \
    GL_DIAG_ADV_LOG="${TMP_ROOT}/d7-adv-${b_i}.log" \
    GL_DIAG_HEAVY_CAM="${TMP_ROOT}/d7-hcam-${b_i}.txt" \
    GL_DIAG_HEAVY_HW="${TMP_ROOT}/d7-hhw-${b_i}.txt" \
    GL_DIAG_TELEM_LOG="${TMP_ROOT}/d7-telem-${b_i}.jsonl" \
    GL_DIAG_REVERSE_FILE="${TMP_ROOT}/d7-no-rev" \
    GL_DIAG_GPIO43_FILE="${TMP_ROOT}/d7-no-g43" \
    GL_DIAG_SHM_CAM="${TMP_ROOT}/d7-no-shm" \
    GL_DIAG_LOG_SRC_DIR="$D7_LOGS" \
    GL_DIAG_RUN_DIR="$D7_RUN" \
    GL_DIAG_IW_CMD="${TMP_ROOT}/d7-mock-iw.sh" \
    GL_DIAG_WLCORE_ROOT="$D7_WLCORE" \
    GL_DIAG_WIFI_AUTO_CH_LOG="$D7_AUTOCH" \
    GL_DIAG_WIFI_CH_FILE="$D7_WIFICH" \
    GL_DIAG_SSI1_REGS_CMD="${TMP_ROOT}/d7-mock-ssi1.sh" \
    GL_DIAG_THERMAL_FILE="$D7_THERM" \
    GL_DIAG_PCM_STATUS_FILE="$D7_PCM" \
    GL_DIAG_CODEC_I2CDUMP_CMD="${TMP_ROOT}/d7-mock-codec-cnt.sh" \
    GL_DIAG_I2CDUMP_CMD="${TMP_ROOT}/mock-i2cdump.sh" \
    GL_DIAG_MAX_BOOTS=3 \
        sh "${INIT_DIR}/drive-diag.sh" --dir "$D7_USB" --once >/dev/null 2>&1
done

D7_LOGS_ROOT="${D7_USB}/greenlight-drive-logs"
if [ ! -d "${D7_LOGS_ROOT}/boot-001" ] \
    && [ -d "${D7_LOGS_ROOT}/boot-002" ] \
    && [ -d "${D7_LOGS_ROOT}/boot-003" ] \
    && [ -d "${D7_LOGS_ROOT}/boot-004" ] \
    && [ -f "${D7_LOGS_ROOT}/latest/telemetry.jsonl" ]; then
    pass "Drive #7: drive-diag.sh creates monotonic boot-<NNN>/ folders, prunes oldest beyond max_boots & updates latest/"
else
    fail "Drive #7: per-boot rotation failed: $(ls -1 "$D7_LOGS_ROOT" 2>/dev/null || true)"
fi

if grep -Fq 'D7_START_MINUTE_ZERO' "${D7_LOGS_ROOT}/boot-004/logs/carplay-rx.log" 2>/dev/null \
    && grep -Fq 'D7_END_HOUR_THREE' "${D7_LOGS_ROOT}/boot-004/logs/carplay-rx.log" 2>/dev/null \
    && grep -Fq 'WIFI_AUTO_CHANNEL: selected=11' "${D7_LOGS_ROOT}/boot-004/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'SCR(0x02028010)=0x0000105b' "${D7_LOGS_ROOT}/boot-004/bt-wifi-alsa.txt" 2>/dev/null \
    && grep -Fq 'excessive_retries = 2' "${D7_LOGS_ROOT}/boot-004/bt-wifi-alsa.txt" 2>/dev/null; then
    pass "Drive #7: drive-diag.sh preserves >512 KiB (4 MiB cap) service logs + WIFI_AUTO_CHANNEL + SSI1 regs + wlcore stats"
else
    fail "Drive #7: drive-diag.sh clipped 700 KiB log or missed Drive #7 bt-wifi-alsa.txt sections"
fi

if python3 - "${D7_LOGS_ROOT}/boot-004/telemetry.jsonl" << 'PYEOF'
import json, sys
lines = [l.strip() for l in open(sys.argv[1]) if l.strip()]
assert len(lines) >= 1, "empty telemetry.jsonl"
row = json.loads(lines[-1])
expected_keys = {
    "uptime_s", "ch", "txpower", "rssi_avg", "rx_bitrate", "tx_pkts", "tx_retries",
    "tx_failed", "rx_pkts", "rx_drop", "inactive_ms", "wl_retries", "wl_exc",
    "ap_fw_ps", "sg_coex", "wl_recovery", "tx_blocks", "load1", "mem_free_mb",
    "soc_temp_mc", "ssi1_scr", "ssi1_stcr", "ssi1_srcr", "service_pids",
}
missing = expected_keys - set(row.keys())
assert not missing, f"missing keys: {missing}"
assert row["ch"] == 11, row["ch"]
assert row["txpower"] == 20.0, row["txpower"]
assert row["rssi_avg"] == -50, row["rssi_avg"]
assert row["rx_bitrate"] == "52.0 MBit/s MCS 5", row["rx_bitrate"]
assert row["tx_pkts"] == 8712 and row["tx_retries"] == 26 and row["tx_failed"] == 1
assert row["rx_pkts"] == 21815 and row["rx_drop"] == 0 and row["inactive_ms"] == 30
assert row["wl_retries"] == 17 and row["wl_exc"] == 2
assert row["ap_fw_ps"] == "0x0" and row["sg_coex"] == 1 and row["wl_recovery"] == 0 and row["tx_blocks"] == 40
assert row["soc_temp_mc"] == 54321
assert row["ssi1_scr"] == "0x0000105b" and row["ssi1_stcr"] == "0x0000028d" and row["ssi1_srcr"] == "0x0000020d"
assert row["service_pids"].get("greenlightd") == 1234
assert row["service_pids"].get("greenlight-vpu") == 5678
assert "supervise-greenlightd" not in row["service_pids"]
PYEOF
then
    pass "Drive #7: telemetry.jsonl parses as strict JSON with all 24 flight-recorder fields accurate"
else
    fail "Drive #7: telemetry.jsonl validation failed: $(cat "${D7_LOGS_ROOT}/boot-004/telemetry.jsonl" 2>/dev/null || true)"
fi

# Verify daemon mode: ZERO periodic I2C hammering across multiple telemetry/flush ticks,
# ONCE-only heavy probe on first PCM RUNNING, and immediate crash archive flush!
mkdir -p "${TMP_ROOT}/d7-bin"
cat > "${TMP_ROOT}/d7-bin/usleep" << 'EOF'
#!/bin/sh
sleep 0.05
EOF
chmod +x "${TMP_ROOT}/d7-bin/usleep"
rm -f "$D7_CODEC_CNT" "${TMP_ROOT}/d7-daemon-telem.jsonl"
echo "state: PREPARED" > "$D7_PCM"
PATH="${TMP_ROOT}/d7-bin:${PATH}" \
GL_CMUBOOT_LOCK_DIR="${TMP_ROOT}/d7.lock" \
GL_DIAG_STAGE_DIR="${TMP_ROOT}/d7-dstage" \
GL_DIAG_ADV_LOG="${TMP_ROOT}/d7-dadv.log" \
GL_DIAG_HEAVY_CAM="${TMP_ROOT}/d7-dhcam.txt" \
GL_DIAG_HEAVY_HW="${TMP_ROOT}/d7-dhhw.txt" \
GL_DIAG_TELEM_LOG="${TMP_ROOT}/d7-daemon-telem.jsonl" \
GL_DIAG_REVERSE_FILE="${TMP_ROOT}/d7-no-rev" \
GL_DIAG_GPIO43_FILE="${TMP_ROOT}/d7-no-g43" \
GL_DIAG_SHM_CAM="${TMP_ROOT}/d7-no-shm" \
GL_DIAG_LOG_SRC_DIR="$D7_LOGS" \
GL_DIAG_RUN_DIR="$D7_RUN" \
GL_DIAG_IW_CMD="${TMP_ROOT}/d7-mock-iw.sh" \
GL_DIAG_WLCORE_ROOT="$D7_WLCORE" \
GL_DIAG_WIFI_AUTO_CH_LOG="$D7_AUTOCH" \
GL_DIAG_WIFI_CH_FILE="$D7_WIFICH" \
GL_DIAG_SSI1_REGS_CMD="${TMP_ROOT}/d7-mock-ssi1.sh" \
GL_DIAG_THERMAL_FILE="$D7_THERM" \
GL_DIAG_PCM_STATUS_FILE="$D7_PCM" \
GL_DIAG_CODEC_I2CDUMP_CMD="${TMP_ROOT}/d7-mock-codec-cnt.sh" \
GL_DIAG_I2CDUMP_CMD="${TMP_ROOT}/mock-i2cdump.sh" \
GL_DIAG_POLL_US=50000 \
GL_DIAG_TELEM_TICKS=2 \
GL_DIAG_FLUSH_TICKS=4 \
GL_DIAG_MAX_BOOTS=5 \
    sh "${INIT_DIR}/drive-diag.sh" --dir "$D7_USB" >/dev/null 2>&1 &
D7_PID=$!
sleep 0.65
CODEC_AFTER_TICKS=$(wc -l < "$D7_CODEC_CNT" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
TELEM_ROWS_MID=$(wc -l < "${TMP_ROOT}/d7-daemon-telem.jsonl" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
# Trigger first CarPlay audio active + new crash archive!
echo "state: RUNNING" > "$D7_PCM"
echo "CRASH_ARCHIVE: service=greenlight-vpu exit_code=139" > "${D7_LOGS}/crash-greenlight-vpu-99.txt"
sleep 0.45
CODEC_AFTER_AUDIO=$(wc -l < "$D7_CODEC_CNT" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
kill -TERM "$D7_PID" 2>/dev/null || true
wait "$D7_PID" 2>/dev/null || true

if [ "$CODEC_AFTER_TICKS" -eq 1 ] \
    && [ "$TELEM_ROWS_MID" -ge 2 ] \
    && [ "$CODEC_AFTER_AUDIO" -eq 2 ] \
    && [ -f "${D7_LOGS_ROOT}/boot-005/logs/crash-greenlight-vpu-99.txt" ] \
    && [ -f "${D7_LOGS_ROOT}/latest/logs/crash-greenlight-vpu-99.txt" ]; then
    pass "Drive #7: zero periodic I2C hammering (1x boot, 1x first-audio), continuous telemetry rows & immediate crash flush"
else
    fail "Drive #7: daemon telemetry/heavy-probe gating failed (codec_ticks=${CODEC_AFTER_TICKS}, telem_mid=${TELEM_ROWS_MID}, codec_audio=${CODEC_AFTER_AUDIO})"
fi

# 18f: greenlight-v4l2-cam unified monotonic timestamps + untouched restart_stream() on adv7182_in_lock
if grep -Fq 'static void cam_log(' "${REPO_DIR}/tools/greenlight-v4l2-cam/greenlight_v4l2_cam.c" \
    && grep -Fq '[%llu.%03llu] %s' "${REPO_DIR}/tools/greenlight-v4l2-cam/greenlight_v4l2_cam.c" \
    && grep -Fq 'restart_stream(fd, nbufs, "adv7182_in_lock")' "${REPO_DIR}/tools/greenlight-v4l2-cam/greenlight_v4l2_cam.c"; then
    pass "Drive #7: greenlight-v4l2-cam uses unified CLOCK_MONOTONIC cam_log() and preserves adv7182_in_lock resync"
else
    fail "Drive #7: greenlight-v4l2-cam missing monotonic cam_log() or adv7182_in_lock resync"
fi

# ---------------------------------------------------------------------------
# 19. Drive #9: Patch 0014 wlcore AP CAM + Open Connect hostapd & TCP Parity
# ---------------------------------------------------------------------------
echo "[19/20] Drive #9 Patch 0014 wlcore AP CAM & Open Connect Wi-Fi/TCP Parity"

P0014="${REPO_DIR}/board/mazda-gen1/patches/0014-wlcore-ap-sleep-auth-cam.patch"
if [ -f "$P0014" ] \
    && grep -Fq 'wl1271_acx_sleep_auth(wl, WL1271_PSM_CAM);' "$P0014" \
    && grep -Fq '0014-wlcore-ap-sleep-auth-cam.patch' "${REPO_DIR}/scripts/build-cmu-image.sh" \
    && grep -Fq 'PATCH_GATE_VIOLATION: 0014' "${REPO_DIR}/scripts/build-cmu-image.sh"; then
    pass "Drive #9: Patch 0014 forces AP WL1271_PSM_CAM (sleep_auth=0) & wired into build-cmu-image.sh fail-closed gate"
else
    fail "Drive #9: Patch 0014 or build-cmu-image.sh fail-closed gate missing!"
fi

if grep -Fq 'beacon_int=40' "${INIT_DIR}/init" \
    && ! grep -Fq 'beacon_int=20' "${INIT_DIR}/init" \
    && grep -Fq 'uapsd_advertisement_enabled=0' "${INIT_DIR}/init" \
    && ! grep -Fq 'uapsd_advertisement_enabled=1' "${INIT_DIR}/init" \
    && grep -Fq 'wpa_group_rekey=86400' "${INIT_DIR}/init" \
    && grep -Fq 'tx_queue_data0_aifs=1' "${INIT_DIR}/init" \
    && grep -Fq 'tx_queue_data1_aifs=1' "${INIT_DIR}/init" \
    && grep -Fq 'tx_queue_data2_cwmax=63' "${INIT_DIR}/init" \
    && grep -Fq 'wmm_enabled=1' "${INIT_DIR}/init" \
    && grep -Fq 'ieee80211n=1' "${INIT_DIR}/init" \
    && grep -Fq 'dtim_period=1' "${INIT_DIR}/init" \
    && grep -Fq 'channel=${WIFI_CH}' "${INIT_DIR}/init" \
    && grep -Fq 'tcp_rmem "4096 262144 1048576"' "${INIT_DIR}/init" \
    && grep -Fq 'tcp_wmem "4096 65536 770048"' "${INIT_DIR}/init" \
    && ! grep -Fq 'interworking=' "${INIT_DIR}/init" \
    && ! grep -Fq 'venue_group=' "${INIT_DIR}/init" \
    && ! grep -Fq 'venue_type=' "${INIT_DIR}/init"; then
    pass "Drive #9: /init uses Open Connect parity (beacon_int=40, uapsd=0, AP EDCA tx_queue_data*, wpa_group_rekey=86400, bounded tcp_rmem/wmem)"
else
    fail "Drive #9: /init hostapd/sysctl template failed Open Connect parity check!"
fi

if grep -Fq 'beacon_int = 40' "${REPO_DIR}/scripts/bench-e2e.sh" \
    && ! grep -Fq 'beacon_int = 20' "${REPO_DIR}/scripts/bench-e2e.sh"; then
    pass "Drive #9: bench-e2e.sh wifi_ofdm_beacon gate restored to beacon_int = 40"
else
    fail "Drive #9: bench-e2e.sh still expects regressed beacon_int = 20!"
fi

# 20: Drive #8 Track 4 — On-Demand FAT32 Live-USB Persistence & Shared Lock Helpers
echo "[20/20] Drive #8 On-Demand FAT32 Live-USB Persistence Helpers"
D8_ROOT="${TMP_ROOT}/d8-liveusb"
D8_USB="${D8_ROOT}/usb"
D8_RUN="${D8_ROOT}/run"
D8_BZ="${D8_ROOT}/bluez"
D8_CP="${D8_ROOT}/carplay"
D8_MNT="${D8_ROOT}/mnt"
D8_LOCK="${D8_ROOT}/usb-fat32.lock"
D8_CALLS="${D8_ROOT}/persist-calls.log"
D8_LOG="${D8_ROOT}/persist-init.log"
mkdir -p "$D8_USB" "$D8_RUN" "$D8_BZ" "$D8_CP" "$D8_MNT"
touch "${D8_USB}/cmu-boot.toml" "${D8_USB}/greenlight-boot"

# 20a: run_with_usb_fat32_lock mutual exclusion (holder blocks contender -> returns 75!)
sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_with_usb_fat32_lock '${D8_LOCK}' 2 sleep 1" &
D8_HOLD_PID=$!
sleep 0.15
D8_CONTEND_RC=0
sh -c ". '${INIT_DIR}/lib-runtime.sh'; run_with_usb_fat32_lock '${D8_LOCK}' 0 true" >/dev/null 2>&1 || D8_CONTEND_RC=$?
wait "$D8_HOLD_PID" || true
if [ "$D8_CONTEND_RC" -eq 75 ]; then
    pass "Drive #8: run_with_usb_fat32_lock blocks concurrent contender while live holder runs (rc=75)"
else
    fail "Drive #8: run_with_usb_fat32_lock expected rc=75 on contention, got rc=${D8_CONTEND_RC}"
fi

# 20b: init_live_usb_persistence first-boot path (vault_complete=0 -> restore -> wifi-psk -> publish live-usb-dev)
cat > "${D8_ROOT}/mock-persist.sh" << EOF
#!/bin/sh
echo "\$*" >> "${D8_CALLS}"
sub="\$1"
shift
out=""
while [ "\$#" -gt 0 ]; do
    case "\$1" in
        --out|--wifi-psk-out) out="\$2"; shift 2 ;;
        *) shift ;;
    esac
done
case "\$sub" in
    restore)
        exit 0
        ;;
    status)
        exit 0
        ;;
    wifi-psk)
        if [ -e "${D8_RUN}/live-usb-dev" ]; then
            echo "LIVE_USB_DEV_PUBLISHED_TOO_EARLY" >> "${D8_CALLS}"
        fi
        if [ -n "\$out" ]; then
            printf 'LiveUsbPersistedPsk88\n' > "\$out"
        fi
        exit 0
        ;;
esac
exit 1
EOF
chmod +x "${D8_ROOT}/mock-persist.sh"
: > "$D8_CALLS"
if GL_PERSIST_BIN="${D8_ROOT}/mock-persist.sh" GL_PERSIST_INIT_LOG="$D8_LOG" \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; init_live_usb_persistence '${D8_USB}' '${D8_RUN}' '${D8_BZ}' '${D8_CP}' '${D8_MNT}' '${D8_LOCK}' 0" >/dev/null 2>&1; then
    D8_PUB="$(cat "${D8_RUN}/live-usb-dev" 2>/dev/null || true)"
    D8_PSK="$(cat "${D8_RUN}/wifi-psk" 2>/dev/null || true)"
    if [ "$D8_PUB" = "$D8_USB" ] && [ "$D8_PSK" = "LiveUsbPersistedPsk88" ] \
        && grep -Fq "restore --live-usb-dir ${D8_USB}" "$D8_CALLS" \
        && grep -Fq "wifi-psk --live-usb-dir ${D8_USB}" "$D8_CALLS" \
        && ! grep -Fq "LIVE_USB_DEV_PUBLISHED_TOO_EARLY" "$D8_CALLS"; then
        pass "Drive #8: init_live_usb_persistence (first boot) runs RO restore, pins Wi-Fi PSK, then publishes live-usb-dev"
    else
        fail "Drive #8: init_live_usb_persistence first-boot mismatch (pub=${D8_PUB}, psk=${D8_PSK})"
    fi
else
    fail "Drive #8: init_live_usb_persistence returned non-zero on valid mock Live-USB"
fi

# 20c: init_live_usb_persistence warm-boot path (vault_complete=1 + existing PSK -> RO status only, ZERO RW wifi-psk burst!)
: > "$D8_CALLS"
rm -f "${D8_RUN}/live-usb-dev"
if GL_PERSIST_BIN="${D8_ROOT}/mock-persist.sh" GL_PERSIST_INIT_LOG="$D8_LOG" \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; init_live_usb_persistence '${D8_USB}' '${D8_RUN}' '${D8_BZ}' '${D8_CP}' '${D8_MNT}' '${D8_LOCK}' 1" >/dev/null 2>&1; then
    D8_PUB2="$(cat "${D8_RUN}/live-usb-dev" 2>/dev/null || true)"
    if [ "$D8_PUB2" = "$D8_USB" ] \
        && grep -Fq "status --live-usb-dir ${D8_USB}" "$D8_CALLS" \
        && ! grep -Fq "restore " "$D8_CALLS" \
        && ! grep -Fq "wifi-psk " "$D8_CALLS"; then
        pass "Drive #8: init_live_usb_persistence (vault_complete=1) runs strictly RO status and avoids overwriting live BlueZ/FAT32"
    else
        fail "Drive #8: init_live_usb_persistence warm-boot calls unexpected: $(cat "$D8_CALLS")"
    fi
else
    fail "Drive #8: init_live_usb_persistence warm-boot returned non-zero"
fi

# 20d: init_live_usb_persistence fail-closed path (rejected stick must NOT publish live-usb-dev!)
cat > "${D8_ROOT}/mock-persist-fail.sh" << 'EOF'
#!/bin/sh
exit 1
EOF
chmod +x "${D8_ROOT}/mock-persist-fail.sh"
D8_RUN_FAIL="${D8_ROOT}/run-fail"
mkdir -p "$D8_RUN_FAIL"
if GL_PERSIST_BIN="${D8_ROOT}/mock-persist-fail.sh" GL_PERSIST_INIT_LOG="$D8_LOG" \
    sh -c ". '${INIT_DIR}/lib-runtime.sh'; init_live_usb_persistence '${D8_USB}' '${D8_RUN_FAIL}' '${D8_BZ}' '${D8_CP}' '${D8_MNT}' '${D8_LOCK}' 0" >/dev/null 2>&1; then
    fail "Drive #8: init_live_usb_persistence must fail closed when greenlight-persist rejects device"
elif [ ! -e "${D8_RUN_FAIL}/live-usb-dev" ]; then
    pass "Drive #8: init_live_usb_persistence fails closed and never publishes live-usb-dev for rejected drives"
else
    fail "Drive #8: init_live_usb_persistence leaked live-usb-dev after rejection"
fi

echo ""
echo "=== Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
if [ "$FAIL_COUNT" -ne 0 ]; then
    exit 1
fi
