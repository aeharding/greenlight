#!/bin/sh
# Greenlight OS — Offline Runtime POSIX Shell Library (Issue #26)
#
# Strict POSIX sh (BusyBox ash / dash / macOS sh compatible) helpers for:
# - Fail-closed kernel cmdline parsing (production defaults: ZERO bench HTTP, ZERO telnetd, ZERO mock GPS)
# - Sector-aligned ext4 & FAT32 volume label discovery (zero dependency on blkid/udev)
# - Safe read-only GL_SYS_A/GL_SYS_B tree linking into / without overlayfs
# - Validated POSIX TZ resolution (never hardcoded to CST6CDT)
# - Validated last-paired iPhone Bluetooth MAC extraction for Warm Fast-Connect

GL_BENCH=0
GL_TELNET=0
GL_BENCH_OVERLAY=0
GL_BENCH_GPS=0
GL_VERBOSE=0
GL_SLOT="a"
GL_TZ_CMDLINE=""
GL_OVERLAY_URL=""
GL_BENCH_IP=""
GL_BENCH_GW=""

GL_BOOT_DEV=""
GL_BOOT_DISK=""
GL_SYS_A_DEV=""
GL_SYS_B_DEV=""
GL_DATA_DEV=""
GL_USB_MEDIA_DEV=""
GL_USB_MEDIA_FSTYPE=""

# Emit CLOCK_MONOTONIC microsecond milestone aligned with greenlight-boot-prof (#3).
boot_stage() {
    stage_name="$1"
    if [ -r /proc/uptime ]; then
        us=$(awk '{printf "%.0f", $1 * 1000000}' /proc/uptime 2>/dev/null || echo 0)
    else
        us=0
    fi
    echo "BOOT_STAGE ${stage_name} ${us}"
}

validate_posix_tz() {
    tz="$1"
    [ -n "$tz" ] || return 1
    [ "${#tz}" -le 64 ] || return 1
    case "$tz" in
        /*|-*|*..*|*[!A-Za-z0-9_+,.:/-]*)
            return 1
            ;;
    esac
    return 0
}

validate_ipv4() {
    ip_part="$1"
    old_ifs="$IFS"
    IFS="."
    # shellcheck disable=SC2086
    set -- $ip_part
    IFS="$old_ifs"
    [ "$#" -eq 4 ] || return 1
    for oct in "$1" "$2" "$3" "$4"; do
        case "$oct" in
            ""|*[!0-9]*) return 1 ;;
        esac
        [ "$oct" -ge 0 ] && [ "$oct" -le 255 ] || return 1
    done
    return 0
}

validate_ipv4_cidr() {
    cidr="$1"
    case "$cidr" in
        */*)
            ip_part="${cidr%%/*}"
            pfx="${cidr#*/}"
            ;;
        *)
            return 1
            ;;
    esac
    case "$pfx" in
        ""|*[!0-9]*) return 1 ;;
    esac
    [ "$pfx" -ge 1 ] && [ "$pfx" -le 32 ] || return 1
    validate_ipv4 "$ip_part"
}

validate_http_url() {
    url="$1"
    [ -n "$url" ] || return 1
    [ "${#url}" -le 256 ] || return 1
    case "$url" in
        http://*|https://*)
            ;;
        *)
            return 1
            ;;
    esac
    case "$url" in
        *[!A-Za-z0-9._:/+-]*)
            return 1
            ;;
    esac
    return 0
}

validate_bt_mac() {
    mac="$1"
    [ "${#mac}" -eq 17 ] || return 1
    case "$mac" in
        [0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f])
            ;;
        *)
            return 1
            ;;
    esac
    upper=$(printf '%s' "$mac" | tr 'a-f' 'A-F')
    case "$upper" in
        00:00:00:00:00:00|FF:FF:FF:FF:FF:FF)
            return 1
            ;;
    esac
    return 0
}

validate_wifi_psk() {
    psk="$1"
    len="${#psk}"
    [ "$len" -ge 8 ] && [ "$len" -le 63 ] || return 1
    # Reject control chars, newlines, and non-ASCII bytes
    cleaned=$(printf '%s' "$psk" | tr -cd '\040-\176')
    [ "$cleaned" = "$psk" ] || return 1
    return 0
}

# Parse kernel cmdline with strict fail-closed production defaults.
# Usage: parse_cmdline [/proc/cmdline]
parse_cmdline() {
    cmdline_file="${1:-/proc/cmdline}"
    GL_BENCH=0
    GL_TELNET=0
    GL_BENCH_OVERLAY=0
    GL_BENCH_GPS=0
    GL_VERBOSE=0
    GL_SLOT="a"
    GL_TZ_CMDLINE=""
    GL_OVERLAY_URL=""
    GL_BENCH_IP=""
    GL_BENCH_GW=""

    [ -r "$cmdline_file" ] || return 0
    raw_cmd=$(cat "$cmdline_file" 2>/dev/null || true)

    for tok in $raw_cmd; do
        case "$tok" in
            greenlight.bench=1)
                GL_BENCH=1
                ;;
            greenlight.telnet=1)
                GL_TELNET=1
                ;;
            greenlight.bench_overlay=1)
                GL_BENCH_OVERLAY=1
                ;;
            greenlight.bench_gps=1)
                GL_BENCH_GPS=1
                ;;
            greenlight.verbose=1)
                GL_VERBOSE=1
                ;;
            greenlight.slot=a)
                GL_SLOT="a"
                ;;
            greenlight.slot=b)
                GL_SLOT="b"
                ;;
            root=/dev/sd[a-z]2)
                GL_SLOT="a"
                ;;
            root=/dev/sd[a-z]3)
                GL_SLOT="b"
                ;;
            greenlight.tz=*)
                val="${tok#greenlight.tz=}"
                if validate_posix_tz "$val"; then
                    GL_TZ_CMDLINE="$val"
                fi
                ;;
            greenlight.overlay_url=*)
                val="${tok#greenlight.overlay_url=}"
                if validate_http_url "$val"; then
                    GL_OVERLAY_URL="$val"
                fi
                ;;
            greenlight.bench_ip=*)
                val="${tok#greenlight.bench_ip=}"
                if validate_ipv4_cidr "$val"; then
                    GL_BENCH_IP="$val"
                fi
                ;;
            greenlight.bench_gw=*)
                val="${tok#greenlight.bench_gw=}"
                if validate_ipv4 "$val"; then
                    GL_BENCH_GW="$val"
                fi
                ;;
        esac
    done
}

# Resolve POSIX TZ cleanly: cmdline -> GL_DATA persisted file -> UTC0.
# NEVER hardcodes Madison / CST6CDT.
resolve_timezone() {
    cmdline_tz="$1"
    data_dir="$2"

    if validate_posix_tz "$cmdline_tz"; then
        printf '%s\n' "$cmdline_tz"
        return 0
    fi

    if [ -n "$data_dir" ]; then
        for cand in "$data_dir/greenlight-data/timezone" "$data_dir/etc/TZ"; do
            if [ -f "$cand" ] && [ ! -L "$cand" ] && [ -r "$cand" ]; then
                val=$(head -n 1 "$cand" 2>/dev/null | tr -d '\r\n ')
                if validate_posix_tz "$val"; then
                    printf '%s\n' "$val"
                    return 0
                fi
            fi
        done
    fi

    printf 'UTC0\n'
}

# Read per-car CSPRNG WPA2 PSK from /run/greenlight/wifi-psk or GL_DATA (#27), falling back
# to a fresh BusyBox-universal CSPRNG passphrase (NEVER a hardcoded static passphrase!).
read_wifi_psk() {
    data_dir="$1"
    for cand in "/run/greenlight/wifi-psk" "/run/greenlight/wifi.psk" "$data_dir/greenlight-data/wifi_psk"; do
        if [ -f "$cand" ] && [ ! -L "$cand" ] && [ -r "$cand" ]; then
            val=$(head -n 1 "$cand" 2>/dev/null | tr -d '\r\n')
            if validate_wifi_psk "$val"; then
                printf '%s\n' "$val"
                return 0
            fi
        fi
    done
    # BusyBox + POSIX-universal CSPRNG fallback (zero hardcoded PSK, works without GNU/DESKTOP od)
    fallback=$(LC_ALL=C tr -dc 'A-Za-z0-9' < /dev/urandom 2>/dev/null | head -c 20 || true)
    if validate_wifi_psk "$fallback"; then
        printf '%s\n' "$fallback"
        return 0
    fi
    return 1
}

# Discover the most recently paired iPhone Bluetooth MAC for Warm Fast-Connect (#3 / #41).
# Sources (highest priority first):
#   1. ${GL_RUN_DIR:-/run/greenlight}/last-bt-mac (pre-staged RAM vault from greenlight-boot)
#   2. ${GL_CARPLAY_STATE_DIR:-/var/lib/greenlight/carplay}/bt-last.txt (carplay-rx BT cache)
#   3. <data_dir>/greenlight-data/last_paired_iphone_mac (plain single MAC)
#   4. <data_dir>/greenlight-data/carplay_pairings.glp (highest last_seen_epoch_s with bt_mac)
#   5. <bluez_dir>/*/*/info (restored BlueZ bonded device with [LinkKey] or Paired=true)
find_last_paired_bt_mac() {
    data_dir="$1"
    bluez_dir="${2:-/var/lib/bluetooth}"
    run_dir="${GL_RUN_DIR:-/run/greenlight}"
    carplay_dir="${GL_CARPLAY_STATE_DIR:-/var/lib/greenlight/carplay}"

    for mac_file in "$run_dir/last-bt-mac" "$carplay_dir/bt-last.txt"; do
        if [ -f "$mac_file" ] && [ ! -L "$mac_file" ] && [ -r "$mac_file" ]; then
            cand=$(head -n 1 "$mac_file" 2>/dev/null | tr -d '\r\n ')
            if validate_bt_mac "$cand"; then
                printf '%s\n' "$(printf '%s' "$cand" | tr 'a-f' 'A-F')"
                return 0
            fi
        fi
    done

    mac_file="$data_dir/greenlight-data/last_paired_iphone_mac"
    if [ -n "$data_dir" ] && [ -f "$mac_file" ] && [ ! -L "$mac_file" ] && [ -r "$mac_file" ]; then
        cand=$(head -n 1 "$mac_file" 2>/dev/null | tr -d '\r\n ')
        if validate_bt_mac "$cand"; then
            printf '%s\n' "$(printf '%s' "$cand" | tr 'a-f' 'A-F')"
            return 0
        fi
    fi

    if [ -n "$data_dir" ]; then
        for glp_file in "$data_dir/greenlight-data/carplay_pairings.glp" "$data_dir/greenlight-data/carplay_pairings.glp.bak"; do
            [ -f "$glp_file" ] && [ ! -L "$glp_file" ] && [ -r "$glp_file" ] || continue
            # Strip binary GLP1 header bytes AND newlines (greenlight-persist writes pretty-printed
            # multi-line JSON via serde_json::to_vec_pretty) so bt_mac and last_seen_epoch_s stay
            # inside the same '{' object chunk.
            cand=$( (LC_ALL=C tr -cd '\040-\176' < "$glp_file" 2>/dev/null; printf '\n') | awk '
                BEGIN { best_ts = -1; best_mac = "" }
                {
                    n = split($0, parts, "{")
                    for (i = 1; i <= n; i++) {
                        seg = parts[i]
                        mac = ""
                        ts = 0
                        if (match(seg, /"bt_mac"[[:space:]]*:[[:space:]]*"[0-9A-Fa-f:]+"/)) {
                            m = substr(seg, RSTART, RLENGTH)
                            sub(/.*"bt_mac"[[:space:]]*:[[:space:]]*"/, "", m)
                            sub(/".*/, "", m)
                            mac = m
                        }
                        if (match(seg, /"last_seen_epoch_s"[[:space:]]*:[[:space:]]*[0-9]+/)) {
                            t = substr(seg, RSTART, RLENGTH)
                            sub(/.*"last_seen_epoch_s"[[:space:]]*:[[:space:]]*/, "", t)
                            ts = t + 0
                        }
                        if (mac != "" && ts >= best_ts) {
                            best_ts = ts
                            best_mac = mac
                        }
                    }
                }
                END { if (best_mac != "") print best_mac }
            ' 2>/dev/null || true)
            if validate_bt_mac "$cand"; then
                printf '%s\n' "$(printf '%s' "$cand" | tr 'a-f' 'A-F')"
                return 0
            fi
        done
    fi

    if [ -d "$bluez_dir" ]; then
        for info in "$bluez_dir"/*/*/info; do
            [ -f "$info" ] && [ ! -L "$info" ] && [ -r "$info" ] || continue
            if grep -Eq '^(\[LinkKey\]|Paired=true)$' "$info" 2>/dev/null; then
                dev_dir=$(dirname "$info")
                cand=$(basename "$dev_dir")
                if validate_bt_mac "$cand"; then
                    printf '%s\n' "$(printf '%s' "$cand" | tr 'a-f' 'A-F')"
                    return 0
                fi
            fi
        done
    fi

    return 1
}

# Derive Mazda Gen-1 factory Bluetooth BD_ADDR from wlan0 MAC (48-bit subtract-1 with borrow).
compute_bt_mac_from_wlan_mac() {
    wmac="$1"
    validate_bt_mac "$wmac" || return 1
    old_ifs="$IFS"
    IFS=":"
    # shellcheck disable=SC2086
    set -- $wmac
    IFS="$old_ifs"
    [ "$#" -eq 6 ] || return 1
    b0=$((0x$1))
    b1=$((0x$2))
    b2=$((0x$3))
    b3=$((0x$4))
    b4=$((0x$5))
    b5=$((0x$6))
    if [ "$b5" -gt 0 ]; then
        b5=$((b5 - 1))
    else
        b5=255
        if [ "$b4" -gt 0 ]; then
            b4=$((b4 - 1))
        else
            b4=255
            if [ "$b3" -gt 0 ]; then
                b3=$((b3 - 1))
            else
                b3=255
                if [ "$b2" -gt 0 ]; then
                    b2=$((b2 - 1))
                else
                    b2=255
                fi
            fi
        fi
    fi
    res=$(printf '%02X:%02X:%02X:%02X:%02X:%02X' "$b0" "$b1" "$b2" "$b3" "$b4" "$b5")
    validate_bt_mac "$res" || return 1
    printf '%s\n' "$res"
}

# Resolve expected local Bluetooth adapter BD_ADDR for cold-boot WL1285Q 0xFC06 programming (#41/#42):
#   1. Bonded adapter directory under <bluez_dir>/<ADAPTER_MAC>/<PEER>/info (instant from vault/GL_DATA)
#   2. Sole valid-MAC adapter directory under <bluez_dir>/<ADAPTER_MAC>
#   3. Factory wlan0 MAC - 1 read from <wlan_addr_file>
find_expected_bt_adapter_mac() {
    bluez_dir="${1:-/var/lib/bluetooth}"
    wlan_addr_file="${2:-/sys/class/net/wlan0/address}"
    fallback_adapter=""
    adapter_count=0

    if [ -d "$bluez_dir" ]; then
        for ad in "$bluez_dir"/*; do
            [ -d "$ad" ] && [ ! -L "$ad" ] || continue
            cand=$(basename "$ad")
            validate_bt_mac "$cand" || continue
            upper=$(printf '%s' "$cand" | tr 'a-f' 'A-F')
            adapter_count=$((adapter_count + 1))
            fallback_adapter="$upper"
            for info in "$ad"/*/info; do
                [ -f "$info" ] && [ ! -L "$info" ] && [ -r "$info" ] || continue
                if grep -Eq '^(\[LinkKey\]|Paired=true)$' "$info" 2>/dev/null; then
                    printf '%s\n' "$upper"
                    return 0
                fi
            done
        done
        if [ "$adapter_count" -eq 1 ] && [ -n "$fallback_adapter" ]; then
            printf '%s\n' "$fallback_adapter"
            return 0
        fi
    fi

    if [ -f "$wlan_addr_file" ] && [ ! -L "$wlan_addr_file" ] && [ -r "$wlan_addr_file" ]; then
        wmac=$(head -n 1 "$wlan_addr_file" 2>/dev/null | tr -d '\r\n ')
        if bmac=$(compute_bt_mac_from_wlan_mac "$wmac"); then
            printf '%s\n' "$bmac"
            return 0
        fi
    fi

    return 1
}

# Verify <mountpoint> is actually mounted as ext4 (and matches <expected_dev> when provided).
# Prevents a FAT32 USB music stick auto-mounted at /mnt/data from shadowing real GL_DATA (#41 P0-2).
is_ext4_mount() {
    m_target="$1"
    m_expected_dev="${2:-}"
    m_mounts="${3:-/proc/mounts}"
    [ -r "$m_mounts" ] || return 1
    awk -v tgt="$m_target" -v edev="$m_expected_dev" '
        $2 == tgt && $3 == "ext4" && (edev == "" || $1 == edev) { found = 1; exit }
        END { exit(found ? 0 : 1) }
    ' "$m_mounts" 2>/dev/null
}

# Run BlueZ 5.66 btmgmt safely inside background subshells (where stdin is /dev/null).
# BlueZ bt_shell exits immediately on stdin EOF before async MGMT replies arrive (#41 P0-3);
# opening a temporary FIFO O_RDWR (`<>`) keeps fd 0 open with zero EOF and zero sleep procs.
run_btmgmt() {
    r_bin="$1"
    shift
    r_dir=$(mktemp -d "${TMPDIR:-/tmp}/gl-btmgmt.XXXXXX" 2>/dev/null || echo "")
    if [ -n "$r_dir" ] && [ -d "$r_dir" ]; then
        r_fifo="$r_dir/in"
        if mkfifo "$r_fifo" 2>/dev/null || mknod "$r_fifo" p 2>/dev/null; then
            if command -v timeout >/dev/null 2>&1; then
                timeout 2 "$r_bin" "$@" <> "$r_fifo"
            else
                "$r_bin" "$@" <> "$r_fifo"
            fi
            r_rc=$?
            rm -rf "$r_dir" 2>/dev/null || true
            return "$r_rc"
        fi
        rm -rf "$r_dir" 2>/dev/null || true
    fi
    if command -v timeout >/dev/null 2>&1; then
        timeout 2 "$r_bin" "$@"
    else
        "$r_bin" "$@"
    fi
}

# Deterministically program TI WL1285Q BD_ADDR via kernel MGMT public-addr (#41/#42 P0/P1-1/P0-3):
#   1. Wait for hci0 sysfs AND MGMT index readiness: either `btmgmt --index 0 info` returning a
#      valid addr (configured controller) OR `btmgmt --index 0 config` showing
#      `missing options: ... public-address` (HCI_UNCONFIGURED serdev controller when NVMEM=n).
#   2. Resolve expected Mazda adapter BD_ADDR (/var/lib/bluetooth bonded dir or wlan0 MAC - 1).
#   3. When configured & mismatched, run `power on` -> `power off` BEFORE `public-addr` to clear
#      Linux 7's 2 s post-HCI_SETUP HCI_AUTO_OFF window; when HCI_UNCONFIGURED, invoke
#      `public-addr` directly so kernel programs 0xFC06 and promotes hci0 to configured.
#   4. Poll `btmgmt --index 0 info` until the programmed BD_ADDR is active.
sync_bt_public_addr() {
    s_bluez_dir="${1:-/var/lib/bluetooth}"
    s_wlan_addr="${2:-/sys/class/net/wlan0/address}"
    s_hci_sysfs="${GL_HCI_SYSFS:-/sys/class/bluetooth/hci0}"
    s_btmgmt="${GL_BTMGMT_BIN:-/usr/bin/btmgmt}"
    s_no_sleep="${GL_BT_TEST_NO_SLEEP:-0}"

    [ -x "$s_btmgmt" ] || return 0

    s_i=0
    while [ "$s_i" -lt 150 ]; do
        [ -d "$s_hci_sysfs" ] && break
        [ "$s_no_sleep" = "1" ] && break
        usleep 20000
        s_i=$((s_i + 1))
    done
    [ -d "$s_hci_sysfs" ] || return 0

    s_cur_bt=""
    s_unconfigured=0
    s_i=0
    while [ "$s_i" -lt 150 ]; do
        s_cand=$(run_btmgmt "$s_btmgmt" --index 0 info 2>/dev/null | awk '/addr /{print toupper($2); exit}' || true)
        if [ -n "$s_cand" ] && validate_bt_mac "$s_cand"; then
            s_cur_bt="$s_cand"
            break
        fi
        if run_btmgmt "$s_btmgmt" --index 0 config 2>/dev/null | grep -Eq 'missing options:.*public-address'; then
            s_unconfigured=1
            break
        fi
        if [ "$s_no_sleep" = "1" ]; then
            s_i=$((s_i + 1))
            [ "$s_i" -ge 5 ] && break
            continue
        fi
        usleep 20000
        s_i=$((s_i + 1))
    done
    [ -n "$s_cur_bt" ] || [ "$s_unconfigured" -eq 1 ] || return 0

    s_target_bt=$(find_expected_bt_adapter_mac "$s_bluez_dir" "$s_wlan_addr" 2>/dev/null || true)
    if [ -z "$s_target_bt" ]; then
        s_j=0
        while [ "$s_j" -lt 75 ]; do
            [ -r "$s_wlan_addr" ] && break
            [ "$s_no_sleep" = "1" ] && break
            usleep 20000
            s_j=$((s_j + 1))
        done
        s_target_bt=$(find_expected_bt_adapter_mac "$s_bluez_dir" "$s_wlan_addr" 2>/dev/null || true)
    fi

    if [ -z "$s_target_bt" ] || ! validate_bt_mac "$s_target_bt"; then
        return 0
    fi
    if [ "$s_unconfigured" -eq 0 ] && [ "$s_cur_bt" = "$s_target_bt" ]; then
        return 0
    fi

    if [ "$s_unconfigured" -eq 0 ]; then
        run_btmgmt "$s_btmgmt" --index 0 power on >/dev/null 2>&1 || true
        run_btmgmt "$s_btmgmt" --index 0 power off >/dev/null 2>&1 || true
    fi
    if run_btmgmt "$s_btmgmt" --index 0 public-addr "$s_target_bt" >/dev/null 2>&1; then
        s_k=0
        while [ "$s_k" -lt 75 ]; do
            s_cand=$(run_btmgmt "$s_btmgmt" --index 0 info 2>/dev/null | awk '/addr /{print toupper($2); exit}' || true)
            if [ "$s_cand" = "$s_target_bt" ]; then
                s_cur_bt="$s_cand"
                break
            fi
            if [ "$s_no_sleep" = "1" ]; then
                s_k=$((s_k + 1))
                [ "$s_k" -ge 5 ] && break
                continue
            fi
            usleep 20000
            s_k=$((s_k + 1))
        done
        echo "BT_BDADDR_PROGRAMMED: hci0 addr=${s_cur_bt:-unknown} target=${s_target_bt}"
    fi
    return 0
}

# Return parent disk basename for a removable USB-mass-storage partition path, strictly
# rejecting ALL internal flash / MMC controllers (Zero-Brick defense-in-depth: on Mazda Gen-1,
# internal eMMC usdhc3 IS mmcblk0 while removable SD & USB ports sit behind usbh1 as /dev/sd*).
# Examples: /dev/sda1 -> sda, /dev/sdb12 -> sdb
# Rejects:  mmcblk*, mtd*, ubi*, loop*, ram*, zram*
disk_name_of_part() {
    base=$(basename "$1")
    case "$base" in
        mmcblk*|mtd*|ubi*|loop*|ram*|zram*)
            return 1
            ;;
        sd[a-z][0-9]*)
            # Strip trailing digits (sd[a-z] is 3 chars)
            printf '%s\n' "$(printf '%s' "$base" | cut -c1-3)"
            return 0
            ;;
        sd[a-z])
            printf '%s\n' "$base"
            return 0
            ;;
        *)
            return 1
            ;;
    esac
}

# Read ext4 volume label (s_volume_name[16]) using sector-aligned dd (zero blkid dependency).
# Stops at the first NUL byte so stale bytes after '\0' in s_volume_name[16] never corrupt matching.
# Prints label and returns 0 if ext4 superblock magic 0xEF53 (LE: 53 ef) matches; else returns 1.
read_ext4_label() {
    dev="$1"
    [ -r "$dev" ] || return 1
    magic=$(dd if="$dev" bs=512 skip=2 count=1 2>/dev/null | dd bs=1 skip=56 count=2 2>/dev/null | od -An -tx1 2>/dev/null | tr -d ' \t\n\r')
    [ "$magic" = "53ef" ] || return 1
    lbl=$(dd if="$dev" bs=512 skip=2 count=1 2>/dev/null | dd bs=1 skip=120 count=16 2>/dev/null | LC_ALL=C tr '\000' '\n' | head -n 1 | LC_ALL=C tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
    printf '%s\n' "$lbl"
    return 0
}

# Read FAT32/FAT16 BPB volume label using sector-aligned dd (zero blkid dependency).
# Prints label (may be empty if unlabeled) and returns 0 if valid FAT boot sector; else returns 1.
read_fat_label() {
    dev="$1"
    [ -r "$dev" ] || return 1
    sig=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=510 count=2 2>/dev/null | od -An -tx1 2>/dev/null | tr -d ' \t\n\r')
    [ "$sig" = "55aa" ] || return 1
    fs32=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=82 count=5 2>/dev/null | LC_ALL=C tr -cd 'A-Z0-9')
    if [ "$fs32" = "FAT32" ]; then
        lbl=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=71 count=11 2>/dev/null | LC_ALL=C tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
        printf '%s\n' "$lbl"
        return 0
    fi
    fs16=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=54 count=4 2>/dev/null | LC_ALL=C tr -cd 'A-Z0-9')
    if [ "$fs16" = "FAT1" ]; then
        lbl=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=43 count=11 2>/dev/null | LC_ALL=C tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
        printf '%s\n' "$lbl"
        return 0
    fi
    return 1
}

# Discover Greenlight SD card partitions (CMUBOOT, GL_SYS_A, GL_SYS_B, GL_DATA) AND any separate
# removable USB media partition (strictly excluding GL_BOOT_DISK so CMUBOOT never collides with /mnt/usb,
# and strictly scanning USB /dev/sd* so internal eMMC /dev/mmcblk* is NEVER touched).
# Usage: discover_storage_partitions [/dev]
discover_storage_partitions() {
    dev_dir="${1:-/dev}"
    GL_BOOT_DEV=""
    GL_BOOT_DISK=""
    GL_SYS_A_DEV=""
    GL_SYS_B_DEV=""
    GL_DATA_DEV=""
    GL_USB_MEDIA_DEV=""
    GL_USB_MEDIA_FSTYPE=""

    # Pass 1a: Lock onto the primary CMUBOOT FAT32 partition first so all system/data partitions
    # bind strictly to the same disk even if two Greenlight SD cards are attached simultaneously.
    for dev in "$dev_dir"/sd[a-z][0-9]*; do
        [ -e "$dev" ] || continue
        disk=$(disk_name_of_part "$dev") || continue
        if lbl=$(read_fat_label "$dev") && [ "$lbl" = "CMUBOOT" ]; then
            GL_BOOT_DEV="$dev"
            GL_BOOT_DISK="$disk"
            break
        fi
    done

    # Pass 1b: Identify GL_SYS_A, GL_SYS_B, GL_DATA bound to GL_BOOT_DISK (or lock GL_BOOT_DISK
    # on first hit if p1 was hand-formatted without BPB CMUBOOT label).
    for dev in "$dev_dir"/sd[a-z][0-9]*; do
        [ -e "$dev" ] || continue
        disk=$(disk_name_of_part "$dev") || continue
        if [ -n "$GL_BOOT_DISK" ] && [ "$disk" != "$GL_BOOT_DISK" ]; then
            continue
        fi

        if lbl=$(read_ext4_label "$dev"); then
            case "$lbl" in
                GL_SYS_A)
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    [ -z "$GL_SYS_A_DEV" ] && GL_SYS_A_DEV="$dev"
                    ;;
                GL_SYS_B)
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    [ -z "$GL_SYS_B_DEV" ] && GL_SYS_B_DEV="$dev"
                    ;;
                GL_DATA)
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    [ -z "$GL_DATA_DEV" ] && GL_DATA_DEV="$dev"
                    ;;
            esac
        fi
    done

    # Fallback: If GL_SYS_A/B/DATA identified GL_BOOT_DISK without a BPB "CMUBOOT" label,
    # check p1 on GL_BOOT_DISK (covers hand-formatted FAT32 partitions where BPB VolLab is "NO NAME").
    if [ -z "$GL_BOOT_DEV" ] && [ -n "$GL_BOOT_DISK" ]; then
        p1="$dev_dir/${GL_BOOT_DISK}1"
        if [ -e "$p1" ] && read_fat_label "$p1" >/dev/null 2>&1; then
            GL_BOOT_DEV="$p1"
        fi
    fi

    # Pass 2: Pick first non-boot removable USB media partition (NEVER on GL_BOOT_DISK!).
    for dev in "$dev_dir"/sd[a-z][0-9]* "$dev_dir"/sd[a-z]; do
        [ -e "$dev" ] || continue
        disk=$(disk_name_of_part "$dev") || continue

        # Skip the entire Greenlight OS SD card disk
        if [ -n "$GL_BOOT_DISK" ] && [ "$disk" = "$GL_BOOT_DISK" ]; then
            continue
        fi

        # If scanning a whole disk (/dev/sdb), skip it if partitioned (/dev/sdb1 exists)
        base=$(basename "$dev")
        case "$base" in
            sd[a-z])
                [ -e "${dev}1" ] && continue
                ;;
        esac

        if lbl=$(read_fat_label "$dev"); then
            case "$lbl" in
                CMUBOOT) continue ;;
            esac
            GL_USB_MEDIA_DEV="$dev"
            GL_USB_MEDIA_FSTYPE="vfat"
            break
        fi
        if lbl=$(read_ext4_label "$dev"); then
            case "$lbl" in
                GL_SYS_A|GL_SYS_B|GL_DATA) continue ;;
            esac
            GL_USB_MEDIA_DEV="$dev"
            GL_USB_MEDIA_FSTYPE="ext4"
            break
        fi
    done
}

# Recursive, non-destructive read-only symlink merger from src_dir -> dst_dir.
# Never overwrites live initramfs files; creates O(1) dir symlinks for non-existent subtrees.
# Runs recursive descent inside a subshell so POSIX function variables are never clobbered.
_link_tree_merge() {
    src_dir="$1"
    dst_dir="$2"

    [ -d "$src_dir" ] || return 0
    if [ ! -e "$dst_dir" ] && [ ! -L "$dst_dir" ]; then
        mkdir -p "$(dirname "$dst_dir")"
        ln -s "$src_dir" "$dst_dir"
        return 0
    fi
    # If destination already exists as a file or symlink (not a real dir), keep existing
    [ -d "$dst_dir" ] && [ ! -L "$dst_dir" ] || return 0

    for entry in "$src_dir"/*; do
        [ -e "$entry" ] || [ -L "$entry" ] || continue
        name=$(basename "$entry")
        dst_entry="$dst_dir/$name"
        if [ ! -e "$dst_entry" ] && [ ! -L "$dst_entry" ]; then
            ln -s "$entry" "$dst_entry"
        elif [ -d "$entry" ] && [ ! -L "$entry" ] && [ -d "$dst_entry" ] && [ ! -L "$dst_entry" ]; then
            ( _link_tree_merge "$entry" "$dst_entry" )
        fi
    done
}

_is_safe_manifest_relpath() {
    case "$1" in
        ""|/*|*/|.|..|./*|*/.|*/./*|../*|*/..|*/../*|*//*) return 1 ;;
        *[!A-Za-z0-9._/+-]*) return 1 ;;
    esac
    case "$1" in
        usr/bin/*|usr/sbin/*|usr/lib/*|usr/share/*|lib/*|etc/ssl/certs/ca-certificates.crt)
            return 0
            ;;
    esac
    return 1
}

_is_safe_manifest_basename() {
    case "$1" in
        ""|.|..|*/*|*[!A-Za-z0-9._+-]*) return 1 ;;
    esac
    return 0
}

# Verify no component along relative path $2 under root $1 is a symlink.
_has_no_symlink_ancestors() {
    anc_root="${1%/}"
    anc_rest="$2"
    anc_cur="$anc_root"
    while [ -n "$anc_rest" ]; do
        case "$anc_rest" in
            */*)
                anc_part="${anc_rest%%/*}"
                anc_rest="${anc_rest#*/}"
                ;;
            *)
                anc_part="$anc_rest"
                anc_rest=""
                ;;
        esac
        anc_cur="${anc_cur}/${anc_part}"
        if [ -L "$anc_cur" ]; then
            return 1
        fi
    done
    return 0
}

# Issue #4 real-silicon fix: materialize --with-postdrive-sta binaries, xtables plugins,
# transitive shared libs, udhcpc hook, and ca-certificates.crt from GL_SYS_A/B into RAM root
# BEFORE _link_tree_merge so the Mazda Gen-1 0.486 s ACC-OFF USB/SD rail drop never causes
# demand-paged SIGBUS. Strictly opt-in (no-op when postdrive-sta.manifest is absent).
materialize_postdrive_sta_to_ram() {
    m_sys_root="${1%/}"
    m_target_root="${2:-/}"
    m_target_root="${m_target_root%/}"
    m_manifest="${m_sys_root}/etc/greenlight/postdrive-sta.manifest"

    [ -f "$m_manifest" ] && [ ! -L "$m_manifest" ] || return 0
    _has_no_symlink_ancestors "$m_sys_root" "etc/greenlight/postdrive-sta.manifest" || return 0

    while IFS=' ' read -r m_kind m_rel m_arg3 m_arg4 || [ -n "$m_kind" ]; do
        case "$m_kind" in
            ""|\#*) continue ;;
        esac
        [ -z "$m_arg4" ] || continue
        _is_safe_manifest_relpath "$m_rel" || continue

        m_dst="${m_target_root}/${m_rel}"
        m_dst_dir=$(dirname "$m_dst")
        case "$m_rel" in
            */*) m_parent_rel="${m_rel%/*}" ;;
            *)   m_parent_rel="" ;;
        esac

        case "$m_kind" in
            F)
                [ -z "$m_arg3" ] || continue
                m_src="${m_sys_root}/${m_rel}"
                [ -f "$m_src" ] && [ ! -L "$m_src" ] || continue
                _has_no_symlink_ancestors "$m_sys_root" "$m_rel" || continue
                [ ! -e "$m_dst" ] && [ ! -L "$m_dst" ] || continue
                if [ -n "$m_parent_rel" ]; then
                    _has_no_symlink_ancestors "$m_target_root" "$m_parent_rel" || continue
                fi
                mkdir -p "$m_dst_dir" || continue
                if cp "$m_src" "$m_dst"; then
                    if [ -x "$m_src" ]; then
                        chmod 755 "$m_dst"
                    else
                        chmod 644 "$m_dst"
                    fi
                fi
                ;;
            L)
                _is_safe_manifest_basename "$m_arg3" || continue
                [ ! -e "$m_dst" ] && [ ! -L "$m_dst" ] || continue
                if [ -n "$m_parent_rel" ]; then
                    _has_no_symlink_ancestors "$m_target_root" "$m_parent_rel" || continue
                fi
                mkdir -p "$m_dst_dir" || continue
                ln -s "$m_arg3" "$m_dst"
                ;;
        esac
    done < "$m_manifest"
}

# Link only approved read-only runtime directories from mounted GL_SYS_A/B into target root.
# Usage: link_sysroot_overlay /mnt/sys /
link_sysroot_overlay() {
    sys_root="$1"
    target_root="${2:-/}"
    target_root="${target_root%/}"

    # Issue #4: Materialize opt-in post-drive STA runtime into RAM BEFORE symlinking /mnt/sys
    # so ACC-OFF USB/SD rail drop (+0.486 s) never causes SIGBUS on demand-paged binaries/libs.
    materialize_postdrive_sta_to_ram "$sys_root" "$target_root"

    for rel in usr/bin usr/sbin usr/libexec usr/lib usr/share lib etc/dbus-1 etc/greenlight; do
        if [ -d "$sys_root/$rel" ]; then
            _link_tree_merge "$sys_root/$rel" "${target_root}/${rel}"
        fi
    done

    # Issue #4: Materialize /etc/ssl/certs/ca-certificates.crt as a regular 0644 file
    # (never a symlink) when staged in GL_SYS_A/B so CurlOtaTransport's O_NOFOLLOW check passes.
    if [ -f "$sys_root/etc/ssl/certs/ca-certificates.crt" ] && [ ! -L "$sys_root/etc/ssl/certs/ca-certificates.crt" ]; then
        mkdir -p "${target_root}/etc/ssl/certs"
        if [ -d "${target_root}/etc/ssl/certs" ] && [ ! -L "${target_root}/etc/ssl/certs" ] \
            && [ ! -e "${target_root}/etc/ssl/certs/ca-certificates.crt" ] \
            && [ ! -L "${target_root}/etc/ssl/certs/ca-certificates.crt" ]; then
            cp "$sys_root/etc/ssl/certs/ca-certificates.crt" "${target_root}/etc/ssl/certs/ca-certificates.crt"
            chmod 644 "${target_root}/etc/ssl/certs/ca-certificates.crt"
        fi
    fi
}
