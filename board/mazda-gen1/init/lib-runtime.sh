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
GL_BENCH_GPS=0
GL_VERBOSE=0
GL_SLOT="a"
GL_TZ_CMDLINE=""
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
    GL_BENCH_GPS=0
    GL_VERBOSE=0
    GL_SLOT="a"
    GL_TZ_CMDLINE=""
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

# Atomically acquire a directory-based lock with PID tracking & stale-lock recovery.
# Used to serialize all brief RW mounts of GL_BOOT_DEV (settle-boot.sh <-> drive-diag.sh)
# and concurrent PSK initialization across init subshells.
# Usage: acquire_cmuboot_rw_lock <lock_dir> [max_wait_ds]
acquire_cmuboot_rw_lock() {
    lk_dir="${1:-${GL_CMUBOOT_LOCK_DIR:-/run/greenlight/cmuboot-rw.lock}}"
    lk_wait="${2:-50}"
    case "$lk_wait" in
        ''|*[!0-9]*) lk_wait=50 ;;
    esac
    mkdir -p "$(dirname "$lk_dir")" 2>/dev/null || true
    lk_i=0
    while [ "$lk_i" -lt "$lk_wait" ]; do
        if mkdir "$lk_dir" 2>/dev/null; then
            ( umask 077 && printf '%s\n' "$$" > "$lk_dir/pid" ) 2>/dev/null || true
            return 0
        fi
        # Stale lock check: reclaim if recorded PID is gone (after >=1 tick so writer can write pid)
        if [ "$lk_i" -ge 2 ] && [ -f "$lk_dir/pid" ] && [ ! -L "$lk_dir/pid" ]; then
            lk_pid=$(head -n 1 "$lk_dir/pid" 2>/dev/null | tr -d '\r\n ')
            case "$lk_pid" in
                ''|*[!0-9]*)
                    rm -rf "$lk_dir" 2>/dev/null || true
                    continue
                    ;;
                *)
                    if ! kill -0 "$lk_pid" 2>/dev/null; then
                        rm -rf "$lk_dir" 2>/dev/null || true
                        continue
                    fi
                    ;;
            esac
        elif [ "$lk_i" -ge 15 ] && [ ! -f "$lk_dir/pid" ]; then
            # Orphaned empty lock dir left by hard kill before pid file write
            rm -rf "$lk_dir" 2>/dev/null || true
            continue
        fi
        usleep 100000 2>/dev/null || sleep 1
        lk_i=$((lk_i + 1))
    done
    return 1
}

# Release an acquired cmuboot RW lock directory (only if owned by current PID or pid missing).
release_cmuboot_rw_lock() {
    lk_dir="${1:-${GL_CMUBOOT_LOCK_DIR:-/run/greenlight/cmuboot-rw.lock}}"
    [ -d "$lk_dir" ] || return 0
    if [ -f "$lk_dir/pid" ] && [ ! -L "$lk_dir/pid" ]; then
        lk_pid=$(head -n 1 "$lk_dir/pid" 2>/dev/null | tr -d '\r\n ')
        if [ -n "$lk_pid" ] && [ "$lk_pid" != "$$" ]; then
            return 0
        fi
    fi
    rm -rf "$lk_dir" 2>/dev/null || true
    return 0
}

# Locate executable non-symlink `greenlight-persist` binary (RAM-resident in initramfs).
resolve_persist_bin() {
    if [ -n "${GL_PERSIST_BIN:-}" ] && [ -f "$GL_PERSIST_BIN" ] && [ -x "$GL_PERSIST_BIN" ] && [ ! -L "$GL_PERSIST_BIN" ]; then
        printf '%s\n' "$GL_PERSIST_BIN"
        return 0
    fi
    for pbin in /bin/greenlight-persist /usr/bin/greenlight-persist; do
        if [ -f "$pbin" ] && [ -x "$pbin" ] && [ ! -L "$pbin" ]; then
            printf '%s\n' "$pbin"
            return 0
        fi
    done
    return 1
}

# Execute a command while holding the shared cross-process FAT32 USB kernel `flock(2)` lock
# (`/run/greenlight/usb-fat32.lock`), serializing `/init`, `greenlight-persist`, `greenlightd`,
# `settle-boot.sh`, and `drive-diag.sh` so NO two processes ever mount/unmount the FAT32 USB concurrently!
# Priority:
#   1. `greenlight-persist usb-lock --lock-file <lock_file> --timeout-ms <ms> -- <cmd...>`
#      (always RAM-resident in CMU initramfs; exact same Rust `libc::flock` as `greenlightd`,
#      bounded timeout, returns 75 on lock busy — avoids BusyBox `flock` lacking `-w`!)
#   2. util-linux `flock -w <timeout_s> [-E 75] <lock_file> <cmd...>` (when `-w` is supported)
#   3. Atomic directory lock fallback (unprivileged macOS host unit tests only; returns 75 on busy)
# Usage: run_with_usb_fat32_lock <lock_file> <timeout_s> <cmd> [args...]
run_with_usb_fat32_lock() {
    ul_file="${1:-${GL_USB_FAT32_LOCK:-/run/greenlight/usb-fat32.lock}}"
    ul_timeout_s="${2:-10}"
    shift 2
    [ "$#" -gt 0 ] || return 2
    case "$ul_timeout_s" in
        ''|*[!0-9]*) ul_timeout_s=10 ;;
    esac

    ul_parent=$(dirname "$ul_file")
    mkdir -p "$ul_parent" 2>/dev/null || true

    ul_pbin=$(resolve_persist_bin 2>/dev/null || true)
    if [ -n "$ul_pbin" ]; then
        ul_timeout_ms=$((ul_timeout_s * 1000))
        "$ul_pbin" usb-lock --lock-file "$ul_file" --timeout-ms "$ul_timeout_ms" -- "$@"
        return $?
    fi

    if command -v flock >/dev/null 2>&1; then
        ul_flock_help=$(flock --help 2>&1 || true)
        case "$ul_flock_help" in
            *-w*)
                case "$ul_flock_help" in
                    *-E*) flock -E 75 -w "$ul_timeout_s" "$ul_file" "$@" ;;
                    *) flock -w "$ul_timeout_s" "$ul_file" "$@" ;;
                esac
                return $?
                ;;
        esac
    fi

    ul_dir="${ul_file}.dir"
    ul_ds=$((ul_timeout_s * 10))
    [ "$ul_ds" -lt 1 ] && ul_ds=1
    if ! acquire_cmuboot_rw_lock "$ul_dir" "$ul_ds"; then
        return 75
    fi
    "$@"
    ul_rc=$?
    release_cmuboot_rw_lock "$ul_dir"
    return "$ul_rc"
}

# Boot-time on-demand FAT32 Live-USB persistence bootstrap (1-partition FAT32 Live USB, no GL_DATA ext4):
#   1. Acquires shared `/run/greenlight/usb-fat32.lock` inside `greenlight-persist` and mounts
#      `boot_dev` strictly RO (<20 ms) to verify removable USB + `cmu-boot.toml` + `greenlight-boot`
#      and restore `greenlight-data/` (`wifi_psk`, `timezone`, `last_paired_iphone_mac`,
#      `vaults/bluez.vault`, `vaults/carplay-homekit.vault`) when Stage-1 RAM vault did not already
#      complete restore (`vault_complete == 0`).
#   2. On first boot ever (when `<run_dir>/wifi-psk` is still absent), performs ONE brief `rw,sync`
#      burst via `greenlight-persist wifi-psk --live-usb` to pin CSPRNG WPA2-PSK + `greenlight-vault.bin`
#      across restarts and immediately unmounts!
#   3. ONLY after verification & first-boot PSK pinning succeed, atomically publishes `boot_dev` to
#      `<run_dir>/live-usb-dev` so `greenlightd` switches to `"Live USB · Persistent"` on-demand
#      burst mode without triggering a redundant Boot #1 RW burst!
# Usage: init_live_usb_persistence <boot_dev_or_dir> [run_dir] [bluez_dir] [carplay_dir] [mnt_dir] [lock_file] [vault_complete]
init_live_usb_persistence() {
    lu_target="$1"
    lu_run="${2:-/run/greenlight}"
    lu_bluez="${3:-/var/lib/bluetooth}"
    lu_carplay="${4:-/var/lib/greenlight/carplay}"
    lu_mnt="${5:-/mnt/liveusb}"
    lu_lock="${6:-${GL_USB_FAT32_LOCK:-/run/greenlight/usb-fat32.lock}}"
    lu_vault_complete="${7:-0}"
    lu_log="${GL_PERSIST_INIT_LOG:-/tmp/persist-init.log}"

    [ -n "$lu_target" ] || return 1
    lu_pbin=$(resolve_persist_bin 2>/dev/null || true)
    [ -n "$lu_pbin" ] || return 1

    lu_flag="--live-usb"
    if [ -d "$lu_target" ] && [ ! -L "$lu_target" ]; then
        lu_flag="--live-usb-dir"
    elif [ ! -b "$lu_target" ] || [ -L "$lu_target" ]; then
        return 1
    fi

    mkdir -p "$lu_run" "$lu_mnt" 2>/dev/null || true

    # Step 1: Strictly RO verification + restore (skip overwriting live /var/lib/bluetooth when
    # Stage-1 RAM vault already restored everything before Step 4 started bluetoothd!).
    if [ "$lu_vault_complete" = "1" ]; then
        if ! "$lu_pbin" status "$lu_flag" "$lu_target" \
            --live-usb-mount "$lu_mnt" \
            --usb-lock-file "$lu_lock" >>"$lu_log" 2>&1; then
            return 1
        fi
    else
        if ! "$lu_pbin" restore "$lu_flag" "$lu_target" \
            --live-usb-mount "$lu_mnt" \
            --usb-lock-file "$lu_lock" \
            --bluez-dir "$lu_bluez" \
            --carplay-dir "$lu_carplay" \
            --wifi-psk-out "$lu_run/wifi-psk" \
            --timezone-out "$lu_run/timezone" \
            --last-bt-mac-out "$lu_run/last-bt-mac" >>"$lu_log" 2>&1; then
            return 1
        fi
    fi

    # Step 2: First boot ever (no persisted Wi-Fi PSK yet) -> ONE brief rw,sync burst to pin
    # CSPRNG PSK + GLV1 BEFORE publishing live-usb-dev so greenlightd skips a redundant RW burst!
    if [ ! -s "$lu_run/wifi-psk" ] || [ -L "$lu_run/wifi-psk" ]; then
        "$lu_pbin" wifi-psk "$lu_flag" "$lu_target" \
            --live-usb-mount "$lu_mnt" \
            --usb-lock-file "$lu_lock" \
            --out "$lu_run/wifi-psk" >>"$lu_log" 2>&1 || true
    fi

    # Step 3: Publish verified removable Live-USB device atomically for greenlightd ProbeLateMount!
    lu_dev_file="$lu_run/live-usb-dev"
    lu_dev_tmp="${lu_dev_file}.tmp.$$"
    rm -f "$lu_dev_tmp" 2>/dev/null || true
    if ( umask 022 && printf '%s\n' "$lu_target" > "$lu_dev_tmp" ) 2>/dev/null; then
        mv -f "$lu_dev_tmp" "$lu_dev_file" 2>/dev/null || rm -f "$lu_dev_tmp" 2>/dev/null || true
    fi

    echo "GL_LIVE_USB_PERSIST_OK: target=$lu_target vault_complete=$lu_vault_complete"
    return 0
}

# Race-free single-writer WPA2-PSK initializer (P0-C fix):
# Serializes concurrent hostapd / carplay-rx / persist callers via atomic lock + .tmp -> mv,
# guaranteeing every consumer observes the exact same per-boot/per-car CSPRNG PSK!
# Usage: ensure_atomic_wifi_psk [psk_file] [data_dir] [lock_dir]
ensure_atomic_wifi_psk() {
    ep_file="${1:-/run/greenlight/wifi-psk}"
    ep_data="${2:-/mnt/data}"
    ep_lock="${3:-/run/greenlight/wifi-psk.lock}"

    if [ -f "$ep_file" ] && [ ! -L "$ep_file" ] && [ -r "$ep_file" ]; then
        ep_cur=$(head -n 1 "$ep_file" 2>/dev/null | tr -d '\r\n')
        if validate_wifi_psk "$ep_cur"; then
            printf '%s\n' "$ep_cur"
            return 0
        fi
    fi

    ep_locked=0
    if acquire_cmuboot_rw_lock "$ep_lock" 30; then
        ep_locked=1
    fi

    # Re-check inside lock in case a concurrent caller just published the PSK
    if [ -f "$ep_file" ] && [ ! -L "$ep_file" ] && [ -r "$ep_file" ]; then
        ep_cur=$(head -n 1 "$ep_file" 2>/dev/null | tr -d '\r\n')
        if validate_wifi_psk "$ep_cur"; then
            [ "$ep_locked" -eq 1 ] && release_cmuboot_rw_lock "$ep_lock"
            printf '%s\n' "$ep_cur"
            return 0
        fi
    fi

    ep_val=$(read_wifi_psk "$ep_data" || true)
    if validate_wifi_psk "$ep_val"; then
        ep_dir=$(dirname "$ep_file")
        mkdir -p "$ep_dir" 2>/dev/null || true
        ep_tmp="${ep_file}.tmp.$$"
        rm -f "$ep_tmp" 2>/dev/null || true
        if ( umask 077 && printf '%s\n' "$ep_val" > "$ep_tmp" ) 2>/dev/null; then
            mv -f "$ep_tmp" "$ep_file" 2>/dev/null || rm -f "$ep_tmp" 2>/dev/null || true
        fi
        [ "$ep_locked" -eq 1 ] && release_cmuboot_rw_lock "$ep_lock"
        printf '%s\n' "$ep_val"
        return 0
    fi

    [ "$ep_locked" -eq 1 ] && release_cmuboot_rw_lock "$ep_lock"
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

# Derive deterministic dual-boot-isolated Bluetooth BD_ADDR from wlan0 MAC:
# 48-bit subtract-1 with borrow PLUS IEEE locally-administered unicast bit (b0 = (b0 | 0x02) & 0xfe)
# so fresh cars never collide with Stock Mazda's factory BT BD_ADDR or clobber Stock's iOS LinkKey!
compute_bt_mac_from_wlan_mac() {
    wmac="$1"
    validate_bt_mac "$wmac" || return 1
    old_ifs="$IFS"
    IFS=":"
    # shellcheck disable=SC2086
    set -- $wmac
    IFS="$old_ifs"
    [ "$#" -eq 6 ] || return 1
    b0=$(( (0x$1 | 0x02) & 0xfe ))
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

# Deterministically program TI WL1285Q BD_ADDR via in-tree `greenlight-boot bt-addr` (#47/#50):
#   1. Resolve expected Mazda adapter BD_ADDR (/var/lib/bluetooth bonded dir or wlan0 MAC - 1).
#   2. Invoke pure-libc AF_BLUETOOTH MGMT helper `greenlight-boot bt-addr --index 0 --timeout-ms 3000 <MAC>`
#      (handles absent hci0 poll, HCI_UNCONFIGURED serdev, configured HCI_AUTO_OFF, and warm 0 ms no-op
#      with zero btmgmt/libreadline/libtinfo/mkfifo dependencies!).
sync_bt_public_addr() {
    s_bluez_dir="${1:-/var/lib/bluetooth}"
    s_wlan_addr="${2:-/sys/class/net/wlan0/address}"
    s_boot_bin="${GL_BOOT_BIN:-/bin/greenlight-boot}"
    s_no_sleep="${GL_BT_TEST_NO_SLEEP:-0}"

    [ -x "$s_boot_bin" ] || return 0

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

    if s_bt_out=$("$s_boot_bin" bt-addr --index 0 --timeout-ms 3000 "$s_target_bt" 2>"${TMPDIR:-/tmp}/bt-addr.log"); then
        [ -n "$s_bt_out" ] && printf '%s\n' "$s_bt_out"
        case "$s_bt_out" in
            *changed=1*)
                echo "BT_BDADDR_PROGRAMMED: hci0 addr=${s_target_bt} target=${s_target_bt}"
                ;;
        esac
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

# Strictly read-only probe checking whether a FAT16/FAT32 removable partition holds a
# valid Greenlight Live-CD / CMUBOOT root (regular non-symlink cmu-boot.toml AND greenlight-boot).
# Overridable via GL_CMUBOOT_PROBE_CMD in offline unit tests (never mounts when non-block mock).
probe_fat_has_cmuboot() {
    pf_dev="$1"
    pf_mnt="${2:-/tmp/cmuboot-probe}"

    if [ -n "${GL_CMUBOOT_PROBE_CMD:-}" ]; then
        "$GL_CMUBOOT_PROBE_CMD" "$pf_dev"
        return $?
    fi

    [ -b "$pf_dev" ] || return 1
    mkdir -p "$pf_mnt" 2>/dev/null || return 1
    if ! mount -t vfat -o ro,noatime,nosuid,nodev,noexec "$pf_dev" "$pf_mnt" 2>/dev/null; then
        return 1
    fi
    pf_ok=1
    if [ -f "$pf_mnt/cmu-boot.toml" ] && [ ! -L "$pf_mnt/cmu-boot.toml" ] \
        && [ -f "$pf_mnt/greenlight-boot" ] && [ ! -L "$pf_mnt/greenlight-boot" ]; then
        pf_ok=0
    fi
    umount "$pf_mnt" 2>/dev/null || umount -l "$pf_mnt" 2>/dev/null || true
    return "$pf_ok"
}

# Discover Greenlight SD/USB boot partitions (CMUBOOT, GL_SYS_A, GL_SYS_B, GL_DATA) AND any separate
# removable USB media partition (strictly excluding GL_BOOT_DISK so CMUBOOT never collides with /mnt/usb,
# and strictly scanning USB /dev/sd* so internal eMMC /dev/mmcblk* is NEVER touched).
# Usage: discover_storage_partitions [/dev] [probe_seen_file]
discover_storage_partitions() {
    dev_dir="${1:-/dev}"
    probe_seen="${2:-}"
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

    # Pass 1c (Drive #2 unlabeled Live-CD USB fix): When GL_BOOT_DEV is STILL empty (single FAT16/FAT32
    # Live-CD stick labeled "NO NAME" with no GL_SYS_A/B/DATA), probe removable /dev/sd* FAT partitions
    # strictly RO once (with optional negative-cache seen file so music sticks are never re-mounted)
    # looking for regular non-symlink cmu-boot.toml + greenlight-boot at root!
    if [ -z "$GL_BOOT_DEV" ]; then
        for dev in "$dev_dir"/sd[a-z][0-9]* "$dev_dir"/sd[a-z]; do
            [ -e "$dev" ] || continue
            base=$(basename "$dev")
            case "$base" in
                sd[a-z])
                    [ -e "${dev}1" ] && continue
                    ;;
                sd[a-z][0-9]*)
                    ;;
                *)
                    continue
                    ;;
            esac
            disk=$(disk_name_of_part "$dev") || continue
            read_fat_label "$dev" >/dev/null 2>&1 || continue
            if [ -n "$probe_seen" ] && [ -f "$probe_seen" ] && grep -Fxq "$dev" "$probe_seen" 2>/dev/null; then
                continue
            fi
            if probe_fat_has_cmuboot "$dev" "${GL_CMUBOOT_PROBE_MNT:-/tmp/cmuboot-probe}"; then
                GL_BOOT_DEV="$dev"
                GL_BOOT_DISK="$disk"
                break
            elif [ -n "$probe_seen" ]; then
                printf '%s\n' "$dev" >> "$probe_seen" 2>/dev/null || true
            fi
        done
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

# Portable microsecond sleep helper (uses BusyBox usleep on target; no-op when 0 or absent on host tests).
_sleep_us() {
    s_us="$1"
    case "$s_us" in
        ""|0|*[!0-9]*) return 0 ;;
    esac
    if command -v usleep >/dev/null 2>&1; then
        usleep "$s_us" 2>/dev/null || true
    fi
}

# Pulse DO_WDI (gpio-84 = GPIO3_IO20) once: 1 -> 500 us -> 0 (matches SmWatchdog::touch).
pulse_hw_wdi() {
    w_gpio_root="${1:-/sys/class/gpio}"
    w_pulse_us="${2:-500}"
    w_val="${w_gpio_root}/gpio84/value"
    if [ -w "$w_val" ]; then
        printf '1\n' > "$w_val" 2>/dev/null || true
        _sleep_us "$w_pulse_us"
        printf '0\n' > "$w_val" 2>/dev/null || true
        return 0
    fi
    return 1
}

# Cold Direct-IBC GPIO safety initialization (Issue #46):
# - DI_ACC_SENSE (gpio-106 = GPIO4_IO10): IBC 1.68.21 leaves GDIR=1, DR=0 (OUTPUT-LOW!).
#   Export via sysfs and switch to direction=in BEFORE greenlightd starts (NOT DTS gpio-hog,
#   which would claim the line exclusively and return -EBUSY to sysfs/prewake.rs).
# - MFi 2.0C Reset (gpio-16 = GPIO1_IO16): IBC 1.68.21 leaves GDIR=1, DR=0 (HELD IN RESET!)
#   for ~700 ms from power-on; release to output-high at T=0 so MFi wakes before CarPlay auth.
# - DO_WDI (gpio-84 = GPIO3_IO20): export as output-low and emit one immediate watchdog pulse
#   at T=0 so external hardware WDI never approaches its ~4.7 s reset ceiling.
init_cold_gpio_safety() {
    g_root="${1:-/sys/class/gpio}"
    g_pulse_us="${2:-500}"

    if [ ! -d "${g_root}/gpio106" ] && [ -w "${g_root}/export" ]; then
        printf '106\n' > "${g_root}/export" 2>/dev/null || true
    fi
    if [ -w "${g_root}/gpio106/direction" ]; then
        printf 'in\n' > "${g_root}/gpio106/direction" 2>/dev/null || true
    fi

    if [ ! -d "${g_root}/gpio16" ] && [ -w "${g_root}/export" ]; then
        printf '16\n' > "${g_root}/export" 2>/dev/null || true
    fi
    if [ -w "${g_root}/gpio16/direction" ]; then
        printf 'high\n' > "${g_root}/gpio16/direction" 2>/dev/null || true
    fi

    if [ ! -d "${g_root}/gpio84" ] && [ -w "${g_root}/export" ]; then
        printf '84\n' > "${g_root}/export" 2>/dev/null || true
    fi
    if [ -w "${g_root}/gpio84/direction" ]; then
        printf 'low\n' > "${g_root}/gpio84/direction" 2>/dev/null || true
    fi
    pulse_hw_wdi "$g_root" "$g_pulse_us" || true
}

# Early DO_WDI background safety kicker (Issue #46):
# Keeps pulsing gpio-84 every ~1.0 s until greenlightd publishes a regular non-symlink
# /run/greenlight/healthy marker (proving greenlightd's own 400 ms WDI + VIP loop is live).
# If greenlightd fails to start during recovery, keeps kicking indefinitely for UART2 recovery.
# Usage: run_early_wdi_kicker [gpio_root] [health_file] [interval_us] [max_ticks] [pulse_us]
run_early_wdi_kicker() {
    k_gpio_root="${1:-/sys/class/gpio}"
    k_health="${2:-/run/greenlight/healthy}"
    k_interval_us="${3:-1000000}"
    k_max_ticks="${4:-0}"
    k_pulse_us="${5:-500}"
    k_tick=0

    while true; do
        if [ -f "$k_health" ] && [ ! -L "$k_health" ] && [ -s "$k_health" ]; then
            return 0
        fi
        pulse_hw_wdi "$k_gpio_root" "$k_pulse_us" || true
        k_tick=$((k_tick + 1))
        if [ "$k_max_ticks" -gt 0 ] && [ "$k_tick" -ge "$k_max_ticks" ]; then
            return 0
        fi
        _sleep_us "$k_interval_us"
    done
}

# Unpack a regular, non-symlink CMUBOOT/greenlight-vault.bin (<= 8192 B) under Direct-IBC
# where Stage-1 RAM vault handoff (0x37ff2000) did not run (Issue #46).
# Pads the file into a 0600 8192-byte tmpfs buffer (matching PHYS_VAULT slot geometry), invokes
# `greenlight-boot vault-unpack --dev <tmp> --phys 0 --scrub`, and removes the temp file.
# Usage: unpack_cmuboot_vault_file <vault_file> [run_dir] [bluez_dir] [carplay_dir]
unpack_cmuboot_vault_file() {
    u_src="$1"
    u_run="${2:-/run/greenlight}"
    u_bluez="${3:-/var/lib/bluetooth}"
    u_carplay="${4:-/var/lib/greenlight/carplay}"
    u_boot_bin="${GL_BOOT_BIN:-/bin/greenlight-boot}"
    u_tmp="${TMPDIR:-/tmp}/.cmuboot-vault.$$.bin"

    [ -x "$u_boot_bin" ] || return 1
    [ -f "$u_src" ] && [ ! -L "$u_src" ] && [ -s "$u_src" ] || return 1

    u_sz=$(wc -c < "$u_src" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
    case "$u_sz" in
        ""|*[!0-9]*) return 1 ;;
    esac
    if [ "$u_sz" -lt 16 ] || [ "$u_sz" -gt 8192 ]; then
        return 1
    fi

    rm -f "$u_tmp" 2>/dev/null || true
    if ! (
        umask 077
        dd if=/dev/zero bs=8192 count=1 of="$u_tmp" 2>/dev/null \
            && dd if="$u_src" of="$u_tmp" bs=8192 count=1 conv=notrunc 2>/dev/null
    ); then
        rm -f "$u_tmp" 2>/dev/null || true
        return 1
    fi

    u_out=$("$u_boot_bin" vault-unpack --dev "$u_tmp" --phys 0 --scrub \
        --run-dir "$u_run" --bluez-dir "$u_bluez" --carplay-dir "$u_carplay" \
        2>"${TMPDIR:-/tmp}/vault-cmuboot-unpack.log" || true)
    rm -f "$u_tmp" 2>/dev/null || true

    case "$u_out" in
        *VAULT_UNPACKED*)
            return 0
            ;;
    esac
    return 1
}

# Bounded recursive non-symlink regular-file copy helper (depth-limited for POSIX safety).
_copy_tree_regular_files() {
    c_src="$1"
    c_dst="$2"
    c_depth="$3"
    [ "$c_depth" -gt 0 ] || return 0
    [ -d "$c_src" ] && [ ! -L "$c_src" ] || return 0
    mkdir -p "$c_dst" 2>/dev/null || return 0
    [ -d "$c_dst" ] && [ ! -L "$c_dst" ] || return 0

    for c_entry in "$c_src"/*; do
        [ -e "$c_entry" ] || continue
        [ -L "$c_entry" ] && continue
        c_name=$(basename "$c_entry")
        if [ -f "$c_entry" ]; then
            if [ ! -e "${c_dst}/${c_name}" ] && [ ! -L "${c_dst}/${c_name}" ]; then
                cp "$c_entry" "${c_dst}/${c_name}" 2>/dev/null || true
            fi
        elif [ -d "$c_entry" ]; then
            ( _copy_tree_regular_files "$c_entry" "${c_dst}/${c_name}" $((c_depth - 1)) )
        fi
    done
}

# Copy persisted Mesa 24.0.9 etnaviv shader-cache files from GL_DATA into RAM cache_dir
# (fail-closed against symlinks so SD rail drops on ACC-OFF can never SIGBUS Mesa!).
# Usage: hydrate_mesa_shader_cache <data_dir> <cache_dir>
hydrate_mesa_shader_cache() {
    h_src="${1%/}/greenlight-data/mesa-shader-cache"
    h_dst="${2%/}"
    [ -d "$h_src" ] && [ ! -L "$h_src" ] || return 0
    [ -n "$h_dst" ] || return 0
    ( _copy_tree_regular_files "$h_src" "$h_dst" 4 )
}

# Opt-in Phase 2B Fast-Boot eMMC boot1 persistence restore (Issues #52, #54):
# Invokes greenlight-persist in strict read-only restore mode against /dev/mmcblk0boot1
# (GLC1/GLB1/GLM1 layout) at T~0.15 s so Frame 1 gets warm Mesa shaders and T=0 wireless
# bring-up gets PSK/BlueZ/CarPlay/TZ with zero SD card wait.
# Fail-closed: rejects any non-boot1 block device path (mmcblk0, mmcblk0p*, mmcblk0boot0,
# mmcblk0rpmb, mtd*, ffx*) and is a 0-ns no-op on SD-only builds where boot1 does not exist.
# Usage: restore_boot1_persistence [boot1_dev] [shader_dir] [wifi_psk_out] [timezone_out] [persist_bin]
restore_boot1_persistence() {
    b1_dev="${1:-/dev/mmcblk0boot1}"
    b1_shader_dir="${2:-/var/cache/mesa-shader-cache}"
    b1_psk_out="${3:-/run/greenlight/wifi-psk}"
    b1_tz_out="${4:-/run/greenlight/timezone}"
    b1_bin="${5:-}"
    b1_flag="--boot1"

    case "$b1_dev" in
        /dev/mmcblk0boot1)
            [ -b "$b1_dev" ] && [ ! -L "$b1_dev" ] || return 1
            ;;
        *)
            # Allow regular test image files strictly when basename matches mmcblk0boot1*
            # and NEVER permit mmcblk0, mmcblk0p*, mmcblk0boot0, mmcblk0rpmb, mtd*, or ffx*.
            b1_base=$(basename "$b1_dev")
            case "$b1_base" in
                mmcblk0boot1|mmcblk0boot1.*)
                    [ -f "$b1_dev" ] && [ ! -L "$b1_dev" ] || return 1
                    b1_flag="--boot1-image"
                    ;;
                *)
                    return 1
                    ;;
            esac
            ;;
    esac

    if [ -z "$b1_bin" ]; then
        for cand_bin in /usr/bin/greenlight-persist /bin/greenlight-persist; do
            if [ -x "$cand_bin" ]; then
                b1_bin="$cand_bin"
                break
            fi
        done
    fi
    [ -n "$b1_bin" ] && [ -x "$b1_bin" ] || return 1

    b1_out=$("$b1_bin" restore "$b1_flag" "$b1_dev" --shader-dir "$b1_shader_dir" --wifi-psk-out "$b1_psk_out" --timezone-out "$b1_tz_out" 2>"${TMPDIR:-/tmp}/boot1-restore.log" || true)
    case "$b1_out" in
        *BOOT1_RESTORE_OK*|*RESTORE_OK*|*BOOT1_RESTORED*)
            printf '%s\n' "$b1_out"
            return 0
            ;;
    esac
    if [ -s "$b1_psk_out" ] && [ ! -L "$b1_psk_out" ]; then
        return 0
    fi
    return 1
}

# Real-car headless USB escape-hatch lifeline (#52):
# Inspects a mounted read-only directory (or scans removable FAT32 /dev/sd* partitions
# mounted strictly RO `nosuid,nodev,noexec`, NEVER touching internal mmcblk*/mtd*!) for a
# regular non-symlink `boot-stock` or `greenlight-boot-stock` trigger file at root.
# When found and the Split-TOOB Stock image exists, invokes `greenlight-boot kexec-stock`.
# Strictly 0-ns no-op when stock_img is absent (e.g. default SD-only builds).
# Usage: check_usb_dir_boot_stock <mounted_dir> [stock_img] [boot_bin] [source_label]
check_usb_dir_boot_stock() {
    u_dir="$1"
    u_stock="${2:-/lib/stock/ffx00-stock.bin}"
    u_boot="${3:-${GL_BOOT_BIN:-/bin/greenlight-boot}}"
    u_label="${4:-$u_dir}"

    [ -d "$u_dir" ] && [ ! -L "$u_dir" ] || return 1
    [ -f "$u_stock" ] && [ ! -L "$u_stock" ] || return 1
    [ -x "$u_boot" ] || return 1

    for u_trig in boot-stock greenlight-boot-stock; do
        u_path="${u_dir}/${u_trig}"
        if [ -f "$u_path" ] && [ ! -L "$u_path" ]; then
            echo "USB_ESCAPE_HATCH_TRIGGERED: src=${u_label} trigger=${u_trig} img=${u_stock} -> kexec-stock"
            return 0
        fi
    done
    return 1
}

# Scan removable FAT32 /dev/sd* partitions strictly RO (nosuid,nodev,noexec) for headless
# `boot-stock` / `greenlight-boot-stock` escape hatch and invoke `kexec-stock` if triggered.
# Uses a dedicated mountpoint (default /tmp/usb-escape, never colliding with /mnt/usb) and
# optional seen-device cache file so newly-enumerated USB Port 2/3 drives are always checked
# across the boot window without re-mounting already-checked drives.
# Usage: scan_usb_boot_stock_escape [dev_dir] [mount_dir] [stock_img] [boot_bin] [seen_file]
scan_usb_boot_stock_escape() {
    e_dev_dir="${1:-/dev}"
    e_mnt="${2:-/tmp/usb-escape}"
    e_stock="${3:-/lib/stock/ffx00-stock.bin}"
    e_boot="${4:-${GL_BOOT_BIN:-/bin/greenlight-boot}}"
    e_seen="${5:-}"

    [ -f "$e_stock" ] && [ ! -L "$e_stock" ] || return 1
    [ -x "$e_boot" ] || return 1
    mkdir -p "$e_mnt" 2>/dev/null || return 1

    for e_dev in "$e_dev_dir"/sd[a-z][0-9]* "$e_dev_dir"/sd[a-z]; do
        [ -b "$e_dev" ] || continue
        disk_name_of_part "$e_dev" >/dev/null 2>&1 || continue
        case "$(basename "$e_dev")" in
            sd[a-z]) [ -e "${e_dev}1" ] && continue ;;
        esac
        if [ -n "$e_seen" ] && [ -f "$e_seen" ] && grep -Fxq "$e_dev" "$e_seen" 2>/dev/null; then
            continue
        fi
        read_fat_label "$e_dev" >/dev/null 2>&1 || continue
        if mount -t vfat -o ro,noatime,nosuid,nodev,noexec "$e_dev" "$e_mnt" 2>/dev/null; then
            if [ -n "$e_seen" ]; then
                printf '%s\n' "$e_dev" >> "$e_seen" 2>/dev/null || true
            fi
            e_hit=0
            if check_usb_dir_boot_stock "$e_mnt" "$e_stock" "$e_boot" "$e_dev"; then
                e_hit=1
            fi
            umount "$e_mnt" 2>/dev/null || umount -l "$e_mnt" 2>/dev/null || true
            if [ "$e_hit" -eq 1 ]; then
                "$e_boot" kexec-stock --ffx00-image "$e_stock" 2>/tmp/usb-escape-kexec.log || true
                return 0
            fi
        fi
    done
    return 1
}

# Score 2.4 GHz non-overlapping Wi-Fi channels (1=2412, 6=2437, 11=2462 MHz) from full
# `iw dev <if> scan` text using linear signal-power interference summation (zero libm
# dependency for BusyBox awk) with exact ±20 MHz channel overlap weighting (`|df| <= 20 MHz`)
# and deterministic tie-break 6 -> 11 -> 1 (center Ch 6 preferred over band-edge channels,
# matching Stock Mazda / Open Connect).
# Usage: select_quiet_wifi_channel [scan_file]   (reads stdin when scan_file omitted)
# Output: selected=<1|6|11> ch1=<count>/<max_dbm|none> ch6=<count>/<max_dbm|none> ch11=<count>/<max_dbm|none>
select_quiet_wifi_channel() {
    sq_src="${1:-}"
    sq_awk='
        BEGIN {
            m[0]=100; m[1]=126; m[2]=158; m[3]=200; m[4]=251;
            m[5]=316; m[6]=398; m[7]=501; m[8]=631; m[9]=794;
            cands[1]=1;  cfreq[1]=2412;
            cands[2]=6;  cfreq[6]=2437;
            cands[3]=11; cfreq[11]=2462;
            for (k = 1; k <= 3; k++) {
                c = cands[k]
                score[c] = 0
                cnt[c] = 0
                has_max[c] = 0
                max_dbm[c] = -200
            }
            in_bss = 0
            freq_mhz = 0
            ds_ch = 0
            sig = -95
            has_sig = 0
        }
        function flush_bss(    eff_freq, db, dec, rem, p, i, k, c, df) {
            if (!in_bss) return
            eff_freq = (ds_ch >= 1 && ds_ch <= 13) ? (2407 + ds_ch * 5) : freq_mhz
            if (eff_freq < 2412 || eff_freq > 2472) return
            db = int(sig + 100.5)
            if (db < 0) db = 0
            if (db > 90) db = 90
            dec = int(db / 10)
            rem = db - dec * 10
            p = m[rem]
            for (i = 0; i < dec; i++) p = p * 10
            for (k = 1; k <= 3; k++) {
                c = cands[k]
                df = eff_freq - cfreq[c]
                if (df < 0) df = -df
                if (df <= 20) {
                    score[c] += p * (25.0 - df) / 25.0
                    cnt[c]++
                    if (has_sig && (!has_max[c] || sig > max_dbm[c])) {
                        max_dbm[c] = sig
                        has_max[c] = 1
                    }
                }
            }
        }
        /^BSS[[:space:]]+/ {
            flush_bss()
            in_bss = 1
            freq_mhz = 0
            ds_ch = 0
            sig = -95
            has_sig = 0
            next
        }
        in_bss && /^[[:space:]]*freq:[[:space:]]*[0-9]+/ {
            f = $0
            sub(/^[[:space:]]*freq:[[:space:]]*/, "", f)
            sub(/[^0-9.].*$/, "", f)
            fv = int(f + 0.5)
            if (fv >= 2412 && fv <= 2472) {
                freq_mhz = fv
            }
            next
        }
        in_bss && /^[[:space:]]*DS Parameter set:[[:space:]]*channel[[:space:]]+[0-9]+/ {
            d = $0
            sub(/.*channel[[:space:]]+/, "", d)
            sub(/[^0-9].*$/, "", d)
            dv = d + 0
            if (dv >= 1 && dv <= 13) ds_ch = dv
            next
        }
        in_bss && /^[[:space:]]*\*[[:space:]]*primary channel:[[:space:]]*[0-9]+/ {
            d = $0
            sub(/.*primary channel:[[:space:]]*/, "", d)
            sub(/[^0-9].*$/, "", d)
            dv = d + 0
            if (dv >= 1 && dv <= 13) ds_ch = dv
            next
        }
        in_bss && /^[[:space:]]*signal:[[:space:]]*-?[0-9]+/ {
            s = $0
            sub(/^[[:space:]]*signal:[[:space:]]*/, "", s)
            sub(/[^0-9.-].*$/, "", s)
            sig = s + 0
            has_sig = 1
            next
        }
        END {
            flush_bss()
            best = 6
            best_score = score[6]
            if (score[11] < best_score) {
                best = 11
                best_score = score[11]
            }
            if (score[1] < best_score) {
                best = 1
                best_score = score[1]
            }
            s1  = cnt[1]  "/" (has_max[1]  ? sprintf("%.0f", max_dbm[1])  : "none")
            s6  = cnt[6]  "/" (has_max[6]  ? sprintf("%.0f", max_dbm[6])  : "none")
            s11 = cnt[11] "/" (has_max[11] ? sprintf("%.0f", max_dbm[11]) : "none")
            printf "selected=%d ch1=%s ch6=%s ch11=%s\n", best, s1, s6, s11
        }
    '
    if [ -n "$sq_src" ]; then
        if [ -f "$sq_src" ] && [ -r "$sq_src" ]; then
            awk "$sq_awk" "$sq_src" 2>/dev/null || echo "selected=6 ch1=0/none ch6=0/none ch11=0/none"
        else
            echo "selected=6 ch1=0/none ch6=0/none ch11=0/none"
        fi
    else
        awk "$sq_awk" 2>/dev/null || echo "selected=6 ch1=0/none ch6=0/none ch11=0/none"
    fi
}
