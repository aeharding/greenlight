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
GL_SLOT="a"
GL_TZ_CMDLINE=""
GL_OVERLAY_URL="http://10.94.70.10:8787/greenlight-overlay.cpio.gz"
GL_BENCH_IP="10.94.70.12/24"
GL_BENCH_GW="10.94.70.1"

GL_BOOT_DEV=""
GL_BOOT_DISK=""
GL_SYS_A_DEV=""
GL_SYS_B_DEV=""
GL_DATA_DEV=""
GL_USB_MEDIA_DEV=""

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
    GL_SLOT="a"
    GL_TZ_CMDLINE=""
    GL_OVERLAY_URL="http://10.94.70.10:8787/greenlight-overlay.cpio.gz"
    GL_BENCH_IP="10.94.70.12/24"
    GL_BENCH_GW="10.94.70.1"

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
            greenlight.slot=a)
                GL_SLOT="a"
                ;;
            greenlight.slot=b)
                GL_SLOT="b"
                ;;
            root=/dev/sd[a-z]2|root=/dev/mmcblk0p2)
                GL_SLOT="a"
                ;;
            root=/dev/sd[a-z]3|root=/dev/mmcblk0p3)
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

# Read WPA2 PSK from GL_DATA or /run/greenlight/wifi.psk (#27 seam), fallback safe dev default.
read_wifi_psk() {
    data_dir="$1"
    for cand in "/run/greenlight/wifi.psk" "$data_dir/greenlight-data/wifi_psk"; do
        if [ -f "$cand" ] && [ ! -L "$cand" ] && [ -r "$cand" ]; then
            val=$(head -n 1 "$cand" 2>/dev/null | tr -d '\r\n')
            if validate_wifi_psk "$val"; then
                printf '%s\n' "$val"
                return 0
            fi
        fi
    done
    printf 'greenlight2026\n'
}

# Discover the most recently paired iPhone Bluetooth MAC for Warm Fast-Connect (#3).
# Sources (highest priority first):
#   1. <data_dir>/greenlight-data/last_paired_iphone_mac (plain single MAC)
#   2. <data_dir>/greenlight-data/carplay_pairings.glp (highest last_seen_epoch_s with bt_mac)
#   3. <bluez_dir>/*/*/info (restored BlueZ bonded device with [LinkKey] or Paired=true)
find_last_paired_bt_mac() {
    data_dir="$1"
    bluez_dir="${2:-/var/lib/bluetooth}"

    mac_file="$data_dir/greenlight-data/last_paired_iphone_mac"
    if [ -n "$data_dir" ] && [ -f "$mac_file" ] && [ ! -L "$mac_file" ] && [ -r "$mac_file" ]; then
        cand=$(head -n 1 "$mac_file" 2>/dev/null | tr -d '\r\n ')
        if validate_bt_mac "$cand"; then
            printf '%s\n' "$(printf '%s' "$cand" | tr 'a-f' 'A-F')"
            return 0
        fi
    fi

    glp_file="$data_dir/greenlight-data/carplay_pairings.glp"
    if [ -n "$data_dir" ] && [ -f "$glp_file" ] && [ ! -L "$glp_file" ] && [ -r "$glp_file" ]; then
        # Strip non-printable binary GLP1 header bytes and extract bt_mac with max last_seen_epoch_s
        cand=$(tr -cd '\040-\176\n' < "$glp_file" 2>/dev/null | awk '
            BEGIN { best_ts = -1; best_mac = "" }
            {
                # Split JSON object chunks on "{"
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

# Return parent disk basename for a removable partition path, rejecting internal flash devices.
# Examples: /dev/sda1 -> sda, /dev/sdb12 -> sdb, /dev/mmcblk0p1 -> mmcblk0
# Rejects:  mmcblk1*, mtd*, ubi*, loop*, ram*, zram*
disk_name_of_part() {
    base=$(basename "$1")
    case "$base" in
        mmcblk1*|mtd*|ubi*|loop*|ram*|zram*)
            return 1
            ;;
        mmcblk0p[0-9]*)
            printf 'mmcblk0\n'
            return 0
            ;;
        mmcblk0)
            printf 'mmcblk0\n'
            return 0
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
# Prints label and returns 0 if ext4 superblock magic 0xEF53 (LE: 53 ef) matches; else returns 1.
read_ext4_label() {
    dev="$1"
    [ -r "$dev" ] || return 1
    magic=$(dd if="$dev" bs=512 skip=2 count=1 2>/dev/null | dd bs=1 skip=56 count=2 2>/dev/null | od -An -tx1 2>/dev/null | tr -d ' \t\n\r')
    [ "$magic" = "53ef" ] || return 1
    lbl=$(dd if="$dev" bs=512 skip=2 count=1 2>/dev/null | dd bs=1 skip=120 count=16 2>/dev/null | tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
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
    fs32=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=82 count=5 2>/dev/null | tr -cd 'A-Z0-9')
    if [ "$fs32" = "FAT32" ]; then
        lbl=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=71 count=11 2>/dev/null | tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
        printf '%s\n' "$lbl"
        return 0
    fi
    fs16=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=54 count=4 2>/dev/null | tr -cd 'A-Z0-9')
    if [ "$fs16" = "FAT1" ]; then
        lbl=$(dd if="$dev" bs=512 count=1 2>/dev/null | dd bs=1 skip=43 count=11 2>/dev/null | tr -cd '\040-\176' | sed 's/[[:space:]]*$//')
        printf '%s\n' "$lbl"
        return 0
    fi
    return 1
}

# Discover Greenlight SD card partitions (CMUBOOT, GL_SYS_A, GL_SYS_B, GL_DATA) AND any separate
# removable USB media partition (strictly excluding GL_BOOT_DISK so CMUBOOT never collides with /mnt/usb!).
# Usage: discover_storage_partitions [/dev]
discover_storage_partitions() {
    dev_dir="${1:-/dev}"
    GL_BOOT_DEV=""
    GL_BOOT_DISK=""
    GL_SYS_A_DEV=""
    GL_SYS_B_DEV=""
    GL_DATA_DEV=""
    GL_USB_MEDIA_DEV=""

    # Pass 1: Identify labeled Greenlight SD partitions across /dev/sd* and /dev/mmcblk0p*
    for dev in "$dev_dir"/sd[a-z][0-9]* "$dev_dir"/mmcblk0p[0-9]*; do
        [ -e "$dev" ] || continue
        disk=$(disk_name_of_part "$dev") || continue

        if lbl=$(read_ext4_label "$dev"); then
            case "$lbl" in
                GL_SYS_A)
                    GL_SYS_A_DEV="$dev"
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    ;;
                GL_SYS_B)
                    GL_SYS_B_DEV="$dev"
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    ;;
                GL_DATA)
                    GL_DATA_DEV="$dev"
                    [ -z "$GL_BOOT_DISK" ] && GL_BOOT_DISK="$disk"
                    ;;
            esac
            continue
        fi

        if lbl=$(read_fat_label "$dev"); then
            case "$lbl" in
                CMUBOOT)
                    GL_BOOT_DEV="$dev"
                    GL_BOOT_DISK="$disk"
                    ;;
            esac
        fi
    done

    # Fallback: If GL_SYS_A/B/DATA identified GL_BOOT_DISK, check p1 on GL_BOOT_DISK as CMUBOOT
    # (covers hand-formatted FAT32 partitions where BPB VolLab is "NO NAME").
    if [ -z "$GL_BOOT_DEV" ] && [ -n "$GL_BOOT_DISK" ]; then
        case "$GL_BOOT_DISK" in
            mmcblk0) p1="$dev_dir/mmcblk0p1" ;;
            *) p1="$dev_dir/${GL_BOOT_DISK}1" ;;
        esac
        if [ -e "$p1" ] && read_fat_label "$p1" >/dev/null 2>&1; then
            GL_BOOT_DEV="$p1"
        fi
    fi

    # Pass 2: Pick first non-boot removable USB media partition (NEVER on GL_BOOT_DISK!).
    for dev in "$dev_dir"/sd[a-z][0-9]* "$dev_dir"/sd[a-z] "$dev_dir"/mmcblk0p[0-9]*; do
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
            break
        fi
        if lbl=$(read_ext4_label "$dev"); then
            case "$lbl" in
                GL_SYS_A|GL_SYS_B|GL_DATA) continue ;;
            esac
            GL_USB_MEDIA_DEV="$dev"
            break
        fi
    done
}

# Recursive, non-destructive read-only symlink merger from src_dir -> dst_dir.
# Never overwrites live initramfs files; creates O(1) dir symlinks for non-existent subtrees.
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
            _link_tree_merge "$entry" "$dst_entry"
        fi
    done
}

# Link only approved read-only runtime directories from mounted GL_SYS_A/B into target root.
# Usage: link_sysroot_overlay /mnt/sys /
link_sysroot_overlay() {
    sys_root="$1"
    target_root="${2:-/}"
    target_root="${target_root%/}"

    for rel in usr/bin usr/sbin usr/libexec usr/lib usr/share lib etc/dbus-1 etc/greenlight; do
        if [ -d "$sys_root/$rel" ]; then
            _link_tree_merge "$sys_root/$rel" "${target_root}/${rel}"
        fi
    done
}
