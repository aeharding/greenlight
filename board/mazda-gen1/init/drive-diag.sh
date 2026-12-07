#!/bin/sh
# Greenlight OS — Opt-In Single-USB Auto-Diagnostic Collector (Drive #2+)
#
# Strictly opt-in & fail-closed:
#   - Armed ONLY when the boot FAT32 USB partition (GL_BOOT_DEV) contains a regular
#     non-symlink marker file named `GREENLIGHT_DRIVE_DIAG` at its root (probed ONCE
#     read-only; exits 0 with ZERO writes on normal Phase 2B / production drives!).
#   - Serializes ALL brief RW mounts of GL_BOOT_DEV against settle-boot.sh via the
#     shared atomic lock directory `${GL_CMUBOOT_LOCK_DIR:-/run/greenlight/cmuboot-rw.lock}`.
#   - Stages the complete zero-secret snapshot into RAM first so the actual FAT32 RW
#     window is <150 ms (mount RW -> copy -> sync -> remount RO -> umount -> unlock),
#     safe against sudden in-car ACC-OFF power drops!
#   - Polls `/run/greenlight/reverse-active` every 250 ms and captures timestamped
#     ADV7180 I2C dumps (`i2cdump -y -f 1 0x20 b`) on startup AND on every Reverse
#     0->1 (pre/during) and 1->0 (post) transition.
#   - Strictly excludes all secrets (NEVER copies hostapd.conf, wifi-psk, homekit.bin,
#     or BlueZ LinkKey files).
#
# Usage:
#   drive-diag.sh <BOOT_DEV>
#   drive-diag.sh --dir <MOCK_USB_DIR> [--once]   # offline unit-test mode (no mount)

set -u

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
# shellcheck source=lib-runtime.sh
. "$SCRIPT_DIR/lib-runtime.sh"

BOOT_DEV=""
DIR_MODE=0
USB_DIR=""
RUN_ONCE="${GL_DIAG_ONCE:-0}"

while [ "$#" -gt 0 ]; do
    case "$1" in
        --dir)
            DIR_MODE=1
            USB_DIR="$2"
            shift 2
            ;;
        --once)
            RUN_ONCE=1
            shift
            ;;
        *)
            BOOT_DEV="$1"
            shift
            ;;
    esac
done

MNT_DIR="${GL_DIAG_MNT_DIR:-/tmp/cmuboot-diag}"
STAGE_DIR="${GL_DIAG_STAGE_DIR:-/tmp/drive-diag-stage}"
ADV_LOG="${GL_DIAG_ADV_LOG:-/tmp/drive-diag-adv7180.log}"
REV_FILE="${GL_DIAG_REVERSE_FILE:-/run/greenlight/reverse-active}"
GPIO43_FILE="${GL_DIAG_GPIO43_FILE:-/sys/class/gpio/gpio43/value}"
LOG_SRC_DIR="${GL_DIAG_LOG_SRC_DIR:-/tmp}"
SHM_CAM="${GL_DIAG_SHM_CAM:-/dev/shm/greenlight-camera.bgra}"
BTCTL_CMD="${GL_DIAG_BTCTL_CMD:-/usr/bin/bluetoothctl}"
BLUEZ_DIR="${GL_DIAG_BLUEZ_DIR:-/var/lib/bluetooth}"
CLK_SUMMARY_FILE="${GL_DIAG_CLK_SUMMARY:-/sys/kernel/debug/clk/clk_summary}"
LOCK_DIR="${GL_CMUBOOT_LOCK_DIR:-/run/greenlight/cmuboot-rw.lock}"
POLL_INTERVAL_US="${GL_DIAG_POLL_US:-250000}"
FLUSH_TICKS="${GL_DIAG_FLUSH_TICKS:-40}" # 40 * 250ms = 10s
ADV_LOG_MAX_BYTES=131072
LOG_COPY_MAX_BYTES=524288
VIP_LOG_COPY_MAX_BYTES=2097152

STOP_REQ=0
LOCK_HELD=0
MOUNTED_BY_US=0

cleanup_mount() {
    if [ "$MOUNTED_BY_US" -eq 1 ]; then
        sync
        mount -o remount,ro "$MNT_DIR" 2>/dev/null || true
        umount "$MNT_DIR" 2>/dev/null || true
        MOUNTED_BY_US=0
    fi
    if [ "$LOCK_HELD" -eq 1 ]; then
        release_cmuboot_rw_lock "$LOCK_DIR"
        LOCK_HELD=0
    fi
}

on_term() {
    STOP_REQ=1
}
trap on_term TERM INT HUP
trap cleanup_mount EXIT

read_uptime() {
    if [ -r /proc/uptime ]; then
        awk '{ print $1 }' /proc/uptime 2>/dev/null || echo "0"
    else
        echo "0"
    fi
}

read_shm_demand() {
    if [ -f "$SHM_CAM" ] && [ ! -L "$SHM_CAM" ] && [ -r "$SHM_CAM" ]; then
        w=$(dd if="$SHM_CAM" bs=4 skip=7 count=1 2>/dev/null | od -tx4 2>/dev/null | awk 'NR==1 { print $2 }')
        case "$w" in
            ""|00000000) echo "0"; return 0 ;;
            *) echo "1"; return 0 ;;
        esac
    fi
    echo "absent"
}

read_reverse_state() {
    if [ -f "$REV_FILE" ] && [ ! -L "$REV_FILE" ] && [ -r "$REV_FILE" ]; then
        v=$(head -n 1 "$REV_FILE" 2>/dev/null | tr -d '\r\n ')
        case "$v" in
            1|true|TRUE|on|ON) echo "1"; return 0 ;;
            *) echo "0"; return 0 ;;
        esac
    fi
    # Secondary Reverse signal: greenlightd sets ProjectionHeader.reserved[0] (offset 28) = 1
    # whenever BackupCamera is visible (covers GPIO43, VIP Reverse, AND glctl reverse override).
    if [ "$(read_shm_demand)" = "1" ]; then
        echo "1"
        return 0
    fi
    # Tertiary Reverse signal: Mainline Linux 7 raw GPIO43 (DI_VIP_SHIFTR, raw active-HIGH: 1=Reverse)
    if [ -f "$GPIO43_FILE" ] && [ ! -L "$GPIO43_FILE" ] && [ -r "$GPIO43_FILE" ]; then
        v=$(head -n 1 "$GPIO43_FILE" 2>/dev/null | tr -d '\r\n ')
        [ "$v" = "1" ] && { echo "1"; return 0; }
    fi
    echo "0"
}

capture_adv7180() {
    tag="$1"
    up=$(read_uptime)
    rev_v=$(cat "$REV_FILE" 2>/dev/null | head -n 1 | tr -d '\r\n ' || echo "absent")
    shm_v=$(read_shm_demand)
    g43_v=$(cat "$GPIO43_FILE" 2>/dev/null | head -n 1 | tr -d '\r\n ' || echo "absent")

    # Bound ADV7180 register log so tmpfs never grows unbounded over long drives
    if [ -f "$ADV_LOG" ]; then
        adv_sz=$(wc -c < "$ADV_LOG" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
        case "$adv_sz" in
            ''|*[!0-9]*) adv_sz=0 ;;
        esac
        if [ "$adv_sz" -ge "$ADV_LOG_MAX_BYTES" ]; then
            tail -c 65536 "$ADV_LOG" > "${ADV_LOG}.trim" 2>/dev/null && mv -f "${ADV_LOG}.trim" "$ADV_LOG" 2>/dev/null || true
        fi
    fi

    {
        echo "=== ADV7180 [${tag}] uptime=${up}s reverse_active=${rev_v:-absent} shm_demand=${shm_v:-absent} gpio43=${g43_v:-absent} ==="
        if [ -n "${GL_DIAG_I2CDUMP_CMD:-}" ]; then
            "$GL_DIAG_I2CDUMP_CMD" 2>&1 || true
        elif command -v i2cdump >/dev/null 2>&1 && [ -c /dev/i2c-1 ]; then
            i2cdump -y -f 1 0x20 b 2>&1 || true
        else
            echo "(i2cdump or /dev/i2c-1 unavailable)"
        fi
        echo ""
    } >> "$ADV_LOG" 2>/dev/null
}

# Copy bounded tail of a regular non-symlink log file into destination
copy_bounded_log() {
    src="$1"
    dst="$2"
    max_b="${3:-$LOG_COPY_MAX_BYTES}"
    [ -f "$src" ] && [ ! -L "$src" ] && [ -r "$src" ] || return 0
    sz=$(wc -c < "$src" 2>/dev/null | tr -d ' \t\r\n' || echo 0)
    case "$sz" in
        ''|*[!0-9]*) sz=0 ;;
    esac
    if [ "$sz" -gt "$max_b" ]; then
        tail -c "$max_b" "$src" > "$dst" 2>/dev/null || true
    else
        cp -f "$src" "$dst" 2>/dev/null || true
    fi
}

run_btctl() {
    if command -v timeout >/dev/null 2>&1; then
        timeout 3 "$BTCTL_CMD" 2>&1 || true
    else
        "$BTCTL_CMD" 2>&1 || true
    fi
}

stage_ram_snapshot() {
    rm -rf "$STAGE_DIR" 2>/dev/null || true
    mkdir -p "$STAGE_DIR/logs" 2>/dev/null || return 1

    # 1. Full kernel dmesg (bounded)
    if command -v dmesg >/dev/null 2>&1; then
        dmesg 2>&1 | tail -c "$LOG_COPY_MAX_BYTES" > "$STAGE_DIR/dmesg.txt" 2>/dev/null || true
    else
        echo "(dmesg unavailable)" > "$STAGE_DIR/dmesg.txt"
    fi

    # 2. All timestamped ADV7180 I2C register dumps (startup + pre/during/post-Reverse)
    if [ -f "$ADV_LOG" ] && [ ! -L "$ADV_LOG" ]; then
        cp -f "$ADV_LOG" "$STAGE_DIR/adv7180-regs.txt" 2>/dev/null || true
    else
        echo "(no ADV7180 dumps recorded yet)" > "$STAGE_DIR/adv7180-regs.txt"
    fi

    # 3. Camera V4L2 media graph + device nodes + 64B GLPR SHM header
    {
        echo "=== uptime: $(read_uptime)s ==="
        echo "=== media-ctl -p ==="
        if [ -x /usr/bin/media-ctl ]; then
            /usr/bin/media-ctl -p 2>&1 || true
        else
            echo "(media-ctl not present)"
        fi
        echo "=== active camera node (/dev/video6: ipu2_csi1 -> ipu2_ic_prp -> ipu2_ic_prpvf) ==="
        ls -la /dev/video6 2>&1 || true
        echo "=== /dev/video* & /dev/shm ==="
        ls -la /dev/video* /dev/shm 2>&1 || true
        echo "=== GLPR 64B header ($SHM_CAM) ==="
        if [ -f "$SHM_CAM" ] && [ ! -L "$SHM_CAM" ]; then
            od -tx4 -N 64 "$SHM_CAM" 2>&1 || true
        else
            echo "(camera SHM absent)"
        fi
    } > "$STAGE_DIR/camera-pipe.txt" 2>/dev/null

    # 4. BT / Wi-Fi / ALSA / Process / Mount / Cmdline snapshot (STRICTLY ZERO PSKs/KEYS!)
    bt_devs_tmp="$STAGE_DIR/.bt-devs.tmp"
    rm -f "$bt_devs_tmp" 2>/dev/null || true
    {
        echo "=== uptime: $(read_uptime)s ==="
        echo "=== bluetoothctl show ==="
        if [ -x "$BTCTL_CMD" ]; then
            printf 'show\ndevices\nquit\n' | run_btctl > "$bt_devs_tmp"
            cat "$bt_devs_tmp"
            echo "=== bluetoothctl devices Paired ==="
            printf 'devices Paired\nquit\n' | run_btctl > "${bt_devs_tmp}.p"
            cat "${bt_devs_tmp}.p"
            cat "${bt_devs_tmp}.p" >> "$bt_devs_tmp"
            rm -f "${bt_devs_tmp}.p" 2>/dev/null || true
            # Dump bluetoothctl info <MAC> for each discovered/paired device (strictly zero LinkKeys!)
            bt_macs=$(awk '
                {
                    for (i = 1; i <= NF; i++) {
                        if ($i ~ /^[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]$/) {
                            m = toupper($i)
                            if (i > 1 && $(i-1) == "Device" && !seen[m]) {
                                seen[m] = 1
                                count++
                                if (count <= 16) print m
                            }
                        }
                    }
                }
            ' "$bt_devs_tmp" 2>/dev/null || true)
            for mac in $bt_macs; do
                validate_bt_mac "$mac" || continue
                echo "=== bluetoothctl info ${mac} ==="
                printf 'info %s\nquit\n' "$mac" | run_btctl
            done
        else
            echo "(bluetoothctl not present)"
        fi
        echo "=== /var/lib/bluetooth listing (names/perms only; ZERO LinkKeys) ==="
        if [ -d "$BLUEZ_DIR" ]; then
            ls -la "$BLUEZ_DIR" "$BLUEZ_DIR"/* "$BLUEZ_DIR"/*/* 2>&1 || true
        else
            echo "($BLUEZ_DIR absent)"
        fi
        echo "=== iw dev wlan0 info ==="
        if [ -x /usr/bin/iw ]; then
            /usr/bin/iw dev wlan0 info 2>&1 || true
        else
            echo "(iw not present)"
        fi
        echo "=== ip addr ==="
        ip addr 2>&1 || true
        echo "=== amixer -c 0 contents ==="
        if [ -x /usr/bin/amixer ]; then
            /usr/bin/amixer -c 0 contents 2>&1 || true
        else
            echo "(amixer not present)"
        fi
        echo "=== aplay -l ==="
        if [ -x /usr/bin/aplay ]; then
            /usr/bin/aplay -l 2>&1 || true
        else
            echo "(aplay not present)"
        fi
        echo "=== TLV320AIC310x I2C dump (i2cdump -y -f 0 0x18 b) ==="
        if [ -n "${GL_DIAG_CODEC_I2CDUMP_CMD:-}" ]; then
            "$GL_DIAG_CODEC_I2CDUMP_CMD" 2>&1 || true
        elif command -v i2cdump >/dev/null 2>&1 && [ -c /dev/i2c-0 ]; then
            i2cdump -y -f 0 0x18 b 2>&1 || true
        else
            echo "(i2cdump or /dev/i2c-0 unavailable)"
        fi
        echo "=== CCM_CCOSR (devmem 0x020c4060) ==="
        if [ -n "${GL_DIAG_CCOSR_CMD:-}" ]; then
            "$GL_DIAG_CCOSR_CMD" 2>&1 || true
        elif command -v devmem >/dev/null 2>&1 && [ -c /dev/mem ]; then
            devmem 0x020c4060 2>&1 || true
        else
            echo "(devmem or /dev/mem unavailable)"
        fi
        echo "=== clk_summary (cko|ssi1|pll4) ==="
        if [ -f "$CLK_SUMMARY_FILE" ] && [ ! -L "$CLK_SUMMARY_FILE" ] && [ -r "$CLK_SUMMARY_FILE" ]; then
            grep -iE 'cko|ssi1|pll4' "$CLK_SUMMARY_FILE" 2>&1 || true
        else
            echo "($CLK_SUMMARY_FILE unavailable)"
        fi
        echo "=== ps ==="
        ps 2>&1 || true
        echo "=== /proc/mounts ==="
        cat /proc/mounts 2>&1 || true
        echo "=== /proc/cmdline ==="
        cat /proc/cmdline 2>&1 || true
    } > "$STAGE_DIR/bt-wifi-alsa.txt" 2>/dev/null
    rm -f "$bt_devs_tmp" 2>/dev/null || true

    # 5. Strictly allowlisted non-secret service logs (NEVER hostapd.conf, wifi-psk, homekit.bin, or LinkKeys!)
    for lf in \
        boot-stages.log \
        greenlightd.log \
        greenlightd.log.prev \
        carplay-rx.log \
        carplay-rx.log.prev \
        bluetoothd.log \
        hostapd.log \
        udhcpd.log \
        v4l2_cam.log \
        v4l2_cam.log.prev \
        bt-addr.log \
        boot-settle.log \
        dbus.log \
        vpu-daemon.log \
        persist-init.log; do
        copy_bounded_log "$LOG_SRC_DIR/$lf" "$STAGE_DIR/logs/$lf" "$LOG_COPY_MAX_BYTES"
    done
    for vip_f in "$LOG_SRC_DIR"/greenlight-vip-frames.jsonl*; do
        [ -e "$vip_f" ] || continue
        copy_bounded_log "$vip_f" "$STAGE_DIR/logs/$(basename "$vip_f")" "$VIP_LOG_COPY_MAX_BYTES"
    done
    return 0
}

flush_snapshot_to_dir() {
    dest_root="$1"
    dest_latest="$dest_root/greenlight-drive-logs/latest"
    mkdir -p "$dest_latest/logs" 2>/dev/null || return 1
    for f in dmesg.txt adv7180-regs.txt camera-pipe.txt bt-wifi-alsa.txt; do
        [ -f "$STAGE_DIR/$f" ] && cp -f "$STAGE_DIR/$f" "$dest_latest/$f" 2>/dev/null || true
    done
    for lf in "$STAGE_DIR"/logs/*; do
        [ -f "$lf" ] && cp -f "$lf" "$dest_latest/logs/$(basename "$lf")" 2>/dev/null || true
    done
    return 0
}

flush_snapshot() {
    stage_ram_snapshot || return 1

    if [ "$DIR_MODE" -eq 1 ]; then
        if ! acquire_cmuboot_rw_lock "$LOCK_DIR" 50; then
            echo "DRIVE_DIAG_WARN: lock busy ($LOCK_DIR), skipping flush" >&2
            return 1
        fi
        LOCK_HELD=1
        flush_snapshot_to_dir "$USB_DIR"
        sync
        release_cmuboot_rw_lock "$LOCK_DIR"
        LOCK_HELD=0
        return 0
    fi

    [ -n "$BOOT_DEV" ] && [ -b "$BOOT_DEV" ] || return 1
    if ! acquire_cmuboot_rw_lock "$LOCK_DIR" 50; then
        echo "DRIVE_DIAG_WARN: lock busy ($LOCK_DIR), skipping flush" >&2
        return 1
    fi
    LOCK_HELD=1
    mkdir -p "$MNT_DIR" 2>/dev/null || true
    if mount -t vfat -o rw,noatime,sync,nosuid,nodev,noexec "$BOOT_DEV" "$MNT_DIR" 2>/dev/null; then
        MOUNTED_BY_US=1
        # Re-verify regular marker before writing (fail-closed if drive swapped!)
        if [ -f "$MNT_DIR/GREENLIGHT_DRIVE_DIAG" ] && [ ! -L "$MNT_DIR/GREENLIGHT_DRIVE_DIAG" ]; then
            flush_snapshot_to_dir "$MNT_DIR"
        fi
        cleanup_mount
        return 0
    fi
    cleanup_mount
    return 1
}

# 1. Fail-closed marker check (strictly RO once; zero writes if GREENLIGHT_DRIVE_DIAG absent!)
if [ "$DIR_MODE" -eq 1 ]; then
    if [ ! -f "$USB_DIR/GREENLIGHT_DRIVE_DIAG" ] || [ -L "$USB_DIR/GREENLIGHT_DRIVE_DIAG" ]; then
        echo "DRIVE_DIAG_SKIPPED: marker GREENLIGHT_DRIVE_DIAG absent in $USB_DIR"
        exit 0
    fi
else
    if [ -z "$BOOT_DEV" ] || [ ! -b "$BOOT_DEV" ]; then
        echo "DRIVE_DIAG_SKIPPED: no boot block device"
        exit 0
    fi
    if ! acquire_cmuboot_rw_lock "$LOCK_DIR" 50; then
        echo "DRIVE_DIAG_SKIPPED: unable to acquire lock for RO marker probe"
        exit 0
    fi
    LOCK_HELD=1
    mkdir -p "$MNT_DIR" 2>/dev/null || true
    marker_ok=0
    if mount -t vfat -o ro,noatime,nosuid,nodev,noexec "$BOOT_DEV" "$MNT_DIR" 2>/dev/null; then
        MOUNTED_BY_US=1
        if [ -f "$MNT_DIR/GREENLIGHT_DRIVE_DIAG" ] && [ ! -L "$MNT_DIR/GREENLIGHT_DRIVE_DIAG" ]; then
            marker_ok=1
        fi
        cleanup_mount
    else
        cleanup_mount
    fi
    if [ "$marker_ok" -ne 1 ]; then
        echo "DRIVE_DIAG_SKIPPED: marker GREENLIGHT_DRIVE_DIAG absent on $BOOT_DEV"
        exit 0
    fi
fi

echo "DRIVE_DIAG_ARMED: target=${USB_DIR:-$BOOT_DEV} poll_us=$POLL_INTERVAL_US flush_ticks=$FLUSH_TICKS"

# 2. Startup ADV7180 snapshot + initial USB flush
prev_rev=$(read_reverse_state)
capture_adv7180 "startup"
flush_snapshot || true

if [ "$RUN_ONCE" = "1" ]; then
    echo "DRIVE_DIAG_ONCE_DONE"
    exit 0
fi

# 3. Continuous 250ms Reverse-edge watcher + 10s periodic snapshotter
ticks=0
while [ "$STOP_REQ" -eq 0 ]; do
    usleep "$POLL_INTERVAL_US" 2>/dev/null || sleep 1
    cur_rev=$(read_reverse_state)
    if [ "$cur_rev" != "$prev_rev" ]; then
        if [ "$cur_rev" = "1" ]; then
            capture_adv7180 "reverse_enter"
            usleep 250000 2>/dev/null || true
            capture_adv7180 "reverse_settled"
        else
            capture_adv7180 "reverse_exit"
        fi
        prev_rev="$cur_rev"
        flush_snapshot || true
        ticks=0
        continue
    fi
    ticks=$((ticks + 1))
    if [ "$ticks" -ge "$FLUSH_TICKS" ]; then
        flush_snapshot || true
        ticks=0
    fi
done

capture_adv7180 "shutdown"
flush_snapshot || true
exit 0
