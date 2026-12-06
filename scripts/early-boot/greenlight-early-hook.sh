#!/bin/sh
# Greenlight OS — Experimental Early-Boot Carrier Hook & Opt-In Targeted USB Bring-Up (Issue #32 Track B)
#
# Designed to run during stock Linux 3.0.35 early boot (e.g. unpinned /jci/scripts/stage_1.sh @ ~8.4 s
# or Open Connect ignition @ ~6.4 s) while guaranteeing:
# 1. ZERO writes to internal CMU flash (strictly scans USB /dev/sd[a-d]1; rejects all mmcblk*/mtd*).
# 2. FMVSS 111 Reverse check BEFORE any early USB bring-up, wait loop, or kexec handoff.
# 3. Strictly opt-in targeted early USB bring-up (`GL_EARLY_USB_BRINGUP=1`, default `0`):
#    - Pre-loads zero-dep `usb-storage.ko` (idempotent when stock `usb_drivers.sh` runs on fallthrough).
#    - Asserts `DO_HOST1_PWR=1` and VIP `DO_USB_PWR_EN=1` (matching stock steady state).
#    - Authorizes EXCLUSIVELY Bus 2 `0424:2640` (center-console hub) and `0424:4040` (SD reader)
#      by exact VID:PID — NEVER writes blanket `authorized_default=1` or authorizes other USB devices.
# 4. 100% side-by-side compatibility with Open Connect & Stock Mazda Connect:
#    - Never touches /usr/bin/autostart or /tmp/open-connect/*.
#    - Leaves / RO, /tmp/mnt/data_persist RW, usb1/usb2 authorized_default=0, and zero leftover
#      mounts or temp executables on fallthrough.
#    - Coordinates with secondary hooks via /tmp/.greenlight-boot-state (`ran` vs `deferred_no_usb`)
#      so greenlight-boot is NEVER double-invoked or double-decremented.
#
# See docs/early-boot-and-pnp-research.md for Probe #1/#2 silicon timelines & bench trial steps.

MOUNT_DIR="${GL_EARLY_MOUNT_DIR:-/tmp/mnt/cmuboot}"
MOUNT_CANDIDATES="${GL_EARLY_MOUNT_CANDIDATES:-/tmp/mnt/sd_nav /tmp/mnt/cmuboot /tmp/mnt/sda1}"
TMP_EXEC_DIR="${GL_EARLY_TMP_DIR:-/tmp}"
STATE_FILE="${GL_BOOT_STATE_FILE:-/tmp/.greenlight-boot-state}"
PROC_MOUNTS="${GL_EARLY_PROC_MOUNTS:-/proc/mounts}"
DATA_PERSIST_MP="${GL_EARLY_DATA_PERSIST:-/tmp/mnt/data_persist}"
SYSFS_ROOT="${GL_EARLY_SYSFS_ROOT:-}"
SYSFS_ROOT="${SYSFS_ROOT%/}"
EARLY_USB_BRINGUP="${GL_EARLY_USB_BRINGUP:-0}"
USB_STORAGE_KO="${GL_EARLY_USB_STORAGE_KO:-/lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko}"
INSMOD_BIN="${GL_EARLY_INSMOD_BIN:-insmod}"
if [ -n "${GL_EARLY_WAIT_MS:-}" ]; then
    WAIT_MS="$GL_EARLY_WAIT_MS"
elif [ "$EARLY_USB_BRINGUP" = "1" ]; then
    WAIT_MS=2500
else
    WAIT_MS=1200
fi
SKIP_DEV_SCAN="${GL_EARLY_SKIP_DEV_SCAN:-0}"
MODPROBE_LIST="${GL_EARLY_MODPROBE_LIST:-}"
MAX_BOOT_BIN_BYTES=8388608

case "$WAIT_MS" in
    ""|*[!0-9]*) WAIT_MS=1200 ;;
esac
if [ "$WAIT_MS" -gt 15000 ]; then
    WAIT_MS=15000
fi

MOUNTED_BY_HOOK=0
REMOUNTED_RO_RESTORE=0
BOOT_DIR=""
TMP_EXEC=""

mount_has_opt() {
    target="$1"
    opt="$2"
    [ -r "$PROC_MOUNTS" ] || return 1
    awk -v m="$target" -v o="$opt" '
        $2 == m {
            n = split($4, a, ",")
            for (i = 1; i <= n; i++) if (a[i] == o) { found = 1; exit }
        }
        END { exit(found ? 0 : 1) }
    ' "$PROC_MOUNTS" 2>/dev/null
}

ensure_data_persist_rw() {
    if [ -n "$DATA_PERSIST_MP" ] && mount_has_opt "$DATA_PERSIST_MP" "ro"; then
        mount -o remount,rw "$DATA_PERSIST_MP" 2>/dev/null || true
    fi
}

cleanup() {
    if [ -n "$TMP_EXEC" ]; then
        rm -f "$TMP_EXEC" 2>/dev/null || true
        TMP_EXEC=""
    fi
    if [ "$REMOUNTED_RO_RESTORE" -eq 1 ] && [ -n "$BOOT_DIR" ]; then
        sync
        mount -o remount,ro "$BOOT_DIR" 2>/dev/null || true
        REMOUNTED_RO_RESTORE=0
    fi
    if [ "$MOUNTED_BY_HOOK" -eq 1 ]; then
        sync
        umount "$MOUNT_DIR" 2>/dev/null || true
        MOUNTED_BY_HOOK=0
    fi
    ensure_data_persist_rw
}
trap cleanup EXIT TERM INT HUP

write_state() {
    st="$1"
    if [ ! -L "$STATE_FILE" ]; then
        ( umask 077 && printf '%s\n' "$st" > "$STATE_FILE" ) 2>/dev/null || true
    fi
}

# FMVSS 111 Reverse pre-check using exact stock double-inversion polarity:
#   - /sys/class/gpio/Reverse (active_low=1): value=0 => Reverse, value=1 => Park
#   - /sys/class/gpio/gpio43  (active_low=0): value=1 => Reverse, value=0 => Park
# Fails CLOSED (returns 0 = Reverse) if an existing node is a symlink, unreadable, or malformed.
is_reverse_engaged() {
    for gdir in "${SYSFS_ROOT}/sys/class/gpio/Reverse" "${SYSFS_ROOT}/sys/class/gpio/gpio43"; do
        if [ -L "$gdir/value" ]; then
            return 0
        fi
        [ -e "$gdir/value" ] || continue
        [ -r "$gdir/value" ] || return 0
        val=$(tr -d ' \t\r\n' < "$gdir/value" 2>/dev/null || true)
        al="0"
        if [ -L "$gdir/active_low" ]; then
            return 0
        elif [ -r "$gdir/active_low" ]; then
            al=$(tr -d ' \t\r\n' < "$gdir/active_low" 2>/dev/null || printf '0')
        elif [ "$gdir" = "${SYSFS_ROOT}/sys/class/gpio/Reverse" ]; then
            al="1"
        fi
        case "${al}:${val}" in
            1:0|0:1) return 0 ;;
            1:1|0:0) return 1 ;;
            *) return 0 ;;
        esac
    done
    return 1
}

# Strictly VID:PID-scoped Bus-2 authorization (ONLY 0424:2640 hub + 0424:4040 SD card reader).
# NEVER writes authorized_default=1 and NEVER authorizes any other USB device!
authorize_cmuboot_usb_chain() {
    usb_dir="${SYSFS_ROOT}/sys/bus/usb/devices"
    [ -d "$usb_dir" ] || return 0
    for dev_dir in "$usb_dir"/2-*; do
        [ -d "$dev_dir" ] || continue
        case "$dev_dir" in
            *:*) continue ;;
        esac
        [ -r "$dev_dir/idVendor" ] && [ ! -L "$dev_dir/idVendor" ] || continue
        [ -r "$dev_dir/idProduct" ] && [ ! -L "$dev_dir/idProduct" ] || continue
        [ -f "$dev_dir/authorized" ] && [ ! -L "$dev_dir/authorized" ] && [ -w "$dev_dir/authorized" ] || continue
        vid=$(tr 'A-F' 'a-f' < "$dev_dir/idVendor" 2>/dev/null | tr -d ' \t\r\n')
        pid=$(tr 'A-F' 'a-f' < "$dev_dir/idProduct" 2>/dev/null | tr -d ' \t\r\n')
        case "${vid}:${pid}" in
            0424:2640|0424:4040)
                cur=$(tr -d ' \t\r\n' < "$dev_dir/authorized" 2>/dev/null || printf '0')
                if [ "$cur" != "1" ]; then
                    printf '1\n' > "$dev_dir/authorized" 2>/dev/null || true
                fi
                ;;
        esac
    done
}

# Assert DO_HOST1_PWR=1 and VIP DO_USB_PWR_EN=1 idempotently (stock steady state for 0424:2640 VBUS).
assert_early_usb_vbus() {
    for gname in DO_HOST1_PWR DO_USB_PWR_EN; do
        gval="${SYSFS_ROOT}/sys/class/gpio/${gname}/value"
        if [ -f "$gval" ] && [ ! -L "$gval" ] && [ -w "$gval" ]; then
            cur=$(tr -d ' \t\r\n' < "$gval" 2>/dev/null || printf '0')
            if [ "$cur" != "1" ]; then
                printf '1\n' > "$gval" 2>/dev/null || true
            fi
        fi
    done
}

# Opt-in early USB bring-up (GL_EARLY_USB_BRINGUP=1) verified against Stock 74.00.324A Probe #2:
#   1. Load zero-dep usb-storage.ko if not yet loaded (harmless when usb_drivers.sh runs later).
#   2. Assert DO_HOST1_PWR=1 and VIP DO_USB_PWR_EN=1 (stock steady state for 0424:2640 hub VBUS).
#   3. Authorize strictly 0424:2640 + 0424:4040 on Bus 2 (never blanket authorized_default=1).
run_early_usb_bringup() {
    proc_mods="${SYSFS_ROOT}/proc/modules"
    need_usb_storage=1
    if [ -r "$proc_mods" ] && awk '$1 == "usb_storage" { found = 1; exit } END { exit(found ? 0 : 1) }' "$proc_mods" 2>/dev/null; then
        need_usb_storage=0
    fi
    if [ "$need_usb_storage" -eq 1 ] && [ -f "$USB_STORAGE_KO" ] && [ ! -L "$USB_STORAGE_KO" ]; then
        "$INSMOD_BIN" "$USB_STORAGE_KO" >/dev/null 2>&1 || true
    fi

    assert_early_usb_vbus
    authorize_cmuboot_usb_chain
}

# Guard against double-invocation if already executed during this boot cycle
if [ -f "$STATE_FILE" ] && [ ! -L "$STATE_FILE" ]; then
    prev=$(head -n 1 "$STATE_FILE" 2>/dev/null || true)
    if [ "$prev" = "ran" ]; then
        exit 0
    fi
fi

# FMVSS 111: Abort immediately BEFORE any early USB bring-up or wait delay if Reverse is engaged!
if is_reverse_engaged; then
    write_state "ran"
    exit 0
fi

has_valid_cmuboot() {
    d="$1"
    [ -d "$d" ] && [ ! -L "$d" ] \
        && [ -f "$d/cmu-boot.toml" ] && [ ! -L "$d/cmu-boot.toml" ] \
        && [ -f "$d/greenlight-boot" ] && [ ! -L "$d/greenlight-boot" ]
}

# Optional opt-in module pre-load if explicitly requested via GL_EARLY_MODPROBE_LIST
if [ -n "$MODPROBE_LIST" ] && command -v modprobe >/dev/null 2>&1; then
    for mod in $MODPROBE_LIST; do
        case "$mod" in
            *[!A-Za-z0-9_-]*) continue ;;
        esac
        modprobe "$mod" >/dev/null 2>&1 || true
    done
fi

# 1. Check already-mounted removable SD paths first (0 ms fast path)
for cand in $MOUNT_CANDIDATES; do
    if has_valid_cmuboot "$cand"; then
        BOOT_DIR="$cand"
        break
    fi
done

# 1b. Opt-in targeted 0424:2640 / 0424:4040 early USB bring-up (default OFF: GL_EARLY_USB_BRINGUP=0)
if [ -z "$BOOT_DIR" ] && [ "$EARLY_USB_BRINGUP" = "1" ]; then
    run_early_usb_bringup
fi

# 2. Bounded scan of removable USB-hub SD partitions (/dev/sd[a-d]1 ONLY — NEVER mmcblk*/mtd*).
#    Probe RO first so user music USB sticks are NEVER mounted RW; remount RW only once CMUBOOT matches.
SAW_USB_BLOCK=0
if [ -z "$BOOT_DIR" ] && [ "$SKIP_DEV_SCAN" != "1" ]; then
    mkdir -p "$MOUNT_DIR" 2>/dev/null || true
    elapsed=0
    while [ "$elapsed" -le "$WAIT_MS" ] && [ -z "$BOOT_DIR" ]; do
        # FMVSS 111: Exit immediately if Reverse engages mid-wait!
        if is_reverse_engaged; then
            write_state "ran"
            exit 0
        fi
        # Re-check VBUS GPIOs (idempotent if already 1) & VID:PID allowlist on every tick so
        # late-exported DO_USB_PWR_EN and 2-1.1 (0424:4040) after 2-1 (0424:2640) are caught cleanly
        if [ "$EARLY_USB_BRINGUP" = "1" ]; then
            assert_early_usb_vbus
            authorize_cmuboot_usb_chain
        fi
        for cand in $MOUNT_CANDIDATES; do
            if has_valid_cmuboot "$cand"; then
                BOOT_DIR="$cand"
                break
            fi
        done
        [ -n "$BOOT_DIR" ] && break
        for dev in /dev/sda1 /dev/sdb1 /dev/sdc1 /dev/sdd1; do
            [ -b "$dev" ] || continue
            SAW_USB_BLOCK=1
            if mount -t vfat -o ro,noatime,nosuid,nodev "$dev" "$MOUNT_DIR" 2>/dev/null; then
                if has_valid_cmuboot "$MOUNT_DIR"; then
                    if mount -o remount,rw,noatime,sync,nosuid,nodev "$MOUNT_DIR" 2>/dev/null; then
                        MOUNTED_BY_HOOK=1
                        BOOT_DIR="$MOUNT_DIR"
                        break
                    fi
                fi
                umount "$MOUNT_DIR" 2>/dev/null || true
            fi
        done
        [ -n "$BOOT_DIR" ] && break
        [ "$elapsed" -ge "$WAIT_MS" ] && break
        if command -v usleep >/dev/null 2>&1; then
            usleep 100000
            elapsed=$((elapsed + 100))
        else
            sleep 1
            elapsed=$((elapsed + 1000))
        fi
    done
fi

# 3. No CMUBOOT found -> record whether USB storage had enumerated yet so secondary stage_1 hook
#    can cleanly pick up if stock usb_drivers brings up 0424:4040 later!
if [ -z "$BOOT_DIR" ]; then
    if [ "$SAW_USB_BLOCK" -eq 0 ]; then
        write_state "deferred_no_usb"
    else
        write_state "no_cmuboot"
    fi
    exit 0
fi

# 4. Ensure pre-mounted CMUBOOT is temporarily RW (and restore RO on fallthrough)
if [ "$MOUNTED_BY_HOOK" -eq 0 ] && mount_has_opt "$BOOT_DIR" "ro"; then
    if mount -o remount,rw "$BOOT_DIR" 2>/dev/null; then
        REMOUNTED_RO_RESTORE=1
    else
        # Do NOT write 'ran': greenlight-boot never executed, so let stage_1.sh retry once mounts settle
        write_state "deferred_env"
        exit 0
    fi
fi

# 5. Validate regular non-symlink binary <= 8 MiB and stage into 0700 /tmp if noexec/non-+x
BOOT_SRC="$BOOT_DIR/greenlight-boot"
BIN_SZ=$(wc -c < "$BOOT_SRC" 2>/dev/null | tr -d ' ')
case "$BIN_SZ" in
    ""|*[!0-9]*)
        write_state "invalid_bin"
        exit 0
        ;;
esac
if [ "$BIN_SZ" -le 0 ] || [ "$BIN_SZ" -gt "$MAX_BOOT_BIN_BYTES" ]; then
    write_state "invalid_bin"
    exit 0
fi

EXEC_BIN="$BOOT_SRC"
if [ ! -x "$BOOT_SRC" ] || mount_has_opt "$BOOT_DIR" "noexec"; then
    TMP_EXEC="${TMP_EXEC_DIR}/greenlight-early-boot.run.$$"
    rm -f "$TMP_EXEC" 2>/dev/null || true
    if ( umask 077 && cp -f "$BOOT_SRC" "$TMP_EXEC" && chmod 700 "$TMP_EXEC" ) && [ -f "$TMP_EXEC" ] && [ ! -L "$TMP_EXEC" ]; then
        EXEC_BIN="$TMP_EXEC"
    else
        # Staging failed (e.g. /tmp not yet writable) — do NOT suppress secondary stage_1.sh hook
        write_state "deferred_env"
        exit 0
    fi
fi

# 6. Mark single-shot execution before handoff so any fallthrough never triggers double execution.
#    Re-check FMVSS 111 Reverse immediately before execution as final shell defense-in-depth!
write_state "ran"
if is_reverse_engaged; then
    cleanup
    exit 0
fi
"$EXEC_BIN" boot --boot-dir "$BOOT_DIR" --quiesce-mount "$BOOT_DIR" >/tmp/greenlight-early-boot.log 2>&1 || true

# Fallthrough to stock Mazda Connect / Open Connect with clean mounts and zero stale files
cleanup
exit 0
