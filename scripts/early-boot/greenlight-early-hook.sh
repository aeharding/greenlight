#!/bin/sh
# Greenlight OS — Experimental Early-Boot (<4s) Pre-Autostart Carrier Hook (Issue #32 Track B)
#
# Designed to run during stock Linux 3.0.35 early sysinit (BEFORE /usr/bin/autostart, vim_app,
# and Opera) while guaranteeing:
# 1. ZERO writes to internal CMU flash (strictly scans USB /dev/sd[a-d]1; rejects all mmcblk*/mtd*).
# 2. 100% side-by-side compatibility with Open Connect:
#    - Never touches /usr/bin/autostart or /tmp/open-connect/*.
#    - Leaves / RO, /tmp/mnt/data_persist untouched (or restored RW by greenlight-boot), and zero
#      leftover mounts or temp executables on fallthrough.
#    - Coordinates with secondary stage_1.sh hooks via /tmp/.greenlight-boot-state (`ran` vs
#      `deferred_no_usb`) so greenlight-boot is NEVER double-invoked or double-decremented.
# 3. Full FMVSS 111 Reverse deferral, anti-bootloop budget, skip-once, and Pull-SD-to-Stock.
#
# NOTE: Live hardware timing (LVDS state, built-in vs module-loaded usb_drivers, GPIO43 -EBUSY,
# and VIP DO_WDI window at ~+1.7 s) must be confirmed via bench-probe-early-boot.sh before enabling
# in production! See docs/early-boot-and-pnp-research.md.

MOUNT_DIR="${GL_EARLY_MOUNT_DIR:-/tmp/mnt/cmuboot}"
MOUNT_CANDIDATES="${GL_EARLY_MOUNT_CANDIDATES:-/tmp/mnt/sd_nav /tmp/mnt/cmuboot /tmp/mnt/sda1}"
TMP_EXEC_DIR="${GL_EARLY_TMP_DIR:-/tmp}"
STATE_FILE="${GL_BOOT_STATE_FILE:-/tmp/.greenlight-boot-state}"
WAIT_MS="${GL_EARLY_WAIT_MS:-1200}"
SKIP_DEV_SCAN="${GL_EARLY_SKIP_DEV_SCAN:-0}"
MODPROBE_LIST="${GL_EARLY_MODPROBE_LIST:-}"
MAX_BOOT_BIN_BYTES=8388608

case "$WAIT_MS" in
    ""|*[!0-9]*) WAIT_MS=1200 ;;
esac

MOUNTED_BY_HOOK=0
REMOUNTED_RO_RESTORE=0
BOOT_DIR=""
TMP_EXEC=""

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
}
trap cleanup EXIT TERM INT HUP

write_state() {
    st="$1"
    if [ ! -L "$STATE_FILE" ]; then
        ( umask 077 && printf '%s\n' "$st" > "$STATE_FILE" ) 2>/dev/null || true
    fi
}

# Guard against double-invocation if already executed during this boot cycle
if [ -f "$STATE_FILE" ] && [ ! -L "$STATE_FILE" ]; then
    prev=$(head -n 1 "$STATE_FILE" 2>/dev/null || true)
    if [ "$prev" = "ran" ]; then
        exit 0
    fi
fi

has_valid_cmuboot() {
    d="$1"
    [ -d "$d" ] && [ -f "$d/cmu-boot.toml" ] && [ ! -L "$d/cmu-boot.toml" ] \
        && [ -f "$d/greenlight-boot" ] && [ ! -L "$d/greenlight-boot" ]
}

mount_has_opt() {
    target="$1"
    opt="$2"
    [ -r /proc/mounts ] || return 1
    awk -v m="$target" -v o="$opt" '
        $2 == m {
            n = split($4, a, ",")
            for (i = 1; i <= n; i++) if (a[i] == o) { found = 1; exit }
        }
        END { exit(found ? 0 : 1) }
    ' /proc/mounts 2>/dev/null
}

# Optional opt-in module pre-load if live bench proves stock 3.0.35 loads USB drivers as modules
if [ -n "$MODPROBE_LIST" ] && command -v modprobe >/dev/null 2>&1; then
    for mod in $MODPROBE_LIST; do
        case "$mod" in
            *[!A-Za-z0-9_-]*) continue ;;
        esac
        modprobe "$mod" >/dev/null 2>&1 || true
    done
fi

# 1. Check already-mounted removable SD paths first
for cand in $MOUNT_CANDIDATES; do
    if has_valid_cmuboot "$cand"; then
        BOOT_DIR="$cand"
        break
    fi
done

# 2. Bounded scan of removable USB-hub SD partitions (/dev/sd[a-d]1 ONLY — NEVER mmcblk*/mtd*).
#    Probe RO first so user music USB sticks are NEVER mounted RW; remount RW only once CMUBOOT matches.
SAW_USB_BLOCK=0
if [ -z "$BOOT_DIR" ] && [ "$SKIP_DEV_SCAN" != "1" ]; then
    mkdir -p "$MOUNT_DIR" 2>/dev/null || true
    elapsed=0
    while [ "$elapsed" -le "$WAIT_MS" ] && [ -z "$BOOT_DIR" ]; do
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

# 6. Mark single-shot execution before handoff so any fallthrough never triggers double execution
write_state "ran"
"$EXEC_BIN" boot --boot-dir "$BOOT_DIR" >/tmp/greenlight-early-boot.log 2>&1 || true

# Fallthrough to stock Mazda Connect / Open Connect with clean mounts and zero stale files
cleanup
exit 0
