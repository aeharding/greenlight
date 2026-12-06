#!/bin/sh
# Greenlight OS — Minimal Reversible Stock Mazda Connect v70/v74 Carrier Hook (Issue #26 AC #6)
#
# Intended to be called once during early stock Linux 3.0.35 boot (from /jci/scripts/stage_1.sh).
# - Performs ZERO writes to internal CMU flash.
# - Scans removable USB-hub SD paths (/tmp/mnt/sd_nav, /dev/sd[a-d]1 — covering all 3 USB hub
#   slots; never touches internal eMMC /dev/mmcblk* or /dev/mtd*).
# - Handles pre-mounted read-only or noexec FAT32 mounts (remounts CMUBOOT RW for cmu-boot.state
#   and restores RO on fallthrough; copies verified <8 MiB binary to 0700 /tmp if noexec/non-+x).
# - Hands off to `greenlight-boot boot --boot-dir <CMUBOOT>` (enforcing FMVSS 111 Reverse check,
#   hold-back escape hatch, SHA-256 verification, max_unsettled_boots=2 decrement, and
#   /tmp/mnt/data_persist RO quiesce before soft-kexec).
# - If SD card is absent OR `greenlight-boot` exits non-zero (exit 10..15), cleans up any temporary
#   mount/file and returns 0 so stock Mazda Connect boots normally.

MOUNT_DIR="${GL_HOOK_MOUNT_DIR:-/tmp/mnt/cmuboot}"
MOUNT_CANDIDATES="${GL_HOOK_MOUNT_CANDIDATES:-/tmp/mnt/sd_nav /tmp/mnt/cmuboot /tmp/mnt/sda1}"
TMP_EXEC_DIR="${GL_HOOK_TMP_DIR:-/tmp}"
STATE_FILE="${GL_BOOT_STATE_FILE:-/tmp/.greenlight-boot-state}"
WAIT_S="${GL_HOOK_WAIT_S:-4}"
SKIP_DEV_SCAN="${GL_HOOK_SKIP_DEV_SCAN:-0}"
MAX_BOOT_BIN_BYTES=8388608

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

# Avoid double-invoking greenlight-boot if an early-boot hook already executed during this boot
if [ -f "$STATE_FILE" ] && [ ! -L "$STATE_FILE" ]; then
    prev_state=$(head -n 1 "$STATE_FILE" 2>/dev/null || true)
    if [ "$prev_state" = "ran" ]; then
        exit 0
    fi
fi

has_valid_cmuboot() {
    d="$1"
    # Check regular non-symlink files (-f, not -x: stock FAT32 mounts may use fmask=0133/noexec)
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

# 1. Check already-mounted removable SD paths first
for cand in $MOUNT_CANDIDATES; do
    if has_valid_cmuboot "$cand"; then
        BOOT_DIR="$cand"
        break
    fi
done

# 2. If not yet mounted, probe removable USB-hub SD partitions (/dev/sd[a-d]1 — 3-slot hub + spare)
if [ -z "$BOOT_DIR" ] && [ "$SKIP_DEV_SCAN" != "1" ]; then
    mkdir -p "$MOUNT_DIR" 2>/dev/null || true
    ticks=0
    max_ticks=$((WAIT_S * 4))
    while [ "$ticks" -lt "$max_ticks" ] && [ -z "$BOOT_DIR" ]; do
        for dev in /dev/sda1 /dev/sdb1 /dev/sdc1 /dev/sdd1; do
            [ -b "$dev" ] || continue
            # Mount removable SD CMUBOOT RW so greenlight-boot can atomically update cmu-boot.state
            if mount -t vfat -o rw,noatime,sync,nosuid,nodev "$dev" "$MOUNT_DIR" 2>/dev/null; then
                if has_valid_cmuboot "$MOUNT_DIR"; then
                    MOUNTED_BY_HOOK=1
                    BOOT_DIR="$MOUNT_DIR"
                    break
                fi
                umount "$MOUNT_DIR" 2>/dev/null || true
            fi
        done
        [ -n "$BOOT_DIR" ] && break
        if command -v usleep >/dev/null 2>&1; then
            usleep 250000
            ticks=$((ticks + 1))
        else
            sleep 1
            ticks=$((ticks + 4))
        fi
    done
fi

# 3. No Greenlight SD card present -> Pull-SD-to-Stock guarantee (return 0 to stock Mazda Connect)
if [ -z "$BOOT_DIR" ]; then
    exit 0
fi

# 4. Ensure pre-mounted CMUBOOT (e.g. stock /tmp/mnt/sd_nav mounted ro) is temporarily RW
if [ "$MOUNTED_BY_HOOK" -eq 0 ] && mount_has_opt "$BOOT_DIR" "ro"; then
    if mount -o remount,rw "$BOOT_DIR" 2>/dev/null; then
        REMOUNTED_RO_RESTORE=1
    else
        # Cannot persist cmu-boot.state safely on read-only mount -> fail closed to stock Mazda Connect
        exit 0
    fi
fi

# 5. Validate binary size (regular non-symlink <= 8 MiB) and stage into 0700 /tmp if noexec/non-+x
BOOT_SRC="$BOOT_DIR/greenlight-boot"
BIN_SZ=$(wc -c < "$BOOT_SRC" 2>/dev/null | tr -d ' ')
case "$BIN_SZ" in
    ""|*[!0-9]*) exit 0 ;;
esac
if [ "$BIN_SZ" -le 0 ] || [ "$BIN_SZ" -gt "$MAX_BOOT_BIN_BYTES" ]; then
    exit 0
fi

EXEC_BIN="$BOOT_SRC"
if [ ! -x "$BOOT_SRC" ] || mount_has_opt "$BOOT_DIR" "noexec"; then
    TMP_EXEC="${TMP_EXEC_DIR}/greenlight-boot.run.$$"
    rm -f "$TMP_EXEC" 2>/dev/null || true
    if ( umask 077 && cp -f "$BOOT_SRC" "$TMP_EXEC" && chmod 700 "$TMP_EXEC" ) && [ -f "$TMP_EXEC" ] && [ ! -L "$TMP_EXEC" ]; then
        EXEC_BIN="$TMP_EXEC"
    else
        exit 0
    fi
fi

# 6. Invoke verified static ARMv7 carrier chainloader (never returns on successful kexec handoff)
if [ ! -L "$STATE_FILE" ]; then
    ( umask 077 && printf 'ran\n' > "$STATE_FILE" ) 2>/dev/null || true
fi
"$EXEC_BIN" boot --boot-dir "$BOOT_DIR" >/tmp/greenlight-boot.log 2>&1 || true

# Non-zero exit (10..15: Reverse engaged, hold-back escape, exhausted attempts, corrupt manifest, etc.):
# unmount/restore RO cleanly and fall straight through to factory Mazda Connect!
cleanup
exit 0
