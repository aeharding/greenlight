#!/bin/sh
# Greenlight OS — Minimal Reversible Stock Mazda Connect v70/v74 Carrier Hook (Issue #26 AC #6)
#
# Intended to be called once during early stock Linux 3.0.35 boot (from /jci/scripts/stage_1.sh).
# - Performs ZERO writes to internal CMU flash.
# - Checks for a removable Greenlight SD card containing `cmu-boot.toml` + static `greenlight-boot`.
# - Hands off to `greenlight-boot boot --boot-dir <CMUBOOT>` (which enforces FMVSS 111 Reverse check,
#   hold-back escape hatch, SHA-256 verification, max_unsettled_boots=2 decrement, and /tmp/mnt/data_persist
#   RO quiesce before soft-kexec).
# - If SD card is absent OR `greenlight-boot` exits non-zero (exit 10..15), cleans up any temporary
#   mount and returns 0 so stock Mazda Connect boots normally.

MOUNT_DIR="${GL_HOOK_MOUNT_DIR:-/tmp/mnt/cmuboot}"
MOUNT_CANDIDATES="${GL_HOOK_MOUNT_CANDIDATES:-/tmp/mnt/sd_nav /tmp/mnt/cmuboot /tmp/mnt/sda1}"
WAIT_S="${GL_HOOK_WAIT_S:-4}"
SKIP_DEV_SCAN="${GL_HOOK_SKIP_DEV_SCAN:-0}"

MOUNTED_BY_HOOK=0
BOOT_DIR=""

cleanup() {
    if [ "$MOUNTED_BY_HOOK" -eq 1 ]; then
        sync
        umount "$MOUNT_DIR" 2>/dev/null || true
        MOUNTED_BY_HOOK=0
    fi
}
trap cleanup EXIT TERM INT HUP

has_valid_cmuboot() {
    d="$1"
    [ -d "$d" ] && [ -f "$d/cmu-boot.toml" ] && [ ! -L "$d/cmu-boot.toml" ] \
        && [ -x "$d/greenlight-boot" ] && [ ! -L "$d/greenlight-boot" ]
}

# 1. Check already-mounted removable SD paths first
for cand in $MOUNT_CANDIDATES; do
    if has_valid_cmuboot "$cand"; then
        BOOT_DIR="$cand"
        break
    fi
done

# 2. If not yet mounted, probe removable USB-hub SD partitions (/dev/sda1, /dev/sdb1) briefly
if [ -z "$BOOT_DIR" ] && [ "$SKIP_DEV_SCAN" != "1" ]; then
    mkdir -p "$MOUNT_DIR" 2>/dev/null || true
    ticks=0
    max_ticks=$((WAIT_S * 4))
    while [ "$ticks" -lt "$max_ticks" ] && [ -z "$BOOT_DIR" ]; do
        for dev in /dev/sda1 /dev/sdb1; do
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

# 4. Invoke verified static ARMv7 carrier chainloader (never returns on successful kexec handoff)
"$BOOT_DIR/greenlight-boot" boot --boot-dir "$BOOT_DIR" >/tmp/greenlight-boot.log 2>&1
rc=$?

# Non-zero exit (10..15: Reverse engaged, hold-back escape, exhausted attempts, corrupt manifest, etc.):
# unmount cleanly and fall straight through to factory Mazda Connect!
cleanup
exit 0
