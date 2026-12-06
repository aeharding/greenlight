#!/bin/sh
# Greenlight OS — First-Party Standalone Reversible Bootstrap Hook (Issue #32 Track A)
#
# Runs on stock Mazda Connect Gen-1 Linux 3.0.35 (e.g. from /jci/scripts/stage_1.sh) and
# hands off cleanly to `/mnt/cmuboot/greenlight-boot boot --boot-dir <CMUBOOT>` per
# `docs/boot-spec.md`.
#
# Mandatory safety & co-residency guarantees:
# - ZERO writes to internal CMU flash (NOR, NAND, eMMC /dev/mmcblk*, /dev/mtd*, OCOTP).
# - Shared single-invocation state file (`/tmp/.greenlight-boot-state`) so neither Track B
#   early-boot hooks nor Open Connect can ever double-invoke `greenlight-boot` in one boot.
# - Probes already-mounted removable SD paths + removable USB-hub `/dev/sd[a-d]1` ONLY.
# - Handles read-only (`remount,rw` -> restore `ro` on fall-through) and `noexec`/non-`+x`
#   FAT32 mounts (validates regular non-symlink <= 8 MiB binary, stages to `0700` `/tmp`).
# - Clean Fall-Through Invariant: if SD is absent or `greenlight-boot` exits non-zero
#   (10..15: missing manifest, SHA-256 mismatch, exhausted attempts, FMVSS 111 Reverse 13,
#   hold-back / skip-once 14, or error 15), cleans up temp files, unmounts any hook mount,
#   restores RO on pre-mounted CMUBOOT, AND ensures `/tmp/mnt/data_persist` is left RW so
#   Open Connect and Stock Mazda Connect boot normally with zero interference!

MOUNT_DIR="${GL_HOOK_MOUNT_DIR:-/tmp/mnt/cmuboot}"
MOUNT_CANDIDATES="${GL_HOOK_MOUNT_CANDIDATES:-/tmp/mnt/sd_nav /tmp/mnt/cmuboot /tmp/mnt/sda1 /tmp/mnt/sda}"
TMP_EXEC_DIR="${GL_HOOK_TMP_DIR:-/tmp}"
STATE_FILE="${GL_BOOT_STATE_FILE:-/tmp/.greenlight-boot-state}"
LOCK_DIR="${GL_HOOK_LOCK_DIR:-/tmp/.greenlight-boot-hook.lock}"
PROC_MOUNTS="${GL_HOOK_PROC_MOUNTS:-/proc/mounts}"
DATA_PERSIST_MP="${GL_HOOK_DATA_PERSIST:-/tmp/mnt/data_persist}"
# Stock Mazda 74.00.324A stage_1.sh runs ~10s before the 0424:4040 USB SD reader enumerates
# (`/dev/sda1` appears at T=17.9-23.4s in dmesg); launched detached via `setsid` so stock boot
# incurs 0 ms delay while this wait loop catches `/dev/sda1` immediately on enumeration!
WAIT_S="${GL_HOOK_WAIT_S:-25}"
case "$WAIT_S" in
    ""|*[!0-9]*) WAIT_S=25 ;;
esac
if [ "$WAIT_S" -gt 60 ]; then
    WAIT_S=60
fi
SKIP_DEV_SCAN="${GL_HOOK_SKIP_DEV_SCAN:-0}"
MAX_BOOT_BIN_BYTES=8388608

LOCK_ACQUIRED=0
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
    # Clean fall-through invariant (#32): if greenlight-boot aborted after remounting stock
    # `/tmp/mnt/data_persist` read-only, restore RW so Open Connect / Stock Mazda boot cleanly.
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
    if [ "$LOCK_ACQUIRED" -eq 1 ]; then
        rmdir "$LOCK_DIR" 2>/dev/null || true
        LOCK_ACQUIRED=0
    fi
}
# Ignore SIGHUP so detached async execution from `stage_1.sh` survives parent shell exit.
trap '' HUP
trap cleanup EXIT TERM INT

# Atomic single-instance guard (prevents concurrent async hook invocations from racing on mount).
if ! mkdir "$LOCK_DIR" 2>/dev/null; then
    exit 0
fi
LOCK_ACQUIRED=1

# Co-residency guard: never double-invoke `greenlight-boot` if an early-boot hook or
# Open Connect carrier already ran during this ignition cycle.
if [ -f "$STATE_FILE" ] && [ ! -L "$STATE_FILE" ]; then
    prev_state=$(head -n 1 "$STATE_FILE" 2>/dev/null || true)
    if [ "$prev_state" = "ran" ]; then
        exit 0
    fi
fi

has_valid_cmuboot() {
    d="$1"
    # Regular non-symlink files only (-f, not -x: stock FAT32 mounts may use fmask/noexec)
    [ -d "$d" ] && [ ! -L "$d" ] \
        && [ -f "$d/cmu-boot.toml" ] && [ ! -L "$d/cmu-boot.toml" ] \
        && [ -f "$d/greenlight-boot" ] && [ ! -L "$d/greenlight-boot" ]
}

# 1. Check already-mounted removable SD paths first
for cand in $MOUNT_CANDIDATES; do
    if has_valid_cmuboot "$cand"; then
        BOOT_DIR="$cand"
        break
    fi
done

# 2. If not yet mounted, wait for removable USB-hub SD partitions (/dev/sd[a-d]1 — NEVER mmcblk/mtd!)
#    and re-check auto-mounted candidates on every tick (catches stock mdev/udev mounts too).
if [ -z "$BOOT_DIR" ] && [ "$SKIP_DEV_SCAN" != "1" ]; then
    mkdir -p "$MOUNT_DIR" 2>/dev/null || true
    ticks=0
    max_ticks=$((WAIT_S * 4))
    while [ "$ticks" -lt "$max_ticks" ] && [ -z "$BOOT_DIR" ]; do
        for cand in $MOUNT_CANDIDATES; do
            if has_valid_cmuboot "$cand"; then
                BOOT_DIR="$cand"
                break
            fi
        done
        [ -n "$BOOT_DIR" ] && break
        for dev in /dev/sda1 /dev/sdb1 /dev/sdc1 /dev/sdd1; do
            [ -b "$dev" ] || continue
            # P2-2: Probe unknown removable USB/SD partitions READ-ONLY first so unrelated user
            # music drives are never mounted RW; remount RW ONLY after confirming CMUBOOT!
            if mount -t vfat -o ro,noatime,nosuid,nodev,noexec "$dev" "$MOUNT_DIR" 2>/dev/null; then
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
        if command -v usleep >/dev/null 2>&1; then
            usleep 250000
            ticks=$((ticks + 1))
        else
            sleep 1
            ticks=$((ticks + 4))
        fi
    done
fi

# 3. Pull-SD-to-Stock guarantee: no Greenlight SD card present -> exit 0 cleanly
if [ -z "$BOOT_DIR" ]; then
    exit 0
fi

# 4. If stock mounted CMUBOOT read-only (e.g. /tmp/mnt/sd_nav), briefly remount RW for state updates
if [ "$MOUNTED_BY_HOOK" -eq 0 ] && mount_has_opt "$BOOT_DIR" "ro"; then
    if mount -o remount,rw "$BOOT_DIR" 2>/dev/null; then
        REMOUNTED_RO_RESTORE=1
    else
        # Cannot persist anti-bootloop cmu-boot.state safely -> fail closed to stock Mazda / Open Connect
        exit 0
    fi
fi

# 5. Validate carrier binary (regular non-symlink <= 8 MiB) & stage into 0700 /tmp if noexec/non-+x
BOOT_SRC="$BOOT_DIR/greenlight-boot"
BIN_SZ=$(wc -c < "$BOOT_SRC" 2>/dev/null | tr -d ' \t\r\n')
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
    if ( umask 077 && cp -f "$BOOT_SRC" "$TMP_EXEC" && chmod 700 "$TMP_EXEC" ) \
        && [ -f "$TMP_EXEC" ] && [ ! -L "$TMP_EXEC" ]; then
        EXEC_BIN="$TMP_EXEC"
    else
        exit 0
    fi
fi

# 6. Mark single-invocation state and invoke verified static ARMv7 carrier chainloader.
#    Passing `--quiesce-mount "$BOOT_DIR"` locks CMUBOOT RO cleanly before kexec (compatible with
#    both current and older carrier binaries while `greenlight-boot` syncs stock relfs globally).
if [ ! -L "$STATE_FILE" ]; then
    ( umask 077 && printf 'ran\n' > "$STATE_FILE" ) 2>/dev/null || true
fi
"$EXEC_BIN" boot --boot-dir "$BOOT_DIR" --quiesce-mount "$BOOT_DIR" >/tmp/greenlight-boot.log 2>&1 || true

# Fall-through (exit 10..15: Reverse 13, hold-back / skip-once 14, exhausted 12, SHA mismatch 11):
# restore mounts + ensure /tmp/mnt/data_persist RW and return 0 to Open Connect / Stock Mazda!
cleanup
exit 0
