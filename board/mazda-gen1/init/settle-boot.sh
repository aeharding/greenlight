#!/bin/sh
# Greenlight OS — Atomic Healthy-Boot Settle Worker (Issue #26 AC #2)
#
# Runs asynchronously in the background (NEVER blocking greenlightd, DO_WDI, or FMVSS 111
# Reverse preemption):
# 1. Waits (bounded timeout) for /run/greenlight/healthy (atomically written by greenlightd
#    ONLY after DRM/KMS scanout + Renesas VIP SPI ACK + DO_WDI watchdog kicks are all live).
# 2. Briefly mounts CMUBOOT (p1 FAT32) RW with noatime,sync,nosuid,nodev,noexec.
# 3. Invokes `greenlight-boot settle --boot-dir <MNT>` to atomically reset cmu-boot.state
#    back to `status=settled` and restore `remaining_attempts = max_unsettled_boots`.
# 4. Calls `sync`, remounts RO, and unmounts CMUBOOT unconditionally (even on error/signal).
#
# Usage:
#   settle-boot.sh [BOOT_DEV]
#   settle-boot.sh --dir-mode <BOOT_DIR>   (unprivileged host test mode — skips mount/umount)

set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=board/mazda-gen1/init/lib-runtime.sh
. "$SCRIPT_DIR/lib-runtime.sh"

HEALTH_FILE="${GL_HEALTH_FILE:-/run/greenlight/healthy}"
SETTLED_STAMP="${GL_SETTLED_STAMP:-/run/greenlight/settled}"
MNT_DIR="${GL_CMUBOOT_MNT:-/mnt/cmuboot}"
TIMEOUT_S="${GL_SETTLE_TIMEOUT_S:-60}"
BOOT_BIN_OVERRIDE="${GL_BOOT_BIN:-}"

DIR_MODE=0
BOOT_DEV=""
BOOT_DIR=""

if [ "${1:-}" = "--dir-mode" ]; then
    DIR_MODE=1
    BOOT_DIR="${2:-}"
    if [ -z "$BOOT_DIR" ] || [ ! -d "$BOOT_DIR" ]; then
        echo "BOOT_SETTLE_FAIL: invalid --dir-mode directory" >&2
        exit 2
    fi
else
    BOOT_DEV="${1:-}"
fi

# 1. Fail-closed wait for greenlightd healthy marker (must be regular non-symlink file with status=healthy)
is_daemon_healthy() {
    [ -f "$HEALTH_FILE" ] && [ ! -L "$HEALTH_FILE" ] && [ -r "$HEALTH_FILE" ] || return 1
    grep -Fx "status=healthy" "$HEALTH_FILE" >/dev/null 2>&1
}

elapsed_ticks=0
max_ticks=$((TIMEOUT_S * 4))
while [ "$elapsed_ticks" -lt "$max_ticks" ]; do
    if is_daemon_healthy; then
        break
    fi
    if command -v usleep >/dev/null 2>&1; then
        usleep 250000
        elapsed_ticks=$((elapsed_ticks + 1))
    else
        sleep 1
        elapsed_ticks=$((elapsed_ticks + 4))
    fi
done

if ! is_daemon_healthy; then
    echo "BOOT_SETTLE_SKIPPED: daemon_not_healthy (timeout=${TIMEOUT_S}s, leaving cmu-boot.state unsettled)"
    exit 1
fi

# 2. Locate greenlight-boot binary (exec-capable regular files only; never execute from noexec CMUBOOT in mount mode)
resolve_boot_bin() {
    dir="$1"
    if [ -n "$BOOT_BIN_OVERRIDE" ] && [ -f "$BOOT_BIN_OVERRIDE" ] && [ -x "$BOOT_BIN_OVERRIDE" ] && [ ! -L "$BOOT_BIN_OVERRIDE" ]; then
        printf '%s\n' "$BOOT_BIN_OVERRIDE"
        return 0
    fi
    for cand in /bin/greenlight-boot /mnt/sys/usr/bin/greenlight-boot; do
        if [ -f "$cand" ] && [ -x "$cand" ] && [ ! -L "$cand" ]; then
            printf '%s\n' "$cand"
            return 0
        fi
    done
    if [ "$DIR_MODE" -eq 1 ] && [ -n "$dir" ] && [ -f "$dir/greenlight-boot" ] && [ -x "$dir/greenlight-boot" ] && [ ! -L "$dir/greenlight-boot" ]; then
        printf '%s\n' "$dir/greenlight-boot"
        return 0
    fi
    return 1
}

if [ "$DIR_MODE" -eq 1 ]; then
    BOOT_BIN=$(resolve_boot_bin "$BOOT_DIR") || {
        echo "BOOT_SETTLE_FAIL: greenlight-boot binary not found" >&2
        exit 15
    }
    if [ ! -f "$BOOT_DIR/cmu-boot.toml" ] || [ -L "$BOOT_DIR/cmu-boot.toml" ]; then
        echo "BOOT_SETTLE_SKIPPED: no cmu-boot.toml in $BOOT_DIR"
        exit 10
    fi
    "$BOOT_BIN" settle --boot-dir "$BOOT_DIR"
    rc=$?
    if [ "$rc" -eq 0 ]; then
        # Refresh <8 KiB GLV1 FAT32 vault cache for next-boot Stage-1 RAM handoff (#41 / #45).
        # Strictly non-fatal: older greenlight-boot binaries or missing GL_DATA never fail settle.
        VAULT_DATA_DIR="${GL_VAULT_DATA_DIR:-/mnt/data/greenlight-data}"
        if [ -d "$VAULT_DATA_DIR" ] && [ ! -L "$VAULT_DATA_DIR" ]; then
            "$BOOT_BIN" vault-pack --data-dir "$VAULT_DATA_DIR" --out "$BOOT_DIR/greenlight-vault.bin" >/dev/null 2>&1 || true
        fi
        mkdir -p "$(dirname "$SETTLED_STAMP")" 2>/dev/null || true
        printf 'status=settled\nboot_dir=%s\n' "$BOOT_DIR" > "$SETTLED_STAMP"
        echo "BOOT_SETTLE_OK: dir=$BOOT_DIR"
    else
        echo "BOOT_SETTLE_FAIL: rc=$rc dir=$BOOT_DIR" >&2
    fi
    exit "$rc"
fi

# 3. Real CMU mode: discover CMUBOOT if not passed, mount briefly RW, settle, sync, remount RO & unmount
if [ -z "$BOOT_DEV" ]; then
    discover_storage_partitions "${GL_DEV_DIR:-/dev}"
    BOOT_DEV="$GL_BOOT_DEV"
fi

if [ -z "$BOOT_DEV" ] || [ ! -b "$BOOT_DEV" ]; then
    echo "BOOT_SETTLE_SKIPPED: no CMUBOOT block device found"
    exit 1
fi

MOUNTED_BY_US=0
cleanup_cmuboot() {
    if [ "$MOUNTED_BY_US" -eq 1 ]; then
        sync
        mount -o remount,ro "$MNT_DIR" 2>/dev/null || true
        umount "$MNT_DIR" 2>/dev/null || true
        MOUNTED_BY_US=0
    fi
}
trap cleanup_cmuboot EXIT TERM INT HUP

mkdir -p "$MNT_DIR" 2>/dev/null || true
if ! mount -t vfat -o rw,noatime,sync,nosuid,nodev,noexec "$BOOT_DEV" "$MNT_DIR" 2>/dev/null; then
    echo "BOOT_SETTLE_FAIL: unable to mount $BOOT_DEV RW at $MNT_DIR" >&2
    exit 15
fi
MOUNTED_BY_US=1

if [ ! -f "$MNT_DIR/cmu-boot.toml" ] || [ -L "$MNT_DIR/cmu-boot.toml" ]; then
    echo "BOOT_SETTLE_SKIPPED: $BOOT_DEV has no regular cmu-boot.toml"
    exit 10
fi

BOOT_BIN=$(resolve_boot_bin "$MNT_DIR") || {
    echo "BOOT_SETTLE_FAIL: greenlight-boot binary not found" >&2
    exit 15
}

"$BOOT_BIN" settle --boot-dir "$MNT_DIR"
rc=$?
if [ "$rc" -eq 0 ]; then
    # Refresh <8 KiB GLV1 FAT32 vault cache for next-boot Stage-1 RAM handoff (#41 / #45).
    # Stock 3.0.35 has no ext4 driver, so CMUBOOT/greenlight-vault.bin is the primary transport.
    VAULT_DATA_DIR="${GL_VAULT_DATA_DIR:-/mnt/data/greenlight-data}"
    if [ -d "$VAULT_DATA_DIR" ] && [ ! -L "$VAULT_DATA_DIR" ]; then
        "$BOOT_BIN" vault-pack --data-dir "$VAULT_DATA_DIR" --out "$MNT_DIR/greenlight-vault.bin" >/dev/null 2>&1 || true
    fi
fi
cleanup_cmuboot

if [ "$rc" -eq 0 ]; then
    mkdir -p "$(dirname "$SETTLED_STAMP")" 2>/dev/null || true
    printf 'status=settled\nboot_dev=%s\n' "$BOOT_DEV" > "$SETTLED_STAMP"
    boot_stage "boot_settled"
    echo "BOOT_SETTLE_OK: dev=$BOOT_DEV"
else
    echo "BOOT_SETTLE_FAIL: rc=$rc dev=$BOOT_DEV" >&2
fi
exit "$rc"
