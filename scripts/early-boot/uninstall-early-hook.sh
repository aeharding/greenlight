#!/bin/sh
# Greenlight OS — Clean Reversible Early-Boot Hook Uninstaller (Issue #32 Track B)
#
# Removes ONLY Greenlight's isolated early-boot hook & script, restoring <target> byte-for-byte
# from <target>.greenlight-early-orig (or stripping only the marked block with 0755 preserved).
# Leaves Open Connect AND Stock Mazda Connect 100% intact.
#
# Usage:
#   sh ./uninstall-early-hook.sh [--target /etc/init.d/rcS] [--root <DIR>] [--no-remount]

set -eu

ROOT_DIR="/"
TARGET_REL="/etc/init.d/rcS"
DO_REMOUNT=1

while [ $# -gt 0 ]; do
    case "$1" in
        --root)
            [ $# -ge 2 ] || { echo "Error: --root requires a path" >&2; exit 2; }
            ROOT_DIR="$2"
            DO_REMOUNT=0
            shift 2
            ;;
        --target)
            [ $# -ge 2 ] || { echo "Error: --target requires a relative init script path" >&2; exit 2; }
            TARGET_REL="$2"
            shift 2
            ;;
        --no-remount)
            DO_REMOUNT=0
            shift
            ;;
        -h|--help)
            echo "Usage: $(basename "$0") [--target /etc/init.d/rcS] [--root <DIR>] [--no-remount]"
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

case "$TARGET_REL" in
    /*) ;;
    *) TARGET_REL="/$TARGET_REL" ;;
esac
TARGET_REL="${TARGET_REL%/}"
case "$TARGET_REL" in
    ""|*..*|*/./*|*/.|*[!A-Za-z0-9._/-]*|*//*)
        echo "ERROR: Invalid --target path: $TARGET_REL" >&2
        exit 2
        ;;
esac

# Enforce the same Open Connect blocklist on uninstall (never touch pinned files!)
case "$TARGET_REL" in
    /usr/bin/autostart*|\
    /usr/bin/open-connect*|\
    /usr/bin/runlogin|\
    /etc/ssh/*|\
    /jci/version.ini|\
    /jci/sm/*|\
    /jci/gui/*|\
    /jci/nms/*|\
    /jci/bds/*|\
    /jci/carplay/*|\
    /jci/vui/*|\
    /jci/scripts/get_board_type.sh|\
    /jci/scripts/start_wifi.sh|\
    /jci/scripts/start_network.sh|\
    /jci/scripts/jci-fw.sh)
        echo "ERROR: Refusing to touch Open Connect protected/pinned file: $TARGET_REL" >&2
        exit 3
        ;;
esac

ROOT_PREFIX="${ROOT_DIR%/}"
TARGET_PATH="${ROOT_PREFIX}${TARGET_REL}"
BACKUP="${TARGET_PATH}.greenlight-early-orig"
HOOK_DST="${ROOT_PREFIX}/jci/scripts/greenlight-early-hook.sh"

if [ -L "$TARGET_PATH" ] || [ -L "$BACKUP" ] || [ -L "$HOOK_DST" ]; then
    echo "ERROR: Refusing symlink at $TARGET_PATH, $BACKUP, or $HOOK_DST" >&2
    exit 1
fi

REMOUNTED_RW=0
TMP_TARGET=""
cleanup() {
    [ -n "$TMP_TARGET" ] && rm -f "$TMP_TARGET" 2>/dev/null || true
    if [ "$REMOUNTED_RW" -eq 1 ]; then
        sync
        mount -o remount,ro / 2>/dev/null || true
        REMOUNTED_RW=0
    fi
}
trap cleanup EXIT TERM INT HUP

if [ "$DO_REMOUNT" -eq 1 ]; then
    mount -o remount,rw /
    REMOUNTED_RW=1
fi

if [ -f "$BACKUP" ] && [ ! -L "$BACKUP" ]; then
    sh -n "$BACKUP"
    mv -f "$BACKUP" "$TARGET_PATH"
    echo "RESTORED_TARGET_FROM_BACKUP: $TARGET_PATH"
else
    echo "WARN: No backup found at $BACKUP; stripping marked early-boot hook block if present"
    if [ -f "$TARGET_PATH" ] && [ ! -L "$TARGET_PATH" ]; then
        TMP_TARGET="${TARGET_PATH}.tmp.$$"
        awk '
            /^# BEGIN GREENLIGHT EARLY BOOT HOOK$/ { skip = 1; next }
            /^# END GREENLIGHT EARLY BOOT HOOK$/   { skip = 0; next }
            !skip { print }
        ' "$TARGET_PATH" > "$TMP_TARGET"
        chmod 755 "$TMP_TARGET"
        sh -n "$TMP_TARGET"
        mv -f "$TMP_TARGET" "$TARGET_PATH"
        TMP_TARGET=""
    fi
fi

rm -f "$HOOK_DST"
sync
cleanup
echo "EARLY_HOOK_UNINSTALLED: target=$TARGET_PATH (Open Connect & stock files untouched)"
