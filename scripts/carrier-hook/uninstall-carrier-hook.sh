#!/bin/sh
# Greenlight OS — Clean Reversible Carrier Hook Uninstaller for Stock Mazda Connect v70/v74
#
# Restores /jci/scripts/stage_1.sh byte-for-byte from /jci/scripts/stage_1.sh.greenlight-orig,
# removes /jci/scripts/greenlight-carrier-hook.sh, syncs, and remounts / read-only.
#
# Usage:
#   sh ./uninstall-carrier-hook.sh
#   sh ./uninstall-carrier-hook.sh --root /tmp/mock-cmu-root

set -eu

ROOT_DIR="/"
DO_REMOUNT=1

while [ $# -gt 0 ]; do
    case "$1" in
        --root)
            [ $# -ge 2 ] || { echo "Error: --root requires a path" >&2; exit 2; }
            ROOT_DIR="$2"
            DO_REMOUNT=0
            shift 2
            ;;
        --no-remount)
            DO_REMOUNT=0
            shift
            ;;
        -h|--help)
            echo "Usage: $(basename "$0") [--root <DIR>] [--no-remount]"
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

ROOT_PREFIX="${ROOT_DIR%/}"
STAGE1="${ROOT_PREFIX}/jci/scripts/stage_1.sh"
BACKUP="${ROOT_PREFIX}/jci/scripts/stage_1.sh.greenlight-orig"
HOOK_DST="${ROOT_PREFIX}/jci/scripts/greenlight-carrier-hook.sh"

REMOUNTED_RW=0
TMP_STAGE1=""
cleanup() {
    [ -n "$TMP_STAGE1" ] && rm -f "$TMP_STAGE1" 2>/dev/null || true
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
    mv -f "$BACKUP" "$STAGE1"
    echo "RESTORED_STAGE1_FROM_BACKUP: $STAGE1"
else
    echo "WARN: No backup found at $BACKUP; stripping hook block if present"
    if [ -f "$STAGE1" ] && [ ! -L "$STAGE1" ]; then
        TMP_STAGE1="${STAGE1}.tmp.$$"
        awk '
            /^# BEGIN GREENLIGHT CARRIER HOOK$/ { skip = 1; next }
            /^# END GREENLIGHT CARRIER HOOK$/   { skip = 0; next }
            !skip { print }
        ' "$STAGE1" > "$TMP_STAGE1"
        chmod 755 "$TMP_STAGE1"
        sh -n "$TMP_STAGE1"
        mv -f "$TMP_STAGE1" "$STAGE1"
        TMP_STAGE1=""
    fi
fi

rm -f "$HOOK_DST"
sync
cleanup
echo "CARRIER_HOOK_UNINSTALLED: CMU restored to factory stock"
