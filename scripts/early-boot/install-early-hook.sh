#!/bin/sh
# Greenlight OS — Experimental Reversible Early-Boot Hook Installer (Issue #32 Track B)
#
# Guarantees 100% side-by-side co-residency with Open Connect:
# - Hard-blocks EVERY Open Connect pinned file (especially /usr/bin/autostart, sm.conf,
#   sm_WCP.conf, start_wifi.sh, jci-fw.sh, runlogin, sshd_config, open-connect-boot-select).
# - Inserts an isolated marked hook block BEFORE any /usr/bin/autostart or trailing `exit`
#   inside the target pre-autostart sysinit script (default: /etc/init.d/rcS).
# - Atomically preserves a byte-identical original backup (<target>.greenlight-early-orig).
#
# Usage:
#   sh ./install-early-hook.sh [--target /etc/init.d/rcS] [--root <DIR>] [--no-remount]

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
HOOK_SRC="$SCRIPT_DIR/greenlight-early-hook.sh"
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

# Normalize TARGET_REL to start with single '/', strip trailing '/', and reject traversal/wildcards
case "$TARGET_REL" in
    /*) ;;
    *) TARGET_REL="/$TARGET_REL" ;;
esac
TARGET_REL="${TARGET_REL%/}"
case "$TARGET_REL" in
    ""|*..*|*[!A-Za-z0-9._/-]*|*//*)
        echo "ERROR: Invalid --target path: $TARGET_REL" >&2
        exit 2
        ;;
esac

# Mandatory Open Connect Side-by-Side Co-Residency Blocklist (fail-closed!)
# NEVER modify /usr/bin/autostart or any file SHA-256-pinned by Open Connect.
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
        echo "ERROR: Refusing to modify Open Connect protected/pinned file: $TARGET_REL" >&2
        exit 3
        ;;
esac

ROOT_PREFIX="${ROOT_DIR%/}"
TARGET_PATH="${ROOT_PREFIX}${TARGET_REL}"
BACKUP="${TARGET_PATH}.greenlight-early-orig"
HOOK_DST="${ROOT_PREFIX}/jci/scripts/greenlight-early-hook.sh"
MARKER_BEGIN="# BEGIN GREENLIGHT EARLY BOOT HOOK"

if [ ! -f "$HOOK_SRC" ] || [ -L "$HOOK_SRC" ]; then
    echo "ERROR: Missing hook script source: $HOOK_SRC" >&2
    exit 1
fi

if [ ! -f "$TARGET_PATH" ] || [ -L "$TARGET_PATH" ]; then
    echo "ERROR: Target $TARGET_PATH does not exist or is a symlink (aborting cleanly)" >&2
    exit 1
fi

if [ -L "$BACKUP" ] || [ -L "$HOOK_DST" ]; then
    echo "ERROR: Refusing symlink at $BACKUP or $HOOK_DST" >&2
    exit 1
fi

# Read-only detection of Open Connect co-residency (for transparent logging; zero touches!)
OC_PRESENT=0
if [ -x "${ROOT_PREFIX}/usr/bin/open-connect-boot-select" ] || [ -d "${ROOT_PREFIX}/tmp/mnt/data_persist/open-connect" ]; then
    OC_PRESENT=1
fi

if grep -Fq "$MARKER_BEGIN" "$TARGET_PATH" 2>/dev/null; then
    echo "ALREADY_INSTALLED: $TARGET_PATH already contains Greenlight early-boot hook (open_connect=$OC_PRESENT)"
    exit 0
fi

REMOUNTED_RW=0
TMP_BACKUP=""
TMP_HOOK=""
TMP_TARGET=""
cleanup() {
    [ -n "$TMP_BACKUP" ] && rm -f "$TMP_BACKUP" 2>/dev/null || true
    [ -n "$TMP_HOOK" ] && rm -f "$TMP_HOOK" 2>/dev/null || true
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

mkdir -p "$(dirname "$HOOK_DST")"

# Atomically preserve exact original target ONLY if backup does not already exist
if [ ! -e "$BACKUP" ]; then
    TMP_BACKUP="${BACKUP}.tmp.$$"
    cp -p "$TARGET_PATH" "$TMP_BACKUP"
    sync
    mv -f "$TMP_BACKUP" "$BACKUP"
    TMP_BACKUP=""
fi

# Install early hook script atomically
TMP_HOOK="${HOOK_DST}.tmp.$$"
cp -f "$HOOK_SRC" "$TMP_HOOK"
chmod 755 "$TMP_HOOK"
sh -n "$TMP_HOOK"
mv -f "$TMP_HOOK" "$HOOK_DST"
TMP_HOOK=""

# Insert isolated hook block immediately BEFORE any /usr/bin/autostart invocation (or before
# trailing `exit`, or right after shebang if neither appears) so it fires pre-autostart!
TMP_TARGET="${TARGET_PATH}.tmp.$$"
awk '
    function emit_hook() {
        print "# BEGIN GREENLIGHT EARLY BOOT HOOK"
        print "if [ -x /jci/scripts/greenlight-early-hook.sh ]; then /jci/scripts/greenlight-early-hook.sh || true; fi"
        print "# END GREENLIGHT EARLY BOOT HOOK"
    }
    !inserted && !/^[[:space:]]*#/ && (/\/usr\/bin\/autostart/ || /^[[:space:]]*exec[[:space:]]+.*autostart/ || /^[[:space:]]*exit([[:space:]]|$)/) {
        emit_hook()
        inserted = 1
        print
        next
    }
    { print }
    END {
        if (!inserted) {
            emit_hook()
        }
    }
' "$TARGET_PATH" > "$TMP_TARGET"
chmod 755 "$TMP_TARGET"
sh -n "$TMP_TARGET"
mv -f "$TMP_TARGET" "$TARGET_PATH"
TMP_TARGET=""

sync
cleanup
echo "EARLY_HOOK_INSTALLED: target=$TARGET_PATH backup=$BACKUP hook=$HOOK_DST open_connect_co_resident=$OC_PRESENT"
