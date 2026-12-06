#!/bin/sh
# Greenlight OS — One-Time Reversible Carrier Hook Installer for Stock Mazda Connect v70/v74
#
# Installs the minimal Greenlight carrier hook into /jci/scripts/stage_1.sh (immediately after the
# shebang so any trailing `exit 0` never shadows it) while atomically preserving a byte-identical
# factory backup at /jci/scripts/stage_1.sh.greenlight-orig.
#
# Usage (on stock CMU via Open Connect or one-time serial console):
#   sh ./install-carrier-hook.sh
#
# Host dry-run / unit test mode:
#   sh ./install-carrier-hook.sh --root /tmp/mock-cmu-root

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
HOOK_SRC="$SCRIPT_DIR/greenlight-carrier-hook.sh"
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
MARKER_BEGIN="# BEGIN GREENLIGHT CARRIER HOOK"

if [ ! -f "$HOOK_SRC" ] || [ -L "$HOOK_SRC" ]; then
    echo "ERROR: Missing hook script source: $HOOK_SRC" >&2
    exit 1
fi

if [ ! -f "$STAGE1" ] || [ -L "$STAGE1" ]; then
    echo "ERROR: Target $STAGE1 does not exist or is a symlink (aborting cleanly)" >&2
    exit 1
fi

if grep -Fq "$MARKER_BEGIN" "$STAGE1" 2>/dev/null; then
    echo "ALREADY_INSTALLED: $STAGE1 already contains Greenlight carrier hook (no changes made)"
    exit 0
fi

if [ -L "$BACKUP" ] || [ -L "$HOOK_DST" ]; then
    echo "ERROR: Refusing symlink at $BACKUP or $HOOK_DST" >&2
    exit 1
fi

REMOUNTED_RW=0
TMP_BACKUP=""
TMP_HOOK=""
TMP_STAGE1=""
cleanup() {
    [ -n "$TMP_BACKUP" ] && rm -f "$TMP_BACKUP" 2>/dev/null || true
    [ -n "$TMP_HOOK" ] && rm -f "$TMP_HOOK" 2>/dev/null || true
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

# Atomically preserve exact factory original ONLY if backup does not already exist
if [ ! -e "$BACKUP" ]; then
    TMP_BACKUP="${BACKUP}.tmp.$$"
    cp -p "$STAGE1" "$TMP_BACKUP"
    sync
    mv -f "$TMP_BACKUP" "$BACKUP"
    TMP_BACKUP=""
fi

# Install carrier hook script cleanly
TMP_HOOK="${HOOK_DST}.tmp.$$"
cp -f "$HOOK_SRC" "$TMP_HOOK"
chmod 755 "$TMP_HOOK"
sh -n "$TMP_HOOK"
mv -f "$TMP_HOOK" "$HOOK_DST"
TMP_HOOK=""

# Insert hook block immediately after the shebang line (line 1) so any trailing `exit 0` in stock
# firmware never shadows it, and guard with `if ...; then ... || true; fi` so stage_1.sh never exits 1.
TMP_STAGE1="${STAGE1}.tmp.$$"
awk '
    function emit_hook() {
        print "# BEGIN GREENLIGHT CARRIER HOOK"
        print "if [ -x /jci/scripts/greenlight-carrier-hook.sh ]; then /jci/scripts/greenlight-carrier-hook.sh || true; fi"
        print "# END GREENLIGHT CARRIER HOOK"
    }
    NR == 1 && /^#!/ {
        print
        emit_hook()
        inserted = 1
        next
    }
    NR == 1 {
        emit_hook()
        print
        inserted = 1
        next
    }
    { print }
    END {
        if (!inserted) {
            print "#!/bin/sh"
            emit_hook()
        }
    }
' "$STAGE1" > "$TMP_STAGE1"
chmod 755 "$TMP_STAGE1"
sh -n "$TMP_STAGE1"
mv -f "$TMP_STAGE1" "$STAGE1"
TMP_STAGE1=""

sync
cleanup
echo "CARRIER_HOOK_INSTALLED: stage1=$STAGE1 backup=$BACKUP hook=$HOOK_DST"
