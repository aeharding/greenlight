#!/bin/sh
# Greenlight OS — Pre-59.00.502 Plug-and-Play FAT32 USB Bootstrapper Builder (#32 Track A)
#
# Packages a clean, self-contained FAT32 USB folder (`tweaks.sh` + `greenlight-bootstrap/` +
# `README.txt` + `SHA256SUMS`) for stock Mazda Connect Gen-1 CMUs running pre-59.00.502 firmware
# (where Mazda's stock USB autorun invokes `/tmp/mnt/sd*/tweaks.sh` automatically with zero
# serial cable and zero laptop tools).
#
# Also supports clean plug-and-play UNINSTALL by dropping a 0-byte `UNINSTALL_GREENLIGHT_BOOTSTRAP`
# file on the USB root!
#
# Usage:
#   ./scripts/bootstrap/build-usb-bootstrapper.sh --out-dir /Volumes/USB_BOOT [--uninstall-mode]

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
BOOTSTRAP_CLI="${SCRIPT_DIR}/greenlight-bootstrap.sh"
BOOTSTRAP_HOOK="${SCRIPT_DIR}/greenlight-bootstrap-hook.sh"

OUT_DIR=""
UNINSTALL_MODE=0

usage() {
    cat << 'EOF'
Usage: build-usb-bootstrapper.sh --out-dir <DIR> [--uninstall-mode]

Builds a ready-to-copy FAT32 USB folder for pre-59.00.502 stock Mazda Connect CMUs:
  <DIR>/tweaks.sh
  <DIR>/greenlight-bootstrap/greenlight-bootstrap.sh
  <DIR>/greenlight-bootstrap/greenlight-bootstrap-hook.sh
  <DIR>/greenlight-bootstrap/SHA256SUMS
  <DIR>/README.txt

Options:
  --out-dir <DIR>    Destination directory (or mounted FAT32 USB volume); refuses symlinks
                     and host system directories (/etc, /System, /jci, etc.)
  --uninstall-mode   Also create 0-byte UNINSTALL_GREENLIGHT_BOOTSTRAP marker so inserting
                     the USB drive cleanly uninstalls greenlight-bootstrap (leaving Open Connect
                     and Stock Mazda 100% intact)
  -h, --help         Show this help text
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --out-dir)
            [ $# -ge 2 ] || { echo "ERROR: --out-dir requires a path" >&2; exit 2; }
            OUT_DIR="$2"
            shift 2
            ;;
        --uninstall-mode)
            UNINSTALL_MODE=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: Unknown option '$1'" >&2
            exit 2
            ;;
    esac
done

if [ -z "$OUT_DIR" ]; then
    echo "ERROR: --out-dir is required" >&2
    usage >&2
    exit 2
fi

if [ ! -f "$BOOTSTRAP_CLI" ] || [ -L "$BOOTSTRAP_CLI" ] \
    || [ ! -f "$BOOTSTRAP_HOOK" ] || [ -L "$BOOTSTRAP_HOOK" ]; then
    echo "ERROR: Missing bootstrap source scripts in $SCRIPT_DIR" >&2
    exit 1
fi

# Zero-Brick host path guard (P1-3):
# - Strips trailing '/' so POSIX doesn't resolve a leaf symlink via trailing slash.
# - Walks ALL path components up to '/' checking `[ -L ]` (allowing macOS's OS-root `/tmp` and
#   `/var` symlinks while rejecting any user/leaf/intermediate symlink).
# - Canonicalizes deepest existing ancestor with `cd --` and forbids all host/CMU system dirs.
check_safe_target_dir() {
    cand="$1"
    flag="$2"
    while [ "$cand" != "/" ] && [ "${cand%/}" != "$cand" ]; do
        cand="${cand%/}"
    done
    if [ -L "$cand" ]; then
        echo "ERROR: Refusing symlink $flag: $cand" >&2
        exit 1
    fi
    walk="$cand"
    while [ -n "$walk" ] && [ "$walk" != "/" ] && [ "$walk" != "." ]; do
        if [ "$walk" != "/tmp" ] && [ "$walk" != "/var" ] && [ -L "$walk" ]; then
            echo "ERROR: Refusing symlink path component ($walk) for $flag: $cand" >&2
            exit 1
        fi
        parent="$(dirname "$walk")"
        [ "$parent" = "$walk" ] && break
        walk="$parent"
    done
    probe="$cand"
    while [ ! -e "$probe" ]; do
        parent="$(dirname "$probe")"
        [ "$parent" = "$probe" ] && break
        probe="$parent"
    done
    canon="$(cd -- "$probe" 2>/dev/null && pwd -P || echo "$probe")"
    for check in "$cand" "$canon"; do
        case "$check" in
            /|/bin|/bin/*|/sbin|/sbin/*|/usr|/usr/*|/etc|/etc/*|/private/etc|/private/etc/*|/System|/System/*|/jci|/jci/*|/dev|/dev/*|/proc|/proc/*|/sys|/sys/*)
                echo "ERROR: Refusing protected system directory $flag: $cand (resolved: $canon)" >&2
                exit 1
                ;;
        esac
    done
}
while [ "$OUT_DIR" != "/" ] && [ "${OUT_DIR%/}" != "$OUT_DIR" ]; do
    OUT_DIR="${OUT_DIR%/}"
done
check_safe_target_dir "$OUT_DIR" "--out-dir"

# Refuse any pre-existing symlink at destination subdir or output files (P1-3)
refuse_symlink_target() {
    if [ -L "$1" ]; then
        echo "ERROR: Refusing to follow pre-existing symlink at output path: $1" >&2
        exit 1
    fi
}
refuse_symlink_target "$OUT_DIR/greenlight-bootstrap"
refuse_symlink_target "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap.sh"
refuse_symlink_target "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap-hook.sh"
refuse_symlink_target "$OUT_DIR/greenlight-bootstrap/SHA256SUMS"
refuse_symlink_target "$OUT_DIR/tweaks.sh"
refuse_symlink_target "$OUT_DIR/README.txt"
refuse_symlink_target "$OUT_DIR/UNINSTALL_GREENLIGHT_BOOTSTRAP"

mkdir -p "$OUT_DIR/greenlight-bootstrap"

sha256_file() {
    f="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$f" | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$f" | awk '{print $1}'
    elif command -v python3 >/dev/null 2>&1; then
        python3 - "$f" << 'PYEOF'
import hashlib, sys
print(hashlib.sha256(open(sys.argv[1], "rb").read()).hexdigest())
PYEOF
    else
        echo "ERROR: No SHA-256 tool found (need sha256sum, shasum, or python3)" >&2
        exit 1
    fi
}

cp -f "$BOOTSTRAP_CLI" "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap.sh"
cp -f "$BOOTSTRAP_HOOK" "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap-hook.sh"
chmod 755 "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap.sh" \
          "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap-hook.sh"

HASH_CLI=$(sha256_file "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap.sh")
HASH_HOOK=$(sha256_file "$OUT_DIR/greenlight-bootstrap/greenlight-bootstrap-hook.sh")
cat > "$OUT_DIR/greenlight-bootstrap/SHA256SUMS" << EOF
${HASH_CLI}  greenlight-bootstrap.sh
${HASH_HOOK}  greenlight-bootstrap-hook.sh
EOF

cat > "$OUT_DIR/tweaks.sh" << 'TWEAKS_EOF'
#!/bin/sh
# Greenlight OS — Pre-59.00.502 Plug-and-Play USB Bootstrapper (Issue #32 Track A)
#
# Automatically invoked by stock Mazda Connect Gen-1 firmware < 59.00.502 when placed on
# the root of a FAT32 USB flash drive. Supports `--root <DIR>` for host offline testing.
#
# Safety guarantees:
# - Refuses to execute on non-CMU systems (requires `/jci/scripts/stage_1.sh` and `/jci/version.ini`).
# - Verifies payload SHA-256 checksums when sha256sum is present before running installer.
# - 100% side-by-side compatible with Open Connect (defers cleanly if Open Connect already
#   dispatches `greenlight-boot`; never clobbers Open Connect or Mazda AIO).
# - Zero writes to bootloader, NOR, NAND, eMMC partitions, or OCOTP eFuses.

set -eu

USB_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="/"
USE_ROOT=0
NO_REMOUNT=0

while [ $# -gt 0 ]; do
    case "$1" in
        --root)
            [ $# -ge 2 ] || { echo "ERROR: --root requires a path" >&2; exit 2; }
            ROOT_DIR="$2"
            USE_ROOT=1
            shift 2
            ;;
        --no-remount)
            NO_REMOUNT=1
            shift
            ;;
        *)
            shift
            ;;
    esac
done

ROOT_PREFIX="${ROOT_DIR%/}"
LOG_FILE="${USB_DIR}/greenlight-bootstrap-install.log"
BOOTSTRAP_DIR="${USB_DIR}/greenlight-bootstrap"
BOOTSTRAP_CLI="${BOOTSTRAP_DIR}/greenlight-bootstrap.sh"
BOOTSTRAP_HOOK="${BOOTSTRAP_DIR}/greenlight-bootstrap-hook.sh"

log_msg() {
    printf '%s\n' "$1"
    if [ ! -L "$LOG_FILE" ]; then
        printf '%s\n' "$1" >> "$LOG_FILE" 2>/dev/null || true
    fi
}

notify_cmu() {
    msg="$1"
    if [ "$ROOT_DIR" = "/" ] && command -v dbus-send >/dev/null 2>&1; then
        dbus-send --system --type=method_call \
            --dest=com.jci.aapa /com/jci/aapa \
            com.jci.aapa.Notify string:"$msg" >/dev/null 2>&1 || true
    fi
}

log_msg "=== Greenlight OS Pre-59.00.502 USB Bootstrapper ==="

# 1. Refuse execution outside a verified Mazda Connect CMU rootfs
if [ ! -f "${ROOT_PREFIX}/jci/scripts/stage_1.sh" ] || [ -L "${ROOT_PREFIX}/jci/scripts/stage_1.sh" ]; then
    log_msg "ABORT: Not a Mazda Connect CMU rootfs (missing ${ROOT_PREFIX}/jci/scripts/stage_1.sh)"
    exit 1
fi
if [ ! -f "${ROOT_PREFIX}/jci/version.ini" ] || [ -L "${ROOT_PREFIX}/jci/version.ini" ]; then
    log_msg "ABORT: Missing ${ROOT_PREFIX}/jci/version.ini (refusing to run on unknown host)"
    exit 1
fi

FW_VER=$(grep -i '^JCI_SWI_VERSION' "${ROOT_PREFIX}/jci/version.ini" 2>/dev/null | head -n 1 | cut -d= -f2 | tr -d ' \r\n"' || true)
[ -n "$FW_VER" ] || FW_VER="unknown"
log_msg "DETECTED_FIRMWARE: $FW_VER"

if [ ! -f "$BOOTSTRAP_CLI" ] || [ ! -f "$BOOTSTRAP_HOOK" ]; then
    log_msg "ABORT: Missing greenlight-bootstrap scripts in $BOOTSTRAP_DIR"
    exit 1
fi

# 2. Verify payload SHA-256 checksums if sha256sum is available
if [ -f "${BOOTSTRAP_DIR}/SHA256SUMS" ] && command -v sha256sum >/dev/null 2>&1; then
    if ! ( cd "$BOOTSTRAP_DIR" && sha256sum -c SHA256SUMS >/dev/null 2>&1 ); then
        log_msg "ABORT: SHA256SUMS verification failed in $BOOTSTRAP_DIR"
        exit 1
    fi
    log_msg "SHA256_VERIFY: PASS"
fi

# 3. Copy scripts into a 0700 tmpdir (FAT32 USB is often mounted noexec on stock Mazda Connect!)
RUN_TMP="${TMPDIR:-/tmp}/greenlight-usb-bootstrap.$$"
cleanup_usb() {
    rm -rf "$RUN_TMP" 2>/dev/null || true
}
trap cleanup_usb EXIT TERM INT HUP
umask 077
mkdir -p "$RUN_TMP"
cp -f "$BOOTSTRAP_CLI" "$RUN_TMP/greenlight-bootstrap.sh"
cp -f "$BOOTSTRAP_HOOK" "$RUN_TMP/greenlight-bootstrap-hook.sh"
chmod 700 "$RUN_TMP/greenlight-bootstrap.sh" "$RUN_TMP/greenlight-bootstrap-hook.sh"

# 4. Run install or uninstall cleanly (zero word-splitting on paths with spaces)
ACTION="install"
if [ -f "${USB_DIR}/UNINSTALL_GREENLIGHT_BOOTSTRAP" ] && [ ! -L "${USB_DIR}/UNINSTALL_GREENLIGHT_BOOTSTRAP" ]; then
    ACTION="uninstall"
fi
log_msg "ACTION: $ACTION"

run_bootstrap() {
    subcmd="$1"
    set -- "$RUN_TMP/greenlight-bootstrap.sh" "$subcmd"
    [ "$USE_ROOT" -eq 1 ] && set -- "$@" --root "$ROOT_DIR"
    [ "$NO_REMOUNT" -eq 1 ] && set -- "$@" --no-remount
    sh "$@" 2>&1
}

if OUT=$(run_bootstrap "$ACTION"); then
    log_msg "$OUT"
    if [ "$ACTION" = "install" ]; then
        if VERIFY_OUT=$(run_bootstrap verify); then
            log_msg "$VERIFY_OUT"
            notify_cmu "Greenlight bootstrap installed. Remove USB, insert Greenlight SD card, and restart."
        else
            VRC=$?
            log_msg "$VERIFY_OUT"
            log_msg "USB_BOOTSTRAP_DONE: action=install status=verify_failed rc=$VRC"
            sync
            exit "$VRC"
        fi
    else
        notify_cmu "Greenlight bootstrap uninstalled. Stock Mazda Connect restored."
    fi
    sync
    log_msg "USB_BOOTSTRAP_DONE: action=$ACTION status=ok"
    exit 0
else
    RC=$?
    log_msg "$OUT"
    log_msg "USB_BOOTSTRAP_DONE: action=$ACTION status=error rc=$RC"
    sync
    exit "$RC"
fi
TWEAKS_EOF

chmod 755 "$OUT_DIR/tweaks.sh"
sh -n "$OUT_DIR/tweaks.sh"

if [ "$UNINSTALL_MODE" -eq 1 ]; then
    : > "$OUT_DIR/UNINSTALL_GREENLIGHT_BOOTSTRAP"
fi

cat > "$OUT_DIR/README.txt" << 'README_EOF'
Greenlight OS — Pre-59.00.502 Plug-and-Play USB Bootstrapper
============================================================

For Mazda Connect Gen-1 firmware BEFORE 59.00.502 (v55, v56, v58, 59.00.449 and earlier):
1. Format a standard USB flash drive as FAT32 and copy ALL files in this folder to its root.
2. Turn the car ignition to ACC ON and wait for Mazda Connect to finish booting.
3. Plug this USB drive into a center-console USB port (remove any other USB drives first).
4. Wait ~15 seconds for installation to finish (log written to greenlight-bootstrap-install.log).
5. Unplug the USB drive, turn ignition OFF, insert your Greenlight SD card into the SD slot,
   and turn ignition ACC ON to boot Greenlight OS!

Pull-SD-to-Stock Guarantee:
- Ejecting your Greenlight SD card always boots 100% stock Mazda Connect.

One-Step Plug-and-Play Uninstall:
- Create an empty file named UNINSTALL_GREENLIGHT_BOOTSTRAP on the root of this USB drive
  (or build with `--uninstall-mode`) and plug it in. Only Greenlight's isolated hook is
  removed; Open Connect and Stock Mazda Connect remain 100% intact.

Firmware v70 / v74 Note:
- Stock Mazda firmware >= 59.00.502 disabled factory USB tweaks.sh autorun. See
  docs/in-car-install.md Section 0 for existing Open Connect / SSH co-resident install or
  one-time serial install options.
README_EOF

echo "USB_BOOTSTRAPPER_BUILT: out_dir=$OUT_DIR uninstall_mode=$UNINSTALL_MODE"
echo "  tweaks.sh"
echo "  greenlight-bootstrap/greenlight-bootstrap.sh (sha256=$HASH_CLI)"
echo "  greenlight-bootstrap/greenlight-bootstrap-hook.sh (sha256=$HASH_HOOK)"
echo "  greenlight-bootstrap/SHA256SUMS"
echo "  README.txt"
