#!/bin/sh
# Greenlight OS — 6-Layer Fail-Closed Split-TOOB USB Key Installer & Uninstaller (#53)
#
# Runs strictly as BusyBox POSIX sh on Stock Mazda Connect (74.00.324A+ via MIT Kenatia
# jci-autoupdate, pre-59.00.502 via tweaks.sh, or direct SSH/serial/offline mock tests).
#
# Enforces all 6 fail-closed install armor layers before writing a single byte to /dev/ffx00:
#   Layer 1: Read-only mtd0/mtd1/mtd2 SHA-256 bootloader allowlist check (zero SPI-NOR writes)
#   Layer 2: Read-only clean-canvas /dev/ffx00 tail & /dev/mmcblk0boot1 pre-flight check
#   Layer 3: Optional live RAM --ibc-emu try-before-flash mode (zero flash writes)
#   Layer 4: Verified user Stock 0..7,783 backup to USB + Stock 1..7,788 kept untouched
#   Layer 5: Atomic 2-stage commit (final 512 B Sector 0 flip ONLY after SHA-256 readback)
#   Layer 6: Stage-0 Safe Update (revert Sector 0 -> Stock BEFORE overwriting sectors 8,208+)

set -eu

LC_ALL=C
export LC_ALL
umask 077

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd -P)"
USB_DIR="$(dirname "$SCRIPT_DIR")"
ROOT_DIR="${GL_USB_ROOT_DIR:-/}"
USE_ROOT=0
NO_REMOUNT=0
NO_REBOOT=0
ALLOW_REGULAR_FILE=0
ALLOW_UPGRADE=0
TRY_BEFORE_FLASH=0
ACTION="install"

TARGET_DEV=""
BOOT1_DEV=""
MTD0_DEV=""
MTD1_DEV=""
MTD2_DEV=""
OPTION_A2_OVERRIDE=""
GREENLIGHT_BOOT_OVERRIDE=""
ALLOWLIST_OVERRIDE=""

usage() {
    cat << 'EOF'
Usage:
  usb-key-install.sh [OPTIONS]

Options:
  --usb-dir <DIR>            USB key root directory (default: parent of script dir)
  --root <DIR>               CMU rootfs prefix for offline testing (default: /)
  --target <PATH>            Override /dev/ffx00 target (default: /dev/ffx00)
  --boot1 <PATH>             Override /dev/mmcblk0boot1 path (default: auto if present)
  --mtd0 <PATH>              Override /dev/mtd0ro path
  --mtd1 <PATH>              Override /dev/mtd1ro path
  --mtd2 <PATH>              Override /dev/mtd2ro path
  --option-a2-bin <PATH>     Override static option-a2-ffx00 binary path
  --greenlight-boot <PATH>   Override static greenlight-boot binary (Layer 3 --try-before-flash)
  --allowlist <PATH>         Override bootloader-allowlist.env path
  --allow-upgrade            Enable Layer 6 Stage-0 Safe Update from existing Option A2/Split-TOOB
  --try-before-flash         Enable Layer 3 live RAM --ibc-emu check (zero flash writes)
  --uninstall                Restore factory Stock Sector 0 + erased tail from USB backup
  --allow-regular-file       Allow regular-file mock target (offline tests only)
  --no-remount               Skip FAT32 USB ro/rw remounting (offline tests)
  --no-reboot                Do not reboot automatically after commit
  -h, --help                 Show this help text
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --usb-dir)
            [ $# -ge 2 ] || { echo "ERROR: --usb-dir requires a path" >&2; exit 2; }
            USB_DIR="$2"
            shift 2
            ;;
        --root)
            [ $# -ge 2 ] || { echo "ERROR: --root requires a path" >&2; exit 2; }
            ROOT_DIR="$2"
            USE_ROOT=1
            NO_REMOUNT=1
            NO_REBOOT=1
            shift 2
            ;;
        --target)
            [ $# -ge 2 ] || { echo "ERROR: --target requires a path" >&2; exit 2; }
            TARGET_DEV="$2"
            shift 2
            ;;
        --boot1)
            [ $# -ge 2 ] || { echo "ERROR: --boot1 requires a path" >&2; exit 2; }
            BOOT1_DEV="$2"
            shift 2
            ;;
        --mtd0)
            [ $# -ge 2 ] || { echo "ERROR: --mtd0 requires a path" >&2; exit 2; }
            MTD0_DEV="$2"
            shift 2
            ;;
        --mtd1)
            [ $# -ge 2 ] || { echo "ERROR: --mtd1 requires a path" >&2; exit 2; }
            MTD1_DEV="$2"
            shift 2
            ;;
        --mtd2)
            [ $# -ge 2 ] || { echo "ERROR: --mtd2 requires a path" >&2; exit 2; }
            MTD2_DEV="$2"
            shift 2
            ;;
        --option-a2-bin)
            [ $# -ge 2 ] || { echo "ERROR: --option-a2-bin requires a path" >&2; exit 2; }
            OPTION_A2_OVERRIDE="$2"
            shift 2
            ;;
        --greenlight-boot)
            [ $# -ge 2 ] || { echo "ERROR: --greenlight-boot requires a path" >&2; exit 2; }
            GREENLIGHT_BOOT_OVERRIDE="$2"
            shift 2
            ;;
        --allowlist)
            [ $# -ge 2 ] || { echo "ERROR: --allowlist requires a path" >&2; exit 2; }
            ALLOWLIST_OVERRIDE="$2"
            shift 2
            ;;
        --allow-upgrade)
            ALLOW_UPGRADE=1
            shift
            ;;
        --try-before-flash)
            TRY_BEFORE_FLASH=1
            shift
            ;;
        --uninstall)
            ACTION="uninstall"
            shift
            ;;
        --allow-regular-file)
            ALLOW_REGULAR_FILE=1
            shift
            ;;
        --no-remount)
            NO_REMOUNT=1
            shift
            ;;
        --no-reboot)
            NO_REBOOT=1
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

if [ "$ROOT_DIR" != "/" ]; then
    USE_ROOT=1
    NO_REMOUNT=1
    NO_REBOOT=1
fi

if [ "$USE_ROOT" -eq 0 ]; then
    PATH="/sbin:/bin:/usr/sbin:/usr/bin"
    export PATH
fi

ROOT_PREFIX="${ROOT_DIR%/}"
INSTALLER_DIR="${USB_DIR}/greenlight-installer"
BACKUP_DIR="${USB_DIR}/greenlight-backup"
MANIFEST_FILE="${USB_DIR}/greenlight-usb.toml"
SIG_FILE="${USB_DIR}/greenlight-usb.sig"
SUMS_FILE="${INSTALLER_DIR}/SHA256SUMS"
ALLOWLIST_FILE="${ALLOWLIST_OVERRIDE:-${INSTALLER_DIR}/bootloader-allowlist.env}"
LOG_FILE="${USB_DIR}/greenlight-usb-install.log"
LOCK_DIR="${GL_USB_KEY_LOCK_DIR:-/tmp/.greenlight-usb-key.lock}"
LOCK_ACQUIRED=0
RUN_TMP=""
RAM_LOG=""
USB_REMOUNTED=0

log_msg() {
    printf '%s\n' "$1"
    if [ -n "$RAM_LOG" ] && [ ! -L "$RAM_LOG" ]; then
        printf '%s\n' "$1" >> "$RAM_LOG" 2>/dev/null || true
    fi
}

remount_usb_rw() {
    [ "$USE_ROOT" -eq 0 ] && [ "$NO_REMOUNT" -eq 0 ] || return 0
    [ "$USB_REMOUNTED" -eq 0 ] || return 0
    case "$USB_DIR" in
        /tmp/mnt/sd[a-d]1)
            if [ -r /proc/mounts ]; then
                usb_opts=$(awk -v mp="$USB_DIR" '$2 == mp { opts = $4 } END { print opts }' /proc/mounts 2>/dev/null || true)
                case ",$usb_opts," in
                    *,ro,*)
                        mount -o remount,rw "$USB_DIR"
                        USB_REMOUNTED=1
                        ;;
                esac
            fi
            ;;
    esac
}

remount_usb_ro() {
    if [ "$USE_ROOT" -eq 0 ]; then
        sync 2>/dev/null || true
    fi
    if [ "$USB_REMOUNTED" -eq 1 ]; then
        mount -o remount,ro "$USB_DIR" 2>/dev/null || true
        USB_REMOUNTED=0
    fi
}

flush_usb_log() {
    [ -n "$RAM_LOG" ] && [ -s "$RAM_LOG" ] && [ ! -L "$RAM_LOG" ] || return 0
    [ -d "$USB_DIR" ] && [ ! -L "$USB_DIR" ] || return 0
    [ ! -L "$LOG_FILE" ] && [ ! -d "$LOG_FILE" ] || return 0
    remount_usb_rw 2>/dev/null || true
    if [ ! -L "$LOG_FILE" ] && [ ! -d "$LOG_FILE" ]; then
        { cat "$RAM_LOG" >> "$LOG_FILE"; } 2>/dev/null || true
    fi
    remount_usb_ro
}

notify_cmu() {
    msg="$1"
    if [ "$USE_ROOT" -eq 0 ] && command -v dbus-send >/dev/null 2>&1; then
        dbus-send --system --type=method_call \
            --dest=com.jci.aapa /com/jci/aapa \
            com.jci.aapa.Notify string:"$msg" >/dev/null 2>&1 || true
    fi
}

cleanup_install() {
    trap '' EXIT TERM INT HUP
    flush_usb_log
    if [ -n "$RAM_LOG" ]; then
        rm -f "$RAM_LOG" 2>/dev/null || true
        RAM_LOG=""
    fi
    [ -n "$RUN_TMP" ] && rm -rf "$RUN_TMP" 2>/dev/null || true
    RUN_TMP=""
    if [ "$LOCK_ACQUIRED" -eq 1 ]; then
        rmdir "$LOCK_DIR" 2>/dev/null || true
        LOCK_ACQUIRED=0
    fi
}
trap cleanup_install EXIT TERM INT HUP

if ! mkdir "$LOCK_DIR" 2>/dev/null; then
    exit 0
fi
LOCK_ACQUIRED=1

# Honor 0-byte USB root control markers (never follow symlinks)
if [ -f "${USB_DIR}/UNINSTALL_GREENLIGHT" ] && [ ! -L "${USB_DIR}/UNINSTALL_GREENLIGHT" ]; then
    ACTION="uninstall"
fi
if [ -f "${USB_DIR}/TRY_BEFORE_FLASH" ] && [ ! -L "${USB_DIR}/TRY_BEFORE_FLASH" ]; then
    TRY_BEFORE_FLASH=1
fi
if [ -f "${USB_DIR}/ALLOW_UPGRADE" ] && [ ! -L "${USB_DIR}/ALLOW_UPGRADE" ]; then
    ALLOW_UPGRADE=1
fi

STAMP_FILE="${GL_USB_KEY_RUN_STAMP:-}"
if [ -z "$STAMP_FILE" ] && [ "$USE_ROOT" -eq 0 ]; then
    STAMP_FILE="/tmp/.greenlight-usb-key.${ACTION}.done"
fi
if [ -n "$STAMP_FILE" ] && [ -f "$STAMP_FILE" ] && [ ! -L "$STAMP_FILE" ]; then
    exit 0
fi

RAM_LOG="${LOCK_DIR}/install.log"
: > "$RAM_LOG" 2>/dev/null || RAM_LOG=""

log_msg "=== Greenlight OS 6-Layer Fail-Closed USB Key Installer (action=${ACTION}) ==="

# Raise Stock 3.0.35's 128 KiB stack soft limit defensively (option-a2-ffx00 is already 128 KiB safe).
ulimit -s 8192 2>/dev/null || true

# 1. Host & CMU rootfs safety checks
if [ "$USE_ROOT" -eq 0 ]; then
    if [ "$(id -u)" != "0" ]; then
        log_msg "ABORT: Requires root UID 0 on live CMU"
        exit 1
    fi
    case "$USB_DIR" in
        /tmp/mnt/sd[a-d]1) ;;
        *)
            log_msg "ABORT: Refusing live execution outside /tmp/mnt/sd[a-d]1 ($USB_DIR)"
            exit 1
            ;;
    esac
fi

if [ ! -f "${ROOT_PREFIX}/jci/scripts/stage_1.sh" ] || [ -L "${ROOT_PREFIX}/jci/scripts/stage_1.sh" ]; then
    log_msg "ABORT: Not a Mazda Connect CMU rootfs (missing ${ROOT_PREFIX}/jci/scripts/stage_1.sh)"
    exit 1
fi
if [ ! -f "${ROOT_PREFIX}/jci/version.ini" ] || [ -L "${ROOT_PREFIX}/jci/version.ini" ]; then
    log_msg "ABORT: Missing ${ROOT_PREFIX}/jci/version.ini"
    exit 1
fi

compute_sha256() {
    target="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$target" | awk '{print $1}'
    elif command -v openssl >/dev/null 2>&1; then
        openssl dgst -sha256 "$target" | awk '{print $NF}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$target" | awk '{print $1}'
    else
        return 1
    fi
}

is_hex64() {
    [ "${#1}" -eq 64 ] || return 1
    case "$1" in
        *[!0-9a-f]*) return 1 ;;
    esac
    return 0
}

is_safe_relpath() {
    p="$1"
    [ -n "$p" ] || return 1
    case "$p" in
        /*|*..*|*"'"*|*'"'*|*'$'*|*'`'*|*';'*|*'|'*|*'&'*|*'\\'*) return 1 ;;
    esac
    return 0
}

# Resolve target / mtd / boot1 device nodes
if [ -z "$TARGET_DEV" ]; then
    TARGET_DEV="/dev/ffx00"
fi
if [ -z "$BOOT1_DEV" ] && [ -e "/dev/mmcblk0boot1" ] && [ ! -L "/dev/mmcblk0boot1" ]; then
    BOOT1_DEV="/dev/mmcblk0boot1"
fi
resolve_mtd() {
    idx="$1"
    if [ -e "/dev/mtd${idx}ro" ] && [ ! -L "/dev/mtd${idx}ro" ]; then
        printf '/dev/mtd%sro\n' "$idx"
    else
        printf '/dev/mtd%s\n' "$idx"
    fi
}
[ -n "$MTD0_DEV" ] || MTD0_DEV="$(resolve_mtd 0)"
[ -n "$MTD1_DEV" ] || MTD1_DEV="$(resolve_mtd 1)"
[ -n "$MTD2_DEV" ] || MTD2_DEV="$(resolve_mtd 2)"

# 2. TOCTOU-free RAM staging of option-a2-ffx00 & SHA256SUMS verification
RUN_TMP="${TMPDIR:-/tmp}/greenlight-usb-key-stage.$$"
rm -rf "$RUN_TMP" 2>/dev/null || true
mkdir -p "$RUN_TMP"
chmod 700 "$RUN_TMP"

A2_SRC="${OPTION_A2_OVERRIDE:-${INSTALLER_DIR}/option-a2-ffx00}"
if [ ! -f "$A2_SRC" ] || [ -L "$A2_SRC" ]; then
    log_msg "ABORT: Missing or symlinked option-a2-ffx00 binary: $A2_SRC"
    exit 1
fi
cp -f "$A2_SRC" "$RUN_TMP/option-a2-ffx00"
chmod 700 "$RUN_TMP/option-a2-ffx00"
A2_BIN="$RUN_TMP/option-a2-ffx00"

HAS_RAM_SUMS=0
require_sums_entry() {
    rel_key="$1"
    staged_file="$2"
    exp_dig="$(awk -v k="$rel_key" '$2 == k && NF == 2 { print $1; exit }' "$RUN_TMP/SHA256SUMS")"
    if ! is_hex64 "$exp_dig"; then
        log_msg "ABORT: Missing or malformed SHA256SUMS entry for ${rel_key}"
        exit 1
    fi
    got_dig="$(compute_sha256 "$staged_file")" || {
        log_msg "ABORT: No SHA-256 verifier available while checking ${rel_key}"
        exit 1
    }
    if [ "$got_dig" != "$exp_dig" ]; then
        log_msg "ABORT: ${rel_key} SHA-256 mismatch (expected=${exp_dig} got=${got_dig})"
        exit 1
    fi
}

if [ -z "$OPTION_A2_OVERRIDE" ]; then
    # Fail closed: normal USB Key execution MUST have a valid, bounded, non-symlink SHA256SUMS!
    if [ ! -f "$SUMS_FILE" ] || [ -L "$SUMS_FILE" ]; then
        log_msg "ABORT: Missing or symlinked SHA256SUMS: $SUMS_FILE"
        exit 1
    fi
    SUMS_SZ="$(wc -c < "$SUMS_FILE" | tr -d ' \t\r\n')"
    case "$SUMS_SZ" in
        ""|*[!0-9]*) log_msg "ABORT: Unreadable SHA256SUMS size"; exit 1 ;;
    esac
    if [ "$SUMS_SZ" -le 0 ] || [ "$SUMS_SZ" -gt 65536 ]; then
        log_msg "ABORT: Invalid SHA256SUMS size (${SUMS_SZ} bytes)"
        exit 1
    fi
    cp -f "$SUMS_FILE" "$RUN_TMP/SHA256SUMS"
    HAS_RAM_SUMS=1
    require_sums_entry "greenlight-installer/option-a2-ffx00" "$A2_BIN"
    if [ -f "${INSTALLER_DIR}/usb-key-install.sh" ] && [ ! -L "${INSTALLER_DIR}/usb-key-install.sh" ]; then
        cp -f "${INSTALLER_DIR}/usb-key-install.sh" "$RUN_TMP/usb-key-install.sh.check"
        require_sums_entry "greenlight-installer/usb-key-install.sh" "$RUN_TMP/usb-key-install.sh.check"
    fi
fi

# ===========================================================================
# UNINSTALL MODE (restores byte-exact factory Sector 0 + 0xfe tail from USB)
# ===========================================================================
if [ "$ACTION" = "uninstall" ]; then
    FACTORY_S0="${BACKUP_DIR}/ffx00-sector0.bin"
    if [ ! -f "$FACTORY_S0" ] || [ -L "$FACTORY_S0" ]; then
        log_msg "ABORT: Uninstall requires verified factory backup ${FACTORY_S0}"
        exit 1
    fi
    cp -f "$FACTORY_S0" "$RUN_TMP/factory-sector0.bin"
    set -- "$A2_BIN" revert \
        --target "$TARGET_DEV" \
        --factory-sector0 "$RUN_TMP/factory-sector0.bin" \
        --restore-erased-fill
    if [ -f "${BACKUP_DIR}/stock-1-7788.sha256" ] && [ ! -L "${BACKUP_DIR}/stock-1-7788.sha256" ]; then
        saved_stk="$(tr -d ' \t\r\n' < "${BACKUP_DIR}/stock-1-7788.sha256")"
        if is_hex64 "$saved_stk"; then
            set -- "$@" --expected-stock-sha256 "$saved_stk"
        fi
    fi
    if [ "$ALLOW_REGULAR_FILE" -eq 1 ]; then
        set -- "$@" --allow-regular-file
    else
        set -- "$@" --i-have-human-signoff-and-backup --confirm-device-size 22908928
    fi
    log_msg "UNINSTALL: reverting ${TARGET_DEV} to factory Sector 0 with --restore-erased-fill"
    REV_OUT="$("$@" 2>&1)" || {
        log_msg "UNINSTALL_FAIL: $REV_OUT"
        notify_cmu "Greenlight Uninstall Failed"
        exit 1
    }
    log_msg "$REV_OUT"
    if [ -n "$STAMP_FILE" ]; then
        : > "$STAMP_FILE" 2>/dev/null || true
    fi
    notify_cmu "Greenlight Uninstalled — Stock Restored"
    flush_usb_log
    if [ "$NO_REBOOT" -eq 0 ]; then
        sync
        reboot 2>/dev/null || true
    fi
    exit 0
fi

# ===========================================================================
# INSTALL / STAGE-0 SAFE UPDATE MODE (6 FAIL-CLOSED LAYERS)
# ===========================================================================

# Validate manifest + signature presence (bounded <= 16 KiB, zero symlinks)
if [ ! -f "$MANIFEST_FILE" ] || [ -L "$MANIFEST_FILE" ]; then
    log_msg "ABORT: Missing or symlinked manifest: $MANIFEST_FILE"
    exit 1
fi
if [ ! -f "$SIG_FILE" ] || [ -L "$SIG_FILE" ]; then
    log_msg "ABORT: Missing or symlinked Ed25519 signature: $SIG_FILE"
    exit 1
fi
MANIFEST_SZ="$(wc -c < "$MANIFEST_FILE" | tr -d ' \t\r\n')"
SIG_SZ="$(wc -c < "$SIG_FILE" | tr -d ' \t\r\n')"
if [ "$MANIFEST_SZ" -le 0 ] || [ "$MANIFEST_SZ" -gt 16384 ]; then
    log_msg "ABORT: Invalid manifest size (${MANIFEST_SZ} bytes)"
    exit 1
fi
if [ "$SIG_SZ" -ne 64 ] && [ "$SIG_SZ" -ne 128 ] && [ "$SIG_SZ" -ne 129 ]; then
    log_msg "ABORT: Invalid Ed25519 signature size (${SIG_SZ} bytes; expected 64 raw or 128 hex)"
    exit 1
fi
cp -f "$MANIFEST_FILE" "$RUN_TMP/greenlight-usb.toml"
if [ "$HAS_RAM_SUMS" -eq 1 ]; then
    require_sums_entry "greenlight-usb.toml" "$RUN_TMP/greenlight-usb.toml"
fi

# Parse strict schema=1 greenlight-usb.toml (matches Track 3 passive watcher schema!)
eval_manifest_field() {
    section="$1"
    key="$2"
    awk -v want_sec="$section" -v want_key="$key" '
        BEGIN { cur = "" }
        {
            sub(/[[:space:]]*#.*$/, "")
            gsub(/^[[:space:]]+|[[:space:]]+$/, "")
            if ($0 == "") next
            if ($0 ~ /^\[.*\]$/) {
                cur = substr($0, 2, length($0) - 2)
                next
            }
            if (cur != want_sec) next
            eq = index($0, "=")
            if (eq == 0) next
            k = substr($0, 1, eq - 1)
            v = substr($0, eq + 1)
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", k)
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", v)
            if (k == want_key) {
                if (substr(v, 1, 1) == "\"" && substr(v, length(v), 1) == "\"") {
                    v = substr(v, 2, length(v) - 2)
                }
                print v
                exit
            }
        }
    ' "$RUN_TMP/greenlight-usb.toml"
}

M_SCHEMA="$(eval_manifest_field "" "schema")"
M_VERSION="$(eval_manifest_field "" "version")"
M_BOARD="$(eval_manifest_field "" "board")"
M_LAYOUT="$(eval_manifest_field "" "layout")"
M_KERNEL="$(eval_manifest_field "" "kernel")"
M_INITRAMFS="$(eval_manifest_field "" "initramfs")"
M_CMDLINE="$(eval_manifest_field "" "cmdline")"
M_KERNEL_SHA="$(eval_manifest_field "sha256" "kernel")"
M_INITRAMFS_SHA="$(eval_manifest_field "sha256" "initramfs")"

if [ "$M_SCHEMA" != "1" ]; then
    log_msg "ABORT: Unsupported greenlight-usb.toml schema='${M_SCHEMA}' (expected 1)"
    exit 1
fi
if [ "$M_BOARD" != "mazda-gen1-imx6q" ]; then
    log_msg "ABORT: Unsupported board='${M_BOARD}' (expected mazda-gen1-imx6q)"
    exit 1
fi
if [ "$M_LAYOUT" != "split-toob" ] && [ "$M_LAYOUT" != "single-toob" ]; then
    log_msg "ABORT: Unsupported layout='${M_LAYOUT}'"
    exit 1
fi
[ -n "$M_CMDLINE" ] || M_CMDLINE="greenlight.direct_ibc=1"
if ! is_safe_relpath "$M_KERNEL" || ! is_hex64 "$M_KERNEL_SHA"; then
    log_msg "ABORT: Invalid kernel path or SHA-256 in greenlight-usb.toml"
    exit 1
fi
if [ "$M_LAYOUT" = "split-toob" ]; then
    if ! is_safe_relpath "$M_INITRAMFS" || ! is_hex64 "$M_INITRAMFS_SHA"; then
        log_msg "ABORT: split-toob layout requires valid initramfs path and SHA-256"
        exit 1
    fi
fi

# Stage & SHA-256 verify payloads in RAM (TOCTOU-free!)
if [ ! -f "${USB_DIR}/${M_KERNEL}" ] || [ -L "${USB_DIR}/${M_KERNEL}" ]; then
    log_msg "ABORT: Missing or symlinked kernel payload: ${USB_DIR}/${M_KERNEL}"
    exit 1
fi
cp -f "${USB_DIR}/${M_KERNEL}" "$RUN_TMP/kernel.dtb"
GOT_K_SHA="$(compute_sha256 "$RUN_TMP/kernel.dtb")"
if [ "$GOT_K_SHA" != "$M_KERNEL_SHA" ]; then
    log_msg "ABORT: Kernel SHA-256 mismatch (expected=${M_KERNEL_SHA} got=${GOT_K_SHA})"
    exit 1
fi

STAGED_INITRAMFS=""
if [ -n "$M_INITRAMFS" ]; then
    if [ ! -f "${USB_DIR}/${M_INITRAMFS}" ] || [ -L "${USB_DIR}/${M_INITRAMFS}" ]; then
        log_msg "ABORT: Missing or symlinked initramfs payload: ${USB_DIR}/${M_INITRAMFS}"
        exit 1
    fi
    cp -f "${USB_DIR}/${M_INITRAMFS}" "$RUN_TMP/initramfs.bin"
    GOT_I_SHA="$(compute_sha256 "$RUN_TMP/initramfs.bin")"
    if [ "$GOT_I_SHA" != "$M_INITRAMFS_SHA" ]; then
        log_msg "ABORT: Initramfs SHA-256 mismatch (expected=${M_INITRAMFS_SHA} got=${GOT_I_SHA})"
        exit 1
    fi
    STAGED_INITRAMFS="$RUN_TMP/initramfs.bin"
fi
log_msg "PAYLOAD_VERIFY_OK: version=${M_VERSION} layout=${M_LAYOUT} kernel_sha256=${GOT_K_SHA}"

# ---------------------------------------------------------------------------
# LAYER 1 & LAYER 2: Read-Only Bootloader Allowlist + Clean-Canvas Pre-Flight
# ---------------------------------------------------------------------------
if [ ! -f "$ALLOWLIST_FILE" ] || [ -L "$ALLOWLIST_FILE" ]; then
    log_msg "ABORT [LAYER 1]: Missing or symlinked bootloader allowlist: $ALLOWLIST_FILE"
    exit 1
fi
cp -f "$ALLOWLIST_FILE" "$RUN_TMP/bootloader-allowlist.env"
if [ "$HAS_RAM_SUMS" -eq 1 ] && [ -z "$ALLOWLIST_OVERRIDE" ]; then
    require_sums_entry "greenlight-installer/bootloader-allowlist.env" "$RUN_TMP/bootloader-allowlist.env"
fi

set -- "$A2_BIN" preflight --target "$TARGET_DEV"
if [ -n "$BOOT1_DEV" ]; then
    set -- "$@" --boot1 "$BOOT1_DEV"
fi
set -- "$@" --mtd0 "$MTD0_DEV" --mtd1 "$MTD1_DEV" --mtd2 "$MTD2_DEV"
MTD0_COUNT=0
MTD2_COUNT=0
while IFS= read -r aline || [ -n "$aline" ]; do
    case "$aline" in
        ""|\#*) continue ;;
        ALLOW_MTD0_SHA256=*)
            h="${aline#ALLOW_MTD0_SHA256=}"
            is_hex64 "$h" || { log_msg "ABORT [LAYER 1]: invalid ALLOW_MTD0_SHA256 entry"; exit 1; }
            set -- "$@" --allow-mtd0-sha256 "$h"
            MTD0_COUNT=$((MTD0_COUNT + 1))
            ;;
        ALLOW_MTD2_SHA256=*)
            h="${aline#ALLOW_MTD2_SHA256=}"
            is_hex64 "$h" || { log_msg "ABORT [LAYER 1]: invalid ALLOW_MTD2_SHA256 entry"; exit 1; }
            set -- "$@" --allow-mtd2-sha256 "$h"
            MTD2_COUNT=$((MTD2_COUNT + 1))
            ;;
        *)
            log_msg "ABORT [LAYER 1]: unrecognized line in bootloader-allowlist.env"
            exit 1
            ;;
    esac
done < "$RUN_TMP/bootloader-allowlist.env"

if [ "$MTD0_COUNT" -eq 0 ] || [ "$MTD2_COUNT" -eq 0 ]; then
    log_msg "ABORT [LAYER 1]: Bootloader allowlist must specify at least one mtd0 and mtd2 SHA-256"
    exit 1
fi
if [ "$ALLOW_UPGRADE" -eq 1 ]; then
    set -- "$@" --allow-upgrade
fi

PREFLIGHT_OUT="$("$@" 2>&1)" || {
    log_msg "ABORT [LAYER 1/2 PREFLIGHT_FAIL]: $PREFLIGHT_OUT"
    notify_cmu "Greenlight Pre-Flight Blocked (0 bytes written)"
    exit 1
}
log_msg "LAYER_1_2_OK: $PREFLIGHT_OUT"

EXISTING_A2=0
case "$PREFLIGHT_OUT" in
    *"ffx00_existing_a2=1"*) EXISTING_A2=1 ;;
esac

# ---------------------------------------------------------------------------
# LAYER 3: Optional Live RAM --ibc-emu Try-Before-Flash (ZERO flash writes!)
# ---------------------------------------------------------------------------
if [ "$TRY_BEFORE_FLASH" -eq 1 ]; then
    GL_BOOT_SRC="${GREENLIGHT_BOOT_OVERRIDE:-${INSTALLER_DIR}/greenlight-boot}"
    if [ ! -f "$GL_BOOT_SRC" ] || [ -L "$GL_BOOT_SRC" ]; then
        log_msg "ABORT [LAYER 3]: --try-before-flash requested but missing greenlight-boot: $GL_BOOT_SRC"
        exit 1
    fi
    cp -f "$GL_BOOT_SRC" "$RUN_TMP/greenlight-boot"
    if [ -z "$GREENLIGHT_BOOT_OVERRIDE" ] && [ "$HAS_RAM_SUMS" -eq 1 ]; then
        require_sums_entry "greenlight-installer/greenlight-boot" "$RUN_TMP/greenlight-boot"
    fi
    chmod 700 "$RUN_TMP/greenlight-boot"
    TRY_BOOT_DIR="${USB_DIR}/greenlight-try-ram"
    if [ ! -f "${TRY_BOOT_DIR}/cmu-boot.toml" ] || [ -L "${TRY_BOOT_DIR}/cmu-boot.toml" ]; then
        log_msg "ABORT [LAYER 3]: --try-before-flash missing ${TRY_BOOT_DIR}/cmu-boot.toml"
        exit 1
    fi
    log_msg "LAYER_3_TRY_RAM: Launching live RAM --ibc-emu --ibc-cold-gpio (0 bytes written to flash!)"
    notify_cmu "Greenlight Live RAM Try-Before-Flash"
    flush_usb_log
    if [ "$USE_ROOT" -eq 1 ]; then
        "$RUN_TMP/greenlight-boot" dry-run --boot-dir "$TRY_BOOT_DIR" --ibc-emu --ibc-cold-gpio
    else
        "$RUN_TMP/greenlight-boot" boot --boot-dir "$TRY_BOOT_DIR" --ibc-emu --ibc-cold-gpio
    fi
    exit $?
fi

# ---------------------------------------------------------------------------
# LAYER 4: Verified User Factory Backup (0..7,783) to USB BEFORE Any Flash Write
# ---------------------------------------------------------------------------
INSPECT_OUT="$("$A2_BIN" inspect --target "$TARGET_DEV" 2>&1)" || {
    log_msg "ABORT [LAYER 4]: inspect failed: $INSPECT_OUT"
    exit 1
}
STOCK_1_7788_SHA="$(printf '%s\n' "$INSPECT_OUT" | sed -n 's/.*stock_1_7788_sha256=\([0-9a-f]\{64\}\).*/\1/p' | head -n 1)"
if ! is_hex64 "$STOCK_1_7788_SHA"; then
    log_msg "ABORT [LAYER 4]: Could not parse stock_1_7788_sha256 from inspect output"
    exit 1
fi

BACKUP_S0="${BACKUP_DIR}/ffx00-sector0.bin"
BACKUP_STOCK_IMG="${BACKUP_DIR}/stock-toob-0-7783.bin"

if [ "$EXISTING_A2" -eq 1 ]; then
    # Layer 6 Stage-0 upgrade: NEVER overwrite factory backup with live Option A2 Sector 0!
    if [ ! -f "$BACKUP_S0" ] || [ -L "$BACKUP_S0" ]; then
        log_msg "ABORT [LAYER 4/6]: Existing Option A2 detected but missing verified factory backup ${BACKUP_S0}"
        exit 1
    fi
    cp -f "$BACKUP_S0" "$RUN_TMP/factory-sector0.bin"
    log_msg "LAYER_4_UPGRADE_BACKUP_REUSED: using existing ${BACKUP_S0}"
else
    # Fresh Stock CMU: read live factory Sector 0 (512 B) + full Stock 0..7,783 (3,985,408 B) to RAM, then persist to USB!
    dd if="$TARGET_DEV" of="$RUN_TMP/factory-sector0.bin" bs=512 count=1 2>/dev/null
    S0_SZ="$(wc -c < "$RUN_TMP/factory-sector0.bin" | tr -d ' \t\r\n')"
    if [ "$S0_SZ" -ne 512 ]; then
        log_msg "ABORT [LAYER 4]: Failed to read 512 B factory Sector 0 (got ${S0_SZ} B)"
        exit 1
    fi
    BKP_OUT="$("$A2_BIN" backup-stock \
        --target "$TARGET_DEV" \
        --factory-sector0 "$RUN_TMP/factory-sector0.bin" \
        --out "$RUN_TMP/stock-toob-0-7783.bin" 2>&1)" || {
        log_msg "ABORT [LAYER 4]: backup-stock failed: $BKP_OUT"
        exit 1
    }
    S0_SHA="$(compute_sha256 "$RUN_TMP/factory-sector0.bin")"
    STK0_SHA="$(compute_sha256 "$RUN_TMP/stock-toob-0-7783.bin")"

    # Refuse symlinks or unexpected directories at USB backup destination BEFORE remounting/writing!
    if [ -L "$BACKUP_DIR" ] || { [ -e "$BACKUP_DIR" ] && [ ! -d "$BACKUP_DIR" ]; }; then
        log_msg "ABORT [LAYER 4]: Refusing symlink or non-directory at ${BACKUP_DIR}"
        exit 1
    fi
    BACKUP_STK_SHA_FILE="${BACKUP_DIR}/stock-1-7788.sha256"
    BACKUP_SUMS_FILE="${BACKUP_DIR}/SHA256SUMS"
    for bdst in \
        "$BACKUP_S0" "${BACKUP_S0}.tmp.$$" \
        "$BACKUP_STOCK_IMG" "${BACKUP_STOCK_IMG}.tmp.$$" \
        "$BACKUP_STK_SHA_FILE" "${BACKUP_STK_SHA_FILE}.tmp.$$" \
        "$BACKUP_SUMS_FILE" "${BACKUP_SUMS_FILE}.tmp.$$"; do
        if [ -L "$bdst" ] || [ -d "$bdst" ]; then
            log_msg "ABORT [LAYER 4]: Refusing symlink or directory at backup path ${bdst}"
            exit 1
        fi
    done

    remount_usb_rw
    mkdir -p "$BACKUP_DIR"
    cp "$RUN_TMP/factory-sector0.bin" "${BACKUP_S0}.tmp.$$"
    mv -f "${BACKUP_S0}.tmp.$$" "$BACKUP_S0"
    cp "$RUN_TMP/stock-toob-0-7783.bin" "${BACKUP_STOCK_IMG}.tmp.$$"
    mv -f "${BACKUP_STOCK_IMG}.tmp.$$" "$BACKUP_STOCK_IMG"
    printf '%s\n' "$STOCK_1_7788_SHA" > "${BACKUP_STK_SHA_FILE}.tmp.$$"
    mv -f "${BACKUP_STK_SHA_FILE}.tmp.$$" "$BACKUP_STK_SHA_FILE"
    printf '%s  ffx00-sector0.bin\n%s  stock-toob-0-7783.bin\n' "$S0_SHA" "$STK0_SHA" > "${BACKUP_SUMS_FILE}.tmp.$$"
    mv -f "${BACKUP_SUMS_FILE}.tmp.$$" "$BACKUP_SUMS_FILE"
    remount_usb_ro

    # Verify USB readback of saved factory backup before any flash write!
    if [ -L "$BACKUP_S0" ] || [ -L "$BACKUP_STOCK_IMG" ]; then
        log_msg "ABORT [LAYER 4]: Backup path became symlink after write!"
        exit 1
    fi
    USB_S0_CHECK="$(compute_sha256 "$BACKUP_S0")"
    USB_STK_CHECK="$(compute_sha256 "$BACKUP_STOCK_IMG")"
    if [ "$USB_S0_CHECK" != "$S0_SHA" ] || [ "$USB_STK_CHECK" != "$STK0_SHA" ]; then
        log_msg "ABORT [LAYER 4]: USB factory backup readback verification failed (0 bytes written to flash!)"
        exit 1
    fi
    log_msg "LAYER_4_BACKUP_OK: $BKP_OUT sector0_sha256=${S0_SHA}"
fi

# ---------------------------------------------------------------------------
# LAYER 5 & LAYER 6: Atomic 2-Stage Commit (with Stage-0 Safe Update when upgrading)
# ---------------------------------------------------------------------------
set -- "$A2_BIN" install \
    --target "$TARGET_DEV" \
    --zimage-dtb "$RUN_TMP/kernel.dtb" \
    --factory-sector0 "$RUN_TMP/factory-sector0.bin" \
    --cmdline "$M_CMDLINE" \
    --expected-zimage-sha256 "$M_KERNEL_SHA" \
    --expected-stock-sha256 "$STOCK_1_7788_SHA"
if [ -n "$STAGED_INITRAMFS" ]; then
    set -- "$@" --initramfs "$STAGED_INITRAMFS" --expected-initramfs-sha256 "$M_INITRAMFS_SHA"
fi
if [ "$ALLOW_UPGRADE" -eq 1 ]; then
    set -- "$@" --allow-upgrade
fi
if [ "$ALLOW_REGULAR_FILE" -eq 1 ]; then
    set -- "$@" --allow-regular-file
else
    set -- "$@" --i-have-human-signoff-and-backup --confirm-device-size 22908928
fi

INST_OUT="$("$@" 2>&1)" || {
    log_msg "ABORT [LAYER 5/6 INSTALL_FAIL]: $INST_OUT"
    notify_cmu "Greenlight Install Aborted Safely"
    exit 1
}
log_msg "LAYER_5_6_INSTALL_OK: $INST_OUT"

# Post-install readback verification directly from /dev/ffx00
set -- "$A2_BIN" verify \
    --target "$TARGET_DEV" \
    --zimage-dtb "$RUN_TMP/kernel.dtb" \
    --factory-sector0 "$RUN_TMP/factory-sector0.bin" \
    --expected-stock-sha256 "$STOCK_1_7788_SHA"
if [ -n "$STAGED_INITRAMFS" ]; then
    set -- "$@" --initramfs "$STAGED_INITRAMFS"
fi
VER_OUT="$("$@" 2>&1)" || {
    log_msg "ABORT [POST_VERIFY_FAIL]: $VER_OUT"
    notify_cmu "Greenlight Verify Failed — Keeping Safe State"
    exit 1
}
log_msg "POST_VERIFY_OK: $VER_OUT"

if [ -n "$STAMP_FILE" ]; then
    : > "$STAMP_FILE" 2>/dev/null || true
fi
notify_cmu "Greenlight OS Installed — Rebooting!"
flush_usb_log

if [ "$NO_REBOOT" -eq 0 ]; then
    sync
    reboot 2>/dev/null || true
fi
exit 0
