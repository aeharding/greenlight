#!/bin/sh
# Greenlight OS — 6-Layer Fail-Closed Ed25519-Signed USB Key Packager (#53)
#
# Packages a ready-to-use FAT32 USB folder (and/or deterministic extract-to-USB-root .zip)
# serving BOTH:
#   1. Passive ro,noexec Ed25519-signed USB Updates on running Greenlight OS (Track 3 #54):
#        <USB>/greenlight-usb.toml   (strict schema = 1 manifest, <= 16 KiB)
#        <USB>/greenlight-usb.sig    (canonical 64-byte raw Ed25519 signature over manifest)
#        <USB>/greenlight/<kernel>   (+ optional <initramfs> for Split-TOOB)
#   2. Zero-Serial 6-Layer Fail-Closed Install on Bone-Stock Mazda Connect (74.00.324A+ via
#      MIT-licensed Kenatia jci-autoupdate + .up trigger; pre-59.00.502 via tweaks.sh):
#        <USB>/jci-autoupdate
#        <USB>/$(S=...greenlight-installer/run.sh...[ $N = 1 ] && sh $F).up
#        <USB>/tweaks.sh
#        <USB>/greenlight-installer/{run.sh,usb-key-install.sh,option-a2-ffx00,bootloader-allowlist.env,SHA256SUMS}
#        <USB>/LICENSE-MIT-Kenatia.txt
#        <USB>/README.txt
#
# ZERO proprietary Mazda binaries are ever included or required at build time: the user's own
# Stock 3.0.35 (sectors 0..=7,783) is backed up and preserved directly on-device at install time.

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
INSTALLER_SRC="${SCRIPT_DIR}/usb-key-install.sh"
KENATIA_LICENSE="${REPO_DIR}/LICENSES/MIT-Kenatia.txt"

# Empirically verified Gen-1 74.00.324A IBC 1.68.21 read-only SPI NOR allowlist hashes.
DEFAULT_MTD0_SHA256="0357368a245908440cdb509d4500bfaac4d3557a7df401ed35b0fbbe4a44304e"
DEFAULT_MTD2_SHA256="ff0bf2f3f58d23afbd4607bbd40f805a0894d47f764aea6cabddde45ffaf31fc"

# Kenatia MIT-licensed zero-serial 74.00.324A+ jci-autoupdate trigger filename (185 chars;
# 100% valid on FAT32/NTFS/APFS/ext4 — zero /\:*?"<>| chars; strict N=1 USB partition match).
V74_UP_TRIGGER='$(S=${HOME%root}; N=0; for D in sda1 sdb1 sdc1 sdd1; do P=${S}tmp${S}mnt${S}$D; I=$P${S}greenlight-installer${S}run.sh; [ -f $I ] && { N=$((N+1)); F=$I; }; done; [ $N = 1 ] && sh $F).up'

OUT_DIR=""
ZIP_OUT=""
KERNEL_SRC=""
INITRAMFS_SRC=""
OPTION_A2_SRC=""
VERSION="2.0.0"
BOARD="mazda-gen1-imx6q"
CMDLINE="greenlight.direct_ibc=1"
SIGNING_KEY=""
GEN_DEV_KEY=""
PUBKEY_OUT=""
PASSIVE_ONLY=0
UNINSTALL_MODE=0
TRY_BEFORE_FLASH=0
ALLOW_UPGRADE_MARKER=0
MTD0_ALLOW_LIST=""
MTD2_ALLOW_LIST=""
NO_DEFAULT_ALLOWLIST=0

usage() {
    cat << 'EOF'
Usage:
  build-usb-key.sh --out-dir <DIR> [--zip <FILE.zip>] \
    --kernel <zImage-dtb> [--initramfs <initramfs.cpio.zst>] \
    --option-a2-bin <option-a2-ffx00> \
    (--signing-key <ed25519-priv.pem> | --generate-dev-key <out-priv.pem>) [OPTIONS]

Options:
  --out-dir <DIR>              Destination FAT32 USB directory
  --zip <FILE.zip>             Create deterministic extract-to-USB-root .zip archive
  --kernel <FILE>              ARM zImage-dtb payload (required)
  --initramfs <FILE>           Optional Split-TOOB initramfs payload (sets layout = "split-toob")
  --option-a2-bin <FILE>       Static ARMv7 musl option-a2-ffx00 binary (required unless --passive-only)
  --version <STR>              Release version string (default: 2.0.0)
  --board <STR>                Target board identifier (default: mazda-gen1-imx6q)
  --cmdline <STR>              Linux 7 TOOB type=2 cmdline (default: greenlight.direct_ibc=1)
  --signing-key <PEM>          Existing OpenSSL Ed25519 private key PEM to sign greenlight-usb.toml
  --generate-dev-key <PEM>     Generate a new Ed25519 private key PEM at <PEM> (outside USB!) and sign
  --pubkey-out <FILE>          Write 64-char hex raw 32-byte Ed25519 public key to <FILE> (outside USB!)
  --allow-mtd0-sha256 <HEX>    Append allowed mtd0 SHA-256 (repeatable)
  --allow-mtd2-sha256 <HEX>    Append allowed mtd2 SHA-256 (repeatable)
  --no-default-allowlist       Omit built-in 74.00.324A IBC 1.68.21 mtd0/mtd2 defaults (custom/test only)
  --passive-only               Emit only passive Ed25519 USB update tree (no Stock autorun triggers)
  --try-before-flash           Drop 0-byte TRY_BEFORE_FLASH marker on USB root (Layer 3 RAM-emu)
  --allow-upgrade-marker       Drop 0-byte ALLOW_UPGRADE marker on USB root (Layer 6 Stage-0 upgrade)
  --uninstall-mode             Drop 0-byte UNINSTALL_GREENLIGHT marker on USB root
  -h, --help                   Show this help text
EOF
}

is_hex64() {
    [ "${#1}" -eq 64 ] || return 1
    case "$1" in
        *[!0-9a-f]*) return 1 ;;
    esac
    return 0
}

while [ $# -gt 0 ]; do
    case "$1" in
        --out-dir) [ $# -ge 2 ] || { echo "ERROR: --out-dir requires a path" >&2; exit 2; }; OUT_DIR="$2"; shift 2 ;;
        --zip) [ $# -ge 2 ] || { echo "ERROR: --zip requires a path" >&2; exit 2; }; ZIP_OUT="$2"; shift 2 ;;
        --kernel) [ $# -ge 2 ] || { echo "ERROR: --kernel requires a path" >&2; exit 2; }; KERNEL_SRC="$2"; shift 2 ;;
        --initramfs) [ $# -ge 2 ] || { echo "ERROR: --initramfs requires a path" >&2; exit 2; }; INITRAMFS_SRC="$2"; shift 2 ;;
        --option-a2-bin) [ $# -ge 2 ] || { echo "ERROR: --option-a2-bin requires a path" >&2; exit 2; }; OPTION_A2_SRC="$2"; shift 2 ;;
        --version) [ $# -ge 2 ] || { echo "ERROR: --version requires a value" >&2; exit 2; }; VERSION="$2"; shift 2 ;;
        --board) [ $# -ge 2 ] || { echo "ERROR: --board requires a value" >&2; exit 2; }; BOARD="$2"; shift 2 ;;
        --cmdline) [ $# -ge 2 ] || { echo "ERROR: --cmdline requires a value" >&2; exit 2; }; CMDLINE="$2"; shift 2 ;;
        --signing-key) [ $# -ge 2 ] || { echo "ERROR: --signing-key requires a path" >&2; exit 2; }; SIGNING_KEY="$2"; shift 2 ;;
        --generate-dev-key) [ $# -ge 2 ] || { echo "ERROR: --generate-dev-key requires a path" >&2; exit 2; }; GEN_DEV_KEY="$2"; shift 2 ;;
        --pubkey-out) [ $# -ge 2 ] || { echo "ERROR: --pubkey-out requires a path" >&2; exit 2; }; PUBKEY_OUT="$2"; shift 2 ;;
        --allow-mtd0-sha256)
            [ $# -ge 2 ] || { echo "ERROR: --allow-mtd0-sha256 requires a 64-hex digest" >&2; exit 2; }
            is_hex64 "$2" || { echo "ERROR: invalid --allow-mtd0-sha256: $2" >&2; exit 2; }
            MTD0_ALLOW_LIST="${MTD0_ALLOW_LIST} $2"
            shift 2
            ;;
        --allow-mtd2-sha256)
            [ $# -ge 2 ] || { echo "ERROR: --allow-mtd2-sha256 requires a 64-hex digest" >&2; exit 2; }
            is_hex64 "$2" || { echo "ERROR: invalid --allow-mtd2-sha256: $2" >&2; exit 2; }
            MTD2_ALLOW_LIST="${MTD2_ALLOW_LIST} $2"
            shift 2
            ;;
        --no-default-allowlist) NO_DEFAULT_ALLOWLIST=1; shift ;;
        --passive-only) PASSIVE_ONLY=1; shift ;;
        --try-before-flash) TRY_BEFORE_FLASH=1; shift ;;
        --allow-upgrade-marker) ALLOW_UPGRADE_MARKER=1; shift ;;
        --uninstall-mode) UNINSTALL_MODE=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "ERROR: Unknown option '$1'" >&2; exit 2 ;;
    esac
done

if [ -z "$OUT_DIR" ] && [ -z "$ZIP_OUT" ]; then
    echo "ERROR: specify --out-dir <DIR> and/or --zip <FILE.zip>" >&2
    exit 2
fi
if [ -z "$KERNEL_SRC" ]; then
    echo "ERROR: --kernel <FILE> is required" >&2
    exit 2
fi
if [ "$PASSIVE_ONLY" -eq 0 ] && [ -z "$OPTION_A2_SRC" ]; then
    echo "ERROR: --option-a2-bin <FILE> is required unless --passive-only is set" >&2
    exit 2
fi
if [ -n "$SIGNING_KEY" ] && [ -n "$GEN_DEV_KEY" ]; then
    echo "ERROR: --signing-key and --generate-dev-key are mutually exclusive" >&2
    exit 2
fi
if [ -z "$SIGNING_KEY" ] && [ -z "$GEN_DEV_KEY" ]; then
    echo "ERROR: fail-closed: specify --signing-key <PEM> or --generate-dev-key <PEM>" >&2
    exit 2
fi
if ! command -v openssl >/dev/null 2>&1; then
    echo "ERROR: openssl with Ed25519 support is required" >&2
    exit 1
fi

# Validate ASCII-only safe TOML strings (zero quotes/newlines/backslashes)
validate_toml_str() {
    val="$1"
    label="$2"
    [ -n "$val" ] || { echo "ERROR: empty $label" >&2; exit 2; }
    case "$val" in
        *'"'*|*'\'*|*"'"*|*'`'*|*'$'*)
            echo "ERROR: unsafe character in $label" >&2
            exit 2
            ;;
    esac
}
validate_toml_str "$VERSION" "--version"
validate_toml_str "$BOARD" "--board"
validate_toml_str "$CMDLINE" "--cmdline"

# Zero-Brick host path guard (refuses symlinks and protected host/CMU directories)
check_safe_target_path() {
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
            /|/bin|/bin/*|/sbin|/sbin/*|/usr|/usr/*|/etc|/etc/*|/private/etc|/private/etc/*|/System|/System/*|/Library|/Library/*|/jci|/jci/*|/dev|/dev/*|/proc|/proc/*|/sys|/sys/*|/tmp/mnt/data_persist|/tmp/mnt/data_persist/*|/private/tmp/mnt/data_persist|/private/tmp/mnt/data_persist/*)
                echo "ERROR: Refusing protected system path $flag: $cand (resolved: $canon)" >&2
                exit 1
                ;;
        esac
    done
}

sha256_file() {
    f="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$f" | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$f" | awk '{print $1}'
    elif command -v openssl >/dev/null 2>&1; then
        openssl dgst -sha256 "$f" | awk '{print $NF}'
    else
        echo "ERROR: No SHA-256 tool found" >&2
        exit 1
    fi
}

TMP_WORK="$(mktemp -d "${TMPDIR:-/tmp}/gl-usb-key-build.XXXXXX")"
TMP_STAGE=""
cleanup_builder() {
    rm -rf "$TMP_WORK" 2>/dev/null || true
    [ -n "$TMP_STAGE" ] && rm -rf "$TMP_STAGE" 2>/dev/null || true
}
trap cleanup_builder EXIT TERM INT HUP

if [ -n "$OUT_DIR" ]; then
    while [ "$OUT_DIR" != "/" ] && [ "${OUT_DIR%/}" != "$OUT_DIR" ]; do
        OUT_DIR="${OUT_DIR%/}"
    done
    check_safe_target_path "$OUT_DIR" "--out-dir"
    STAGE_DIR="$OUT_DIR"
else
    TMP_STAGE="$(mktemp -d "${TMPDIR:-/tmp}/gl-usb-key-stage.XXXXXX")"
    STAGE_DIR="$TMP_STAGE"
fi

if [ -n "$ZIP_OUT" ]; then
    case "$ZIP_OUT" in
        */) echo "ERROR: --zip must be a file path, not a directory: $ZIP_OUT" >&2; exit 1 ;;
    esac
    check_safe_target_path "$ZIP_OUT" "--zip"
    if [ -d "$ZIP_OUT" ] || [ -L "$ZIP_OUT" ]; then
        echo "ERROR: Refusing directory or symlink at --zip target: $ZIP_OUT" >&2
        exit 1
    fi
    if ! command -v python3 >/dev/null 2>&1; then
        echo "ERROR: python3 is required for deterministic --zip archive creation" >&2
        exit 1
    fi
fi

# Verify inputs exist and are non-symlink regular files
if [ ! -f "$KERNEL_SRC" ] || [ -L "$KERNEL_SRC" ]; then
    echo "ERROR: Missing or symlinked --kernel: $KERNEL_SRC" >&2
    exit 1
fi
if [ -n "$INITRAMFS_SRC" ] && { [ ! -f "$INITRAMFS_SRC" ] || [ -L "$INITRAMFS_SRC" ]; }; then
    echo "ERROR: Missing or symlinked --initramfs: $INITRAMFS_SRC" >&2
    exit 1
fi
if [ "$PASSIVE_ONLY" -eq 0 ]; then
    if [ ! -f "$OPTION_A2_SRC" ] || [ -L "$OPTION_A2_SRC" ]; then
        echo "ERROR: Missing or symlinked --option-a2-bin: $OPTION_A2_SRC" >&2
        exit 1
    fi
    if [ ! -f "$INSTALLER_SRC" ] || [ -L "$INSTALLER_SRC" ] || [ ! -f "$KENATIA_LICENSE" ] || [ -L "$KENATIA_LICENSE" ]; then
        echo "ERROR: Missing installer source or MIT Kenatia license in repo" >&2
        exit 1
    fi
fi

# Resolve canonical path (even if leaf does not exist yet) to enforce strict containment checks.
canonicalize_path() {
    target="$1"
    while [ "$target" != "/" ] && [ "${target%/}" != "$target" ]; do
        target="${target%/}"
    done
    tail=""
    probe="$target"
    while [ ! -e "$probe" ]; do
        base="$(basename "$probe")"
        parent="$(dirname "$probe")"
        [ "$parent" = "$probe" ] && break
        if [ -z "$tail" ]; then
            tail="$base"
        else
            tail="${base}/${tail}"
        fi
        probe="$parent"
    done
    if [ -d "$probe" ]; then
        base_canon="$(cd -- "$probe" && pwd -P)"
    else
        base_canon="$(cd -- "$(dirname "$probe")" && pwd -P)/$(basename "$probe")"
    fi
    if [ -n "$tail" ]; then
        printf '%s/%s\n' "${base_canon%/}" "$tail"
    else
        printf '%s\n' "$base_canon"
    fi
}

# Resolve or generate Ed25519 signing key (refuse placing private key inside STAGE_DIR!)
STAGE_CANON="$(canonicalize_path "$STAGE_DIR")"
if [ -n "$GEN_DEV_KEY" ]; then
    check_safe_target_path "$GEN_DEV_KEY" "--generate-dev-key"
    KEY_CANON="$(canonicalize_path "$GEN_DEV_KEY")"
    case "$KEY_CANON" in
        "$STAGE_CANON"|"$STAGE_CANON"/*)
            echo "ERROR: Refusing to place private Ed25519 key inside USB output dir ($STAGE_DIR): $GEN_DEV_KEY" >&2
            exit 1
            ;;
    esac
    mkdir -p "$(dirname "$GEN_DEV_KEY")"
    umask 077
    openssl genpkey -algorithm ED25519 -out "$GEN_DEV_KEY" 2>/dev/null
    chmod 600 "$GEN_DEV_KEY"
    SIGNING_KEY="$GEN_DEV_KEY"
else
    if [ ! -f "$SIGNING_KEY" ] || [ -L "$SIGNING_KEY" ]; then
        echo "ERROR: Missing or symlinked --signing-key: $SIGNING_KEY" >&2
        exit 1
    fi
    KEY_CANON="$(canonicalize_path "$SIGNING_KEY")"
    case "$KEY_CANON" in
        "$STAGE_CANON"|"$STAGE_CANON"/*)
            echo "ERROR: Refusing private Ed25519 key located inside USB output dir ($STAGE_DIR): $SIGNING_KEY" >&2
            exit 1
            ;;
    esac
fi

# Derive Ed25519 public key PEM + exact 32-byte raw hex
openssl pkey -in "$SIGNING_KEY" -pubout -out "$TMP_WORK/pub.pem" 2>/dev/null || {
    echo "ERROR: --signing-key is not a valid Ed25519 PEM private key" >&2
    exit 1
}
openssl pkey -in "$TMP_WORK/pub.pem" -pubin -outform DER -out "$TMP_WORK/pub.der" 2>/dev/null
DER_SZ="$(wc -c < "$TMP_WORK/pub.der" | tr -d ' \t\r\n')"
if [ "$DER_SZ" -ne 44 ]; then
    echo "ERROR: Signing key is not Ed25519 (expected 44-byte SPKI DER, got ${DER_SZ} B)" >&2
    exit 1
fi
PUBKEY_HEX="$(tail -c 32 "$TMP_WORK/pub.der" | od -An -tx1 | tr -d ' \t\r\n')"
if ! is_hex64 "$PUBKEY_HEX"; then
    echo "ERROR: Failed to extract 64-char hex Ed25519 public key" >&2
    exit 1
fi
if [ -n "$PUBKEY_OUT" ]; then
    check_safe_target_path "$PUBKEY_OUT" "--pubkey-out"
    mkdir -p "$(dirname "$PUBKEY_OUT")"
    printf '%s\n' "$PUBKEY_HEX" > "$PUBKEY_OUT"
fi

# Stage payloads under <STAGE_DIR>/greenlight/
mkdir -p "$STAGE_DIR/greenlight"
KERNEL_NAME="$(basename "$KERNEL_SRC")"
validate_toml_str "$KERNEL_NAME" "kernel basename"
cp -f "$KERNEL_SRC" "$STAGE_DIR/greenlight/$KERNEL_NAME"
chmod 644 "$STAGE_DIR/greenlight/$KERNEL_NAME"
KERNEL_SHA="$(sha256_file "$STAGE_DIR/greenlight/$KERNEL_NAME")"

LAYOUT="single-toob"
INITRAMFS_NAME=""
INITRAMFS_SHA=""
if [ -n "$INITRAMFS_SRC" ]; then
    LAYOUT="split-toob"
    INITRAMFS_NAME="$(basename "$INITRAMFS_SRC")"
    validate_toml_str "$INITRAMFS_NAME" "initramfs basename"
    cp -f "$INITRAMFS_SRC" "$STAGE_DIR/greenlight/$INITRAMFS_NAME"
    chmod 644 "$STAGE_DIR/greenlight/$INITRAMFS_NAME"
    INITRAMFS_SHA="$(sha256_file "$STAGE_DIR/greenlight/$INITRAMFS_NAME")"
fi

# Emit strict schema = 1 greenlight-usb.toml (matches Track 3 passive ro,noexec watcher!)
{
    printf '# Greenlight OS Ed25519-Signed USB Key Manifest (schema = 1)\n'
    printf 'schema = 1\n'
    printf 'version = "%s"\n' "$VERSION"
    printf 'board = "%s"\n' "$BOARD"
    printf 'layout = "%s"\n' "$LAYOUT"
    printf 'kernel = "greenlight/%s"\n' "$KERNEL_NAME"
    if [ -n "$INITRAMFS_NAME" ]; then
        printf 'initramfs = "greenlight/%s"\n' "$INITRAMFS_NAME"
    fi
    printf 'cmdline = "%s"\n' "$CMDLINE"
    printf '\n[sha256]\n'
    printf 'kernel = "%s"\n' "$KERNEL_SHA"
    if [ -n "$INITRAMFS_SHA" ]; then
        printf 'initramfs = "%s"\n' "$INITRAMFS_SHA"
    fi
} > "$STAGE_DIR/greenlight-usb.toml"
chmod 644 "$STAGE_DIR/greenlight-usb.toml"

# Sign raw manifest bytes with Ed25519 -> canonical 64-byte raw greenlight-usb.sig + self-verify!
openssl pkeyutl -sign -inkey "$SIGNING_KEY" -rawin \
    -in "$STAGE_DIR/greenlight-usb.toml" \
    -out "$STAGE_DIR/greenlight-usb.sig"
chmod 644 "$STAGE_DIR/greenlight-usb.sig"
SIG_SZ="$(wc -c < "$STAGE_DIR/greenlight-usb.sig" | tr -d ' \t\r\n')"
if [ "$SIG_SZ" -ne 64 ]; then
    echo "ERROR: Generated Ed25519 signature length is ${SIG_SZ} B (expected 64 B)" >&2
    exit 1
fi
openssl pkeyutl -verify -pubin -inkey "$TMP_WORK/pub.pem" -rawin \
    -in "$STAGE_DIR/greenlight-usb.toml" \
    -sigfile "$STAGE_DIR/greenlight-usb.sig" >/dev/null
MANIFEST_SHA="$(sha256_file "$STAGE_DIR/greenlight-usb.toml")"

# Emit Stock 3.0.35 zero-serial 6-layer installer tree unless --passive-only
if [ "$PASSIVE_ONLY" -eq 0 ]; then
    mkdir -p "$STAGE_DIR/greenlight-installer"
    cp -f "$INSTALLER_SRC" "$STAGE_DIR/greenlight-installer/usb-key-install.sh"
    cp -f "$OPTION_A2_SRC" "$STAGE_DIR/greenlight-installer/option-a2-ffx00"
    cp -f "$KENATIA_LICENSE" "$STAGE_DIR/LICENSE-MIT-Kenatia.txt"
    chmod 755 "$STAGE_DIR/greenlight-installer/usb-key-install.sh" \
              "$STAGE_DIR/greenlight-installer/option-a2-ffx00"
    chmod 644 "$STAGE_DIR/LICENSE-MIT-Kenatia.txt"

    # Build Layer-1 bootloader SHA-256 allowlist
    {
        printf '# Greenlight OS Layer-1 Read-Only SPI NOR Bootloader Allowlist (#53)\n'
        if [ "$NO_DEFAULT_ALLOWLIST" -eq 0 ]; then
            printf '# Verified Gen-1 74.00.324A IBC 1.68.21\n'
            printf 'ALLOW_MTD0_SHA256=%s\n' "$DEFAULT_MTD0_SHA256"
            printf 'ALLOW_MTD2_SHA256=%s\n' "$DEFAULT_MTD2_SHA256"
        fi
        for h in $MTD0_ALLOW_LIST; do
            printf 'ALLOW_MTD0_SHA256=%s\n' "$h"
        done
        for h in $MTD2_ALLOW_LIST; do
            printf 'ALLOW_MTD2_SHA256=%s\n' "$h"
        done
    } > "$STAGE_DIR/greenlight-installer/bootloader-allowlist.env"
    chmod 644 "$STAGE_DIR/greenlight-installer/bootloader-allowlist.env"

    # Hardened zero-serial entry point invoked by MIT Kenatia .up trigger / tweaks.sh
    cat > "$STAGE_DIR/greenlight-installer/run.sh" << 'RUN_EOF'
#!/bin/sh
# Greenlight OS — Zero-Serial 6-Layer USB Key Entry Point (#53)
set -eu
INST_DIR="$(cd "$(dirname "$0")" && pwd -P)"
USB_ROOT="$(dirname "$INST_DIR")"
exec sh "${INST_DIR}/usb-key-install.sh" --usb-dir "${USB_ROOT}" "$@"
RUN_EOF
    chmod 755 "$STAGE_DIR/greenlight-installer/run.sh"

    # SHA256SUMS for TOCTOU-free RAM verification on Stock 3.0.35
    H_INST="$(sha256_file "$STAGE_DIR/greenlight-installer/usb-key-install.sh")"
    H_RUN="$(sha256_file "$STAGE_DIR/greenlight-installer/run.sh")"
    H_A2="$(sha256_file "$STAGE_DIR/greenlight-installer/option-a2-ffx00")"
    H_AL="$(sha256_file "$STAGE_DIR/greenlight-installer/bootloader-allowlist.env")"
    {
        printf '%s  greenlight-installer/run.sh\n' "$H_RUN"
        printf '%s  greenlight-installer/usb-key-install.sh\n' "$H_INST"
        printf '%s  greenlight-installer/option-a2-ffx00\n' "$H_A2"
        printf '%s  greenlight-installer/bootloader-allowlist.env\n' "$H_AL"
        printf '%s  greenlight-usb.toml\n' "$MANIFEST_SHA"
        printf '%s  greenlight/%s\n' "$KERNEL_SHA" "$KERNEL_NAME"
        if [ -n "$INITRAMFS_NAME" ]; then
            printf '%s  greenlight/%s\n' "$INITRAMFS_SHA" "$INITRAMFS_NAME"
        fi
    } > "$STAGE_DIR/greenlight-installer/SHA256SUMS"
    chmod 644 "$STAGE_DIR/greenlight-installer/SHA256SUMS"

    # Zero-serial Stock triggers (74.00.324A+ jci-autoupdate + pre-59.00.502 tweaks.sh)
    : > "$STAGE_DIR/jci-autoupdate"
    : > "$STAGE_DIR/$V74_UP_TRIGGER"
    chmod 644 "$STAGE_DIR/jci-autoupdate" "$STAGE_DIR/$V74_UP_TRIGGER"

    cat > "$STAGE_DIR/tweaks.sh" << 'TWEAKS_EOF'
#!/bin/sh
# Greenlight OS — Pre-59.00.502 Legacy USB Entry Point (#53)
set -eu
USB_ROOT="$(cd "$(dirname "$0")" && pwd -P)"
exec sh "${USB_ROOT}/greenlight-installer/run.sh" "$@"
TWEAKS_EOF
    chmod 755 "$STAGE_DIR/tweaks.sh"

    cat > "$STAGE_DIR/README.txt" << EOF
Greenlight OS ${VERSION} — Plug-and-Play 6-Layer Fail-Closed USB Key (${LAYOUT})
============================================================================

1. Fresh install on Mazda Connect Gen-1 (74.00.324A+ or pre-59.00.502):
   - Format a USB flash drive as FAT32 (MBR) and copy the ENTIRE contents of this folder
     to the root of the USB drive.
   - Start car / ACC ON, wait for the Mazda Connect Home screen, and plug in the USB drive.
   - The 6-layer installer verifies bootloader allowlist + clean flash, backs up your car's
     own Stock 3.0.35 image into greenlight-backup/, commits atomically, verifies SHA-256
     readback, and reboots into Greenlight OS automatically.
   - Keep greenlight-backup/ safely archived!

2. Passive signed updates on running Greenlight OS:
   - Insert this USB drive while parked in Greenlight OS -> Settings verifies the Ed25519
     signature (greenlight-usb.sig) against the pinned release key and runs a ~4 s Stage-0
     safe update.

3. Uninstall (restore 100% factory Stock Mazda Connect):
   - Either tap "Uninstall Greenlight" in Greenlight Settings (~4 s, zero USB needed), OR
     create an empty file named UNINSTALL_GREENLIGHT on this USB drive (with your
     greenlight-backup/ intact) and insert it.

Ed25519 Public Key (hex): ${PUBKEY_HEX}
Manifest SHA-256        : ${MANIFEST_SHA}
EOF
    chmod 644 "$STAGE_DIR/README.txt"
fi

[ "$TRY_BEFORE_FLASH" -eq 1 ] && : > "$STAGE_DIR/TRY_BEFORE_FLASH"
[ "$ALLOW_UPGRADE_MARKER" -eq 1 ] && : > "$STAGE_DIR/ALLOW_UPGRADE"
[ "$UNINSTALL_MODE" -eq 1 ] && : > "$STAGE_DIR/UNINSTALL_GREENLIGHT"

if [ -n "$ZIP_OUT" ]; then
    mkdir -p "$(dirname "$ZIP_OUT")"
    ZIP_TMP="${ZIP_OUT}.tmp.$$"
    python3 -B - "$STAGE_DIR" "$ZIP_TMP" << 'PYEOF'
import os, sys, zipfile

stage, out_zip = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
    entries = []
    for root, dirs, files in os.walk(stage):
        dirs.sort()
        files.sort()
        for fn in files:
            full = os.path.join(root, fn)
            rel = os.path.relpath(full, stage).replace(os.sep, "/")
            entries.append((rel, full))
    entries.sort(key=lambda x: x[0])
    for rel, full in entries:
        st = os.stat(full)
        zi = zipfile.ZipInfo(rel, date_time=(2026, 1, 1, 0, 0, 0))
        zi.external_attr = (st.st_mode & 0xFFFF) << 16
        with open(full, "rb") as fh:
            zf.writestr(zi, fh.read())
PYEOF
    mv -f "$ZIP_TMP" "$ZIP_OUT"
fi

printf 'USB_KEY_OK: version=%s layout=%s pubkey_hex=%s manifest_sha256=%s sig_bytes=%s\n' \
    "$VERSION" "$LAYOUT" "$PUBKEY_HEX" "$MANIFEST_SHA" "$SIG_SZ"
