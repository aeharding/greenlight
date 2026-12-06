#!/usr/bin/env bash
# Greenlight OS — One-Command Verified SD-Card Image Builder & Target Packer (#25)
#
# Builds and verifies a pull-SD-to-stock 4-partition SD card image per `docs/boot-spec.md`
# completely loop-free and unprivileged (macOS, Linux, Docker, CI):
#   p1  FAT32  CMUBOOT   (256 MiB default) — cmu-boot.toml, cmu-boot.state, greenlight-boot,
#                                            boot/{oc_kexec_jump*.ko, zImage*, *.dtb, initramfs*.cpio.{xz,gz}}
#   p2  ext4   GL_SYS_A  (1024 MiB default) — Atomic A/B OS slot A
#   p3  ext4   GL_SYS_B  (1024 MiB default) — Atomic A/B OS slot B
#   p4  ext4   GL_DATA   (512 MiB default)  — Persistent settings & secret vaults (greenlight-persist)
#
# Usage:
#   ./scripts/pack-sd-card.sh --artifact-dir ./dist --output-image ./dist/greenlight-sd.img
#   ./scripts/pack-sd-card.sh --artifact-dir ./dist --target-dir /Volumes/CMUBOOT
#   ./scripts/pack-sd-card.sh --verify-only ./dist/greenlight-sd.img
#
# Zero-brick safety: NEVER writes directly to /dev/* block devices or internal flash!

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILDER_PY="${SCRIPT_DIR}/sd_image_builder.py"

ARTIFACT_DIR=""
OUTPUT_IMAGE=""
TARGET_DIR=""
VERIFY_ONLY=""

KEXEC_MODULE=""
KERNEL_PATH=""
DTB_PATH=""
INITRAMFS_PATH=""
NO_INITRAMFS=0
KEXEC_MODE="auto"
BOOT_SUBDIR="boot"
MAX_ZIMAGE_MIB=""

OS_NAME="Greenlight OS 0.1.0"
BOARD_ID="mazda-gen1-imx6q"
CMDLINE=""
MAX_UNSETTLED_BOOTS="2"
DEFER_ON_REVERSE="true"
ESCAPE_HATCH="hold-back"

BOOT_MIB="256"
SYS_MIB="1024"
DATA_MIB="512"
ROOTFS_A=""
DATA_DIR=""

GREENLIGHT_BOOT_BIN="${GREENLIGHT_BOOT_BIN:-}"
CARRIER_BIN=""
BUILD_CARRIER=0
NO_CARRIER_BIN=0
RUN_FSCK=1

CLEANUP_DIRS=()
TMP_IMAGE=""
cleanup_all() {
  if [[ -n "$TMP_IMAGE" ]]; then
    rm -f -- "$TMP_IMAGE"
  fi
  local d
  for d in "${CLEANUP_DIRS[@]+"${CLEANUP_DIRS[@]}"}"; do
    [[ -n "$d" ]] && rm -rf -- "$d"
  done
}
trap cleanup_all EXIT

usage() {
  cat <<EOF
Usage:
  $(basename "$0") --artifact-dir <DIR> --output-image <FILE.img> [OPTIONS]
  $(basename "$0") --artifact-dir <DIR> --target-dir <MOUNTED_CMUBOOT_DIR> [OPTIONS]
  $(basename "$0") --verify-only <FILE.img> [--greenlight-boot-bin <BIN>] [--no-fsck]

Target modes (choose exactly one):
  --output-image <FILE.img>     Build sparse loop-free 4-partition SD image + offline verify
                                (atomically published only after all verification checks pass).
  --target-dir <DIR>            Pack directly into an existing mounted FAT32 CMUBOOT directory
                                (pre-staged & verified before any target mutation, with Zero-Brick guards).
  --verify-only <FILE.img>      Run full offline verification against an existing .img file.

Payload options (#18 staged oc_kexec_jump.ko + .cpio.xz/.cpio.gz supported):
  --artifact-dir <DIR>          Auto-discover oc_kexec_jump*.ko (or legacy oc_kexec*.ko), zImage*,
                                *.dtb, initramfs*.cpio.{xz,gz}
  --kexec-module <PATH>         Explicit path to oc_kexec_jump*.ko (or legacy oc_kexec*.ko)
  --kernel <PATH>               Explicit path to zImage*
  --dtb <PATH>                  Explicit path to *.dtb
  --initramfs <PATH>            Explicit path to initramfs*.cpio.{cpio,lz4,zst,xz,gz}
  --no-initramfs                Omit standalone initramfs on CMUBOOT (fits 63 MiB CMUBOOT)
  --kexec-mode <auto|staged>    Kexec handoff mode (default: auto -> staged GLK2 cached)
  --max-zimage-mib <FLOAT>      Optional fail-closed zImage size budget in MiB (e.g. 17.5 or 18.0
                                for Phase 2 /dev/ffx00 18.05 MiB free-tail fit; max 64.0)
  --boot-subdir <DIR>           Subdirectory under CMUBOOT root (default: boot)

Manifest & safety policy:
  --name <STR>                  OS display name (default: "$OS_NAME")
  --board <STR>                 Board ID (default: "$BOARD_ID")
  --cmdline <STR>               Optional kernel cmdline override
  --max-unsettled-boots <1..64> Anti-bootloop attempt budget (default: $MAX_UNSETTLED_BOOTS)
  --defer-on-reverse <true|false>  FMVSS 111 Reverse defer (default: $DEFER_ON_REVERSE)
  --escape-hatch <hold-back|none>  Early-boot escape hatch (default: $ESCAPE_HATCH)

4-partition image sizing (--output-image mode):
  --boot-mib <N>                p1 FAT32 CMUBOOT size in MiB (default: $BOOT_MIB, min: 36)
  --sys-mib <N>                 p2/p3 ext4 System A & B size in MiB each (default: $SYS_MIB, min: 8)
  --data-mib <N>                p4 ext4 GL_DATA size in MiB (default: $DATA_MIB, min: 8)
  --rootfs-a <DIR>              Optional directory to populate p2 GL_SYS_A
  --data-dir <DIR>              Optional directory to populate p4 GL_DATA

Chainloader binaries:
  --greenlight-boot-bin <BIN>   Prebuilt host greenlight-boot binary (default: auto-find or cargo build)
  --carrier-bin <BIN>           Static ARMv7 musl greenlight-boot binary to bundle on CMUBOOT
  --build-carrier               Cross-compile armv7-unknown-linux-musleabihf carrier binary
  --no-carrier-bin              Do not bundle /greenlight-boot onto CMUBOOT
  --no-fsck                     Skip external fsck_msdos/fsck.fat/dosfsck/e2fsck checks during verification
  -h, --help                    Show this help message

See docs/in-car-install.md and docs/boot-spec.md for flashing and in-car recovery instructions.
EOF
}

need_val() {
  if [[ $# -lt 2 || -z "${2:-}" ]]; then
    echo "error: option $1 requires a value" >&2
    exit 2
  fi
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --artifact-dir) need_val "$@"; ARTIFACT_DIR="$2"; shift 2 ;;
    --output-image) need_val "$@"; OUTPUT_IMAGE="$2"; shift 2 ;;
    --target-dir) need_val "$@"; TARGET_DIR="$2"; shift 2 ;;
    --verify-only) need_val "$@"; VERIFY_ONLY="$2"; shift 2 ;;
    --kexec-module) need_val "$@"; KEXEC_MODULE="$2"; shift 2 ;;
    --kernel) need_val "$@"; KERNEL_PATH="$2"; shift 2 ;;
    --dtb) need_val "$@"; DTB_PATH="$2"; shift 2 ;;
    --initramfs) need_val "$@"; INITRAMFS_PATH="$2"; shift 2 ;;
    --no-initramfs) NO_INITRAMFS=1; shift ;;
    --kexec-mode) need_val "$@"; KEXEC_MODE="$2"; shift 2 ;;
    --max-zimage-mib) need_val "$@"; MAX_ZIMAGE_MIB="$2"; shift 2 ;;
    --boot-subdir) need_val "$@"; BOOT_SUBDIR="$2"; shift 2 ;;
    --name) need_val "$@"; OS_NAME="$2"; shift 2 ;;
    --board) need_val "$@"; BOARD_ID="$2"; shift 2 ;;
    --cmdline) need_val "$@"; CMDLINE="$2"; shift 2 ;;
    --max-unsettled-boots) need_val "$@"; MAX_UNSETTLED_BOOTS="$2"; shift 2 ;;
    --defer-on-reverse) need_val "$@"; DEFER_ON_REVERSE="$2"; shift 2 ;;
    --escape-hatch) need_val "$@"; ESCAPE_HATCH="$2"; shift 2 ;;
    --boot-mib) need_val "$@"; BOOT_MIB="$2"; shift 2 ;;
    --sys-mib) need_val "$@"; SYS_MIB="$2"; shift 2 ;;
    --data-mib) need_val "$@"; DATA_MIB="$2"; shift 2 ;;
    --rootfs-a) need_val "$@"; ROOTFS_A="$2"; shift 2 ;;
    --data-dir) need_val "$@"; DATA_DIR="$2"; shift 2 ;;
    --greenlight-boot-bin) need_val "$@"; GREENLIGHT_BOOT_BIN="$2"; shift 2 ;;
    --carrier-bin) need_val "$@"; CARRIER_BIN="$2"; shift 2 ;;
    --build-carrier) BUILD_CARRIER=1; shift ;;
    --no-carrier-bin) NO_CARRIER_BIN=1; shift ;;
    --no-fsck) RUN_FSCK=0; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown argument '$1' (try --help)" >&2; exit 2 ;;
  esac
done

MODE_COUNT=0
[[ -n "$OUTPUT_IMAGE" ]] && MODE_COUNT=$((MODE_COUNT + 1))
[[ -n "$TARGET_DIR" ]] && MODE_COUNT=$((MODE_COUNT + 1))
[[ -n "$VERIFY_ONLY" ]] && MODE_COUNT=$((MODE_COUNT + 1))
if [[ "$MODE_COUNT" -ne 1 ]]; then
  echo "error: specify exactly one of --output-image, --target-dir, or --verify-only (try --help)" >&2
  exit 2
fi

if ! command -v python3 >/dev/null 2>&1; then
  echo "error: python3 is required" >&2
  exit 1
fi

if [[ -n "$MAX_ZIMAGE_MIB" ]]; then
  if ! python3 - "$MAX_ZIMAGE_MIB" <<'PY'
from decimal import Decimal, InvalidOperation
import sys

raw = sys.argv[1].strip()
try:
    val = Decimal(raw)
except InvalidOperation:
    print(f"error: invalid --max-zimage-mib '{raw}' (expected positive decimal MiB <= 64.0)", file=sys.stderr)
    sys.exit(2)
if not val.is_finite() or val <= 0 or val > Decimal("64"):
    print(f"error: --max-zimage-mib '{raw}' must be > 0 and <= 64.0 MiB", file=sys.stderr)
    sys.exit(2)
PY
  then
    exit 2
  fi
fi

run_artifact_hygiene_gates() {
  local kernel_path="${1:-}"
  local initramfs_path="${2:-}"
  local carrier_bin="${3:-}"
  local rootfs_a="${4:-}"
  local kexec_mod="${5:-}"
  local max_zimage_mib="${6:-}"

  python3 - "$kernel_path" "$initramfs_path" "$carrier_bin" "$rootfs_a" "$kexec_mod" "$max_zimage_mib" <<'PY'
from decimal import Decimal
import hashlib
import lzma
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import zlib

kernel_arg, initramfs_arg, carrier_arg, rootfs_arg, kexec_arg, max_zimage_mib_arg = sys.argv[1:7]

CPIO_MAGICS = (b"070701", b"070702")
HEX_BYTES = set(b"0123456789abcdefABCDEF")
BIN_PREFIXES = ("bin/", "sbin/", "usr/bin/", "usr/sbin/", "usr/libexec/")
FW_PREFIXES = ("lib/firmware/", "usr/lib/firmware/")


def fail(msg: str) -> None:
    print(f"ARTIFACT_GATE_ERROR: {msg}", file=sys.stderr)
    sys.exit(1)


def is_valid_cpio_header(buf: bytes, off: int = 0) -> bool:
    if off + 110 > len(buf):
        return False
    if buf[off : off + 6] not in CPIO_MAGICS:
        return False
    return all(b in HEX_BYTES for b in buf[off + 6 : off + 110])


def decode_lz4_block(src: bytes, max_out: int) -> bytes:
    out = bytearray()
    i = 0
    n = len(src)
    while i < n:
        token = src[i]
        i += 1
        lit_len = token >> 4
        if lit_len == 15:
            while i < n:
                b = src[i]
                i += 1
                lit_len += b
                if b != 255:
                    break
        if i + lit_len > n:
            raise ValueError("truncated LZ4 literals")
        out.extend(src[i : i + lit_len])
        i += lit_len
        if len(out) >= max_out:
            return bytes(out[:max_out])
        if i >= n:
            break
        if i + 2 > n:
            raise ValueError("truncated LZ4 offset")
        offset = src[i] | (src[i + 1] << 8)
        i += 2
        if offset == 0 or offset > len(out):
            raise ValueError("invalid LZ4 offset")
        match_len = (token & 0x0F) + 4
        if (token & 0x0F) == 15:
            while i < n:
                b = src[i]
                i += 1
                match_len += b
                if b != 255:
                    break
        pos = len(out) - offset
        for _ in range(match_len):
            out.append(out[pos])
            pos += 1
            if len(out) >= max_out:
                return bytes(out[:max_out])
    return bytes(out)


def decode_lz4_legacy(data: bytes, start: int = 0, max_out: int = 96 * 1024 * 1024):
    if data[start : start + 4] != b"\x02\x21\x4c\x18":
        raise ValueError("not legacy LZ4")
    pos = start + 4
    end_pos = pos
    out = bytearray()
    blocks = 0
    while pos + 4 <= len(data) and len(out) < max_out:
        blk_sz = struct.unpack_from("<I", data, pos)[0]
        pos += 4
        if blk_sz == 0 or blk_sz > 16 * 1024 * 1024 or pos + blk_sz > len(data):
            break
        try:
            decoded = decode_lz4_block(data[pos : pos + blk_sz], max_out - len(out))
        except ValueError:
            if blocks > 0:
                break
            raise
        out.extend(decoded)
        pos += blk_sz
        end_pos = pos
        blocks += 1
    if blocks == 0 or not out:
        raise ValueError("empty legacy LZ4 stream")
    return bytes(out), end_pos


def lz4_frame_end_pos(data: bytes, start: int) -> int:
    """Return byte offset immediately after a standard LZ4 frame starting at `start`."""
    n = len(data)
    if start + 7 > n or data[start : start + 4] != b"\x04\x22\x4d\x18":
        return n
    flg = data[start + 4]
    pos = start + 6
    if flg & 0x08:  # Content Size (8 bytes)
        pos += 8
    if flg & 0x01:  # Dict ID (4 bytes)
        pos += 4
    pos += 1  # Header Checksum
    has_blk_cksum = bool(flg & 0x10)
    while pos + 4 <= n:
        blk_hdr = struct.unpack_from("<I", data, pos)[0]
        pos += 4
        if blk_hdr == 0:
            if flg & 0x04:  # Content Checksum
                pos = min(n, pos + 4)
            return pos
        blk_sz = blk_hdr & 0x7FFFFFFF
        if pos + blk_sz > n:
            return n
        pos += blk_sz
        if has_blk_cksum:
            pos = min(n, pos + 4)
    return n


def try_decompress_prefix(data: bytes, start: int, max_out: int = 512):
    head = data[start : start + 8]
    if head[:3] == b"\x1f\x8b\x08":
        try:
            d = zlib.decompressobj(16 + zlib.MAX_WBITS)
            out = d.decompress(data[start : min(len(data), start + 65536)], max_out)
            if len(out) >= 16:
                return ("gzip", out)
        except Exception:
            return None
    elif head[:6] == b"\xfd7zXZ\x00":
        try:
            d = lzma.LZMADecompressor()
            out = d.decompress(data[start : min(len(data), start + 65536)], max_out)
            if len(out) >= 16:
                return ("xz", out)
        except Exception:
            return None
    elif head[:4] == b"\x02\x21\x4c\x18":
        try:
            out, _ = decode_lz4_legacy(data, start, max_out)
            if len(out) >= 16:
                return ("lz4-legacy", out)
        except Exception:
            return None
    elif head[:4] == b"\x04\x22\x4d\x18":
        lz4_bin = shutil.which("lz4")
        if lz4_bin:
            p = subprocess.run(
                [lz4_bin, "-dc"],
                input=data[start : min(len(data), start + 262144)],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
            )
            if len(p.stdout) >= 16:
                return ("lz4", p.stdout[:max_out])
    elif head[:4] == b"\x28\xb5\x2f\xfd":
        zstd_bin = shutil.which("zstd")
        if zstd_bin:
            p = subprocess.run(
                [zstd_bin, "-dc"],
                input=data[start : min(len(data), start + 262144)],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
            )
            if len(p.stdout) >= 16:
                return ("zstd", p.stdout[:max_out])
    return None


def try_decompress_full(data: bytes, start: int = 0, max_out: int = 128 * 1024 * 1024):
    """Decompress a single stream at `start`, returning `(fmt, end_pos, out_bytes)` or `None`."""
    head = data[start : start + 8]
    if head[:3] == b"\x1f\x8b\x08":
        try:
            d = zlib.decompressobj(16 + zlib.MAX_WBITS)
            out = d.decompress(data[start:], max_out)
            end_pos = len(data) - len(d.unused_data)
            if out and end_pos > start:
                return ("gzip", end_pos, out)
        except Exception:
            return None
    elif head[:6] == b"\xfd7zXZ\x00":
        try:
            d = lzma.LZMADecompressor()
            out = d.decompress(data[start:], max_out)
            end_pos = len(data) - len(d.unused_data)
            if out and end_pos > start:
                return ("xz", end_pos, out)
        except Exception:
            return None
    elif head[:4] == b"\x02\x21\x4c\x18":
        try:
            out, end_pos = decode_lz4_legacy(data, start, max_out)
            if out and end_pos > start:
                return ("lz4-legacy", end_pos, out)
        except Exception:
            return None
    elif head[:4] == b"\x04\x22\x4d\x18":
        lz4_bin = shutil.which("lz4")
        if lz4_bin:
            p = subprocess.run([lz4_bin, "-dc"], input=data[start:], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            if p.returncode == 0 and p.stdout:
                return ("lz4", lz4_frame_end_pos(data, start), p.stdout[:max_out])
    elif head[:4] == b"\x28\xb5\x2f\xfd":
        zstd_bin = shutil.which("zstd")
        if zstd_bin:
            p = subprocess.run([zstd_bin, "-dc"], input=data[start:], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            if p.returncode == 0 and p.stdout:
                return ("zstd", len(data), p.stdout[:max_out])
    return None


def inspect_elf_stripped(data: bytes, label: str, allow_symtab_for_rel: bool = True) -> None:
    if len(data) < 52 or data[:4] != b"\x7fELF":
        return
    ei_class, ei_data, ei_ver = data[4], data[5], data[6]
    if ei_class not in (1, 2) or ei_data not in (1, 2) or ei_ver != 1:
        return
    endian = "<" if ei_data == 1 else ">"
    if ei_class == 1:
        e_type, _, _, _, _, e_shoff, _, _, _, _, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from(
            endian + "HHIIIIIHHHHHH", data, 16
        )
        min_shent = 40
    else:
        if len(data) < 64:
            return
        e_type, _, _, _, _, e_shoff, _, _, _, _, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from(
            endian + "HHIQQQIHHHHHH", data, 16
        )
        min_shent = 64
    if e_type not in (1, 2, 3):
        return
    if e_shoff == 0 or e_shnum == 0 or e_shentsize < min_shent:
        return
    if e_shoff + e_shnum * e_shentsize > len(data):
        return

    shstr = b""
    if e_shstrndx < e_shnum:
        off = e_shoff + e_shstrndx * e_shentsize
        if ei_class == 1:
            _, _, _, _, s_off, s_sz = struct.unpack_from(endian + "IIIIII", data, off)
        else:
            _, _, _, _, s_off, s_sz = struct.unpack_from(endian + "IIQQQQ", data, off)
        if s_off + s_sz <= len(data):
            shstr = data[s_off : s_off + s_sz]

    has_symtab = False
    debug_secs = []
    for idx in range(e_shnum):
        off = e_shoff + idx * e_shentsize
        sh_name, sh_type = struct.unpack_from(endian + "II", data, off)
        if sh_type == 2:  # SHT_SYMTAB
            has_symtab = True
        if sh_name < len(shstr):
            end = shstr.find(b"\x00", sh_name)
            name = shstr[sh_name : end if end != -1 else None].decode("latin1", errors="replace")
            if name.startswith(".debug_") or name.startswith(".zdebug_"):
                debug_secs.append(name)

    if debug_secs:
        fail(f"unstripped ELF with debug sections {debug_secs[:4]} in {label} (strip release ELFs before packing)")
    if has_symtab and not (e_type == 1 and allow_symtab_for_rel):
        fail(f"unstripped release ELF (SHT_SYMTAB present) in {label} (run strip --strip-unneeded before packing)")


def parse_cpio_regular_entries(buf: bytes, start_off: int = 0):
    """Parse SVR4 newc/crc cpio starting at start_off into list of (rel_path, mode, ino_key, data)."""
    entries = []
    pos = start_off
    n = len(buf)
    while pos + 110 <= n:
        if not is_valid_cpio_header(buf, pos):
            break
        ino = int(buf[pos + 6 : pos + 14], 16)
        mode = int(buf[pos + 14 : pos + 22], 16)
        nlink = int(buf[pos + 38 : pos + 46], 16)
        filesize = int(buf[pos + 54 : pos + 62], 16)
        devmaj = int(buf[pos + 62 : pos + 70], 16)
        devmin = int(buf[pos + 70 : pos + 78], 16)
        namesize = int(buf[pos + 94 : pos + 102], 16)
        name_start = pos + 110
        name_end = name_start + namesize
        if namesize == 0 or name_end > n:
            break
        raw_name = buf[name_start:name_end].rstrip(b"\x00").decode("utf-8", errors="replace")
        data_start = (name_end + 3) & ~3
        data_end = data_start + filesize
        if data_end > n:
            break
        pos = (data_end + 3) & ~3
        if raw_name == "TRAILER!!!":
            break
        rel = raw_name.lstrip("./")
        if not rel:
            continue
        # Only inspect regular files (S_IFMT == 0o100000); skip symlinks/dirs/devs
        if (mode & 0o170000) == 0o100000:
            ino_key = (devmaj, devmin, ino) if nlink > 1 else None
            # In newc cpio, non-final hardlink stubs carry filesize == 0; skip those stubs
            if nlink > 1 and filesize == 0:
                continue
            entries.append((rel, mode, ino_key, buf[data_start:data_end]))
    return entries


def find_embedded_cpio_in_image(img: bytes):
    """Locate an uncompressed newc/crc cpio archive embedded inside a decompressed Linux Image."""
    for magic in CPIO_MAGICS:
        off = 0
        while True:
            idx = img.find(magic, off)
            if idx == -1:
                break
            if is_valid_cpio_header(img, idx):
                ents = parse_cpio_regular_entries(img, idx)
                if len(ents) >= 2:
                    return ents
            off = idx + 6
    return None


def scan_entries_set(scope_label: str, items):
    """Validate stripped ELFs, zero duplicate firmware, and zero duplicate binaries across items.
    Each item is (source_tag, rel_path, inode_key_or_none, data_bytes).
    """
    fw_by_base = {}
    fw_by_sha = {}
    bin_by_base = {}
    bin_by_sha = {}
    seen_inodes = set()

    for src_tag, rel, ino_key, data in items:
        norm_rel = rel.lstrip("/")
        full_label = f"{src_tag}:{norm_rel}"
        if ino_key is not None:
            full_ino = (src_tag, ino_key)
            if full_ino in seen_inodes:
                continue
            seen_inodes.add(full_ino)

        # 1. Strip gate on every ELF (ET_EXEC / ET_DYN / debug sections on ET_REL)
        if len(data) >= 52 and data[:4] == b"\x7fELF":
            inspect_elf_stripped(data, full_label, allow_symtab_for_rel=True)

        # 2. Duplicate firmware gate
        if norm_rel.startswith(FW_PREFIXES):
            base = os.path.basename(norm_rel)
            if base in fw_by_base and fw_by_base[base] != full_label:
                fail(
                    f"duplicate firmware filename `{base}` in {scope_label}: "
                    f"{fw_by_base[base]} vs {full_label} (remove or symlink duplicate)"
                )
            fw_by_base[base] = full_label
            if len(data) >= 64:
                digest = hashlib.sha256(data).hexdigest()
                if digest in fw_by_sha and fw_by_sha[digest] != full_label:
                    fail(
                        f"duplicate firmware content (identical SHA-256) in {scope_label}: "
                        f"{fw_by_sha[digest]} vs {full_label} (deduplicate or symlink)"
                    )
                fw_by_sha[digest] = full_label

        # 3. Duplicate binary gate (regular ELF executables in bin/sbin/usr/bin/usr/sbin/usr/libexec)
        if norm_rel.startswith(BIN_PREFIXES) and len(data) >= 52 and data[:4] == b"\x7fELF":
            base = os.path.basename(norm_rel)
            if base in bin_by_base and bin_by_base[base] != full_label:
                fail(
                    f"duplicate binary `{base}` in {scope_label}: "
                    f"{bin_by_base[base]} vs {full_label} (remove duplicate copy)"
                )
            bin_by_base[base] = full_label
            digest = hashlib.sha256(data).hexdigest()
            if digest in bin_by_sha and bin_by_sha[digest] != full_label:
                fail(
                    f"duplicate binary content (identical SHA-256) in {scope_label}: "
                    f"{bin_by_sha[digest]} vs {full_label} (hardlink/symlink or remove duplicate)"
                )
            bin_by_sha[digest] = full_label


def collect_dir_entries(root_dir: pathlib.Path, src_tag: str):
    out = []
    for dirpath, dirnames, filenames in os.walk(root_dir, followlinks=False):
        dirnames.sort()
        # Never descend into symlinked subdirectories
        dirnames[:] = [d for d in dirnames if not os.path.islink(os.path.join(dirpath, d))]
        for fname in sorted(filenames):
            full = os.path.join(dirpath, fname)
            if os.path.islink(full):
                continue
            try:
                st = os.lstat(full)
            except OSError:
                continue
            if not (st.st_mode & 0o170000) == 0o100000:
                continue
            rel = pathlib.Path(full).relative_to(root_dir).as_posix()
            out.append((src_tag, rel, (st.st_dev, st.st_ino), pathlib.Path(full).read_bytes()))
    return out


# ── A. Carrier binary & kexec module ELF strip gates ───────────────────────────
if carrier_arg:
    cp = pathlib.Path(carrier_arg)
    if cp.is_file():
        inspect_elf_stripped(cp.read_bytes(), f"carrier:{cp.name}", allow_symtab_for_rel=False)

if kexec_arg:
    kp = pathlib.Path(kexec_arg)
    if kp.is_file():
        inspect_elf_stripped(kp.read_bytes(), f"kexec:{kp.name}", allow_symtab_for_rel=True)

# ── B. zImage size budget + double-compression + embedded initramfs inspection ─
embedded_cpio_items = []
zimage_budget_note = ""
if kernel_arg:
    kp = pathlib.Path(kernel_arg)
    if kp.is_file():
        actual_zbytes = kp.stat().st_size
        if max_zimage_mib_arg:
            max_mib = Decimal(max_zimage_mib_arg.strip())
            max_bytes = int(max_mib * Decimal(1024 * 1024))
            actual_mib = actual_zbytes / (1024.0 * 1024.0)
            if actual_zbytes > max_bytes:
                fail(
                    f"zImage `{kp.name}` size {actual_zbytes} bytes ({actual_mib:.2f} MiB) exceeds "
                    f"--max-zimage-mib {max_mib} ({max_bytes} bytes)"
                )
            zimage_budget_note = f", zImage {actual_mib:.2f}/{float(max_mib):.2f} MiB"
        zdata = kp.read_bytes()
        # Strip any appended DTB at ARM zImage _end - _start
        if len(zdata) >= 0x30 and zdata[0x24:0x28] == b"\x18\x28\x6f\x01":
            z_start, z_end = struct.unpack_from("<II", zdata, 0x28)
            if z_end > z_start and (z_end - z_start) < len(zdata):
                zsz = z_end - z_start
                if zdata[zsz : zsz + 4] == b"\xd0\x0d\xfe\xed":
                    zdata = zdata[:zsz]

        outer_fmt = None
        decompressed_img = None
        # Collect ALL valid ARM zImage piggy candidates across formats, then drop any candidate
        # strictly nested inside an outer candidate's compressed byte span (prevents verbatim
        # incompressible gzip/xz streams inside an outer LZ4 literal block from spoofing the
        # outer kernel Image!).
        piggy_magics = (
            b"\x1f\x8b\x08",
            b"\xfd7zXZ\x00",
            b"\x02\x21\x4c\x18",
            b"\x04\x22\x4d\x18",
            b"\x28\xb5\x2f\xfd",
        )
        candidates = []
        for magic in piggy_magics:
            off = 0x30
            while True:
                idx = zdata.find(magic, off)
                if idx == -1:
                    break
                res = try_decompress_full(zdata, idx)
                if res is not None and len(res[2]) >= 64 * 1024:
                    fmt, end_pos, out = res
                    candidates.append((fmt, idx, end_pos, out))
                    off = max(idx + len(magic), end_pos)
                else:
                    off = idx + len(magic)

        top_level = [
            c for c in candidates
            if not any(o[1] < c[1] < o[2] for o in candidates)
        ]
        if top_level:
            outer_fmt, _outer_start, _outer_end, decompressed_img = max(
                top_level, key=lambda c: (len(c[3]), -c[1])
            )

        if decompressed_img is not None:
            # Fail closed if decompressed Image embeds a compressed initramfs archive!
            for inner_magic in piggy_magics:
                off = 0
                while True:
                    idx = decompressed_img.find(inner_magic, off)
                    if idx == -1:
                        break
                    probe = try_decompress_prefix(decompressed_img, idx, max_out=512)
                    if probe is not None and is_valid_cpio_header(probe[1], 0):
                        fail(
                            f"double-compressed zImage detected ({kp.name}): outer={outer_fmt} wraps "
                            f"nested inner={probe[0]} initramfs cpio at Image+0x{idx:x} "
                            f"(embed uncompressed .cpio inside single-pass LZ4 zImage!)"
                        )
                    off = idx + len(inner_magic)

            emb = find_embedded_cpio_in_image(decompressed_img)
            if emb:
                embedded_cpio_items = [
                    ("zImage-initramfs", rel, ino_key, data) for (rel, _m, ino_key, data) in emb
                ]

# ── C. Standalone initramfs double-compression + cpio inspection ─────────────
standalone_cpio_items = []
if initramfs_arg:
    ip = pathlib.Path(initramfs_arg)
    if ip.is_file():
        idata = ip.read_bytes()
        raw_cpio = None
        if is_valid_cpio_header(idata, 0):
            raw_cpio = idata
        else:
            dec = try_decompress_full(idata, 0)
            if dec is not None:
                outer_fmt, _end_pos, inner = dec
                # Reject double-compressed standalone initramfs (e.g. .cpio.gz.gz / .cpio.xz.gz)
                nested = try_decompress_prefix(inner, 0, max_out=256)
                if nested is not None and (
                    is_valid_cpio_header(nested[1], 0)
                    or nested[1][:4] in (b"\x1f\x8b\x08\x00", b"\x02\x21\x4c\x18", b"\x04\x22\x4d\x18", b"\x28\xb5\x2f\xfd")
                    or nested[1][:6] == b"\xfd7zXZ\x00"
                ):
                    fail(
                        f"double-compressed standalone initramfs ({ip.name}): "
                        f"outer={outer_fmt} wraps inner={nested[0]}"
                    )
                if is_valid_cpio_header(inner, 0):
                    raw_cpio = inner
        if raw_cpio is not None:
            ents = parse_cpio_regular_entries(raw_cpio, 0)
            standalone_cpio_items = [
                ("initramfs", rel, ino_key, data) for (rel, _m, ino_key, data) in ents
            ]

# ── D. Rootfs-A & cross-tree strip + dedup gates ─────────────────────────────
rootfs_items = []
if rootfs_arg:
    rp = pathlib.Path(rootfs_arg)
    if rp.is_dir():
        rootfs_items = collect_dir_entries(rp, "rootfs-a")

if embedded_cpio_items:
    scan_entries_set("zImage-initramfs+rootfs-a", embedded_cpio_items + rootfs_items)
if standalone_cpio_items:
    scan_entries_set("initramfs+rootfs-a", standalone_cpio_items + rootfs_items)
if rootfs_items and not embedded_cpio_items and not standalone_cpio_items:
    scan_entries_set("rootfs-a", rootfs_items)

print(
    f"  [OK] Artifact hygiene gates passed (stripped ELFs, single-pass compression, zero dup firmware/binaries{zimage_budget_note})"
)
PY
}

run_boot_dir_artifact_hygiene() {
  local boot_dir="$1"
  local carrier_override="${2:-}"
  local rootfs_override="${3:-}"
  local paths_out=""
  paths_out="$(python3 - "$BUILDER_PY" "$boot_dir" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
boot_dir = pathlib.Path(sys.argv[2])
doc = mod.parse_toml_document((boot_dir / "cmu-boot.toml").read_text(encoding="utf-8"))
for key in ("kernel", "initramfs", "kexec_module"):
    rel = doc.get(key, "")
    print(str(boot_dir / rel) if isinstance(rel, str) and rel else "")
PY
)"
  local k_path="" i_path="" m_path=""
  {
    IFS= read -r k_path || true
    IFS= read -r i_path || true
    IFS= read -r m_path || true
  } <<< "$paths_out"
  local c_path="$carrier_override"
  if [[ -z "$c_path" && -f "${boot_dir}/greenlight-boot" && ! -L "${boot_dir}/greenlight-boot" ]]; then
    c_path="${boot_dir}/greenlight-boot"
  fi
  run_artifact_hygiene_gates "$k_path" "$i_path" "$c_path" "$rootfs_override" "$m_path" "$MAX_ZIMAGE_MIB"
}

resolve_host_greenlight_boot() {
  local cargo_out="${CARGO_TARGET_DIR:-${REPO_DIR}/target}"
  if [[ -n "$GREENLIGHT_BOOT_BIN" ]]; then
    if [[ ! -x "$GREENLIGHT_BOOT_BIN" ]]; then
      echo "error: --greenlight-boot-bin is not executable: $GREENLIGHT_BOOT_BIN" >&2
      exit 1
    fi
    if ! "$GREENLIGHT_BOOT_BIN" --help 2>&1 | grep -q -- "--kexec-mode"; then
      echo "error: --greenlight-boot-bin lacks decoupled stager (--kexec-mode) support (#18); rebuild greenlight-boot: $GREENLIGHT_BOOT_BIN" >&2
      exit 1
    fi
    return 0
  fi
  local cand stale_file
  for cand in \
    "${cargo_out}/release/greenlight-boot" \
    "${cargo_out}/debug/greenlight-boot"; do
    if [[ -x "$cand" ]]; then
      if ! "$cand" --help 2>&1 | grep -q -- "--kexec-mode"; then
        echo "  [INFO] Ignoring pre-#18 host binary (missing --kexec-mode): $cand" >&2
        continue
      fi
      stale_file="$(find "${REPO_DIR}/crates/greenlight-boot/Cargo.toml" "${REPO_DIR}/crates/greenlight-boot/src" -type f -newer "$cand" 2>/dev/null | head -n 1 || true)"
      if [[ -n "$stale_file" ]]; then
        echo "  [INFO] Host binary is older than ${stale_file#${REPO_DIR}/}; rebuilding fresh greenlight-boot..." >&2
        continue
      fi
      GREENLIGHT_BOOT_BIN="$cand"
      return 0
    fi
  done
  if ! command -v cargo >/dev/null 2>&1; then
    if [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
      export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
    elif [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
      export PATH="${HOME}/.cargo/bin:${PATH}"
    else
      echo "error: cargo not found and no up-to-date --greenlight-boot-bin provided" >&2
      exit 1
    fi
  fi
  echo "Building host greenlight-boot CLI..."
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" -p greenlight-boot --quiet
  GREENLIGHT_BOOT_BIN="${cargo_out}/debug/greenlight-boot"
}

validate_safe_target_dir() {
  local raw="$1"
  # Strip trailing slashes (preserving "/") BEFORE [[ -L ]] so "$sym/" cannot bypass symlink check!
  local stripped="$raw"
  while [[ "$stripped" != "/" && "$stripped" == */ ]]; do
    stripped="${stripped%/}"
  done
  if [[ -L "$stripped" ]]; then
    echo "ZERO-BRICK ERROR: --target-dir must not be a symlink: $raw" >&2
    exit 1
  fi
  # Walk every existing component with os.lstat (rejecting any symlink) & validate protected paths
  python3 - "$BUILDER_PY" "$stripped" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.check_safe_target_dir_path(sys.argv[2])
except mod.ImageError as exc:
    print(f"ZERO-BRICK ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
  if [[ ! -d "$stripped" ]]; then
    echo "error: --target-dir does not exist or is not a directory: $raw" >&2
    exit 1
  fi
  local canon
  canon="$(cd -- "$stripped" && pwd -P)"
  case "$canon" in
    /|/System|/System/*|/Library|/Library/*|/Applications|/Applications/*|/Users|/etc|/etc/*|/private/etc|/private/etc/*|/private/var|/private/var/db|/private/var/db/*|/private/tmp|/private/tmp/mnt/data_persist|/private/tmp/mnt/data_persist/*|/Volumes|/root|/tmp|/usr|/usr/*|/bin|/bin/*|/sbin|/sbin/*|/var|/var/db|/var/db/*|/lib|/lib/*|/lib64|/lib64/*|/boot|/boot/*|/jci|/jci/*|/proc|/proc/*|/sys|/sys/*|/dev|/dev/*|/tmp/mnt/data_persist|/tmp/mnt/data_persist/*)
      echo "ZERO-BRICK ERROR: refusing to pack into protected OS/internal path: $canon" >&2
      exit 1
      ;;
  esac

  # On Linux, verify the target mount is NOT backed by internal flash/eMMC/NOR/NAND (matches classify_device)!
  if [[ -r /proc/mounts ]]; then
    python3 - "$BUILDER_PY" "$canon" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.check_linux_mount_safety(sys.argv[2])
except mod.ImageError as exc:
    print(str(exc), file=sys.stderr)
    sys.exit(1)
PY
  fi
}

run_boot_dir_dry_run_checks() {
  local boot_dir="$1"
  local quiet="${2:-0}"
  local gpio_dir
  gpio_dir="$(mktemp -d -t gl-sim-gpio.XXXXXX)"
  CLEANUP_DIRS+=("$gpio_dir")
  local idle_gpio="${gpio_dir}/sim_reverse_idle"
  local rev_gpio="${gpio_dir}/sim_reverse_engaged"
  printf '1\n' > "$idle_gpio"
  printf '0\n' > "$rev_gpio"

  local dry_out
  if ! dry_out="$("$GREENLIGHT_BOOT_BIN" dry-run --boot-dir "$boot_dir" --reverse-gpio "$idle_gpio" --reverse-active-low 2>&1)"; then
    echo "error: greenlight-boot dry-run (idle Reverse) failed: $dry_out" >&2
    exit 1
  fi
  if [[ "$dry_out" != *"WOULD_CHAINLOAD"* ]]; then
    echo "error: greenlight-boot dry-run (idle Reverse) did not report WOULD_CHAINLOAD: $dry_out" >&2
    exit 1
  fi
  if [[ "$quiet" -eq 0 ]]; then
    echo "  [OK] greenlight-boot dry-run (idle Reverse) -> WOULD_CHAINLOAD"
  fi

  # FMVSS 111 check: when defer_on_reverse is enabled (default), verify Reverse asserted -> exit 13!
  local defer_enabled
  defer_enabled="$(python3 - "$BUILDER_PY" "${boot_dir}/cmu-boot.toml" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
doc = mod.verify_no_internal_flash_refs(pathlib.Path(sys.argv[2]))
safety = doc.get("safety")
defer = True
if isinstance(safety, dict) and "defer_on_reverse" in safety:
    defer = safety["defer_on_reverse"] is not False
print("1" if defer else "0")
PY
)"
  if [[ "$defer_enabled" == "1" ]]; then
    local rev_err=""
    local rev_rc=0
    set +e
    rev_err="$("$GREENLIGHT_BOOT_BIN" dry-run --boot-dir "$boot_dir" --reverse-gpio "$rev_gpio" --reverse-active-low 2>&1 >/dev/null)"
    rev_rc=$?
    set -e
    if [[ "$rev_rc" -ne 13 || "$rev_err" != *"REVERSE_ENGAGED"* ]]; then
      echo "error: FMVSS 111 Reverse check failed (expected rc=13 REVERSE_ENGAGED, got rc=${rev_rc}): ${rev_err}" >&2
      exit 1
    fi
    if [[ "$quiet" -eq 0 ]]; then
      echo "  [OK] greenlight-boot dry-run (FMVSS 111 Reverse asserted) -> exit 13 REVERSE_ENGAGED"
    fi
  fi
}

resolve_host_greenlight_boot

# ── Mode 1: --verify-only ────────────────────────────────────────────────────
if [[ -n "$VERIFY_ONLY" ]]; then
  echo "=== Verifying SD Card Image: $VERIFY_ONLY ==="
  VERIFY_ARGS=(verify --image "$VERIFY_ONLY" --greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
  [[ "$RUN_FSCK" -eq 0 ]] && VERIFY_ARGS+=(--no-fsck)
  python3 "$BUILDER_PY" "${VERIFY_ARGS[@]}"
  VERIFY_EXTRACT="$(mktemp -d -t gl-verify-hygiene.XXXXXX)"
  CLEANUP_DIRS+=("$VERIFY_EXTRACT")
  python3 - "$BUILDER_PY" "$VERIFY_ONLY" "$VERIFY_EXTRACT" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
img_path = pathlib.Path(sys.argv[2])
out_dir = pathlib.Path(sys.argv[3])
with img_path.open("rb") as fh:
    parts = mod.parse_mbr(fh.read(512))
    p1 = parts[0]
    mod._read_fat32_and_extract(fh, p1["start_lba"], p1["num_sectors"], out_dir)
PY
  run_boot_dir_artifact_hygiene "$VERIFY_EXTRACT" "" ""
  exit 0
fi

# ── Resolve optional ARMv7 static carrier binary ─────────────────────────────
CARGO_OUT_DIR="${CARGO_TARGET_DIR:-${REPO_DIR}/target}"
if [[ "$BUILD_CARRIER" -eq 1 && "$NO_CARRIER_BIN" -eq 0 ]]; then
  if ! command -v cargo >/dev/null 2>&1; then
    if [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
      export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
    elif [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
      export PATH="${HOME}/.cargo/bin:${PATH}"
    fi
  fi
  echo "Building static ARMv7 musl carrier greenlight-boot (Linux 3.0.35 compatible)..."
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" --release --target armv7-unknown-linux-musleabihf -p greenlight-boot
  CARRIER_BIN="${CARGO_OUT_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
elif [[ -z "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
  DEFAULT_CARRIER="${CARGO_OUT_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
  if [[ -f "$DEFAULT_CARRIER" ]]; then
    CARRIER_BIN="$DEFAULT_CARRIER"
  fi
fi

if [[ "$NO_CARRIER_BIN" -eq 1 ]]; then
  echo "  [WARN] /greenlight-boot carrier binary omitted (--no-carrier-bin); CMUBOOT will not include the ARMv7 chainloader" >&2
elif [[ -z "$CARRIER_BIN" ]]; then
  echo "  [WARN] /greenlight-boot carrier binary omitted (prebuilt ARMv7 binary not found; pass --build-carrier or --carrier-bin <BIN> to bundle it)" >&2
fi

case "$KEXEC_MODE" in
  auto|staged) ;;
  embedded)
    echo "error: --kexec-mode 'embedded' was removed; use 'staged' (or 'auto') with GLK2 cached oc_kexec_jump.ko" >&2
    exit 2
    ;;
  *)
    echo "error: invalid --kexec-mode '$KEXEC_MODE' (expected auto|staged)" >&2
    exit 2
    ;;
esac

if [[ "$NO_INITRAMFS" -eq 1 && -n "$INITRAMFS_PATH" ]]; then
  echo "error: --no-initramfs and --initramfs are mutually exclusive" >&2
  exit 2
fi

# Auto-fit 63 MiB FAT32 CMUBOOT in staged mode (#45 P1-2): when --artifact-dir contains a
# single-pass zImage that already embeds a valid uncompressed cpio AND a redundant standalone
# uncompressed `.cpio` (e.g. 36.6 MiB alongside 26.1 MiB zImage), automatically omit the
# redundant standalone copy unless the caller explicitly passed --initramfs <PATH>.
# Compressed standalone `.cpio.{gz,xz,lz4,zst}` remain packed by default for v1.0.x compatibility.
if [[ "$NO_INITRAMFS" -eq 0 && -z "$INITRAMFS_PATH" && -n "$ARTIFACT_DIR" ]]; then
  AUTO_OMIT_NAME="$(python3 - "$ARTIFACT_DIR" "$KERNEL_PATH" <<'PY'
import lzma, os, pathlib, shutil, struct, subprocess, sys, zlib

art_dir = pathlib.Path(sys.argv[1])
kern_ov = sys.argv[2]

def collect(d: pathlib.Path):
    out = []
    if not d.is_dir():
        return out
    for p in sorted(d.iterdir()):
        if not p.is_symlink() and p.is_file():
            out.append(p)
    return out

files = collect(art_dir) + collect(art_dir / "boot")

# 1. Check if standalone initramfs candidate is uncompressed `.cpio`
exts = (".cpio", ".cpio.lz4", ".cpio.zst", ".cpio.xz", ".cpio.gz")
icands = [p for p in files if p.name.startswith("initramfs") and p.name.endswith(exts)]
if not icands:
    icands = [p for p in files if p.name.endswith(exts) and "overlay" not in p.name]
raw_cands = [p for p in icands if p.name.endswith(".cpio")]
if len(raw_cands) != 1:
    sys.exit(0)
raw_cpio_cand = raw_cands[0]

# 3. Locate chosen zImage and verify it actually embeds a valid uncompressed cpio!
if kern_ov:
    kp = pathlib.Path(kern_ov)
else:
    kcands = [p for p in files if p.name.startswith("zImage")]
    non_dtb = [p for p in kcands if not p.name.endswith("-dtb")]
    if len(kcands) > 1 and len(non_dtb) == 1:
        kcands = non_dtb
    if len(kcands) != 1:
        sys.exit(0)
    kp = kcands[0]
if not kp.is_file():
    sys.exit(0)

zdata = kp.read_bytes()
if len(zdata) >= 0x30 and zdata[0x24:0x28] == b"\x18\x28\x6f\x01":
    zs, ze = struct.unpack_from("<II", zdata, 0x28)
    if ze > zs and (ze - zs) < len(zdata) and zdata[ze - zs : ze - zs + 4] == b"\xd0\x0d\xfe\xed":
        zdata = zdata[: ze - zs]

HEX_BYTES = set(b"0123456789abcdefABCDEF")
def has_valid_cpio(buf: bytes) -> bool:
    for magic in (b"070701", b"070702"):
        off = 0
        while True:
            idx = buf.find(magic, off)
            if idx == -1 or idx + 110 > len(buf):
                break
            if all(b in HEX_BYTES for b in buf[idx + 6 : idx + 110]):
                return True
            off = idx + 6
    return False

def decode_lz4_block(src: bytes, max_out: int) -> bytes:
    out = bytearray()
    i, n = 0, len(src)
    while i < n:
        token = src[i]; i += 1
        lit_len = token >> 4
        if lit_len == 15:
            while i < n:
                b = src[i]; i += 1; lit_len += b
                if b != 255: break
        if i + lit_len > n: raise ValueError("trunc")
        out.extend(src[i : i + lit_len]); i += lit_len
        if len(out) >= max_out or i >= n: break
        if i + 2 > n: raise ValueError("off")
        offset = src[i] | (src[i + 1] << 8); i += 2
        if offset == 0 or offset > len(out): raise ValueError("bad off")
        ml = (token & 0x0F) + 4
        if (token & 0x0F) == 15:
            while i < n:
                b = src[i]; i += 1; ml += b
                if b != 255: break
        for _ in range(ml):
            out.append(out[-offset])
            if len(out) >= max_out: return bytes(out)
    return bytes(out)

def decode_lz4_legacy(data: bytes, start: int, max_out: int = 96 * 1024 * 1024):
    pos = start + 4
    end_pos = pos
    out = bytearray()
    blocks = 0
    while pos + 4 <= len(data) and len(out) < max_out:
        blk_sz = struct.unpack_from("<I", data, pos)[0]; pos += 4
        if blk_sz == 0 or blk_sz > 16 * 1024 * 1024 or pos + blk_sz > len(data): break
        try:
            dec = decode_lz4_block(data[pos : pos + blk_sz], max_out - len(out))
        except ValueError:
            if blocks > 0: break
            raise
        out.extend(dec); pos += blk_sz; end_pos = pos; blocks += 1
    if blocks == 0 or not out: raise ValueError("empty")
    return bytes(out), end_pos

cands = []
for magic in (b"\x1f\x8b\x08", b"\xfd7zXZ\x00", b"\x02\x21\x4c\x18", b"\x04\x22\x4d\x18", b"\x28\xb5\x2f\xfd"):
    off = 0x30
    while True:
        idx = zdata.find(magic, off)
        if idx == -1: break
        out = None; end_pos = idx + len(magic)
        try:
            if magic == b"\x1f\x8b\x08":
                d = zlib.decompressobj(16 + zlib.MAX_WBITS)
                out = d.decompress(zdata[idx:], 128 * 1024 * 1024)
                end_pos = len(zdata) - len(d.unused_data)
            elif magic == b"\xfd7zXZ\x00":
                d = lzma.LZMADecompressor()
                out = d.decompress(zdata[idx:], 128 * 1024 * 1024)
                end_pos = len(zdata) - len(d.unused_data)
            elif magic == b"\x02\x21\x4c\x18":
                out, end_pos = decode_lz4_legacy(zdata, idx)
            elif magic == b"\x04\x22\x4d\x18" and shutil.which("lz4"):
                p = subprocess.run([shutil.which("lz4"), "-dc"], input=zdata[idx:], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                if p.returncode == 0: out = p.stdout; end_pos = len(zdata)
            elif magic == b"\x28\xb5\x2f\xfd" and shutil.which("zstd"):
                p = subprocess.run([shutil.which("zstd"), "-dc"], input=zdata[idx:], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                if p.returncode == 0: out = p.stdout; end_pos = len(zdata)
        except Exception:
            out = None
        if out and len(out) >= 64 * 1024 and end_pos > idx:
            cands.append((idx, end_pos, out))
            off = max(idx + len(magic), end_pos)
        else:
            off = idx + len(magic)

top = [c for c in cands if not any(o[0] < c[0] < o[1] for o in cands)]
if top:
    best = max(top, key=lambda c: (len(c[2]), -c[0]))
    if has_valid_cpio(best[2]):
        print(raw_cpio_cand.name)
PY
)"
  if [[ -n "$AUTO_OMIT_NAME" ]]; then
    echo "  [INFO] Staged mode: omitting redundant standalone uncompressed ${AUTO_OMIT_NAME} already embedded in zImage (pass --initramfs <PATH> to include explicitly)"
    NO_INITRAMFS=1
  fi
fi

# Build greenlight-boot pack argument array
PACK_ARGS=(
  pack
  --name "$OS_NAME"
  --board "$BOARD_ID"
  --kexec-mode "$KEXEC_MODE"
  --max-unsettled-boots "$MAX_UNSETTLED_BOOTS"
  --defer-on-reverse "$DEFER_ON_REVERSE"
  --escape-hatch "$ESCAPE_HATCH"
  --boot-subdir "$BOOT_SUBDIR"
)
[[ -n "$ARTIFACT_DIR" ]] && PACK_ARGS+=(--artifact-dir "$ARTIFACT_DIR")
[[ -n "$KEXEC_MODULE" ]] && PACK_ARGS+=(--kexec-module "$KEXEC_MODULE")
[[ -n "$KERNEL_PATH" ]] && PACK_ARGS+=(--kernel "$KERNEL_PATH")
[[ -n "$DTB_PATH" ]] && PACK_ARGS+=(--dtb "$DTB_PATH")
[[ -n "$INITRAMFS_PATH" ]] && PACK_ARGS+=(--initramfs "$INITRAMFS_PATH")
[[ "$NO_INITRAMFS" -eq 1 ]] && PACK_ARGS+=(--no-initramfs)
[[ -n "$CMDLINE" ]] && PACK_ARGS+=(--cmdline "$CMDLINE")

# Pre-validate --cmdline and --carrier-bin upfront (fail closed before mutating anything!)
if [[ -n "$CMDLINE" ]]; then
  python3 - "$BUILDER_PY" "$CMDLINE" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.verify_no_internal_flash_text(sys.argv[2], "--cmdline")
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi

if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
  python3 - "$BUILDER_PY" "$CARRIER_BIN" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    desc = mod.verify_armv7_static_carrier_elf(pathlib.Path(sys.argv[2]))
    print(f"  [OK] carrier binary verified: {desc}")
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi

# ── Mode 2: --target-dir (Direct to mounted FAT32 CMUBOOT dir) ───────────────
if [[ -n "$TARGET_DIR" ]]; then
  validate_safe_target_dir "$TARGET_DIR"
  TARGET_STRIPPED="$TARGET_DIR"
  while [[ "$TARGET_STRIPPED" != "/" && "$TARGET_STRIPPED" == */ ]]; do
    TARGET_STRIPPED="${TARGET_STRIPPED%/}"
  done
  TARGET_DIR="$TARGET_STRIPPED"

  # Reject pre-existing symlink at ${TARGET_DIR}/greenlight-boot BEFORE writing a single byte!
  if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
    python3 - "$BUILDER_PY" "$TARGET_DIR" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.check_carrier_dest_not_symlink(pathlib.Path(sys.argv[2]))
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
  fi

  # Pre-stage and validate EVERYTHING in a temp dir BEFORE touching live $TARGET_DIR!
  PRE_STAGE="$(mktemp -d -t gl-target-prestage.XXXXXX)"
  CLEANUP_DIRS+=("$PRE_STAGE")
  echo "=== Pre-staging & validating CMUBOOT payloads before writing to $TARGET_DIR ==="
  "$GREENLIGHT_BOOT_BIN" "${PACK_ARGS[@]}" --out-dir "$PRE_STAGE" >/dev/null
  python3 - "$BUILDER_PY" "${PRE_STAGE}/cmu-boot.toml" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    doc = mod.verify_no_internal_flash_refs(pathlib.Path(sys.argv[2]))
    mod.verify_kexec_mode_consistency(doc, pathlib.Path(sys.argv[2]))
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
  "$GREENLIGHT_BOOT_BIN" verify --boot-dir "$PRE_STAGE" >/dev/null
  run_boot_dir_dry_run_checks "$PRE_STAGE" 1
  if [[ "$NO_CARRIER_BIN" -eq 0 ]]; then
    run_boot_dir_artifact_hygiene "$PRE_STAGE" "$CARRIER_BIN" "$ROOTFS_A"
  else
    run_boot_dir_artifact_hygiene "$PRE_STAGE" "" "$ROOTFS_A"
  fi

  echo "=== Packing & Verifying Mounted CMUBOOT Directory: $TARGET_DIR ==="
  "$GREENLIGHT_BOOT_BIN" "${PACK_ARGS[@]}" --out-dir "$TARGET_DIR"

  if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
    python3 - "$BUILDER_PY" "$CARRIER_BIN" "$TARGET_DIR" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    desc = mod.atomic_install_carrier_bin(pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3]))
    print(f"  [OK] /greenlight-boot installed atomically: {desc}")
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
  fi

  # Re-verify directly on $TARGET_DIR (SHA-256, zero-flash, idle & FMVSS 111 Reverse dry-runs)
  "$GREENLIGHT_BOOT_BIN" verify --boot-dir "$TARGET_DIR"
  python3 - "$BUILDER_PY" "${TARGET_DIR}/cmu-boot.toml" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    doc = mod.verify_no_internal_flash_refs(pathlib.Path(sys.argv[2]))
    mod.verify_kexec_mode_consistency(doc, pathlib.Path(sys.argv[2]))
    print("  [OK] Zero internal-flash references & valid kexec_mode in cmu-boot.toml")
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
  run_boot_dir_dry_run_checks "$TARGET_DIR" 0
  echo "=== TARGET_DIR_PACK_OK: $TARGET_DIR ==="
  exit 0
fi

# ── Mode 3: --output-image (Loop-Free Sparse 4-Partition SD Image) ───────────
# Validate final output path BEFORE creating staging or temp files
python3 - "$BUILDER_PY" "$OUTPUT_IMAGE" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.check_safe_output_image_path(pathlib.Path(sys.argv[2]))
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY

STAGE_DIR="$(mktemp -d -t gl-cmuboot-stage.XXXXXX)"
CLEANUP_DIRS+=("$STAGE_DIR")

echo "=== [1/3] Packing verified CMUBOOT payload tree ==="
"$GREENLIGHT_BOOT_BIN" "${PACK_ARGS[@]}" --out-dir "$STAGE_DIR"

if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
  python3 - "$BUILDER_PY" "$CARRIER_BIN" "$STAGE_DIR" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.atomic_install_carrier_bin(pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3]))
except mod.ImageError as exc:
    print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi

if [[ "$NO_CARRIER_BIN" -eq 0 ]]; then
  run_boot_dir_artifact_hygiene "$STAGE_DIR" "$CARRIER_BIN" "$ROOTFS_A"
else
  run_boot_dir_artifact_hygiene "$STAGE_DIR" "" "$ROOTFS_A"
fi

# Allocate temp image in the SAME directory as $OUTPUT_IMAGE; publish ONLY after Step [3/3] passes!
TMP_IMAGE="$(python3 - "$OUTPUT_IMAGE" <<'PY'
import os, pathlib, sys, tempfile
out = pathlib.Path(sys.argv[1])
out.parent.mkdir(parents=True, exist_ok=True)
fd, tmp_name = tempfile.mkstemp(prefix=f".{out.name}.verify.", suffix=".tmp", dir=str(out.parent))
os.close(fd)
print(tmp_name)
PY
)"

echo "=== [2/3] Building loop-free sparse 4-partition SD image (staged temp) ==="
BUILD_ARGS=(
  build
  --boot-dir "$STAGE_DIR"
  --output "$TMP_IMAGE"
  --boot-mib "$BOOT_MIB"
  --sys-mib "$SYS_MIB"
  --data-mib "$DATA_MIB"
)
[[ -n "$ROOTFS_A" ]] && BUILD_ARGS+=(--rootfs-a "$ROOTFS_A")
[[ -n "$DATA_DIR" ]] && BUILD_ARGS+=(--data-dir "$DATA_DIR")
python3 "$BUILDER_PY" "${BUILD_ARGS[@]}"

echo "=== [3/3] Running offline verification on staged SD image ==="
VERIFY_ARGS=(verify --image "$TMP_IMAGE" --greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
[[ "$RUN_FSCK" -eq 0 ]] && VERIFY_ARGS+=(--no-fsck)
python3 "$BUILDER_PY" "${VERIFY_ARGS[@]}"

# Atomically publish verified temp image into $OUTPUT_IMAGE + fsync parent directory
python3 - "$BUILDER_PY" "$TMP_IMAGE" "$OUTPUT_IMAGE" <<'PY'
import importlib.util, os, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
tmp_p = pathlib.Path(sys.argv[2])
out_p = pathlib.Path(sys.argv[3])
try:
    mod.check_safe_output_image_path(out_p)
    os.replace(tmp_p, out_p)
    dir_fd = os.open(out_p.parent, os.O_RDONLY)
    try:
        os.fsync(dir_fd)
    finally:
        os.close(dir_fd)
except Exception as exc:
    print(f"SD_IMAGE_ERROR: failed to atomically publish verified image: {exc}", file=sys.stderr)
    sys.exit(1)
PY
TMP_IMAGE=""

echo ""
echo "=== SD IMAGE READY & VERIFIED: $OUTPUT_IMAGE ==="
echo "Next — flash to a removable SD card (double-check your SD device node first!):"
echo "  macOS: diskutil list external physical && diskutil unmountDisk /dev/diskN && sudo dd if=\"$OUTPUT_IMAGE\" of=/dev/rdiskN bs=4m status=progress && diskutil eject /dev/diskN"
echo "  Linux: lsblk && sudo dd if=\"$OUTPUT_IMAGE\" of=/dev/sdX bs=4M conv=fsync status=progress && sync"
echo "Full installation, escape-hatch & pull-to-stock guide: docs/in-car-install.md"
