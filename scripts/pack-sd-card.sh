#!/usr/bin/env bash
# Greenlight OS — One-Command Verified SD-Card Image Builder & Target Packer (#25)
#
# Builds and verifies a pull-SD-to-stock 4-partition SD card image per `docs/boot-spec.md`
# completely loop-free and unprivileged (macOS, Linux, Docker, CI):
#   p1  FAT32  CMUBOOT   (256 MiB default) — cmu-boot.toml, cmu-boot.state, greenlight-boot, boot/*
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
KEXEC_MODE=""
BOOT_SUBDIR="boot"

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

usage() {
  cat <<EOF
Usage:
  $(basename "$0") --artifact-dir <DIR> --output-image <FILE.img> [OPTIONS]
  $(basename "$0") --artifact-dir <DIR> --target-dir <MOUNTED_CMUBOOT_DIR> [OPTIONS]
  $(basename "$0") --verify-only <FILE.img> [--greenlight-boot-bin <BIN>] [--no-fsck]

Target modes (choose exactly one):
  --output-image <FILE.img>     Build sparse loop-free 4-partition SD image + offline verify.
  --target-dir <DIR>            Pack directly into an existing mounted FAT32 CMUBOOT directory
                                (with strict Zero-Brick host/mount safety guards).
  --verify-only <FILE.img>      Run full offline verification against an existing .img file.

Payload options:
  --artifact-dir <DIR>          Auto-discover oc_kexec*.ko, zImage*, *.dtb, initramfs*.cpio.{gz,xz}
  --kexec-module <PATH>         Explicit path to oc_kexec*.ko (e.g. oc_kexec_jump-hw11.ko)
  --kernel <PATH>               Explicit path to zImage*
  --dtb <PATH>                  Explicit path to *.dtb
  --initramfs <PATH>            Explicit path to initramfs*.cpio.{gz,xz}
  --kexec-mode <auto|staged|embedded>  Optional kexec_mode passed through if supported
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
  --no-fsck                     Skip external fsck_msdos/e2fsck checks during verification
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
    --kexec-mode) need_val "$@"; KEXEC_MODE="$2"; shift 2 ;;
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

resolve_host_greenlight_boot() {
  if [[ -n "$GREENLIGHT_BOOT_BIN" ]]; then
    if [[ ! -x "$GREENLIGHT_BOOT_BIN" ]]; then
      echo "error: --greenlight-boot-bin is not executable: $GREENLIGHT_BOOT_BIN" >&2
      exit 1
    fi
    return 0
  fi
  for cand in \
    "${REPO_DIR}/target/release/greenlight-boot" \
    "${REPO_DIR}/target/debug/greenlight-boot"; do
    if [[ -x "$cand" ]]; then
      GREENLIGHT_BOOT_BIN="$cand"
      return 0
    fi
  done
  if ! command -v cargo >/dev/null 2>&1; then
    if [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
      export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
    else
      echo "error: cargo not found and no prebuilt --greenlight-boot-bin provided" >&2
      exit 1
    fi
  fi
  echo "Building host greenlight-boot CLI..."
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" -p greenlight-boot --quiet
  GREENLIGHT_BOOT_BIN="${REPO_DIR}/target/debug/greenlight-boot"
}

validate_safe_target_dir() {
  local raw="$1"
  if [[ -L "$raw" ]]; then
    echo "ZERO-BRICK ERROR: --target-dir must not be a symlink: $raw" >&2
    exit 1
  fi
  if [[ ! -d "$raw" ]]; then
    echo "error: --target-dir does not exist or is not a directory: $raw" >&2
    exit 1
  fi
  local canon
  canon="$(cd "$raw" && pwd -P)"
  case "$canon" in
    /|/System|/System/*|/Library|/Library/*|/Applications|/Applications/*|/Users|/etc|/etc/*|/usr|/usr/*|/bin|/bin/*|/sbin|/sbin/*|/var|/lib|/lib/*|/boot|/boot/*|/jci|/jci/*|/proc|/proc/*|/sys|/sys/*|/dev|/dev/*|/tmp/mnt/data_persist|/tmp/mnt/data_persist/*)
      echo "ZERO-BRICK ERROR: refusing to pack into protected OS/internal path: $canon" >&2
      exit 1
      ;;
  esac

  # On Linux, verify the target mount is NOT backed by internal flash/eMMC/NOR/NAND!
  if [[ -r /proc/mounts ]]; then
    python3 - "$canon" <<'PY'
import os, sys
target = os.path.realpath(sys.argv[1]).rstrip("/") or "/"
best_mp, best_dev = "", ""
with open("/proc/mounts", "r", encoding="utf-8", errors="replace") as f:
    for line in f:
        parts = line.split()
        if len(parts) < 3:
            continue
        dev, mp = parts[0], parts[1].replace("\\040", " ").rstrip("/") or "/"
        if target == mp or (mp == "/" and target.startswith("/")) or target.startswith(mp + "/"):
            if len(mp) >= len(best_mp):
                best_mp, best_dev = mp, dev
forbidden_dev = ("/dev/mtd", "/dev/ubi", "/dev/ffx")
if any(best_dev.startswith(p) for p in forbidden_dev):
    print(f"ZERO-BRICK ERROR: target {target} is backed by internal flash device {best_dev}!", file=sys.stderr)
    sys.exit(1)
if best_dev.startswith("/dev/"):
    real_dev = os.path.realpath(best_dev)
    base = os.path.basename(real_dev)
    if base.startswith("mmcblk") or base.startswith("nvme"):
        base_blk = base.split("p", 1)[0]
    else:
        base_blk = base.rstrip("0123456789")
    sys_blk = f"/sys/block/{base_blk}"
    if os.path.exists(sys_blk):
        sys_real = os.path.realpath(sys_blk)
        for bad in ("2198000", "usdhc3", "219c000", "usdhc4", "00112000", "112000.nand", "112000.gpmi", "gpmi", "2008000", "ecspi1", "21bc000", "ocotp"):
            if bad in sys_real.lower():
                print(f"ZERO-BRICK ERROR: target {target} resolves to forbidden internal controller ({sys_real})!", file=sys.stderr)
                sys.exit(1)
PY
  fi
}

resolve_host_greenlight_boot

# ── Mode 1: --verify-only ────────────────────────────────────────────────────
if [[ -n "$VERIFY_ONLY" ]]; then
  echo "=== Verifying SD Card Image: $VERIFY_ONLY ==="
  VERIFY_ARGS=(verify --image "$VERIFY_ONLY" --greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
  [[ "$RUN_FSCK" -eq 0 ]] && VERIFY_ARGS+=(--no-fsck)
  python3 "$BUILDER_PY" "${VERIFY_ARGS[@]}"
  exit 0
fi

# ── Resolve optional ARMv7 static carrier binary ─────────────────────────────
if [[ "$BUILD_CARRIER" -eq 1 && "$NO_CARRIER_BIN" -eq 0 ]]; then
  if ! command -v cargo >/dev/null 2>&1 && [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
    export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
  fi
  echo "Building static ARMv7 musl carrier greenlight-boot (Linux 3.0.35 compatible)..."
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" --release --target armv7-unknown-linux-musleabihf -p greenlight-boot
  CARRIER_BIN="${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot"
elif [[ -z "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
  DEFAULT_CARRIER="${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot"
  if [[ -f "$DEFAULT_CARRIER" ]]; then
    CARRIER_BIN="$DEFAULT_CARRIER"
  fi
fi

# Build greenlight-boot pack argument array
PACK_ARGS=(
  pack
  --name "$OS_NAME"
  --board "$BOARD_ID"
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
[[ -n "$CMDLINE" ]] && PACK_ARGS+=(--cmdline "$CMDLINE")
if [[ -n "$KEXEC_MODE" ]]; then
  if "$GREENLIGHT_BOOT_BIN" --help 2>&1 | grep -q -- "--kexec-mode"; then
    PACK_ARGS+=(--kexec-mode "$KEXEC_MODE")
  else
    echo "error: --kexec-mode requires greenlight-boot with decoupled stager support (#18)" >&2
    exit 1
  fi
fi

# ── Mode 2: --target-dir (Direct to mounted FAT32 CMUBOOT dir) ───────────────
if [[ -n "$TARGET_DIR" ]]; then
  validate_safe_target_dir "$TARGET_DIR"
  echo "=== Packing & Verifying Mounted CMUBOOT Directory: $TARGET_DIR ==="
  "$GREENLIGHT_BOOT_BIN" "${PACK_ARGS[@]}" --out-dir "$TARGET_DIR"

  if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
    python3 - "$BUILDER_PY" "$CARRIER_BIN" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
desc = mod.verify_armv7_static_carrier_elf(pathlib.Path(sys.argv[2]))
print(f"  [OK] carrier binary verified: {desc}")
PY
    cp -f "$CARRIER_BIN" "${TARGET_DIR}/greenlight-boot"
    chmod 0755 "${TARGET_DIR}/greenlight-boot" 2>/dev/null || true
  fi

  # Run verify + zero-flash check + simulated idle/reverse dry-run on target dir
  "$GREENLIGHT_BOOT_BIN" verify --boot-dir "$TARGET_DIR"
  python3 - "$BUILDER_PY" "${TARGET_DIR}/cmu-boot.toml" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
mod.verify_no_internal_flash_refs(pathlib.Path(sys.argv[2]))
print("  [OK] Zero internal-flash references in cmu-boot.toml")
PY
  TMP_GPIO="$(mktemp -t gl-sim-gpio.XXXXXX)"
  trap 'rm -f "$TMP_GPIO"' EXIT
  printf '1\n' > "$TMP_GPIO"
  "$GREENLIGHT_BOOT_BIN" dry-run --boot-dir "$TARGET_DIR" --reverse-gpio "$TMP_GPIO"
  echo "=== TARGET_DIR_PACK_OK: $TARGET_DIR ==="
  exit 0
fi

# ── Mode 3: --output-image (Loop-Free Sparse 4-Partition SD Image) ───────────
STAGE_DIR="$(mktemp -d -t gl-cmuboot-stage.XXXXXX)"
trap 'rm -rf "$STAGE_DIR"' EXIT

echo "=== [1/3] Packing verified CMUBOOT payload tree ==="
"$GREENLIGHT_BOOT_BIN" "${PACK_ARGS[@]}" --out-dir "$STAGE_DIR"

if [[ -n "$CARRIER_BIN" && "$NO_CARRIER_BIN" -eq 0 ]]; then
  cp -f "$CARRIER_BIN" "${STAGE_DIR}/greenlight-boot"
  chmod 0755 "${STAGE_DIR}/greenlight-boot"
fi

echo "=== [2/3] Building loop-free sparse 4-partition SD image ==="
BUILD_ARGS=(
  build
  --boot-dir "$STAGE_DIR"
  --output "$OUTPUT_IMAGE"
  --boot-mib "$BOOT_MIB"
  --sys-mib "$SYS_MIB"
  --data-mib "$DATA_MIB"
)
[[ -n "$ROOTFS_A" ]] && BUILD_ARGS+=(--rootfs-a "$ROOTFS_A")
[[ -n "$DATA_DIR" ]] && BUILD_ARGS+=(--data-dir "$DATA_DIR")
python3 "$BUILDER_PY" "${BUILD_ARGS[@]}"

echo "=== [3/3] Running offline verification on generated SD image ==="
VERIFY_ARGS=(verify --image "$OUTPUT_IMAGE" --greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
[[ "$RUN_FSCK" -eq 0 ]] && VERIFY_ARGS+=(--no-fsck)
python3 "$BUILDER_PY" "${VERIFY_ARGS[@]}"

echo ""
echo "=== SD IMAGE READY & VERIFIED: $OUTPUT_IMAGE ==="
echo "Next — flash to a removable SD card (double-check your SD device node first!):"
echo "  macOS: diskutil list && diskutil unmountDisk /dev/diskN && sudo dd if=\"$OUTPUT_IMAGE\" of=/dev/rdiskN bs=4m status=progress && diskutil eject /dev/diskN"
echo "  Linux: lsblk && sudo dd if=\"$OUTPUT_IMAGE\" of=/dev/sdX bs=4M conv=fsync status=progress && sync"
echo "Full installation, escape-hatch & pull-to-stock guide: docs/in-car-install.md"
