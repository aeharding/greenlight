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
KEXEC_MODE="auto"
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
  --initramfs <PATH>            Explicit path to initramfs*.cpio.{xz,gz}
  --kexec-mode <auto|staged|embedded>
                                Kexec handoff mode (default: auto -> staged for oc_kexec_jump*.ko,
                                DDR3 stager supporting up to 64 MiB payloads)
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
  auto|staged|embedded) ;;
  *)
    echo "error: invalid --kexec-mode '$KEXEC_MODE' (expected auto|staged|embedded)" >&2
    exit 2
    ;;
esac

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
