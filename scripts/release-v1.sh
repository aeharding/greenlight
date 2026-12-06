#!/usr/bin/env bash
# Greenlight OS — One-Command Verified v1.0.0 GA Release Packager
#
# Strict Public-vs-Local Blob Separation (GPL-3.0 Hygiene):
#   --public-release   Builds a 100% open-source, GitHub-Release-safe bundle containing ONLY:
#                        - Universal zero-serial FAT32 USB bootstrapper & uninstaller (.tar.gz + .zip)
#                          covering BOTH bone-stock 74.00.324A+ (MIT Kenatia jci-autoupdate + .up)
#                          and pre-59.00.502 (tweaks.sh)
#                        - Guided v70/legacy serial bootstrapper bundle (.tar.gz + .zip)
#                        - Static ARMv7 musl `greenlight-boot` carrier binary (Linux 3.0.35 ABI verified)
#                        - Host SD-card packing toolkit (`pack-sd-card.sh`, `sd_image_builder.py`,
#                          `scripts/bootstrap/*`, `docs/in-car-install.md`, `docs/boot-spec.md`,
#                          `LICENSE`, `NOTICE`, `LICENSES/MIT-Kenatia.txt`)
#                        - `RELEASE-MANIFEST.json` + cryptographic `SHA256SUMS`
#                      FAILS CLOSED if any proprietary firmware blob (wl128x*, wl18xx*, TI*.bts,
#                      vpu_fw*, sdma*, catplay*, libMFi*, *.fw, *.bin), disk image (.img), kernel,
#                      initramfs, symlink, path traversal, or private lab string is detected anywhere
#                      in the output directory OR inside any archive!
#
#   --local-sd-bundle  Builds a local user-owned bundle (NEVER for public redistribution!) that adds
#                      a packed & offline-verified 4-partition sparse SD card `.img` (via
#                      `scripts/pack-sd-card.sh`) plus `LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt`.
#
#   --verify-only <DIR> Re-verifies an existing release bundle offline (defaults to strict
#                      `--public-release` hygiene rules unless `--local-sd-bundle` is explicitly passed).
#
# Usage:
#   ./scripts/release-v1.sh --public-release --version v1.0.0 --out-dir ./dist/release-v1.0.0 --build-carrier
#   ./scripts/release-v1.sh --local-sd-bundle --version v1.0.0 --artifact-dir ./dist --out-dir ./dist/local-v1.0.0
#   ./scripts/release-v1.sh --verify-only ./dist/release-v1.0.0 --public-release

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
HELPER_PY="${SCRIPT_DIR}/release_bundle.py"
BUILDER_PY="${SCRIPT_DIR}/sd_image_builder.py"
PACKER_SH="${SCRIPT_DIR}/pack-sd-card.sh"
USB_BUILDER_SH="${SCRIPT_DIR}/bootstrap/build-usb-bootstrapper.sh"
SERIAL_TOOL_SH="${SCRIPT_DIR}/bootstrap/serial-install.sh"
SAFETY_GATE_SH="${SCRIPT_DIR}/check-safety-invariants.sh"

MODE=""
VERIFY_ONLY=""
VERSION="v1.0.0"
OUT_DIR=""
FORCE=0
SKIP_REPO_GATE=0
RUN_FSCK=1

CARRIER_BIN=""
BUILD_CARRIER=0
GREENLIGHT_BOOT_BIN="${GREENLIGHT_BOOT_BIN:-}"

# Local-SD-bundle-only options (strictly rejected in --public-release mode!)
ARTIFACT_DIR=""
KEXEC_MODULE=""
KERNEL_PATH=""
DTB_PATH=""
INITRAMFS_PATH=""
KEXEC_MODE="auto"
CMDLINE=""
BOOT_MIB="256"
SYS_MIB="1024"
DATA_MIB="512"
ROOTFS_A=""
DATA_DIR=""

CLEANUP_DIRS=()
cleanup_all() {
  local d
  for d in "${CLEANUP_DIRS[@]+"${CLEANUP_DIRS[@]}"}"; do
    [[ -n "$d" ]] && rm -rf -- "$d"
  done
}
trap cleanup_all EXIT

usage() {
  cat <<EOF
Usage:
  $(basename "$0") --public-release --out-dir <DIR> [--version <VER>] [--carrier-bin <BIN> | --build-carrier]
  $(basename "$0") --local-sd-bundle --artifact-dir <DIR> --out-dir <DIR> [--version <VER>] [SD OPTIONS]
  $(basename "$0") --verify-only <DIR> [--public-release | --local-sd-bundle] [--no-fsck]

Release modes (choose one):
  --public-release              Build a 100% GPL-3.0 open-source GitHub Release bundle; FAILS CLOSED
                                on any proprietary firmware blob, SD .img, or private/lab leak.
  --local-sd-bundle             Build a local user-owned bundle including a verified 4-partition SD .img
                                and a mandatory LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt guard marker.
  --verify-only <DIR>           Offline verification of an existing release directory (defaults to strict
                                --public-release rules unless --local-sd-bundle is explicitly passed).

Common options:
  --version <VER>               Release version tag (default: $VERSION; [A-Za-z0-9._-])
  --out-dir <DIR>               Destination release directory (must be empty unless --force)
  --force                       Allow publishing into a non-empty --out-dir (never follows symlinks)
  --carrier-bin <BIN>           Prebuilt static ARMv7 musl greenlight-boot binary
  --build-carrier               Cross-compile armv7-unknown-linux-musleabihf greenlight-boot binary
  --greenlight-boot-bin <BIN>   Host greenlight-boot binary (for --local-sd-bundle packing/verification)
  --no-fsck                     Skip external fsck_msdos/fsck.fat/e2fsck during local SD .img verify
  --skip-repo-gate              Skip preflight check-safety-invariants.sh --strict (for offline test fixtures)
  -h, --help                    Show this help message

Local-only SD image options (STRICTLY REJECTED with --public-release):
  --artifact-dir <DIR>          Build artifact directory for scripts/pack-sd-card.sh
  --kexec-module <PATH>         Explicit oc_kexec_jump*.ko path
  --kernel <PATH>               Explicit zImage* path
  --dtb <PATH>                  Explicit *.dtb path
  --initramfs <PATH>            Explicit initramfs*.cpio.{xz,gz} path
  --kexec-mode <auto|staged|embedded>  Kexec handoff mode (default: $KEXEC_MODE)
  --cmdline <STR>               Optional kernel cmdline override
  --boot-mib <N>                p1 FAT32 CMUBOOT size in MiB (default: $BOOT_MIB)
  --sys-mib <N>                 p2/p3 ext4 size in MiB each (default: $SYS_MIB)
  --data-mib <N>                p4 ext4 GL_DATA size in MiB (default: $DATA_MIB)
  --rootfs-a <DIR>              Optional p2 GL_SYS_A directory
  --data-dir <DIR>              Optional p4 GL_DATA directory
EOF
}

need_val() {
  if [[ $# -lt 2 || -z "${2:-}" ]]; then
    echo "error: option $1 requires a value" >&2
    exit 2
  fi
}

LOCAL_SD_ARGS_USED=0
set_mode() {
  local want="$1"
  if [[ -n "$MODE" && "$MODE" != "$want" ]]; then
    echo "error: --public-release and --local-sd-bundle are mutually exclusive" >&2
    exit 2
  fi
  MODE="$want"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --public-release) set_mode "public-release"; shift ;;
    --local-sd-bundle) set_mode "local-sd-bundle"; shift ;;
    --verify-only) need_val "$@"; VERIFY_ONLY="$2"; shift 2 ;;
    --version) need_val "$@"; VERSION="$2"; shift 2 ;;
    --out-dir) need_val "$@"; OUT_DIR="$2"; shift 2 ;;
    --force) FORCE=1; shift ;;
    --carrier-bin) need_val "$@"; CARRIER_BIN="$2"; shift 2 ;;
    --build-carrier) BUILD_CARRIER=1; shift ;;
    --greenlight-boot-bin) need_val "$@"; GREENLIGHT_BOOT_BIN="$2"; shift 2 ;;
    --no-fsck) RUN_FSCK=0; shift ;;
    --skip-repo-gate) SKIP_REPO_GATE=1; shift ;;
    --artifact-dir) need_val "$@"; ARTIFACT_DIR="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --kexec-module) need_val "$@"; KEXEC_MODULE="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --kernel) need_val "$@"; KERNEL_PATH="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --dtb) need_val "$@"; DTB_PATH="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --initramfs) need_val "$@"; INITRAMFS_PATH="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --kexec-mode) need_val "$@"; KEXEC_MODE="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --cmdline) need_val "$@"; CMDLINE="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --boot-mib) need_val "$@"; BOOT_MIB="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --sys-mib) need_val "$@"; SYS_MIB="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --data-mib) need_val "$@"; DATA_MIB="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --rootfs-a) need_val "$@"; ROOTFS_A="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    --data-dir) need_val "$@"; DATA_DIR="$2"; LOCAL_SD_ARGS_USED=1; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown argument '$1' (try --help)" >&2; exit 2 ;;
  esac
done

if ! command -v python3 >/dev/null 2>&1; then
  echo "error: python3 is required" >&2
  exit 1
fi

# ── Mode 1: --verify-only ────────────────────────────────────────────────────
if [[ -n "$VERIFY_ONLY" ]]; then
  VERIFY_MODE="${MODE:-public-release}"
  echo "=== Verifying Greenlight OS Release Bundle ($VERIFY_MODE): $VERIFY_ONLY ==="
  SAFE_VERIFY_DIR="$(python3 -B "$HELPER_PY" check-dir --dir "$VERIFY_ONLY" --must-exist)"
  python3 -B "$HELPER_PY" verify --dir "$SAFE_VERIFY_DIR" --mode "$VERIFY_MODE"
  if [[ "$VERIFY_MODE" == "local-sd-bundle" ]]; then
    IMG_FILE="$(python3 - "$SAFE_VERIFY_DIR" <<'PY'
import json, pathlib, sys
m = json.loads((pathlib.Path(sys.argv[1]) / "RELEASE-MANIFEST.json").read_text(encoding="utf-8"))
print(pathlib.Path(sys.argv[1]) / f"greenlight-sd-{m['version']}.img")
PY
)"
    SD_VER_ARGS=(--verify-only "$IMG_FILE")
    [[ -n "$GREENLIGHT_BOOT_BIN" ]] && SD_VER_ARGS+=(--greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
    [[ "$RUN_FSCK" -eq 0 ]] && SD_VER_ARGS+=(--no-fsck)
    "$PACKER_SH" "${SD_VER_ARGS[@]}"
  fi
  exit 0
fi

# ── Validate build mode & fail-closed public-vs-local separation ─────────────
if [[ -z "$MODE" ]]; then
  echo "error: explicitly specify --public-release, --local-sd-bundle, or --verify-only <DIR> (try --help)" >&2
  exit 2
fi
if [[ -z "$OUT_DIR" ]]; then
  echo "error: --out-dir <DIR> is required" >&2
  exit 2
fi
if [[ "$MODE" == "public-release" && "$LOCAL_SD_ARGS_USED" -eq 1 ]]; then
  echo "RELEASE_ERROR: local SD image payload options (--artifact-dir, --kernel, --rootfs-a, etc.) are strictly forbidden with --public-release (use --local-sd-bundle for local user-blob builds)" >&2
  exit 1
fi
if [[ "$MODE" == "local-sd-bundle" && -z "$ARTIFACT_DIR" && ( -z "$KEXEC_MODULE" || -z "$KERNEL_PATH" || -z "$DTB_PATH" || -z "$INITRAMFS_PATH" ) ]]; then
  echo "error: --local-sd-bundle requires --artifact-dir <DIR> (or all four of --kexec-module, --kernel, --dtb, --initramfs)" >&2
  exit 2
fi

# P2-2: Validate version, safe --out-dir, AND non-empty / force-entry safety BEFORE doing any build work!
python3 -B - "$HELPER_PY" "$VERSION" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("release_bundle", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    mod.validate_version(sys.argv[2])
except mod.ReleaseError as exc:
    print(f"RELEASE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY
CHECK_DIR_ARGS=(check-dir --dir "$OUT_DIR")
if [[ "$FORCE" -eq 1 ]]; then
  CHECK_DIR_ARGS+=(--validate-force-entries)
else
  CHECK_DIR_ARGS+=(--require-empty)
fi
SAFE_OUT_DIR="$(python3 -B "$HELPER_PY" "${CHECK_DIR_ARGS[@]}")"

if [[ "$SKIP_REPO_GATE" -eq 0 ]]; then
  echo "=== [1/5] Running repository safety & licensing gate (check-safety-invariants.sh --strict) ==="
  "$SAFETY_GATE_SH" --strict >/dev/null
  echo "  [OK] Repository passed 7/7 strict safety & licensing invariants"
else
  echo "=== [1/5] Repository gate skipped (--skip-repo-gate); release hygiene gate remains enforced ==="
fi

# ── Resolve & verify static ARMv7 musl greenlight-boot carrier binary ────────
echo "=== [2/5] Resolving & verifying static ARMv7 musl greenlight-boot carrier binary ==="
CARGO_OUT_DIR="${CARGO_TARGET_DIR:-${REPO_DIR}/target}"
if [[ "$BUILD_CARRIER" -eq 1 ]]; then
  if ! command -v cargo >/dev/null 2>&1; then
    if [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
      export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
    elif [[ -x "${HOME}/.cargo/bin/cargo" ]]; then
      export PATH="${HOME}/.cargo/bin:${PATH}"
    else
      echo "error: cargo not found for --build-carrier" >&2
      exit 1
    fi
  fi
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" --release --target armv7-unknown-linux-musleabihf -p greenlight-boot
  CARRIER_BIN="${CARGO_OUT_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
elif [[ -z "$CARRIER_BIN" ]]; then
  DEFAULT_CARRIER="${CARGO_OUT_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
  if [[ -f "$DEFAULT_CARRIER" ]]; then
    # P2-1: Never silently ship a stale prebuilt ARMv7 carrier binary older than crates/greenlight-boot!
    STALE_CARRIER_SRC="$(find "${REPO_DIR}/crates/greenlight-boot/Cargo.toml" "${REPO_DIR}/crates/greenlight-boot/src" -type f -newer "$DEFAULT_CARRIER" 2>/dev/null | head -n 1 || true)"
    if [[ -n "$STALE_CARRIER_SRC" ]]; then
      echo "RELEASE_ERROR: prebuilt ARMv7 carrier binary ($DEFAULT_CARRIER) is older than ${STALE_CARRIER_SRC#${REPO_DIR}/}; pass --build-carrier or rebuild armv7-unknown-linux-musleabihf greenlight-boot" >&2
      exit 1
    fi
    CARRIER_BIN="$DEFAULT_CARRIER"
  else
    echo "RELEASE_ERROR: missing static ARMv7 musl greenlight-boot carrier binary ($DEFAULT_CARRIER); pass --build-carrier or --carrier-bin <BIN>" >&2
    exit 1
  fi
fi

python3 -B - "$BUILDER_PY" "$CARRIER_BIN" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
try:
    desc = mod.verify_armv7_static_carrier_elf(pathlib.Path(sys.argv[2]))
    print(f"  [OK] static ARMv7 carrier verified: {desc}")
except mod.ImageError as exc:
    print(f"RELEASE_ERROR: {exc}", file=sys.stderr)
    sys.exit(1)
PY

# ── Stage all release deliverables into isolated temp directory ──────────────
WORK_DIR="$(mktemp -d -t gl-release-work.XXXXXX)"
CLEANUP_DIRS+=("$WORK_DIR")
STAGE_DIR="${WORK_DIR}/release-stage"
mkdir -p "$STAGE_DIR"

echo "=== [3/5] Staging reproducible open-source release bundles ($MODE, $VERSION) ==="

# 3a. Pre-59.00.502 FAT32 USB bootstrapper (install mode)
USB_INST_DIR="${WORK_DIR}/usb-install"
mkdir -p "$USB_INST_DIR"
sh "$USB_BUILDER_SH" --out-dir "$USB_INST_DIR" >/dev/null
python3 -B "$HELPER_PY" archive \
  --src-dir "$USB_INST_DIR" \
  --prefix "greenlight-usb-bootstrapper-${VERSION}" \
  --tar-gz "${STAGE_DIR}/greenlight-usb-bootstrapper-${VERSION}.tar.gz" \
  --zip "${STAGE_DIR}/greenlight-usb-bootstrapper-${VERSION}.zip"
echo "  [OK] greenlight-usb-bootstrapper-${VERSION}.{tar.gz,zip}"

# 3b. Pre-59.00.502 FAT32 USB uninstaller (one-step plug-and-play uninstall mode)
USB_UNINST_DIR="${WORK_DIR}/usb-uninstall"
mkdir -p "$USB_UNINST_DIR"
sh "$USB_BUILDER_SH" --out-dir "$USB_UNINST_DIR" --uninstall-mode >/dev/null
python3 -B "$HELPER_PY" archive \
  --src-dir "$USB_UNINST_DIR" \
  --prefix "greenlight-usb-uninstaller-${VERSION}" \
  --tar-gz "${STAGE_DIR}/greenlight-usb-uninstaller-${VERSION}.tar.gz" \
  --zip "${STAGE_DIR}/greenlight-usb-uninstaller-${VERSION}.zip"
echo "  [OK] greenlight-usb-uninstaller-${VERSION}.{tar.gz,zip}"

# 3c. Guided v70/v74 serial bootstrap bundle + deterministic offline guide (zero host temp paths)
SERIAL_DIR="${WORK_DIR}/serial-bootstrap"
mkdir -p "$SERIAL_DIR"
sh "$SERIAL_TOOL_SH" --stage-usb "$SERIAL_DIR" --print-only >/dev/null
sh "$SERIAL_TOOL_SH" --print-only > "${SERIAL_DIR}/SERIAL-INSTALL-GUIDE.txt"
python3 -B "$HELPER_PY" archive \
  --src-dir "$SERIAL_DIR" \
  --prefix "greenlight-serial-bootstrap-${VERSION}" \
  --tar-gz "${STAGE_DIR}/greenlight-serial-bootstrap-${VERSION}.tar.gz" \
  --zip "${STAGE_DIR}/greenlight-serial-bootstrap-${VERSION}.zip"
echo "  [OK] greenlight-serial-bootstrap-${VERSION}.{tar.gz,zip}"

# 3d. Host SD-card packing toolkit (pack-sd-card.sh, sd_image_builder.py, bootstrap/, docs/, LICENSE, NOTICE)
PACKER_STAGE="${WORK_DIR}/sd-packer-toolkit"
mkdir -p "${PACKER_STAGE}/scripts/bootstrap" "${PACKER_STAGE}/docs" "${PACKER_STAGE}/LICENSES"
cp -f "${REPO_DIR}/scripts/pack-sd-card.sh" "${PACKER_STAGE}/scripts/pack-sd-card.sh"
cp -f "${REPO_DIR}/scripts/sd_image_builder.py" "${PACKER_STAGE}/scripts/sd_image_builder.py"
chmod 755 "${PACKER_STAGE}/scripts/pack-sd-card.sh" "${PACKER_STAGE}/scripts/sd_image_builder.py"
for f in greenlight-bootstrap.sh greenlight-bootstrap-hook.sh build-usb-bootstrapper.sh serial-install.sh; do
  cp -f "${REPO_DIR}/scripts/bootstrap/${f}" "${PACKER_STAGE}/scripts/bootstrap/${f}"
  chmod 755 "${PACKER_STAGE}/scripts/bootstrap/${f}"
done
cp -f "${REPO_DIR}/docs/in-car-install.md" "${PACKER_STAGE}/docs/in-car-install.md"
cp -f "${REPO_DIR}/docs/boot-spec.md" "${PACKER_STAGE}/docs/boot-spec.md"
cp -f "${REPO_DIR}/LICENSE" "${PACKER_STAGE}/LICENSE"
cp -f "${REPO_DIR}/NOTICE" "${PACKER_STAGE}/NOTICE"
cp -f "${REPO_DIR}/LICENSES/MIT-Kenatia.txt" "${PACKER_STAGE}/LICENSES/MIT-Kenatia.txt"
[[ -f "${REPO_DIR}/CHANGELOG.md" ]] && cp -f "${REPO_DIR}/CHANGELOG.md" "${PACKER_STAGE}/CHANGELOG.md"
python3 -B "$HELPER_PY" archive \
  --src-dir "$PACKER_STAGE" \
  --prefix "greenlight-sd-packer-${VERSION}" \
  --tar-gz "${STAGE_DIR}/greenlight-sd-packer-${VERSION}.tar.gz" \
  --zip "${STAGE_DIR}/greenlight-sd-packer-${VERSION}.zip"
echo "  [OK] greenlight-sd-packer-${VERSION}.{tar.gz,zip}"

# 3e. Static ARMv7 musl greenlight-boot carrier binary
CARRIER_OUT="${STAGE_DIR}/greenlight-boot-armv7-musl-${VERSION}"
cp -f "$CARRIER_BIN" "$CARRIER_OUT"
chmod 755 "$CARRIER_OUT"
echo "  [OK] greenlight-boot-armv7-musl-${VERSION}"

# 3f. Local-only full SD card .img (ONLY in --local-sd-bundle mode!)
if [[ "$MODE" == "local-sd-bundle" ]]; then
  echo "  Packing local user-owned 4-partition sparse SD card image..."
  PACK_CMD=(
    "$PACKER_SH"
    --output-image "${STAGE_DIR}/greenlight-sd-${VERSION}.img"
    --carrier-bin "$CARRIER_BIN"
    --kexec-mode "$KEXEC_MODE"
    --boot-mib "$BOOT_MIB"
    --sys-mib "$SYS_MIB"
    --data-mib "$DATA_MIB"
  )
  [[ -n "$ARTIFACT_DIR" ]] && PACK_CMD+=(--artifact-dir "$ARTIFACT_DIR")
  [[ -n "$KEXEC_MODULE" ]] && PACK_CMD+=(--kexec-module "$KEXEC_MODULE")
  [[ -n "$KERNEL_PATH" ]] && PACK_CMD+=(--kernel "$KERNEL_PATH")
  [[ -n "$DTB_PATH" ]] && PACK_CMD+=(--dtb "$DTB_PATH")
  [[ -n "$INITRAMFS_PATH" ]] && PACK_CMD+=(--initramfs "$INITRAMFS_PATH")
  [[ -n "$CMDLINE" ]] && PACK_CMD+=(--cmdline "$CMDLINE")
  [[ -n "$ROOTFS_A" ]] && PACK_CMD+=(--rootfs-a "$ROOTFS_A")
  [[ -n "$DATA_DIR" ]] && PACK_CMD+=(--data-dir "$DATA_DIR")
  [[ -n "$GREENLIGHT_BOOT_BIN" ]] && PACK_CMD+=(--greenlight-boot-bin "$GREENLIGHT_BOOT_BIN")
  [[ "$RUN_FSCK" -eq 0 ]] && PACK_CMD+=(--no-fsck)
  "${PACK_CMD[@]}"

  cat > "${STAGE_DIR}/LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt" <<EOF
Greenlight OS Local User-Owned SD Card Bundle (${VERSION})
===========================================================

WARNING — DO NOT UPLOAD TO PUBLIC GITHUB RELEASES OR REDISTRIBUTE!

This directory was built in --local-sd-bundle mode and includes a runnable SD card
disk image (greenlight-sd-${VERSION}.img) that may contain hardware firmware blobs
extracted locally from your own vehicle hardware (e.g. NXP VPU/SDMA or TI WiLink
firmware). Those blobs are NOT redistributable under GPL-3.0.

To build a clean open-source bundle safe for public GitHub Releases, run:
  ./scripts/release-v1.sh --public-release --version ${VERSION} --out-dir <DIR>
EOF
  echo "  [OK] greenlight-sd-${VERSION}.img + LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt"
fi

# ── Finalize manifest + SHA256SUMS & run fail-closed offline verification ────
GIT_COMMIT="$(git -C "$REPO_DIR" rev-parse --short=12 HEAD 2>/dev/null || echo unknown)"
echo "=== [4/5] Generating RELEASE-MANIFEST.json & SHA256SUMS and running fail-closed audit ==="
python3 -B "$HELPER_PY" finalize \
  --stage-dir "$STAGE_DIR" \
  --mode "$MODE" \
  --version "$VERSION" \
  --git-commit "$GIT_COMMIT"
python3 -B "$HELPER_PY" verify --dir "$STAGE_DIR" --mode "$MODE"

# ── Atomically publish verified staged release into --out-dir ────────────────
echo "=== [5/5] Atomically publishing verified release bundle to $SAFE_OUT_DIR ==="
PUB_ARGS=(publish --stage-dir "$STAGE_DIR" --out-dir "$SAFE_OUT_DIR")
[[ "$FORCE" -eq 1 ]] && PUB_ARGS+=(--force)
python3 -B "$HELPER_PY" "${PUB_ARGS[@]}"

# Final verification directly against published directory
python3 -B "$HELPER_PY" verify --dir "$SAFE_OUT_DIR" --mode "$MODE"

echo ""
echo "=== GREENLIGHT RELEASE READY ($MODE, $VERSION): $SAFE_OUT_DIR ==="
cat "${SAFE_OUT_DIR}/SHA256SUMS"
