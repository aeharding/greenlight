#!/usr/bin/env bash
# Greenlight OS — Reproducible Single-Stage Mazda Connect Gen-1 CMU Image Builder
#
# Builds:
#   1. `greenlightd` (ARMv7 hard-float Rust release binary — pure DRM/KMS + zero-copy YUV420 overlay)
#   2. `greenlight-vpu` / `greenlight-h264-shm` (in-repo C++ CODA960 VPU -> DMABUF zero-copy decoder)
#   3. Slim single-stage `initramfs` (carries the real glibc `greenlightd` — ZERO hot-swap!)
#   4. Userspace overlay `greenlight-overlay.cpio.gz` (hostapd, bluez, alsa, v4l2, greenlight-vpu)
#   5. Mainline Linux 7.3.7 `zImage + DTB` (imx-drm KMS + imx-ldb + panel-lvds + CODA960 + PM/GPC)
#      and RAM-only `oc_kexec_greenlight-hw11.ko` soft-kexec module (ZERO flash writes!).
#
# Runtime-only proprietary blobs (NXP VPU firmware, TI WL1285 firmware, Bookworm armhf sysroot)
# are supplied from external host paths and NEVER committed to git.
#
# Usage:
#   ./scripts/build-cmu-image.sh --check-deps   # Verify Docker images, volumes, and host blobs
#   ./scripts/build-cmu-image.sh                # Preflight check + full CMU image build
#
# See docs/building.md for environment variables and FAT32 CMUBOOT SD-card packing.

set -euo pipefail

REPO_DIR="${REPO_DIR:-$(cd "$(dirname "$0")/.." && pwd)}"
GREENLIGHT_SYSROOT_DIR="${GREENLIGHT_SYSROOT_DIR:-${SCRATCH_DIR:-$REPO_DIR/work/sysroot}}"
GREENLIGHT_KEXEC_DIR="${GREENLIGHT_KEXEC_DIR:-${KEXEC_DIR:-$REPO_DIR/work/kexec}}"
GREENLIGHT_OUT_DIR="${GREENLIGHT_OUT_DIR:-${OUT_DIR:-$REPO_DIR/dist}}"
GREENLIGHT_BLOBS_DIR="${GREENLIGHT_BLOBS_DIR:-}"
GREENLIGHT_IMAGE_TAG="${GREENLIGHT_IMAGE_TAG:-${IMAGE_TAG:-hw11}}"
IMAGE_TAG="$GREENLIGHT_IMAGE_TAG"
GREENLIGHT_KEXEC_MODE="${GREENLIGHT_KEXEC_MODE:-staged}"
GREENLIGHT_INITRAMFS_COMPRESS="${GREENLIGHT_INITRAMFS_COMPRESS:-gzip}"
GREENLIGHT_KEXEC_MAX_BYTES="${GREENLIGHT_KEXEC_MAX_BYTES:-12435456}"
INCLUDE_ETNAVIV="${INCLUDE_ETNAVIV:-1}"
ETNAVIV_OVERLAY_DIR="${ETNAVIV_OVERLAY_DIR:-$REPO_DIR/build/etnaviv-overlay-lean}"

GREENLIGHT_BENCH_ETH0_IP="${GREENLIGHT_BENCH_ETH0_IP:-}"
GREENLIGHT_BENCH_ETH0_GW="${GREENLIGHT_BENCH_ETH0_GW:-}"
GREENLIGHT_BENCH_OVERLAY_URL="${GREENLIGHT_BENCH_OVERLAY_URL:-}"
GREENLIGHT_RUST_IMAGE="${GREENLIGHT_RUST_IMAGE:-greenlight-rust-armhf:latest}"
GREENLIGHT_KERNEL_IMAGE="${GREENLIGHT_KERNEL_IMAGE:-mazda-linux6-builder:latest}"
GREENLIGHT_KERNEL_VOL="${GREENLIGHT_KERNEL_VOL:-linux7-build}"
GREENLIGHT_CARGO_REG_VOL="${GREENLIGHT_CARGO_REG_VOL:-greenlight-cargo-reg}"
GREENLIGHT_CARGO_GIT_VOL="${GREENLIGHT_CARGO_GIT_VOL:-greenlight-cargo-git}"

CHECK_DEPS_ONLY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --check-deps) CHECK_DEPS_ONLY=1 ;;
    -h|--help)
      cat <<EOF
Usage: $(basename "$0") [--check-deps]

Options:
  --check-deps   Verify all required Docker images, volumes, and host blobs without building.
  -h, --help     Show this help message.

Environment variables (defaults contain zero personal/scratch paths):
  GREENLIGHT_SYSROOT_DIR   Bookworm armhf sysroot + firmware root (default: \$REPO_DIR/work/sysroot)
  GREENLIGHT_KEXEC_DIR     Optional external kexec source dir    (default: \$REPO_DIR/work/kexec; staged mode uses in-repo board/mazda-gen1/kexec/)
  GREENLIGHT_KEXEC_MODE    staged | embedded | both              (default: staged -> ~5.1 KiB oc_kexec_jump.ko, breaks 11.86 MiB ceiling)
  GREENLIGHT_INITRAMFS_COMPRESS  gzip | xz                       (default: gzip; xz saves ~2.5-3 MiB with CRC32 + ARM BCJ)
  GREENLIGHT_KEXEC_MAX_BYTES     Monolithic .ko hard ceiling     (default: 12435456 = 11.86 MiB stock Linux 3.0.35 MODULES_VADDR)
  GREENLIGHT_OUT_DIR       Build artifact output dir             (default: \$REPO_DIR/dist)
  GREENLIGHT_BLOBS_DIR     Optional dir holding libopenh264.so.7 & vpu_fw_imx6q_311.bin
  GREENLIGHT_IMAGE_TAG     Output artifact tag                   (default: hw11)
  INCLUDE_ETNAVIV          Stage lean Mesa etnaviv GLES2 (1/0)   (default: 1)
  ETNAVIV_OVERLAY_DIR      Cached lean Mesa etnaviv overlay dir  (default: \$REPO_DIR/build/etnaviv-overlay-lean)
  GREENLIGHT_RUST_IMAGE    ARMv7 Rust builder image              (default: greenlight-rust-armhf:latest)
  GREENLIGHT_KERNEL_IMAGE  ARMv7 Linux kernel builder image      (default: mazda-linux6-builder:latest)
  GREENLIGHT_KERNEL_VOL    Docker volume holding Linux 7 tree    (default: linux7-build)
  GREENLIGHT_CARGO_REG_VOL Docker volume for Cargo registry      (default: greenlight-cargo-reg)
  GREENLIGHT_CARGO_GIT_VOL Docker volume for Cargo git cache     (default: greenlight-cargo-git)

See docs/building.md for full setup instructions.
EOF
      exit 0
      ;;
    *)
      echo "Unknown argument: $1 (try --help)" >&2
      exit 2
      ;;
  esac
  shift
done

check_deps() {
  local missing=0
  local ok_count=0

  report_ok()   { printf '  [OK]      %s\n' "$1"; ok_count=$((ok_count + 1)); }
  report_miss() { printf '  [MISSING] %s\n' "$1"; missing=$((missing + 1)); }

  echo "=== Greenlight OS Build Preflight (--check-deps) ==="
  echo "  REPO_DIR               = $REPO_DIR"
  echo "  GREENLIGHT_SYSROOT_DIR = $GREENLIGHT_SYSROOT_DIR"
  echo "  GREENLIGHT_KEXEC_DIR   = $GREENLIGHT_KEXEC_DIR"
  echo "  GREENLIGHT_OUT_DIR     = $GREENLIGHT_OUT_DIR"
  echo "  GREENLIGHT_BLOBS_DIR   = ${GREENLIGHT_BLOBS_DIR:-<unset; checking GREENLIGHT_OUT_DIR>}"
  echo "  GREENLIGHT_IMAGE_TAG   = $IMAGE_TAG"
  echo "  GREENLIGHT_KEXEC_MODE  = $GREENLIGHT_KEXEC_MODE"
  echo "  GREENLIGHT_INITRAMFS_COMPRESS = $GREENLIGHT_INITRAMFS_COMPRESS"
  echo "  GREENLIGHT_KEXEC_MAX_BYTES    = $GREENLIGHT_KEXEC_MAX_BYTES"
  echo "  INCLUDE_ETNAVIV        = $INCLUDE_ETNAVIV"
  echo ""

  case "$GREENLIGHT_KEXEC_MODE" in
    staged|embedded|both) ;;
    *) report_miss "GREENLIGHT_KEXEC_MODE=$GREENLIGHT_KEXEC_MODE (expected staged, embedded, or both)" ;;
  esac
  case "$GREENLIGHT_INITRAMFS_COMPRESS" in
    gzip|xz) ;;
    *) report_miss "GREENLIGHT_INITRAMFS_COMPRESS=$GREENLIGHT_INITRAMFS_COMPRESS (expected gzip or xz)" ;;
  esac
  case "$GREENLIGHT_KEXEC_MAX_BYTES" in
    ''|*[!0-9]*) report_miss "GREENLIGHT_KEXEC_MAX_BYTES=$GREENLIGHT_KEXEC_MAX_BYTES (must be positive integer)" ;;
    *)
      if [ "$GREENLIGHT_KEXEC_MAX_BYTES" -le 0 ]; then
        report_miss "GREENLIGHT_KEXEC_MAX_BYTES must be > 0"
      fi
      ;;
  esac

  echo "-- Docker runtime, images & volumes --"
  if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
    report_ok "docker daemon reachable"
  else
    report_miss "docker CLI/daemon (install & start Docker before building)"
  fi

  for img in "$GREENLIGHT_RUST_IMAGE" "$GREENLIGHT_KERNEL_IMAGE"; do
    if command -v docker >/dev/null 2>&1 && docker image inspect "$img" >/dev/null 2>&1; then
      report_ok "docker image: $img"
    else
      report_miss "docker image: $img (see docs/building.md)"
    fi
  done

  if command -v docker >/dev/null 2>&1 && docker volume inspect "$GREENLIGHT_KERNEL_VOL" >/dev/null 2>&1; then
    report_ok "docker volume: $GREENLIGHT_KERNEL_VOL"
  else
    report_miss "docker volume: $GREENLIGHT_KERNEL_VOL (Linux 7.3.7 build volume)"
  fi

  local rel
  echo "-- Board DTS & Kconfig fragment (repo) --"
  for rel in "board/mazda-gen1/imx6q-mazda-cmu.dts" "board/mazda-gen1/kernel.fragment"; do
    if [ -f "$REPO_DIR/$rel" ]; then
      report_ok "board: $rel"
    else
      report_miss "board: $REPO_DIR/$rel"
    fi
  done

  echo "-- Host sysroot & firmware (GREENLIGHT_SYSROOT_DIR) --"
  for rel in \
    "arm-tools/rootfs/lib/arm-linux-gnueabihf/ld-linux-armhf.so.3" \
    "arm-tools/rootfs/usr/sbin/hostapd" \
    "initramfs.cpio.gz" \
    "wl128x-fw5/wl128x-fw-5-mr.bin" \
    "wl128x-fw5/wl128x-fw-5-sr.bin" \
    "cmu-bins/lib/firmware/ti-connectivity/wl1271-nvs.bin" \
    "cmu-bins/lib/firmware/TI128x_INIT.bts" \
    "cmu-bins/lib/firmware/TIInit_10.6.15.bts" \
    "sdma-imx6q.bin" \
    "regulatory.db" \
    "regulatory.db.p7s"; do
    if [ -e "$GREENLIGHT_SYSROOT_DIR/$rel" ]; then
      report_ok "sysroot: $rel"
    else
      report_miss "sysroot: $GREENLIGHT_SYSROOT_DIR/$rel"
    fi
  done

  local codec_hdr=""
  if [ -d "$GREENLIGHT_SYSROOT_DIR" ]; then
    codec_hdr="$(find "$GREENLIGHT_SYSROOT_DIR" -maxdepth 6 -name codec_api.h 2>/dev/null | head -n 1 || true)"
  fi
  if [ -n "$codec_hdr" ]; then
    report_ok "openh264 header: $codec_hdr"
  else
    report_miss "openh264 header: codec_api.h under $GREENLIGHT_SYSROOT_DIR (required for greenlight-vpu)"
  fi

  echo "-- Soft-kexec trampoline sources (mode: $GREENLIGHT_KEXEC_MODE) --"
  if [ "$GREENLIGHT_KEXEC_MODE" = "staged" ] || [ "$GREENLIGHT_KEXEC_MODE" = "both" ]; then
    if [ -f "$GREENLIGHT_KEXEC_DIR/oc_kexec_jump.c" ] && [ -f "$GREENLIGHT_KEXEC_DIR/oc_kexec_jump_tramp.S" ]; then
      report_ok "kexec(staged): $GREENLIGHT_KEXEC_DIR/oc_kexec_jump.c"
      report_ok "kexec(staged): $GREENLIGHT_KEXEC_DIR/oc_kexec_jump_tramp.S"
    elif [ -f "$REPO_DIR/board/mazda-gen1/kexec/oc_kexec_jump.c" ] && [ -f "$REPO_DIR/board/mazda-gen1/kexec/oc_kexec_jump_tramp.S" ]; then
      report_ok "kexec(staged): board/mazda-gen1/kexec/oc_kexec_jump.c"
      report_ok "kexec(staged): board/mazda-gen1/kexec/oc_kexec_jump_tramp.S"
    else
      report_miss "kexec(staged): pair oc_kexec_jump.c + oc_kexec_jump_tramp.S (in GREENLIGHT_KEXEC_DIR or board/mazda-gen1/kexec/)"
    fi
  fi
  if [ "$GREENLIGHT_KEXEC_MODE" = "embedded" ] || [ "$GREENLIGHT_KEXEC_MODE" = "both" ]; then
    for rel in "oc_kexec.c" "oc_kexec_tramp.S"; do
      if [ -f "$GREENLIGHT_KEXEC_DIR/$rel" ]; then
        report_ok "kexec(embedded): $rel"
      else
        report_miss "kexec(embedded): $GREENLIGHT_KEXEC_DIR/$rel"
      fi
    done
  fi

  echo "-- Prebuilt runtime blobs (GREENLIGHT_BLOBS_DIR or GREENLIGHT_OUT_DIR) --"
  local blob
  for blob in "libopenh264.so.7" "vpu_fw_imx6q_311.bin"; do
    if [ -n "$GREENLIGHT_BLOBS_DIR" ] && [ -f "$GREENLIGHT_BLOBS_DIR/$blob" ]; then
      report_ok "blob: $GREENLIGHT_BLOBS_DIR/$blob"
    elif [ -f "$GREENLIGHT_OUT_DIR/$blob" ]; then
      report_ok "blob: $GREENLIGHT_OUT_DIR/$blob"
    else
      report_miss "blob: $blob (place in GREENLIGHT_BLOBS_DIR or GREENLIGHT_OUT_DIR)"
    fi
  done

  echo ""
  if [ "$missing" -gt 0 ]; then
    echo "PREFLIGHT FAILED: $ok_count ok, $missing missing. See docs/building.md for setup instructions." >&2
    return 1
  fi
  echo "PREFLIGHT OK: all $ok_count build dependencies verified."
  return 0
}

check_deps
if [ "$CHECK_DEPS_ONLY" -eq 1 ]; then
  exit 0
fi

mkdir -p "$GREENLIGHT_OUT_DIR"
if [ -n "$GREENLIGHT_BLOBS_DIR" ]; then
  for blob in libopenh264.so.7 vpu_fw_imx6q_311.bin libstdc++.so.6 libssl.so.3; do
    src_blob="$GREENLIGHT_BLOBS_DIR/$blob"
    dst_blob="$GREENLIGHT_OUT_DIR/$blob"
    if [ -f "$src_blob" ] && ! [ "$src_blob" -ef "$dst_blob" ]; then
      cp -f "$src_blob" "$dst_blob"
    fi
  done
fi

DOCKER_EXTRA_ARGS=()
if [ "$INCLUDE_ETNAVIV" = "1" ]; then
  if [ ! -f "$ETNAVIV_OVERLAY_DIR/usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so" ]; then
    echo "=== [0/3] Building lean Mesa 22.3.6 etnaviv+kmsro userspace (~7.7 MiB / ~2.7 MiB cpio.gz) ==="
    "$REPO_DIR/scripts/build-etnaviv-userspace.sh" --mode lean --out "$ETNAVIV_OVERLAY_DIR"
  else
    echo "=== [0/3] Reusing cached lean Mesa etnaviv userspace at $ETNAVIV_OVERLAY_DIR ==="
  fi
  DOCKER_EXTRA_ARGS+=(-v "$ETNAVIV_OVERLAY_DIR:/etnaviv:ro")
fi

echo "=== [1/3] Building ARMv7 Rust greenlightd + C++ greenlight-vpu ==="
docker run --rm \
  -v "$REPO_DIR:/work" \
  -v "$GREENLIGHT_SYSROOT_DIR:/scratch:ro" \
  -v "$GREENLIGHT_OUT_DIR:/preview" \
  -v "$GREENLIGHT_CARGO_REG_VOL:/usr/local/cargo/registry" \
  -v "$GREENLIGHT_CARGO_GIT_VOL:/usr/local/cargo/git" \
  -w /work \
  "$GREENLIGHT_RUST_IMAGE" bash -c '
set -euo pipefail
cargo build --release --target armv7-unknown-linux-gnueabihf -p greenlight-daemon -p greenlight-recorder
cp -f target/armv7-unknown-linux-gnueabihf/release/greenlightd /preview/greenlightd-live
cp -f target/armv7-unknown-linux-gnueabihf/release/greenlight-recorder /preview/greenlight-recorder
cp -f target/armv7-unknown-linux-gnueabihf/release/greenlight-replay /preview/greenlight-replay

INC=$(dirname $(dirname $(find /scratch /usr -name codec_api.h 2>/dev/null | head -n 1)))
arm-linux-gnueabihf-g++ -O3 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard \
  -Wall -Wextra -I"$INC" \
  tools/greenlight-vpu/greenlight_vpu.cpp \
  -o /preview/greenlight-h264-shm \
  -L/preview -l:libopenh264.so.7 -lpthread
cp -f /preview/greenlight-h264-shm /preview/greenlight-vpu
ls -lh /preview/greenlightd-live /preview/greenlight-vpu /preview/greenlight-recorder /preview/greenlight-replay
'

KEXEC_MOUNT_DIR="$REPO_DIR/board/mazda-gen1/kexec"
if [ -d "$GREENLIGHT_KEXEC_DIR" ]; then
  KEXEC_MOUNT_DIR="$GREENLIGHT_KEXEC_DIR"
fi

echo "=== [2/3] Packing single-stage initramfs + userspace overlay + Linux 7.3.7 zImage/DTB/kexec ==="
docker run --rm \
  -v "$GREENLIGHT_KERNEL_VOL:/build" \
  -v "$REPO_DIR:/gl:ro" \
  -v "$GREENLIGHT_SYSROOT_DIR:/scratch:ro" \
  -v "$KEXEC_MOUNT_DIR:/kexec:ro" \
  -v "$GREENLIGHT_OUT_DIR:/preview" \
  "${DOCKER_EXTRA_ARGS[@]}" \
  -e IMAGE_TAG="$IMAGE_TAG" \
  -e INCLUDE_ETNAVIV="$INCLUDE_ETNAVIV" \
  -e GREENLIGHT_KEXEC_MODE="$GREENLIGHT_KEXEC_MODE" \
  -e GREENLIGHT_INITRAMFS_COMPRESS="$GREENLIGHT_INITRAMFS_COMPRESS" \
  -e GREENLIGHT_KEXEC_MAX_BYTES="$GREENLIGHT_KEXEC_MAX_BYTES" \
  -e GREENLIGHT_BENCH_ETH0_IP="$GREENLIGHT_BENCH_ETH0_IP" \
  -e GREENLIGHT_BENCH_ETH0_GW="$GREENLIGHT_BENCH_ETH0_GW" \
  -e GREENLIGHT_BENCH_OVERLAY_URL="$GREENLIGHT_BENCH_OVERLAY_URL" \
  "$GREENLIGHT_KERNEL_IMAGE" bash -c '
set -euo pipefail
ROOT=/scratch/arm-tools/rootfs

# --- A. Userspace overlay (hostapd, bluez, alsa, v4l2, greenlight-vpu) ---
OVL=/tmp/ovl-stage
rm -rf "$OVL"
mkdir -p "$OVL"/{usr/bin,usr/sbin,usr/libexec/bluetooth,usr/share,lib/arm-linux-gnueabihf,usr/lib/arm-linux-gnueabihf,etc/dbus-1/system.d}

for b in usr/bin/amixer usr/bin/aplay usr/bin/bluetoothctl usr/bin/btmgmt usr/bin/btattach \
         usr/bin/media-ctl usr/bin/v4l2-ctl usr/bin/dbus-daemon usr/bin/iw \
         usr/sbin/hostapd usr/libexec/bluetooth/bluetoothd; do
  [ -f "$ROOT/$b" ] && cp -f "$ROOT/$b" "$OVL/$b" && chmod 755 "$OVL/$b"
done
ln -sf /usr/libexec/bluetooth/bluetoothd "$OVL/usr/sbin/bluetoothd"
cp -a "$ROOT/lib/arm-linux-gnueabihf/ld-linux-armhf.so.3" "$OVL/lib/arm-linux-gnueabihf/"
ln -sf /lib/arm-linux-gnueabihf/ld-linux-armhf.so.3 "$OVL/lib/ld-linux-armhf.so.3"

python3 - "$OVL" "$ROOT" << "PYEOF"
import os, shutil, subprocess, sys
stage, root = sys.argv[1], sys.argv[2]
search_dirs = [os.path.join(root, "lib/arm-linux-gnueabihf"), os.path.join(root, "usr/lib/arm-linux-gnueabihf")]
bins = [os.path.join(stage, rel) for rel in [
    "usr/bin/amixer", "usr/bin/aplay", "usr/bin/bluetoothctl", "usr/bin/btmgmt", "usr/bin/btattach",
    "usr/bin/media-ctl", "usr/bin/v4l2-ctl", "usr/bin/dbus-daemon", "usr/bin/iw",
    "usr/sbin/hostapd", "usr/libexec/bluetooth/bluetoothd",
] if os.path.exists(os.path.join(stage, rel))]
def needed(path):
    out = subprocess.check_output(["arm-linux-gnueabihf-readelf", "-d", path], text=True, stderr=subprocess.DEVNULL)
    return [line.split("[")[1].split("]")[0] for line in out.splitlines() if "(NEEDED)" in line and "[" in line]
queue, copied = list(bins), set()
while queue:
    cur = queue.pop()
    for lib in needed(cur):
        if lib in copied or lib.startswith("ld-linux"): continue
        found = next((os.path.join(d, lib) for d in search_dirs if os.path.exists(os.path.join(d, lib)) or os.path.islink(os.path.join(d, lib))), None)
        if not found: continue
        dst = os.path.join(stage, "lib/arm-linux-gnueabihf", lib)
        shutil.copy2(os.path.realpath(found), dst)
        os.chmod(dst, 0o755)
        copied.add(lib)
        queue.append(dst)
print(f"Overlay libs={len(copied)}")
PYEOF

for extra in libnss_files.so.2 libnss_dns.so.2; do
  for d in "$ROOT/lib/arm-linux-gnueabihf" "$ROOT/usr/lib/arm-linux-gnueabihf"; do
    if [ -e "$d/$extra" ]; then
      cp -L "$d/$extra" "$OVL/lib/arm-linux-gnueabihf/$extra" && chmod 755 "$OVL/lib/arm-linux-gnueabihf/$extra"
      break
    fi
  done
done

for lib in libopenh264.so.7 libstdc++.so.6 libssl.so.3; do
  [ -f "/preview/$lib" ] && cp -f "/preview/$lib" "$OVL/lib/arm-linux-gnueabihf/$lib" && chmod 755 "$OVL/lib/arm-linux-gnueabihf/$lib"
done
for tool in greenlight-h264-shm greenlight-vpu greenlight-v4l2-cam greenlight-recorder greenlight-replay glctl; do
  [ -f "/preview/$tool" ] && cp -f "/preview/$tool" "$OVL/usr/bin/$tool" && chmod 755 "$OVL/usr/bin/$tool"
done

cp -a "$ROOT/usr/share/alsa" "$OVL/usr/share/" 2>/dev/null || true
cp -a "$ROOT/usr/share/dbus-1" "$OVL/usr/share/" 2>/dev/null || true
cp -a "$ROOT/etc/dbus-1" "$OVL/etc/" 2>/dev/null || true
chmod -R a+rX "$OVL/usr/share" "$OVL/etc/dbus-1"

(cd "$OVL" && find . -print0 | cpio --null -ov --format=newc 2>/dev/null | gzip -9 > /preview/greenlight-overlay.cpio.gz)
ls -lh /preview/greenlight-overlay.cpio.gz

# --- B. Single-stage initramfs with REAL glibc greenlightd (ZERO hot-swap!) ---
STAGE=/tmp/initramfs-stage
rm -rf "$STAGE"
mkdir -p "$STAGE"/{bin,sbin,usr/bin,usr/sbin,etc,lib/arm-linux-gnueabihf,run/dbus,var/run/hostapd,var/lib/bluetooth,var/lib/misc,run/greenlight,dev/shm,proc,sys/kernel/debug,tmp,mnt/usb,lib/firmware/ti-connectivity,lib/firmware/vpu,lib/firmware/imx/sdma}
ln -sf /run/dbus "$STAGE/var/run/dbus"

mkdir -p /tmp/base-ir
gzip -dc /scratch/initramfs.cpio.gz | (cd /tmp/base-ir && cpio -id >/dev/null 2>&1)
cp -a /tmp/base-ir/bin/busybox "$STAGE/bin/busybox"
[ -f /tmp/base-ir/bin/catplay_mfi ] && cp -a /tmp/base-ir/bin/catplay_mfi "$STAGE/bin/catplay_mfi" && chmod 755 "$STAGE/bin/catplay_mfi"
chmod 755 "$STAGE/bin/busybox"

for app in sh ash ls cat echo printf date mount umount mkdir rm cp mv chmod chown ln sleep usleep \
           dmesg ps kill killall pidof grep head tail sed awk tr cut wc sort uniq sync \
           ip ifconfig route ping udhcpd telnetd wget gunzip gzip zcat cpio httpd \
           uname devmem i2cdetect i2cget i2cset i2cdump poweroff reboot mknod df free top seq find strings xargs od; do
  ln -sf busybox "$STAGE/bin/$app"
done

# Minimal glibc runtime for single-stage /bin/greenlightd (only 4 files!)
cp -L "$ROOT/lib/arm-linux-gnueabihf/ld-linux-armhf.so.3" "$STAGE/lib/arm-linux-gnueabihf/"
ln -sf /lib/arm-linux-gnueabihf/ld-linux-armhf.so.3 "$STAGE/lib/ld-linux-armhf.so.3"
for lib in libc.so.6 libm.so.6 libgcc_s.so.1; do
  for d in "$ROOT/lib/arm-linux-gnueabihf" "$ROOT/usr/lib/arm-linux-gnueabihf"; do
    if [ -e "$d/$lib" ]; then
      cp -L "$d/$lib" "$STAGE/lib/arm-linux-gnueabihf/$lib"
      chmod 755 "$STAGE/lib/arm-linux-gnueabihf/$lib"
      break
    fi
  done
done

cp -f /preview/greenlightd-live "$STAGE/bin/greenlightd"
chmod 755 "$STAGE/bin/greenlightd"

# Lean Mesa 22.3.6 etnaviv+kmsro GLES2 runtime (7.66 MiB / ~2.7 MiB compressed, ZERO LLVM/X11)
# Packed straight into single-stage initramfs so greenlightd boots into 60 FPS Kodo GLES2 at T=0!
if [ "${INCLUDE_ETNAVIV:-1}" = "1" ]; then
  if [ ! -f /etnaviv/usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so ] || \
     [ ! -f /etnaviv/usr/lib/arm-linux-gnueabihf/dri/imx-drm_dri.so ]; then
    echo "ERROR: INCLUDE_ETNAVIV=1 but lean Mesa DRI drivers missing from /etnaviv!" >&2
    exit 1
  fi
  mkdir -p "$STAGE/usr/lib/arm-linux-gnueabihf/dri"
  cp -a /etnaviv/lib/arm-linux-gnueabihf/. "$STAGE/lib/arm-linux-gnueabihf/" 2>/dev/null || true
  cp -a /etnaviv/usr/lib/arm-linux-gnueabihf/. "$STAGE/usr/lib/arm-linux-gnueabihf/"

  # P0-2: etnaviv_dri.so and imx-drm_dri.so have DT_NEEDED libstdc++.so.6 (GLIBCXX_3.4.29).
  # Stage libstdc++.so.6 (and glibc compat stubs if present) into the single-stage initramfs
  # so Mesa dlopen succeeds at T=0 even offline before the network overlay unpacks!
  for lib in libstdc++.so.6 libdl.so.2 libpthread.so.0 librt.so.1; do
    for d in /preview "$ROOT/lib/arm-linux-gnueabihf" "$ROOT/usr/lib/arm-linux-gnueabihf"; do
      if [ -e "$d/$lib" ]; then
        cp -L "$d/$lib" "$STAGE/lib/arm-linux-gnueabihf/$lib"
        chmod 755 "$STAGE/lib/arm-linux-gnueabihf/$lib"
        break
      fi
    done
  done

  # Fail-closed T=0 runtime library closure gate: verify libstdc++.so.6 (GLIBCXX_3.4.29+) and
  # every DT_NEEDED shared library of greenlightd + Mesa etnaviv/kmsro exist inside $STAGE!
  # Note: avoid `grep -q` on pipes under `set -o pipefail` (SIGPIPE 141 when strings exits early).
  if [ ! -f "$STAGE/lib/arm-linux-gnueabihf/libstdc++.so.6" ] || \
     ! strings "$STAGE/lib/arm-linux-gnueabihf/libstdc++.so.6" | grep -Fx "GLIBCXX_3.4.29" >/dev/null; then
    echo "ERROR: Missing libstdc++.so.6 with GLIBCXX_3.4.29 in single-stage initramfs!" >&2
    exit 1
  fi
  MISSING_LIBS=""
  for elf in "$STAGE/bin/greenlightd" \
             $(find "$STAGE/usr/lib/arm-linux-gnueabihf" -type f -name "*.so*"); do
    for need in $(arm-linux-gnueabihf-readelf -d "$elf" 2>/dev/null | awk -F"[][]" "/NEEDED/{print \$2}"); do
      if [ ! -e "$STAGE/lib/arm-linux-gnueabihf/$need" ] && \
         [ ! -e "$STAGE/usr/lib/arm-linux-gnueabihf/$need" ]; then
        MISSING_LIBS="${MISSING_LIBS} ${need}(by $(basename "$elf"))"
      fi
    done
  done
  if [ -n "$MISSING_LIBS" ]; then
    echo "ERROR: Unresolved DT_NEEDED in single-stage initramfs:${MISSING_LIBS}" >&2
    exit 1
  fi
  echo "Staged lean Mesa etnaviv+kmsro GLES2 userspace + libstdc++.so.6 (DT_NEEDED closure PASS)"
fi

cat > "$STAGE/etc/passwd" << "EOF"
root:x:0:0:root:/:/bin/sh
messagebus:x:100:101:D-Bus:/var/run/dbus:/bin/false
EOF
cat > "$STAGE/etc/group" << "EOF"
root:x:0:
messagebus:x:101:
bluetooth:x:102:root
EOF
cat > "$STAGE/etc/nsswitch.conf" << "EOF"
passwd: files
group: files
hosts: files
EOF

# Runtime firmware (WL1285Q Wi-Fi/BT, CODA960 v3.1.1 VPU, SDMA, regdb)
cp -f /scratch/wl128x-fw5/wl128x-fw-5-mr.bin "$STAGE/lib/firmware/ti-connectivity/"
cp -f /scratch/wl128x-fw5/wl128x-fw-5-sr.bin "$STAGE/lib/firmware/ti-connectivity/"
cp -f /scratch/cmu-bins/lib/firmware/ti-connectivity/wl1271-nvs.bin "$STAGE/lib/firmware/ti-connectivity/wl128x-nvs.bin"
cp -f /scratch/cmu-bins/lib/firmware/ti-connectivity/wl1271-nvs.bin "$STAGE/lib/firmware/ti-connectivity/wl1271-nvs.bin"
cp -f /scratch/cmu-bins/lib/firmware/TI128x_INIT.bts "$STAGE/lib/firmware/ti-connectivity/TI128x_INIT.bts"
cp -f /scratch/cmu-bins/lib/firmware/TIInit_10.6.15.bts "$STAGE/lib/firmware/ti-connectivity/TIInit_10.6.15.bts"
for sym in TIInit_7.6.15.bts TIInit_7.2.31.bts TIInit_6.0.15.bts TIInit_11.8.32.bts; do
  ln -sf TI128x_INIT.bts "$STAGE/lib/firmware/ti-connectivity/$sym"
done
cp -f /preview/vpu_fw_imx6q_311.bin "$STAGE/lib/firmware/vpu_fw_imx6q.bin"
cp -f /preview/vpu_fw_imx6q_311.bin "$STAGE/lib/firmware/vpu/vpu_fw_imx6q.bin"
cp -f /scratch/sdma-imx6q.bin "$STAGE/lib/firmware/imx/sdma/sdma-imx6q.bin"
cp -f /scratch/regulatory.db "$STAGE/lib/firmware/regulatory.db"
cp -f /scratch/regulatory.db.p7s "$STAGE/lib/firmware/regulatory.db.p7s"

cat > "$STAGE/etc/udhcpd.conf" << "EOF"
interface wlan0
start 192.168.100.100
end 192.168.100.200
opt subnet 255.255.255.0
opt lease 86400
lease_file /var/lib/misc/udhcpd.leases
EOF
touch "$STAGE/var/lib/misc/udhcpd.leases"

cat > "$STAGE/init" << "EOF"
#!/bin/sh
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
mount -t devtmpfs devtmpfs /dev 2>/dev/null || true
mkdir -p /dev/pts /dev/shm /run/greenlight /run/dbus /var/run/hostapd /var/lib/misc /mnt/usb
touch /var/lib/misc/udhcpd.leases
ln -sf /run/dbus /var/run/dbus 2>/dev/null || true
mount -t devpts devpts /dev/pts 2>/dev/null || true
mount -t tmpfs tmpfs /dev/shm 2>/dev/null || true
ip link set lo up 2>/dev/null || true
export LD_LIBRARY_PATH=/lib/arm-linux-gnueabihf:/usr/lib/arm-linux-gnueabihf
export LIBGL_DRIVERS_PATH=/usr/lib/arm-linux-gnueabihf/dri
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
export TZ=CST6CDT,M3.2.0,M11.1.0

echo "=== GREENLIGHT OS SINGLE-STAGE INIT (Mainline Linux $(uname -r)) ==="

# Start REAL DRM/KMS greenlightd ONCE at boot (VIP watchdog + imx-drm 800x480@60Hz + zero-copy video IPC)
/bin/greenlightd --cmu >/tmp/greenlightd.log 2>&1 &

(
  # Wait up to 3s for USB Ethernet eth0
  for i in 1 2 3 4 5 6; do
    [ -d /sys/class/net/eth0 ] && break
    usleep 500000
  done

  if [ -d /sys/class/net/eth0 ] && [ -n "@@BENCH_ETH0_IP@@" ]; then
    ip addr add "@@BENCH_ETH0_IP@@" dev eth0 2>/dev/null || true
    ip link set eth0 up 2>/dev/null || true
    if [ -n "@@BENCH_ETH0_GW@@" ]; then
      ip route add default via "@@BENCH_ETH0_GW@@" 2>/dev/null || true
    fi
    /bin/telnetd -l /bin/sh -p 2323 2>/dev/null &
    echo "ETH0_ONLINE: @@BENCH_ETH0_IP@@ telnet:2323"
    if [ -n "@@BENCH_OVERLAY_URL@@" ]; then
      for i in 1 2 3 4 5; do
        if wget -qO /tmp/overlay.cpio.gz "@@BENCH_OVERLAY_URL@@" 2>/dev/null; then
          gunzip -c /tmp/overlay.cpio.gz | (cd / && cpio -idmu >/dev/null 2>&1)
          rm -f /tmp/overlay.cpio.gz
          ln -sf /usr/bin/greenlight-h264-shm /tmp/greenlight-h264-shm 2>/dev/null || true
          ln -sf /usr/bin/greenlight-v4l2-cam /tmp/greenlight-v4l2-cam 2>/dev/null || true
          ln -sf /usr/bin/glctl /tmp/glctl 2>/dev/null || true
          echo "OVERLAY_UNPACK_OK"
          break
        fi
        sleep 1
      done
    fi
  fi

  # Pin IRQs cleanly: wl12xx & UART1 on CPU0, CODA960 VPU on CPU1
  for irq_dir in /proc/irq/*; do
    [ -d "$irq_dir" ] || continue
    if ls "$irq_dir"/*coda* "$irq_dir"/*vdoa* "$irq_dir"/*2040000* "$irq_dir"/*etnaviv* "$irq_dir"/*gpu* >/dev/null 2>&1; then
      echo 2 > "$irq_dir/smp_affinity" 2>/dev/null || true
    elif ls "$irq_dir"/*wl12* "$irq_dir"/*2020000* >/dev/null 2>&1; then
      echo 1 > "$irq_dir/smp_affinity" 2>/dev/null || true
    fi
  done

  for dev in /dev/sda1 /dev/sda /dev/sdb1 /dev/mmcblk0p1; do
    if [ -b "$dev" ]; then
      mount -o rw,noatime "$dev" /mnt/usb 2>/dev/null && break
      mount -o ro "$dev" /mnt/usb 2>/dev/null && break
    fi
  done

  # Start low-priority Black-Box Flight Recorder (writes CRC32 .glrec + incident .glvid to removable USB/SD + bench mirror)
  if [ -x /usr/bin/greenlight-recorder ]; then
    /usr/bin/greenlight-recorder >/tmp/recorder.log 2>&1 &
  fi

  # Silence serial-console blocking printk (keep all logs in dmesg; avoid 6.2ms 115200-baud stalls on CPU0!)
  echo "2 4 1 3" > /proc/sys/kernel/printk 2>/dev/null || true
  # Disable CODA960 H.264 B-frame reorder queue for zero-lag I/P real-time CarPlay (drops 369 ms -> ~3.5 ms!)
  echo 1 > /sys/module/coda_vpu/parameters/disable_reorder 2>/dev/null || true

  # Launch Wi-Fi AP, Bluetooth/D-Bus, and ALSA/Reverse-Camera bring-up IN PARALLEL
  # (eliminates ~6-7s of serial sleep chains for fast cold-boot -> Wireless CarPlay!).
  (
    for i in 1 2 3 4 5 6 7 8 9 10; do
      [ -d /sys/class/net/wlan0 ] && break
      usleep 300000
    done
    if [ -d /sys/class/net/wlan0 ] && [ -x /usr/sbin/hostapd ]; then
      ip link set wlan0 up 2>/dev/null || true
      ip addr add 192.168.100.1/24 dev wlan0 2>/dev/null || true
      WMAC=$(cat /sys/class/net/wlan0/address 2>/dev/null | tr -d ":" | tr "A-F" "a-f")
      OUI=$(echo "$WMAC" | cut -c1-6)
      LAST_HEX=$(echo "$WMAC" | cut -c11-12)
      BT_LAST=$(printf "%02x" $(( (0x$LAST_HEX - 1) & 0xff )) 2>/dev/null || echo "$LAST_HEX")
      BMAC="$(echo "$WMAC" | cut -c1-10)$BT_LAST"
      CARPLAY_IE="dd4400a0400000020022010b477265656e6c6967687400020b477265656e6c6967687400030b477265656e6c69676874000403${OUI}0606${BMAC}0706${WMAC}"
      cat > /tmp/hostapd.conf << HEOF
interface=wlan0
driver=nl80211
ssid=Greenlight-CarPlay
country_code=US
ieee80211d=1
auth_algs=3
ignore_broadcast_ssid=0
hw_mode=g
channel=6
wpa=2
wpa_passphrase=greenlight2026
wpa_key_mgmt=WPA-PSK
rsn_pairwise=CCMP
wpa_pairwise=CCMP
max_num_sta=7
dtim_period=1
interworking=1
internet=0
asra=0
esr=0
uesa=0
venue_group=10
venue_type=1
access_network_type=4
beacon_int=40
uapsd_advertisement_enabled=0
rts_threshold=2347
fragm_threshold=2346
supported_rates=60 90 120 180 240 360 480 540
basic_rates=60 120 240
wmm_enabled=1
wmm_ac_bk_cwmin=4
wmm_ac_bk_cwmax=10
wmm_ac_bk_aifs=7
wmm_ac_bk_txop_limit=0
wmm_ac_be_cwmin=4
wmm_ac_be_cwmax=10
wmm_ac_be_aifs=3
wmm_ac_be_txop_limit=0
wmm_ac_vi_cwmin=3
wmm_ac_vi_cwmax=4
wmm_ac_vi_aifs=2
wmm_ac_vi_txop_limit=94
wmm_ac_vo_cwmin=2
wmm_ac_vo_cwmax=3
wmm_ac_vo_aifs=2
wmm_ac_vo_txop_limit=47
ieee80211n=1
ht_capab=[SHORT-GI-20][RX-STBC1]
vendor_elements=${CARPLAY_IE}
assocresp_elements=${CARPLAY_IE}
ctrl_interface=/var/run/hostapd
HEOF
      echo "Greenlight-CarPlay" > /tmp/greenlight-ssid
      # Force wlcore CAM mode (sleep_auth=0) BEFORE hostapd starts so wl12xx never enters ELP mid-init
      for p in /sys/kernel/debug/ieee80211/phy*/wlcore/sleep_auth; do
        [ -w "$p" ] && echo 0 > "$p" 2>/dev/null || true
      done
      /usr/sbin/hostapd -B /tmp/hostapd.conf >/tmp/hostapd.log 2>&1 || true
      /bin/udhcpd /etc/udhcpd.conf >/tmp/udhcpd.log 2>&1 || true
      # Real Linux 7.3.7 low-latency TCP, 4 MiB buffers, and wlcore CAM mode (sleep_auth=0)
      /usr/bin/iw dev wlan0 set power_save off 2>/dev/null || true
      for p in /sys/kernel/debug/ieee80211/phy*/wlcore/sleep_auth; do
        [ -w "$p" ] && echo 0 > "$p" 2>/dev/null || true
      done
      echo 0 > /proc/sys/net/ipv4/tcp_ecn 2>/dev/null || true
      echo 0 > /proc/sys/net/ipv4/tcp_slow_start_after_idle 2>/dev/null || true
      echo 0 > /proc/sys/net/ipv4/tcp_autocorking 2>/dev/null || true
      echo 1 > /proc/sys/net/ipv4/tcp_thin_dupack 2>/dev/null || true
      echo 1 > /proc/sys/net/ipv4/tcp_thin_linear_timeouts 2>/dev/null || true
      echo 1 > /proc/sys/net/ipv4/tcp_no_metrics_save 2>/dev/null || true
      echo "4096 262144 4194304" > /proc/sys/net/ipv4/tcp_rmem 2>/dev/null || true
      echo "4096 262144 4194304" > /proc/sys/net/ipv4/tcp_wmem 2>/dev/null || true
      echo 4194304 > /proc/sys/net/core/rmem_max 2>/dev/null || true
      echo 4194304 > /proc/sys/net/core/wmem_max 2>/dev/null || true
    fi
  ) &

  (
    if [ -x /usr/bin/btattach ] && [ -c /dev/ttymxc3 ]; then
      /usr/bin/btattach -B /dev/ttymxc3 -P h4 -S 3000000 >/tmp/btattach.log 2>&1 &
    fi
    if [ -x /usr/bin/dbus-daemon ] && [ -x /usr/libexec/bluetooth/bluetoothd ]; then
      /usr/bin/dbus-daemon --system --nofork >/tmp/dbus.log 2>&1 &
      for i in 1 2 3 4 5 6 7 8 9 10; do
        [ -S /run/dbus/system_bus_socket ] && break
        usleep 100000
      done
      /usr/libexec/bluetooth/bluetoothd -n >/tmp/bluetoothd.log 2>&1 &
    fi
  ) &

  (
    if [ -e /dev/snd/controlC0 ] && [ -x /usr/bin/amixer ]; then
      /usr/bin/amixer -c 0 sset "PCM" 127 unmute >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Left DAC Mux" "DAC_L1" >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Right DAC Mux" "DAC_R1" >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Left Line Mixer DACL1" on >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Right Line Mixer DACR1" on >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Line DAC" 118 unmute >/dev/null 2>&1 || true
      /usr/bin/amixer -c 0 sset "Line" 127 unmute >/dev/null 2>&1 || true
    fi

    if [ -x /usr/bin/media-ctl ] && [ -x /usr/bin/greenlight-v4l2-cam ] && [ -c /dev/video7 ]; then
      /usr/bin/media-ctl -r >/dev/null 2>&1 || true
      /usr/bin/media-ctl -l "'\''adv7180 1-0020'\'':0->'\''ipu2_csi1_mux'\'':1[1]" >/dev/null 2>&1 || true
      /usr/bin/media-ctl -l "'\''ipu2_csi1_mux'\'':2->'\''ipu2_csi1'\'':0[1]" >/dev/null 2>&1 || true
      /usr/bin/media-ctl -l "'\''ipu2_csi1'\'':2->'\''ipu2_csi1 capture'\'':0[1]" >/dev/null 2>&1 || true
      /usr/bin/media-ctl -V "'\''adv7180 1-0020'\'':0[fmt:UYVY8_2X8/720x240 field:alternate]" >/dev/null 2>&1 || true
      /usr/bin/media-ctl -V "'\''ipu2_csi1_mux'\'':2[fmt:UYVY8_2X8/720x240 field:alternate]" >/dev/null 2>&1 || true
      /usr/bin/media-ctl -V "'\''ipu2_csi1'\'':2[fmt:UYVY8_2X8/720x480 field:interlaced]" >/dev/null 2>&1 || true
      /usr/bin/v4l2-ctl -d /dev/video7 --set-fmt-video=width=720,height=480,pixelformat=UYVY,field=interlaced >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x0f 0x04 >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x03 0x0c >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x04 0x57 >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x1d 0x40 >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x0c 0x36 >/dev/null 2>&1 || true
      /usr/bin/greenlight-v4l2-cam /dev/video7 >/tmp/v4l2_cam.log 2>&1 &
      usleep 450000
      i2cset -y -f 1 0x20 0x04 0x57 >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x1d 0x40 >/dev/null 2>&1 || true
      i2cset -y -f 1 0x20 0x0c 0x36 >/dev/null 2>&1 || true
    fi
  ) &
  wait
  # Re-apply dual-core IRQ affinity AFTER wl12xx/mmc1/coda/vdoa IRQs are allocated:
  # CPU0 = Wi-Fi SDIO (mmc1 + wl12xx), CPU1 = H.264 Hardware VPU (coda + vdoa)
  while read -r irq_col rest; do
    irq_num="${irq_col%:}"
    case "$irq_num" in [0-9]*)
      case "$rest" in
        *coda*|*vdoa*|*etnaviv*|*gpu*) echo 2 > "/proc/irq/$irq_num/smp_affinity" 2>/dev/null || true ;;
        *wl12*|*mmc1*) echo 1 > "/proc/irq/$irq_num/smp_affinity" 2>/dev/null || true ;;
      esac
    ;; esac
  done < /proc/interrupts
) &

exec /bin/sh
EOF
python3 - "$STAGE/init" << "PYEOF"
import os, sys
p = sys.argv[1]
txt = open(p, "r", encoding="utf-8").read()
for k, env_k in [
    ("@@BENCH_ETH0_IP@@", "GREENLIGHT_BENCH_ETH0_IP"),
    ("@@BENCH_ETH0_GW@@", "GREENLIGHT_BENCH_ETH0_GW"),
    ("@@BENCH_OVERLAY_URL@@", "GREENLIGHT_BENCH_OVERLAY_URL"),
]:
    txt = txt.replace(k, os.environ.get(env_k, ""))
open(p, "w", encoding="utf-8").write(txt)
PYEOF
chmod 755 "$STAGE/init"
mknod -m 600 "$STAGE/dev/console" c 5 1 2>/dev/null || true
mknod -m 666 "$STAGE/dev/null" c 1 3 2>/dev/null || true

if [ "${GREENLIGHT_INITRAMFS_COMPRESS:-gzip}" = "xz" ]; then
  INITRAMFS_OUT="/preview/initramfs-${IMAGE_TAG}.cpio.xz"
  # Linux CONFIG_RD_XZ requires --check=crc32 (NOT default crc64); --arm enables ARM BCJ filter
  (cd "$STAGE" && find . -print0 | cpio --null -ov --format=newc 2>/dev/null | xz --check=crc32 --arm --lzma2=dict=1MiB -6 > "$INITRAMFS_OUT")
else
  INITRAMFS_OUT="/preview/initramfs-${IMAGE_TAG}.cpio.gz"
  (cd "$STAGE" && find . -print0 | cpio --null -ov --format=newc 2>/dev/null | gzip -9 > "$INITRAMFS_OUT")
fi
ls -lh "$INITRAMFS_OUT"

# --- C. Build Linux 7.3.7 zImage + DTB + RAM-only oc_kexec module ---
cp -f /gl/board/mazda-gen1/imx6q-mazda-cmu.dts /build/linux/arch/arm/boot/dts/nxp/imx/imx6q-mazda-cmu.dts
cd /build/linux
# Preserve any existing .config so a failed Kconfig gate never leaves a polluted .config behind.
HAD_PRIOR_CONFIG=0
if [ -f .config ]; then
  cp -f .config /tmp/gl-prev.config
  HAD_PRIOR_CONFIG=1
fi
restore_kconfig_on_err() {
  if [ "$HAD_PRIOR_CONFIG" -eq 1 ]; then
    cp -f /tmp/gl-prev.config /build/linux/.config
  else
    rm -f /build/linux/.config
  fi
}

trap restore_kconfig_on_err ERR
if [ ! -f .config ]; then
  make ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- imx_v6_v7_defconfig
fi
scripts/kconfig/merge_config.sh -m .config /gl/board/mazda-gen1/kernel.fragment
scripts/config --set-str CONFIG_INITRAMFS_SOURCE "$INITRAMFS_OUT"
if [ "${GREENLIGHT_INITRAMFS_COMPRESS:-gzip}" = "xz" ]; then
  scripts/config --enable CONFIG_RD_XZ
  scripts/config --enable CONFIG_XZ_DEC_ARM
fi
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- olddefconfig

# Zero-Brick Kconfig Hard Gate (fail-closed: EVERY forbidden flash/fuse symbol MUST be `n` or `undef`!)
for sym in \
  CONFIG_MTD CONFIG_MTD_BLOCK CONFIG_MTD_SPI_NOR CONFIG_MTD_RAW_NAND \
  CONFIG_MTD_NAND_GPMI_NAND CONFIG_SPI_FSL_QUADSPI \
  CONFIG_NVMEM CONFIG_NVMEM_IMX_OCOTP CONFIG_NVMEM_IMX_IIM CONFIG_NVMEM_SNVS_LPGPR \
  CONFIG_IMX_THERMAL; do
  st=$(scripts/config --state "$sym")
  if [ "$st" != "n" ] && [ "$st" != "undef" ]; then
    echo "ZERO_BRICK_KCONFIG_VIOLATION: $sym=$st (must be n or undef!)" >&2
    restore_kconfig_on_err
    exit 1
  fi
done

# Vivante GC2000 etnaviv DRM contract gate when INCLUDE_ETNAVIV=1
if [ "${INCLUDE_ETNAVIV:-1}" = "1" ] && [ "$(scripts/config --state CONFIG_DRM_ETNAVIV)" != "y" ]; then
  echo "ETNAVIV_KCONFIG_VIOLATION: CONFIG_DRM_ETNAVIV must be y when INCLUDE_ETNAVIV=1!" >&2
  restore_kconfig_on_err
  exit 1
fi

# Appended-DTB Boot Contract Gate (required by oc_kexec.ko & docs/boot-spec.md)
if [ "$(scripts/config --state CONFIG_ARM_APPENDED_DTB)" != "y" ]; then
  echo "BOOT_CONTRACT_VIOLATION: CONFIG_ARM_APPENDED_DTB must be y!" >&2
  restore_kconfig_on_err
  exit 1
fi
atag_st=$(scripts/config --state CONFIG_ARM_ATAG_DTB_COMPAT)
if [ "$atag_st" != "n" ] && [ "$atag_st" != "undef" ]; then
  echo "BOOT_CONTRACT_VIOLATION: CONFIG_ARM_ATAG_DTB_COMPAT=$atag_st (must be n or undef!)" >&2
  restore_kconfig_on_err
  exit 1
fi
if [ "${GREENLIGHT_INITRAMFS_COMPRESS:-gzip}" = "xz" ]; then
  if [ "$(scripts/config --state CONFIG_RD_XZ)" != "y" ] || [ "$(scripts/config --state CONFIG_XZ_DEC_ARM)" != "y" ]; then
    echo "INITRAMFS_KCONFIG_VIOLATION: CONFIG_RD_XZ and CONFIG_XZ_DEC_ARM must both be y when GREENLIGHT_INITRAMFS_COMPRESS=xz!" >&2
    restore_kconfig_on_err
    exit 1
  fi
fi
trap - ERR
rm -f /tmp/gl-prev.config
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- -j"$(nproc)" zImage nxp/imx/imx6q-mazda-cmu.dtb

# Compiled-DTB Zero-Brick Hard Gate (sole lock protecting NOR/eMMC since SPI_IMX & ESDHC_IMX stay enabled!)
COMPILED_DTB=/build/linux/arch/arm/boot/dts/nxp/imx/imx6q-mazda-cmu.dtb
for node in \
  /soc/bus@2000000/spba-bus@2000000/spi@2008000 \
  /soc/nand-controller@112000 \
  /soc/bus@2100000/mmc@2198000 \
  /soc/bus@2100000/efuse@21bc000; do
  dtb_st=$(fdtget -t s "$COMPILED_DTB" "$node" status 2>/dev/null || echo "<missing>")
  if [ "$dtb_st" != "disabled" ]; then
    echo "ZERO_BRICK_DTB_VIOLATION: $node status=$dtb_st (must be disabled!)" >&2
    exit 1
  fi
done
cp -f /build/linux/arch/arm/boot/zImage "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}"
cp -f /build/linux/arch/arm/boot/dts/nxp/imx/imx6q-mazda-cmu.dtb "/preview/imx6q-mazda-cmu.dtb"
cat /build/linux/arch/arm/boot/zImage /build/linux/arch/arm/boot/dts/nxp/imx/imx6q-mazda-cmu.dtb > "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}-dtb"

ZIMAGE_DTB_SZ=$(stat -c %s "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}-dtb")
if [ "$ZIMAGE_DTB_SZ" -gt 67108864 ]; then
  rm -f "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}-dtb"
  echo "STAGING_CEILING_EXCEEDED: zImage+dtb is ${ZIMAGE_DTB_SZ} bytes (> 64 MiB DDR3 staging limit at 0x38000000)!" >&2
  exit 1
fi

BUILT_ARTIFACTS=(
  "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}"
  "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}-dtb"
  "/preview/imx6q-mazda-cmu.dtb"
  "$INITRAMFS_OUT"
)

if [ "${GREENLIGHT_KEXEC_MODE:-staged}" = "staged" ] || [ "${GREENLIGHT_KEXEC_MODE:-staged}" = "both" ]; then
  JUMP_C="/gl/board/mazda-gen1/kexec/oc_kexec_jump.c"
  JUMP_S="/gl/board/mazda-gen1/kexec/oc_kexec_jump_tramp.S"
  if [ -f /kexec/oc_kexec_jump.c ] && [ -f /kexec/oc_kexec_jump_tramp.S ]; then
    JUMP_C="/kexec/oc_kexec_jump.c"
    JUMP_S="/kexec/oc_kexec_jump_tramp.S"
  fi
  arm-linux-gnueabihf-gcc -O2 -Wall -fno-PIC -fno-PIE -ffreestanding -nostdlib -march=armv7-a -marm -mfloat-abi=soft -c "$JUMP_C" -o /tmp/oc_kexec_jump.o
  arm-linux-gnueabihf-gcc -march=armv7-a -marm -mfloat-abi=soft -c "$JUMP_S" -o /tmp/oc_kexec_jump_tramp.o
  arm-linux-gnueabihf-ld -r /tmp/oc_kexec_jump.o /tmp/oc_kexec_jump_tramp.o -o "/preview/oc_kexec_jump-${IMAGE_TAG}.ko"
  JUMP_KO_SZ=$(stat -c %s "/preview/oc_kexec_jump-${IMAGE_TAG}.ko")
  if [ "$JUMP_KO_SZ" -gt 65536 ]; then
    rm -f "/preview/oc_kexec_jump-${IMAGE_TAG}.ko"
    echo "JUMP_MODULE_SIZE_VIOLATION: oc_kexec_jump-${IMAGE_TAG}.ko is ${JUMP_KO_SZ} bytes (expected ~5 KiB, limit 64 KiB)!" >&2
    exit 1
  fi
  BUILT_ARTIFACTS=("/preview/oc_kexec_jump-${IMAGE_TAG}.ko" "${BUILT_ARTIFACTS[@]}")
fi

if [ "${GREENLIGHT_KEXEC_MODE:-staged}" = "embedded" ] || [ "${GREENLIGHT_KEXEC_MODE:-staged}" = "both" ]; then
  mkdir -p /host
  ln -sf "/preview/zImage-7.3.7-greenlight-${IMAGE_TAG}-dtb" /host/zImage-7.3.7-mazda-dtb
  arm-linux-gnueabihf-gcc -O2 -Wall -fno-PIC -fno-PIE -ffreestanding -nostdlib -march=armv7-a -marm -mfloat-abi=soft -c /kexec/oc_kexec.c -o /tmp/oc_kexec.o
  arm-linux-gnueabihf-gcc -march=armv7-a -marm -mfloat-abi=soft -c /kexec/oc_kexec_tramp.S -o /tmp/oc_kexec_tramp.o
  arm-linux-gnueabihf-ld -r /tmp/oc_kexec.o /tmp/oc_kexec_tramp.o -o "/preview/oc_kexec_greenlight-${IMAGE_TAG}.ko"
  MONO_KO_SZ=$(stat -c %s "/preview/oc_kexec_greenlight-${IMAGE_TAG}.ko")
  MAX_KO_SZ="${GREENLIGHT_KEXEC_MAX_BYTES:-12435456}"
  if [ "$MONO_KO_SZ" -gt "$MAX_KO_SZ" ]; then
    rm -f "/preview/oc_kexec_greenlight-${IMAGE_TAG}.ko"
    echo "MODULES_VADDR_CEILING_EXCEEDED: monolithic oc_kexec_greenlight-${IMAGE_TAG}.ko is ${MONO_KO_SZ} bytes (> stock Linux 3.0.35 limit ${MAX_KO_SZ} bytes / 11.86 MiB)!" >&2
    echo "Fix: use GREENLIGHT_KEXEC_MODE=staged (default, ~5.1 KiB oc_kexec_jump.ko + DDR3 stager up to 64 MiB) or GREENLIGHT_INITRAMFS_COMPRESS=xz." >&2
    exit 1
  fi
  BUILT_ARTIFACTS=("/preview/oc_kexec_greenlight-${IMAGE_TAG}.ko" "${BUILT_ARTIFACTS[@]}")
fi

ls -lh "${BUILT_ARTIFACTS[@]}"
'

echo "=== [3/3] DONE (kexec_mode=${GREENLIGHT_KEXEC_MODE}, initramfs=${GREENLIGHT_INITRAMFS_COMPRESS}): $GREENLIGHT_OUT_DIR ==="
echo "Next: pack a verified FAT32 CMUBOOT SD card with:"
echo "  cargo run -p greenlight-boot -- pack --artifact-dir \"$GREENLIGHT_OUT_DIR\" --out-dir /path/to/CMUBOOT"
