#!/usr/bin/env bash
# Greenlight OS — ARMv7 Vivante GC2000 (etnaviv + kmsro) Mesa GBM/EGL/GLES2 Userspace Stager
#
# Stages a minimal, stripped ARMv7 hard-float Mesa + libdrm runtime into a standalone
# overlay directory + `greenlight-etnaviv-overlay.cpio.gz` so the fast-boot initramfs
# stays slim (~4 glibc libs) while Kodo Obsidian v1.3 gets hardware GLES2 on /dev/dri/card0
# (imx-drm KMS) + /dev/dri/renderD128 (etnaviv Vivante GC2000/GC320).
#
# Two supported modes:
#   --mode lean          (DEFAULT, recommended for 1 GiB CMU!)
#                        Cross-compiles Mesa 22.3.6 (Debian Bookworm source) for ARMv7
#                        Cortex-A9 NEON with ONLY `etnaviv,kmsro` Gallium drivers,
#                        GBM + EGL + GLES2, ZERO LLVM, ZERO Z3, ZERO ICU/libxml2,
#                        ZERO X11/Wayland, ZERO GLVND (~6-9 MiB uncompressed / ~2.5 MiB .cpio.gz).
#   --mode bookworm-deb  Fast (~10s) zero-compile staging from Debian Bookworm armhf .debs
#                        using ELF DT_NEEDED transitive closure + hardlink dedup.
#                        WARNING: Bookworm's 42-driver megadriver pulls libLLVM-15 + libz3 +
#                        libicudata (~162 MiB uncompressed / ~60 MiB .cpio.gz!). Use only for
#                        quick bench bring-up when RAM/bandwidth is unconstrained.
#
# Usage:
#   ./scripts/build-etnaviv-userspace.sh [--mode lean|bookworm-deb] [--out DIR] [--cpio PATH]
#
# All builds run cleanly inside Docker (`mazda-linux6-builder:latest`); host OS is untouched.

set -euo pipefail

MODE="lean"
OUT_DIR=""
CPIO_OUT=""
DOCKER_IMAGE="${DOCKER_IMAGE:-mazda-linux6-builder:latest}"
MESA_VER="${MESA_VER:-22.3.6}"
MESA_TARBALL_URL="${MESA_TARBALL_URL:-http://deb.debian.org/debian/pool/main/m/mesa/mesa_${MESA_VER}.orig.tar.gz}"
SCRATCH_ROOTFS="${SCRATCH_ROOTFS:-$HOME/.gemini/antigravity-cli/brain/3e5edaec-60c5-494a-8c76-db4c8f971f7d/scratch/greenlight-m0/arm-tools/rootfs}"
JOBS="${JOBS:-}"

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Options:
  --mode lean|bookworm-deb   Build/staging strategy (default: lean)
  --out DIR                  Staging overlay root directory (default: ./build/etnaviv-overlay-<mode>)
  --cpio PATH                Output .cpio.gz archive path (default: <out>/../greenlight-etnaviv-overlay-<mode>.cpio.gz)
  --image IMAGE              Docker builder image (default: ${DOCKER_IMAGE})
  --jobs N                   Parallel build jobs inside Docker (default: nproc)
  -h, --help                 Show this help
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --mode)
      MODE="${2:?--mode requires lean or bookworm-deb}"
      shift 2
      ;;
    --out)
      OUT_DIR="${2:?--out requires a directory path}"
      shift 2
      ;;
    --cpio)
      CPIO_OUT="${2:?--cpio requires a file path}"
      shift 2
      ;;
    --image)
      DOCKER_IMAGE="${2:?--image requires a Docker image name}"
      shift 2
      ;;
    --jobs)
      JOBS="${2:?--jobs requires an integer}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "$MODE" in
  lean|bookworm-deb) ;;
  *)
    echo "ERROR: unsupported --mode '$MODE' (expected 'lean' or 'bookworm-deb')" >&2
    exit 2
    ;;
esac

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
if [ -z "$OUT_DIR" ]; then
  OUT_DIR="$REPO_DIR/build/etnaviv-overlay-${MODE}"
fi
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"

if [ -z "$CPIO_OUT" ]; then
  CPIO_OUT="$(dirname "$OUT_DIR")/greenlight-etnaviv-overlay-${MODE}.cpio.gz"
fi
mkdir -p "$(dirname "$CPIO_OUT")"
CPIO_DIR="$(cd "$(dirname "$CPIO_OUT")" && pwd)"
CPIO_NAME="$(basename "$CPIO_OUT")"

echo "=== Greenlight Etnaviv ARMv7 Userspace Stager ==="
echo "  mode      : ${MODE}"
echo "  image     : ${DOCKER_IMAGE}"
echo "  overlay   : ${OUT_DIR}"
echo "  cpio.gz   : ${CPIO_DIR}/${CPIO_NAME}"

# Base runtime libraries guaranteed present in initramfs + greenlight-overlay.cpio.gz
# (never duplicated; libz.so.1 and libexpat.so.1 ARE staged so the etnaviv overlay is
# self-contained even before/without dbus-daemon or extra overlay binaries!).
BASE_ROOTFS_LIBS="ld-linux-armhf.so.3 libc.so.6 libm.so.6 libdl.so.2 libpthread.so.0 librt.so.1 libgcc_s.so.1 libstdc++.so.6"

if [ "$MODE" = "lean" ]; then
  docker run --rm \
    -v "${OUT_DIR}:/out" \
    -v "${CPIO_DIR}:/cpio_out" \
    -e MESA_VER="${MESA_VER}" \
    -e MESA_TARBALL_URL="${MESA_TARBALL_URL}" \
    -e CPIO_NAME="${CPIO_NAME}" \
    -e JOBS="${JOBS}" \
    -e BASE_ROOTFS_LIBS="${BASE_ROOTFS_LIBS}" \
    "${DOCKER_IMAGE}" bash -euo pipefail -c '
export DEBIAN_FRONTEND=noninteractive
NPROC="${JOBS:-$(nproc)}"

echo "[1/4] Installing Meson cross-build prerequisites + Bookworm armhf libdrm-dev/zlib/expat..."
apt-get update -qq
apt-get install -y -qq --no-install-recommends \
  ca-certificates curl xz-utils \
  meson ninja-build python3-mako pkg-config \
  gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf \
  libdrm-dev:armhf libdrm2:armhf libexpat1-dev:armhf zlib1g-dev:armhf >/dev/null

echo "[2/4] Downloading Mesa ${MESA_VER} source tarball..."
mkdir -p /tmp/mesa-src /tmp/mesa-build /tmp/mesa-install
curl -fsSL "${MESA_TARBALL_URL}" | tar -xz -C /tmp/mesa-src --strip-components=1

cat > /usr/local/bin/armhf-pkg-config << "PKGEOF"
#!/bin/sh
export PKG_CONFIG_LIBDIR=/usr/lib/arm-linux-gnueabihf/pkgconfig:/usr/share/pkgconfig
export PKG_CONFIG_PATH=
exec /usr/bin/pkg-config "$@"
PKGEOF
chmod +x /usr/local/bin/armhf-pkg-config

cat > /tmp/armhf-cross.ini << "CROSS"
[binaries]
c = '\''arm-linux-gnueabihf-gcc'\''
cpp = '\''arm-linux-gnueabihf-g++'\''
ar = '\''arm-linux-gnueabihf-ar'\''
strip = '\''arm-linux-gnueabihf-strip'\''
pkgconfig = '\''/usr/local/bin/armhf-pkg-config'\''
pkg-config = '\''/usr/local/bin/armhf-pkg-config'\''

[properties]
needs_exe_wrapper = true
pkg_config_libdir = '\''/usr/lib/arm-linux-gnueabihf/pkgconfig:/usr/share/pkgconfig'\''

[built-in options]
c_args = ['\''-mcpu=cortex-a9'\'', '\''-mfpu=neon'\'', '\''-mfloat-abi=hard'\'', '\''-Os'\'']
cpp_args = ['\''-mcpu=cortex-a9'\'', '\''-mfpu=neon'\'', '\''-mfloat-abi=hard'\'', '\''-Os'\'']

[host_machine]
system = '\''linux'\''
cpu_family = '\''arm'\''
cpu = '\''armv7l'\''
endian = '\''little'\''
CROSS

echo "[3/4] Cross-compiling lean Mesa ${MESA_VER} (etnaviv + kmsro, GBM+EGL+GLES2, ZERO LLVM/X11/Wayland)..."
PKG_CONFIG_LIBDIR=/usr/lib/arm-linux-gnueabihf/pkgconfig:/usr/share/pkgconfig \
meson setup /tmp/mesa-build /tmp/mesa-src \
  --cross-file /tmp/armhf-cross.ini \
  --prefix=/usr \
  --libdir=lib/arm-linux-gnueabihf \
  --buildtype=minsize \
  -Dstrip=true \
  -Dplatforms= \
  -Dgallium-drivers=etnaviv,kmsro \
  -Dvulkan-drivers= \
  -Dglx=disabled \
  -Dopengl=true \
  -Dgles1=disabled \
  -Dgles2=enabled \
  -Degl=enabled \
  -Dgbm=enabled \
  -Dglvnd=false \
  -Dshared-glapi=enabled \
  -Dllvm=disabled \
  -Dshared-llvm=disabled \
  -Dlibunwind=disabled \
  -Dlmsensors=disabled \
  -Dzstd=disabled \
  -Dshader-cache=disabled \
  -Dgallium-vdpau=disabled \
  -Dgallium-va=disabled \
  -Dgallium-xa=disabled \
  -Dgallium-nine=false \
  -Dgallium-opencl=disabled \
  -Dvalgrind=disabled \
  -Dbuild-tests=false

ninja -C /tmp/mesa-build -j"${NPROC}"
DESTDIR=/tmp/mesa-install ninja -C /tmp/mesa-build install >/dev/null

echo "[4/4] Staging minimal stripped runtime overlay + verifying ELF DT_NEEDED closure..."
rm -rf /out/*
mkdir -p /out/usr/lib/arm-linux-gnueabihf/dri

# Stage libdrm.so.2 + tiny self-contained deps (libexpat.so.1, libz.so.1) from Bookworm armhf
for sys_so in libdrm.so.2 libexpat.so.1 libz.so.1; do
  found=""
  for d in /usr/lib/arm-linux-gnueabihf /lib/arm-linux-gnueabihf; do
    if [ -e "${d}/${sys_so}" ]; then
      found="${d}/${sys_so}"
      break
    fi
  done
  if [ -z "$found" ]; then
    echo "ERROR: expected armhf runtime library missing: ${sys_so}" >&2
    exit 1
  fi
  cp -L "$found" "/out/usr/lib/arm-linux-gnueabihf/${sys_so}"
  arm-linux-gnueabihf-strip --strip-unneeded "/out/usr/lib/arm-linux-gnueabihf/${sys_so}" 2>/dev/null || true
done

# Stage lean Mesa GBM / EGL / GLES2 / glapi libraries (resolving versioned SONAME targets)
for so in libgbm.so.1 libEGL.so.1 libGLESv2.so.2 libglapi.so.0; do
  src="/tmp/mesa-install/usr/lib/arm-linux-gnueabihf/${so}"
  if [ ! -e "$src" ]; then
    echo "ERROR: expected Mesa library missing: $src" >&2
    exit 1
  fi
  cp -L "$src" "/out/usr/lib/arm-linux-gnueabihf/${so}"
  arm-linux-gnueabihf-strip --strip-unneeded "/out/usr/lib/arm-linux-gnueabihf/${so}" 2>/dev/null || true
done

# Stage DRI driver with preserved hardlink between etnaviv_dri.so and imx-drm_dri.so (kmsro!)
DRI_SRC="/tmp/mesa-install/usr/lib/arm-linux-gnueabihf/dri"
if [ ! -e "${DRI_SRC}/etnaviv_dri.so" ] || [ ! -e "${DRI_SRC}/imx-drm_dri.so" ]; then
  echo "ERROR: missing etnaviv_dri.so or imx-drm_dri.so in ${DRI_SRC}" >&2
  ls -la "${DRI_SRC}" >&2 || true
  exit 1
fi
cp -L "${DRI_SRC}/etnaviv_dri.so" /out/usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so
arm-linux-gnueabihf-strip --strip-unneeded /out/usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so 2>/dev/null || true
ln -f /out/usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so /out/usr/lib/arm-linux-gnueabihf/dri/imx-drm_dri.so
chmod 755 /out/usr/lib/arm-linux-gnueabihf/*.so* /out/usr/lib/arm-linux-gnueabihf/dri/*.so

# Verify ELF closure and guarantee zero LLVM / Z3 / ICU / X11 / Wayland bloat!
python3 - << "PYEOF"
import os, subprocess

base_ok = set(os.environ["BASE_ROOTFS_LIBS"].split())
staged_dir = "/out/usr/lib/arm-linux-gnueabihf"
staged_files = []
inodes = {}
for root, _, files in os.walk("/out"):
    for f in sorted(files):
        p = os.path.join(root, f)
        st = os.stat(p)
        dup = st.st_ino in inodes
        inodes.setdefault(st.st_ino, []).append(os.path.relpath(p, "/out"))
        staged_files.append((os.path.relpath(p, "/out"), p, st.st_size, dup))

staged_sonames = {os.path.basename(p) for _, p, _, _ in staged_files}
forbidden = ("libLLVM", "libz3", "libicu", "libxml2", "libxcb", "libX11", "libwayland", "libsensors")

print("=== Lean Etnaviv+kmsro Overlay Footprint ===")
total_bytes = 0
missing = set()
for rel, p, sz, dup in staged_files:
    note = " (hardlink)" if dup else ""
    if not dup:
        total_bytes += sz
    print(f"  {rel:52s} {sz/1024:8.1f} KiB{note}")
    out = subprocess.check_output(["arm-linux-gnueabihf-readelf", "-d", p], text=True)
    for line in out.splitlines():
        if "(NEEDED)" in line and "[" in line:
            dep = line.split("[")[1].split("]")[0]
            if any(dep.startswith(bad) for bad in forbidden):
                raise SystemExit(f"FAIL: forbidden dependency {dep} in {rel}!")
            if dep not in staged_sonames and dep not in base_ok:
                missing.add((rel, dep))

print(f"TOTAL UNIQUE UNCOMPRESSED: {total_bytes/1024/1024:.2f} MiB ({total_bytes} bytes)")
if missing:
    print("WARNING: unresolved non-base DT_NEEDED:", sorted(missing))
    raise SystemExit(1)
print("CLOSURE CHECK: 100% SATISFIED (ZERO LLVM / Z3 / ICU / X11 / Wayland deps!)")
PYEOF

(cd /out && find . -print0 | cpio --null -o --format=newc 2>/dev/null | gzip -9 > "/cpio_out/${CPIO_NAME}")
ls -lh "/cpio_out/${CPIO_NAME}"
'
else
  echo "WARNING: --mode bookworm-deb stages Debian Bookworm'\''s 42-driver Gallium megadriver"
  echo "         (~162 MiB uncompressed / ~60 MiB .cpio.gz due to libLLVM-15 + libz3 + libicudata)."
  echo "         Use --mode lean for production CMU builds!"

  docker run --rm \
    -v "${OUT_DIR}:/out" \
    -v "${CPIO_DIR}:/cpio_out" \
    -e CPIO_NAME="${CPIO_NAME}" \
    -e BASE_ROOTFS_LIBS="${BASE_ROOTFS_LIBS}" \
    "${DOCKER_IMAGE}" bash -euo pipefail -c '
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
mkdir -p /tmp/debs /tmp/root
cd /tmp/debs

apt-get download \
  libdrm2:armhf libdrm-amdgpu1:armhf libdrm-nouveau2:armhf libdrm-radeon1:armhf libdrm-etnaviv1:armhf \
  libgbm1:armhf libegl1:armhf libegl-mesa0:armhf libglvnd0:armhf \
  libgles2:armhf libglapi-mesa:armhf libgl1-mesa-dri:armhf \
  libwayland-server0:armhf libwayland-client0:armhf libxcb1:armhf libxcb-dri3-0:armhf \
  libxcb-present0:armhf libxcb-sync1:armhf libxcb-xfixes0:armhf libxcb-randr0:armhf \
  libxshmfence1:armhf libx11-xcb1:armhf libx11-6:armhf libxau6:armhf libxdmcp6:armhf \
  libxfixes3:armhf libxcb-dri2-0:armhf libxcb-shm0:armhf libsensors5:armhf \
  libllvm15:armhf libz3-4:armhf libedit2:armhf libbsd0:armhf libmd0:armhf \
  libxml2:armhf libicu72:armhf libatomic1:armhf \
  zlib1g:armhf libzstd1:armhf libexpat1:armhf libelf1:armhf libffi8:armhf libtinfo6:armhf liblzma5:armhf >/dev/null

for deb in *.deb; do
  dpkg-deb -x "$deb" /tmp/root
done

rm -rf /out/*
mkdir -p /out/usr/lib/arm-linux-gnueabihf/dri /out/usr/share/glvnd/egl_vendor.d /out/usr/share/drirc.d
cp -f /tmp/root/usr/share/glvnd/egl_vendor.d/50_mesa.json /out/usr/share/glvnd/egl_vendor.d/50_mesa.json
[ -f /tmp/root/usr/share/drirc.d/00-mesa-defaults.conf ] && \
  cp -f /tmp/root/usr/share/drirc.d/00-mesa-defaults.conf /out/usr/share/drirc.d/00-mesa-defaults.conf

python3 - << "PYEOF"
import os, shutil, subprocess

root = "/tmp/root"
base_ok = set(os.environ["BASE_ROOTFS_LIBS"].split())
search_dirs = [os.path.join(root, "usr/lib/arm-linux-gnueabihf"), os.path.join(root, "lib/arm-linux-gnueabihf")]
seeds = [
    ("libdrm.so.2", "usr/lib/arm-linux-gnueabihf/libdrm.so.2"),
    ("libgbm.so.1", "usr/lib/arm-linux-gnueabihf/libgbm.so.1"),
    ("libEGL.so.1", "usr/lib/arm-linux-gnueabihf/libEGL.so.1"),
    ("libEGL_mesa.so.0", "usr/lib/arm-linux-gnueabihf/libEGL_mesa.so.0"),
    ("libGLESv2.so.2", "usr/lib/arm-linux-gnueabihf/libGLESv2.so.2"),
    ("libglapi.so.0", "usr/lib/arm-linux-gnueabihf/libglapi.so.0"),
    ("dri/etnaviv_dri.so", "usr/lib/arm-linux-gnueabihf/dri/etnaviv_dri.so"),
    ("dri/imx-drm_dri.so", "usr/lib/arm-linux-gnueabihf/dri/imx-drm_dri.so"),
]

def needed(p):
    out = subprocess.check_output(["arm-linux-gnueabihf-readelf", "-d", p], text=True, stderr=subprocess.DEVNULL)
    return [line.split("[")[1].split("]")[0] for line in out.splitlines() if "(NEEDED)" in line and "[" in line]

seen, inodes, missing = set(), {}, set()
queue = [(name, os.path.join(root, rel)) for name, rel in seeds]
total_bytes = 0
unique_count = 0

while queue:
    name, path = queue.pop(0)
    if name in seen:
        continue
    seen.add(name)
    real = os.path.realpath(path)
    st = os.stat(real)
    dst = os.path.join("/out/usr/lib/arm-linux-gnueabihf", name)
    if st.st_ino in inodes:
        os.link(inodes[st.st_ino], dst)
    else:
        shutil.copy2(real, dst)
        os.chmod(dst, 0o755)
        inodes[st.st_ino] = dst
        total_bytes += st.st_size
        unique_count += 1
    for dep in needed(real):
        if dep in seen or dep in base_ok:
            continue
        found = next((os.path.join(d, dep) for d in search_dirs if os.path.exists(os.path.join(d, dep)) or os.path.islink(os.path.join(d, dep))), None)
        if found:
            queue.append((dep, found))
        else:
            missing.add(dep)

print(f"Bookworm .deb overlay: {unique_count} unique ELF libs, {total_bytes/1024/1024:.2f} MiB uncompressed, missing={sorted(missing)}")
if missing:
    raise SystemExit(1)
PYEOF

(cd /out && find . -print0 | cpio --null -o --format=newc 2>/dev/null | gzip -9 > "/cpio_out/${CPIO_NAME}")
ls -lh "/cpio_out/${CPIO_NAME}"
'
fi

echo "=== DONE: staged overlay at ${OUT_DIR} and archive at ${CPIO_DIR}/${CPIO_NAME} ==="
