#!/usr/bin/env bash
# Greenlight OS — Offline End-to-End Test Suite for `scripts/pack-sd-card.sh` (#25)
#
# Runs completely unprivileged and loop-free on macOS, Linux, Docker, and GitHub Actions CI.
# Tests:
#   1. Full 4-partition sparse SD image build + offline verification (MBR, FAT32 CMUBOOT,
#      ext4 GL_SYS_A/B/GL_DATA, fsck_msdos/e2fsck when present, greenlight-boot verify & dry-run,
#      FMVSS 111 Reverse -> exit 13, static ARMv7 carrier ELF check).
#   2. Standalone --verify-only pass.
#   3. Byte-level payload tamper inside p1 FAT32 -> verify fails closed!
#   4. FAT1 vs FAT2 mirror mismatch -> verify fails closed!
#   5. Zero-brick internal-flash reference in cmdline -> fails closed!
#   6. Zero-brick host safety: refuses /dev/null, symlinks, /etc, /tmp/mnt/data_persist!
#   7. Carrier binary ABI guard: rejects dynamic ELF (PT_INTERP) & non-ARM host binary!
#   8. Direct --target-dir packing & verification mode.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PACKER="${SCRIPT_DIR}/pack-sd-card.sh"
BUILDER="${SCRIPT_DIR}/sd_image_builder.py"

if ! command -v cargo >/dev/null 2>&1 && [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
  export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
fi

WORK="$(mktemp -d -t gl-sd-pack-test.XXXXXX)"
trap 'rm -rf "$WORK"' EXIT

echo "=== Building host greenlight-boot for offline SD-packer tests ==="
cargo build --manifest-path "${REPO_DIR}/Cargo.toml" -p greenlight-boot --quiet
HOST_GL_BOOT="${REPO_DIR}/target/debug/greenlight-boot"

# Create synthetic payloads with valid ELF / ARM zImage / FDT / gzip binary headers
ART_DIR="${WORK}/artifacts"
mkdir -p "$ART_DIR"
python3 - "$ART_DIR" "$WORK" <<'PY'
import pathlib, struct, sys
art = pathlib.Path(sys.argv[1])
work = pathlib.Path(sys.argv[2])

# 1. Valid synthetic ELF32 relocatable oc_kexec_jump.ko
(art / "oc_kexec_jump-hw11.ko").write_bytes(b"\x7fELF\x01\x01\x01\x00" + b"KEXEC-JUMP-5K" * 256)

# 2. Valid synthetic ARM zImage (magic 0x016f2818 @ 0x24, _start=0, _end=8192)
zimg = bytearray(8192)
zimg[0x24:0x28] = struct.pack("<I", 0x016f2818)
zimg[0x28:0x30] = struct.pack("<II", 0, 8192)
for i in range(0x30, len(zimg)):
    zimg[i] = (i * 31) & 0xFF
(art / "zImage-7.3.7-greenlight-hw11").write_bytes(bytes(zimg))

# 3. Valid synthetic FDT DTB (magic 0xd00dfeed)
(art / "imx6q-mazda-cmu.dtb").write_bytes(b"\xd0\x0d\xfe\xed" + b"IMX6Q-DTB" * 256)

# 4. Valid synthetic gzip initramfs
(art / "initramfs-hw11.cpio.gz").write_bytes(b"\x1f\x8b\x08\x00" + b"INITRAMFS-PAYLOAD" * 256)

# 5. Minimal valid static ELF32 LE ARM executable (EM_ARM=40, 1 PT_LOAD, 0 PT_INTERP, 0 .note.ABI-tag)
def make_elf32(e_machine: int, with_interp: bool, with_abi_note: bool) -> bytes:
    phnum = 1 + (1 if with_interp else 0) + (1 if with_abi_note else 0)
    ehdr = bytearray(52)
    ehdr[0:4] = b"\x7fELF"
    ehdr[4] = 1  # ELF32
    ehdr[5] = 1  # LE
    ehdr[6] = 1  # EV_CURRENT
    struct.pack_into("<HHI", ehdr, 16, 2, e_machine, 1)  # ET_EXEC, machine, version
    struct.pack_into("<IIIHHHHH", ehdr, 28, 52, 0, 0x05000400, 52, 32, phnum, 40, 0)
    phdrs = bytearray()
    # PT_LOAD
    phdrs.extend(struct.pack("<IIIIIIII", 1, 0, 0x10000, 0x10000, 52, 52, 5, 0x10000))
    extra = bytearray()
    if with_interp:
        phdrs.extend(struct.pack("<IIIIIIII", 3, 52 + phnum * 32, 0, 0, 16, 16, 4, 1))
        extra.extend(b"/lib/ld-linux\x00\x00\x00")
    if with_abi_note:
        note_off = 52 + phnum * 32 + len(extra)
        note = struct.pack("<III", 4, 16, 1) + b"GNU\x00" + struct.pack("<IIII", 0, 3, 2, 0)
        phdrs.extend(struct.pack("<IIIIIIII", 4, note_off, 0, 0, len(note), len(note), 4, 4))
        extra.extend(note)
    return bytes(ehdr + phdrs + extra)

(work / "good-armv7-static-carrier").write_bytes(make_elf32(40, False, False))
(work / "bad-armv7-dynamic-glibc").write_bytes(make_elf32(40, True, False))
(work / "bad-armv7-abi-tag").write_bytes(make_elf32(40, False, True))
(work / "bad-x86-static").write_bytes(make_elf32(62, False, False))
PY

# Use real built ARMv7 static musl binary if already present; else synthetic valid static ARMv7 ELF
CARRIER_TEST_BIN="${WORK}/good-armv7-static-carrier"
if [[ -f "${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot" ]]; then
  CARRIER_TEST_BIN="${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot"
fi

echo "=== [Test 1] Loop-free 4-partition sparse SD image build + full offline verification ==="
IMG_OUT="${WORK}/greenlight-test-sd.img"
"$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "$IMG_OUT" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN" \
  --cmdline "console=ttymxc1,115200 cma=96M loglevel=3 root=/dev/sda2 ro" \
  --boot-mib 36 \
  --sys-mib 8 \
  --data-mib 8

echo "=== [Test 2] Standalone --verify-only ==="
"$PACKER" --verify-only "$IMG_OUT" --greenlight-boot-bin "$HOST_GL_BOOT"

echo "=== [Test 3] Tamper detection: corrupting 1 byte of initramfs inside p1 FAT32 fails closed ==="
TAMPER_IMG="${WORK}/tampered.img"
cp "$IMG_OUT" "$TAMPER_IMG"
python3 - "$TAMPER_IMG" <<'PY'
import pathlib, sys
p = pathlib.Path(sys.argv[1])
data = bytearray(p.read_bytes())
idx = data.find(b"INITRAMFS-PAYLOAD")
assert idx > 0, "expected initramfs payload bytes in image"
data[idx] ^= 0xFF
p.write_bytes(data)
PY
if "$PACKER" --verify-only "$TAMPER_IMG" --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: tampered SD image unexpectedly passed verification!" >&2
  exit 1
fi
echo "  [PASS] Tampered payload inside p1 FAT32 rejected cleanly"

echo "=== [Test 4] FAT1 != FAT2 mirror corruption fails closed ==="
BADFAT_IMG="${WORK}/badfat.img"
cp "$IMG_OUT" "$BADFAT_IMG"
python3 - "$BADFAT_IMG" <<'PY'
import pathlib, struct, sys
p = pathlib.Path(sys.argv[1])
data = bytearray(p.read_bytes())
p1_start = struct.unpack_from("<I", data, 446 + 8)[0]
fat1_off = (p1_start + 32) * 512
data[fat1_off + 12] ^= 0x01  # corrupt 1 byte of FAT1 only
p.write_bytes(data)
PY
if "$PACKER" --verify-only "$BADFAT_IMG" --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: FAT1/FAT2 mismatch unexpectedly passed!" >&2
  exit 1
fi
echo "  [PASS] FAT1/FAT2 mirror mismatch rejected cleanly"

echo "=== [Test 5] Zero-Brick guard rejects internal flash reference in cmdline ==="
FLASH_IMG="${WORK}/badflash.img"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "$FLASH_IMG" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --no-carrier-bin \
  --cmdline "console=ttymxc1,115200 root=/dev/mmcblk0p5 rw" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
  echo "FAIL: internal flash cmdline reference unexpectedly passed!" >&2
  exit 1
fi
[[ ! -e "$FLASH_IMG" ]] || { echo "FAIL: bad image was left behind on failure!" >&2; exit 1; }
echo "  [PASS] Internal flash reference (/dev/mmcblk0p5) rejected with zero residual image"

echo "=== [Test 6] Zero-Brick host path & symlink safety guards ==="
SYM_OUT="${WORK}/out-symlink.img"
ln -s "${WORK}/real-target.img" "$SYM_OUT"
for bad_out in "/dev/null" "/etc/greenlight-bad.img" "$SYM_OUT"; do
  if "$PACKER" --artifact-dir "$ART_DIR" --output-image "$bad_out" --greenlight-boot-bin "$HOST_GL_BOOT" --no-carrier-bin --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
    echo "FAIL: forbidden output path $bad_out unexpectedly accepted!" >&2
    exit 1
  fi
done
SYM_DIR="${WORK}/dir-symlink"
mkdir -p "${WORK}/real-dir"
ln -s "${WORK}/real-dir" "$SYM_DIR"
for bad_dir in "/etc" "/tmp/mnt/data_persist" "$SYM_DIR"; do
  if "$PACKER" --artifact-dir "$ART_DIR" --target-dir "$bad_dir" --greenlight-boot-bin "$HOST_GL_BOOT" --no-carrier-bin >/dev/null 2>&1; then
    echo "FAIL: forbidden target-dir $bad_dir unexpectedly accepted!" >&2
    exit 1
  fi
done
echo "  [PASS] Forbidden device/system/symlink host paths rejected"

echo "=== [Test 7] Carrier binary Linux 3.0.35 ARMv7 static ELF ABI guard ==="
for bad_bin in "${WORK}/bad-armv7-dynamic-glibc" "${WORK}/bad-armv7-abi-tag" "${WORK}/bad-x86-static" "$HOST_GL_BOOT"; do
  if "$PACKER" \
    --artifact-dir "$ART_DIR" \
    --output-image "${WORK}/abi-fail.img" \
    --greenlight-boot-bin "$HOST_GL_BOOT" \
    --carrier-bin "$bad_bin" \
    --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
    echo "FAIL: incompatible carrier binary $bad_bin unexpectedly accepted!" >&2
    exit 1
  fi
done
echo "  [PASS] Dynamic glibc, .note.ABI-tag, x86_64, and host binaries rejected as carrier binary"

echo "=== [Test 8] Direct --target-dir packing & verification mode ==="
MOUNTED_SIM="${WORK}/mounted-cmuboot"
mkdir -p "$MOUNTED_SIM"
"$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$MOUNTED_SIM" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN"
[[ -f "${MOUNTED_SIM}/cmu-boot.toml" ]]
[[ -f "${MOUNTED_SIM}/cmu-boot.state" ]]
[[ -f "${MOUNTED_SIM}/greenlight-boot" ]]
echo "  [PASS] Direct --target-dir mode packed & verified cleanly"

echo "-------------------------------------------------------------------"
echo "ALL_SD_PACKER_TESTS_PASSED (8/8)"
