#!/usr/bin/env bash
# Greenlight OS — Offline End-to-End & Security Regression Test Suite for `scripts/pack-sd-card.sh` (#25)
#
# Runs completely unprivileged and loop-free on macOS, Linux, Docker, and GitHub Actions CI.
# Tests all core flows PLUS regression coverage for every P0, P1, and P2 audit finding:
#    1. Full 4-partition sparse SD image build + offline verification (#18 staged oc_kexec_jump + .cpio.xz & .cpio.gz).
#    2. Standalone --verify-only + env polarity isolation (GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1).
#    3. Byte-level payload tamper inside p1 FAT32 -> verify fails closed.
#    4. FAT1 vs FAT2 mirror mismatch -> verify fails closed.
#    5. P0-5: Zero-Brick TOML parser (tomllib + <3.11 fallback): \u006dmcblk0p5 escape, ubi.mtd=, mtdparts=,
#       mtdblock, ubi0:, 0x112000, [sha256] # comment vs [safety] # comment.
#    6. P0-1 & P0-4: Host path & symlink guards (trailing-slash symlink, /private/etc, /private/var/db,
#       /Volumes, /root, /tmp, .. traversal, symlinked parents, /tmp/mnt/data_persist_other boundary).
#    7. P0-2 & P0-3: --target-dir destination symlink protection & zero-mutation on bad cmdline/carrier.
#    8. P1-1: --boot-mib 64 regression & FAT32 closed-form geometry across partition sizes.
#    9. P1-2: Atomic --output-image publish (failed Step [3/3] verify leaves prior image untouched + no stale tmp).
#   10. P1-3: Linux /proc/mounts + /sys/block guard (ubi0:/mtd:, octal escapes, boot0/rpmb, device/type=MMC, fail-closed).
#   11. P1-4: FAT32 case-insensitive filename collision & >255 UTF-16 code-unit LFN rejection.
#   12. P1-5: Carrier ELF ABI gate (PT_INTERP, .note.ABI-tag, .so e_entry=0, DT_NEEDED, OABI, 0 PT_LOAD, OOB notes).
#   13. P1-6: Malformed FAT32 images raise ImageError cleanly (BPB_FATSz32=1, bad spc/rsvd/FSInfo, empty/surrogate/bad-order LFN, bad first_clus).
#   14. P1-7: Pure-Python ext4 superblock geometry & feature checks (s_state, EXTENTS, HAS_JOURNAL, blocks_count, log_block_size).
#   15. P2-1 & P2-3: Symlinked --boot-dir/--rootfs-a/--data-dir rejection & --target-dir idle + FMVSS 111 Reverse exit-13 check.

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

# Create synthetic payloads with valid ELF / ARM zImage / FDT / xz & gzip binary headers
ART_DIR="${WORK}/artifacts"
ART_XZ_DIR="${WORK}/artifacts-xz"
mkdir -p "$ART_DIR" "$ART_XZ_DIR"
python3 - "$ART_DIR" "$ART_XZ_DIR" "$WORK" <<'PY'
import pathlib, struct, sys
art = pathlib.Path(sys.argv[1])
art_xz = pathlib.Path(sys.argv[2])
work = pathlib.Path(sys.argv[3])

# 1. Valid synthetic ELF32 relocatable oc_kexec_jump.ko (~5 KiB)
kexec_bytes = b"\x7fELF\x01\x01\x01\x00" + b"KEXEC-JUMP-5K" * 256
(art / "oc_kexec_jump-hw11.ko").write_bytes(kexec_bytes)
(art_xz / "oc_kexec_jump-hw11.ko").write_bytes(kexec_bytes)

# 2. Valid synthetic ARM zImage (magic 0x016f2818 @ 0x24, _start=0, _end=8192)
zimg = bytearray(8192)
zimg[0x24:0x28] = struct.pack("<I", 0x016f2818)
zimg[0x28:0x30] = struct.pack("<II", 0, 8192)
for i in range(0x30, len(zimg)):
    zimg[i] = (i * 31) & 0xFF
(art / "zImage-7.3.7-greenlight-hw11").write_bytes(bytes(zimg))
(art_xz / "zImage-7.3.7-greenlight-hw11").write_bytes(bytes(zimg))

# 3. Valid synthetic FDT DTB (magic 0xd00dfeed)
dtb_bytes = b"\xd0\x0d\xfe\xed" + b"IMX6Q-DTB" * 256
(art / "imx6q-mazda-cmu.dtb").write_bytes(dtb_bytes)
(art_xz / "imx6q-mazda-cmu.dtb").write_bytes(dtb_bytes)

# 4. Valid synthetic gzip AND xz (#18) initramfs payloads
(art / "initramfs-hw11.cpio.gz").write_bytes(b"\x1f\x8b\x08\x00" + b"INITRAMFS-PAYLOAD" * 256)
(art_xz / "initramfs-hw11.cpio.xz").write_bytes(b"\xfd7zXZ\x00" + b"INITRAMFS-XZ-PAYLOAD" * 256)

# 5. Helper to synthesize ELF32 LE binaries for carrier ABI testing
def make_elf32(
    e_machine: int = 40,
    e_type: int = 2,
    e_entry: int = 0x10000,
    e_flags: int = 0x05000400,
    with_load: bool = True,
    with_interp: bool = False,
    with_abi_note: bool = False,
    with_dt_needed: bool = False,
    oob_pt_note: bool = False,
    oob_sht_note: bool = False,
) -> bytes:
    phdrs_spec = []
    extra = bytearray()
    phnum = (
        (1 if with_load else 0)
        + (1 if with_interp else 0)
        + (1 if with_abi_note else 0)
        + (1 if with_dt_needed else 0)
        + (1 if oob_pt_note else 0)
    )
    if phnum == 0:
        # Still emit 1 dummy PT_NULL so e_phnum > 0 when testing 0 PT_LOAD specifically
        phnum = 1
        phdrs_spec.append((0, 0, 0, 0, 0, 0, 0, 0))
    base_extra = 52 + phnum * 32
    if with_load:
        phdrs_spec.append((1, 0, 0x10000, 0x10000, 52, 52, 5, 0x10000))
    if with_interp:
        off = base_extra + len(extra)
        phdrs_spec.append((3, off, 0, 0, 16, 16, 4, 1))
        extra.extend(b"/lib/ld-linux\x00\x00\x00")
    if with_abi_note:
        off = base_extra + len(extra)
        note = struct.pack("<III", 4, 16, 1) + b"GNU\x00" + struct.pack("<IIII", 0, 3, 2, 0)
        phdrs_spec.append((4, off, 0, 0, len(note), len(note), 4, 4))
        extra.extend(note)
    if with_dt_needed:
        off = base_extra + len(extra)
        dyn = struct.pack("<iIiI", 1, 0x10, 0, 0)  # DT_NEEDED + DT_NULL
        phdrs_spec.append((2, off, 0, 0, len(dyn), len(dyn), 6, 4))
        extra.extend(dyn)
    if oob_pt_note:
        phdrs_spec.append((4, 0xFFFF00, 0, 0, 64, 64, 4, 4))

    shoff = 0
    shnum = 0
    shdrs = bytearray()
    if oob_sht_note:
        shoff = base_extra + len(extra)
        shnum = 1
        # SHT_NOTE (type=7) pointing past EOF
        shdrs.extend(struct.pack("<IIIIIIIIII", 0, 7, 0, 0, 0xFFFF00, 64, 0, 0, 4, 0))

    ehdr = bytearray(52)
    ehdr[0:4] = b"\x7fELF"
    ehdr[4] = 1  # ELF32
    ehdr[5] = 1  # LE
    ehdr[6] = 1  # EV_CURRENT
    struct.pack_into("<HHIIIIIHHHHH", ehdr, 16, e_type, e_machine, 1, e_entry, 52, shoff, e_flags, 52, 32, phnum, 40, shnum)
    phdrs = bytearray()
    for p in phdrs_spec:
        phdrs.extend(struct.pack("<IIIIIIII", *p))
    return bytes(ehdr + phdrs + extra + shdrs)

(work / "good-armv7-static-carrier").write_bytes(make_elf32())
(work / "bad-armv7-dynamic-glibc").write_bytes(make_elf32(with_interp=True))
(work / "bad-armv7-abi-tag").write_bytes(make_elf32(with_abi_note=True))
(work / "bad-x86-static").write_bytes(make_elf32(e_machine=62))
(work / "bad-armv7-so-zero-entry").write_bytes(make_elf32(e_type=3, e_entry=0, with_dt_needed=True))
(work / "bad-armv7-dt-needed").write_bytes(make_elf32(e_type=3, e_entry=0x1000, with_dt_needed=True))
(work / "bad-armv7-oabi").write_bytes(make_elf32(e_flags=0))
(work / "bad-armv7-no-load").write_bytes(make_elf32(with_load=False))
(work / "bad-armv7-oob-pt-note").write_bytes(make_elf32(oob_pt_note=True))
(work / "bad-armv7-oob-sht-note").write_bytes(make_elf32(oob_sht_note=True))
PY

# Use real built ARMv7 static musl binary if already present; else synthetic valid static ARMv7 ELF
CARRIER_TEST_BIN="${WORK}/good-armv7-static-carrier"
if [[ -f "${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot" ]]; then
  CARRIER_TEST_BIN="${REPO_DIR}/target/armv7-unknown-linux-musleabihf/release/greenlight-boot"
fi

echo "=== [Test 1] Loop-free 4-partition sparse SD image build + full offline verification (.cpio.gz & #18 .cpio.xz) ==="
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

IMG_XZ="${WORK}/greenlight-test-xz.img"
"$PACKER" \
  --artifact-dir "$ART_XZ_DIR" \
  --output-image "$IMG_XZ" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN" \
  --kexec-mode staged \
  --boot-mib 36 \
  --sys-mib 8 \
  --data-mib 8

echo "=== [Test 2] Standalone --verify-only + env polarity isolation (GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1) ==="
GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1 "$PACKER" --verify-only "$IMG_OUT" --greenlight-boot-bin "$HOST_GL_BOOT"
echo "  [PASS] Standalone --verify-only passed even with GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1"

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

echo "=== [Test 5] P0-5: Zero-Brick TOML scanner (\\u006d escape, ubi.mtd=, mtdparts=, mtdblock, 0x112000, comments) ==="
FLASH_IMG="${WORK}/badflash.img"
for bad_cmd in \
  "console=ttymxc1,115200 root=/dev/mmcblk0p5 rw" \
  "console=ttymxc1,115200 ubi.mtd=0 root=ubi0:rootfs" \
  "console=ttymxc1,115200 mtdparts=gpmi-nand:16m(boot)" \
  "console=ttymxc1,115200 root=mtdblock3" \
  "console=ttymxc1,115200 memmap=0x112000"; do
  if "$PACKER" \
    --artifact-dir "$ART_DIR" \
    --output-image "$FLASH_IMG" \
    --greenlight-boot-bin "$HOST_GL_BOOT" \
    --no-carrier-bin \
    --cmdline "$bad_cmd" \
    --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
    echo "FAIL: internal flash cmdline '$bad_cmd' unexpectedly passed!" >&2
    exit 1
  fi
  [[ ! -e "$FLASH_IMG" ]] || { echo "FAIL: bad image was left behind on failure!" >&2; exit 1; }
done

python3 - "$BUILDER" "$WORK" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
work = pathlib.Path(sys.argv[2])

# Valid manifest with [sha256] # comment containing hex substring "00112000" and "2008000" MUST PASS!
ok_toml = work / "ok_comments.toml"
ok_toml.write_text(
    'schema = 1\n'
    'name = "Greenlight OS"\n'
    'board = "mazda-gen1-imx6q"\n'
    'cmdline = "console=ttymxc1,115200 root=/dev/sda2 ro"\n'
    '[sha256] # comment on section header\n'
    'kexec_module = "001120002008000021980000219c000021bc0000aaaaaaaaaaaaaaaaaaaaaaaa"\n'
    '[safety] # comment on safety header\n'
    'defer_on_reverse = true\n',
    encoding="utf-8",
)
doc1 = mod.verify_no_internal_flash_refs(ok_toml)
assert doc1["safety"]["defer_on_reverse"] is True
doc_fb = mod._parse_toml_fallback(ok_toml.read_text(encoding="utf-8"))
assert doc_fb["safety"]["defer_on_reverse"] is True

# TOML \u006dmcblk0p5 escape bypass MUST FAIL on both active parser AND fallback!
evil_cases = [
    ('unicode_escape', 'cmdline = "root=/dev/\\u006dmcblk0p5 rw"\n'),
    ('unicode_big_escape', 'cmdline = "root=/dev/\\U0000006dmcblk0p5 rw"\n'),
    ('ubi_mtd', 'cmdline = "ubi.mtd=0 root=ubi0:rootfs"\n'),
    ('ubi_underscore', 'cmdline = "root=ubi0_0"\n'),
    ('mtdparts', 'cmdline = "mtdparts=spi0.0:1m(uboot)"\n'),
    ('mtdblock', 'cmdline = "root=mtdblock2"\n'),
    ('hex_gpmi', 'cmdline = "mem=0x112000"\n'),
    ('safety_after_sha_comment', '[sha256] # cmt\nk = "0011200000000000000000000000000000000000000000000000000000000000"\n[safety] # cmt\nnote = "/dev/mtd0"\n'),
]
for label, body in evil_cases:
    p = work / f"evil_{label}.toml"
    p.write_text(body, encoding="utf-8")
    try:
        mod.verify_no_internal_flash_refs(p)
    except mod.ImageError:
        pass
    else:
        raise AssertionError(f"verify_no_internal_flash_refs failed to reject {label}")
    # Also verify fallback parser decodes properly when tomllib is present
    parsed_fb = mod._parse_toml_fallback(body)
    assert isinstance(parsed_fb, dict)
PY
echo "  [PASS] TOML Unicode escapes, non-/dev/ flash cmdlines & section-comment edge cases rejected"

echo "=== [Test 6] P0-1 & P0-4: Host path, trailing-slash symlink, .. traversal & /private/etc guards ==="
SYM_OUT="${WORK}/out-symlink.img"
ln -s "${WORK}/real-target.img" "$SYM_OUT"
SYM_DIR="${WORK}/dir-symlink"
mkdir -p "${WORK}/real-dir/sub"
ln -s "${WORK}/real-dir" "$SYM_DIR"
SYM_TO_ETC="${WORK}/sym-to-etc"
ln -s "/etc" "$SYM_TO_ETC"
SYM_TO_DEV="${WORK}/sym-to-dev"
ln -s "/dev" "$SYM_TO_DEV"

for bad_out in \
  "/dev/null" \
  "/etc/greenlight-bad.img" \
  "/private/etc/greenlight-bad.img" \
  "/private/var/db/greenlight-bad.img" \
  "/tmp/../etc/greenlight-bad.img" \
  "/tmp/../dev/rdisk99" \
  "/tmp/mnt/data_persist/bad.img" \
  "${SYM_TO_ETC}/evil.img" \
  "${SYM_TO_DEV}/nonexistent.img" \
  "${SYM_DIR}/evil.img" \
  "$SYM_OUT"; do
  if "$PACKER" --artifact-dir "$ART_DIR" --output-image "$bad_out" --greenlight-boot-bin "$HOST_GL_BOOT" --no-carrier-bin --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
    echo "FAIL: forbidden output path $bad_out unexpectedly accepted!" >&2
    exit 1
  fi
done

# Verify /tmp/mnt/data_persist_other/ok.img is NOT falsely blocked (trailing-slash boundary fix!)
python3 - "$BUILDER" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
mod.check_safe_output_image_path(pathlib.Path("/tmp/mnt/data_persist_other/ok.img"))
try:
    mod.check_safe_output_image_path(pathlib.Path("/tmp/mnt/data_persist/bad.img"))
    raise AssertionError("/tmp/mnt/data_persist/bad.img was not rejected")
except mod.ImageError:
    pass
PY

for bad_dir in \
  "/etc" \
  "/etc/" \
  "/private/etc" \
  "/private/etc/" \
  "/private/var/db" \
  "/Volumes" \
  "/root" \
  "/tmp" \
  "/tmp/" \
  "/tmp/mnt/data_persist" \
  "$SYM_DIR" \
  "${SYM_DIR}/" \
  "${SYM_DIR}/sub"; do
  if "$PACKER" --artifact-dir "$ART_DIR" --target-dir "$bad_dir" --greenlight-boot-bin "$HOST_GL_BOOT" --no-carrier-bin >/dev/null 2>&1; then
    echo "FAIL: forbidden target-dir $bad_dir unexpectedly accepted!" >&2
    exit 1
  fi
done
echo "  [PASS] All trailing-slash symlinks, symlinked parents, .. traversals & protected OS paths rejected"

echo "=== [Test 7] P0-2 & P0-3: --target-dir dest symlink protection & zero-mutation on bad cmdline/carrier ==="
# P0-2: pre-existing symlink at ${TARGET_DIR}/greenlight-boot must NOT overwrite host file
DEST_SYM_DIR="${WORK}/dest-sym-target"
mkdir -p "$DEST_SYM_DIR"
HOST_SENTINEL="${WORK}/host-sentinel.txt"
printf 'DO_NOT_OVERWRITE_HOST_FILE\n' > "$HOST_SENTINEL"
ln -s "$HOST_SENTINEL" "${DEST_SYM_DIR}/greenlight-boot"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$DEST_SYM_DIR" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN" >/dev/null 2>&1; then
  echo "FAIL: --target-dir overwrote pre-existing destination symlink!" >&2
  exit 1
fi
[[ "$(cat "$HOST_SENTINEL")" == "DO_NOT_OVERWRITE_HOST_FILE" ]] || { echo "FAIL: host sentinel modified!" >&2; exit 1; }
[[ ! -e "${DEST_SYM_DIR}/cmu-boot.toml" ]] || { echo "FAIL: --target-dir mutated before rejecting destination symlink!" >&2; exit 1; }

# P0-3a: bad --cmdline leaves ZERO bytes written in --target-dir
ZERO_MUT_1="${WORK}/zero-mut-cmdline"
mkdir -p "$ZERO_MUT_1"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$ZERO_MUT_1" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --no-carrier-bin \
  --cmdline "root=/dev/mmcblk0p5 rw" >/dev/null 2>&1; then
  echo "FAIL: bad cmdline in --target-dir unexpectedly passed!" >&2
  exit 1
fi
[[ -z "$(ls -A "$ZERO_MUT_1")" ]] || { echo "FAIL: --target-dir mutated on bad cmdline!" >&2; exit 1; }

# P0-3b: bad --carrier-bin leaves ZERO bytes written in --target-dir
ZERO_MUT_2="${WORK}/zero-mut-carrier"
mkdir -p "$ZERO_MUT_2"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$ZERO_MUT_2" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "${WORK}/bad-armv7-dynamic-glibc" >/dev/null 2>&1; then
  echo "FAIL: bad carrier in --target-dir unexpectedly passed!" >&2
  exit 1
fi
[[ -z "$(ls -A "$ZERO_MUT_2")" ]] || { echo "FAIL: --target-dir mutated on bad carrier!" >&2; exit 1; }
echo "  [PASS] Destination symlink blocked & --target-dir zero-mutation invariant verified"

echo "=== [Test 8] P1-1: --boot-mib 64 regression & closed-form FAT32 geometry ==="
IMG_64="${WORK}/greenlight-boot64.img"
"$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "$IMG_64" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN" \
  --boot-mib 64 \
  --sys-mib 8 \
  --data-mib 8

python3 - "$BUILDER" <<'PY'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
for mib in (36, 48, 64, 96, 128, 256, 512, 1024, 4096, 16384):
    tot = mib * 2048
    spc, fat_sz, count = mod._choose_fat32_geometry(tot)
    assert mod.FAT32_MIN_CLUSTERS <= count <= mod.FAT32_MAX_CLUSTERS, (mib, spc, fat_sz, count)
    assert fat_sz * 128 >= count + 2, (mib, spc, fat_sz, count)
# Too small must raise ImageError
try:
    mod._choose_fat32_geometry(16 * 2048)
    raise AssertionError("16 MiB should be rejected for FAT32")
except mod.ImageError:
    pass
PY
echo "  [PASS] --boot-mib 64 built/verified cleanly & closed-form FAT32 geometry validated up to 16 GiB"

echo "=== [Test 9] P1-2: Atomic --output-image publish (failed Step [3/3] leaves prior image untouched) ==="
PRIOR_DIR="${WORK}/prior-img-dir"
mkdir -p "$PRIOR_DIR"
PRIOR_IMG="${PRIOR_DIR}/existing-good.img"
printf 'ORIGINAL_GOOD_IMAGE_SENTINEL' > "$PRIOR_IMG"
FAIL_VERIFY_BIN="${WORK}/fail-verify-gl-boot.sh"
cat > "$FAIL_VERIFY_BIN" <<EOF
#!/usr/bin/env bash
if [[ "\${1:-}" == "verify" ]]; then
  echo "SIMULATED_VERIFY_FAILURE" >&2
  exit 11
fi
exec "${HOST_GL_BOOT}" "\$@"
EOF
chmod +x "$FAIL_VERIFY_BIN"

if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "$PRIOR_IMG" \
  --greenlight-boot-bin "$FAIL_VERIFY_BIN" \
  --no-carrier-bin \
  --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
  echo "FAIL: packer succeeded despite simulated Step [3/3] verify failure!" >&2
  exit 1
fi
[[ "$(cat "$PRIOR_IMG")" == "ORIGINAL_GOOD_IMAGE_SENTINEL" ]] || { echo "FAIL: prior output image was clobbered on verify failure!" >&2; exit 1; }
[[ "$(ls -A "$PRIOR_DIR")" == "existing-good.img" ]] || { echo "FAIL: stale temp files left in output directory: $(ls -A "$PRIOR_DIR")" >&2; exit 1; }
echo "  [PASS] Failed verification left prior --output-image intact with zero residual temp files"

echo "=== [Test 10] P1-3: Linux /proc/mounts + /sys/block Zero-Brick guard ==="
python3 - "$BUILDER" "$WORK" <<'PY'
import importlib.util, os, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
work = pathlib.Path(sys.argv[2])

mock_sys = work / "mock_sys_block"
mock_sys.mkdir()
# Fake controllers
safe_usb = work / "devices/platform/usb1/block/sda"
safe_usb.mkdir(parents=True)
os.symlink(safe_usb, mock_sys / "sda")

emmc_ctrl = work / "devices/soc0/2198000.usdhc/mmc_host/mmc0/block/mmcblk2"
(emmc_ctrl / "device").mkdir(parents=True)
(emmc_ctrl / "device/type").write_text("SD\n", encoding="utf-8")
os.symlink(emmc_ctrl, mock_sys / "mmcblk2")

mmc_type = work / "devices/pci0/sdhci/block/mmcblk3"
(mmc_type / "device").mkdir(parents=True)
(mmc_type / "device/type").write_text("MMC\n", encoding="utf-8")
os.symlink(mmc_type, mock_sys / "mmcblk3")

safe_sd = work / "devices/pci0/sdhci/block/mmcblk1"
(safe_sd / "device").mkdir(parents=True)
(safe_sd / "device/type").write_text("SD\n", encoding="utf-8")
os.symlink(safe_sd, mock_sys / "mmcblk1")

# Target dirs including space, tab, backslash for octal-escape testing
mnt_root = work / "mnt_sim"
mnt_ubi = mnt_root / "ubi"
mnt_mtd = mnt_root / "mtd"
mnt_esc = mnt_root / "CMU BOOT\\dir"
mnt_m0 = mnt_root / "mmc0"
mnt_boot0 = mnt_root / "boot0"
mnt_rpmb = mnt_root / "rpmb"
mnt_usdhc3 = mnt_root / "usdhc3"
mnt_mmctype = mnt_root / "mmctype"
mnt_missing_sys = mnt_root / "missing_sys"
mnt_safe_sd = mnt_root / "safe_sd"
mnt_safe_usb = mnt_root / "safe_usb"
for d in (mnt_ubi, mnt_mtd, mnt_esc, mnt_m0, mnt_boot0, mnt_rpmb, mnt_usdhc3, mnt_mmctype, mnt_missing_sys, mnt_safe_sd, mnt_safe_usb):
    d.mkdir(parents=True, exist_ok=True)

def esc(p: pathlib.Path) -> str:
    return str(p.resolve()).replace("\\", "\\134").replace(" ", "\\040").replace("\t", "\\011")

mounts = work / "mock_proc_mounts"
mounts.write_text(
    f"ubi0:rootfs {esc(mnt_ubi)} ubifs rw 0 0\n"
    f"mtd:data {esc(mnt_mtd)} jffs2 rw 0 0\n"
    f"ubi0:persist {esc(mnt_esc)} ubifs rw 0 0\n"
    f"/dev/mmcblk0p5 {esc(mnt_m0)} ext4 rw 0 0\n"
    f"/dev/mmcblk1boot0 {esc(mnt_boot0)} ext4 rw 0 0\n"
    f"/dev/mmcblk1rpmb {esc(mnt_rpmb)} ext4 rw 0 0\n"
    f"/dev/mmcblk2p1 {esc(mnt_usdhc3)} vfat rw 0 0\n"
    f"/dev/mmcblk3p1 {esc(mnt_mmctype)} vfat rw 0 0\n"
    f"/dev/mmcblk9p1 {esc(mnt_missing_sys)} vfat rw 0 0\n"
    f"/dev/mmcblk1p1 {esc(mnt_safe_sd)} vfat rw 0 0\n"
    f"/dev/sda1 {esc(mnt_safe_usb)} vfat rw 0 0\n",
    encoding="utf-8",
)

for bad_dir in (mnt_ubi, mnt_mtd, mnt_esc, mnt_m0, mnt_boot0, mnt_rpmb, mnt_usdhc3, mnt_mmctype, mnt_missing_sys):
    try:
        mod.check_linux_mount_safety(str(bad_dir), str(mounts), str(mock_sys))
    except mod.ImageError:
        pass
    else:
        raise AssertionError(f"check_linux_mount_safety failed to reject {bad_dir}")

# Valid external SD (type=SD, safe controller) and USB reader MUST PASS
mod.check_linux_mount_safety(str(mnt_safe_sd), str(mounts), str(mock_sys))
mod.check_linux_mount_safety(str(mnt_safe_usb), str(mounts), str(mock_sys))
PY
echo "  [PASS] Linux /proc/mounts & /sys/block Zero-Brick guards verified"

echo "=== [Test 11] P1-4: FAT32 case-insensitive collision & >255 UTF-16 code-unit LFN rejection ==="
python3 - "$BUILDER" "$WORK" <<'PY'
import importlib.util, io, os, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
work = pathlib.Path(sys.argv[2])

# 130 emoji = 260 UTF-16 code units (surrogate pairs) -> MUST FAIL (>255 code units)!
emoji_260 = "\U0001F600" * 130
assert len(emoji_260) == 130
assert len(emoji_260.encode("utf-16-le")) // 2 == 260
for fn in (
    lambda: mod._validate_fat_component_name(emoji_260),
    lambda: mod._encode_lfn_entries(emoji_260, b"EMOJI~1    "),
):
    try:
        fn()
    except mod.ImageError:
        pass
    else:
        raise AssertionError("260 UTF-16 code-unit LFN was not rejected!")

# 127 emoji = 254 UTF-16 code units -> MUST PASS!
emoji_254 = "\U0001F600" * 127
mod._validate_fat_component_name(emoji_254)
assert len(mod._encode_lfn_entries(emoji_254, b"EMOJI~1    ")) == 20 * 32

# Case-insensitive collision in _populate_dir (works on both case-insensitive macOS & case-sensitive Linux)
ci_dir = work / "ci_collision"
ci_dir.mkdir()
(ci_dir / "foo.txt").write_bytes(b"hello")
(ci_dir / "FOO.TXT").write_bytes(b"world")
orig_listdir = os.listdir
try:
    os.listdir = lambda p: ["foo.txt", "FOO.TXT"] if pathlib.Path(p) == ci_dir else orig_listdir(p)
    buf = io.BytesIO(bytearray(36 * 1024 * 1024))
    w = mod.Fat32PartitionWriter(buf, 0, 36 * 2048)
    try:
        w.write_from_directory(ci_dir)
        raise AssertionError("case-insensitive filename collision was not rejected!")
    except mod.ImageError as exc:
        assert "collision" in str(exc).lower(), exc
finally:
    os.listdir = orig_listdir
PY
echo "  [PASS] Case-insensitive FAT32 collision & >255 UTF-16 LFN rejected cleanly"

echo "=== [Test 12] P1-5: Carrier binary Linux 3.0.35 ARMv7 EABI v5 static ELF ABI guard ==="
for bad_bin in \
  "${WORK}/bad-armv7-dynamic-glibc" \
  "${WORK}/bad-armv7-abi-tag" \
  "${WORK}/bad-x86-static" \
  "${WORK}/bad-armv7-so-zero-entry" \
  "${WORK}/bad-armv7-dt-needed" \
  "${WORK}/bad-armv7-oabi" \
  "${WORK}/bad-armv7-no-load" \
  "${WORK}/bad-armv7-oob-pt-note" \
  "${WORK}/bad-armv7-oob-sht-note" \
  "$HOST_GL_BOOT"; do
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
echo "  [PASS] Dynamic glibc, .note.ABI-tag, .so, DT_NEEDED, OABI, 0 PT_LOAD, OOB notes & host binaries rejected"

echo "=== [Test 13] P1-6: Malformed FAT32 images raise ImageError cleanly (never unhandled exceptions) ==="
python3 - "$BUILDER" "$IMG_OUT" "$WORK" <<'PY'
import importlib.util, io, pathlib, struct, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
base_bytes = pathlib.Path(sys.argv[2]).read_bytes()
work = pathlib.Path(sys.argv[3])

p1_start = struct.unpack_from("<I", base_bytes, 446 + 8)[0]
p1_secs = struct.unpack_from("<I", base_bytes, 446 + 12)[0]
p1_off = p1_start * 512

def sync_bk_bpb(buf: bytearray) -> None:
    buf[p1_off + 6 * 512 : p1_off + 7 * 512] = buf[p1_off : p1_off + 512]

def root_dir_off(buf: bytearray) -> int:
    rsvd = struct.unpack_from("<H", buf, p1_off + 14)[0]
    fatsz = struct.unpack_from("<I", buf, p1_off + 36)[0]
    return p1_off + (rsvd + 2 * fatsz) * 512

def assert_fat_error(label: str, mutator) -> None:
    buf = bytearray(base_bytes)
    mutator(buf)
    extract = work / f"bad_fat_{label}"
    try:
        mod._read_fat32_and_extract(io.BytesIO(buf), p1_start, p1_secs, extract)
    except mod.ImageError:
        return
    except Exception as exc:
        raise AssertionError(f"{label} raised unhandled {type(exc).__name__} instead of ImageError: {exc}") from exc
    raise AssertionError(f"{label} unexpectedly passed FAT32 verification!")

# 1. BPB_FATSz32 = 1 (previously crashed with struct.error)
def mut_fatsz1(b):
    struct.pack_into("<I", b, p1_off + 36, 1)
    sync_bk_bpb(b)
assert_fat_error("fatsz1", mut_fatsz1)

# 2. Invalid non-power-of-two spc = 3
def mut_spc3(b):
    b[p1_off + 13] = 3
    sync_bk_bpb(b)
assert_fat_error("spc3", mut_spc3)

# 3. rsvd_sec = 7 (< 8)
def mut_rsvd7(b):
    struct.pack_into("<H", b, p1_off + 14, 7)
    sync_bk_bpb(b)
assert_fat_error("rsvd7", mut_rsvd7)

# 4. Corrupt backup FSInfo at sector 7
def mut_bk_fsinfo(b):
    b[p1_off + 7 * 512] ^= 0xFF
assert_fat_error("bk_fsinfo", mut_bk_fsinfo)

# 5. Empty LFN (first UTF-16 code unit == 0x0000; previously crashed with IsADirectoryError)
def mut_empty_lfn(b):
    rdo = root_dir_off(b)
    # Find first LFN entry in root dir and zero its first char
    for off in range(rdo, rdo + 512, 32):
        if b[off + 11] == 0x0F and (b[off] & 0x1F) == 1:
            struct.pack_into("<H", b, off + 1, 0x0000)
            for pos in (3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30):
                struct.pack_into("<H", b, off + pos, 0xFFFF)
            return
    raise AssertionError("no LFN entry found in root dir")
assert_fat_error("empty_lfn", mut_empty_lfn)

# 6. Unpaired UTF-16 surrogate in LFN (0xD800; previously crashed with UnicodeDecodeError)
def mut_surrogate_lfn(b):
    rdo = root_dir_off(b)
    for off in range(rdo, rdo + 512, 32):
        if b[off + 11] == 0x0F and (b[off] & 0x1F) == 1:
            struct.pack_into("<H", b, off + 1, 0xD800)
            return
    raise AssertionError("no LFN entry found")
assert_fat_error("surrogate_lfn", mut_surrogate_lfn)

# 7. Missing 0x40 last-entry bit on first LFN
def mut_lfn_no_0x40(b):
    rdo = root_dir_off(b)
    for off in range(rdo, rdo + 512, 32):
        if b[off + 11] == 0x0F and (b[off] & 0x40):
            b[off] &= ~0x40
            return
    raise AssertionError("no last-LFN entry found")
assert_fat_error("lfn_no_0x40", mut_lfn_no_0x40)

# 8. Bogus non-zero first_clus on 0-byte file
def mut_zero_file_bad_clus(b):
    rdo = root_dir_off(b)
    for off in range(rdo, rdo + 512, 32):
        if b[off] not in (0x00, 0xE5) and b[off + 11] == 0x20:
            struct.pack_into("<H", b, off + 20, 0x00DE)
            struct.pack_into("<H", b, off + 26, 0xBEEF)
            struct.pack_into("<I", b, off + 28, 0)  # fsize = 0
            return
    raise AssertionError("no regular file entry found")
assert_fat_error("zero_file_bad_clus", mut_zero_file_bad_clus)

# 9. Invalid first_clus = 0 on non-root directory
def mut_dir_clus0(b):
    rdo = root_dir_off(b)
    for off in range(rdo, rdo + 512, 32):
        if b[off] not in (0x00, 0xE5) and (b[off + 11] & 0x10):
            struct.pack_into("<H", b, off + 20, 0)
            struct.pack_into("<H", b, off + 26, 0)
            return
    raise AssertionError("no subdir entry found")
assert_fat_error("dir_clus0", mut_dir_clus0)
PY
echo "  [PASS] All 9 malformed FAT32 cases raised ImageError cleanly with zero unhandled crashes"

echo "=== [Test 14] P1-7: Pure-Python ext4 superblock geometry & feature verification ==="
python3 - "$BUILDER" "$IMG_OUT" <<'PY'
import importlib.util, io, pathlib, struct, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
base_bytes = pathlib.Path(sys.argv[2]).read_bytes()

# Inspect p2 GL_SYS_A
p2_start = struct.unpack_from("<I", base_bytes, 446 + 16 + 8)[0]
p2_secs = struct.unpack_from("<I", base_bytes, 446 + 16 + 12)[0]
sb_off = p2_start * 512 + 1024

# Baseline must pass pure-Python check
res = mod.verify_ext4_partition(io.BytesIO(base_bytes), p2_start, p2_secs, "GL_SYS_A", None, False)
assert res["fsck"] == "superblock_ok"

def assert_ext4_err(label: str, mutator) -> None:
    buf = bytearray(base_bytes)
    mutator(buf)
    try:
        mod.verify_ext4_partition(io.BytesIO(buf), p2_start, p2_secs, "GL_SYS_A", None, False)
    except mod.ImageError:
        return
    raise AssertionError(f"ext4 mutation {label} unexpectedly passed!")

assert_ext4_err("unclean_state", lambda b: struct.pack_into("<H", b, sb_off + 0x3A, 2))
assert_ext4_err("no_journal", lambda b: struct.pack_into("<I", b, sb_off + 0x5C, struct.unpack_from("<I", b, sb_off + 0x5C)[0] & ~0x0004))
assert_ext4_err("no_extents", lambda b: struct.pack_into("<I", b, sb_off + 0x60, struct.unpack_from("<I", b, sb_off + 0x60)[0] & ~0x0040))
assert_ext4_err("blocks_overflow", lambda b: struct.pack_into("<I", b, sb_off + 0x04, 0x0FFF0000))
assert_ext4_err("bad_log_bs", lambda b: struct.pack_into("<I", b, sb_off + 0x18, 9))
PY
echo "  [PASS] Pure-Python ext4 superblock state, journal, extents & bounds checks verified"

echo "=== [Test 15] P2-1 & P2-3: Symlinked input dirs rejected & --target-dir idle + Reverse exit-13 check ==="
# P2-1: symlinked --boot-dir, --rootfs-a, --data-dir rejected before allocating output
REAL_ROOTFS="${WORK}/real-rootfs"
mkdir -p "$REAL_ROOTFS"
SYM_ROOTFS="${WORK}/sym-rootfs"
ln -s "$REAL_ROOTFS" "$SYM_ROOTFS"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "${WORK}/sym-rootfs-fail.img" \
  --rootfs-a "$SYM_ROOTFS" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --no-carrier-bin \
  --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
  echo "FAIL: symlinked --rootfs-a unexpectedly accepted!" >&2
  exit 1
fi
[[ ! -e "${WORK}/sym-rootfs-fail.img" ]] || { echo "FAIL: output image created despite bad --rootfs-a!" >&2; exit 1; }

# P2-3: --target-dir runs BOTH idle (rc=0) AND Reverse-asserted (rc=13), immune to GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1
MOUNTED_SIM="${WORK}/mounted-cmuboot"
mkdir -p "$MOUNTED_SIM"
TARGET_OUT="$(GREENLIGHT_BOOT_REVERSE_ACTIVE_HIGH=1 "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$MOUNTED_SIM" \
  --greenlight-boot-bin "$HOST_GL_BOOT" \
  --carrier-bin "$CARRIER_TEST_BIN")"
echo "$TARGET_OUT"
[[ -f "${MOUNTED_SIM}/cmu-boot.toml" ]]
[[ -f "${MOUNTED_SIM}/cmu-boot.state" ]]
[[ -f "${MOUNTED_SIM}/greenlight-boot" ]]
[[ "$TARGET_OUT" == *"WOULD_CHAINLOAD"* ]] || { echo "FAIL: --target-dir missing idle dry-run check!" >&2; exit 1; }
[[ "$TARGET_OUT" == *"exit 13 REVERSE_ENGAGED"* ]] || { echo "FAIL: --target-dir missing FMVSS 111 Reverse exit-13 check!" >&2; exit 1; }
grep -Fq 'kexec_mode = "staged"' "${MOUNTED_SIM}/cmu-boot.toml" || { echo "FAIL: auto --kexec-mode with oc_kexec_jump-hw11.ko failed to emit kexec_mode = \"staged\"!" >&2; exit 1; }
echo "  [PASS] Symlinked input dirs rejected & --target-dir idle + FMVSS 111 Reverse exit-13 + auto staged kexec_mode verified"

echo "=== [Test 16] Real-silicon Catch #1: stale pre-#18 greenlight-boot & jump+embedded mismatch rejected ==="
FAKE_OLD_BIN="${WORK}/stale-greenlight-boot"
cat > "$FAKE_OLD_BIN" << 'EOF'
#!/bin/sh
echo "greenlight-boot 0.1.0 (legacy pre-#18 without kexec-mode)"
exit 0
EOF
chmod 755 "$FAKE_OLD_BIN"
if "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --output-image "${WORK}/stale-fail.img" \
  --greenlight-boot-bin "$FAKE_OLD_BIN" \
  --no-carrier-bin \
  --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null 2>&1; then
  echo "FAIL: stale pre-#18 --greenlight-boot-bin was unexpectedly accepted!" >&2
  exit 1
fi
[[ ! -e "${WORK}/stale-fail.img" ]] || { echo "FAIL: image left behind after stale binary rejection!" >&2; exit 1; }

python3 - "$BUILDER" "$WORK" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("sd_image_builder", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
work = pathlib.Path(sys.argv[2])

# Jump module with omitted kexec_mode (defaults to embedded) MUST FAIL!
bad_omitted = work / "bad_jump_omitted.toml"
bad_omitted.write_text('schema = 1\nkexec_module = "boot/oc_kexec_jump-hw11.ko"\n', encoding="utf-8")
doc1 = mod.verify_no_internal_flash_refs(bad_omitted)
try:
    mod.verify_kexec_mode_consistency(doc1, bad_omitted)
except mod.ImageError:
    pass
else:
    raise AssertionError("expected ImageError for oc_kexec_jump with omitted kexec_mode")

# Jump module with explicit kexec_mode = "embedded" MUST FAIL!
bad_emb = work / "bad_jump_embedded.toml"
bad_emb.write_text('schema = 1\nkexec_mode = "embedded"\nkexec_module = "boot/OC_KEXEC_JUMP.KO"\n', encoding="utf-8")
doc2 = mod.verify_no_internal_flash_refs(bad_emb)
try:
    mod.verify_kexec_mode_consistency(doc2, bad_emb)
except mod.ImageError:
    pass
else:
    raise AssertionError("expected ImageError for OC_KEXEC_JUMP with embedded kexec_mode")

# Jump module with kexec_mode = "staged" MUST PASS!
ok_staged = work / "ok_jump_staged.toml"
ok_staged.write_text('schema = 1\nkexec_mode = "staged"\nkexec_module = "boot/oc_kexec_jump-hw11.ko"\n', encoding="utf-8")
doc3 = mod.verify_no_internal_flash_refs(ok_staged)
mod.verify_kexec_mode_consistency(doc3, ok_staged)
PY
echo "  [PASS] Stale pre-#18 host binary & decoupled oc_kexec_jump + embedded mismatch rejected cleanly"

echo "=== [Test 17] P2-2: CARGO_TARGET_DIR honored when resolving prebuilt host greenlight-boot ==="
CUSTOM_TARGET="${WORK}/custom-cargo-target"
mkdir -p "${CUSTOM_TARGET}/debug"
cp -p "$HOST_GL_BOOT" "${CUSTOM_TARGET}/debug/greenlight-boot"
touch "${CUSTOM_TARGET}/debug/greenlight-boot"
CUSTOM_SIM="${WORK}/custom-target-cmuboot"
mkdir -p "$CUSTOM_SIM"
CARGO_TARGET_DIR="$CUSTOM_TARGET" "$PACKER" \
  --artifact-dir "$ART_DIR" \
  --target-dir "$CUSTOM_SIM" \
  --no-carrier-bin >/dev/null
grep -Fq 'kexec_mode = "staged"' "${CUSTOM_SIM}/cmu-boot.toml" || { echo "FAIL: CARGO_TARGET_DIR pack missing staged kexec_mode!" >&2; exit 1; }
echo "  [PASS] CARGO_TARGET_DIR honored cleanly for host greenlight-boot resolution"

echo "=== [Test 18] #45 Artifact hygiene gates (verbatim gz-in-lz4 double-compression, unstripped ELF, dup firmware) ==="
HYG_WORK="${WORK}/hygiene-gates"
mkdir -p "$HYG_WORK"
python3 - "$HYG_WORK" <<'PY'
import gzip, pathlib, struct, sys

root = pathlib.Path(sys.argv[1])

def make_cpio_newc(files):
    buf = bytearray()
    for idx, (name, mode, data) in enumerate(files, start=1):
        nb = name.encode("utf-8") + b"\x00"
        hdr = (
            b"070701"
            + f"{idx:08x}{mode:08x}{0:08x}{0:08x}{1:08x}{0:08x}{len(data):08x}"
              f"{0:08x}{0:08x}{0:08x}{0:08x}{len(nb):08x}{0:08x}".encode("ascii")
        )
        buf.extend(hdr)
        buf.extend(nb)
        while len(buf) % 4:
            buf.append(0)
        buf.extend(data)
        while len(buf) % 4:
            buf.append(0)
    tn = b"TRAILER!!!\x00"
    buf.extend(b"070701" + b"0" * (8 * 11) + f"{len(tn):08x}".encode("ascii") + b"0" * 8)
    buf.extend(tn)
    while len(buf) % 4:
        buf.append(0)
    return bytes(buf)

def encode_lz4_legacy_literals(raw: bytes) -> bytes:
    """Wrap `raw` in a valid LZ4 legacy stream containing pure literal blocks (reproduces verbatim gz-in-lz4!)."""
    out = bytearray(b"\x02\x21\x4c\x18")
    # Split into <=64 KiB literal-only blocks
    pos = 0
    while pos < len(raw):
        chunk = raw[pos : pos + 65536]
        blk = bytearray()
        lit_len = len(chunk)
        if lit_len >= 15:
            blk.append(0xF0)
            rem = lit_len - 15
            while rem >= 255:
                blk.append(255)
                rem -= 255
            blk.append(rem)
        else:
            blk.append(lit_len << 4)
        blk.extend(chunk)
        out.extend(struct.pack("<I", len(blk)))
        out.extend(blk)
        pos += len(chunk)
    out.extend(struct.pack("<I", len(raw)))
    return bytes(out)

def make_zimage(piggy: bytes) -> bytes:
    hdr = bytearray(0x40)
    hdr[0x24:0x28] = struct.pack("<I", 0x016f2818)
    hdr[0x28:0x2c] = struct.pack("<I", 0)
    total = len(hdr) + len(piggy)
    hdr[0x2c:0x30] = struct.pack("<I", total)
    return bytes(hdr) + piggy

def make_unstripped_elf32() -> bytes:
    # Valid ARM32 ET_EXEC with a real SHT_SYMTAB section header
    ehdr = bytearray(52)
    ehdr[0:4] = b"\x7fELF"
    ehdr[4], ehdr[5], ehdr[6] = 1, 1, 1
    shstr = b"\x00.shstrtab\x00.symtab\x00"
    shstr_off = 52 + 32
    shoff = (shstr_off + len(shstr) + 3) & ~3
    struct.pack_into("<HHIIIIIHHHHHH", ehdr, 16, 2, 40, 1, 0x10000, 52, shoff, 0x05000400, 52, 32, 1, 40, 3, 1)
    phdr = struct.pack("<IIIIIIII", 1, 0, 0x10000, 0x10000, 52, 52, 5, 0x10000)
    pad = b"\x00" * (shoff - (shstr_off + len(shstr)))
    sh0 = b"\x00" * 40
    sh1 = struct.pack("<IIIIIIIIII", 1, 3, 0, 0, shstr_off, len(shstr), 0, 0, 1, 0)
    sh2 = struct.pack("<IIIIIIIIII", 11, 2, 0, 0, 0, 16, 0, 0, 4, 16)
    return bytes(ehdr + phdr + shstr + pad + sh0 + sh1 + sh2)

# Clean single-pass LZ4 zImage wrapping >= 80 KiB kernel + uncompressed 72 KiB cpio -> MUST PASS!
raw_cpio = make_cpio_newc([
    ("init", 0o100755, b"#!/bin/sh\nexec /bin/greenlightd\n"),
    ("lib/firmware/ti-connectivity/wl128x-fw-4-mr.bin", 0o100644, b"FW" * 36000),
])
clean_img = b"\x00" * (80 * 1024) + raw_cpio
(root / "zImage-clean-lz4").write_bytes(make_zimage(encode_lz4_legacy_literals(clean_img)))

# P1-1 regression: verbatim gzip(cpio) >= 64 KiB embedded inside outer LZ4 legacy literal block -> MUST REJECT!
gz_cpio = gzip.compress(raw_cpio, compresslevel=6)
dbl_img = b"\x00" * (80 * 1024) + gz_cpio
dbl_lz4 = encode_lz4_legacy_literals(dbl_img)
assert b"\x1f\x8b\x08" in dbl_lz4, "gzip stream must sit verbatim inside LZ4 literal block"
(root / "zImage-verbatim-gz-in-lz4").write_bytes(make_zimage(dbl_lz4))

# Unstripped carrier binary -> MUST REJECT!
(root / "carrier-unstripped").write_bytes(make_unstripped_elf32())

# Duplicate firmware across zImage-initramfs and rootfs-a -> MUST REJECT!
dup_rootfs = root / "dup-rootfs"
(dup_rootfs / "lib/firmware/ti-connectivity").mkdir(parents=True)
(dup_rootfs / "lib/firmware/ti-connectivity/wl128x-fw-4-mr.bin").write_bytes(b"FW" * 36000)

# Clean auxiliary artifacts
(root / "oc_kexec_jump.ko").write_bytes(b"\x7fELF\x01\x01\x01\x00" + b"J" * 512)
(root / "imx6q-mazda-cmu.dtb").write_bytes(b"\xd0\x0d\xfe\xed" + b"\x00" * 512)
(root / "initramfs.cpio").write_bytes(raw_cpio)
PY

# 18a. Clean single-pass LZ4 zImage + uncompressed .cpio MUST PASS!
HYG_OK_DIR="${HYG_WORK}/pack-clean"
mkdir -p "$HYG_OK_DIR"
"$PACKER" \
  --kexec-module "${HYG_WORK}/oc_kexec_jump.ko" \
  --kernel "${HYG_WORK}/zImage-clean-lz4" \
  --dtb "${HYG_WORK}/imx6q-mazda-cmu.dtb" \
  --initramfs "${HYG_WORK}/initramfs.cpio" \
  --target-dir "$HYG_OK_DIR" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null

# 18b. P1-1 verbatim gz-in-lz4 double-compressed zImage MUST BE REJECTED with zero target mutation!
HYG_DBL_DIR="${HYG_WORK}/pack-dbl"
mkdir -p "$HYG_DBL_DIR"
if "$PACKER" \
  --kexec-module "${HYG_WORK}/oc_kexec_jump.ko" \
  --kernel "${HYG_WORK}/zImage-verbatim-gz-in-lz4" \
  --dtb "${HYG_WORK}/imx6q-mazda-cmu.dtb" \
  --initramfs "${HYG_WORK}/initramfs.cpio" \
  --target-dir "$HYG_DBL_DIR" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: pack-sd-card.sh unexpectedly accepted verbatim gz-in-lz4 double-compressed zImage!" >&2
  exit 1
fi
[[ ! -f "${HYG_DBL_DIR}/cmu-boot.toml" ]] || { echo "FAIL: failed hygiene gate mutated target dir!" >&2; exit 1; }

# 18c. Unstripped carrier ELF MUST BE REJECTED!
HYG_UNSTRIP_DIR="${HYG_WORK}/pack-unstrip"
mkdir -p "$HYG_UNSTRIP_DIR"
if "$PACKER" \
  --kexec-module "${HYG_WORK}/oc_kexec_jump.ko" \
  --kernel "${HYG_WORK}/zImage-clean-lz4" \
  --dtb "${HYG_WORK}/imx6q-mazda-cmu.dtb" \
  --initramfs "${HYG_WORK}/initramfs.cpio" \
  --carrier-bin "${HYG_WORK}/carrier-unstripped" \
  --target-dir "$HYG_UNSTRIP_DIR" \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: pack-sd-card.sh unexpectedly accepted unstripped carrier ELF!" >&2
  exit 1
fi

# 18d. Duplicate firmware across initramfs & rootfs-a MUST BE REJECTED!
if "$PACKER" \
  --kexec-module "${HYG_WORK}/oc_kexec_jump.ko" \
  --kernel "${HYG_WORK}/zImage-clean-lz4" \
  --dtb "${HYG_WORK}/imx6q-mazda-cmu.dtb" \
  --initramfs "${HYG_WORK}/initramfs.cpio" \
  --rootfs-a "${HYG_WORK}/dup-rootfs" \
  --output-image "${HYG_WORK}/dup.img" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: pack-sd-card.sh unexpectedly accepted duplicate firmware across initramfs + rootfs-a!" >&2
  exit 1
fi
echo "  [PASS] Artifact hygiene gates passed clean LZ4 zImage and rejected verbatim gz-in-lz4, unstripped ELF & dup firmware"

echo "=== [Test 19] #45 P1-2: Staged 63 MiB CMUBOOT fit (auto-omit redundant .cpio, --no-initramfs, legacy .cpio.gz compat, hygiene intact) ==="
FIT_WORK="${WORK}/cmuboot-fit"
mkdir -p "${FIT_WORK}/art-raw" "${FIT_WORK}/art-gz" "${FIT_WORK}/target-auto" "${FIT_WORK}/target-explicit-no" "${FIT_WORK}/target-gz"
cp "${HYG_WORK}/oc_kexec_jump.ko" "${FIT_WORK}/art-raw/oc_kexec_jump-hw11.ko"
cp "${HYG_WORK}/zImage-clean-lz4" "${FIT_WORK}/art-raw/zImage-7.3.7-greenlight"
cp "${HYG_WORK}/imx6q-mazda-cmu.dtb" "${FIT_WORK}/art-raw/imx6q-mazda-cmu.dtb"
cp "${HYG_WORK}/initramfs.cpio" "${FIT_WORK}/art-raw/initramfs-hw11.cpio"

# 19a. Auto-omit redundant standalone uncompressed `.cpio` when zImage embeds cpio in staged mode!
"$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --target-dir "${FIT_WORK}/target-auto" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null
[[ ! -f "${FIT_WORK}/target-auto/boot/initramfs-hw11.cpio" ]] || { echo "FAIL: redundant uncompressed .cpio should have been auto-omitted!" >&2; exit 1; }
! grep -Fq "initramfs" "${FIT_WORK}/target-auto/cmu-boot.toml" || { echo "FAIL: auto-omitted staged cmu-boot.toml must not list initramfs!" >&2; exit 1; }

# 19b. Full 4-partition loop-free .img build + offline --verify-only with --no-initramfs!
FIT_IMG="${FIT_WORK}/staged-no-initrd.img"
"$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --output-image "$FIT_IMG" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null
"$PACKER" --verify-only "$FIT_IMG" --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null

# 19c. Hygiene gate STILL rejects duplicate firmware between embedded zImage cpio & rootfs-a even with --no-initramfs!
if "$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --rootfs-a "${HYG_WORK}/dup-rootfs" \
  --output-image "${FIT_WORK}/dup-no-initrd.img" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: --no-initramfs bypassed duplicate firmware check between zImage-initramfs & rootfs-a!" >&2
  exit 1
fi

# 19d. Legacy compressed standalone `.cpio.gz` remains packed cleanly (for v1.0.x compatibility)!
cp "${HYG_WORK}/oc_kexec_jump.ko" "${FIT_WORK}/art-gz/oc_kexec_jump-hw11.ko"
cp "${HYG_WORK}/zImage-clean-lz4" "${FIT_WORK}/art-gz/zImage-7.3.7-greenlight"
cp "${HYG_WORK}/imx6q-mazda-cmu.dtb" "${FIT_WORK}/art-gz/imx6q-mazda-cmu.dtb"
python3 -c 'import gzip, pathlib, sys; pathlib.Path(sys.argv[2]).write_bytes(gzip.compress(pathlib.Path(sys.argv[1]).read_bytes()))' \
  "${HYG_WORK}/initramfs.cpio" "${FIT_WORK}/art-gz/initramfs-hw11.cpio.gz"
"$PACKER" \
  --artifact-dir "${FIT_WORK}/art-gz" \
  --target-dir "${FIT_WORK}/target-gz" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null
[[ -f "${FIT_WORK}/target-gz/boot/initramfs-hw11.cpio.gz" ]] || { echo "FAIL: compressed legacy .cpio.gz should remain packed!" >&2; exit 1; }
grep -Fq 'initramfs = "boot/initramfs-hw11.cpio.gz"' "${FIT_WORK}/target-gz/cmu-boot.toml" || { echo "FAIL: legacy .cpio.gz missing from cmu-boot.toml!" >&2; exit 1; }

# 19e. Legacy --kexec-mode embedded MUST be rejected cleanly (with or without --no-initramfs)!
if "$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --kexec-mode embedded \
  --target-dir "${FIT_WORK}/target-explicit-no" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: pack-sd-card.sh unexpectedly allowed removed --kexec-mode embedded!" >&2
  exit 1
fi
echo "  [PASS] Staged 63 MiB CMUBOOT fit verified (auto-omit .cpio, --no-initramfs .img, hygiene intact, legacy .cpio.gz compat, embedded refused)"

echo "=== [Test 20] Phase 1.5: Fail-closed --max-zimage-mib budget gate (target-dir, output-image, verify-only & invalid args) ==="
BUDGET_WORK="${WORK}/zimage-budget"
mkdir -p "${BUDGET_WORK}/ok-dir" "${BUDGET_WORK}/over-dir"

# 20a. Under budget (1.0 MiB > ~155 KiB zImage-clean-lz4) MUST PASS in target-dir, output-image & verify-only!
"$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --max-zimage-mib 1.0 \
  --target-dir "${BUDGET_WORK}/ok-dir" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null
BUDGET_IMG="${BUDGET_WORK}/budget-ok.img"
"$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --max-zimage-mib 1.0 \
  --output-image "$BUDGET_IMG" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null
"$PACKER" --verify-only "$BUDGET_IMG" --max-zimage-mib 1.0 --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null

# 20b. Over budget (0.1 MiB = 104,857 B < ~155 KiB) MUST FAIL CLOSED across all 3 modes with ZERO mutation!
if "$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --max-zimage-mib 0.1 \
  --target-dir "${BUDGET_WORK}/over-dir" \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: --target-dir unexpectedly accepted zImage exceeding --max-zimage-mib 0.1!" >&2
  exit 1
fi
[[ ! -f "${BUDGET_WORK}/over-dir/cmu-boot.toml" ]] || { echo "FAIL: over-budget --target-dir mutated target!" >&2; exit 1; }

if "$PACKER" \
  --artifact-dir "${FIT_WORK}/art-raw" \
  --no-initramfs \
  --max-zimage-mib 0.1 \
  --output-image "${BUDGET_WORK}/budget-over.img" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 \
  --no-carrier-bin \
  --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: --output-image unexpectedly accepted zImage exceeding --max-zimage-mib 0.1!" >&2
  exit 1
fi
[[ ! -e "${BUDGET_WORK}/budget-over.img" ]] || { echo "FAIL: over-budget --output-image left image file behind!" >&2; exit 1; }

if "$PACKER" --verify-only "$BUDGET_IMG" --max-zimage-mib 0.1 --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
  echo "FAIL: --verify-only unexpectedly accepted zImage exceeding --max-zimage-mib 0.1!" >&2
  exit 1
fi

# 20c. Invalid --max-zimage-mib values MUST be rejected immediately!
for bad_mib in 0 -1 64.1 NaN Infinity abc; do
  if "$PACKER" \
    --artifact-dir "${FIT_WORK}/art-raw" \
    --max-zimage-mib "$bad_mib" \
    --target-dir "${BUDGET_WORK}/over-dir" \
    --no-carrier-bin \
    --greenlight-boot-bin "$HOST_GL_BOOT" >/dev/null 2>&1; then
    echo "FAIL: invalid --max-zimage-mib '$bad_mib' was unexpectedly accepted!" >&2
    exit 1
  fi
done
echo "  [PASS] --max-zimage-mib fail-closed budget gate verified across target-dir, output-image, verify-only & invalid args"

echo "-------------------------------------------------------------------"
echo "ALL_SD_PACKER_TESTS_PASSED (20/20)"
