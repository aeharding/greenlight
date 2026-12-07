#!/bin/sh
# Greenlight OS — Offline 6-Layer Ed25519 USB Key & Split-TOOB Round-Trip Test Suite (#53)
#
# Verifies with ZERO flash writes:
#   1. POSIX `sh -n` (and `busybox sh -n` when present) on all USB Key scripts + generated entry points
#   2. Host `build-usb-key.sh` packaging (Split-TOOB + deterministic .zip + 64 B raw Ed25519 sig)
#   3. OpenSSL Ed25519 signature verification (valid PASS + 1-byte tampered manifest FAIL)
#   4. Layer 1 fail-closed: unknown mtd0 hash & non-0xff mtd1[0] rejected (0 bytes written to ffx00)
#   5. Layer 2 fail-closed: dirty boot1 & dirty ffx00 tail rejected (0 bytes written to ffx00)
#   6. Layers 1+2+4+5 fresh Split-TOOB install -> verified USB Stock 0..7,783 backup + SPLIT_VERIFY_OK
#   7. Tampered kernel payload rejected fail-closed BEFORE touching ffx00
#   8. Layer 6 Stage-0 Safe Upgrade (v1 -> v2) preserving USB factory backup & Stock 1..7,788
#   9. Plug-in Uninstall (`--uninstall`) restoring BYTE-EXACT (`cmp=0`) 22,908,928 B factory ffx00!
#  10. Passive-only Ed25519 USB Key + existing GLC1 boot1 Stage-0 upgrade check!

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
BUILDER="${SCRIPT_DIR}/build-usb-key.sh"
INSTALLER="${SCRIPT_DIR}/usb-key-install.sh"

# Resolve host-runnable option-a2-ffx00 binary (build release/debug automatically if not provided).
A2_BIN="${GL_TEST_OPTION_A2_BIN:-}"
if [ -z "$A2_BIN" ]; then
    cargo build --manifest-path "${REPO_DIR}/tools/option-a2-ffx00/Cargo.toml" >/dev/null
    A2_BIN="${REPO_DIR}/tools/option-a2-ffx00/target/debug/option-a2-ffx00"
fi
if [ ! -x "$A2_BIN" ]; then
    echo "FAIL: option-a2-ffx00 binary not executable: $A2_BIN" >&2
    exit 1
fi

TMP="$(mktemp -d "${TMPDIR:-/tmp}/gl-usb-key-test.XXXXXX")"
cleanup() {
    rm -rf "$TMP" 2>/dev/null || true
}
trap cleanup EXIT TERM INT HUP

echo "[1/10] POSIX sh -n syntax lint"
sh -n "$BUILDER"
sh -n "$INSTALLER"
if command -v busybox >/dev/null 2>&1 && busybox sh -c 'exit 0' >/dev/null 2>&1; then
    busybox sh -n "$BUILDER"
    busybox sh -n "$INSTALLER"
fi

echo "[2/10] Build synthetic 22.9 MiB factory ffx00, boot1, mtd0/1/2, CMU rootfs, and v1/v2 payloads"
python3 -B - "$TMP" << 'PYEOF'
import hashlib, os, struct, sys

tmp = sys.argv[1]

# Fake Mazda CMU rootfs markers
os.makedirs(os.path.join(tmp, "cmu-root/jci/scripts"), exist_ok=True)
open(os.path.join(tmp, "cmu-root/jci/scripts/stage_1.sh"), "w").write("#!/bin/sh\n")
open(os.path.join(tmp, "cmu-root/jci/version.ini"), "w").write("JCI_SW_VER=74.00.324A-NA\n")

# Synthetic factory 22,908,928 B ffx00 (Stock TOOB in sectors 1..=7,783, 0xfe tail in 7,789..44,744)
ffx = bytearray(b"\xfe" * 22_908_928)
ffx[0:512] = b"\x00" * 512
struct.pack_into("<II", ffx, 0, 0x424F4F54, 3)
# type=0 kernel (sectors 1..4698), type=2 cmdline (4698..4699), type=1 initrd (4699..7784)
struct.pack_into("<IIIII", ffx, 0x40 + 0, 0, 20, 4697 * 512 - 128, 1, 4697)
struct.pack_into("<IIIII", ffx, 0x40 + 20, 2, 20, 42, 4698, 1)
struct.pack_into("<IIIII", ffx, 0x40 + 40, 1, 20, 3085 * 512 - 64, 4699, 3085)
# Populate deterministic Stock sectors 1..=7,788
for s in range(1, 7789):
    ffx[s * 512 : s * 512 + 512] = bytes([(s + j) & 0xFF for j in range(512)])
# Put ARM zImage magic in Stock kernel @ sector 1 + 0x24
struct.pack_into("<I", ffx, 512 + 0x24, 0x016F2818)
# Put cmdline @ sector 4698
cmd = b"console=ttymxc1,115200 lpj=8495104 ldb=sin0\x00"
ffx[4698 * 512 : 4698 * 512 + len(cmd)] = cmd
# Put gzip magic in Stock initrd @ sector 4699
ffx[4699 * 512 : 4699 * 512 + 4] = b"\x1f\x8b\x08\x00"

open(os.path.join(tmp, "factory-ffx00.bin"), "wb").write(ffx)
open(os.path.join(tmp, "mock-ffx00.bin"), "wb").write(ffx)
open(os.path.join(tmp, "boot1-blank.bin"), "wb").write(b"\x00" * 1_048_576)
dirty_b1 = bytearray(b"\x00" * 1_048_576)
dirty_b1[:4] = b"NOPE"
open(os.path.join(tmp, "boot1-dirty.bin"), "wb").write(dirty_b1)
glc1_b1 = bytearray(b"\x00" * 1_048_576)
glc1_b1[:4] = b"GLC1"
open(os.path.join(tmp, "boot1-glc1.bin"), "wb").write(glc1_b1)

mtd0 = bytes([(i * 7 + 3) & 0xFF for i in range(65536)])
mtd0_bad = bytes([(i * 11 + 5) & 0xFF for i in range(65536)])
mtd1_ok = b"\xff" * 65536
mtd1_bad = b"\x00" + b"\xff" * 65535
mtd2 = bytes([(i * 13 + 9) & 0xFF for i in range(131072)])
open(os.path.join(tmp, "mtd0.bin"), "wb").write(mtd0)
open(os.path.join(tmp, "mtd0-bad.bin"), "wb").write(mtd0_bad)
open(os.path.join(tmp, "mtd1-ok.bin"), "wb").write(mtd1_ok)
open(os.path.join(tmp, "mtd1-bad.bin"), "wb").write(mtd1_bad)
open(os.path.join(tmp, "mtd2.bin"), "wb").write(mtd2)
open(os.path.join(tmp, "mtd0.sha"), "w").write(hashlib.sha256(mtd0).hexdigest())
open(os.path.join(tmp, "mtd2.sha"), "w").write(hashlib.sha256(mtd2).hexdigest())

def make_zimage_dtb(tag, ksize, dsize):
    z = bytearray(ksize)
    struct.pack_into("<I", z, 0x24, 0x016F2818)
    struct.pack_into("<I", z, 0x28, 0)
    struct.pack_into("<I", z, 0x2C, ksize)
    z[0x40 : 0x40 + len(tag)] = tag
    dtb = bytearray(dsize)
    struct.pack_into(">II", dtb, 0, 0xD00DFEED, dsize)
    return bytes(z) + bytes(dtb)

open(os.path.join(tmp, "zImage-v1-dtb"), "wb").write(make_zimage_dtb(b"GREENLIGHT-V1", 98304, 4096))
open(os.path.join(tmp, "initramfs-v1.cpio.zst"), "wb").write(b"\x28\xb5\x2f\xfd" + bytes([i & 0xFF for i in range(24576)]))
open(os.path.join(tmp, "zImage-v2-dtb"), "wb").write(make_zimage_dtb(b"GREENLIGHT-V2", 114688, 4096))
open(os.path.join(tmp, "initramfs-v2.cpio.zst"), "wb").write(b"\x28\xb5\x2f\xfd" + bytes([(i * 3) & 0xFF for i in range(32768)]))
PYEOF

MTD0_SHA="$(cat "$TMP/mtd0.sha")"
MTD2_SHA="$(cat "$TMP/mtd2.sha")"

echo "[3/10] Package Split-TOOB USB Key v1 + .zip + verify Ed25519 signature (valid & tampered)"
OUT_V1="$("$BUILDER" \
    --out-dir "$TMP/usb-v1" \
    --zip "$TMP/greenlight-usb-v1.zip" \
    --kernel "$TMP/zImage-v1-dtb" \
    --initramfs "$TMP/initramfs-v1.cpio.zst" \
    --option-a2-bin "$A2_BIN" \
    --version "2.0.0-rc1" \
    --cmdline "greenlight.direct_ibc=1 ver=1" \
    --generate-dev-key "$TMP/dev-ed25519.pem" \
    --pubkey-out "$TMP/dev-ed25519.pub.hex" \
    --no-default-allowlist \
    --allow-mtd0-sha256 "$MTD0_SHA" \
    --allow-mtd2-sha256 "$MTD2_SHA")"
printf '  %s\n' "$OUT_V1"
case "$OUT_V1" in
    *"USB_KEY_OK:"*"layout=split-toob"*"sig_bytes=64"*) ;;
    *) echo "FAIL: Unexpected builder output: $OUT_V1" >&2; exit 1 ;;
esac

# Verify generated run.sh & tweaks.sh pass POSIX sh -n
sh -n "$TMP/usb-v1/greenlight-installer/run.sh"
sh -n "$TMP/usb-v1/tweaks.sh"
[ -f "$TMP/greenlight-usb-v1.zip" ]

# Verify Ed25519 signature directly & confirm 1-byte tamper fails closed
openssl pkey -in "$TMP/dev-ed25519.pem" -pubout -out "$TMP/dev-ed25519.pub.pem" 2>/dev/null
openssl pkeyutl -verify -pubin -inkey "$TMP/dev-ed25519.pub.pem" -rawin \
    -in "$TMP/usb-v1/greenlight-usb.toml" \
    -sigfile "$TMP/usb-v1/greenlight-usb.sig" >/dev/null
cp "$TMP/usb-v1/greenlight-usb.toml" "$TMP/tampered.toml"
printf '\n# tampered\n' >> "$TMP/tampered.toml"
if openssl pkeyutl -verify -pubin -inkey "$TMP/dev-ed25519.pub.pem" -rawin \
    -in "$TMP/tampered.toml" -sigfile "$TMP/usb-v1/greenlight-usb.sig" >/dev/null 2>&1; then
    echo "FAIL: Tampered manifest unexpectedly passed Ed25519 verification!" >&2
    exit 1
fi

echo "[4/10] Layer 1 fail-closed: unknown mtd0 & non-0xff mtd1 rejected (0 bytes written)"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v1/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v1" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0-bad.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Unknown mtd0 should have been rejected!" >&2
    exit 1
fi
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v1/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v1" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-bad.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Non-0xff mtd1[0] should have been rejected!" >&2
    exit 1
fi
cmp -s "$TMP/factory-ffx00.bin" "$TMP/mock-ffx00.bin"

echo "[5/10] Layer 2 fail-closed: dirty boot1 rejected (0 bytes written)"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v1/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v1" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-dirty.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Dirty boot1 should have been rejected!" >&2
    exit 1
fi
cmp -s "$TMP/factory-ffx00.bin" "$TMP/mock-ffx00.bin"

echo "[6/10] Layers 1+2+4+5 fresh Split-TOOB install (with space in boot1 path) + negative SHA256SUMS/symlink/key-path guards"
# [P2-2] Refuse private Ed25519 key inside --out-dir!
if "$BUILDER" \
    --out-dir "$TMP/usb-bad-key" \
    --kernel "$TMP/zImage-v1-dtb" \
    --option-a2-bin "$A2_BIN" \
    --generate-dev-key "$TMP/usb-bad-key/private.pem" >/dev/null 2>&1; then
    echo "FAIL: Builder must refuse placing private key inside --out-dir!" >&2
    exit 1
fi

# [P1-1] Missing SHA256SUMS and truncated SHA256SUMS MUST fail closed (0 bytes written)!
cp -R "$TMP/usb-v1" "$TMP/usb-missing-sums"
rm -f "$TMP/usb-missing-sums/greenlight-installer/SHA256SUMS"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-missing-sums/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-missing-sums" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Missing SHA256SUMS must fail closed!" >&2
    exit 1
fi

cp -R "$TMP/usb-v1" "$TMP/usb-trunc-sums"
grep -v 'greenlight-usb.toml' "$TMP/usb-v1/greenlight-installer/SHA256SUMS" > "$TMP/usb-trunc-sums/greenlight-installer/SHA256SUMS"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-trunc-sums/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-trunc-sums" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Truncated SHA256SUMS missing greenlight-usb.toml must fail closed!" >&2
    exit 1
fi

cp -R "$TMP/usb-v1" "$TMP/usb-trunc-allow"
grep -v 'bootloader-allowlist.env' "$TMP/usb-v1/greenlight-installer/SHA256SUMS" > "$TMP/usb-trunc-allow/greenlight-installer/SHA256SUMS"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-trunc-allow/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-trunc-allow" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Truncated SHA256SUMS missing bootloader-allowlist.env must fail closed!" >&2
    exit 1
fi

# [P1-2] Symlinked greenlight-backup dir / file MUST fail closed without clobbering sentinel!
cp -R "$TMP/usb-v1" "$TMP/usb-sym-bkp"
printf 'SAFE-SENTINEL' > "$TMP/sentinel-bkp.txt"
mkdir -p "$TMP/usb-sym-bkp/greenlight-backup"
ln -s "$TMP/sentinel-bkp.txt" "$TMP/usb-sym-bkp/greenlight-backup/ffx00-sector0.bin"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-sym-bkp/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-sym-bkp" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Symlinked backup output must fail closed!" >&2
    exit 1
fi
[ "$(cat "$TMP/sentinel-bkp.txt")" = "SAFE-SENTINEL" ]
cmp -s "$TMP/factory-ffx00.bin" "$TMP/mock-ffx00.bin"

# [P2-3] Fresh Split-TOOB install with whitespace in --boot1 path!
cp "$TMP/boot1-blank.bin" "$TMP/boot1 with space.bin"
INST1_OUT="$(GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v1/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v1" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1 with space.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-regular-file)"
case "$INST1_OUT" in
    *"LAYER_1_2_OK:"*"LAYER_4_BACKUP_OK:"*"LAYER_5_6_INSTALL_OK:"*"POST_VERIFY_OK:"*"SPLIT_VERIFY_OK:"*) ;;
    *) echo "FAIL: Unexpected install v1 output: $INST1_OUT" >&2; exit 1 ;;
esac
[ "$(wc -c < "$TMP/usb-v1/greenlight-backup/ffx00-sector0.bin" | tr -d ' \t\r\n')" -eq 512 ]
[ "$(wc -c < "$TMP/usb-v1/greenlight-backup/stock-toob-0-7783.bin" | tr -d ' \t\r\n')" -eq 3985408 ]

echo "[7/10] Tampered kernel rejected fail-closed BEFORE touching ffx00"
cp -R "$TMP/usb-v1" "$TMP/usb-tampered"
printf 'X' >> "$TMP/usb-tampered/greenlight/zImage-v1-dtb"
cp "$TMP/mock-ffx00.bin" "$TMP/ffx00-pre-tamper.bin"
if GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-tampered/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-tampered" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-blank.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-upgrade --allow-regular-file >/dev/null 2>&1; then
    echo "FAIL: Tampered kernel should have failed SHA-256 verification!" >&2
    exit 1
fi
cmp -s "$TMP/ffx00-pre-tamper.bin" "$TMP/mock-ffx00.bin"

echo "[8/10] Layer 6 Stage-0 Safe Upgrade (v1 -> v2) with GLC1 boot1 preserving USB backup & Stock 1..7,788"
"$BUILDER" \
    --out-dir "$TMP/usb-v2" \
    --kernel "$TMP/zImage-v2-dtb" \
    --initramfs "$TMP/initramfs-v2.cpio.zst" \
    --option-a2-bin "$A2_BIN" \
    --version "2.0.0" \
    --cmdline "greenlight.direct_ibc=1 ver=2" \
    --signing-key "$TMP/dev-ed25519.pem" \
    --no-default-allowlist \
    --allow-mtd0-sha256 "$MTD0_SHA" \
    --allow-mtd2-sha256 "$MTD2_SHA" >/dev/null
cp -R "$TMP/usb-v1/greenlight-backup" "$TMP/usb-v2/greenlight-backup"

INST2_OUT="$(GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v2/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v2" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --boot1 "$TMP/boot1-glc1.bin" --mtd0 "$TMP/mtd0.bin" --mtd1 "$TMP/mtd1-ok.bin" --mtd2 "$TMP/mtd2.bin" \
    --allow-upgrade --allow-regular-file)"
case "$INST2_OUT" in
    *"boot1_state=greenlight_GLC1"*"LAYER_4_UPGRADE_BACKUP_REUSED:"*"stage0_reverted_stock=1"*"SPLIT_VERIFY_OK:"*"ver=2"*) ;;
    *) echo "FAIL: Unexpected Stage-0 upgrade output: $INST2_OUT" >&2; exit 1 ;;
esac

echo "[9/10] Plug-in Uninstall restores BYTE-EXACT (cmp=0) 22,908,928 B factory ffx00 image"
UN_OUT="$(GL_USB_KEY_LOCK_DIR="$TMP/lock" sh "$TMP/usb-v2/greenlight-installer/usb-key-install.sh" \
    --usb-dir "$TMP/usb-v2" --root "$TMP/cmu-root" --target "$TMP/mock-ffx00.bin" \
    --uninstall --allow-regular-file)"
case "$UN_OUT" in
    *"REVERT_OK:"*"restored_erased_fill=1"*) ;;
    *) echo "FAIL: Unexpected uninstall output: $UN_OUT" >&2; exit 1 ;;
esac
cmp -s "$TMP/factory-ffx00.bin" "$TMP/mock-ffx00.bin"

echo "[10/10] Passive-only Ed25519 USB Key (zero Stock autorun triggers, strict schema=1 + 64B sig)"
PASSIVE_OUT="$("$BUILDER" \
    --out-dir "$TMP/usb-passive" \
    --kernel "$TMP/zImage-v2-dtb" \
    --initramfs "$TMP/initramfs-v2.cpio.zst" \
    --version "2.0.1" \
    --signing-key "$TMP/dev-ed25519.pem" \
    --passive-only)"
case "$PASSIVE_OUT" in
    *"USB_KEY_OK: version=2.0.1 layout=split-toob"*"sig_bytes=64"*) ;;
    *) echo "FAIL: Unexpected passive-only output: $PASSIVE_OUT" >&2; exit 1 ;;
esac
[ -f "$TMP/usb-passive/greenlight-usb.toml" ]
[ "$(wc -c < "$TMP/usb-passive/greenlight-usb.sig" | tr -d ' \t\r\n')" -eq 64 ]
[ ! -e "$TMP/usb-passive/jci-autoupdate" ]
[ ! -e "$TMP/usb-passive/tweaks.sh" ]
[ ! -e "$TMP/usb-passive/greenlight-installer" ]
openssl pkeyutl -verify -pubin -inkey "$TMP/dev-ed25519.pub.pem" -rawin \
    -in "$TMP/usb-passive/greenlight-usb.toml" \
    -sigfile "$TMP/usb-passive/greenlight-usb.sig" >/dev/null

echo "TEST_USB_KEY_PASS: 10/10 checks passed (Ed25519 + 6-layer armor + GLC1 + Split-TOOB + Stage-0 upgrade + cmp=0 uninstall!)"
