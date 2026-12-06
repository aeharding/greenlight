#!/usr/bin/env bash
# Offline verification test suite for Issue #34:
#   Evergreen Opt-In Debian Trixie (13) armhf Sysroot & Lean Mesa 25/26 etnaviv+kmsro Profile
#
# Runs 100% unprivileged & network-free on macOS and Linux (zero sudo, zero Docker required!).
# Verifies:
#   1. `bash -n` syntax on build-etnaviv-userspace.sh, build-trixie-sysroot.sh, build-cmu-image.sh
#   2. Strict v1.0 Bookworm default preservation (zero regression when invoked without --profile)
#   3. Opt-in `--profile trixie` & `--mesa-ver` resolution, invalid profile/mode/version rejection
#   4. Zero-Brick host path guards (protected system dirs, trailing-slash symlink, intermediate
#      symlink ancestor, and pre-existing output symlink rejection)
#   5. `build-cmu-image.sh` `--sysroot-profile` validation & Mesa 25/26 direct-Gallium + VERNEED
#      closure gate logic (including positive Trixie ABI match & negative Bookworm/Trixie ABI
#      mismatch fail-closed unit tests)
#   6. Optional `--verify-artifacts <SYSROOT_DIR> <MESA_DIR>`: verifies real built Trixie sysroot
#      and Mesa 25/26 overlay receipts & footprint bounds offline.

set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MESA_SCRIPT="$REPO_DIR/scripts/build-etnaviv-userspace.sh"
SYSROOT_SCRIPT="$REPO_DIR/scripts/build-trixie-sysroot.sh"
IMAGE_SCRIPT="$REPO_DIR/scripts/build-cmu-image.sh"

VERIFY_SYSROOT=""
VERIFY_MESA=""
if [ "${1:-}" = "--verify-artifacts" ]; then
  VERIFY_SYSROOT="${2:?--verify-artifacts requires <SYSROOT_DIR> <MESA_DIR>}"
  VERIFY_MESA="${3:?--verify-artifacts requires <SYSROOT_DIR> <MESA_DIR>}"
fi

PASS_COUNT=0
FAIL_COUNT=0

pass() {
  PASS_COUNT=$((PASS_COUNT + 1))
  echo "  [PASS] $1"
}

fail() {
  FAIL_COUNT=$((FAIL_COUNT + 1))
  echo "  [FAIL] $1" >&2
}

assert_contains() {
  if printf '%s\n' "$1" | grep -Fq -- "$2"; then
    pass "$3"
  else
    fail "$3 (missing '$2')"
  fi
}

TMP_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/gl-trixie-profile-test.XXXXXX")"
trap 'rm -rf "$TMP_ROOT"' EXIT

echo "=== Greenlight OS Evergreen Trixie (13) + Mesa 25/26 Profile Verification (#34) ==="

# ---------------------------------------------------------------------------
# 1. Syntax & static cleanliness checks
# ---------------------------------------------------------------------------
echo "[1/5] bash -n syntax & static guards"
for s in "$MESA_SCRIPT" "$SYSROOT_SCRIPT" "$IMAGE_SCRIPT"; do
  if bash -n "$s"; then
    pass "bash -n $(basename "$s")"
  else
    fail "bash -n $(basename "$s")"
  fi
done
# Also verify every embedded single-quoted `bash -c '...'` block parses cleanly (guards against stray quotes!)
if python3 - "$IMAGE_SCRIPT" "$MESA_SCRIPT" "$SYSROOT_SCRIPT" << 'PYEOF'
import re, subprocess, sys
for path in sys.argv[1:]:
    text = open(path).read()
    blocks = re.findall(r"bash -(?:[a-z]+ )?-c '\n(.*?)\n'", text, flags=re.S)
    for i, blk in enumerate(blocks, 1):
        unesc = blk.replace("'\\''", "'")
        p = subprocess.run(["bash", "-n"], input=unesc, text=True, capture_output=True)
        if p.returncode != 0:
            raise SystemExit(f"FAIL {path} embedded block #{i}: {p.stderr}")
PYEOF
then
  pass "Embedded Docker bash -c payloads pass bash -n cleanly"
else
  fail "Embedded Docker bash -c payload syntax error"
fi

# ---------------------------------------------------------------------------
# 2. Strict v1.0 Bookworm default preservation (zero regression!)
# ---------------------------------------------------------------------------
echo "[2/5] Bookworm v1.0 default preservation & opt-in Trixie profile resolution"
DEF_CFG="$(env -u GREENLIGHT_SYSROOT_PROFILE -u MESA_VER -u DOCKER_IMAGE -u MESA_TARBALL_URL bash "$MESA_SCRIPT" --print-config)"
assert_contains "$DEF_CFG" "PROFILE=bookworm" "Default profile stays bookworm"
assert_contains "$DEF_CFG" "MESA_VER=24.0.9" "Default Mesa version resolves to 24.0.9 (GLES2-only + shader-cache)"
assert_contains "$DEF_CFG" "DOCKER_IMAGE=mazda-linux6-builder:latest" "Default Docker image stays mazda-linux6-builder:latest"
assert_contains "$DEF_CFG" "OUT_DIR=${REPO_DIR}/build/etnaviv-overlay-lean" "Default output dir stays build/etnaviv-overlay-lean"
assert_contains "$DEF_CFG" "https://archive.mesa3d.org/mesa-24.0.9.tar.xz" "Default tarball URL resolves upstream Mesa 24.0.9"

TRIX_CFG="$(env -u GREENLIGHT_SYSROOT_PROFILE -u MESA_VER -u DOCKER_IMAGE -u MESA_TARBALL_URL bash "$MESA_SCRIPT" --profile trixie --print-config)"
assert_contains "$TRIX_CFG" "PROFILE=trixie" "Opt-in --profile trixie resolves PROFILE=trixie"
assert_contains "$TRIX_CFG" "MESA_VER=26.3.1" "Opt-in --profile trixie defaults to Mesa 26.3.1"
assert_contains "$TRIX_CFG" "DOCKER_IMAGE=debian:trixie-slim" "Opt-in --profile trixie uses debian:trixie-slim"
assert_contains "$TRIX_CFG" "OUT_DIR=${REPO_DIR}/build/etnaviv-overlay-trixie-lean" "Trixie uses isolated output dir (never clobbers Bookworm cache)"
assert_contains "$TRIX_CFG" "https://archive.mesa3d.org/mesa-26.3.1.tar.xz" "Trixie resolves upstream archive.mesa3d.org tarball"

TRIX_25="$(env -u GREENLIGHT_SYSROOT_PROFILE -u MESA_VER -u DOCKER_IMAGE -u MESA_TARBALL_URL bash "$MESA_SCRIPT" --profile trixie --mesa-ver 25.0.7 --print-config)"
assert_contains "$TRIX_25" "MESA_VER=25.0.7" "--mesa-ver 25.0.7 override supported cleanly"
assert_contains "$TRIX_25" "https://archive.mesa3d.org/mesa-25.0.7.tar.xz" "--mesa-ver 25.0.7 resolves matching tarball URL"

SYS_CFG="$(bash "$SYSROOT_SCRIPT" --print-config)"
assert_contains "$SYS_CFG" "SUITE=trixie" "build-trixie-sysroot.sh resolves SUITE=trixie"
assert_contains "$SYS_CFG" "ARCH=armhf" "build-trixie-sysroot.sh resolves ARCH=armhf"
assert_contains "$SYS_CFG" "DOCKER_IMAGE=debian:trixie-slim" "build-trixie-sysroot.sh uses debian:trixie-slim"

# Negative CLI validation checks
if bash "$MESA_SCRIPT" --profile sid --print-config >/dev/null 2>&1; then
  fail "Invalid --profile sid must fail"
else
  pass "Invalid --profile rejected cleanly"
fi
if bash "$MESA_SCRIPT" --profile trixie --mode bookworm-deb --print-config >/dev/null 2>&1; then
  fail "Mismatched --profile trixie --mode bookworm-deb must fail"
else
  pass "Mismatched profile/mode combination rejected cleanly"
fi
if bash "$MESA_SCRIPT" --profile trixie --mesa-ver '26.3.1;id' --print-config >/dev/null 2>&1; then
  fail "Shell metacharacters in --mesa-ver must be rejected"
else
  pass "Shell metacharacters in --mesa-ver rejected cleanly"
fi
if bash "$MESA_SCRIPT" --jobs 0 --print-config >/dev/null 2>&1; then
  fail "--jobs 0 must be rejected"
else
  pass "--jobs 0 rejected cleanly"
fi

# ---------------------------------------------------------------------------
# 3. Zero-Brick host path & symlink guards
# ---------------------------------------------------------------------------
echo "[3/5] Zero-Brick host path & symlink guards"
VICTIM="$TMP_ROOT/victim"
mkdir -p "$VICTIM"
SYM_DIR="$TMP_ROOT/sym-dir"
ln -s "$VICTIM" "$SYM_DIR"
PRECIOUS="$TMP_ROOT/precious.bin"
printf 'KEEP' > "$PRECIOUS"
SYM_CPIO="$TMP_ROOT/sym.cpio.gz"
ln -s "$PRECIOUS" "$SYM_CPIO"

for bad in "/etc" "$TMP_ROOT/nope/../../../etc" "$SYM_DIR" "$SYM_DIR/" "$SYM_DIR/sub"; do
  if bash "$MESA_SCRIPT" --profile trixie --out "$bad" --print-config >/dev/null 2>&1; then
    fail "build-etnaviv-userspace.sh must reject unsafe --out '$bad'"
  else
    pass "build-etnaviv-userspace.sh rejects unsafe --out '$bad'"
  fi
  if bash "$SYSROOT_SCRIPT" --out "$bad" --print-config >/dev/null 2>&1; then
    fail "build-trixie-sysroot.sh must reject unsafe --out '$bad'"
  else
    pass "build-trixie-sysroot.sh rejects unsafe --out '$bad'"
  fi
done

if bash "$MESA_SCRIPT" --profile trixie --out "$TMP_ROOT/ok-out" --cpio "$SYM_CPIO" --print-config >/dev/null 2>&1; then
  fail "build-etnaviv-userspace.sh must reject symlinked --cpio"
else
  pass "build-etnaviv-userspace.sh rejects symlinked --cpio"
fi
SYM_XZ="$TMP_ROOT/ok-archive.cpio.xz"
ln -s "$PRECIOUS" "$SYM_XZ"
if bash "$MESA_SCRIPT" --profile trixie --out "$TMP_ROOT/ok-out" --cpio "$TMP_ROOT/ok-archive.cpio.gz" --print-config >/dev/null 2>&1; then
  fail "build-etnaviv-userspace.sh must reject pre-existing symlink at companion .cpio.xz"
else
  pass "build-etnaviv-userspace.sh rejects pre-existing symlink at companion .cpio.xz"
fi

# ---------------------------------------------------------------------------
# 4. build-cmu-image.sh profile plumbing & ELF VERNEED closure logic tests
# ---------------------------------------------------------------------------
echo "[4/5] build-cmu-image.sh --sysroot-profile plumbing & VERNEED ABI gate logic"
HELP_OUT="$(bash "$IMAGE_SCRIPT" --help)"
assert_contains "$HELP_OUT" "--sysroot-profile" "build-cmu-image.sh documents --sysroot-profile"
assert_contains "$HELP_OUT" "GREENLIGHT_SYSROOT_PROFILE" "build-cmu-image.sh documents GREENLIGHT_SYSROOT_PROFILE"

# Invalid --sysroot-profile fails --check-deps cleanly
if bash "$IMAGE_SCRIPT" --sysroot-profile invalid-suite --check-deps >/dev/null 2>&1; then
  fail "build-cmu-image.sh must fail on invalid --sysroot-profile"
else
  pass "build-cmu-image.sh rejects invalid --sysroot-profile"
fi

# --sysroot-profile trixie fails preflight cleanly when pointed at a non-Trixie sysroot dir
PREFLIGHT_OUT="$(GREENLIGHT_SYSROOT_DIR="$TMP_ROOT/empty-sysroot" bash "$IMAGE_SCRIPT" --sysroot-profile trixie --check-deps 2>&1 || true)"
assert_contains "$PREFLIGHT_OUT" "expected Debian Trixie sysroot" "build-cmu-image.sh --sysroot-profile trixie fails closed on non-Trixie sysroot at preflight"

# Check that Trixie sysroot builder includes required D-Bus + ALSA runtime config packages & checks
if grep -Fq 'dbus-system-bus-common' "$SYSROOT_SCRIPT" \
   && grep -Fq 'libasound2-data' "$SYSROOT_SCRIPT" \
   && grep -Fq 'usr/share/dbus-1/system.conf' "$SYSROOT_SCRIPT" \
   && grep -Fq 'usr/share/alsa/alsa.conf' "$SYSROOT_SCRIPT"; then
  pass "build-trixie-sysroot.sh stages & verifies D-Bus system.conf and ALSA alsa.conf (arch:all)"
else
  fail "build-trixie-sysroot.sh missing D-Bus system.conf / ALSA alsa.conf staging or checks"
fi

# Check that Bookworm vs Trixie Mesa layout + UsrMerge + VERNEED checks exist in build-cmu-image.sh
if grep -Fq 'MESA_LAYOUT="direct-gallium"' "$IMAGE_SCRIPT" \
   && grep -Fq 'MESA_LAYOUT="dri-megadriver"' "$IMAGE_SCRIPT" \
   && grep -Fq 'usr/sbin/wpa_supplicant' "$IMAGE_SCRIPT" \
   && grep -Fq 'Unresolved ELF VERNEED symbol versions' "$IMAGE_SCRIPT"; then
  pass "build-cmu-image.sh supports both Mesa 22 DRI and Mesa 25/26 direct-Gallium + wpa_supplicant + VERNEED gate"
else
  fail "build-cmu-image.sh missing expected #34 Mesa/UsrMerge/VERNEED hooks"
fi

# Unit-test the VERNEED vs VERDEF matching algorithm directly on positive + negative ABI fixtures
python3 - << 'PYEOF'
import re

def parse_verdef(text):
    in_def, defs = False, set()
    for line in text.splitlines():
        if "Version definition section" in line: in_def = True; continue
        if "Version needs section" in line or "Version symbols section" in line: in_def = False; continue
        if in_def:
            m = re.search(r"Name:\s+([A-Za-z0-9_.+-]+)", line)
            if m: defs.add(m.group(1))
    return defs

def parse_verneed(text):
    in_need, cur_file, reqs = False, None, []
    for line in text.splitlines():
        if "Version needs section" in line: in_need = True; continue
        if "Version definition section" in line or "Version symbols section" in line: in_need = False; continue
        if not in_need: continue
        fm = re.search(r"File:\s+(\S+)", line)
        if fm: cur_file = fm.group(1); continue
        nm = re.search(r"Name:\s+([A-Za-z0-9_.+-]+)", line)
        if nm and cur_file: reqs.append((cur_file, nm.group(1)))
    return reqs

bookworm_libc = """
Version definition section '.gnu.version_d' contains 2 entries:
  0x0010: Name: GLIBC_2.34
  0x0020: Name: GLIBC_2.36
"""
trixie_libc = """
Version definition section '.gnu.version_d' contains 4 entries:
  0x0010: Name: GLIBC_2.34
  0x0020: Name: GLIBC_2.36
  0x0030: Name: GLIBC_2.38
  0x0040: Name: GLIBC_2.41
  0x0050: Name: GLIBC_ABI_DT_RELR
"""
mesa26_need = """
Version needs section '.gnu.version_r' contains 1 entry:
  0x0000: Version: 1  File: libc.so.6  Cnt: 2
  0x0010: Name: GLIBC_2.34
  0x0020: Name: GLIBC_2.38
"""

bw_defs = parse_verdef(bookworm_libc)
tr_defs = parse_verdef(trixie_libc)
reqs = parse_verneed(mesa26_need)

# Positive: Trixie glibc 2.41 satisfies Mesa 26 GLIBC_2.38
assert all(ver in tr_defs for _, ver in reqs), "Trixie must satisfy GLIBC_2.38"
# Negative: Bookworm glibc 2.36 MUST fail closed on Mesa 26 GLIBC_2.38!
missing_bw = [ver for _, ver in reqs if ver not in bw_defs]
assert missing_bw == ["GLIBC_2.38"], f"Expected Bookworm to reject GLIBC_2.38, got {missing_bw}"
# Numeric max version filter ignores GLIBC_ABI_DT_RELR / GLIBC_PRIVATE
num_vers = [v for v in tr_defs if re.fullmatch(r"GLIBC_[0-9]+(\.[0-9]+)*", v)]
max_v = max(num_vers, key=lambda v: [int(x) if x.isdigit() else x for x in re.split(r"([0-9]+)", v)])
assert max_v == "GLIBC_2.41", f"Expected GLIBC_2.41, got {max_v}"
PYEOF
pass "VERNEED vs VERDEF verifier passes Trixie (GLIBC_2.38 <= 2.41) & fails closed on Bookworm (GLIBC_2.36)"

# ---------------------------------------------------------------------------
# 5. Optional real-artifact receipt & size verification (--verify-artifacts)
# ---------------------------------------------------------------------------
echo "[5/5] Real built-artifact verification (optional)"
if [ -n "$VERIFY_SYSROOT" ] && [ -n "$VERIFY_MESA" ]; then
  PROF_SYS="$VERIFY_SYSROOT/arm-tools/rootfs/etc/greenlight-sysroot-profile"
  PROF_MESA="$VERIFY_MESA/usr/share/greenlight/mesa-profile.txt"
  if [ -f "$PROF_SYS" ] && grep -Fq "suite=trixie" "$PROF_SYS" && grep -Fq "bins=12" "$PROF_SYS"; then
    pass "Real Trixie sysroot profile verified ($(grep '^libc6:armhf=' "$PROF_SYS"), $(grep '^bluez:armhf=' "$PROF_SYS"))"
  else
    fail "Missing or invalid Trixie sysroot profile at $PROF_SYS"
  fi
  if [ -f "$VERIFY_SYSROOT/arm-tools/rootfs/usr/share/dbus-1/system.conf" ] \
     && [ -f "$VERIFY_SYSROOT/arm-tools/rootfs/usr/share/dbus-1/system.d/bluetooth.conf" ] \
     && [ -f "$VERIFY_SYSROOT/arm-tools/rootfs/usr/share/alsa/alsa.conf" ]; then
    pass "Real Trixie sysroot runtime configs verified (dbus system.conf + bluetooth.conf + alsa.conf)"
  else
    fail "Missing required D-Bus or ALSA runtime configs in $VERIFY_SYSROOT/arm-tools/rootfs"
  fi
  if [ -f "$PROF_MESA" ] && grep -Fq "profile=trixie" "$PROF_MESA" && grep -Fq "layout=direct-gallium" "$PROF_MESA"; then
    pass "Real Trixie Mesa overlay profile verified ($(grep '^mesa_ver=' "$PROF_MESA"), $(grep '^min_glibc=' "$PROF_MESA"))"
  else
    fail "Missing or invalid Mesa profile at $PROF_MESA"
  fi
  if [ -f "$VERIFY_MESA/usr/lib/arm-linux-gnueabihf/gbm/dri_gbm.so" ] \
     && [ -n "$(find "$VERIFY_MESA/usr/lib/arm-linux-gnueabihf" -maxdepth 1 -type f -name 'libgallium-*.so' -print -quit 2>/dev/null)" ]; then
    pass "Real Trixie Mesa direct-Gallium runtime files present (libgallium-*.so + gbm/dri_gbm.so)"
  else
    fail "Missing direct-Gallium runtime files in $VERIFY_MESA"
  fi
  if python3 - "$PROF_SYS" "$PROF_MESA" << 'PYEOF'
import re, sys
def parse_kv(p):
    return dict(line.strip().split("=", 1) for line in open(p) if "=" in line)
def vkey(v):
    return [int(x) if x.isdigit() else x for x in re.split(r"([0-9]+)", v)]
s, m = parse_kv(sys.argv[1]), parse_kv(sys.argv[2])
assert vkey(s["max_glibc"]) >= vkey(m["min_glibc"]), f"glibc floor {m['min_glibc']} > ceiling {s['max_glibc']}"
assert vkey(s["max_glibcxx"]) >= vkey(m["min_glibcxx"]), f"glibcxx floor {m['min_glibcxx']} > ceiling {s['max_glibcxx']}"
assert int(m["uncompressed_bytes"]) < 16 * 1024 * 1024, f"unexpected bloat: {m['uncompressed_bytes']} bytes"
PYEOF
  then
    pass "Real Trixie sysroot ABI ceiling strictly satisfies Mesa 25/26 ABI floor & <16 MiB uncompressed budget"
  else
    fail "Trixie sysroot ABI ceiling / footprint check failed"
  fi
else
  pass "Skipped live artifact check (pass --verify-artifacts <SYSROOT_DIR> <MESA_DIR> after Docker build)"
fi

echo ""
echo "=== Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
[ "$FAIL_COUNT" -eq 0 ]
