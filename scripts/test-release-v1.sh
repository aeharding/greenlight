#!/usr/bin/env bash
# Greenlight OS — Offline Verification Suite for `scripts/release-v1.sh` & `scripts/release_bundle.py`
#
# Runs 100% unprivileged and offline on macOS and Linux (Docker/CI). Verifies:
#   1. Syntax checks (`bash -n`, `python3 -m py_compile`) & strict CLI mode/flag guards.
#   2. `--public-release` build, byte-for-byte reproducibility (identical SHA256SUMS across
#      two independent runs!), standalone `--verify-only --public-release`, and `sha256sum -c`.
#   3. Fail-closed GPL-3.0 proprietary blob gate: rejects `wl128x*`, `TIInit*.bts`, `vpu_fw*`,
#      `sdma-imx6q.bin`, `catplay-eval`, `libMFi.so`, `*.fw`, `*.bin`, `*.img`, `mazda_logo.png`
#      BOTH at release root AND hidden inside `.tar.gz` or `.zip` archives!
#   4. Fail-closed privacy leak gate: rejects private lab subnet IPs, private local hostnames,
#      and personal macOS home paths inside release files AND inside `.tar.gz`/`.zip` archives!
#   5. Fail-closed integrity & archive security: rejects SHA-256 tamper, unhashed extra files,
#      corrupt archives, tar/zip symlink members, and `../` path traversal members!
#   6. `--local-sd-bundle` build + offline `.img` verification + `LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt`,
#      AND proves `--verify-only --public-release` FAILS CLOSED against a local SD bundle!
#   7. Zero-Brick host path & symlink guards (`--out-dir /etc`, trailing-slash symlink, non-empty
#      dir refusal without `--force`, bad `--version`, and `--public-release` + `--artifact-dir` refusal).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
RELEASE_SH="${SCRIPT_DIR}/release-v1.sh"
HELPER_PY="${SCRIPT_DIR}/release_bundle.py"

if ! command -v cargo >/dev/null 2>&1 && [[ -x "/opt/homebrew/opt/rustup/bin/cargo" ]]; then
  export PATH="/opt/homebrew/opt/rustup/bin:${PATH}"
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

WORK="$(mktemp -d -t gl-release-test.XXXXXX)"
trap 'rm -rf "$WORK"' EXIT

echo "=== Greenlight OS v1.0.0 GA Release Packager Verification ==="

# ---------------------------------------------------------------------------
# 1. Syntax checks & CLI guardrails
# ---------------------------------------------------------------------------
echo "[1/7] Syntax checks & strict CLI mode/flag guards"
bash -n "$RELEASE_SH" && pass "bash -n release-v1.sh" || fail "bash -n release-v1.sh"
python3 -B -c 'import py_compile, sys; py_compile.compile(sys.argv[1], cfile=sys.argv[2], doraise=True)' "$HELPER_PY" "${WORK}/release_bundle.pyc" \
  && pass "py_compile release_bundle.py" || fail "py_compile release_bundle.py"

# Build synthetic static ARMv7 carrier ELF + minimal local SD payloads (reuses real musl binary if present)
ART_DIR="${WORK}/artifacts"
mkdir -p "$ART_DIR"
python3 - "$ART_DIR" "$WORK" <<'PY'
import pathlib, struct, sys
art = pathlib.Path(sys.argv[1])
work = pathlib.Path(sys.argv[2])

# Valid synthetic ELF32 LE ARM EABI v5 static executable (0 PT_INTERP, 0 DT_NEEDED, 0 .note.ABI-tag)
ehdr = bytearray(52)
ehdr[0:4] = b"\x7fELF"
ehdr[4] = 1  # ELF32
ehdr[5] = 1  # LE
ehdr[6] = 1  # EV_CURRENT
struct.pack_into("<HHIIIIIHHHHH", ehdr, 16, 2, 40, 1, 0x10000, 52, 0, 0x05000400, 52, 32, 1, 40, 0)
phdr = struct.pack("<IIIIIIII", 1, 0, 0x10000, 0x10000, 52, 52, 5, 0x10000)
(work / "synth-armv7-carrier").write_bytes(bytes(ehdr + phdr))

# Synthetic payloads for --local-sd-bundle test
(art / "oc_kexec_jump-hw11.ko").write_bytes(b"\x7fELF\x01\x01\x01\x00" + b"JUMP" * 256)
zimg = bytearray(8192)
zimg[0x24:0x28] = struct.pack("<I", 0x016f2818)
zimg[0x28:0x30] = struct.pack("<II", 0, 8192)
(art / "zImage-7.3.7-greenlight-hw11").write_bytes(bytes(zimg))
(art / "imx6q-mazda-cmu.dtb").write_bytes(b"\xd0\x0d\xfe\xed" + b"DTB" * 256)
(art / "initramfs-hw11.cpio.xz").write_bytes(b"\xfd7zXZ\x00" + b"XZ-INIT" * 256)
PY

CARRIER_BIN="${WORK}/synth-armv7-carrier"
CARGO_OUT="${CARGO_TARGET_DIR:-${REPO_DIR}/target}"
if [[ -f "${CARGO_OUT}/armv7-unknown-linux-musleabihf/release/greenlight-boot" ]]; then
  CARRIER_BIN="${CARGO_OUT}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
fi

# Must refuse omitting mode
if "$RELEASE_SH" --out-dir "${WORK}/no-mode" --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "Must require explicit --public-release or --local-sd-bundle"
else
  pass "Refuses invocation without explicit mode"
fi

# Must refuse combining --public-release and --local-sd-bundle
if "$RELEASE_SH" --public-release --local-sd-bundle --out-dir "${WORK}/both-modes" --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "Must reject mutually exclusive modes"
else
  pass "Rejects mutually exclusive --public-release + --local-sd-bundle"
fi

# Must refuse local SD payload flags with --public-release
if "$RELEASE_SH" --public-release --artifact-dir "$ART_DIR" --out-dir "${WORK}/pub-with-art" --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "--public-release must reject --artifact-dir"
else
  pass "--public-release fails closed when --artifact-dir is passed"
fi

# Must refuse bad --version with path traversal
if "$RELEASE_SH" --public-release --version "../evil" --out-dir "${WORK}/bad-ver" --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "Must reject unsafe --version '../evil'"
else
  pass "Rejects path-traversal --version"
fi

# ---------------------------------------------------------------------------
# 2. --public-release build, byte-for-byte reproducibility & --verify-only
# ---------------------------------------------------------------------------
echo "[2/7] --public-release build, byte-for-byte reproducibility & standalone --verify-only"
PUB_1="${WORK}/pub-run-1"
PUB_2="${WORK}/pub-run-2"
"$RELEASE_SH" --public-release --version v1.0.0 --out-dir "$PUB_1" --carrier-bin "$CARRIER_BIN" >/dev/null \
  && pass "--public-release v1.0.0 built & verified cleanly" || fail "--public-release run 1 failed"
"$RELEASE_SH" --public-release --version v1.0.0 --out-dir "$PUB_2" --carrier-bin "$CARRIER_BIN" >/dev/null \
  && pass "--public-release second run built cleanly" || fail "--public-release run 2 failed"

if cmp -s "${PUB_1}/SHA256SUMS" "${PUB_2}/SHA256SUMS"; then
  pass "Byte-for-byte reproducible release archives & SHA256SUMS across runs"
else
  fail "SHA256SUMS differed between two identical --public-release runs!"
fi

if "$RELEASE_SH" --verify-only "$PUB_1" --public-release >/dev/null; then
  pass "Standalone --verify-only --public-release passed"
else
  fail "Standalone --verify-only --public-release failed"
fi

# Default --verify-only without mode flag must enforce strict --public-release rules
if "$RELEASE_SH" --verify-only "$PUB_1" >/dev/null; then
  pass "Default --verify-only passed on clean public release"
else
  fail "Default --verify-only failed on clean public release"
fi

if command -v sha256sum >/dev/null 2>&1; then
  (cd "$PUB_1" && sha256sum -c SHA256SUMS >/dev/null) \
    && pass "External sha256sum -c verified all public release artifacts" \
    || fail "External sha256sum -c failed"
elif command -v shasum >/dev/null 2>&1; then
  (cd "$PUB_1" && shasum -a 256 -c SHA256SUMS >/dev/null) \
    && pass "External shasum -a 256 -c verified all public release artifacts" \
    || fail "External shasum -a 256 -c failed"
fi

# Verify zero-serial 74.00.324A+ jci-autoupdate + .up trigger + MIT attribution inside public archives!
if python3 -B - "$PUB_1" <<'PY'
import pathlib, sys, tarfile, zipfile
pub = pathlib.Path(sys.argv[1])
up_name = '$(S=${HOME%root}; N=0; for D in sda1 sdb1 sdc1 sdd1; do P=${S}tmp${S}mnt${S}$D; I=$P${S}greenlight-bootstrap${S}run.sh; [ -f $I ] && { N=$((N+1)); F=$I; }; done; [ $N = 1 ] && sh $F).up'
for stem, extra in (("greenlight-usb-bootstrapper-v1.0.0", set()), ("greenlight-usb-uninstaller-v1.0.0", {"UNINSTALL_GREENLIGHT_BOOTSTRAP"})):
    req = {
        f"{stem}/jci-autoupdate",
        f"{stem}/{up_name}",
        f"{stem}/tweaks.sh",
        f"{stem}/greenlight-bootstrap/run.sh",
        f"{stem}/greenlight-bootstrap/greenlight-bootstrap.sh",
        f"{stem}/greenlight-bootstrap/greenlight-bootstrap-hook.sh",
        f"{stem}/greenlight-bootstrap/SHA256SUMS",
        f"{stem}/LICENSE-MIT-Kenatia.txt",
        f"{stem}/README.txt",
    } | {f"{stem}/{e}" for e in extra}
    with zipfile.ZipFile(pub / f"{stem}.zip", "r") as zf:
        znames = set(zf.namelist())
        assert req <= znames, f"{stem}.zip missing: {req - znames}"
    with tarfile.open(pub / f"{stem}.tar.gz", "r:gz") as tf:
        tnames = {m.name for m in tf.getmembers()}
        assert req <= tnames, f"{stem}.tar.gz missing: {req - tnames}"

with tarfile.open(pub / "greenlight-sd-packer-v1.0.0.tar.gz", "r:gz") as tf:
    pnames = {m.name for m in tf.getmembers()}
    for req_p in (
        "greenlight-sd-packer-v1.0.0/LICENSE",
        "greenlight-sd-packer-v1.0.0/NOTICE",
        "greenlight-sd-packer-v1.0.0/LICENSES/MIT-Kenatia.txt",
    ):
        assert req_p in pnames, f"sd-packer missing {req_p}"
PY
then
  pass "Public release USB & packer archives contain zero-serial v74 jci-autoupdate + .up trigger + MIT attribution"
else
  fail "Public release archives missing v74 zero-serial trigger or MIT attribution!"
fi

# ---------------------------------------------------------------------------
# 3. Fail-closed GPL-3.0 proprietary blob gate (root files & inside archives!)
# ---------------------------------------------------------------------------
echo "[3/7] Fail-closed GPL-3.0 proprietary blob gate (root & archive members)"
python3 - "$HELPER_PY" "$PUB_1" "$WORK" <<'PY'
import importlib.util, io, pathlib, shutil, sys, tarfile, zipfile
spec = importlib.util.spec_from_file_location("release_bundle", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
pub_base = pathlib.Path(sys.argv[2])
work = pathlib.Path(sys.argv[3])

forbidden_names = [
    "wl128x-fw-4-mr.bin",
    "TIInit_7.6.15.bts",
    "vpu_fw_imx6q.bin",
    "sdma-imx6q.bin",
    "catplay-eval",
    "libMFi.so",
    "custom.fw",
    "mazda_logo.png",
    "greenlight-sd-v1.0.0.img",
    "zImage-7.3.7",
    "initramfs-hw11.cpio.xz",
    "oc_kexec_jump-hw11.ko",
    "settings.glp",
]

# 3a. Root-level blob / opaque extra-file injection (even with freshly recomputed SHA256SUMS + manifest!) MUST FAIL CLOSED
extra_root_cases = forbidden_names + [
    "libvendor_proprietary.so",
    "bcm43430.hcd",
    "unlisted_extra.txt",
]
for idx, bad in enumerate(extra_root_cases):
    d = work / f"blob-root-{idx}"
    shutil.copytree(pub_base, d)
    payload = b"\x7fELF\x01\x01\x01\x00VENDOR" if bad.endswith(".so") else b"BLOB"
    (d / bad).write_bytes(payload)
    mod.finalize_release_metadata(d, "public-release", "v1.0.0", "deadbeef0000")
    try:
        mod.verify_release_directory(d, "public-release")
    except mod.ReleaseError:
        pass
    else:
        raise AssertionError(f"public-release failed to reject root file {bad!r}!")

# 3b. P1-1: Verify SPDX license is GPL-3.0-or-later and reject tampered GPL-3.0-only
import json
manifest_ok = json.loads((pub_base / "RELEASE-MANIFEST.json").read_text(encoding="utf-8"))
assert manifest_ok["license"] == "GPL-3.0-or-later", f"unexpected license {manifest_ok['license']!r}"
d_lic = work / "bad-license"
shutil.copytree(pub_base, d_lic)
m_bad = json.loads((d_lic / "RELEASE-MANIFEST.json").read_text(encoding="utf-8"))
m_bad["license"] = "GPL-3.0-only"
(d_lic / "RELEASE-MANIFEST.json").write_text(json.dumps(m_bad, indent=2) + "\n", encoding="utf-8")
# Re-hash SHA256SUMS to prove verify_release_directory enforces license field itself!
sums_lines = []
for f in sorted(d_lic.iterdir(), key=lambda p: p.name):
    if f.name == "SHA256SUMS":
        continue
    h, _ = mod.sha256_file(f)
    sums_lines.append(f"{h}  {f.name}\n")
(d_lic / "SHA256SUMS").write_text("".join(sums_lines), encoding="utf-8")
try:
    mod.verify_release_directory(d_lic, "public-release")
except mod.ReleaseError:
    pass
else:
    raise AssertionError("verify_release_directory failed to reject wrong SPDX license!")

# 3c. P1-2: In-archive smuggling inside .tar.gz (blob, unnamed ELF, NUL binary, nested tar.xz, prefixed DO-NOT-REDISTRIBUTE)
tar_smuggle_cases = [
    ("ti_blob", "greenlight-sd-packer-v1.0.0/ti-connectivity/wl128x-fw-4-mr.bin", b"BLOB"),
    ("unnamed_elf", "greenlight-sd-packer-v1.0.0/opaque_driver", b"\x7fELF\x01\x01\x01\x00" + b"A" * 32),
    ("opaque_nul", "greenlight-sd-packer-v1.0.0/opaque_blob", b"BIN\x00DATA"),
    ("nested_tar_xz", "greenlight-sd-packer-v1.0.0/vendor_blobs.tar.xz", b"text"),
    ("prefixed_local_marker", "greenlight-sd-packer-v1.0.0/LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt", b"do not share\n"),
]
for label, arc_path, body in tar_smuggle_cases:
    d_tar = work / f"smuggle-tar-{label}"
    shutil.copytree(pub_base, d_tar)
    tar_p = d_tar / "greenlight-sd-packer-v1.0.0.tar.gz"
    with tarfile.open(tar_p, "w:gz") as tf:
        ti = tarfile.TarInfo(arc_path)
        ti.size = len(body)
        tf.addfile(ti, io.BytesIO(body))
    mod.finalize_release_metadata(d_tar, "public-release", "v1.0.0", "deadbeef0000")
    try:
        mod.verify_release_directory(d_tar, "public-release")
    except mod.ReleaseError:
        pass
    else:
        raise AssertionError(f"public-release failed to reject {label} ({arc_path}) inside .tar.gz!")

# 3d. P1-2: In-archive smuggling inside .zip (blob, unnamed ELF, nested tar.xz, prefixed DO-NOT-REDISTRIBUTE)
zip_smuggle_cases = [
    ("vpu_blob", "greenlight-sd-packer-v1.0.0/vpu_fw_imx6q.bin", b"BLOB"),
    ("unnamed_elf", "greenlight-sd-packer-v1.0.0/opaque_driver", b"\x7fELF\x01\x01\x01\x00" + b"B" * 32),
    ("nested_zip", "greenlight-sd-packer-v1.0.0/nested_vendor.zip", b"text"),
    ("prefixed_local_marker", "greenlight-sd-packer-v1.0.0/LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt", b"do not share\n"),
]
for label, arc_path, body in zip_smuggle_cases:
    d_zip = work / f"smuggle-zip-{label}"
    shutil.copytree(pub_base, d_zip)
    zip_p = d_zip / "greenlight-sd-packer-v1.0.0.zip"
    with zipfile.ZipFile(zip_p, "w") as zf:
        zf.writestr(arc_path, body)
    mod.finalize_release_metadata(d_zip, "public-release", "v1.0.0", "deadbeef0000")
    try:
        mod.verify_release_directory(d_zip, "public-release")
    except mod.ReleaseError:
        pass
    else:
        raise AssertionError(f"public-release failed to reject {label} ({arc_path}) inside .zip!")
PY
pass "P1-1 & P1-2: SPDX GPL-3.0-or-later, closed root allowlist, .so/.hcd & in-archive ELF/nested-archive/marker smuggling all enforced"

# ---------------------------------------------------------------------------
# 4. Fail-closed privacy leak gate (root text & inside archives)
# ---------------------------------------------------------------------------
echo "[4/7] Fail-closed privacy leak gate (lab subnet, private hostname, personal home)"
python3 - "$HELPER_PY" "$PUB_1" "$WORK" <<'PY'
import importlib.util, io, pathlib, shutil, sys, tarfile
spec = importlib.util.spec_from_file_location("release_bundle", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
pub_base = pathlib.Path(sys.argv[2])
work = pathlib.Path(sys.argv[3])

# Build test leak strings dynamically so this test file stays 100% clean under [7/7]!
leaks = [
    ("lab_ip", "server = " + "10." + "94." + "70.10\n"),
    ("lab_host", "url = http://mini." + "home." + "arpa:8787/\n"),
    ("mac_home", "path = /" + "Users" + "/alice/greenlight\n"),
]

for label, payload in leaks:
    d = work / f"leak-{label}"
    shutil.copytree(pub_base, d)
    tar_p = d / "greenlight-sd-packer-v1.0.0.tar.gz"
    with tarfile.open(tar_p, "w:gz") as tf:
        raw = payload.encode("utf-8")
        ti = tarfile.TarInfo("greenlight-sd-packer-v1.0.0/README.txt")
        ti.size = len(raw)
        tf.addfile(ti, io.BytesIO(raw))
    mod.finalize_release_metadata(d, "public-release", "v1.0.0", "deadbeef0000")
    try:
        mod.verify_release_directory(d, "public-release")
    except mod.ReleaseError:
        pass
    else:
        raise AssertionError(f"privacy gate failed to reject {label} inside .tar.gz!")
PY
pass "Private lab IP, private hostname & personal home path rejected inside archives"

# ---------------------------------------------------------------------------
# 5. Fail-closed integrity, symlink & path-traversal archive security
# ---------------------------------------------------------------------------
echo "[5/7] Integrity tamper, unhashed extra file, symlink & traversal archive rejection"
python3 - "$HELPER_PY" "$PUB_1" "$WORK" <<'PY'
import importlib.util, io, pathlib, shutil, stat, sys, tarfile, zipfile
spec = importlib.util.spec_from_file_location("release_bundle", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
pub_base = pathlib.Path(sys.argv[2])
work = pathlib.Path(sys.argv[3])

def expect_fail(label, fn):
    try:
        fn()
    except mod.ReleaseError:
        return
    raise AssertionError(f"expected ReleaseError for {label}")

# 5a. 1-byte SHA-256 tamper
d_tamp = work / "tamper"
shutil.copytree(pub_base, d_tamp)
p = d_tamp / "greenlight-boot-armv7-musl-v1.0.0"
b = bytearray(p.read_bytes())
b[-1] ^= 0xFF
p.write_bytes(bytes(b))
expect_fail("sha256_tamper", lambda: mod.verify_release_directory(d_tamp, "public-release"))

# 5b. Unhashed extra file in release dir
d_extra = work / "extra"
shutil.copytree(pub_base, d_extra)
(d_extra / "sneaky.txt").write_text("hi\n", encoding="utf-8")
expect_fail("unhashed_extra_file", lambda: mod.verify_release_directory(d_extra, "public-release"))

# 5c. Tar symlink member
d_symtar = work / "symtar"
shutil.copytree(pub_base, d_symtar)
tar_p = d_symtar / "greenlight-sd-packer-v1.0.0.tar.gz"
with tarfile.open(tar_p, "w:gz") as tf:
    ti = tarfile.TarInfo("greenlight-sd-packer-v1.0.0/evil-link")
    ti.type = tarfile.SYMTYPE
    ti.linkname = "/etc/passwd"
    tf.addfile(ti)
mod.finalize_release_metadata(d_symtar, "public-release", "v1.0.0", "deadbeef0000")
expect_fail("tar_symlink", lambda: mod.verify_release_directory(d_symtar, "public-release"))

# 5d. Zip path-traversal member (`../evil.txt`)
d_travzip = work / "travzip"
shutil.copytree(pub_base, d_travzip)
zip_p = d_travzip / "greenlight-sd-packer-v1.0.0.zip"
with zipfile.ZipFile(zip_p, "w") as zf:
    zf.writestr("../escape.txt", b"boom")
mod.finalize_release_metadata(d_travzip, "public-release", "v1.0.0", "deadbeef0000")
expect_fail("zip_traversal", lambda: mod.verify_release_directory(d_travzip, "public-release"))

# 5e. Zip symlink member
d_symzip = work / "symzip"
shutil.copytree(pub_base, d_symzip)
zip_p = d_symzip / "greenlight-sd-packer-v1.0.0.zip"
with zipfile.ZipFile(zip_p, "w") as zf:
    zi = zipfile.ZipInfo("greenlight-sd-packer-v1.0.0/sym")
    zi.create_system = 3
    zi.external_attr = (stat.S_IFLNK | 0o777) << 16
    zf.writestr(zi, "/etc/passwd")
mod.finalize_release_metadata(d_symzip, "public-release", "v1.0.0", "deadbeef0000")
expect_fail("zip_symlink", lambda: mod.verify_release_directory(d_symzip, "public-release"))

# 5f. Corrupt tar.gz archive raises clean ReleaseError (no traceback)
d_corrupt = work / "corrupttar"
shutil.copytree(pub_base, d_corrupt)
(d_corrupt / "greenlight-sd-packer-v1.0.0.tar.gz").write_bytes(b"not-a-gzip")
mod.finalize_release_metadata(d_corrupt, "public-release", "v1.0.0", "deadbeef0000")
expect_fail("corrupt_tar_gz", lambda: mod.verify_release_directory(d_corrupt, "public-release"))
PY
pass "Tampered digest, unhashed file, tar/zip symlinks, traversal & corrupt archive rejected cleanly"

# ---------------------------------------------------------------------------
# 6. --local-sd-bundle end-to-end build, verify & cross-mode rejection
# ---------------------------------------------------------------------------
echo "[6/7] --local-sd-bundle build, offline .img verify & public-mode rejection"
LOCAL_OUT="${WORK}/local-bundle"
HOST_BIN_ARG=()
if command -v cargo >/dev/null 2>&1; then
  cargo build --manifest-path "${REPO_DIR}/Cargo.toml" -p greenlight-boot --quiet
  HOST_BIN_ARG=(--greenlight-boot-bin "${CARGO_OUT}/debug/greenlight-boot")
fi

"$RELEASE_SH" \
  --local-sd-bundle \
  --version v1.0.0 \
  --artifact-dir "$ART_DIR" \
  --out-dir "$LOCAL_OUT" \
  --carrier-bin "$CARRIER_BIN" \
  "${HOST_BIN_ARG[@]}" \
  --boot-mib 36 --sys-mib 8 --data-mib 8 >/dev/null \
  && pass "--local-sd-bundle built & verified end-to-end" || fail "--local-sd-bundle build failed"

if [[ -f "${LOCAL_OUT}/greenlight-sd-v1.0.0.img" && -f "${LOCAL_OUT}/LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt" ]]; then
  pass "--local-sd-bundle produced verified .img + DO-NOT-REDISTRIBUTE guard marker"
else
  fail "--local-sd-bundle missing expected .img or guard marker"
fi

if "$RELEASE_SH" --verify-only "$LOCAL_OUT" --local-sd-bundle "${HOST_BIN_ARG[@]}" >/dev/null; then
  pass "Standalone --verify-only --local-sd-bundle passed (including full .img check)"
else
  fail "Standalone --verify-only --local-sd-bundle failed"
fi

# CRITICAL GPL-3.0 INVARIANT: --verify-only (default / --public-release) MUST REJECT --local-sd-bundle!
if "$RELEASE_SH" --verify-only "$LOCAL_OUT" --public-release >/dev/null 2>&1; then
  fail "CRITICAL: --verify-only --public-release unexpectedly accepted a --local-sd-bundle directory!"
else
  pass "GPL-3.0 separation: --verify-only --public-release fails closed on --local-sd-bundle"
fi
if "$RELEASE_SH" --verify-only "$LOCAL_OUT" >/dev/null 2>&1; then
  fail "CRITICAL: default --verify-only unexpectedly accepted a --local-sd-bundle directory!"
else
  pass "GPL-3.0 separation: default --verify-only fails closed on --local-sd-bundle"
fi

# ---------------------------------------------------------------------------
# 7. Zero-Brick host path, symlink & non-empty dir guards
# ---------------------------------------------------------------------------
echo "[7/7] Zero-Brick host path, trailing-slash symlink & non-empty --out-dir guards"
if "$RELEASE_SH" --public-release --out-dir /etc --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "Must refuse /etc as --out-dir"
else
  pass "Refuses protected system path /etc"
fi

REAL_VICTIM="${WORK}/victim-dir"
SYM_OUT="${WORK}/sym-out"
mkdir -p "$REAL_VICTIM"
ln -s "$REAL_VICTIM" "$SYM_OUT"
if "$RELEASE_SH" --public-release --out-dir "${SYM_OUT}/" --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
  fail "Must refuse trailing-slash symlink --out-dir"
else
  pass "Refuses trailing-slash symlink --out-dir"
fi
if [[ -z "$(ls -A "$REAL_VICTIM")" ]]; then
  pass "Victim directory completely untouched after symlink rejection"
else
  fail "Files leaked into victim directory!"
fi

# P2-2: Non-empty --out-dir without --force must fail FAST before [1/5] repo gate / carrier build!
NONEMPTY_OUT=""
if NONEMPTY_OUT="$("$RELEASE_SH" --public-release --version v1.0.0 --out-dir "$PUB_1" --carrier-bin "$CARRIER_BIN" 2>&1)"; then
  fail "Non-empty --out-dir must fail without --force"
elif [[ "$NONEMPTY_OUT" == *"[1/5]"* || "$NONEMPTY_OUT" == *"[2/5]"* ]]; then
  fail "P2-2: non-empty --out-dir did not fail fast before [1/5] build steps!"
else
  pass "P2-2: non-empty --out-dir fails fast before build work without --force"
fi

# P1-3: --force with a_victim.txt + z_subdir/ OR colliding SHA256SUMS/ must NOT delete a_victim.txt!
for bad_sub in "z_subdir" "SHA256SUMS"; do
  FORCE_GUARD_DIR="${WORK}/force-guard-${bad_sub}"
  mkdir -p "${FORCE_GUARD_DIR}/${bad_sub}"
  printf 'KEEP_ME_INTACT\n' > "${FORCE_GUARD_DIR}/a_victim.txt"
  if "$RELEASE_SH" --public-release --version v1.0.0 --out-dir "$FORCE_GUARD_DIR" --force --carrier-bin "$CARRIER_BIN" >/dev/null 2>&1; then
    fail "P1-3: --force must refuse --out-dir containing subdirectory ${bad_sub}/"
  elif [[ -f "${FORCE_GUARD_DIR}/a_victim.txt" && "$(cat "${FORCE_GUARD_DIR}/a_victim.txt")" == "KEEP_ME_INTACT" ]]; then
    pass "P1-3: --force with ${bad_sub}/ failed closed leaving a_victim.txt 100% untouched"
  else
    fail "P1-3: --force partially unlinked a_victim.txt before failing on ${bad_sub}/!"
  fi
done

# P2-1: Stale prebuilt DEFAULT_CARRIER older than crates/greenlight-boot/Cargo.toml must fail closed!
STALE_CARGO_DIR="${WORK}/stale-carrier-target"
mkdir -p "${STALE_CARGO_DIR}/armv7-unknown-linux-musleabihf/release"
cp -f "$CARRIER_BIN" "${STALE_CARGO_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
touch -t 202001010000 "${STALE_CARGO_DIR}/armv7-unknown-linux-musleabihf/release/greenlight-boot"
if CARGO_TARGET_DIR="$STALE_CARGO_DIR" "$RELEASE_SH" --public-release --version v1.0.0 --out-dir "${WORK}/stale-carrier-out" --skip-repo-gate >/dev/null 2>&1; then
  fail "P2-1: stale prebuilt DEFAULT_CARRIER was unexpectedly accepted!"
else
  pass "P2-1: stale prebuilt DEFAULT_CARRIER rejected cleanly (instructs --build-carrier)"
fi

# P1-3: Direct Python test of publish_staged_release(force=True) atomicity (TOCTOU defense-in-depth)
python3 -B - "$HELPER_PY" "$PUB_1" "$WORK" <<'PY'
import importlib.util, pathlib, sys
spec = importlib.util.spec_from_file_location("release_bundle", sys.argv[1])
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
stage = pathlib.Path(sys.argv[2])
work = pathlib.Path(sys.argv[3])
for bad_sub in ("z_subdir", "SHA256SUMS"):
    out_d = work / f"direct-pub-guard-{bad_sub}"
    (out_d / bad_sub).mkdir(parents=True)
    victim = out_d / "a_victim.txt"
    victim.write_text("KEEP_DIRECT\n", encoding="utf-8")
    try:
        mod.publish_staged_release(stage, out_d, force=True)
    except mod.ReleaseError:
        pass
    else:
        raise AssertionError(f"publish_staged_release failed to reject {bad_sub}/")
    assert victim.read_text(encoding="utf-8") == "KEEP_DIRECT\n", "a_victim.txt was mutated!"
PY
pass "P1-3: publish_staged_release(force=True) pre-validates all entries before any unlink/write"

if "$RELEASE_SH" --public-release --version v1.0.0 --out-dir "$PUB_1" --force --carrier-bin "$CARRIER_BIN" >/dev/null; then
  pass "Non-empty --out-dir succeeds cleanly with --force"
else
  fail "Non-empty --out-dir failed with --force"
fi

echo ""
echo "=== Release Packager Summary: ${PASS_COUNT} passed, ${FAIL_COUNT} failed ==="
[ "$FAIL_COUNT" -eq 0 ]
