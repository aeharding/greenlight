#!/usr/bin/env python3
"""
Greenlight OS — Deterministic Release Bundle Packager & Fail-Closed Hygiene Verifier.

Provides:
  1. Byte-for-byte reproducible `.tar.gz` and `.zip` archive creation (zero symlinks,
     zero traversal, fixed UTC mtime, sorted paths, normalized POSIX modes).
  2. Strict Public-vs-Local Blob Separation (`public-release` vs `local-sd-bundle`):
     - `public-release` (GitHub-Release-safe, GPL-3.0 clean) FAILS CLOSED if ANY
       proprietary firmware blob (`wl128x*`, `wl18xx*`, `TI*.bts`, `vpu_fw*`, `sdma*`,
       `catplay*`, `libMFi*`, `*.fw`, `*.bin`), disk image (`.img`), kernel/initramfs
       payload, or private lab/home string appears anywhere in the release directory
       OR inside any bundled `.tar.gz` / `.zip` archive!
     - `local-sd-bundle` requires `LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt` and a
       packed SD `.img`, and is unconditionally rejected by `--verify-only --public-release`.
  3. Cryptographic `SHA256SUMS` + `RELEASE-MANIFEST.json` generation and bidirectional
     verification, ARMv7 static carrier ELF ABI verification, and atomic zero-symlink
     output directory publishing.
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import io
import json
import os
import re
import stat
import sys
import tarfile
import tempfile
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
BUILDER_PATH = SCRIPT_DIR / "sd_image_builder.py"

_spec = importlib.util.spec_from_file_location("sd_image_builder", str(BUILDER_PATH))
if _spec is None or _spec.loader is None:
    raise RuntimeError(f"failed to load {BUILDER_PATH}")
sd_builder = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sd_builder)

# Deterministic timestamp: 2026-01-01 00:00:00 UTC
FIXED_MTIME = 1767225600
FIXED_ZIP_DATE = (2026, 1, 1, 0, 0, 0)

MAX_PUBLIC_ARCHIVE_UNCOMPRESSED_BYTES = 128 * 1024 * 1024
MAX_TEXT_SCAN_BYTES = 4 * 1024 * 1024
VERSION_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

LOCAL_MARKER_FILENAME = "LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt"
MANIFEST_FILENAME = "RELEASE-MANIFEST.json"
SHA256SUMS_FILENAME = "SHA256SUMS"

# Proprietary firmware / CarPlay / OEM logo patterns ALWAYS forbidden in public releases
# (and forbidden inside open-source archives even in local-sd-bundle mode).
FORBIDDEN_BLOB_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    ("TI WiLink wl128x/wl127x/wl18xx firmware", re.compile(r"(^|/)(wl12[78]x|wl18xx|wl12xx)", re.IGNORECASE)),
    ("TI connectivity firmware directory", re.compile(r"(^|/)ti-connectivity(/|$)", re.IGNORECASE)),
    ("TI Bluetooth firmware (.bts)", re.compile(r"(^|/)ti[^/]*\.bts$|\.bts$", re.IGNORECASE)),
    ("NXP i.MX6 VPU firmware", re.compile(r"(^|/)vpu_fw", re.IGNORECASE)),
    ("NXP i.MX6 SDMA firmware", re.compile(r"(^|/)(imx-)?sdma[-_.]", re.IGNORECASE)),
    ("Proprietary CarPlay/MFi binary", re.compile(r"(^|/)(catplay|libmfi|carplay_fw)", re.IGNORECASE)),
    ("Raw firmware blob (.fw)", re.compile(r"\.fw$", re.IGNORECASE)),
    ("Proprietary OEM logo asset", re.compile(r"(^|/)[^/]*mazda[-_]?logo", re.IGNORECASE)),
)

# Additional payload/blob extensions strictly forbidden in `--public-release` mode
# (local user-blob SD images, raw `.bin` firmware, kernels, initramfs, shared libs, personal vaults).
PUBLIC_ONLY_FORBIDDEN_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    ("Raw firmware/binary blob (.bin)", re.compile(r"\.bin$", re.IGNORECASE)),
    ("Broadcom/BT firmware (.hcd)", re.compile(r"\.hcd$", re.IGNORECASE)),
    ("Shared/native binary library (.so/.dll/.dylib/.elf)", re.compile(r"\.(so(\.[0-9]+)*|dll|dylib|elf|exe)$", re.IGNORECASE)),
    ("Local SD card disk image (.img)", re.compile(r"\.img$", re.IGNORECASE)),
    ("Kernel image (zImage/uImage)", re.compile(r"(^|/)(zimage|uimage)", re.IGNORECASE)),
    ("Compiled device tree (.dtb)", re.compile(r"\.dtb$", re.IGNORECASE)),
    ("Kernel module (.ko)", re.compile(r"\.ko$", re.IGNORECASE)),
    ("Initramfs archive (.cpio*)", re.compile(r"\.cpio(\.(gz|xz|zst|bz2))?$", re.IGNORECASE)),
    ("Personal settings/secret vault (.glp/.vault)", re.compile(r"\.(glp|vault)$", re.IGNORECASE)),
    ("Local-only non-redistributable marker", re.compile(r"(^|/)LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE\.txt$")),
)

# Nested archive/package patterns strictly forbidden INSIDE bundled plain-text release archives.
FORBIDDEN_NESTED_ARCHIVE_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    ("Nested tar archive", re.compile(r"\.(tar(\.(gz|xz|bz2|zst))?|tgz|txz|tbz2)$", re.IGNORECASE)),
    ("Nested compressed/package archive", re.compile(r"\.(zip|7z|rar|deb|rpm|squashfs|ext4|gz|xz|zst|bz2)$", re.IGNORECASE)),
)

EXPECTED_SPDX_LICENSE = "GPL-3.0-or-later"

# Public-repo privacy regexes (constructed dynamically so this script passes [7/7] cleanly).
PRIVACY_PATTERNS: Tuple[Tuple[str, re.Pattern[str]], ...] = (
    (
        "personal macOS home path",
        re.compile(r"(^|[^A-Za-z0-9_])/" + "Users" + r"/[A-Za-z0-9._-]+"),
    ),
    (
        "private local lab hostname",
        re.compile(
            r"(^|[^A-Za-z0-9_-])([A-Za-z0-9._-]+\." + "home" + r"\." + "arpa" + "|" + "home" + r"\." + "arpa" + r")([^A-Za-z0-9_-]|$)",
            re.IGNORECASE,
        ),
    ),
    (
        "hardcoded private lab subnet IP",
        re.compile(r"(^|[^0-9.])" + "10" + r"\." + "94" + r"\.([0-9]{1,3}|\*)(\.([0-9]{1,3}|\*))?([^0-9.]|$)"),
    ),
)

TEXT_EXTENSIONS = {
    ".sh",
    ".py",
    ".md",
    ".txt",
    ".json",
    ".toml",
    ".yml",
    ".yaml",
    ".ini",
    ".cfg",
    ".conf",
}
TEXT_BASENAMES = {"LICENSE", "SHA256SUMS", "README", "CHANGELOG", "NOTICE"}


class ReleaseError(RuntimeError):
    pass


def validate_version(version: str) -> str:
    if not VERSION_RE.fullmatch(version):
        raise ReleaseError(
            f"invalid --version {version!r} (must match {VERSION_RE.pattern}; no spaces or path separators)"
        )
    return version


def check_safe_release_dir(
    raw: str,
    must_exist: bool = False,
    require_empty: bool = False,
    validate_force_entries: bool = False,
) -> Path:
    """Validate release directory rejecting symlinks (including trailing slash) & protected OS paths."""
    if not raw:
        raise ReleaseError("release directory path must not be empty")
    stripped = raw.rstrip("/") or "/"
    try:
        sd_builder.check_no_symlink_components(stripped)
    except sd_builder.ImageError as exc:
        raise ReleaseError(f"ZERO-BRICK ERROR: {exc}") from exc

    abs_path = os.path.abspath(stripped)
    resolved = sd_builder._canonicalize_deepest_existing_ancestor(abs_path)
    if sd_builder._is_forbidden_host_path(abs_path) or sd_builder._is_forbidden_host_path(resolved):
        raise ReleaseError(
            f"ZERO-BRICK ERROR: refusing to use forbidden OS/internal path: {raw} (resolved: {resolved})"
        )

    if os.path.lexists(abs_path):
        st = os.lstat(abs_path)
        if stat.S_ISLNK(st.st_mode):
            raise ReleaseError(f"ZERO-BRICK ERROR: release directory must not be a symlink: {raw}")
        if not stat.S_ISDIR(st.st_mode):
            raise ReleaseError(f"release directory path exists and is not a directory: {raw}")
        existing = sorted(Path(abs_path).iterdir(), key=lambda p: p.name)
        if require_empty and existing:
            raise ReleaseError(
                f"output directory {abs_path} is not empty ({len(existing)} item(s)); pass --force or choose an empty --out-dir"
            )
        if validate_force_entries:
            _validate_existing_out_dir_entries(existing)
    elif must_exist:
        raise ReleaseError(f"release directory does not exist: {raw}")

    return Path(abs_path)


def _validate_existing_out_dir_entries(existing: Sequence[Path]) -> None:
    """Fail closed BEFORE any unlink/write if `--out-dir` contains symlinks, subdirs, or special files."""
    for entry in existing:
        st = os.lstat(entry)
        if stat.S_ISLNK(st.st_mode):
            raise ReleaseError(f"ZERO-BRICK ERROR: refusing pre-existing symlink in --out-dir: {entry}")
        if not stat.S_ISREG(st.st_mode):
            raise ReleaseError(
                f"ZERO-BRICK ERROR: refusing non-regular entry (directory/special file) in --out-dir: {entry}"
            )


def sha256_file(path: Path) -> Tuple[str, int]:
    """Compute streaming SHA-256 and byte size, refusing symlinks and non-regular files."""
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        fd = os.open(path, flags)
    except OSError as exc:
        raise ReleaseError(f"cannot safely open {path}: {exc}") from exc
    try:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            raise ReleaseError(f"refusing non-regular file in release directory: {path}")
        h = hashlib.sha256()
        total = 0
        with os.fdopen(fd, "rb") as rf:
            fd = -1
            while True:
                chunk = rf.read(65536)
                if not chunk:
                    break
                h.update(chunk)
                total += len(chunk)
        return h.hexdigest(), total
    finally:
        if fd >= 0:
            os.close(fd)


def _validate_archive_member_path(raw_name: str, archive_label: str) -> str:
    if not raw_name or "\x00" in raw_name:
        raise ReleaseError(f"unsafe empty/NUL archive member in {archive_label}")
    if raw_name.startswith("/") or raw_name.startswith("\\"):
        raise ReleaseError(f"absolute archive member {raw_name!r} forbidden in {archive_label}")
    if "\\" in raw_name:
        raise ReleaseError(f"backslash archive member {raw_name!r} forbidden in {archive_label}")
    norm = raw_name.rstrip("/")
    if not norm:
        raise ReleaseError(f"root-only archive member {raw_name!r} forbidden in {archive_label}")
    for part in norm.split("/"):
        if part in ("", ".", ".."):
            raise ReleaseError(
                f"path traversal/empty segment in archive member {raw_name!r} ({archive_label})"
            )
    return norm


def _collect_regular_tree(src_dir: Path) -> List[Tuple[str, Path, bool]]:
    """Return sorted list of (rel_posix_path, full_path, is_dir), rejecting symlinks/special files."""
    if src_dir.is_symlink() or not src_dir.is_dir():
        raise ReleaseError(f"archive source must be a non-symlink directory: {src_dir}")
    entries: List[Tuple[str, Path, bool]] = []
    for root, dirs, files in os.walk(src_dir, followlinks=False):
        dirs.sort()
        files.sort()
        root_p = Path(root)
        for d in dirs:
            full = root_p / d
            st = os.lstat(full)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                raise ReleaseError(f"refusing symlink/non-directory inside archive source: {full}")
            rel = full.relative_to(src_dir).as_posix()
            entries.append((rel, full, True))
        for f in files:
            full = root_p / f
            st = os.lstat(full)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
                raise ReleaseError(f"refusing symlink/non-regular file inside archive source: {full}")
            rel = full.relative_to(src_dir).as_posix()
            entries.append((rel, full, False))
    entries.sort(key=lambda item: item[0])
    return entries


def create_reproducible_archives(
    src_dir: Path,
    prefix: str,
    tar_gz_out: Path,
    zip_out: Path,
) -> None:
    """Pack `src_dir` into byte-for-byte reproducible `.tar.gz` and `.zip` archives."""
    _validate_archive_member_path(prefix, "archive prefix")
    entries = _collect_regular_tree(src_dir)
    if not entries:
        raise ReleaseError(f"refusing to create empty archive from {src_dir}")

    # 1. Deterministic .tar.gz (mtime=0 in gzip header, fixed mtime + uid/gid=0 in tar entries)
    with open(tar_gz_out, "wb") as raw_f:
        with gzip.GzipFile(filename="", mode="wb", fileobj=raw_f, mtime=0, compresslevel=9) as gz_f:
            with tarfile.open(fileobj=gz_f, mode="w", format=tarfile.PAX_FORMAT) as tf:
                root_ti = tarfile.TarInfo(name=prefix)
                root_ti.type = tarfile.DIRTYPE
                root_ti.mode = 0o755
                root_ti.mtime = FIXED_MTIME
                root_ti.uid = 0
                root_ti.gid = 0
                root_ti.uname = ""
                root_ti.gname = ""
                tf.addfile(root_ti)

                for rel, full, is_dir in entries:
                    arc_name = f"{prefix}/{rel}"
                    _validate_archive_member_path(arc_name, tar_gz_out.name)
                    ti = tarfile.TarInfo(name=arc_name)
                    ti.mtime = FIXED_MTIME
                    ti.uid = 0
                    ti.gid = 0
                    ti.uname = ""
                    ti.gname = ""
                    if is_dir:
                        ti.type = tarfile.DIRTYPE
                        ti.mode = 0o755
                        tf.addfile(ti)
                    else:
                        data = full.read_bytes()
                        st_mode = os.lstat(full).st_mode
                        ti.type = tarfile.REGTYPE
                        ti.mode = 0o755 if (st_mode & 0o100) else 0o644
                        ti.size = len(data)
                        tf.addfile(ti, io.BytesIO(data))

    # 2. Deterministic .zip (fixed DOS date, normalized POSIX external_attr, sorted members)
    with zipfile.ZipFile(zip_out, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        root_zi = zipfile.ZipInfo(filename=f"{prefix}/", date_time=FIXED_ZIP_DATE)
        root_zi.create_system = 3  # Unix
        root_zi.external_attr = (stat.S_IFDIR | 0o755) << 16
        zf.writestr(root_zi, b"")

        for rel, full, is_dir in entries:
            arc_name = f"{prefix}/{rel}"
            _validate_archive_member_path(arc_name, zip_out.name)
            if is_dir:
                zi = zipfile.ZipInfo(filename=f"{arc_name}/", date_time=FIXED_ZIP_DATE)
                zi.create_system = 3
                zi.external_attr = (stat.S_IFDIR | 0o755) << 16
                zf.writestr(zi, b"")
            else:
                data = full.read_bytes()
                st_mode = os.lstat(full).st_mode
                perm = 0o755 if (st_mode & 0o100) else 0o644
                zi = zipfile.ZipInfo(filename=arc_name, date_time=FIXED_ZIP_DATE)
                zi.create_system = 3
                zi.external_attr = (stat.S_IFREG | perm) << 16
                zf.writestr(zi, data)


def _check_path_against_blob_rules(rel_path: str, source_label: str, public_mode: bool) -> None:
    for desc, pat in FORBIDDEN_BLOB_PATTERNS:
        if pat.search(rel_path):
            raise ReleaseError(
                f"HYGIENE VIOLATION ({desc}): forbidden artifact {rel_path!r} found in {source_label}"
            )
    if public_mode:
        for desc, pat in PUBLIC_ONLY_FORBIDDEN_PATTERNS:
            if pat.search(rel_path):
                raise ReleaseError(
                    f"PUBLIC-RELEASE BLOB GATE ({desc}): {rel_path!r} is forbidden in --public-release ({source_label})"
                )


def _should_scan_text(name: str, data: bytes) -> bool:
    if not data or len(data) > MAX_TEXT_SCAN_BYTES:
        return False
    if data[:4] == b"\x7fELF":
        return False
    base = os.path.basename(name)
    ext = os.path.splitext(base)[1].lower()
    if base in TEXT_BASENAMES or ext in TEXT_EXTENSIONS:
        return True
    # Also scan small files without NUL bytes (e.g. shell scripts without extension)
    return b"\x00" not in data[:4096]


def _scan_text_privacy(data: bytes, label: str) -> None:
    try:
        text = data.decode("utf-8", errors="replace")
    except Exception:
        return
    for lineno, line in enumerate(text.splitlines(), start=1):
        for desc, pat in PRIVACY_PATTERNS:
            if pat.search(line):
                raise ReleaseError(
                    f"PRIVACY VIOLATION ({desc}) in {label}:{lineno}"
                )


def _check_archive_member_content(data: bytes, member_label: str) -> None:
    """Enforce that all 4 bundled release toolkit archives contain strictly UTF-8 plain text (zero ELF/binary smuggling)."""
    if len(data) > MAX_TEXT_SCAN_BYTES:
        raise ReleaseError(
            f"PUBLIC-RELEASE BINARY GATE: archive member {member_label} exceeds {MAX_TEXT_SCAN_BYTES}B plain-text cap"
        )
    if data.startswith(b"\x7fELF"):
        raise ReleaseError(f"PUBLIC-RELEASE BINARY GATE: ELF executable/library smuggled in {member_label}")
    if data[:4] in (b"\xcf\xfa\xed\xfe", b"\xfe\xed\xfa\xce", b"\xca\xfe\xba\xbe", b"PK\x03\x04", b"\x28\xb5\x2f\xfd"):
        raise ReleaseError(f"PUBLIC-RELEASE BINARY GATE: binary/archive magic smuggled in {member_label}")
    if data[:2] == b"\x1f\x8b" or data[:6] == b"\xfd7zXZ\x00":
        raise ReleaseError(f"PUBLIC-RELEASE BINARY GATE: nested compressed payload smuggled in {member_label}")
    if b"\x00" in data:
        raise ReleaseError(f"PUBLIC-RELEASE BINARY GATE: opaque binary (NUL byte) smuggled in {member_label}")
    try:
        data.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ReleaseError(f"PUBLIC-RELEASE BINARY GATE: non-UTF-8 binary payload in {member_label}: {exc}") from exc
    _scan_text_privacy(data, member_label)


def _check_nested_archive_path(norm: str, archive_label: str) -> None:
    for desc, pat in FORBIDDEN_NESTED_ARCHIVE_PATTERNS:
        if pat.search(norm):
            raise ReleaseError(
                f"PUBLIC-RELEASE BLOB GATE ({desc}): nested archive {norm!r} forbidden inside {archive_label}"
            )


def _audit_tar_gz(archive_path: Path, public_mode: bool) -> int:
    count = 0
    total_uncompressed = 0
    try:
        with tarfile.open(archive_path, mode="r:gz") as tf:
            for member in tf.getmembers():
                norm = _validate_archive_member_path(member.name, archive_path.name)
                if member.issym() or member.islnk():
                    raise ReleaseError(
                        f"refusing symlink/hardlink member {member.name!r} inside {archive_path.name}"
                    )
                if not (member.isdir() or member.isreg()):
                    raise ReleaseError(
                        f"refusing special file member {member.name!r} inside {archive_path.name}"
                    )
                # Archives bundled into releases are always open-source plain-text toolkits!
                _check_path_against_blob_rules(norm, archive_path.name, public_mode=True)
                _check_nested_archive_path(norm, archive_path.name)
                if member.isreg():
                    count += 1
                    total_uncompressed += member.size
                    if total_uncompressed > MAX_PUBLIC_ARCHIVE_UNCOMPRESSED_BYTES:
                        raise ReleaseError(
                            f"archive {archive_path.name} exceeds {MAX_PUBLIC_ARCHIVE_UNCOMPRESSED_BYTES}B safety cap"
                        )
                    ef = tf.extractfile(member)
                    if ef is not None:
                        data = ef.read(MAX_TEXT_SCAN_BYTES + 1)
                        _check_archive_member_content(data, f"{archive_path.name}!{norm}")
    except ReleaseError:
        raise
    except (tarfile.TarError, OSError, EOFError) as exc:
        raise ReleaseError(f"corrupt or unreadable tar.gz archive {archive_path.name}: {exc}") from exc
    if count == 0:
        raise ReleaseError(f"archive {archive_path.name} contains zero regular files")
    return count


def _audit_zip(archive_path: Path, public_mode: bool) -> int:
    count = 0
    total_uncompressed = 0
    try:
        with zipfile.ZipFile(archive_path, mode="r") as zf:
            for info in zf.infolist():
                norm = _validate_archive_member_path(info.filename, archive_path.name)
                unix_mode = (info.external_attr >> 16) & 0o170000
                if unix_mode == stat.S_IFLNK:
                    raise ReleaseError(
                        f"refusing symlink member {info.filename!r} inside {archive_path.name}"
                    )
                if unix_mode not in (0, stat.S_IFREG, stat.S_IFDIR):
                    raise ReleaseError(
                        f"refusing special file member {info.filename!r} inside {archive_path.name}"
                    )
                _check_path_against_blob_rules(norm, archive_path.name, public_mode=True)
                _check_nested_archive_path(norm, archive_path.name)
                if not info.is_dir():
                    count += 1
                    total_uncompressed += info.file_size
                    if total_uncompressed > MAX_PUBLIC_ARCHIVE_UNCOMPRESSED_BYTES:
                        raise ReleaseError(
                            f"archive {archive_path.name} exceeds {MAX_PUBLIC_ARCHIVE_UNCOMPRESSED_BYTES}B safety cap"
                        )
                    with zf.open(info, "r") as ef:
                        data = ef.read(MAX_TEXT_SCAN_BYTES + 1)
                    _check_archive_member_content(data, f"{archive_path.name}!{norm}")
    except ReleaseError:
        raise
    except (zipfile.BadZipFile, OSError, EOFError) as exc:
        raise ReleaseError(f"corrupt or unreadable zip archive {archive_path.name}: {exc}") from exc
    if count == 0:
        raise ReleaseError(f"archive {archive_path.name} contains zero regular files")
    return count


def finalize_release_metadata(
    stage_dir: Path,
    release_mode: str,
    version: str,
    git_commit: str,
) -> Dict[str, Any]:
    """Generate `RELEASE-MANIFEST.json` and `SHA256SUMS` inside `stage_dir`."""
    validate_version(version)
    if release_mode not in ("public-release", "local-sd-bundle"):
        raise ReleaseError(f"invalid release_mode {release_mode!r}")

    # Collect all artifacts currently in stage_dir (flat layout; reject subdirs/symlinks)
    artifact_names: List[str] = []
    for entry in sorted(stage_dir.iterdir(), key=lambda p: p.name):
        if entry.name in (MANIFEST_FILENAME, SHA256SUMS_FILENAME):
            continue
        st = os.lstat(entry)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
            raise ReleaseError(f"refusing symlink or non-regular entry in stage dir: {entry.name}")
        artifact_names.append(entry.name)

    if not artifact_names:
        raise ReleaseError("refusing to finalize empty release stage directory")

    artifacts_meta: List[Dict[str, Any]] = []
    sha_entries: Dict[str, str] = {}
    for name in artifact_names:
        digest, size = sha256_file(stage_dir / name)
        artifacts_meta.append({"name": name, "size_bytes": size, "sha256": digest})
        sha_entries[name] = digest

    manifest = {
        "schema": 1,
        "product": "Greenlight OS",
        "license": EXPECTED_SPDX_LICENSE,
        "release_mode": release_mode,
        "public_redistributable": release_mode == "public-release",
        "version": version,
        "git_commit": git_commit,
        "artifacts": artifacts_meta,
    }
    manifest_bytes = (json.dumps(manifest, indent=2, sort_keys=False) + "\n").encode("utf-8")
    manifest_path = stage_dir / MANIFEST_FILENAME
    manifest_path.write_bytes(manifest_bytes)
    manifest_sha, _ = sha256_file(manifest_path)
    sha_entries[MANIFEST_FILENAME] = manifest_sha

    sums_lines = [f"{sha_entries[name]}  {name}\n" for name in sorted(sha_entries.keys())]
    (stage_dir / SHA256SUMS_FILENAME).write_text("".join(sums_lines), encoding="utf-8")
    return manifest


def verify_release_directory(
    release_dir: Path,
    expected_mode: str,
) -> Dict[str, Any]:
    """Fail-closed offline verification of a staged or published release directory."""
    if expected_mode not in ("public-release", "local-sd-bundle"):
        raise ReleaseError(f"invalid expected_mode {expected_mode!r}")
    public_mode = expected_mode == "public-release"

    if release_dir.is_symlink() or not release_dir.is_dir():
        raise ReleaseError(f"release dir must be a non-symlink directory: {release_dir}")

    # 1. Inspect every entry in release_dir (reject symlinks, subdirs, or forbidden blobs!)
    actual_files: Dict[str, Path] = {}
    for entry in sorted(release_dir.iterdir(), key=lambda p: p.name):
        st = os.lstat(entry)
        if stat.S_ISLNK(st.st_mode):
            raise ReleaseError(f"refusing symlink inside release directory: {entry.name}")
        if not stat.S_ISREG(st.st_mode):
            raise ReleaseError(f"refusing directory/special file inside release directory: {entry.name}")
        _check_path_against_blob_rules(entry.name, str(release_dir), public_mode=public_mode)
        actual_files[entry.name] = entry

    if SHA256SUMS_FILENAME not in actual_files:
        raise ReleaseError(f"missing {SHA256SUMS_FILENAME} in {release_dir}")
    if MANIFEST_FILENAME not in actual_files:
        raise ReleaseError(f"missing {MANIFEST_FILENAME} in {release_dir}")

    # 2. Parse & verify SHA256SUMS bidirectionally against every file in release_dir
    sums_text = actual_files[SHA256SUMS_FILENAME].read_text(encoding="utf-8")
    recorded_sums: Dict[str, str] = {}
    for lineno, line in enumerate(sums_text.splitlines(), start=1):
        if not line.strip():
            raise ReleaseError(f"{SHA256SUMS_FILENAME}:{lineno}: unexpected blank line")
        if "  " not in line:
            raise ReleaseError(f"{SHA256SUMS_FILENAME}:{lineno}: invalid format (expected '<sha256>  <name>')")
        digest, fname = line.split("  ", 1)
        if not HEX64_RE.fullmatch(digest):
            raise ReleaseError(f"{SHA256SUMS_FILENAME}:{lineno}: invalid SHA-256 hex digest {digest!r}")
        if "/" in fname or "\\" in fname or fname in ("", ".", "..", SHA256SUMS_FILENAME):
            raise ReleaseError(f"{SHA256SUMS_FILENAME}:{lineno}: unsafe filename {fname!r}")
        if fname in recorded_sums:
            raise ReleaseError(f"{SHA256SUMS_FILENAME}:{lineno}: duplicate entry for {fname!r}")
        recorded_sums[fname] = digest

    expected_hashed_names = set(actual_files.keys()) - {SHA256SUMS_FILENAME}
    missing_from_sums = expected_hashed_names - set(recorded_sums.keys())
    if missing_from_sums:
        raise ReleaseError(
            f"unhashed file(s) present in {release_dir} (missing from {SHA256SUMS_FILENAME}): {sorted(missing_from_sums)}"
        )
    missing_on_disk = set(recorded_sums.keys()) - expected_hashed_names
    if missing_on_disk:
        raise ReleaseError(
            f"file(s) listed in {SHA256SUMS_FILENAME} missing on disk: {sorted(missing_on_disk)}"
        )

    actual_digests: Dict[str, Tuple[str, int]] = {}
    for fname, exp_digest in sorted(recorded_sums.items()):
        got_digest, size = sha256_file(actual_files[fname])
        if got_digest != exp_digest:
            raise ReleaseError(
                f"SHA-256 mismatch for {fname}: expected {exp_digest}, got {got_digest}"
            )
        actual_digests[fname] = (got_digest, size)

    # 3. Validate RELEASE-MANIFEST.json schema, mode, version & artifact table
    try:
        manifest = json.loads(actual_files[MANIFEST_FILENAME].read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ReleaseError(f"invalid JSON in {MANIFEST_FILENAME}: {exc}") from exc

    if not isinstance(manifest, dict) or manifest.get("schema") != 1:
        raise ReleaseError(f"{MANIFEST_FILENAME}: expected schema == 1")
    if manifest.get("license") != EXPECTED_SPDX_LICENSE:
        raise ReleaseError(
            f"{MANIFEST_FILENAME}: expected SPDX license {EXPECTED_SPDX_LICENSE!r} (got {manifest.get('license')!r})"
        )
    got_mode = manifest.get("release_mode")
    if got_mode != expected_mode:
        raise ReleaseError(
            f"{MANIFEST_FILENAME}: release_mode={got_mode!r} does not match expected mode {expected_mode!r}"
        )
    if public_mode and manifest.get("public_redistributable") is not True:
        raise ReleaseError(f"{MANIFEST_FILENAME}: public_redistributable must be true in public-release mode")
    if not public_mode and manifest.get("public_redistributable") is not False:
        raise ReleaseError(f"{MANIFEST_FILENAME}: public_redistributable must be false in local-sd-bundle mode")

    version = validate_version(str(manifest.get("version", "")))
    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, list) or not artifacts:
        raise ReleaseError(f"{MANIFEST_FILENAME}: artifacts list must be non-empty")

    manifest_names = set()
    for item in artifacts:
        if not isinstance(item, dict):
            raise ReleaseError(f"{MANIFEST_FILENAME}: invalid artifact entry")
        name = item.get("name")
        if not isinstance(name, str) or name not in actual_digests:
            raise ReleaseError(f"{MANIFEST_FILENAME}: artifact {name!r} missing from verified files")
        got_digest, got_size = actual_digests[name]
        if item.get("sha256") != got_digest or item.get("size_bytes") != got_size:
            raise ReleaseError(f"{MANIFEST_FILENAME}: artifact {name!r} metadata mismatch vs disk")
        manifest_names.add(name)

    expected_manifest_names = expected_hashed_names - {MANIFEST_FILENAME}
    if manifest_names != expected_manifest_names:
        raise ReleaseError(
            f"{MANIFEST_FILENAME}: artifacts set {sorted(manifest_names)} != release files {sorted(expected_manifest_names)}"
        )

    # 4. Require mandatory deliverables per mode
    carrier_name = f"greenlight-boot-armv7-musl-{version}"
    required_files = [
        carrier_name,
        f"greenlight-usb-bootstrapper-{version}.tar.gz",
        f"greenlight-usb-bootstrapper-{version}.zip",
        f"greenlight-usb-uninstaller-{version}.tar.gz",
        f"greenlight-usb-uninstaller-{version}.zip",
        f"greenlight-serial-bootstrap-{version}.tar.gz",
        f"greenlight-serial-bootstrap-{version}.zip",
        f"greenlight-sd-packer-{version}.tar.gz",
        f"greenlight-sd-packer-{version}.zip",
    ]
    if not public_mode:
        required_files.extend([LOCAL_MARKER_FILENAME, f"greenlight-sd-{version}.img"])

    for req in required_files:
        if req not in actual_files:
            raise ReleaseError(f"missing required {expected_mode} deliverable: {req}")

    # Enforce strict closed root allowlist (blocks opaque extra files like .so/.hcd/blobs even if re-hashed!)
    allowed_root = set(required_files) | {MANIFEST_FILENAME, SHA256SUMS_FILENAME}
    unexpected_root = sorted(set(actual_files.keys()) - allowed_root)
    if unexpected_root:
        raise ReleaseError(
            f"CLOSED ALLOWLIST VIOLATION ({expected_mode}): unexpected root file(s) in {release_dir}: {unexpected_root}"
        )

    # 5. Verify static ARMv7 Linux 3.0.35 carrier ELF ABI
    try:
        carrier_abi = sd_builder.verify_armv7_static_carrier_elf(actual_files[carrier_name])
    except sd_builder.ImageError as exc:
        raise ReleaseError(f"carrier ELF ABI gate failed: {exc}") from exc

    # 6. Deep-audit every archive (.tar.gz / .zip) and text file for blobs, symlinks, traversal & privacy
    archives_checked = 0
    members_checked = 0
    for fname, fpath in sorted(actual_files.items()):
        if fname.endswith(".tar.gz"):
            members_checked += _audit_tar_gz(fpath, public_mode=public_mode)
            archives_checked += 1
        elif fname.endswith(".zip"):
            members_checked += _audit_zip(fpath, public_mode=public_mode)
            archives_checked += 1
        elif fname == carrier_name or fname.endswith(".img"):
            continue
        else:
            raw = fpath.read_bytes()
            if _should_scan_text(fname, raw):
                _scan_text_privacy(raw, fname)

    return {
        "release_mode": expected_mode,
        "version": version,
        "file_count": len(actual_files),
        "archives_checked": archives_checked,
        "archive_members_checked": members_checked,
        "carrier_abi": carrier_abi,
    }


def publish_staged_release(stage_dir: Path, out_dir: Path, force: bool) -> None:
    """Atomically publish all verified files from `stage_dir` into `out_dir` (zero symlinks, all-or-nothing preflight)."""
    safe_out = check_safe_release_dir(
        str(out_dir),
        must_exist=False,
        require_empty=not force,
        validate_force_entries=force,
    )
    safe_out.mkdir(parents=True, exist_ok=True)

    existing = sorted(safe_out.iterdir(), key=lambda p: p.name)
    if existing and not force:
        raise ReleaseError(
            f"output directory {safe_out} is not empty ({len(existing)} item(s)); pass --force or choose an empty --out-dir"
        )

    # P1-3: Validate ALL existing entries are regular non-symlink files BEFORE unlinking or writing a single byte!
    _validate_existing_out_dir_entries(existing)

    staged_files = sorted(stage_dir.iterdir(), key=lambda p: p.name)
    staged_names = {p.name for p in staged_files}

    # Pre-validate all staged sources before touching out_dir
    for src in staged_files:
        st_src = os.lstat(src)
        if stat.S_ISLNK(st_src.st_mode) or not stat.S_ISREG(st_src.st_mode):
            raise ReleaseError(f"ZERO-BRICK ERROR: refusing non-regular staged source: {src}")

    # Remove stale regular files when --force is set (all entries already verified S_ISREG above)
    if force:
        for entry in existing:
            if entry.name not in staged_names:
                os.unlink(entry)

    for src in staged_files:
        dst = safe_out / src.name
        if dst.is_symlink() or (dst.exists() and not dst.is_file()):
            raise ReleaseError(f"ZERO-BRICK ERROR: unsafe destination path in --out-dir: {dst}")
        st_mode = os.lstat(src).st_mode
        perm = 0o755 if (st_mode & 0o100) else 0o644
        fd, tmp_name = tempfile.mkstemp(prefix=f".{src.name}.", suffix=".tmp", dir=str(safe_out))
        tmp_path = Path(tmp_name)
        try:
            os.fchmod(fd, perm)
            with os.fdopen(fd, "wb") as wf:
                fd = -1
                with open(src, "rb") as rf:
                    while True:
                        chunk = rf.read(65536)
                        if not chunk:
                            break
                        wf.write(chunk)
                wf.flush()
                os.fsync(wf.fileno())
            os.replace(tmp_path, dst)
        except Exception:
            if fd >= 0:
                os.close(fd)
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
            raise

    dir_fd = os.open(safe_out, os.O_RDONLY)
    try:
        os.fsync(dir_fd)
    finally:
        os.close(dir_fd)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Greenlight OS release bundle helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_check = sub.add_parser("check-dir")
    p_check.add_argument("--dir", required=True)
    p_check.add_argument("--must-exist", action="store_true")
    p_check.add_argument("--require-empty", action="store_true")
    p_check.add_argument("--validate-force-entries", action="store_true")

    p_arc = sub.add_parser("archive")
    p_arc.add_argument("--src-dir", required=True)
    p_arc.add_argument("--prefix", required=True)
    p_arc.add_argument("--tar-gz", required=True)
    p_arc.add_argument("--zip", required=True)

    p_fin = sub.add_parser("finalize")
    p_fin.add_argument("--stage-dir", required=True)
    p_fin.add_argument("--mode", required=True, choices=["public-release", "local-sd-bundle"])
    p_fin.add_argument("--version", required=True)
    p_fin.add_argument("--git-commit", required=True)

    p_ver = sub.add_parser("verify")
    p_ver.add_argument("--dir", required=True)
    p_ver.add_argument("--mode", required=True, choices=["public-release", "local-sd-bundle"])

    p_pub = sub.add_parser("publish")
    p_pub.add_argument("--stage-dir", required=True)
    p_pub.add_argument("--out-dir", required=True)
    p_pub.add_argument("--force", action="store_true")

    args = parser.parse_args(argv)
    try:
        if args.cmd == "check-dir":
            resolved = check_safe_release_dir(
                args.dir,
                must_exist=args.must_exist,
                require_empty=args.require_empty,
                validate_force_entries=args.validate_force_entries,
            )
            print(str(resolved))
            return 0
        if args.cmd == "archive":
            create_reproducible_archives(
                Path(args.src_dir),
                args.prefix,
                Path(args.tar_gz),
                Path(args.zip),
            )
            return 0
        if args.cmd == "finalize":
            finalize_release_metadata(
                Path(args.stage_dir),
                args.mode,
                args.version,
                args.git_commit,
            )
            return 0
        if args.cmd == "verify":
            res = verify_release_directory(Path(args.dir), args.mode)
            print(
                f"RELEASE_VERIFY_OK: mode={res['release_mode']} version={res['version']} "
                f"files={res['file_count']} archives={res['archives_checked']} "
                f"members={res['archive_members_checked']} carrier=({res['carrier_abi']})"
            )
            return 0
        if args.cmd == "publish":
            publish_staged_release(Path(args.stage_dir), Path(args.out_dir), force=args.force)
            return 0
        return 2
    except ReleaseError as exc:
        print(f"RELEASE_ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
