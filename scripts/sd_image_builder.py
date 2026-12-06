#!/usr/bin/env python3
"""
Greenlight OS — Loop-Free Unprivileged 4-Partition SD-Card Image Builder & Offline Verifier.

Builds and verifies a spec-compliant sparse MBR SD card image per `docs/boot-spec.md`
with ZERO root privileges, ZERO loop devices (`losetup`), and ZERO external Python deps:

  p1  FAT32 (type 0x0C, bootable, label CMUBOOT)  — cmu-boot.toml, cmu-boot.state,
                                                    greenlight-boot (static ARMv7 musl),
                                                    boot/{oc_kexec_jump*.ko, zImage*, *.dtb, initramfs*.cpio.{xz,gz}}
  p2  ext4  (type 0x83, label GL_SYS_A)           — Atomic A/B system slot A
  p3  ext4  (type 0x83, label GL_SYS_B)           — Atomic A/B system slot B
  p4  ext4  (type 0x83, label GL_DATA)            — Persistent user settings & secret vaults

Subcommands:
  build   Create a verified sparse 4-partition `.img` from a packed `CMUBOOT` directory.
  verify  Inspect an `.img` offline (MBR, FAT32 BPB/FAT mirror/LFN/fsck_msdos|fsck.fat|dosfsck,
          ext4 superblocks/features/labels/e2fsck, zero internal-flash references, ARMv7 ELF ABI check,
          and optional `greenlight-boot verify` + `dry-run` against extracted p1).
"""

from __future__ import annotations

import argparse
import os
import re
import secrets
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import tomllib  # type: ignore[import-not-found]
except ImportError:  # Python < 3.11
    tomllib = None  # type: ignore[assignment]

SECTOR_SIZE = 512
ALIGN_SECTORS = 2048  # 1 MiB alignment
MIB = 1024 * 1024
MAX_MBR_SECTORS = 0xFFFF_FFFF

DEFAULT_BOOT_MIB = 256
DEFAULT_SYS_MIB = 1024
DEFAULT_DATA_MIB = 512
MIN_BOOT_MIB = 36  # >= 65,525 clusters at 1 sector/cluster for strict FAT32 compliance
MIN_EXT4_MIB = 8

FAT32_MIN_CLUSTERS = 65525
FAT32_MAX_CLUSTERS = 0x0FFF_FFF4
FAT32_MAX_DIR_BYTES = 65536 * 32
FAT32_EOC = 0x0FFF_FFFF
FAT32_EOC_MIN = 0x0FFF_FFF8
FAT32_RESERVED_SECTORS = 32
FAT32_NUM_FATS = 2
FAT32_VOLUME_LABEL = "CMUBOOT"

EXT4_SUPER_OFFSET = 1024
EXT4_MAGIC = 0xEF53
EXT4_VALID_FS = 1
EXT4_FEATURE_COMPAT_HAS_JOURNAL = 0x0004
EXT4_FEATURE_INCOMPAT_EXTENTS = 0x0040
EXT4_FEATURE_INCOMPAT_64BIT = 0x0080

MAX_MANIFEST_BYTES = 64 * 1024
MAX_CARRIER_BYTES = 16 * MIB

DEFAULT_DISK_ID = 0x474C5344  # "GLSD"
DEFAULT_VOL_ID = 0x474C3031  # "GL01"
# Deterministic FAT timestamp: 2026-01-01 00:00:00 (year-1980=46, month=1, day=1)
FAT_FIXED_DATE = ((2026 - 1980) << 9) | (1 << 5) | 1
FAT_FIXED_TIME = 0

ATTR_VOLUME_ID = 0x08
ATTR_DIRECTORY = 0x10
ATTR_ARCHIVE = 0x20
ATTR_LFN = 0x0F

PART_LABELS = ("CMUBOOT", "GL_SYS_A", "GL_SYS_B", "GL_DATA")

FAT32_RESERVED_NAMES = {
    "CON",
    "PRN",
    "AUX",
    "NUL",
    "COM1",
    "COM2",
    "COM3",
    "COM4",
    "COM5",
    "COM6",
    "COM7",
    "COM8",
    "COM9",
    "LPT1",
    "LPT2",
    "LPT3",
    "LPT4",
    "LPT5",
    "LPT6",
    "LPT7",
    "LPT8",
    "LPT9",
}

# Patterns strictly forbidden in cmu-boot.toml / kernel cmdline (Zero-Brick invariant).
FORBIDDEN_FLASH_PATTERNS = (
    r"/dev/mtd",
    r"/dev/ubi",
    r"/dev/ffx",
    r"/dev/mmcblk0(?:\b|p\d+|boot\d+|rpmb)",
    r"\bmtdparts=",
    r"\bmtdblock\d*",
    r"\bubi\.mtd=",
    r"\bubi\d+[:_]",
    r"\b0x0*112000\b",
    r"\busdhc3\b",
    r"\busdhc4\b",
    r"\becspi1\b",
    r"\bgpmi\b",
    r"\bocotp\b",
    r"0*2008000",
    r"112000\.nand",
    r"00112000",
    r"0*2198000",
    r"0*219c000",
    r"0*21bc000",
)

HEX64_RE = re.compile(r"^[0-9a-fA-F]{64}$")

# Forbidden host output destinations (Zero-Brick host safety).
FORBIDDEN_HOST_PREFIXES = (
    "/dev/",
    "/proc/",
    "/sys/",
    "/System/",
    "/Library/",
    "/Applications/",
    "/etc/",
    "/private/etc/",
    "/private/var/db/",
    "/var/db/",
    "/usr/",
    "/bin/",
    "/sbin/",
    "/lib/",
    "/lib64/",
    "/boot/",
    "/root/",
    "/jci/",
    "/tmp/mnt/data_persist/",
    "/private/tmp/mnt/data_persist/",
)

FORBIDDEN_HOST_EXACT = {
    "/",
    "/dev",
    "/tmp",
    "/private/tmp",
    "/var",
    "/private/var",
    "/Volumes",
    "/Users",
    "/root",
}

FORBIDDEN_INTERNAL_CONTROLLERS = (
    "2198000",
    "usdhc3",
    "219c000",
    "usdhc4",
    "00112000",
    "112000.nand",
    "112000.gpmi",
    "gpmi",
    "2008000",
    "ecspi1",
    "21bc000",
    "ocotp",
)


class ImageError(RuntimeError):
    pass


# ── Host Safety, Symlink & Linux Mount Guards ────────────────────────────────


def _is_benign_macos_root_symlink(cur: str) -> bool:
    """Allow macOS's standard root-level `/tmp -> private/tmp` and `/var -> private/var` aliases ONLY as non-final parents."""
    if sys.platform != "darwin":
        return False
    if cur not in ("/tmp", "/var"):
        return False
    try:
        target = os.readlink(cur)
    except OSError:
        return False
    return target in (f"private{cur}", f"/private{cur}")


def _walk_components_reject_symlinks(path_str: str, is_raw_pass: bool = False) -> None:
    """Walk every existing component along `path_str` using `os.lstat`, rejecting any symlink."""
    if not path_str:
        raise ImageError("empty path is forbidden")

    if os.path.isabs(path_str):
        base_parts: List[str] = []
        raw_parts = [p for p in path_str.split("/") if p]
    else:
        cwd = os.getcwd()
        base_parts = [p for p in cwd.split("/") if p]
        raw_parts = [p for p in path_str.split("/") if p]

    # First check cwd prefix (if relative)
    stack: List[str] = []
    for idx, part in enumerate(base_parts):
        stack.append(part)
        cur = "/" + "/".join(stack)
        if not os.path.lexists(cur):
            return
        st = os.lstat(cur)
        if stat.S_ISLNK(st.st_mode):
            has_more = (idx < len(base_parts) - 1) or bool(raw_parts)
            if has_more and _is_benign_macos_root_symlink(cur):
                continue
            raise ImageError(f"refusing path traversing symlink component {cur}: {path_str}")

    for idx, part in enumerate(raw_parts):
        if part == ".":
            continue
        if part == "..":
            if stack:
                stack.pop()
            continue
        stack.append(part)
        cur = "/" + "/".join(stack)
        try:
            st = os.lstat(cur)
        except FileNotFoundError:
            if is_raw_pass:
                # Non-existent component: stop checking further along this raw branch
                # (the normalized abspath pass will still check resolved ancestors).
                return
            return
        if stat.S_ISLNK(st.st_mode):
            has_more = any(p not in ("", ".") for p in raw_parts[idx + 1 :])
            if has_more and _is_benign_macos_root_symlink(cur):
                continue
            raise ImageError(f"refusing path traversing or targeting symlink {cur}: {path_str}")


def check_no_symlink_components(raw_path: str) -> None:
    """Reject any symlink on target or existing parent components (both before and after `..` collapse)."""
    if not raw_path:
        raise ImageError("empty path is forbidden")
    _walk_components_reject_symlinks(raw_path, is_raw_pass=True)
    abs_path = os.path.abspath(raw_path)
    _walk_components_reject_symlinks(abs_path, is_raw_pass=False)


def _canonicalize_deepest_existing_ancestor(abs_path: str) -> str:
    """Resolve `os.path.realpath` on the deepest existing ancestor of `abs_path` and rejoin tail."""
    cur = abs_path
    tail_parts: List[str] = []
    while True:
        if os.path.lexists(cur):
            real_anc = os.path.realpath(cur)
            if tail_parts:
                return os.path.join(real_anc, *reversed(tail_parts))
            return real_anc
        parent, name = os.path.split(cur)
        if parent == cur:
            return abs_path
        tail_parts.append(name)
        cur = parent


def _is_forbidden_host_path(norm_path: str) -> bool:
    if norm_path in FORBIDDEN_HOST_EXACT:
        return True
    return any(norm_path == p.rstrip("/") or norm_path.startswith(p) for p in FORBIDDEN_HOST_PREFIXES)


def check_safe_output_image_path(path: Path) -> None:
    raw = str(path)
    if not raw:
        raise ImageError("output image path must not be empty")
    if raw != "/" and raw.endswith("/"):
        raise ImageError(f"output image path must be a file, not a directory: {path}")

    abs_path = os.path.abspath(raw)
    resolved = _canonicalize_deepest_existing_ancestor(abs_path)

    if _is_forbidden_host_path(abs_path) or _is_forbidden_host_path(resolved):
        raise ImageError(
            f"refusing to write output image to forbidden system/device path: {path} (resolved: {resolved})"
        )

    # Reject symlinks on target and any existing parent component (raw + normalized)
    check_no_symlink_components(raw)

    if os.path.lexists(abs_path):
        st = os.lstat(abs_path)
        if stat.S_ISLNK(st.st_mode):
            raise ImageError(f"refusing to overwrite symlink output path: {path}")
        if stat.S_ISBLK(st.st_mode) or stat.S_ISCHR(st.st_mode):
            raise ImageError(
                f"refusing to write directly to block/char device {path}; "
                "build a verified .img file first and flash explicitly with diskutil/dd"
            )
        if stat.S_ISDIR(st.st_mode):
            raise ImageError(f"output image path is a directory: {path}")
        if not stat.S_ISREG(st.st_mode):
            raise ImageError(f"refusing to overwrite non-regular output path: {path}")


def check_safe_target_dir_path(raw: str) -> str:
    """Validate `--target-dir` rejecting trailing-slash symlinks, symlink parents, and protected OS paths."""
    if not raw:
        raise ImageError("--target-dir must not be empty")
    stripped = raw.rstrip("/") or "/"

    # Reject symlinks on leaf and every existing component BEFORE resolving/cd'ing
    check_no_symlink_components(stripped)

    if not os.path.lexists(stripped):
        raise ImageError(f"--target-dir does not exist: {raw}")
    st = os.lstat(stripped)
    if stat.S_ISLNK(st.st_mode):
        raise ImageError(f"ZERO-BRICK ERROR: --target-dir must not be a symlink: {raw}")
    if not stat.S_ISDIR(st.st_mode):
        raise ImageError(f"--target-dir is not a directory: {raw}")

    abs_path = os.path.abspath(stripped)
    canon = os.path.realpath(stripped)
    for candidate in (abs_path, canon):
        if _is_forbidden_host_path(candidate):
            raise ImageError(
                f"ZERO-BRICK ERROR: refusing to pack into protected OS/internal path: {candidate}"
            )
    return canon


def unescape_proc_mount_field(s: str) -> str:
    """Decode Linux `/proc/mounts` octal escapes (`\\040`, `\\011`, `\\012`, `\\134`)."""
    escapes = {"040": " ", "011": "\t", "012": "\n", "134": "\\"}
    out: List[str] = []
    i = 0
    n = len(s)
    while i < n:
        if s[i] == "\\" and i + 3 < n and s[i + 1 : i + 4] in escapes:
            out.append(escapes[s[i + 1 : i + 4]])
            i += 4
        else:
            out.append(s[i])
            i += 1
    return "".join(out)


def base_block_device(device: str) -> str:
    """Derive Linux `/sys/block/<base>` name matching `greenlight-persist::storage::base_block_device`."""
    name = device[5:] if device.startswith("/dev/") else device
    if "/" in name:
        name = os.path.basename(name)
    if name.startswith(("mmcblk", "nvme")):
        pos = name.rfind("p")
        if pos != -1 and name[pos + 1 :].isdigit():
            return name[:pos]
        return name
    return name.rstrip("0123456789")


def check_linux_mount_safety(
    target: str,
    proc_mounts_path: str = "/proc/mounts",
    sys_block_root: str = "/sys/block",
) -> None:
    """Verify a target path on Linux is NOT backed by internal flash/eMMC/NOR/NAND (matches `classify_device`)."""
    if not os.path.exists(proc_mounts_path):
        return
    canon_target = os.path.realpath(target).rstrip("/") or "/"
    best_depth = -1
    best_dev = ""
    with open(proc_mounts_path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            parts = line.split()
            if len(parts) < 3:
                continue
            dev = unescape_proc_mount_field(parts[0])
            mp = unescape_proc_mount_field(parts[1]).rstrip("/") or "/"
            if canon_target == mp or mp == "/" or canon_target.startswith(mp + "/"):
                depth = 0 if mp == "/" else len(mp.strip("/").split("/"))
                if depth >= best_depth:
                    best_depth = depth
                    best_dev = dev

    if not best_dev:
        return

    candidates = [best_dev]
    if best_dev.startswith("/dev/") and os.path.exists(best_dev):
        real_dev = os.path.realpath(best_dev)
        if real_dev not in candidates:
            candidates.append(real_dev)

    for cand in candidates:
        dev_name = cand[5:] if cand.startswith("/dev/") else cand
        dev_low = dev_name.lower()
        if dev_low.startswith(("mtd", "ubi", "ffx")):
            raise ImageError(
                f"ZERO-BRICK ERROR: target {canon_target} is backed by internal flash device {best_dev}!"
            )
        if dev_low.startswith("mmcblk0"):
            raise ImageError(
                f"ZERO-BRICK ERROR: target {canon_target} is backed by internal eMMC device {best_dev}!"
            )
        if "boot0" in dev_low or "boot1" in dev_low or "rpmb" in dev_low:
            raise ImageError(
                f"ZERO-BRICK ERROR: target {canon_target} is backed by eMMC hardware boot/RPMB partition {best_dev}!"
            )

    primary = candidates[-1]
    primary_name = primary[5:] if primary.startswith("/dev/") else primary
    primary_low = primary_name.lower()
    is_mmc = primary_low.startswith("mmcblk")

    if primary.startswith("/dev/") or is_mmc:
        base_blk = base_block_device(primary_name)
        if not base_blk:
            if is_mmc:
                raise ImageError(
                    f"ZERO-BRICK ERROR: cannot derive base block device for MMC mount {best_dev}!"
                )
            return
        sys_blk = os.path.join(sys_block_root, base_blk)
        if not os.path.exists(sys_blk):
            if is_mmc:
                raise ImageError(
                    f"ZERO-BRICK ERROR: refusing unverified MMC target {canon_target} ({best_dev}): "
                    f"{sys_blk} absent (fail closed)"
                )
            return

        sys_real = os.path.realpath(sys_blk)
        sys_real_low = sys_real.lower()
        for bad in FORBIDDEN_INTERNAL_CONTROLLERS:
            if bad in sys_real_low:
                raise ImageError(
                    f"ZERO-BRICK ERROR: target {canon_target} resolves to forbidden internal controller ({sys_real})!"
                )

        type_path = os.path.join(sys_blk, "device", "type")
        dev_type: Optional[str] = None
        if os.path.isfile(type_path):
            try:
                dev_type = Path(type_path).read_text(encoding="utf-8", errors="replace").strip().upper()
            except OSError:
                dev_type = None

        if dev_type == "MMC":
            raise ImageError(
                f"ZERO-BRICK ERROR: target {canon_target} ({best_dev}) is an internal eMMC/MMC card "
                f"({type_path} == 'MMC')!"
            )
        if is_mmc and dev_type != "SD":
            raise ImageError(
                f"ZERO-BRICK ERROR: refusing unverified MMC target {canon_target} ({best_dev}): "
                f"{type_path} is {dev_type!r} (expected 'SD')"
            )


def find_tool(name: str, extra_dirs: Sequence[str] = ()) -> Optional[str]:
    found = shutil.which(name)
    if found:
        return found
    for d in (
        *extra_dirs,
        "/opt/homebrew/bin",
        "/opt/homebrew/sbin",
        "/opt/homebrew/opt/e2fsprogs/sbin",
        "/usr/sbin",
        "/sbin",
        "/usr/local/sbin",
    ):
        cand = Path(d) / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


# ── Static ARMv7 Linux 3.0.35 ELF ABI Check & Atomic Carrier Install ─────────


def _read_regular_nofollow(path: Path, max_bytes: int, label: str) -> bytes:
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        fd = os.open(path, flags)
    except OSError as exc:
        raise ImageError(f"{label} cannot be opened safely (symlink or missing): {path} ({exc})") from exc
    try:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            raise ImageError(f"{label} must be a regular non-symlink file: {path}")
        if st.st_size > max_bytes:
            raise ImageError(f"{label} exceeds {max_bytes}-byte safety cap ({st.st_size} bytes): {path}")
        with os.fdopen(fd, "rb") as rf:
            fd = -1
            data = rf.read(max_bytes + 1)
        if len(data) > max_bytes:
            raise ImageError(f"{label} grew past {max_bytes}-byte safety cap while reading: {path}")
        return data
    finally:
        if fd >= 0:
            os.close(fd)


def _check_no_dt_needed(dyn_blob: bytes, path: Path, source_label: str) -> None:
    if len(dyn_blob) % 8 != 0:
        raise ImageError(f"carrier ELF {source_label} has truncated Elf32_Dyn table: {path}")
    for pos in range(0, len(dyn_blob), 8):
        d_tag, _d_val = struct.unpack_from("<iI", dyn_blob, pos)
        if d_tag == 0:  # DT_NULL
            break
        if d_tag == 1:  # DT_NEEDED
            raise ImageError(
                f"carrier binary has {source_label} DT_NEEDED (shared library / dynamically linked — fails on Linux 3.0.35!): {path}"
            )


def verify_armv7_static_carrier_elf(path: Path) -> str:
    """Verify a bundled `greenlight-boot` carrier binary is ELF32 LE ARM EABI v5 static with zero .note.ABI-tag."""
    data = _read_regular_nofollow(path, MAX_CARRIER_BYTES, "carrier binary")
    if len(data) < 52:
        raise ImageError(f"carrier binary too small ({len(data)} bytes): {path}")
    if data[:4] != b"\x7fELF":
        raise ImageError(f"carrier binary is not an ELF executable (got {data[:4]!r}): {path}")
    ei_class, ei_data, _ei_ver, ei_osabi = data[4], data[5], data[6], data[7]
    if ei_class != 1:
        raise ImageError(f"carrier binary must be ELF32 (got EI_CLASS={ei_class}): {path}")
    if ei_data != 1:
        raise ImageError(f"carrier binary must be little-endian (got EI_DATA={ei_data}): {path}")

    (
        e_type,
        e_machine,
        _e_version,
        e_entry,
        e_phoff,
        e_shoff,
        e_flags,
        _e_ehsize,
        e_phentsize,
        e_phnum,
        e_shentsize,
        e_shnum,
    ) = struct.unpack_from("<HHIIIIIHHHHH", data, 16)

    if e_machine != 40:  # EM_ARM
        raise ImageError(
            f"carrier binary must be ARM (EM_ARM=40), got e_machine={e_machine}: {path}"
        )
    if e_type not in (2, 3):  # ET_EXEC or ET_DYN (static-pie)
        raise ImageError(f"carrier binary is not an executable ELF (e_type={e_type}): {path}")
    if e_entry == 0:
        raise ImageError(f"carrier binary has zero entry point (e_entry=0; shared library?): {path}")
    if (e_flags & 0xFF00_0000) != 0x0500_0000:
        raise ImageError(
            f"carrier binary must be ARM EABI v5 (e_flags & 0xFF000000 == 0x05000000), got e_flags=0x{e_flags:08x}: {path}"
        )
    if e_phnum == 0 or e_phentsize < 32:
        raise ImageError(f"carrier ELF missing program headers: {path}")

    pt_load_count = 0
    for idx in range(e_phnum):
        off = e_phoff + idx * e_phentsize
        if off + 32 > len(data):
            raise ImageError(f"truncated ELF program header {idx}: {path}")
        p_type, p_offset, _p_vaddr, _p_paddr, p_filesz = struct.unpack_from("<IIIII", data, off)
        if p_type == 1:  # PT_LOAD
            pt_load_count += 1
        elif p_type == 2:  # PT_DYNAMIC
            if p_offset + p_filesz > len(data):
                raise ImageError(f"carrier ELF PT_DYNAMIC segment out of bounds: {path}")
            _check_no_dt_needed(data[p_offset : p_offset + p_filesz], path, "PT_DYNAMIC")
        elif p_type == 3:  # PT_INTERP
            raise ImageError(
                f"carrier binary has PT_INTERP (dynamically linked — fails on stock Linux 3.0.35!): {path}"
            )
        elif p_type == 4:  # PT_NOTE
            if p_offset + p_filesz > len(data):
                raise ImageError(f"carrier ELF PT_NOTE segment out of bounds: {path}")
            if p_filesz > 0:
                _check_no_gnu_abi_tag_note(data[p_offset : p_offset + p_filesz], path)

    if pt_load_count < 1:
        raise ImageError(f"carrier ELF missing PT_LOAD segments: {path}")

    # Also scan SHT_NOTE / SHT_DYNAMIC sections if present (fail closed on OOB!)
    if e_shoff > 0 and e_shnum > 0:
        if e_shentsize < 40:
            raise ImageError(f"carrier ELF invalid section header entry size ({e_shentsize}): {path}")
        for idx in range(e_shnum):
            off = e_shoff + idx * e_shentsize
            if off + 40 > len(data):
                raise ImageError(f"truncated ELF section header {idx}: {path}")
            _sh_name, sh_type, _sh_flags, _sh_addr, sh_offset, sh_size = struct.unpack_from(
                "<IIIIII", data, off
            )
            if sh_type == 6:  # SHT_DYNAMIC
                if sh_offset + sh_size > len(data):
                    raise ImageError(f"carrier ELF SHT_DYNAMIC section {idx} out of bounds: {path}")
                _check_no_dt_needed(data[sh_offset : sh_offset + sh_size], path, "SHT_DYNAMIC")
            elif sh_type == 7:  # SHT_NOTE
                if sh_offset + sh_size > len(data):
                    raise ImageError(f"carrier ELF SHT_NOTE section {idx} out of bounds: {path}")
                if sh_size > 0:
                    _check_no_gnu_abi_tag_note(data[sh_offset : sh_offset + sh_size], path)

    return (
        f"ELF32 LE ARM EABI v5 static (osabi={ei_osabi}, entry=0x{e_entry:x}, "
        f"{pt_load_count} PT_LOAD, {len(data)} bytes, 0 PT_INTERP, 0 DT_NEEDED, 0 .note.ABI-tag)"
    )


def _check_no_gnu_abi_tag_note(blob: bytes, path: Path) -> None:
    pos = 0
    while pos < len(blob):
        if pos + 12 > len(blob):
            raise ImageError(f"carrier ELF contains truncated note header: {path}")
        namesz, descsz, ntype = struct.unpack_from("<III", blob, pos)
        pos += 12
        name_aligned = (namesz + 3) & ~3
        desc_aligned = (descsz + 3) & ~3
        if pos + name_aligned + desc_aligned > len(blob):
            raise ImageError(f"carrier ELF contains truncated/out-of-bounds note payload: {path}")
        name = blob[pos : pos + namesz]
        if name == b"GNU\x00" and ntype == 1:  # NT_GNU_ABI_TAG (.note.ABI-tag)
            raise ImageError(
                f"carrier binary contains .note.ABI-tag (glibc kernel-version gate — fails on Linux 3.0.35!): {path}"
            )
        pos += name_aligned + desc_aligned


def check_carrier_dest_not_symlink(target_dir: Path) -> None:
    dest = target_dir / "greenlight-boot"
    if os.path.lexists(dest):
        st = os.lstat(dest)
        if stat.S_ISLNK(st.st_mode):
            raise ImageError(f"ZERO-BRICK ERROR: refusing to overwrite symlink at destination: {dest}")
        if not stat.S_ISREG(st.st_mode):
            raise ImageError(f"refusing to overwrite non-regular destination: {dest}")


def atomic_install_carrier_bin(src_path: Path, target_dir: Path) -> str:
    """Verify ARMv7 carrier ELF, reject destination symlinks, and install atomically with fsync."""
    abi_desc = verify_armv7_static_carrier_elf(src_path)
    data = _read_regular_nofollow(src_path, MAX_CARRIER_BYTES, "carrier binary")
    check_carrier_dest_not_symlink(target_dir)

    dest = target_dir / "greenlight-boot"
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_NOFOLLOW", 0)
    tmp_path: Optional[Path] = None
    fd = -1
    for _ in range(16):
        cand = target_dir / f".greenlight-boot.{os.getpid()}.{secrets.token_hex(6)}.tmp"
        try:
            fd = os.open(cand, flags, 0o755)
            tmp_path = cand
            break
        except FileExistsError:
            continue
    if tmp_path is None or fd < 0:
        raise ImageError(f"failed to allocate unique temp file in {target_dir}")

    try:
        with os.fdopen(fd, "wb") as wf:
            fd = -1
            wf.write(data)
            wf.flush()
            try:
                os.fchmod(wf.fileno(), 0o755)
            except OSError:
                pass
            os.fsync(wf.fileno())

        # Re-check destination right before atomic replace
        check_carrier_dest_not_symlink(target_dir)
        os.replace(tmp_path, dest)
        tmp_path = None

        dir_fd = os.open(target_dir, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
    except Exception:
        if fd >= 0:
            os.close(fd)
        if tmp_path is not None:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
        raise

    return abi_desc


# ── Strict TOML Parser (tomllib >= 3.11 + Escape/Comment-Aware Fallback) ─────


class _FallbackTomlParser:
    """Minimal spec-compliant TOML 1.0 parser fallback for Python < 3.11 (decodes all escapes & comments)."""

    _SIMPLE_ESCAPES = {
        "b": "\b",
        "t": "\t",
        "n": "\n",
        "f": "\f",
        "r": "\r",
        '"': '"',
        "\\": "\\",
    }

    def __init__(self, text: str) -> None:
        if text.startswith("\ufeff"):
            text = text[1:]
        self.s = text
        self.n = len(text)
        self.i = 0

    def _err(self, msg: str) -> ImageError:
        line = self.s.count("\n", 0, self.i) + 1
        return ImageError(f"TOML syntax error on line {line}: {msg}")

    def _skip_inline_ws(self) -> None:
        while self.i < self.n and self.s[self.i] in (" ", "\t"):
            self.i += 1

    def _skip_ws_newlines_comments(self) -> None:
        while self.i < self.n:
            ch = self.s[self.i]
            if ch in (" ", "\t", "\r", "\n"):
                self.i += 1
            elif ch == "#":
                while self.i < self.n and self.s[self.i] != "\n":
                    self.i += 1
            else:
                break

    def _expect_eol_or_eof(self) -> None:
        self._skip_inline_ws()
        if self.i < self.n and self.s[self.i] == "#":
            while self.i < self.n and self.s[self.i] != "\n":
                self.i += 1
        if self.i < self.n:
            if self.s[self.i] == "\r":
                self.i += 1
            if self.i < self.n and self.s[self.i] == "\n":
                self.i += 1
            elif self.i < self.n:
                raise self._err(f"unexpected trailing character {self.s[self.i]!r}")

    def _parse_escape(self) -> str:
        if self.i >= self.n:
            raise self._err("unterminated escape sequence")
        ch = self.s[self.i]
        self.i += 1
        if ch in self._SIMPLE_ESCAPES:
            return self._SIMPLE_ESCAPES[ch]
        if ch in ("u", "U"):
            width = 4 if ch == "u" else 8
            hex_part = self.s[self.i : self.i + width]
            if len(hex_part) != width or not all(c in "0123456789abcdefABCDEF" for c in hex_part):
                raise self._err(f"invalid \\{ch} Unicode escape {hex_part!r}")
            self.i += width
            cp = int(hex_part, 16)
            if 0xD800 <= cp <= 0xDFFF or cp > 0x10FFFF:
                raise self._err(f"invalid Unicode scalar value 0x{cp:x}")
            return chr(cp)
        raise self._err(f"invalid TOML escape \\{ch}")

    def _parse_basic_string(self, multiline: bool) -> str:
        delim = '"""' if multiline else '"'
        self.i += len(delim)
        if multiline:
            if self.s[self.i : self.i + 2] == "\r\n":
                self.i += 2
            elif self.i < self.n and self.s[self.i] == "\n":
                self.i += 1
        out: List[str] = []
        while self.i < self.n:
            if multiline and self.s[self.i : self.i + 3] == '"""':
                self.i += 3
                # Up to 2 extra quotes immediately before closing delimiter belong to content
                extra = 0
                while self.i < self.n and self.s[self.i] == '"' and extra < 2:
                    out.append('"')
                    self.i += 1
                    extra += 1
                return "".join(out)
            ch = self.s[self.i]
            if not multiline and ch == '"':
                self.i += 1
                return "".join(out)
            if not multiline and ch in ("\n", "\r"):
                raise self._err("unterminated basic string")
            if ch == "\\":
                self.i += 1
                if multiline:
                    # Line-ending backslash trims whitespace and newlines
                    j = self.i
                    while j < self.n and self.s[j] in (" ", "\t"):
                        j += 1
                    if j < self.n and self.s[j] in ("\r", "\n"):
                        self.i = j
                        while self.i < self.n and self.s[self.i] in (" ", "\t", "\r", "\n"):
                            self.i += 1
                        continue
                out.append(self._parse_escape())
            else:
                out.append(ch)
                self.i += 1
        raise self._err("unterminated basic string")

    def _parse_literal_string(self, multiline: bool) -> str:
        delim = "'''" if multiline else "'"
        self.i += len(delim)
        if multiline:
            if self.s[self.i : self.i + 2] == "\r\n":
                self.i += 2
            elif self.i < self.n and self.s[self.i] == "\n":
                self.i += 1
        out: List[str] = []
        while self.i < self.n:
            if multiline and self.s[self.i : self.i + 3] == "'''":
                self.i += 3
                extra = 0
                while self.i < self.n and self.s[self.i] == "'" and extra < 2:
                    out.append("'")
                    self.i += 1
                    extra += 1
                return "".join(out)
            ch = self.s[self.i]
            if not multiline and ch == "'":
                self.i += 1
                return "".join(out)
            if not multiline and ch in ("\n", "\r"):
                raise self._err("unterminated literal string")
            out.append(ch)
            self.i += 1
        raise self._err("unterminated literal string")

    def _parse_key_segment(self) -> str:
        self._skip_inline_ws()
        if self.i >= self.n:
            raise self._err("expected key")
        ch = self.s[self.i]
        if ch == '"':
            if self.s[self.i : self.i + 3] == '"""':
                raise self._err("multiline strings are not valid TOML keys")
            return self._parse_basic_string(multiline=False)
        if ch == "'":
            if self.s[self.i : self.i + 3] == "'''":
                raise self._err("multiline strings are not valid TOML keys")
            return self._parse_literal_string(multiline=False)
        start = self.i
        while self.i < self.n and (self.s[self.i].isalnum() or self.s[self.i] in ("_", "-")):
            self.i += 1
        if self.i == start:
            raise self._err(f"invalid bare key starting at {self.s[self.i]!r}")
        return self.s[start : self.i]

    def _parse_dotted_key(self) -> List[str]:
        parts = [self._parse_key_segment()]
        while True:
            self._skip_inline_ws()
            if self.i < self.n and self.s[self.i] == ".":
                self.i += 1
                parts.append(self._parse_key_segment())
            else:
                break
        return parts

    def _parse_value(self) -> Any:
        self._skip_inline_ws()
        if self.i >= self.n:
            raise self._err("missing TOML value")
        if self.s[self.i : self.i + 3] == '"""':
            return self._parse_basic_string(multiline=True)
        if self.s[self.i] == '"':
            return self._parse_basic_string(multiline=False)
        if self.s[self.i : self.i + 3] == "'''":
            return self._parse_literal_string(multiline=True)
        if self.s[self.i] == "'":
            return self._parse_literal_string(multiline=False)
        if self.s[self.i] == "[":
            return self._parse_array()
        if self.s[self.i] == "{":
            return self._parse_inline_table()

        start = self.i
        while self.i < self.n and self.s[self.i] not in (" ", "\t", "\r", "\n", "#", ",", "]", "}"):
            self.i += 1
        tok = self.s[start : self.i]
        if not tok:
            raise self._err("empty TOML value")
        if tok == "true":
            return True
        if tok == "false":
            return False
        clean = tok.replace("_", "")
        try:
            if clean.startswith(("0x", "0X")):
                return int(clean, 16)
            if clean.startswith(("0o", "0O")):
                return int(clean, 8)
            if clean.startswith(("0b", "0B")):
                return int(clean, 2)
            return int(clean, 10)
        except ValueError:
            pass
        try:
            return float(clean)
        except ValueError:
            pass
        # Allow ISO/RFC3339 date/time tokens; reject arbitrary unquoted junk
        if re.fullmatch(r"\d{4}-\d{2}-\d{2}(?:[Tt ]\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:[Zz]|[+-]\d{2}:\d{2})?)?", tok):
            return tok
        raise self._err(f"invalid TOML scalar value {tok!r}")

    def _parse_array(self) -> List[Any]:
        self.i += 1  # consume '['
        arr: List[Any] = []
        while True:
            self._skip_ws_newlines_comments()
            if self.i >= self.n:
                raise self._err("unterminated array")
            if self.s[self.i] == "]":
                self.i += 1
                return arr
            arr.append(self._parse_value())
            self._skip_ws_newlines_comments()
            if self.i < self.n and self.s[self.i] == ",":
                self.i += 1
                continue
            if self.i < self.n and self.s[self.i] == "]":
                self.i += 1
                return arr
            raise self._err("expected ',' or ']' in array")

    def _parse_inline_table(self) -> Dict[str, Any]:
        self.i += 1  # consume '{'
        tbl: Dict[str, Any] = {}
        self._skip_inline_ws()
        if self.i < self.n and self.s[self.i] == "}":
            self.i += 1
            return tbl
        while True:
            keys = self._parse_dotted_key()
            self._skip_inline_ws()
            if self.i >= self.n or self.s[self.i] != "=":
                raise self._err("expected '=' in inline table")
            self.i += 1
            val = self._parse_value()
            self._assign_dotted(tbl, keys, val)
            self._skip_inline_ws()
            if self.i < self.n and self.s[self.i] == ",":
                self.i += 1
                self._skip_inline_ws()
                continue
            if self.i < self.n and self.s[self.i] == "}":
                self.i += 1
                return tbl
            raise self._err("expected ',' or '}' in inline table")

    def _assign_dotted(self, table: Dict[str, Any], keys: List[str], value: Any) -> None:
        cur = table
        for seg in keys[:-1]:
            if seg not in cur:
                cur[seg] = {}
            elif not isinstance(cur[seg], dict):
                raise self._err(f"cannot redefine non-table key {seg!r} as table")
            cur = cur[seg]
        leaf = keys[-1]
        if leaf in cur:
            raise self._err(f"duplicate TOML key {leaf!r}")
        cur[leaf] = value

    def parse(self) -> Dict[str, Any]:
        root: Dict[str, Any] = {}
        cur_table = root
        defined_tables: set[Tuple[str, ...]] = set()
        while True:
            self._skip_ws_newlines_comments()
            if self.i >= self.n:
                break
            if self.s[self.i] == "[":
                is_aot = self.s[self.i : self.i + 2] == "[["
                self.i += 2 if is_aot else 1
                keys = self._parse_dotted_key()
                self._skip_inline_ws()
                if is_aot:
                    if self.s[self.i : self.i + 2] != "]]":
                        raise self._err("expected ']]' closing array-of-tables header")
                    self.i += 2
                else:
                    if self.i >= self.n or self.s[self.i] != "]":
                        raise self._err("expected ']' closing table header")
                    self.i += 1
                self._expect_eol_or_eof()
                if is_aot:
                    parent = root
                    for seg in keys[:-1]:
                        nxt = parent.setdefault(seg, {})
                        if isinstance(nxt, list):
                            nxt = nxt[-1]
                        if not isinstance(nxt, dict):
                            raise self._err(f"key conflict at {seg!r}")
                        parent = nxt
                    leaf = keys[-1]
                    lst = parent.setdefault(leaf, [])
                    if not isinstance(lst, list):
                        raise self._err(f"cannot redefine {leaf!r} as array of tables")
                    new_tbl: Dict[str, Any] = {}
                    lst.append(new_tbl)
                    cur_table = new_tbl
                else:
                    ktup = tuple(keys)
                    if ktup in defined_tables:
                        raise self._err(f"duplicate TOML table [{'.'.join(keys)}]")
                    defined_tables.add(ktup)
                    parent = root
                    for seg in keys:
                        nxt = parent.setdefault(seg, {})
                        if isinstance(nxt, list):
                            nxt = nxt[-1]
                        if not isinstance(nxt, dict):
                            raise self._err(f"key conflict at {seg!r}")
                        parent = nxt
                    cur_table = parent
            else:
                keys = self._parse_dotted_key()
                self._skip_inline_ws()
                if self.i >= self.n or self.s[self.i] != "=":
                    raise self._err("expected '=' after key")
                self.i += 1
                val = self._parse_value()
                self._expect_eol_or_eof()
                self._assign_dotted(cur_table, keys, val)
        return root


def _parse_toml_fallback(text: str) -> Dict[str, Any]:
    return _FallbackTomlParser(text).parse()


def parse_toml_document(text: str) -> Dict[str, Any]:
    if tomllib is not None:
        try:
            return tomllib.loads(text)
        except Exception as exc:
            raise ImageError(f"invalid TOML syntax: {exc}") from exc
    return _parse_toml_fallback(text)


def verify_no_internal_flash_text(text: str, source_label: str) -> None:
    for pat in FORBIDDEN_FLASH_PATTERNS:
        m = re.search(pat, text, flags=re.IGNORECASE)
        if m:
            raise ImageError(
                f"ZERO-BRICK VIOLATION: forbidden internal-flash reference {m.group(0)!r} found in {source_label}"
            )


def verify_no_internal_flash_refs(manifest_path: Path) -> Dict[str, Any]:
    raw = _read_regular_nofollow(manifest_path, MAX_MANIFEST_BYTES, "manifest")
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ImageError(f"manifest {manifest_path.name} is not valid UTF-8: {exc}") from exc

    doc = parse_toml_document(text)

    def _scan_value(val: Any, key_path: str, in_sha256: bool) -> None:
        if isinstance(val, dict):
            for k, v in val.items():
                k_str = str(k)
                child_path = f"{key_path}.{k_str}" if key_path else k_str
                is_sha = (key_path == "" and k_str == "sha256") or in_sha256
                if not is_sha:
                    verify_no_internal_flash_text(k_str, f"{manifest_path.name} ({child_path} key)")
                _scan_value(v, child_path, is_sha)
        elif isinstance(val, list):
            for idx, item in enumerate(val):
                _scan_value(item, f"{key_path}[{idx}]", in_sha256)
        elif isinstance(val, str):
            if in_sha256 and HEX64_RE.fullmatch(val):
                return
            verify_no_internal_flash_text(val, f"{manifest_path.name} ({key_path})")

    _scan_value(doc, "", False)
    return doc


def verify_kexec_mode_consistency(doc: Dict[str, Any], manifest_path: Path) -> None:
    """Fail closed if a decoupled `oc_kexec_jump*.ko` is packed without `kexec_mode = "staged"`."""
    kexec_mod = doc.get("kexec_module")
    if not isinstance(kexec_mod, str):
        return
    base_name = os.path.basename(kexec_mod).lower()
    mode = doc.get("kexec_mode", "embedded")
    if "jump" in base_name and mode != "staged":
        raise ImageError(
            f"kexec_mode mismatch in {manifest_path.name}: decoupled jump module {kexec_mod!r} "
            f'requires kexec_mode = "staged" (got {mode!r}; pass --kexec-mode staged or rebuild host greenlight-boot)'
        )


# ── MBR Partition Table Builder & Parser ─────────────────────────────────────


def lba_to_chs(lba: int) -> Tuple[int, int, int]:
    """Convert LBA to legacy MBR CHS tuple (head, sector_cyl_hi, cyl_lo), clamped at max CHS."""
    if lba >= 1023 * 255 * 63:
        return (0xFE, 0xFF, 0xFF)
    cyl = lba // (255 * 63)
    rem = lba % (255 * 63)
    head = rem // 63
    sec = (rem % 63) + 1
    return (head & 0xFF, ((cyl >> 2) & 0xC0) | (sec & 0x3F), cyl & 0xFF)


def build_mbr(partitions: Sequence[Tuple[int, int, int, int]], disk_id: int = DEFAULT_DISK_ID) -> bytes:
    """Build a 512-byte MBR sector from 4 `(boot_flag, part_type, start_lba, num_sectors)` entries."""
    if len(partitions) != 4:
        raise ImageError(f"MBR requires exactly 4 partition entries, got {len(partitions)}")
    mbr = bytearray(SECTOR_SIZE)
    struct.pack_into("<I", mbr, 440, disk_id & 0xFFFF_FFFF)
    prev_end = ALIGN_SECTORS
    for idx, (boot_flag, part_type, start_lba, num_sectors) in enumerate(partitions):
        if start_lba < prev_end or start_lba % ALIGN_SECTORS != 0:
            raise ImageError(f"partition {idx + 1} misaligned or overlapping: start_lba={start_lba}")
        if num_sectors == 0 or start_lba + num_sectors > MAX_MBR_SECTORS:
            raise ImageError(f"partition {idx + 1} invalid sector count: {num_sectors}")
        prev_end = start_lba + num_sectors
        sh, ss, sc = lba_to_chs(start_lba)
        eh, es, ec = lba_to_chs(start_lba + num_sectors - 1)
        struct.pack_into(
            "<BBBBBBBBII",
            mbr,
            446 + idx * 16,
            boot_flag,
            sh,
            ss,
            sc,
            part_type,
            eh,
            es,
            ec,
            start_lba,
            num_sectors,
        )
    mbr[510] = 0x55
    mbr[511] = 0xAA
    return bytes(mbr)


def parse_mbr(sector0: bytes) -> List[Dict[str, int]]:
    if len(sector0) != SECTOR_SIZE or sector0[510:512] != b"\x55\xAA":
        raise ImageError("invalid MBR boot signature (expected 0x55AA)")
    parts = []
    for idx in range(4):
        boot_flag, _sh, _ss, _sc, ptype, _eh, _es, _ec, start_lba, num_sectors = struct.unpack_from(
            "<BBBBBBBBII", sector0, 446 + idx * 16
        )
        parts.append(
            {
                "index": idx + 1,
                "boot_flag": boot_flag,
                "type": ptype,
                "start_lba": start_lba,
                "num_sectors": num_sectors,
            }
        )
    return parts


# ── Spec-Compliant FAT32 + VFAT LFN Builder ──────────────────────────────────


def _choose_fat32_geometry(total_sectors: int) -> Tuple[int, int, int]:
    """Return `(sec_per_clus, fat_sz32, count_of_clusters)` via closed-form monotonic FAT32 geometry."""
    if total_sectors <= FAT32_RESERVED_SECTORS:
        raise ImageError(
            f"partition size {total_sectors} sectors too small for spec-compliant FAT32 (>= {FAT32_MIN_CLUSTERS} clusters)"
        )
    entries_per_sector = SECTOR_SIZE // 4
    for spc in (64, 32, 16, 8, 4, 2, 1):
        denom = spc * entries_per_sector + FAT32_NUM_FATS
        numer = total_sectors - FAT32_RESERVED_SECTORS + 2 * spc
        if numer <= 0:
            continue
        fat_sz = (numer + denom - 1) // denom
        if fat_sz <= 0:
            continue
        data_sec = total_sectors - FAT32_RESERVED_SECTORS - FAT32_NUM_FATS * fat_sz
        if data_sec <= 0:
            continue
        count = data_sec // spc
        if fat_sz * entries_per_sector < count + 2:
            continue
        if FAT32_MIN_CLUSTERS <= count <= FAT32_MAX_CLUSTERS:
            return (spc, fat_sz, count)
    raise ImageError(
        f"partition size {total_sectors} sectors cannot satisfy spec-compliant FAT32 "
        f"({FAT32_MIN_CLUSTERS}..{FAT32_MAX_CLUSTERS} clusters)"
    )


def _lfn_checksum(short_11: bytes) -> int:
    chk = 0
    for b in short_11:
        chk = (((chk & 1) << 7) + (chk >> 1) + b) & 0xFF
    return chk


def _validate_fat_component_name(name: str) -> None:
    if not name or name in (".", ".."):
        raise ImageError(f"invalid FAT32 entry name: {name!r}")
    try:
        utf16 = name.encode("utf-16-le")
    except UnicodeEncodeError as exc:
        raise ImageError(f"invalid Unicode in FAT32 entry name {name!r}: {exc}") from exc
    code_unit_len = len(utf16) // 2
    if code_unit_len == 0 or code_unit_len > 255:
        raise ImageError(
            f"FAT32 entry name {name!r} has {code_unit_len} UTF-16 code units (must be 1..255)"
        )
    if name.endswith(" ") or name.endswith("."):
        raise ImageError(f"FAT32 forbids trailing space/dot in filename: {name!r}")
    for ch in name:
        code = ord(ch)
        if code < 0x20 or ch in '<>:"/\\|?*':
            raise ImageError(f"illegal FAT32 character {ch!r} in {name!r}")
    stem = name.split(".", 1)[0].upper()
    if stem in FAT32_RESERVED_NAMES:
        raise ImageError(f"reserved FAT32/DOS filename forbidden: {name!r}")


def _clean_short_chars(s: str) -> str:
    allowed = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789$%'-_@~`!(){}^#&")
    out = []
    for ch in s.upper():
        if ch in allowed:
            out.append(ch)
        elif ch not in (" ", "."):
            out.append("_")
    return "".join(out)


def _is_plain_83_uppercase(name: str) -> Tuple[bool, Optional[bytes]]:
    """Return `(True, 11-byte-name)` if `name` fits strictly in 8.3 uppercase ASCII without LFN."""
    if name != name.upper():
        return (False, None)
    parts = name.split(".")
    if len(parts) > 2:
        return (False, None)
    base = parts[0]
    ext = parts[1] if len(parts) == 2 else ""
    if not base or len(base) > 8 or len(ext) > 3:
        return (False, None)
    if _clean_short_chars(base) != base or _clean_short_chars(ext) != ext:
        return (False, None)
    return (True, (base.ljust(8) + ext.ljust(3)).encode("ascii"))


def _make_short_83_name(name: str, used_short: set[bytes]) -> Tuple[bytes, bool]:
    """Generate a unique 11-byte 8.3 short alias and return `(short_11, needs_lfn)`."""
    plain, exact_11 = _is_plain_83_uppercase(name)
    if plain and exact_11 is not None and exact_11 not in used_short:
        used_short.add(exact_11)
        return (exact_11, False)

    stripped = name.lstrip(".")
    if "." in stripped:
        raw_base, raw_ext = stripped.rsplit(".", 1)
    else:
        raw_base, raw_ext = stripped, ""
    base = _clean_short_chars(raw_base) or "FILE"
    ext = _clean_short_chars(raw_ext)[:3]

    for n in range(1, 100000):
        suffix = f"~{n}"
        prefix_len = max(1, 8 - len(suffix))
        cand_base = (base[:prefix_len] + suffix).ljust(8)
        cand_11 = (cand_base + ext.ljust(3)).encode("ascii")
        if cand_11 not in used_short:
            used_short.add(cand_11)
            return (cand_11, True)
    raise ImageError(f"exhausted 8.3 short aliases for {name!r}")


def _encode_lfn_entries(long_name: str, short_11: bytes) -> bytes:
    """Encode VFAT Long File Name directory entries in reverse on-disk order (strict 1..255 UTF-16 code units)."""
    chk = _lfn_checksum(short_11)
    try:
        utf16 = long_name.encode("utf-16-le")
    except UnicodeEncodeError as exc:
        raise ImageError(f"invalid Unicode in FAT32 filename {long_name!r}: {exc}") from exc
    code_units = [struct.unpack_from("<H", utf16, i)[0] for i in range(0, len(utf16), 2)]
    if not (0 < len(code_units) <= 255):
        raise ImageError(
            f"filename {long_name!r} has {len(code_units)} UTF-16 code units (VFAT limit is 1..255)"
        )
    num_entries = (len(code_units) + 12) // 13

    padded = list(code_units)
    if len(padded) < num_entries * 13:
        padded.append(0x0000)
        while len(padded) < num_entries * 13:
            padded.append(0xFFFF)

    out = bytearray()
    for seq in range(num_entries, 0, -1):
        start = (seq - 1) * 13
        chunk = padded[start : start + 13]
        ord_byte = seq | (0x40 if seq == num_entries else 0)
        entry = bytearray(32)
        entry[0] = ord_byte
        for idx, cu in enumerate(chunk[0:5]):
            struct.pack_into("<H", entry, 1 + idx * 2, cu)
        entry[11] = ATTR_LFN
        entry[12] = 0
        entry[13] = chk
        for idx, cu in enumerate(chunk[5:11]):
            struct.pack_into("<H", entry, 14 + idx * 2, cu)
        struct.pack_into("<H", entry, 26, 0)
        for idx, cu in enumerate(chunk[11:13]):
            struct.pack_into("<H", entry, 28 + idx * 2, cu)
        out.extend(entry)
    return bytes(out)


def _encode_short_entry(short_11: bytes, attr: int, first_cluster: int, file_size: int) -> bytes:
    entry = bytearray(32)
    entry[0:11] = short_11
    entry[11] = attr
    struct.pack_into("<H", entry, 14, FAT_FIXED_TIME)
    struct.pack_into("<H", entry, 16, FAT_FIXED_DATE)
    struct.pack_into("<H", entry, 18, FAT_FIXED_DATE)
    struct.pack_into("<H", entry, 20, (first_cluster >> 16) & 0xFFFF)
    struct.pack_into("<H", entry, 22, FAT_FIXED_TIME)
    struct.pack_into("<H", entry, 24, FAT_FIXED_DATE)
    struct.pack_into("<H", entry, 26, first_cluster & 0xFFFF)
    struct.pack_into("<I", entry, 28, file_size & 0xFFFF_FFFF)
    return bytes(entry)


class Fat32PartitionWriter:
    """In-place sparse FAT32 + VFAT LFN filesystem writer directly inside an output image."""

    def __init__(self, img_file, part_start_lba: int, total_sectors: int, volume_label: str = FAT32_VOLUME_LABEL):
        self.f = img_file
        self.part_start_lba = part_start_lba
        self.part_byte_off = part_start_lba * SECTOR_SIZE
        self.total_sectors = total_sectors
        self.volume_label = volume_label.upper()[:11].ljust(11)
        self.spc, self.fat_sz32, self.count_of_clusters = _choose_fat32_geometry(total_sectors)
        self.cluster_bytes = self.spc * SECTOR_SIZE
        self.data_start_sector = FAT32_RESERVED_SECTORS + FAT32_NUM_FATS * self.fat_sz32

        # Cluster allocation table: index 0, 1 reserved; cluster 2 = root directory
        self.fat: List[int] = [0x0FFF_FFF8, 0x0FFF_FFFF]
        self.max_cluster = self.count_of_clusters + 1

    def _alloc_clusters(self, count: int) -> List[int]:
        if count <= 0:
            return []
        start = len(self.fat)
        if start + count - 1 > self.max_cluster:
            raise ImageError(
                f"CMUBOOT FAT32 partition full: needed cluster {start + count - 1} > max {self.max_cluster}"
            )
        clusters = list(range(start, start + count))
        for i, c in enumerate(clusters):
            nxt = clusters[i + 1] if i + 1 < len(clusters) else FAT32_EOC
            self.fat.append(nxt)
        return clusters

    def _write_cluster_bytes(self, cluster: int, payload: bytes) -> None:
        if len(payload) > self.cluster_bytes:
            raise ImageError("internal error: cluster payload overflow")
        sec = self.data_start_sector + (cluster - 2) * self.spc
        self.f.seek(self.part_byte_off + sec * SECTOR_SIZE)
        self.f.write(payload)
        rem = self.cluster_bytes - len(payload)
        if rem > 0:
            self.f.write(b"\x00" * rem)

    def _write_file_stream(self, src_path: Path) -> Tuple[int, int]:
        flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
        try:
            fd = os.open(src_path, flags)
        except OSError as exc:
            raise ImageError(f"refusing non-regular/symlink payload in CMUBOOT tree: {src_path} ({exc})") from exc
        try:
            st = os.fstat(fd)
            if not stat.S_ISREG(st.st_mode):
                raise ImageError(f"refusing non-regular payload in CMUBOOT tree: {src_path}")
            size = st.st_size
            if size > 0xFFFF_FFFF:
                raise ImageError(f"file exceeds FAT32 4 GiB limit: {src_path}")
            if size == 0:
                if os.read(fd, 1) != b"":
                    raise ImageError(f"file grew concurrently while packing {src_path}")
                return (0, 0)
            n_clus = (size + self.cluster_bytes - 1) // self.cluster_bytes
            clusters = self._alloc_clusters(n_clus)
            with os.fdopen(fd, "rb") as rf:
                fd = -1
                remaining = size
                for clus in clusters:
                    to_read = min(self.cluster_bytes, remaining)
                    buf = rf.read(to_read)
                    if len(buf) != to_read:
                        raise ImageError(f"short read while packing {src_path}")
                    self._write_cluster_bytes(clus, buf)
                    remaining -= to_read
                if rf.read(1) != b"":
                    raise ImageError(f"file grew concurrently while packing {src_path}")
            return (clusters[0], size)
        finally:
            if fd >= 0:
                os.close(fd)

    def _populate_dir(self, host_dir: Path, is_root: bool, parent_cluster: int, depth: int = 0) -> int:
        if depth > 16:
            raise ImageError(f"directory nesting too deep (>16) under {host_dir}")
        entries = sorted(os.listdir(host_dir))
        used_short: set[bytes] = set()
        seen_ci: set[str] = set()

        dir_records = bytearray()
        if is_root:
            dir_records.extend(_encode_short_entry(self.volume_label.encode("ascii"), ATTR_VOLUME_ID, 0, 0))
            self_clusters_reserved = self._alloc_clusters(1)
            self_cluster = self_clusters_reserved[0]
        else:
            self_clusters_reserved = self._alloc_clusters(1)
            self_cluster = self_clusters_reserved[0]
            dir_records.extend(_encode_short_entry(b".          ", ATTR_DIRECTORY, self_cluster, 0))
            # FAT32 spec: `..` cluster for direct children of root MUST be 0!
            dotdot_clus = 0 if parent_cluster == 2 else parent_cluster
            dir_records.extend(_encode_short_entry(b"..         ", ATTR_DIRECTORY, dotdot_clus, 0))

        for name in entries:
            _validate_fat_component_name(name)
            ci = name.casefold()
            if ci in seen_ci:
                raise ImageError(f"case-insensitive FAT32 filename collision in {host_dir}: {name!r}")
            seen_ci.add(ci)

            full = host_dir / name
            st = os.lstat(full)
            if stat.S_ISLNK(st.st_mode):
                raise ImageError(f"symlink rejected in CMUBOOT staging tree: {full}")
            short_11, needs_lfn = _make_short_83_name(name, used_short)
            if stat.S_ISDIR(st.st_mode):
                child_clus = self._populate_dir(full, is_root=False, parent_cluster=self_cluster, depth=depth + 1)
                if needs_lfn:
                    dir_records.extend(_encode_lfn_entries(name, short_11))
                dir_records.extend(_encode_short_entry(short_11, ATTR_DIRECTORY, child_clus, 0))
            elif stat.S_ISREG(st.st_mode):
                first_clus, fsize = self._write_file_stream(full)
                if needs_lfn:
                    dir_records.extend(_encode_lfn_entries(name, short_11))
                dir_records.extend(_encode_short_entry(short_11, ATTR_ARCHIVE, first_clus, fsize))
            else:
                raise ImageError(f"unsupported file type in CMUBOOT staging tree: {full}")

            if len(dir_records) > FAT32_MAX_DIR_BYTES:
                raise ImageError(
                    f"FAT32 directory {host_dir} exceeds spec limit of {FAT32_MAX_DIR_BYTES} bytes (65536 entries)"
                )

        # Write directory clusters (extending chain if directory exceeds 1 cluster)
        n_clus = max(1, (len(dir_records) + self.cluster_bytes - 1) // self.cluster_bytes)
        chain = [self_cluster]
        if n_clus > 1:
            extra = self._alloc_clusters(n_clus - 1)
            self.fat[self_cluster] = extra[0]
            chain.extend(extra)
        for idx, clus in enumerate(chain):
            chunk = bytes(dir_records[idx * self.cluster_bytes : (idx + 1) * self.cluster_bytes])
            self._write_cluster_bytes(clus, chunk)
        return self_cluster

    def write_from_directory(self, boot_dir: Path) -> Dict[str, int]:
        root_clus = self._populate_dir(boot_dir, is_root=True, parent_cluster=2)
        if root_clus != 2:
            raise ImageError(f"internal FAT32 error: root cluster expected 2, got {root_clus}")

        # Build Boot Sector (Sector 0) and FSInfo (Sector 1)
        bpb = bytearray(SECTOR_SIZE)
        bpb[0:3] = b"\xEB\x58\x90"
        bpb[3:11] = b"MSWIN4.1"
        struct.pack_into("<H", bpb, 11, SECTOR_SIZE)
        bpb[13] = self.spc
        struct.pack_into("<H", bpb, 14, FAT32_RESERVED_SECTORS)
        bpb[16] = FAT32_NUM_FATS
        struct.pack_into("<H", bpb, 17, 0)
        struct.pack_into("<H", bpb, 19, 0)
        bpb[21] = 0xF8
        struct.pack_into("<H", bpb, 22, 0)
        struct.pack_into("<H", bpb, 24, 63)
        struct.pack_into("<H", bpb, 26, 255)
        struct.pack_into("<I", bpb, 28, self.part_start_lba)
        struct.pack_into("<I", bpb, 32, self.total_sectors)
        struct.pack_into("<I", bpb, 36, self.fat_sz32)
        struct.pack_into("<H", bpb, 40, 0)
        struct.pack_into("<H", bpb, 42, 0)
        struct.pack_into("<I", bpb, 44, 2)  # RootClus
        struct.pack_into("<H", bpb, 48, 1)  # FSInfo
        struct.pack_into("<H", bpb, 50, 6)  # BkBootSec
        bpb[64] = 0x80
        bpb[66] = 0x29
        struct.pack_into("<I", bpb, 67, DEFAULT_VOL_ID)
        bpb[71:82] = self.volume_label.encode("ascii")
        bpb[82:90] = b"FAT32   "
        bpb[510] = 0x55
        bpb[511] = 0xAA

        allocated_data_clusters = len(self.fat) - 2
        free_clusters = self.count_of_clusters - allocated_data_clusters
        next_free = len(self.fat) if len(self.fat) <= self.max_cluster else 0xFFFF_FFFF

        fsinfo = bytearray(SECTOR_SIZE)
        struct.pack_into("<I", fsinfo, 0, 0x41615252)
        struct.pack_into("<I", fsinfo, 484, 0x61417272)
        struct.pack_into("<I", fsinfo, 488, free_clusters)
        struct.pack_into("<I", fsinfo, 492, next_free)
        struct.pack_into("<I", fsinfo, 508, 0xAA550000)

        # Write Primary + Backup Boot Sector & FSInfo
        for base_sec in (0, 6):
            self.f.seek(self.part_byte_off + base_sec * SECTOR_SIZE)
            self.f.write(bpb)
            self.f.write(fsinfo)

        # Serialize active FAT entries (remaining FAT sectors remain sparse zeros!)
        fat_bytes = bytearray(len(self.fat) * 4)
        for idx, val in enumerate(self.fat):
            struct.pack_into("<I", fat_bytes, idx * 4, val & 0x0FFF_FFFF)

        for fat_copy in range(FAT32_NUM_FATS):
            fat_sec = FAT32_RESERVED_SECTORS + fat_copy * self.fat_sz32
            self.f.seek(self.part_byte_off + fat_sec * SECTOR_SIZE)
            self.f.write(fat_bytes)

        return {
            "sectors_per_cluster": self.spc,
            "fat_sectors": self.fat_sz32,
            "total_clusters": self.count_of_clusters,
            "used_clusters": allocated_data_clusters,
        }


# ── Pure-Python Offline FAT32 + VFAT LFN Verifier & Extractor ────────────────


def _verify_fsinfo_signatures(sector: bytes, label: str) -> None:
    if len(sector) != SECTOR_SIZE:
        raise ImageError(f"p1 FAT32 {label} truncated ({len(sector)} bytes)")
    lead, struc, trail = (
        struct.unpack_from("<I", sector, 0)[0],
        struct.unpack_from("<I", sector, 484)[0],
        struct.unpack_from("<I", sector, 508)[0],
    )
    if (lead, struc, trail) != (0x41615252, 0x61417272, 0xAA550000):
        raise ImageError(f"p1 FAT32 {label} signatures invalid")


def _read_fat32_and_extract(img_file, start_lba: int, num_sectors: int, extract_dir: Path) -> Dict[str, object]:
    part_off = start_lba * SECTOR_SIZE
    img_file.seek(part_off)
    bpb = img_file.read(SECTOR_SIZE)
    fsinfo = img_file.read(SECTOR_SIZE)
    if len(bpb) != SECTOR_SIZE or bpb[510:512] != b"\x55\xAA":
        raise ImageError("p1 FAT32 boot sector invalid signature")
    _verify_fsinfo_signatures(fsinfo, "primary FSInfo")

    byts_per_sec = struct.unpack_from("<H", bpb, 11)[0]
    spc = bpb[13]
    rsvd_sec = struct.unpack_from("<H", bpb, 14)[0]
    num_fats = bpb[16]
    tot_sec32 = struct.unpack_from("<I", bpb, 32)[0]
    fat_sz32 = struct.unpack_from("<I", bpb, 36)[0]
    root_clus = struct.unpack_from("<I", bpb, 44)[0]
    fsinfo_sec = struct.unpack_from("<H", bpb, 48)[0]
    bk_boot_sec = struct.unpack_from("<H", bpb, 50)[0]
    vol_label = bpb[71:82].decode("ascii", errors="replace").strip()
    fs_type = bpb[82:90].decode("ascii", errors="replace").strip()

    if byts_per_sec != SECTOR_SIZE:
        raise ImageError(f"invalid FAT32 BPB_BytsPerSec={byts_per_sec} (expected {SECTOR_SIZE})")
    if spc not in (1, 2, 4, 8, 16, 32, 64, 128):
        raise ImageError(f"invalid FAT32 BPB_SecPerClus={spc} (must be power of two 1..128)")
    if num_fats != FAT32_NUM_FATS:
        raise ImageError(f"invalid FAT32 BPB_NumFATs={num_fats} (expected {FAT32_NUM_FATS})")
    if rsvd_sec < 8:
        raise ImageError(f"invalid FAT32 BPB_RsvdSecCnt={rsvd_sec} (must be >= 8 for backup BPB & FSInfo)")
    if fsinfo_sec != 1 or bk_boot_sec != 6 or bk_boot_sec + 1 >= rsvd_sec:
        raise ImageError(
            f"invalid FAT32 FSInfo/BkBootSec geometry (fsinfo={fsinfo_sec}, bk_boot={bk_boot_sec}, rsvd={rsvd_sec})"
        )
    if tot_sec32 != num_sectors:
        raise ImageError(f"FAT32 BPB_TotSec32 ({tot_sec32}) != MBR partition sectors ({num_sectors})")
    if fat_sz32 == 0:
        raise ImageError("invalid FAT32 BPB_FATSz32=0")
    if vol_label != FAT32_VOLUME_LABEL:
        raise ImageError(f"p1 FAT32 volume label mismatch: expected {FAT32_VOLUME_LABEL!r}, got {vol_label!r}")
    if fs_type != "FAT32":
        raise ImageError(f"p1 BS_FilSysType mismatch: expected 'FAT32', got {fs_type!r}")

    # Verify backup boot sector (sector 6) and backup FSInfo (sector 7)
    img_file.seek(part_off + bk_boot_sec * SECTOR_SIZE)
    bk_bpb = img_file.read(SECTOR_SIZE)
    bk_fsinfo = img_file.read(SECTOR_SIZE)
    if len(bk_bpb) != SECTOR_SIZE or bk_bpb != bpb:
        raise ImageError("p1 FAT32 backup boot sector does not match primary boot sector")
    _verify_fsinfo_signatures(bk_fsinfo, "backup FSInfo (sector 7)")
    if bk_fsinfo != fsinfo:
        raise ImageError("p1 FAT32 backup FSInfo (sector 7) does not match primary FSInfo")

    data_sec = tot_sec32 - rsvd_sec - num_fats * fat_sz32
    if data_sec <= 0:
        raise ImageError(f"invalid FAT32 layout: non-positive data sector count ({data_sec})")
    total_clusters = data_sec // spc
    if total_clusters < FAT32_MIN_CLUSTERS or total_clusters > FAT32_MAX_CLUSTERS:
        raise ImageError(
            f"p1 cluster count {total_clusters} outside FAT32 bounds ({FAT32_MIN_CLUSTERS}..{FAT32_MAX_CLUSTERS})"
        )
    if fat_sz32 * SECTOR_SIZE < (total_clusters + 2) * 4:
        raise ImageError(
            f"p1 FAT32 BPB_FATSz32 ({fat_sz32} sectors) too small for {total_clusters + 2} FAT entries"
        )
    if root_clus < 2 or root_clus >= total_clusters + 2:
        raise ImageError(f"p1 FAT32 BPB_RootClus ({root_clus}) out of valid range 2..{total_clusters + 1}")

    # Verify FAT1 == FAT2 exact mirror
    fat_byte_len = fat_sz32 * SECTOR_SIZE
    img_file.seek(part_off + rsvd_sec * SECTOR_SIZE)
    fat1_raw = img_file.read(fat_byte_len)
    fat2_raw = img_file.read(fat_byte_len)
    if len(fat1_raw) != fat_byte_len or len(fat2_raw) != fat_byte_len:
        raise ImageError("p1 FAT32 FAT tables truncated")
    if fat1_raw != fat2_raw:
        raise ImageError("p1 FAT32 FAT1 and FAT2 copies differ!")

    fat_entries = [struct.unpack_from("<I", fat1_raw, i * 4)[0] & 0x0FFF_FFFF for i in range(total_clusters + 2)]
    cluster_bytes = spc * SECTOR_SIZE
    data_start_sec = rsvd_sec + num_fats * fat_sz32
    claimed_clusters: set[int] = set()

    def read_chain(start_clus: int) -> bytes:
        if start_clus < 2 or start_clus >= total_clusters + 2:
            raise ImageError(
                f"FAT32 invalid start cluster {start_clus:#x} (valid range 2..{total_clusters + 1})"
            )
        buf = bytearray()
        cur = start_clus
        seen: set[int] = set()
        while True:
            if cur in seen:
                raise ImageError(f"FAT32 cluster cycle detected at cluster {cur}")
            if cur in claimed_clusters:
                raise ImageError(f"FAT32 cross-linked cluster {cur}")
            seen.add(cur)
            claimed_clusters.add(cur)
            sec = data_start_sec + (cur - 2) * spc
            img_file.seek(part_off + sec * SECTOR_SIZE)
            chunk = img_file.read(cluster_bytes)
            if len(chunk) != cluster_bytes:
                raise ImageError(f"FAT32 truncated cluster read at cluster {cur}")
            buf.extend(chunk)
            nxt = fat_entries[cur]
            if nxt >= FAT32_EOC_MIN:
                break
            if nxt < 2 or nxt >= total_clusters + 2:
                raise ImageError(f"FAT32 invalid next cluster {nxt:#x} from {cur}")
            cur = nxt
        return bytes(buf)

    root_vol_entry_label: Optional[str] = None
    extracted_files: List[str] = []

    def walk_dir(dir_clus: int, out_dir: Path, rel_prefix: str, is_root: bool, depth: int = 0) -> None:
        nonlocal root_vol_entry_label
        if depth > 16:
            raise ImageError("FAT32 directory recursion exceeded depth 16")
        if dir_clus < 2 or dir_clus >= total_clusters + 2:
            raise ImageError(f"FAT32 invalid directory cluster {dir_clus:#x} for {rel_prefix or '/'}")
        out_dir.mkdir(parents=True, exist_ok=True)
        raw = read_chain(dir_clus)
        if len(raw) > FAT32_MAX_DIR_BYTES:
            raise ImageError(f"FAT32 directory exceeds spec limit ({len(raw)} bytes)")

        # List of (raw_first, seq, chk, units_13) in on-disk reverse order
        lfn_parts: List[Tuple[int, int, int, List[int]]] = []
        seen_names_ci: set[str] = set()

        for off in range(0, len(raw), 32):
            ent = raw[off : off + 32]
            if len(ent) != 32:
                raise ImageError("FAT32 truncated directory entry")
            first = ent[0]
            if first == 0x00:
                if lfn_parts:
                    raise ImageError("orphaned VFAT LFN entries before end of directory")
                break
            if first == 0xE5:
                lfn_parts.clear()
                continue
            attr = ent[11]
            if attr == ATTR_LFN:
                seq = first & 0x1F
                if seq < 1 or seq > 20:
                    raise ImageError(f"invalid VFAT LFN sequence number {seq} (raw 0x{first:02x})")
                if ent[12] != 0 or struct.unpack_from("<H", ent, 26)[0] != 0:
                    raise ImageError("corrupt VFAT LFN entry (non-zero LDIR_Type or LDIR_FstClusLO)")
                chk = ent[13]
                units = [
                    struct.unpack_from("<H", ent, pos)[0]
                    for pos in (1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30)
                ]
                lfn_parts.append((first, seq, chk, units))
                continue
            if attr & ATTR_VOLUME_ID:
                if lfn_parts:
                    raise ImageError("orphaned VFAT LFN entries before volume label")
                if is_root and root_vol_entry_label is None:
                    root_vol_entry_label = ent[0:11].decode("ascii", errors="replace").strip()
                continue

            short_11 = ent[0:11]
            from_lfn = False
            if lfn_parts:
                from_lfn = True
                expected_chk = _lfn_checksum(short_11)
                total_lfn = len(lfn_parts)
                for idx_disk, (raw_first, seq, chk, _units) in enumerate(lfn_parts):
                    expected_seq = total_lfn - idx_disk
                    is_last_flag = (raw_first & 0x40) != 0
                    if seq != expected_seq or chk != expected_chk or is_last_flag != (idx_disk == 0):
                        raise ImageError(
                            f"corrupt VFAT LFN sequence/order/checksum for short entry {short_11!r}"
                        )
                units_all: List[int] = []
                for _rf, _sq, _ck, units in reversed(lfn_parts):
                    units_all.extend(units)
                lfn_parts.clear()

                trimmed: List[int] = []
                saw_nul = False
                for u in units_all:
                    if not saw_nul:
                        if u == 0x0000:
                            saw_nul = True
                        elif u == 0xFFFF:
                            raise ImageError(f"corrupt VFAT LFN padding (0xFFFF before NUL) for {short_11!r}")
                        else:
                            trimmed.append(u)
                    else:
                        if u != 0xFFFF:
                            raise ImageError(f"corrupt VFAT LFN padding (non-0xFFFF after NUL) for {short_11!r}")

                if not (0 < len(trimmed) <= 255):
                    raise ImageError(
                        f"invalid VFAT LFN length ({len(trimmed)} UTF-16 code units) for {short_11!r}"
                    )
                try:
                    name = struct.pack(f"<{len(trimmed)}H", *trimmed).decode("utf-16-le")
                except UnicodeDecodeError as exc:
                    raise ImageError(f"invalid UTF-16 in VFAT LFN for {short_11!r}: {exc}") from exc
            else:
                base = short_11[0:8].decode("ascii", errors="replace").rstrip(" ")
                ext = short_11[8:11].decode("ascii", errors="replace").rstrip(" ")
                name = f"{base}.{ext}" if ext else base

            if name in (".", ".."):
                if is_root or from_lfn:
                    raise ImageError(f"invalid FAT32 dot entry {name!r} (is_root={is_root}, from_lfn={from_lfn})")
                continue
            if not name or "/" in name or "\\" in name or any(ord(ch) < 0x20 for ch in name):
                raise ImageError(f"unsafe FAT32 filename rejected during extraction: {name!r}")

            ci = name.casefold()
            if ci in seen_names_ci:
                raise ImageError(f"duplicate FAT32 directory entry {name!r} in {rel_prefix or '/'}")
            seen_names_ci.add(ci)

            clus_hi = struct.unpack_from("<H", ent, 20)[0]
            clus_lo = struct.unpack_from("<H", ent, 26)[0]
            first_clus = (clus_hi << 16) | clus_lo
            fsize = struct.unpack_from("<I", ent, 28)[0]

            rel = f"{rel_prefix}/{name}" if rel_prefix else name
            if attr & ATTR_DIRECTORY:
                if fsize != 0:
                    raise ImageError(f"FAT32 directory {rel} has non-zero file size ({fsize})")
                if first_clus < 2 or first_clus >= total_clusters + 2:
                    raise ImageError(f"FAT32 directory {rel} has invalid start cluster {first_clus:#x}")
                walk_dir(first_clus, out_dir / name, rel, is_root=False, depth=depth + 1)
            else:
                if fsize == 0:
                    if first_clus != 0:
                        raise ImageError(
                            f"0-byte FAT32 file {rel} has non-zero first cluster {first_clus:#x}"
                        )
                    blob = b""
                else:
                    blob = read_chain(first_clus)
                    if len(blob) < fsize:
                        raise ImageError(f"truncated FAT32 cluster chain for {rel}: {len(blob)} < {fsize}")
                    if len(blob) >= fsize + cluster_bytes:
                        raise ImageError(
                            f"oversized FAT32 cluster chain for {rel}: {len(blob)} bytes for {fsize}-byte file"
                        )
                dest_file = out_dir / name
                if dest_file.is_dir():
                    raise ImageError(f"FAT32 filename collision with directory: {rel}")
                dest_file.write_bytes(blob[:fsize])
                extracted_files.append(rel)

    walk_dir(root_clus, extract_dir, "", is_root=True)
    if root_vol_entry_label != FAT32_VOLUME_LABEL:
        raise ImageError(
            f"p1 FAT32 root directory volume label mismatch: expected {FAT32_VOLUME_LABEL!r}, got {root_vol_entry_label!r}"
        )

    return {
        "volume_label": vol_label,
        "total_clusters": total_clusters,
        "sectors_per_cluster": spc,
        "extracted_files": sorted(extracted_files),
    }


# ── ext4 Formatting & Verification (Loop-Free via mke2fs) ────────────────────


def format_ext4_into_image(
    img_file,
    start_lba: int,
    num_sectors: int,
    label: str,
    mke2fs_bin: str,
    populate_dir: Optional[Path] = None,
) -> None:
    part_bytes = num_sectors * SECTOR_SIZE
    with tempfile.TemporaryDirectory(prefix="gl-ext4-") as td:
        part_img = Path(td) / f"{label}.ext4"
        with open(part_img, "wb") as pf:
            pf.truncate(part_bytes)

        base_cmd = [mke2fs_bin, "-t", "ext4", "-q", "-F", "-L", label, "-m", "0"]
        if populate_dir is not None:
            base_cmd.extend(["-d", str(populate_dir)])

        # Disable `orphan_file` (default in e2fsprogs 1.47+) so Ubuntu 22.04 e2fsprogs 1.46.5 stays compatible.
        cmd_compat = [mke2fs_bin, "-t", "ext4", "-O", "^orphan_file", "-q", "-F", "-L", label, "-m", "0"]
        if populate_dir is not None:
            cmd_compat.extend(["-d", str(populate_dir)])
        cmd_compat.append(str(part_img))

        proc = subprocess.run(cmd_compat, capture_output=True, text=True)
        if proc.returncode != 0 and "orphan_file" in (proc.stderr + proc.stdout).lower():
            # Older e2fsprogs (< 1.47) does not know `orphan_file` (and won't enable it) — fall back cleanly.
            with open(part_img, "wb") as pf:
                pf.truncate(part_bytes)
            proc = subprocess.run([*base_cmd, str(part_img)], capture_output=True, text=True)

        if proc.returncode != 0:
            raise ImageError(f"mke2fs failed for {label}: {proc.stderr.strip() or proc.stdout.strip()}")

        # Sparse copy into output disk image (skip all-zero 64 KiB blocks!)
        base_off = start_lba * SECTOR_SIZE
        chunk_sz = 64 * 1024
        zero_chunk = b"\x00" * chunk_sz
        with open(part_img, "rb") as pf:
            offset = 0
            while offset < part_bytes:
                buf = pf.read(min(chunk_sz, part_bytes - offset))
                if not buf:
                    break
                is_zero = (buf == zero_chunk) if len(buf) == chunk_sz else (buf == b"\x00" * len(buf))
                if not is_zero:
                    img_file.seek(base_off + offset)
                    img_file.write(buf)
                offset += len(buf)


def verify_ext4_partition(
    img_file,
    start_lba: int,
    num_sectors: int,
    expected_label: str,
    e2fsck_bin: Optional[str],
    run_fsck: bool,
) -> Dict[str, object]:
    part_off = start_lba * SECTOR_SIZE
    part_bytes = num_sectors * SECTOR_SIZE
    img_file.seek(part_off + EXT4_SUPER_OFFSET)
    sb = img_file.read(1024)
    if len(sb) < 1024:
        raise ImageError(f"ext4 partition {expected_label} superblock truncated ({len(sb)} bytes)")

    inodes_count = struct.unpack_from("<I", sb, 0x00)[0]
    blocks_lo = struct.unpack_from("<I", sb, 0x04)[0]
    log_block_size = struct.unpack_from("<I", sb, 0x18)[0]
    blocks_per_group = struct.unpack_from("<I", sb, 0x20)[0]
    inodes_per_group = struct.unpack_from("<I", sb, 0x28)[0]
    magic = struct.unpack_from("<H", sb, 0x38)[0]
    fs_state = struct.unpack_from("<H", sb, 0x3A)[0]
    feature_compat = struct.unpack_from("<I", sb, 0x5C)[0]
    feature_incompat = struct.unpack_from("<I", sb, 0x60)[0]
    vol_name = sb[0x78 : 0x78 + 16].split(b"\x00", 1)[0].decode("utf-8", errors="replace")

    if magic != EXT4_MAGIC:
        raise ImageError(
            f"partition {expected_label} invalid ext4 superblock magic 0x{magic:04x} (expected 0x{EXT4_MAGIC:04x})"
        )
    if vol_name != expected_label:
        raise ImageError(f"ext4 label mismatch: expected {expected_label!r}, got {vol_name!r}")
    if fs_state != EXT4_VALID_FS:
        raise ImageError(
            f"ext4 partition {expected_label} not cleanly unmounted (s_state={fs_state}, expected {EXT4_VALID_FS})"
        )
    if log_block_size > 6:
        raise ImageError(
            f"ext4 partition {expected_label} invalid s_log_block_size={log_block_size} (expected 0..6)"
        )
    block_size = 1024 << log_block_size
    blocks_hi = struct.unpack_from("<I", sb, 0x150)[0] if (feature_incompat & EXT4_FEATURE_INCOMPAT_64BIT) else 0
    blocks_count = (blocks_hi << 32) | blocks_lo
    if blocks_count == 0 or blocks_count * block_size > part_bytes:
        raise ImageError(
            f"ext4 partition {expected_label} geometry invalid: blocks_count={blocks_count} * {block_size} "
            f"> partition bytes {part_bytes}"
        )
    if inodes_count == 0 or blocks_per_group == 0 or inodes_per_group == 0:
        raise ImageError(
            f"ext4 partition {expected_label} corrupt superblock counts "
            f"(inodes={inodes_count}, bpg={blocks_per_group}, ipg={inodes_per_group})"
        )
    if not (feature_compat & EXT4_FEATURE_COMPAT_HAS_JOURNAL):
        raise ImageError(
            f"ext4 partition {expected_label} missing required HAS_JOURNAL feature (compat=0x{feature_compat:x})"
        )
    if not (feature_incompat & EXT4_FEATURE_INCOMPAT_EXTENTS):
        raise ImageError(
            f"ext4 partition {expected_label} missing required EXTENTS feature (incompat=0x{feature_incompat:x})"
        )

    fsck_status = "superblock_ok"
    if run_fsck and e2fsck_bin:
        with tempfile.TemporaryDirectory(prefix="gl-e2fsck-") as td:
            part_tmp = Path(td) / f"{expected_label}.ext4"
            with open(part_tmp, "wb") as pf:
                pf.truncate(part_bytes)
                img_file.seek(part_off)
                remaining = part_bytes
                chunk_sz = 256 * 1024
                zero_chunk = b"\x00" * chunk_sz
                offset = 0
                while remaining > 0:
                    buf = img_file.read(min(chunk_sz, remaining))
                    if not buf:
                        break
                    is_zero = (buf == zero_chunk) if len(buf) == chunk_sz else (buf == b"\x00" * len(buf))
                    if not is_zero:
                        pf.seek(offset)
                        pf.write(buf)
                    offset += len(buf)
                    remaining -= len(buf)
            proc = subprocess.run([e2fsck_bin, "-fn", str(part_tmp)], capture_output=True, text=True)
            if proc.returncode != 0:
                raise ImageError(
                    f"e2fsck -fn failed on {expected_label}: {proc.stderr.strip() or proc.stdout.strip()}"
                )
            fsck_status = "e2fsck_ok"

    return {
        "label": vol_name,
        "magic": f"0x{magic:04x}",
        "block_size": block_size,
        "blocks": blocks_count,
        "fsck": fsck_status,
    }


# ── Build & Verify Orchestration ─────────────────────────────────────────────


def _validate_non_symlink_input_dir(raw_path: str, flag_name: str) -> Path:
    stripped = raw_path.rstrip("/") or "/"
    check_no_symlink_components(stripped)
    p = Path(stripped)
    if p.is_symlink() or not p.is_dir():
        raise ImageError(f"{flag_name} must be a non-symlink directory: {raw_path}")
    return p.resolve()


def cmd_build(args: argparse.Namespace) -> int:
    # Validate all paths BEFORE allocating any output image!
    boot_dir = _validate_non_symlink_input_dir(args.boot_dir, "--boot-dir")
    rootfs_a = _validate_non_symlink_input_dir(args.rootfs_a, "--rootfs-a") if args.rootfs_a else None
    data_src = _validate_non_symlink_input_dir(args.data_dir, "--data-dir") if args.data_dir else None

    out_img = Path(args.output)
    check_safe_output_image_path(out_img)

    manifest_path = boot_dir / "cmu-boot.toml"
    if manifest_path.is_symlink() or not manifest_path.is_file():
        raise ImageError(f"boot_dir is missing regular cmu-boot.toml: {boot_dir}")

    if args.boot_mib < MIN_BOOT_MIB:
        raise ImageError(f"--boot-mib must be >= {MIN_BOOT_MIB} for strict FAT32 (>= 65,525 clusters)")
    if args.sys_mib < MIN_EXT4_MIB or args.data_mib < MIN_EXT4_MIB:
        raise ImageError(f"--sys-mib and --data-mib must be >= {MIN_EXT4_MIB}")

    carrier_bin = boot_dir / "greenlight-boot"
    if carrier_bin.exists() or carrier_bin.is_symlink():
        abi_desc = verify_armv7_static_carrier_elf(carrier_bin)
        print(f"  [OK] carrier binary verified: {abi_desc}")

    manifest_doc = verify_no_internal_flash_refs(manifest_path)
    verify_kexec_mode_consistency(manifest_doc, manifest_path)

    mke2fs_bin = find_tool("mke2fs") or find_tool("mkfs.ext4")
    if not mke2fs_bin:
        raise ImageError(
            "mke2fs / mkfs.ext4 not found (install e2fsprogs, e.g. `brew install e2fsprogs` on macOS)"
        )

    boot_sectors = args.boot_mib * (MIB // SECTOR_SIZE)
    sys_sectors = args.sys_mib * (MIB // SECTOR_SIZE)
    data_sectors = args.data_mib * (MIB // SECTOR_SIZE)

    p1_start = ALIGN_SECTORS
    p2_start = p1_start + boot_sectors
    p3_start = p2_start + sys_sectors
    p4_start = p3_start + sys_sectors
    total_sectors = p4_start + data_sectors
    total_bytes = total_sectors * SECTOR_SIZE

    mbr_bytes = build_mbr(
        [
            (0x80, 0x0C, p1_start, boot_sectors),
            (0x00, 0x83, p2_start, sys_sectors),
            (0x00, 0x83, p3_start, sys_sectors),
            (0x00, 0x83, p4_start, data_sectors),
        ]
    )

    out_img.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{out_img.name}.", suffix=".tmp", dir=str(out_img.parent))
    tmp_path = Path(tmp_name)
    try:
        try:
            os.fchmod(fd, 0o644)
        except OSError:
            pass
        with os.fdopen(fd, "r+b") as img_f:
            fd = -1
            img_f.truncate(total_bytes)
            img_f.seek(0)
            img_f.write(mbr_bytes)

            fat_writer = Fat32PartitionWriter(img_f, p1_start, boot_sectors, FAT32_VOLUME_LABEL)
            fat_info = fat_writer.write_from_directory(boot_dir)

            format_ext4_into_image(img_f, p2_start, sys_sectors, "GL_SYS_A", mke2fs_bin, rootfs_a)
            format_ext4_into_image(img_f, p3_start, sys_sectors, "GL_SYS_B", mke2fs_bin, None)
            format_ext4_into_image(img_f, p4_start, data_sectors, "GL_DATA", mke2fs_bin, data_src)

            img_f.flush()
            os.fsync(img_f.fileno())

        check_safe_output_image_path(out_img)
        os.replace(tmp_path, out_img)
        dir_fd = os.open(out_img.parent, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
    except Exception:
        if fd >= 0:
            os.close(fd)
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise

    st = os.stat(out_img)
    allocated_bytes = getattr(st, "st_blocks", 0) * 512
    print(
        f"SD_IMAGE_BUILT: {out_img} logical={total_bytes // MIB} MiB "
        f"sparse_disk={allocated_bytes // MIB} MiB "
        f"p1=CMUBOOT({args.boot_mib}MiB, {fat_info['total_clusters']} clusters) "
        f"p2=GL_SYS_A({args.sys_mib}MiB) p3=GL_SYS_B({args.sys_mib}MiB) p4=GL_DATA({args.data_mib}MiB)"
    )
    return 0


def cmd_verify(args: argparse.Namespace) -> int:
    img_path = Path(args.image)
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        img_fd = os.open(img_path, flags)
    except OSError as exc:
        raise ImageError(f"image must be a regular non-symlink file: {img_path} ({exc})") from exc

    try:
        st = os.fstat(img_fd)
        if not stat.S_ISREG(st.st_mode):
            raise ImageError(f"image must be a regular non-symlink file: {img_path}")
        img_size = st.st_size
        if img_size < ALIGN_SECTORS * SECTOR_SIZE or img_size % SECTOR_SIZE != 0:
            raise ImageError(f"invalid image size: {img_size} bytes")
        total_sectors = img_size // SECTOR_SIZE

        e2fsck_bin = find_tool("e2fsck")
        fat_fsck_bin = find_tool("fsck_msdos") or find_tool("fsck.fat") or find_tool("dosfsck")

        with os.fdopen(img_fd, "rb") as img_f:
            img_fd = -1
            mbr = img_f.read(SECTOR_SIZE)
            parts = parse_mbr(mbr)

            expected_specs = [
                (0x80, 0x0C, "CMUBOOT"),
                (0x00, 0x83, "GL_SYS_A"),
                (0x00, 0x83, "GL_SYS_B"),
                (0x00, 0x83, "GL_DATA"),
            ]
            prev_end = ALIGN_SECTORS
            for part, (exp_boot, exp_type, exp_label) in zip(parts, expected_specs):
                if part["boot_flag"] != exp_boot:
                    raise ImageError(
                        f"p{part['index']} ({exp_label}) boot_flag=0x{part['boot_flag']:02x}, expected 0x{exp_boot:02x}"
                    )
                if part["type"] != exp_type:
                    raise ImageError(
                        f"p{part['index']} ({exp_label}) type=0x{part['type']:02x}, expected 0x{exp_type:02x}"
                    )
                if part["start_lba"] < prev_end or part["start_lba"] % ALIGN_SECTORS != 0:
                    raise ImageError(
                        f"p{part['index']} ({exp_label}) start_lba={part['start_lba']} misaligned or overlapping (prev_end={prev_end})"
                    )
                end_lba = part["start_lba"] + part["num_sectors"]
                if part["num_sectors"] == 0 or end_lba > total_sectors:
                    raise ImageError(
                        f"p{part['index']} ({exp_label}) exceeds image bounds ({end_lba} > {total_sectors})"
                    )
                prev_end = end_lba

            print(
                "  [OK] MBR 4-partition table verified (1 MiB aligned, zero overlaps, p1=0x0C bootable, p2/p3/p4=0x83)"
            )

            with tempfile.TemporaryDirectory(prefix="gl-sd-verify-") as td:
                extract_p1 = Path(td) / "cmuboot"
                fat_res = _read_fat32_and_extract(
                    img_f, parts[0]["start_lba"], parts[0]["num_sectors"], extract_p1
                )
                print(
                    f"  [OK] p1 FAT32 CMUBOOT verified ({fat_res['total_clusters']} clusters, "
                    f"FAT1==FAT2, backup BPB/FSInfo match, {len(fat_res['extracted_files'])} files extracted)"
                )

                # External FAT32 fsck validation on extracted p1 slice (macOS fsck_msdos or Linux fsck.fat/dosfsck)
                if args.run_fsck:
                    if fat_fsck_bin:
                        p1_slice = Path(td) / "p1_cmuboot.fat32"
                        p1_bytes = parts[0]["num_sectors"] * SECTOR_SIZE
                        img_f.seek(parts[0]["start_lba"] * SECTOR_SIZE)
                        with open(p1_slice, "wb") as out_p1:
                            rem = p1_bytes
                            while rem > 0:
                                chunk = img_f.read(min(256 * 1024, rem))
                                if not chunk:
                                    break
                                out_p1.write(chunk)
                                rem -= len(chunk)
                        fsck_name = Path(fat_fsck_bin).name
                        proc = subprocess.run([fat_fsck_bin, "-n", str(p1_slice)], capture_output=True, text=True)
                        if proc.returncode != 0:
                            raise ImageError(
                                f"{fsck_name} -n failed on p1 CMUBOOT: {proc.stderr.strip() or proc.stdout.strip()}"
                            )
                        print(f"  [OK] p1 FAT32 passed external {fsck_name} -n")
                    else:
                        print(
                            "  [WARN] no external FAT32 fsck found (checked fsck_msdos, fsck.fat, dosfsck); "
                            "relying on built-in FAT32 verifier"
                        )

                manifest_p = extract_p1 / "cmu-boot.toml"
                if not manifest_p.is_file():
                    raise ImageError("p1 CMUBOOT missing cmu-boot.toml")
                manifest_doc = verify_no_internal_flash_refs(manifest_p)
                verify_kexec_mode_consistency(manifest_doc, manifest_p)
                print("  [OK] Zero internal-flash references & valid kexec_mode in extracted cmu-boot.toml")

                carrier_p = extract_p1 / "greenlight-boot"
                if carrier_p.exists() or carrier_p.is_symlink():
                    abi_desc = verify_armv7_static_carrier_elf(carrier_p)
                    print(f"  [OK] p1 /greenlight-boot verified: {abi_desc}")

                if args.greenlight_boot_bin:
                    gl_bin = str(Path(args.greenlight_boot_bin).resolve())
                    # 1. SHA-256 + schema v1 verify
                    p_ver = subprocess.run(
                        [gl_bin, "verify", "--boot-dir", str(extract_p1)],
                        capture_output=True,
                        text=True,
                    )
                    if p_ver.returncode != 0 or "VERIFY_OK" not in p_ver.stdout:
                        raise ImageError(
                            f"greenlight-boot verify failed (rc={p_ver.returncode}): "
                            f"{p_ver.stderr.strip() or p_ver.stdout.strip()}"
                        )
                    print("  [OK] greenlight-boot verify passed on extracted p1 CMUBOOT")

                    # 2. dry-run with idle Reverse GPIO ('1' active-low -> WOULD_CHAINLOAD, rc=0)
                    idle_gpio = Path(td) / "sim_reverse_idle"
                    idle_gpio.write_text("1\n", encoding="utf-8")
                    p_dry = subprocess.run(
                        [
                            gl_bin,
                            "dry-run",
                            "--boot-dir",
                            str(extract_p1),
                            "--reverse-gpio",
                            str(idle_gpio),
                            "--reverse-active-low",
                        ],
                        capture_output=True,
                        text=True,
                    )
                    if p_dry.returncode != 0 or "WOULD_CHAINLOAD" not in p_dry.stdout:
                        raise ImageError(
                            f"greenlight-boot dry-run (idle) failed (rc={p_dry.returncode}): "
                            f"{p_dry.stderr.strip() or p_dry.stdout.strip()}"
                        )
                    print("  [OK] greenlight-boot dry-run (idle Reverse) -> WOULD_CHAINLOAD")

                    # 3. FMVSS 111 check: when defer_on_reverse is enabled (default), verify Reverse asserted -> rc=13!
                    safety_tbl = manifest_doc.get("safety")
                    defer_on_rev = True
                    if isinstance(safety_tbl, dict) and "defer_on_reverse" in safety_tbl:
                        defer_on_rev = safety_tbl["defer_on_reverse"] is not False
                    if defer_on_rev:
                        rev_gpio = Path(td) / "sim_reverse_engaged"
                        rev_gpio.write_text("0\n", encoding="utf-8")
                        p_rev = subprocess.run(
                            [
                                gl_bin,
                                "dry-run",
                                "--boot-dir",
                                str(extract_p1),
                                "--reverse-gpio",
                                str(rev_gpio),
                                "--reverse-active-low",
                            ],
                            capture_output=True,
                            text=True,
                        )
                        if p_rev.returncode != 13 or "REVERSE_ENGAGED" not in p_rev.stderr:
                            raise ImageError(
                                f"FMVSS 111 check failed: expected rc=13 REVERSE_ENGAGED, "
                                f"got rc={p_rev.returncode}: {p_rev.stderr.strip()}"
                            )
                        print("  [OK] greenlight-boot dry-run (FMVSS 111 Reverse asserted) -> exit 13 REVERSE_ENGAGED")

            if args.run_fsck and not e2fsck_bin:
                print("  [WARN] e2fsck not found; relying on built-in ext4 superblock/feature verifier")

            for part, label in zip(parts[1:], ("GL_SYS_A", "GL_SYS_B", "GL_DATA")):
                ext_res = verify_ext4_partition(
                    img_f, part["start_lba"], part["num_sectors"], label, e2fsck_bin, args.run_fsck
                )
                print(
                    f"  [OK] p{part['index']} ext4 {ext_res['label']} verified "
                    f"(magic={ext_res['magic']}, bs={ext_res['block_size']}, blocks={ext_res['blocks']}, fsck={ext_res['fsck']})"
                )
    finally:
        if img_fd >= 0:
            os.close(img_fd)

    print(f"SD_IMAGE_VERIFY_OK: {img_path}")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Greenlight OS loop-free 4-partition SD-card image builder & verifier"
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_build = sub.add_parser("build", help="Build a sparse 4-partition SD card .img")
    p_build.add_argument("--boot-dir", required=True, help="Packed CMUBOOT staging directory")
    p_build.add_argument("--output", required=True, help="Output .img file path")
    p_build.add_argument("--boot-mib", type=int, default=DEFAULT_BOOT_MIB)
    p_build.add_argument("--sys-mib", type=int, default=DEFAULT_SYS_MIB)
    p_build.add_argument("--data-mib", type=int, default=DEFAULT_DATA_MIB)
    p_build.add_argument("--rootfs-a", default=None, help="Optional rootfs directory for p2 GL_SYS_A")
    p_build.add_argument("--data-dir", default=None, help="Optional initial data directory for p4 GL_DATA")

    p_ver = sub.add_parser("verify", help="Verify an SD card .img offline")
    p_ver.add_argument("--image", required=True, help="Path to SD card .img file")
    p_ver.add_argument("--greenlight-boot-bin", default=None, help="Host greenlight-boot binary for verify/dry-run")
    p_ver.add_argument(
        "--no-fsck",
        dest="run_fsck",
        action="store_false",
        default=True,
        help="Skip external fsck_msdos/fsck.fat/dosfsck/e2fsck",
    )

    args = parser.parse_args(argv)
    try:
        if args.cmd == "build":
            return cmd_build(args)
        if args.cmd == "verify":
            return cmd_verify(args)
        return 2
    except ImageError as exc:
        print(f"SD_IMAGE_ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
