#!/usr/bin/env python3
"""
Greenlight OS — Loop-Free Unprivileged 4-Partition SD-Card Image Builder & Offline Verifier.

Builds and verifies a spec-compliant sparse MBR SD card image per `docs/boot-spec.md`
with ZERO root privileges, ZERO loop devices (`losetup`), and ZERO external Python deps:

  p1  FAT32 (type 0x0C, bootable, label CMUBOOT)  — cmu-boot.toml, cmu-boot.state,
                                                    greenlight-boot (static ARMv7 musl),
                                                    boot/{oc_kexec*.ko, zImage*, *.dtb, initramfs*}
  p2  ext4  (type 0x83, label GL_SYS_A)           — Atomic A/B system slot A
  p3  ext4  (type 0x83, label GL_SYS_B)           — Atomic A/B system slot B
  p4  ext4  (type 0x83, label GL_DATA)            — Persistent user settings & secret vaults

Subcommands:
  build   Create a verified sparse 4-partition `.img` from a packed `CMUBOOT` directory.
  verify  Inspect an `.img` offline (MBR, FAT32 BPB/FAT mirror/LFN/fsck_msdos, ext4
          superblocks/labels/e2fsck, zero internal-flash references, ARMv7 ELF ABI check,
          and optional `greenlight-boot verify` + `dry-run` against extracted p1).
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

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
FAT32_EOC = 0x0FFF_FFFF
FAT32_EOC_MIN = 0x0FFF_FFF8
FAT32_RESERVED_SECTORS = 32
FAT32_NUM_FATS = 2
FAT32_VOLUME_LABEL = "CMUBOOT"
EXT4_SUPER_OFFSET = 1024
EXT4_MAGIC = 0xEF53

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

# Forbidden host output destinations (Zero-Brick host safety).
FORBIDDEN_HOST_PREFIXES = (
    "/dev/",
    "/proc/",
    "/sys/",
    "/System/",
    "/etc/",
    "/usr/",
    "/bin/",
    "/sbin/",
    "/jci/",
    "/tmp/mnt/data_persist",
)


class ImageError(RuntimeError):
    pass


# ── Host Safety & Tool Discovery ─────────────────────────────────────────────


def check_safe_output_image_path(path: Path) -> None:
    raw = str(path)
    if raw in ("/", "/dev") or any(raw == p.rstrip("/") or raw.startswith(p) for p in FORBIDDEN_HOST_PREFIXES):
        raise ImageError(f"refusing to write output image to forbidden system/device path: {path}")
    if path.exists() or path.is_symlink():
        st = os.lstat(path)
        if stat.S_ISLNK(st.st_mode):
            raise ImageError(f"refusing to overwrite symlink output path: {path}")
        if stat.S_ISBLK(st.st_mode) or stat.S_ISCHR(st.st_mode):
            raise ImageError(
                f"refusing to write directly to block/char device {path}; "
                "build a verified .img file first and flash explicitly with diskutil/dd"
            )
        if stat.S_ISDIR(st.st_mode):
            raise ImageError(f"output image path is a directory: {path}")


def find_tool(name: str, extra_dirs: Sequence[str] = ()) -> Optional[str]:
    found = shutil.which(name)
    if found:
        return found
    for d in (*extra_dirs, "/opt/homebrew/bin", "/opt/homebrew/sbin", "/opt/homebrew/opt/e2fsprogs/sbin", "/usr/sbin", "/sbin", "/usr/local/sbin"):
        cand = Path(d) / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


# ── Static ARMv7 Linux 3.0.35 ELF ABI Check ──────────────────────────────────


def verify_armv7_static_carrier_elf(path: Path) -> str:
    """Verify a bundled `greenlight-boot` carrier binary is ELF32 LE ARMv7 static with zero .note.ABI-tag."""
    st = os.lstat(path)
    if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
        raise ImageError(f"carrier binary must be a regular non-symlink file: {path}")
    if st.st_size > 16 * MIB:
        raise ImageError(f"carrier binary exceeds 16 MiB safety cap ({st.st_size} bytes): {path}")
    data = path.read_bytes()
    if len(data) < 52:
        raise ImageError(f"carrier binary too small ({len(data)} bytes): {path}")
    if data[:4] != b"\x7fELF":
        raise ImageError(f"carrier binary is not an ELF executable (got {data[:4]!r}): {path}")
    ei_class, ei_data, _ei_ver, ei_osabi = data[4], data[5], data[6], data[7]
    if ei_class != 1:
        raise ImageError(f"carrier binary must be ELF32 (got EI_CLASS={ei_class}): {path}")
    if ei_data != 1:
        raise ImageError(f"carrier binary must be little-endian (got EI_DATA={ei_data}): {path}")
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    if e_machine != 40:  # EM_ARM
        raise ImageError(
            f"carrier binary must be ARM (EM_ARM=40), got e_machine={e_machine}: {path}"
        )
    if e_type not in (2, 3):  # ET_EXEC or ET_DYN (static-pie)
        raise ImageError(f"carrier binary is not an executable ELF (e_type={e_type}): {path}")

    e_phoff, e_shoff, _e_flags, _e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum = (
        struct.unpack_from("<IIIHHHHH", data, 28)
    )
    if e_phnum == 0 or e_phentsize < 32:
        raise ImageError(f"carrier ELF missing program headers: {path}")

    for idx in range(e_phnum):
        off = e_phoff + idx * e_phentsize
        if off + 32 > len(data):
            raise ImageError(f"truncated ELF program header {idx}: {path}")
        p_type, p_offset, _p_vaddr, _p_paddr, p_filesz = struct.unpack_from("<IIIII", data, off)
        if p_type == 3:  # PT_INTERP
            raise ImageError(
                f"carrier binary has PT_INTERP (dynamically linked — fails on stock Linux 3.0.35!): {path}"
            )
        if p_type == 4 and p_filesz > 0 and p_offset + p_filesz <= len(data):  # PT_NOTE
            _check_no_gnu_abi_tag_note(data[p_offset : p_offset + p_filesz], path)

    # Also scan SHT_NOTE sections if present
    if e_shoff > 0 and e_shnum > 0 and e_shentsize >= 40:
        for idx in range(e_shnum):
            off = e_shoff + idx * e_shentsize
            if off + 40 > len(data):
                break
            _sh_name, sh_type, _sh_flags, _sh_addr, sh_offset, sh_size = struct.unpack_from(
                "<IIIIII", data, off
            )
            if sh_type == 7 and sh_size > 0 and sh_offset + sh_size <= len(data):  # SHT_NOTE
                _check_no_gnu_abi_tag_note(data[sh_offset : sh_offset + sh_size], path)

    return f"ELF32 LE ARM static (osabi={ei_osabi}, {len(data)} bytes, 0 PT_INTERP, 0 .note.ABI-tag)"


def _check_no_gnu_abi_tag_note(blob: bytes, path: Path) -> None:
    pos = 0
    while pos + 12 <= len(blob):
        namesz, descsz, ntype = struct.unpack_from("<III", blob, pos)
        pos += 12
        name_aligned = (namesz + 3) & ~3
        desc_aligned = (descsz + 3) & ~3
        if pos + name_aligned + desc_aligned > len(blob):
            break
        name = blob[pos : pos + namesz]
        if name == b"GNU\x00" and ntype == 1:  # NT_GNU_ABI_TAG (.note.ABI-tag)
            raise ImageError(
                f"carrier binary contains .note.ABI-tag (glibc kernel-version gate — fails on Linux 3.0.35!): {path}"
            )
        pos += name_aligned + desc_aligned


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
    """Return `(sec_per_clus, fat_sz32, count_of_clusters)` guaranteed to satisfy FAT32 >= 65525."""
    for spc in (8, 4, 2, 1):
        fat_sz = 1
        for _ in range(16):
            data_sec = total_sectors - FAT32_RESERVED_SECTORS - FAT32_NUM_FATS * fat_sz
            if data_sec <= 0:
                count = 0
                break
            count = data_sec // spc
            needed = ((count + 2) * 4 + SECTOR_SIZE - 1) // SECTOR_SIZE
            if needed == fat_sz:
                break
            fat_sz = needed
        else:
            continue
        data_sec = total_sectors - FAT32_RESERVED_SECTORS - FAT32_NUM_FATS * fat_sz
        count = data_sec // spc
        if count >= FAT32_MIN_CLUSTERS and total_sectors <= 524_288 and spc == 8:
            # Prefer 4 sec/clus for 256 MiB (~130k clusters) for comfortable FAT32 margin
            continue
        if count >= FAT32_MIN_CLUSTERS:
            return (spc, fat_sz, count)
    raise ImageError(
        f"partition size {total_sectors} sectors too small for spec-compliant FAT32 (>= {FAT32_MIN_CLUSTERS} clusters)"
    )


def _lfn_checksum(short_11: bytes) -> int:
    chk = 0
    for b in short_11:
        chk = (((chk & 1) << 7) + (chk >> 1) + b) & 0xFF
    return chk


def _validate_fat_component_name(name: str) -> None:
    if not name or name in (".", "..") or len(name) > 255:
        raise ImageError(f"invalid FAT32 entry name: {name!r}")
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
    """Encode VFAT Long File Name directory entries in reverse on-disk order."""
    chk = _lfn_checksum(short_11)
    utf16 = long_name.encode("utf-16-le")
    code_units = [struct.unpack_from("<H", utf16, i)[0] for i in range(0, len(utf16), 2)]
    num_entries = (len(code_units) + 12) // 13
    if num_entries == 0 or num_entries > 20:
        raise ImageError(f"filename {long_name!r} exceeds VFAT 255-char LFN limit")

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

    def _write_blob_chain(self, data: bytes) -> int:
        if not data:
            return 0
        n_clus = (len(data) + self.cluster_bytes - 1) // self.cluster_bytes
        clusters = self._alloc_clusters(n_clus)
        for idx, clus in enumerate(clusters):
            chunk = data[idx * self.cluster_bytes : (idx + 1) * self.cluster_bytes]
            self._write_cluster_bytes(clus, chunk)
        return clusters[0]

    def _write_file_stream(self, src_path: Path) -> Tuple[int, int]:
        st = os.lstat(src_path)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
            raise ImageError(f"refusing non-regular/symlink payload in CMUBOOT tree: {src_path}")
        size = st.st_size
        if size > 0xFFFF_FFFF:
            raise ImageError(f"file exceeds FAT32 4 GiB limit: {src_path}")
        if size == 0:
            return (0, 0)
        n_clus = (size + self.cluster_bytes - 1) // self.cluster_bytes
        clusters = self._alloc_clusters(n_clus)
        flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
        fd = os.open(src_path, flags)
        try:
            with os.fdopen(fd, "rb") as rf:
                remaining = size
                for clus in clusters:
                    to_read = min(self.cluster_bytes, remaining)
                    buf = rf.read(to_read)
                    if len(buf) != to_read:
                        raise ImageError(f"short read while packing {src_path}")
                    self._write_cluster_bytes(clus, buf)
                    remaining -= to_read
        except Exception:
            raise
        return (clusters[0], size)

    def _populate_dir(self, host_dir: Path, is_root: bool, parent_cluster: int, depth: int = 0) -> int:
        if depth > 16:
            raise ImageError(f"directory nesting too deep (>16) under {host_dir}")
        entries = sorted(os.listdir(host_dir))
        used_short: set[bytes] = set()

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


def _read_fat32_and_extract(img_file, start_lba: int, num_sectors: int, extract_dir: Path) -> Dict[str, object]:
    part_off = start_lba * SECTOR_SIZE
    img_file.seek(part_off)
    bpb = img_file.read(SECTOR_SIZE)
    fsinfo = img_file.read(SECTOR_SIZE)
    if len(bpb) != SECTOR_SIZE or bpb[510:512] != b"\x55\xAA":
        raise ImageError("p1 FAT32 boot sector invalid signature")
    img_file.seek(part_off + 6 * SECTOR_SIZE)
    bk_bpb = img_file.read(SECTOR_SIZE)
    if bk_bpb != bpb:
        raise ImageError("p1 FAT32 backup boot sector does not match primary boot sector")

    byts_per_sec = struct.unpack_from("<H", bpb, 11)[0]
    spc = bpb[13]
    rsvd_sec = struct.unpack_from("<H", bpb, 14)[0]
    num_fats = bpb[16]
    tot_sec32 = struct.unpack_from("<I", bpb, 32)[0]
    fat_sz32 = struct.unpack_from("<I", bpb, 36)[0]
    root_clus = struct.unpack_from("<I", bpb, 44)[0]
    vol_label = bpb[71:82].decode("ascii", errors="replace").strip()
    fs_type = bpb[82:90].decode("ascii", errors="replace").strip()

    if byts_per_sec != 512 or spc == 0 or num_fats != 2 or root_clus < 2:
        raise ImageError(f"invalid FAT32 BPB geometry (bps={byts_per_sec}, spc={spc}, fats={num_fats})")
    if tot_sec32 != num_sectors:
        raise ImageError(f"FAT32 BPB_TotSec32 ({tot_sec32}) != MBR partition sectors ({num_sectors})")
    if vol_label != FAT32_VOLUME_LABEL:
        raise ImageError(f"p1 FAT32 volume label mismatch: expected {FAT32_VOLUME_LABEL!r}, got {vol_label!r}")
    if fs_type != "FAT32":
        raise ImageError(f"p1 BS_FilSysType mismatch: expected 'FAT32', got {fs_type!r}")

    # Verify FSInfo signatures
    lead, struc, trail = (
        struct.unpack_from("<I", fsinfo, 0)[0],
        struct.unpack_from("<I", fsinfo, 484)[0],
        struct.unpack_from("<I", fsinfo, 508)[0],
    )
    if (lead, struc, trail) != (0x41615252, 0x61417272, 0xAA550000):
        raise ImageError("p1 FAT32 FSInfo signatures invalid")

    data_sec = tot_sec32 - rsvd_sec - num_fats * fat_sz32
    total_clusters = data_sec // spc
    if total_clusters < FAT32_MIN_CLUSTERS:
        raise ImageError(f"p1 cluster count {total_clusters} < FAT32 minimum {FAT32_MIN_CLUSTERS}")

    # Verify FAT1 == FAT2 exact mirror
    fat_byte_len = fat_sz32 * SECTOR_SIZE
    img_file.seek(part_off + rsvd_sec * SECTOR_SIZE)
    fat1_raw = img_file.read(fat_byte_len)
    fat2_raw = img_file.read(fat_byte_len)
    if fat1_raw != fat2_raw:
        raise ImageError("p1 FAT32 FAT1 and FAT2 copies differ!")

    fat_entries = [struct.unpack_from("<I", fat1_raw, i * 4)[0] & 0x0FFF_FFFF for i in range(total_clusters + 2)]
    cluster_bytes = spc * SECTOR_SIZE
    data_start_sec = rsvd_sec + num_fats * fat_sz32
    claimed_clusters: set[int] = set()

    def read_chain(start_clus: int) -> bytes:
        if start_clus == 0:
            return b""
        buf = bytearray()
        cur = start_clus
        seen: set[int] = set()
        while 2 <= cur < total_clusters + 2:
            if cur in seen:
                raise ImageError(f"FAT32 cluster cycle detected at cluster {cur}")
            if cur in claimed_clusters:
                raise ImageError(f"FAT32 cross-linked cluster {cur}")
            seen.add(cur)
            claimed_clusters.add(cur)
            sec = data_start_sec + (cur - 2) * spc
            img_file.seek(part_off + sec * SECTOR_SIZE)
            buf.extend(img_file.read(cluster_bytes))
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
        out_dir.mkdir(parents=True, exist_ok=True)
        raw = read_chain(dir_clus)
        lfn_parts: List[Tuple[int, int, List[int]]] = []
        for off in range(0, len(raw), 32):
            ent = raw[off : off + 32]
            first = ent[0]
            if first == 0x00:
                break
            if first == 0xE5:
                lfn_parts.clear()
                continue
            attr = ent[11]
            if attr == ATTR_LFN:
                seq = first & 0x1F
                chk = ent[13]
                units = []
                for pos in (1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30):
                    units.append(struct.unpack_from("<H", ent, pos)[0])
                lfn_parts.append((seq, chk, units))
                continue
            if attr & ATTR_VOLUME_ID:
                if is_root and root_vol_entry_label is None:
                    root_vol_entry_label = ent[0:11].decode("ascii", errors="replace").strip()
                lfn_parts.clear()
                continue

            short_11 = ent[0:11]
            if lfn_parts:
                expected_chk = _lfn_checksum(short_11)
                lfn_parts.sort(key=lambda t: t[0])
                units_all: List[int] = []
                for idx_lfn, (seq, chk, units) in enumerate(lfn_parts, start=1):
                    if seq != idx_lfn or chk != expected_chk:
                        raise ImageError(f"corrupt VFAT LFN sequence/checksum for short entry {short_11!r}")
                    units_all.extend(units)
                lfn_parts.clear()
                trimmed = []
                for u in units_all:
                    if u == 0x0000 or u == 0xFFFF:
                        break
                    trimmed.append(u)
                name = struct.pack(f"<{len(trimmed)}H", *trimmed).decode("utf-16-le")
            else:
                base = short_11[0:8].decode("ascii", errors="replace").rstrip(" ")
                ext = short_11[8:11].decode("ascii", errors="replace").rstrip(" ")
                name = f"{base}.{ext}" if ext else base

            if name in (".", ".."):
                continue
            if "/" in name or "\\" in name or ".." == name:
                raise ImageError(f"unsafe FAT32 filename rejected during extraction: {name!r}")

            clus_hi = struct.unpack_from("<H", ent, 20)[0]
            clus_lo = struct.unpack_from("<H", ent, 26)[0]
            first_clus = (clus_hi << 16) | clus_lo
            fsize = struct.unpack_from("<I", ent, 28)[0]

            rel = f"{rel_prefix}/{name}" if rel_prefix else name
            if attr & ATTR_DIRECTORY:
                walk_dir(first_clus, out_dir / name, rel, is_root=False, depth=depth + 1)
            else:
                blob = read_chain(first_clus)
                if len(blob) < fsize:
                    raise ImageError(f"truncated FAT32 cluster chain for {rel}: {len(blob)} < {fsize}")
                (out_dir / name).write_bytes(blob[:fsize])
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
        cmd = [mke2fs_bin, "-t", "ext4", "-q", "-F", "-L", label, "-m", "0"]
        if populate_dir is not None:
            cmd.extend(["-d", str(populate_dir)])
        cmd.append(str(part_img))
        proc = subprocess.run(cmd, capture_output=True, text=True)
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
                if buf != zero_chunk and any(buf):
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
    if len(sb) < 256:
        raise ImageError(f"ext4 partition {expected_label} truncated")
    magic = struct.unpack_from("<H", sb, 0x38)[0]
    if magic != EXT4_MAGIC:
        raise ImageError(
            f"partition {expected_label} invalid ext4 superblock magic 0x{magic:04x} (expected 0x{EXT4_MAGIC:04x})"
        )
    vol_name = sb[0x78 : 0x78 + 16].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
    if vol_name != expected_label:
        raise ImageError(f"ext4 label mismatch: expected {expected_label!r}, got {vol_name!r}")

    fsck_status = "skipped"
    if run_fsck and e2fsck_bin:
        with tempfile.TemporaryDirectory(prefix="gl-e2fsck-") as td:
            part_tmp = Path(td) / f"{expected_label}.ext4"
            with open(part_tmp, "wb") as pf:
                pf.truncate(part_bytes)
                img_file.seek(part_off)
                remaining = part_bytes
                chunk_sz = 256 * 1024
                offset = 0
                while remaining > 0:
                    buf = img_file.read(min(chunk_sz, remaining))
                    if not buf:
                        break
                    if any(buf):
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

    return {"label": vol_name, "magic": f"0x{magic:04x}", "fsck": fsck_status}


def verify_no_internal_flash_refs(manifest_path: Path) -> None:
    text = manifest_path.read_text(encoding="utf-8")
    in_sha256_section = False
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        stripped = raw_line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            in_sha256_section = stripped[1:-1].strip() == "sha256"
            continue
        if in_sha256_section or stripped.startswith("#"):
            continue
        for pat in FORBIDDEN_FLASH_PATTERNS:
            m = re.search(pat, raw_line, flags=re.IGNORECASE)
            if m:
                raise ImageError(
                    f"ZERO-BRICK VIOLATION: forbidden internal-flash reference {m.group(0)!r} "
                    f"found in {manifest_path.name}:{line_no}"
                )


# ── Build & Verify Orchestration ─────────────────────────────────────────────


def cmd_build(args: argparse.Namespace) -> int:
    boot_dir = Path(args.boot_dir).resolve()
    out_img = Path(args.output)
    check_safe_output_image_path(out_img)

    if not boot_dir.is_dir() or boot_dir.is_symlink():
        raise ImageError(f"boot_dir must be a non-symlink directory: {boot_dir}")
    if not (boot_dir / "cmu-boot.toml").is_file():
        raise ImageError(f"boot_dir is missing cmu-boot.toml: {boot_dir}")

    if args.boot_mib < MIN_BOOT_MIB:
        raise ImageError(f"--boot-mib must be >= {MIN_BOOT_MIB} for strict FAT32 (>= 65,525 clusters)")
    if args.sys_mib < MIN_EXT4_MIB or args.data_mib < MIN_EXT4_MIB:
        raise ImageError(f"--sys-mib and --data-mib must be >= {MIN_EXT4_MIB}")

    carrier_bin = boot_dir / "greenlight-boot"
    if carrier_bin.exists() or carrier_bin.is_symlink():
        abi_desc = verify_armv7_static_carrier_elf(carrier_bin)
        print(f"  [OK] carrier binary verified: {abi_desc}")

    verify_no_internal_flash_refs(boot_dir / "cmu-boot.toml")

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
    tmp_path = out_img.parent / f".{out_img.name}.{os.getpid()}.tmp"
    # Unlink stale tmp if any, then create atomically with O_CREAT|O_EXCL|O_NOFOLLOW
    try:
        os.unlink(tmp_path)
    except FileNotFoundError:
        pass

    fd = os.open(
        tmp_path,
        os.O_CREAT | os.O_EXCL | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0),
        0o644,
    )
    try:
        with os.fdopen(fd, "r+b") as img_f:
            img_f.truncate(total_bytes)
            img_f.seek(0)
            img_f.write(mbr_bytes)

            fat_writer = Fat32PartitionWriter(img_f, p1_start, boot_sectors, FAT32_VOLUME_LABEL)
            fat_info = fat_writer.write_from_directory(boot_dir)

            rootfs_a = Path(args.rootfs_a).resolve() if args.rootfs_a else None
            data_src = Path(args.data_dir).resolve() if args.data_dir else None
            format_ext4_into_image(img_f, p2_start, sys_sectors, "GL_SYS_A", mke2fs_bin, rootfs_a)
            format_ext4_into_image(img_f, p3_start, sys_sectors, "GL_SYS_B", mke2fs_bin, None)
            format_ext4_into_image(img_f, p4_start, data_sectors, "GL_DATA", mke2fs_bin, data_src)

            img_f.flush()
            os.fsync(img_f.fileno())

        os.replace(tmp_path, out_img)
        dir_fd = os.open(out_img.parent, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
    except Exception:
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
    if not img_path.is_file() or img_path.is_symlink():
        raise ImageError(f"image must be a regular non-symlink file: {img_path}")
    img_size = img_path.stat().st_size
    if img_size < ALIGN_SECTORS * SECTOR_SIZE or img_size % SECTOR_SIZE != 0:
        raise ImageError(f"invalid image size: {img_size} bytes")
    total_sectors = img_size // SECTOR_SIZE

    e2fsck_bin = find_tool("e2fsck")
    fsck_msdos_bin = find_tool("fsck_msdos")

    with open(img_path, "rb") as img_f:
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

        print("  [OK] MBR 4-partition table verified (1 MiB aligned, zero overlaps, p1=0x0C bootable, p2/p3/p4=0x83)")

        with tempfile.TemporaryDirectory(prefix="gl-sd-verify-") as td:
            extract_p1 = Path(td) / "cmuboot"
            fat_res = _read_fat32_and_extract(
                img_f, parts[0]["start_lba"], parts[0]["num_sectors"], extract_p1
            )
            print(
                f"  [OK] p1 FAT32 CMUBOOT verified ({fat_res['total_clusters']} clusters, "
                f"FAT1==FAT2, backup BPB match, {len(fat_res['extracted_files'])} files extracted)"
            )

            # Optional external fsck_msdos -n validation on extracted p1 slice (macOS!)
            if args.run_fsck and fsck_msdos_bin:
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
                proc = subprocess.run([fsck_msdos_bin, "-n", str(p1_slice)], capture_output=True, text=True)
                if proc.returncode != 0:
                    raise ImageError(
                        f"fsck_msdos -n failed on p1 CMUBOOT: {proc.stderr.strip() or proc.stdout.strip()}"
                    )
                print("  [OK] p1 FAT32 passed external fsck_msdos -n")

            manifest_p = extract_p1 / "cmu-boot.toml"
            if not manifest_p.is_file():
                raise ImageError("p1 CMUBOOT missing cmu-boot.toml")
            verify_no_internal_flash_refs(manifest_p)
            print("  [OK] Zero internal-flash references in extracted cmu-boot.toml")

            carrier_p = extract_p1 / "greenlight-boot"
            if carrier_p.exists():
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
                        f"greenlight-boot verify failed (rc={p_ver.returncode}): {p_ver.stderr.strip() or p_ver.stdout.strip()}"
                    )
                print("  [OK] greenlight-boot verify passed on extracted p1 CMUBOOT")

                # 2. dry-run with idle Reverse GPIO ('1' active-low -> WOULD_CHAINLOAD, rc=0)
                idle_gpio = Path(td) / "sim_reverse_idle"
                idle_gpio.write_text("1\n", encoding="utf-8")
                p_dry = subprocess.run(
                    [gl_bin, "dry-run", "--boot-dir", str(extract_p1), "--reverse-gpio", str(idle_gpio)],
                    capture_output=True,
                    text=True,
                )
                if p_dry.returncode != 0 or "WOULD_CHAINLOAD" not in p_dry.stdout:
                    raise ImageError(
                        f"greenlight-boot dry-run (idle) failed (rc={p_dry.returncode}): {p_dry.stderr.strip() or p_dry.stdout.strip()}"
                    )
                print("  [OK] greenlight-boot dry-run (idle Reverse) -> WOULD_CHAINLOAD")

                # 3. FMVSS 111 check: when defer_on_reverse is enabled (default), verify Reverse asserted -> rc=13!
                manifest_text = manifest_p.read_text(encoding="utf-8")
                if not re.search(r"^\s*defer_on_reverse\s*=\s*false\b", manifest_text, flags=re.MULTILINE):
                    rev_gpio = Path(td) / "sim_reverse_engaged"
                    rev_gpio.write_text("0\n", encoding="utf-8")
                    p_rev = subprocess.run(
                        [gl_bin, "dry-run", "--boot-dir", str(extract_p1), "--reverse-gpio", str(rev_gpio)],
                        capture_output=True,
                        text=True,
                    )
                    if p_rev.returncode != 13 or "REVERSE_ENGAGED" not in p_rev.stderr:
                        raise ImageError(
                            f"FMVSS 111 check failed: expected rc=13 REVERSE_ENGAGED, got rc={p_rev.returncode}: {p_rev.stderr.strip()}"
                        )
                    print("  [OK] greenlight-boot dry-run (FMVSS 111 Reverse asserted) -> exit 13 REVERSE_ENGAGED")

        for part, label in zip(parts[1:], ("GL_SYS_A", "GL_SYS_B", "GL_DATA")):
            ext_res = verify_ext4_partition(
                img_f, part["start_lba"], part["num_sectors"], label, e2fsck_bin, args.run_fsck
            )
            print(
                f"  [OK] p{part['index']} ext4 {ext_res['label']} verified "
                f"(magic={ext_res['magic']}, fsck={ext_res['fsck']})"
            )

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
    p_ver.add_argument("--no-fsck", dest="run_fsck", action="store_false", default=True, help="Skip external fsck_msdos/e2fsck")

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
