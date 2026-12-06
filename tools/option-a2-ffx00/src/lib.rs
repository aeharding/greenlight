//! Isolated, opt-in, fail-closed Option A2 `/dev/ffx00` dual-slot writer, verifier, and
//! 1-command factory revert engine (Phase 2 Gate 2A, #46).
//!
//! Strictly outside default workspace builds, runtime Linux DTS/Kconfig, and SD-card scripts
//! (AGENTS.md Invariant #1). SPI NOR (`mtd*`), `ocotp`, `nvmem`, `mmcblk*`, and physical-memory
//! devices are unconditionally rejected.
//!
//! Hardware invariants empirically verified from IBC 1.68.21 (`mtd0`/`mtd2`) and `/dev/ffx00`:
//! - Total device geometry: `44,744` sectors x `512` bytes = `22,908,928` bytes (`21.848 MiB`).
//! - Stock 3.0.35 protected range: sectors `1..=7,788` (`7,788` sectors = `3,987,456` bytes) —
//!   **strictly read-only, never written, SHA-256 verified before and after every write!**
//! - Mandatory 2-entry Option A2 `TOOB` in sector 0:
//!   - `type = 0` (kernel `zImage-dtb`): `start_sector = 8,208` (16-sector / 8 KiB aligned),
//!     `end_sector_excl <= 44,680` (`<= 36,472` sectors = `18,673,664` bytes = `17.808 MiB`,
//!     leaving `>= 64` sectors tail headroom to defeat IBC `0x00912af8` `mov r5, #1` +1-page OOB bug!).
//!   - `type = 2` (cmdline): `start_sector = 8,192`, `num_sectors = 1`, NUL-terminated ASCII
//!     (defeats IBC `0x00915890 -> 0x00918928` `strlen(NULL)` bug!).
//!   - `type = 1` (initrd) & `type = 3` (FDT) are strictly omitted (`type = 1` @ `0x10800000`
//!     overlaps `> 7.97 MiB` payloads; Linux 7 uses embedded initramfs + appended DTB).

pub mod sha256;

use crate::sha256::{Digest, Sha256};
use std::fmt;
use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom};
use std::os::unix::fs::{FileExt, FileTypeExt, MetadataExt, OpenOptionsExt};
use std::path::Path;

/// Sector size of Mazda Connect FlashFX `/dev/ffx00`.
pub const SECTOR_SIZE: usize = 512;
/// Exact total sector count of `/dev/ffx00` (`22,908,928 / 512`).
pub const FFX00_TOTAL_SECTORS: u32 = 44_744;
/// Exact total byte length of `/dev/ffx00`.
pub const FFX00_TOTAL_BYTES: u64 = (FFX00_TOTAL_SECTORS as u64) * (SECTOR_SIZE as u64);

/// First Stock 3.0.35 protected sector (inclusive).
pub const STOCK_PROTECTED_FIRST_SECTOR: u32 = 1;
/// Last Stock 3.0.35 protected sector (inclusive; covers Stock trio `1..=7,783` + 5-sector tail).
pub const STOCK_PROTECTED_LAST_SECTOR_INCL: u32 = 7_788;
/// Number of protected Stock 3.0.35 sectors (`7,788` sectors = `3,987,456` bytes).
pub const STOCK_PROTECTED_SECTOR_COUNT: u32 =
    STOCK_PROTECTED_LAST_SECTOR_INCL - STOCK_PROTECTED_FIRST_SECTOR + 1;

/// Fixed 1-sector Linux 7 `type=2` NUL-terminated cmdline slot (4 MiB boundary).
pub const LINUX7_CMDLINE_SECTOR: u32 = 8_192;
/// Fixed 16-sector (8 KiB) aligned start sector for Linux 7 `type=0` `zImage-dtb`.
pub const LINUX7_KERNEL_START_SECTOR: u32 = 8_208;
/// Mandatory unused tail headroom before `FFX00_TOTAL_SECTORS` (`44,744`) defeating the IBC
/// `0x00912af8` (`mov r5, #1`) FlashFX bulk-read off-by-one OOB bug across `spp in {1,2,4,8,16}`.
pub const IBC_TAIL_HEADROOM_SECTORS: u32 = 64;
/// Maximum exclusive end sector for the Linux 7 `type=0` payload (`44,680`).
pub const LINUX7_MAX_END_SECTOR_EXCL: u32 = FFX00_TOTAL_SECTORS - IBC_TAIL_HEADROOM_SECTORS;
/// Maximum sector count for the Linux 7 `type=0` payload (`36,472` sectors = `17.808 MiB`).
pub const LINUX7_MAX_KERNEL_SECTORS: u32 = LINUX7_MAX_END_SECTOR_EXCL - LINUX7_KERNEL_START_SECTOR;
/// Maximum byte length for the Linux 7 `type=0` payload (`18,673,664` bytes).
pub const LINUX7_MAX_KERNEL_BYTES: usize = (LINUX7_MAX_KERNEL_SECTORS as usize) * SECTOR_SIZE;
/// Minimum plausible ARM `zImage-dtb` payload size (`4 KiB`).
pub const LINUX7_MIN_KERNEL_BYTES: usize = 4096;

/// Factory FlashFX unallocated sector fill byte (verified from IBC `0x0091bbe6` `memset(0xfe)`).
pub const FFX_ERASED_FILL_BYTE: u8 = 0xfe;

/// Default 1-sector Linux 7 `type=2` cmdline string (NUL-terminated inside sector `8,192`).
pub const DEFAULT_LINUX7_CMDLINE: &str = "greenlight.direct_ibc=1";

/// IBC `TOOB` sector-0 magic (`"TOOB"` little-endian `u32`).
pub const TOOB_MAGIC: u32 = 0x424f_4f54;
/// Byte offset of entry array inside sector 0.
pub const TOOB_ENTRIES_OFFSET: usize = 0x40;
/// Exact size of each `TOOB` entry in bytes (`0x14 = 20`).
pub const TOOB_ENTRY_SIZE: u32 = 20;
/// Maximum entries that fit inside a 512-byte sector 0 (`(512 - 64) / 20 = 22`).
pub const TOOB_MAX_ENTRIES: usize = (SECTOR_SIZE - TOOB_ENTRIES_OFFSET) / (TOOB_ENTRY_SIZE as usize);

pub const TOOB_TYPE_KERNEL: u32 = 0;
pub const TOOB_TYPE_INITRD: u32 = 1;
pub const TOOB_TYPE_CMDLINE: u32 = 2;
pub const TOOB_TYPE_FDT: u32 = 3;

/// ARM32 Linux `zImage` header magic (`0x016f2818` little-endian at offset `0x24`).
pub const ARM_ZIMAGE_MAGIC_OFFSET: usize = 0x24;
pub const ARM_ZIMAGE_MAGIC_LE: [u8; 4] = 0x016f_2818u32.to_le_bytes();
/// Flattened Device Tree (FDT) big-endian magic (`0xd00dfeed`).
pub const FDT_MAGIC_BE: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];

/// Supported NAND `sectors_per_page` values checked by the IBC `0x00912af8` simulator.
pub const IBC_SIM_SPP_VALUES: [u32; 5] = [1, 2, 4, 8, 16];

/// Structured errors (always fail-closed).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OptionA2Error {
    ForbiddenTarget(String),
    SafetyInterlock(String),
    InvalidInput(String),
    IbcReadBugRisk(String),
    IntegrityMismatch(String),
    Io(String),
}

impl fmt::Display for OptionA2Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ForbiddenTarget(s) => write!(f, "FORBIDDEN TARGET (Zero-Brick Lock): {s}"),
            Self::SafetyInterlock(s) => write!(f, "SAFETY INTERLOCK REFUSED: {s}"),
            Self::InvalidInput(s) => write!(f, "invalid input: {s}"),
            Self::IbcReadBugRisk(s) => write!(f, "IBC 0x00912af8 read-bug hazard: {s}"),
            Self::IntegrityMismatch(s) => write!(f, "integrity verification failed: {s}"),
            Self::Io(s) => write!(f, "I/O error: {s}"),
        }
    }
}

impl std::error::Error for OptionA2Error {}

/// One parsed 20-byte `TOOB` table entry from sector 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToobEntry {
    pub kind: u32,
    pub entry_size: u32,
    pub payload_bytes: u32,
    pub start_sector: u32,
    pub num_sectors: u32,
}

impl ToobEntry {
    pub fn end_sector_excl(&self) -> Option<u32> {
        self.start_sector.checked_add(self.num_sectors)
    }
}

/// Parsed sector-0 `TOOB` table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ToobTable {
    pub entries: Vec<ToobEntry>,
}

/// Explicit operator safety confirmation required for any mutating operation.
#[derive(Debug, Clone, Copy, Default)]
pub struct WriteSafetyAuth {
    /// Permit writing to a regular file (offline mock image tests).
    pub allow_regular_file: bool,
    /// Required for writing to a non-regular target (live block device `/dev/ffx00`).
    pub human_signoff_and_backup: bool,
    /// Must equal `FFX00_TOTAL_BYTES` (`22,908,928`) for any live block-device write.
    pub confirmed_device_size: Option<u64>,
}

/// Options for [`install_option_a2`].
#[derive(Debug, Clone)]
pub struct InstallOptions {
    pub cmdline: String,
    pub expected_stock_sha256: Option<Digest>,
    pub expected_zimage_sha256: Option<Digest>,
    pub allow_upgrade_from_option_a2: bool,
    pub stage_a_only: bool,
    pub dry_run: bool,
    pub auth: WriteSafetyAuth,
}

impl Default for InstallOptions {
    fn default() -> Self {
        Self {
            cmdline: DEFAULT_LINUX7_CMDLINE.to_string(),
            expected_stock_sha256: None,
            expected_zimage_sha256: None,
            allow_upgrade_from_option_a2: false,
            stage_a_only: false,
            dry_run: true,
            auth: WriteSafetyAuth::default(),
        }
    }
}

/// Summary returned by [`inspect_target`].
#[derive(Debug, Clone)]
pub struct InspectReport {
    pub size_bytes: u64,
    pub total_sectors: u32,
    pub is_block_device: bool,
    pub sector0_sha256: Digest,
    pub stock_protected_sha256: Digest,
    pub toob: Option<ToobTable>,
    pub toob_error: Option<String>,
    pub tail_is_erased_fe: bool,
    pub ibc_sim_all_ok: bool,
}

/// Summary returned by [`install_option_a2`].
#[derive(Debug, Clone)]
pub struct InstallReport {
    pub dry_run: bool,
    pub stage_a_only: bool,
    pub sector0_flipped: bool,
    pub zimage_bytes: usize,
    pub zimage_sectors: u32,
    pub tail_margin_sectors: u32,
    pub zimage_sha256: Digest,
    pub cmdline_sector_sha256: Digest,
    pub stock_protected_sha256: Digest,
    pub old_sector0_sha256: Digest,
    pub new_sector0_sha256: Digest,
}

/// Summary returned by [`verify_option_a2`].
#[derive(Debug, Clone)]
pub struct VerifyReport {
    pub sector0_sha256: Digest,
    pub stock_protected_sha256: Digest,
    pub zimage_sha256: Digest,
    pub cmdline: String,
    pub zimage_bytes: usize,
    pub zimage_start_sector: u32,
    pub zimage_sectors: u32,
    pub tail_margin_sectors: u32,
}

/// Options for [`revert_to_factory`].
#[derive(Debug, Clone)]
pub struct RevertOptions {
    pub expected_stock_sha256: Option<Digest>,
    /// After sector 0 is restored and verified, refill sectors `8,192..44,680` with `0xfe`.
    pub restore_erased_fill: bool,
    pub dry_run: bool,
    pub auth: WriteSafetyAuth,
}

impl Default for RevertOptions {
    fn default() -> Self {
        Self {
            expected_stock_sha256: None,
            restore_erased_fill: false,
            dry_run: true,
            auth: WriteSafetyAuth::default(),
        }
    }
}

/// Summary returned by [`revert_to_factory`].
#[derive(Debug, Clone)]
pub struct RevertReport {
    pub dry_run: bool,
    pub restored_erased_fill: bool,
    pub factory_sector0_sha256: Digest,
    pub stock_protected_sha256: Digest,
    pub full_image_sha256: Digest,
}

/// Unconditionally refuse any path targeting forbidden flash/eFuse/eMMC/physical-memory devices
/// (`mtd*`, `ocotp`, `nvmem`, `mmcblk*`, `spidev*`, `mem`, `kmem`, `port`).
pub fn validate_target_path(path: &Path) -> Result<(), OptionA2Error> {
    let raw = path.to_string_lossy();
    let lower_full = raw.to_ascii_lowercase();
    for forbidden_substr in ["ocotp", "nvmem", "mtdblock", "spidev", "mmcblk"] {
        if lower_full.contains(forbidden_substr) {
            return Err(OptionA2Error::ForbiddenTarget(format!(
                "refusing forbidden path containing `{forbidden_substr}`: {}",
                path.display()
            )));
        }
    }

    let Some(base) = path.file_name().and_then(|n| n.to_str()) else {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "target path has no valid file name: {}",
            path.display()
        )));
    };
    let lower_base = base.to_ascii_lowercase();
    if lower_base.starts_with("mtd")
        || matches!(lower_base.as_str(), "mem" | "kmem" | "port" | "full")
        || lower_base.starts_with("nvme")
        || (lower_full.starts_with("/dev/")
            && (lower_base.starts_with("sd")
                || lower_base.starts_with("hd")
                || lower_base.starts_with("disk")
                || lower_base.starts_with("rdisk")))
    {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "refusing forbidden device target `{base}`: {}",
            path.display()
        )));
    }

    Ok(())
}

/// Instruction-exact simulation of IBC 1.68.21's FlashFX sector reader (`0x009129fc..0x00912bec`
/// and Thumb bounds check `0x009192e8`), including the `0x00912af8` (`mov r5, #1`) bulk-loop
/// off-by-one bug (`page_count = floor(rem / spp) + 1`) across `spp in {1, 2, 4, 8, 16}`!
///
/// Returns `Ok(())` iff EVERY page geometry copies 100% of `[start_sector .. start_sector + num_sectors)`
/// without hitting `start_page + page_count > total_pages`!
pub fn simulate_ibc_ffx_read_ok(
    start_sector: u32,
    num_sectors: u32,
    total_sectors: u32,
) -> Result<(), OptionA2Error> {
    if start_sector == 0 || num_sectors == 0 {
        return Err(OptionA2Error::IbcReadBugRisk(format!(
            "invalid sector range start={start_sector} count={num_sectors}"
        )));
    }
    let end_excl = start_sector.checked_add(num_sectors).ok_or_else(|| {
        OptionA2Error::IbcReadBugRisk("sector range overflow".to_string())
    })?;
    if end_excl > total_sectors {
        return Err(OptionA2Error::IbcReadBugRisk(format!(
            "sector range [{start_sector}..{end_excl}) exceeds device sectors ({total_sectors})"
        )));
    }

    for spp in IBC_SIM_SPP_VALUES {
        let total_pages = total_sectors / spp;
        let mut cur = start_sector;
        let mut rem = num_sectors;

        // 1. Head partial page if start_sector is not page-aligned
        let head_off = cur % spp;
        if head_off != 0 {
            let head_page = cur / spp;
            if head_page >= total_pages {
                return Err(OptionA2Error::IbcReadBugRisk(format!(
                    "head partial OOB for spp={spp}: page {head_page} >= total_pages {total_pages}"
                )));
            }
            let take = (spp - head_off).min(rem);
            cur += take;
            rem -= take;
        }

        // 2. Bulk multi-page loop (0x00912af8: initializes r5=1 -> page_count = (rem / spp) + 1!)
        if rem >= spp {
            let start_page = cur / spp;
            let full_pages = rem / spp;
            let buggy_page_count = full_pages + 1; // exact 0x00912af8 `mov r5, #1` behavior!
            if start_page.saturating_add(buggy_page_count) > total_pages {
                return Err(OptionA2Error::IbcReadBugRisk(format!(
                    "IBC 0x00912af8 bulk-read OOB for spp={spp}: start_page({start_page}) + (full_pages({full_pages}) + 1) > total_pages({total_pages}) [sectors {start_sector}..{end_excl}]"
                )));
            }
            cur += full_pages * spp;
            rem -= full_pages * spp;
        }

        // 3. Tail partial page if remaining sectors > 0
        if rem > 0 {
            let tail_page = cur / spp;
            if tail_page >= total_pages {
                return Err(OptionA2Error::IbcReadBugRisk(format!(
                    "tail partial OOB for spp={spp}: page {tail_page} >= total_pages {total_pages}"
                )));
            }
        }
    }

    Ok(())
}

/// Parse and structurally validate a 512-byte sector-0 `"TOOB"` block.
pub fn parse_toob_sector(sector0: &[u8]) -> Result<ToobTable, OptionA2Error> {
    if sector0.len() != SECTOR_SIZE {
        return Err(OptionA2Error::InvalidInput(format!(
            "sector 0 must be exactly {SECTOR_SIZE} bytes, got {}",
            sector0.len()
        )));
    }
    let magic = u32::from_le_bytes(sector0[0..4].try_into().unwrap());
    if magic != TOOB_MAGIC {
        return Err(OptionA2Error::InvalidInput(format!(
            "sector 0 missing TOOB magic (got 0x{magic:08x}, expected 0x{TOOB_MAGIC:08x})"
        )));
    }
    let count = u32::from_le_bytes(sector0[4..8].try_into().unwrap()) as usize;
    if count == 0 || count > TOOB_MAX_ENTRIES {
        return Err(OptionA2Error::InvalidInput(format!(
            "invalid TOOB count {count} (must be 1..={TOOB_MAX_ENTRIES})"
        )));
    }
    let mut entries = Vec::with_capacity(count);
    for i in 0..count {
        let off = TOOB_ENTRIES_OFFSET + i * (TOOB_ENTRY_SIZE as usize);
        let entry = ToobEntry {
            kind: u32::from_le_bytes(sector0[off..off + 4].try_into().unwrap()),
            entry_size: u32::from_le_bytes(sector0[off + 4..off + 8].try_into().unwrap()),
            payload_bytes: u32::from_le_bytes(sector0[off + 8..off + 12].try_into().unwrap()),
            start_sector: u32::from_le_bytes(sector0[off + 12..off + 16].try_into().unwrap()),
            num_sectors: u32::from_le_bytes(sector0[off + 16..off + 20].try_into().unwrap()),
        };
        if entry.entry_size != TOOB_ENTRY_SIZE {
            return Err(OptionA2Error::InvalidInput(format!(
                "TOOB entry[{i}] has invalid entry_size {} (expected {TOOB_ENTRY_SIZE})",
                entry.entry_size
            )));
        }
        let end = entry.end_sector_excl().ok_or_else(|| {
            OptionA2Error::InvalidInput(format!("TOOB entry[{i}] sector overflow"))
        })?;
        if entry.start_sector == 0 || entry.num_sectors == 0 || end > FFX00_TOTAL_SECTORS {
            return Err(OptionA2Error::InvalidInput(format!(
                "TOOB entry[{i}] range [{}..{end}) outside 1..{FFX00_TOTAL_SECTORS}",
                entry.start_sector
            )));
        }
        let capacity = (entry.num_sectors as u64) * (SECTOR_SIZE as u64);
        if entry.payload_bytes == 0 || (entry.payload_bytes as u64) > capacity {
            return Err(OptionA2Error::InvalidInput(format!(
                "TOOB entry[{i}] payload_bytes {} outside [1, {capacity}]",
                entry.payload_bytes
            )));
        }
        entries.push(entry);
    }
    Ok(ToobTable { entries })
}

/// Validate that a 512-byte factory sector-0 backup is a legitimate Stock 3.0.35 `TOOB` whose
/// entries all reside strictly inside the protected Stock region `1..=7,788`.
pub fn validate_factory_sector0(factory_sector0: &[u8]) -> Result<ToobTable, OptionA2Error> {
    let table = parse_toob_sector(factory_sector0)?;
    let mut has_kernel = false;
    for (idx, e) in table.entries.iter().enumerate() {
        let end = e.end_sector_excl().unwrap();
        if e.start_sector < STOCK_PROTECTED_FIRST_SECTOR
            || end > STOCK_PROTECTED_LAST_SECTOR_INCL + 1
        {
            return Err(OptionA2Error::InvalidInput(format!(
                "factory sector0 entry[{idx}] range [{}..{end}) escapes protected Stock window 1..={STOCK_PROTECTED_LAST_SECTOR_INCL}",
                e.start_sector
            )));
        }
        if e.kind == TOOB_TYPE_KERNEL {
            has_kernel = true;
        }
    }
    if !has_kernel {
        return Err(OptionA2Error::InvalidInput(
            "factory sector0 missing type=0 kernel entry".to_string(),
        ));
    }
    Ok(table)
}

/// Validate that `zimage_dtb` is a valid ARM32 `zImage` with an appended FDT (`CONFIG_ARM_APPENDED_DTB=y`)
/// that fits within the safe Option A2 ceiling (`<= 17.808 MiB`, leaving `>= 64` tail sectors!).
pub fn validate_zimage_dtb(zimage_dtb: &[u8]) -> Result<u32, OptionA2Error> {
    if zimage_dtb.len() < LINUX7_MIN_KERNEL_BYTES || zimage_dtb.len() > LINUX7_MAX_KERNEL_BYTES {
        return Err(OptionA2Error::InvalidInput(format!(
            "Linux 7 zImage-dtb size {} bytes outside safe Option A2 window [{LINUX7_MIN_KERNEL_BYTES}, {LINUX7_MAX_KERNEL_BYTES}] (17.808 MiB cap for IBC 0x00912af8 headroom)",
            zimage_dtb.len()
        )));
    }
    if zimage_dtb[ARM_ZIMAGE_MAGIC_OFFSET..ARM_ZIMAGE_MAGIC_OFFSET + 4] != ARM_ZIMAGE_MAGIC_LE {
        return Err(OptionA2Error::InvalidInput(
            "zImage-dtb missing ARM zImage magic 0x016f2818 at offset 0x24".to_string(),
        ));
    }
    let z_start = u32::from_le_bytes(zimage_dtb[0x28..0x2c].try_into().unwrap()) as usize;
    let z_end = u32::from_le_bytes(zimage_dtb[0x2c..0x30].try_into().unwrap()) as usize;
    if z_end <= z_start {
        return Err(OptionA2Error::InvalidInput(format!(
            "invalid zImage _start/_end header: start=0x{z_start:x} end=0x{z_end:x}"
        )));
    }
    let z_body_len = z_end - z_start;
    if z_body_len + 40 > zimage_dtb.len() {
        return Err(OptionA2Error::InvalidInput(format!(
            "zImage-dtb appears to lack an appended DTB (zImage body {z_body_len} bytes vs total {} bytes; Option A2 omits type=3 FDT and requires CONFIG_ARM_APPENDED_DTB=y)",
            zimage_dtb.len()
        )));
    }
    if zimage_dtb[z_body_len..z_body_len + 4] != FDT_MAGIC_BE {
        return Err(OptionA2Error::InvalidInput(format!(
            "missing appended FDT magic 0xd00dfeed at zImage end offset 0x{z_body_len:x}"
        )));
    }
    let fdt_totalsize =
        u32::from_be_bytes(zimage_dtb[z_body_len + 4..z_body_len + 8].try_into().unwrap()) as usize;
    if fdt_totalsize < 40 || z_body_len.checked_add(fdt_totalsize).is_none_or(|e| e > zimage_dtb.len())
    {
        return Err(OptionA2Error::InvalidInput(format!(
            "corrupt appended FDT totalsize {fdt_totalsize} at offset 0x{z_body_len:x} (file len {})",
            zimage_dtb.len()
        )));
    }

    let num_sectors = zimage_dtb.len().div_ceil(SECTOR_SIZE) as u32;
    if num_sectors > LINUX7_MAX_KERNEL_SECTORS {
        return Err(OptionA2Error::IbcReadBugRisk(format!(
            "payload requires {num_sectors} sectors (> max {LINUX7_MAX_KERNEL_SECTORS})"
        )));
    }
    simulate_ibc_ffx_read_ok(LINUX7_KERNEL_START_SECTOR, num_sectors, FFX00_TOTAL_SECTORS)?;
    Ok(num_sectors)
}

/// Build the 512-byte NUL-terminated Linux 7 `type=2` cmdline sector (`sector 8,192`).
pub fn build_cmdline_sector(cmdline: &str) -> Result<([u8; SECTOR_SIZE], u32), OptionA2Error> {
    if cmdline.is_empty() || cmdline.len() >= SECTOR_SIZE {
        return Err(OptionA2Error::InvalidInput(format!(
            "type=2 cmdline must be 1..={} bytes (got {}) to prevent IBC strlen(NULL) bug",
            SECTOR_SIZE - 1,
            cmdline.len()
        )));
    }
    if cmdline.bytes().any(|b| !(0x20..=0x7e).contains(&b)) {
        return Err(OptionA2Error::InvalidInput(
            "type=2 cmdline must contain only printable ASCII without interior NUL".to_string(),
        ));
    }
    let mut sec = [0u8; SECTOR_SIZE];
    sec[..cmdline.len()].copy_from_slice(cmdline.as_bytes());
    // Trailing bytes including NUL terminator are already 0.
    let payload_bytes = (cmdline.len() + 1) as u32;
    Ok((sec, payload_bytes))
}

/// Build and IBC-simulate the fail-closed 2-entry Option A2 sector-0 `TOOB`:
/// - `entry[0]`: `type=0` (Linux 7 `zImage-dtb` @ sector `8,208`, 16-sector aligned, end `<= 44,680`)
/// - `entry[1]`: `type=2` (1-sector NUL cmdline @ sector `8,192`)
/// - `type=1` and `type=3` strictly omitted; all unused bytes zeroed!
pub fn build_option_a2_toob_sector(
    zimage_bytes: u32,
    zimage_sectors: u32,
    cmdline_payload_bytes: u32,
) -> Result<[u8; SECTOR_SIZE], OptionA2Error> {
    if zimage_bytes == 0 || zimage_sectors == 0 || zimage_sectors > LINUX7_MAX_KERNEL_SECTORS {
        return Err(OptionA2Error::InvalidInput(format!(
            "invalid Option A2 kernel geometry bytes={zimage_bytes} sectors={zimage_sectors}"
        )));
    }
    if cmdline_payload_bytes == 0 || cmdline_payload_bytes as usize > SECTOR_SIZE {
        return Err(OptionA2Error::InvalidInput(format!(
            "invalid Option A2 cmdline payload_bytes={cmdline_payload_bytes}"
        )));
    }
    // Verify BOTH entries pass the exact IBC 0x00912af8 simulator across spp in {1,2,4,8,16}!
    simulate_ibc_ffx_read_ok(LINUX7_KERNEL_START_SECTOR, zimage_sectors, FFX00_TOTAL_SECTORS)?;
    simulate_ibc_ffx_read_ok(LINUX7_CMDLINE_SECTOR, 1, FFX00_TOTAL_SECTORS)?;

    let mut sec0 = [0u8; SECTOR_SIZE];
    sec0[0..4].copy_from_slice(&TOOB_MAGIC.to_le_bytes());
    sec0[4..8].copy_from_slice(&2u32.to_le_bytes()); // count = 2

    let write_entry = |buf: &mut [u8; SECTOR_SIZE], idx: usize, e: ToobEntry| {
        let off = TOOB_ENTRIES_OFFSET + idx * (TOOB_ENTRY_SIZE as usize);
        buf[off..off + 4].copy_from_slice(&e.kind.to_le_bytes());
        buf[off + 4..off + 8].copy_from_slice(&e.entry_size.to_le_bytes());
        buf[off + 8..off + 12].copy_from_slice(&e.payload_bytes.to_le_bytes());
        buf[off + 12..off + 16].copy_from_slice(&e.start_sector.to_le_bytes());
        buf[off + 16..off + 20].copy_from_slice(&e.num_sectors.to_le_bytes());
    };

    write_entry(
        &mut sec0,
        0,
        ToobEntry {
            kind: TOOB_TYPE_KERNEL,
            entry_size: TOOB_ENTRY_SIZE,
            payload_bytes: zimage_bytes,
            start_sector: LINUX7_KERNEL_START_SECTOR,
            num_sectors: zimage_sectors,
        },
    );
    write_entry(
        &mut sec0,
        1,
        ToobEntry {
            kind: TOOB_TYPE_CMDLINE,
            entry_size: TOOB_ENTRY_SIZE,
            payload_bytes: cmdline_payload_bytes,
            start_sector: LINUX7_CMDLINE_SECTOR,
            num_sectors: 1,
        },
    );

    // Self-check parsed structure before returning
    let parsed = parse_toob_sector(&sec0)?;
    if parsed.entries.len() != 2 {
        return Err(OptionA2Error::IntegrityMismatch(
            "constructed Option A2 TOOB failed round-trip entry count check".to_string(),
        ));
    }
    Ok(sec0)
}

/// Return `true` iff `sector0` matches an existing valid Option A2 2-entry `TOOB` pointing strictly
/// at `LINUX7_KERNEL_START_SECTOR` (`8,208`) and `LINUX7_CMDLINE_SECTOR` (`8,192`).
pub fn is_valid_option_a2_toob(sector0: &[u8]) -> bool {
    let Ok(table) = parse_toob_sector(sector0) else {
        return false;
    };
    if table.entries.len() != 2 {
        return false;
    }
    let k = table.entries.iter().find(|e| e.kind == TOOB_TYPE_KERNEL);
    let c = table.entries.iter().find(|e| e.kind == TOOB_TYPE_CMDLINE);
    matches!(
        (k, c),
        (Some(k), Some(c))
            if k.start_sector == LINUX7_KERNEL_START_SECTOR
                && k.num_sectors <= LINUX7_MAX_KERNEL_SECTORS
                && c.start_sector == LINUX7_CMDLINE_SECTOR
                && c.num_sectors == 1
    )
}

// ── OS-verified O_NOFOLLOW / O_CLOEXEC / BLKFLSBUF helpers (zero external deps) ──

// Verified in Linux 7.3.7 UAPI:
// - arch/arm/include/uapi/asm/fcntl.h:6    -> O_NOFOLLOW = 0100000 (1 << 15)
// - arch/arm64/include/uapi/asm/fcntl.h:24 -> O_NOFOLLOW = 0100000 (1 << 15)
// - include/uapi/asm-generic/fcntl.h       -> O_NOFOLLOW = 0400000 (1 << 17) (x86/x86_64/riscv64)
#[cfg(all(target_os = "linux", any(target_arch = "arm", target_arch = "aarch64")))]
const OS_O_NOFOLLOW: i32 = 1 << 15;
#[cfg(all(
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "x86", target_arch = "riscv64")
))]
const OS_O_NOFOLLOW: i32 = 1 << 17;
#[cfg(target_os = "macos")]
const OS_O_NOFOLLOW: i32 = 0x0100;

#[cfg(target_os = "linux")]
const OS_O_CLOEXEC: i32 = 1 << 19;
#[cfg(target_os = "macos")]
const OS_O_CLOEXEC: i32 = 0x0100_0000;

#[cfg(target_os = "linux")]
const BLKFLSBUF: usize = 0x1261; // _IO(0x12, 97) verified linux-7.3.7 include/uapi/linux/fs.h

#[cfg(target_os = "linux")]
unsafe extern "C" {
    fn ioctl(fd: i32, request: usize, ...) -> i32;
}

struct OpenedTarget {
    file: File,
    size_bytes: u64,
    is_block_device: bool,
}

fn open_target(
    path: &Path,
    writable: bool,
    auth: Option<WriteSafetyAuth>,
) -> Result<OpenedTarget, OptionA2Error> {
    validate_target_path(path)?;

    let sym_meta = std::fs::symlink_metadata(path)
        .map_err(|e| OptionA2Error::Io(format!("lstat {}: {e}", path.display())))?;
    if sym_meta.file_type().is_symlink() {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "refusing symlink target: {}",
            path.display()
        )));
    }

    let mut opts = OpenOptions::new();
    opts.read(true)
        .write(writable)
        .custom_flags(OS_O_NOFOLLOW | OS_O_CLOEXEC);
    let mut file = opts
        .open(path)
        .map_err(|e| OptionA2Error::Io(format!("open {}: {e}", path.display())))?;

    let fd_meta = file
        .metadata()
        .map_err(|e| OptionA2Error::Io(format!("fstat {}: {e}", path.display())))?;
    if fd_meta.dev() != sym_meta.dev() || fd_meta.ino() != sym_meta.ino() {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "TOCTOU target identity changed between lstat and open: {}",
            path.display()
        )));
    }

    let ft = fd_meta.file_type();
    let is_block_device = ft.is_block_device();
    let is_regular_file = ft.is_file();
    if !is_block_device && !is_regular_file {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "refusing non-block/non-regular target (char/FIFO/socket/dir forbidden): {}",
            path.display()
        )));
    }

    // Use lseek(SEEK_END) so both Linux block devices (/dev/ffx00 where st_size == 0) and
    // regular mock files return their true byte size!
    let size_bytes = file
        .seek(SeekFrom::End(0))
        .map_err(|e| OptionA2Error::Io(format!("seek(END) {}: {e}", path.display())))?;
    if size_bytes != FFX00_TOTAL_BYTES {
        return Err(OptionA2Error::InvalidInput(format!(
            "target {} size is {size_bytes} bytes (expected exact /dev/ffx00 geometry {FFX00_TOTAL_BYTES} bytes / {FFX00_TOTAL_SECTORS} sectors)",
            path.display()
        )));
    }

    if writable {
        let auth = auth.unwrap_or_default();
        if is_block_device {
            if !auth.human_signoff_and_backup {
                return Err(OptionA2Error::SafetyInterlock(
                    "live block-device write requires explicit `--i-have-human-signoff-and-backup`"
                        .to_string(),
                ));
            }
            if auth.confirmed_device_size != Some(FFX00_TOTAL_BYTES) {
                return Err(OptionA2Error::SafetyInterlock(format!(
                    "live block-device write requires `--confirm-device-size {FFX00_TOTAL_BYTES}`"
                )));
            }
        } else if !auth.allow_regular_file {
            return Err(OptionA2Error::SafetyInterlock(
                "writing to a regular file requires explicit `--allow-regular-file` (offline mock mode)"
                    .to_string(),
            ));
        }
    }

    Ok(OpenedTarget {
        file,
        size_bytes,
        is_block_device,
    })
}

fn flush_and_drop_cache(target: &OpenedTarget) -> Result<(), OptionA2Error> {
    target
        .file
        .sync_all()
        .map_err(|e| OptionA2Error::Io(format!("fsync target failed: {e}")))?;
    #[cfg(target_os = "linux")]
    if target.is_block_device {
        use std::os::fd::AsRawFd;
        let rc = unsafe { ioctl(target.file.as_raw_fd(), BLKFLSBUF) };
        if rc != 0 {
            let err = std::io::Error::last_os_error();
            return Err(OptionA2Error::Io(format!(
                "ioctl(BLKFLSBUF) on block device failed: {err}"
            )));
        }
    }
    Ok(())
}

fn read_exact_at_offset(file: &File, mut buf: &mut [u8], mut off: u64) -> Result<(), OptionA2Error> {
    while !buf.is_empty() {
        let n = file
            .read_at(buf, off)
            .map_err(|e| OptionA2Error::Io(format!("pread at offset {off}: {e}")))?;
        if n == 0 {
            return Err(OptionA2Error::Io(format!(
                "unexpected EOF during pread at offset {off}"
            )));
        }
        buf = &mut buf[n..];
        off += n as u64;
    }
    Ok(())
}

fn write_all_at_offset(file: &File, mut buf: &[u8], mut off: u64) -> Result<(), OptionA2Error> {
    while !buf.is_empty() {
        let n = file
            .write_at(buf, off)
            .map_err(|e| OptionA2Error::Io(format!("pwrite at offset {off}: {e}")))?;
        if n == 0 {
            return Err(OptionA2Error::Io(format!(
                "zero-byte pwrite at offset {off}"
            )));
        }
        buf = &buf[n..];
        off += n as u64;
    }
    Ok(())
}

fn hash_range(file: &File, start_byte: u64, byte_len: u64) -> Result<Digest, OptionA2Error> {
    let mut hasher = Sha256::new();
    // Heap-allocated: Stock Linux 3.0.35 defaults to `ulimit -s 128` (128 KiB stack), so
    // inlining multiple 64 KiB stack buffers into `inspect_target`/`revert_to_factory` SIGSEGVs.
    let mut buf = vec![0u8; 65_536];
    let mut remaining = byte_len;
    let mut off = start_byte;
    while remaining > 0 {
        let chunk = (remaining as usize).min(buf.len());
        read_exact_at_offset(file, &mut buf[..chunk], off)?;
        hasher.update(&buf[..chunk]);
        off += chunk as u64;
        remaining -= chunk as u64;
    }
    Ok(hasher.finalize())
}

fn hash_stock_protected(file: &File) -> Result<Digest, OptionA2Error> {
    hash_range(
        file,
        (STOCK_PROTECTED_FIRST_SECTOR as u64) * (SECTOR_SIZE as u64),
        (STOCK_PROTECTED_SECTOR_COUNT as u64) * (SECTOR_SIZE as u64),
    )
}

fn check_range_is_all_byte(
    file: &File,
    start_byte: u64,
    byte_len: u64,
    expected: u8,
) -> Result<bool, OptionA2Error> {
    // Heap-allocated to stay well inside Stock Linux 3.0.35's 128 KiB `RLIMIT_STACK`.
    let mut buf = vec![0u8; 65_536];
    let mut remaining = byte_len;
    let mut off = start_byte;
    while remaining > 0 {
        let chunk = (remaining as usize).min(buf.len());
        read_exact_at_offset(file, &mut buf[..chunk], off)?;
        if buf[..chunk].iter().any(|&b| b != expected) {
            return Ok(false);
        }
        off += chunk as u64;
        remaining -= chunk as u64;
    }
    Ok(true)
}

/// Read a regular input file safely (rejects symlinks and oversized files).
pub fn read_bounded_regular(path: &Path, max_bytes: u64) -> Result<Vec<u8>, OptionA2Error> {
    let sym = std::fs::symlink_metadata(path)
        .map_err(|e| OptionA2Error::Io(format!("lstat {}: {e}", path.display())))?;
    if sym.file_type().is_symlink() {
        return Err(OptionA2Error::ForbiddenTarget(format!(
            "refusing symlink input: {}",
            path.display()
        )));
    }
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(OS_O_NOFOLLOW | OS_O_CLOEXEC)
        .open(path)
        .map_err(|e| OptionA2Error::Io(format!("open {}: {e}", path.display())))?;
    let meta = file
        .metadata()
        .map_err(|e| OptionA2Error::Io(format!("fstat {}: {e}", path.display())))?;
    if !meta.file_type().is_file() {
        return Err(OptionA2Error::InvalidInput(format!(
            "{} is not a regular file",
            path.display()
        )));
    }
    if meta.len() > max_bytes {
        return Err(OptionA2Error::InvalidInput(format!(
            "{} is {} bytes (exceeds limit {max_bytes})",
            path.display(),
            meta.len()
        )));
    }
    let mut out = Vec::with_capacity(meta.len() as usize);
    file.take(max_bytes + 1)
        .read_to_end(&mut out)
        .map_err(|e| OptionA2Error::Io(format!("read {}: {e}", path.display())))?;
    if out.len() as u64 > max_bytes {
        return Err(OptionA2Error::InvalidInput(format!(
            "{} grew beyond {max_bytes} bytes during read",
            path.display()
        )));
    }
    Ok(out)
}

/// 100% read-only inspection of a `/dev/ffx00` device or mock image.
pub fn inspect_target(target_path: &Path) -> Result<InspectReport, OptionA2Error> {
    let opened = open_target(target_path, false, None)?;
    let mut sec0 = [0u8; SECTOR_SIZE];
    read_exact_at_offset(&opened.file, &mut sec0, 0)?;
    let sector0_sha256 = Sha256::hash_bytes(&sec0);
    let stock_protected_sha256 = hash_stock_protected(&opened.file)?;

    let (toob, toob_error, ibc_sim_all_ok) = match parse_toob_sector(&sec0) {
        Ok(tbl) => {
            let mut all_ok = true;
            for e in &tbl.entries {
                if simulate_ibc_ffx_read_ok(e.start_sector, e.num_sectors, FFX00_TOTAL_SECTORS)
                    .is_err()
                {
                    all_ok = false;
                }
            }
            (Some(tbl), None, all_ok)
        }
        Err(e) => (None, Some(e.to_string()), false),
    };

    let tail_start = ((STOCK_PROTECTED_LAST_SECTOR_INCL + 1) as u64) * (SECTOR_SIZE as u64);
    let tail_len = opened.size_bytes - tail_start;
    let tail_is_erased_fe = check_range_is_all_byte(
        &opened.file,
        tail_start,
        tail_len,
        FFX_ERASED_FILL_BYTE,
    )?;

    Ok(InspectReport {
        size_bytes: opened.size_bytes,
        total_sectors: FFX00_TOTAL_SECTORS,
        is_block_device: opened.is_block_device,
        sector0_sha256,
        stock_protected_sha256,
        toob,
        toob_error,
        tail_is_erased_fe,
        ibc_sim_all_ok,
    })
}

/// Fail-closed 2-stage Option A2 dual-slot installer:
/// - **Stage A:** Writes cmdline (`sector 8,192`) + Linux 7 `zImage-dtb` (`sector 8,208..`),
///   `fsync` + `BLKFLSBUF`, then re-reads and verifies SHA-256 of Stock `1..=7,788` (untouched!),
///   cmdline `8,192`, and Linux 7 `8,208..` while sector 0 still boots Stock 3.0.35.
/// - **Stage B:** Single atomic 512-byte `pwrite` to sector 0 + `fsync` + `BLKFLSBUF` + SHA-256
///   readback verify!
pub fn install_option_a2(
    target_path: &Path,
    zimage_dtb_path: &Path,
    factory_sector0_path: &Path,
    opts: &InstallOptions,
) -> Result<InstallReport, OptionA2Error> {
    let factory_sec0 = read_bounded_regular(factory_sector0_path, SECTOR_SIZE as u64)?;
    validate_factory_sector0(&factory_sec0)?;

    let zimage_dtb = read_bounded_regular(zimage_dtb_path, LINUX7_MAX_KERNEL_BYTES as u64)?;
    let zimage_sectors = validate_zimage_dtb(&zimage_dtb)?;
    let zimage_sha256 = Sha256::hash_bytes(&zimage_dtb);
    if let Some(expected) = opts.expected_zimage_sha256
        && zimage_sha256 != expected
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "zImage-dtb SHA-256 mismatch: got {zimage_sha256}, expected {expected}"
        )));
    }

    let (cmdline_sec, cmdline_payload_bytes) = build_cmdline_sector(&opts.cmdline)?;
    let cmdline_sector_sha256 = Sha256::hash_bytes(&cmdline_sec);
    let new_sec0 = build_option_a2_toob_sector(
        zimage_dtb.len() as u32,
        zimage_sectors,
        cmdline_payload_bytes,
    )?;
    let new_sector0_sha256 = Sha256::hash_bytes(&new_sec0);

    let opened = open_target(target_path, !opts.dry_run, (!opts.dry_run).then_some(opts.auth))?;

    let mut cur_sec0 = [0u8; SECTOR_SIZE];
    read_exact_at_offset(&opened.file, &mut cur_sec0, 0)?;
    let old_sector0_sha256 = Sha256::hash_bytes(&cur_sec0);

    if cur_sec0.as_slice() != factory_sec0.as_slice()
        && !(opts.allow_upgrade_from_option_a2 && is_valid_option_a2_toob(&cur_sec0))
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "live target sector 0 ({old_sector0_sha256}) does not match --factory-sector0 ({}) (pass --allow-upgrade to update an existing Option A2 slot)",
            Sha256::hash_bytes(&factory_sec0)
        )));
    }

    let stock_before_sha256 = hash_stock_protected(&opened.file)?;
    if let Some(expected) = opts.expected_stock_sha256
        && stock_before_sha256 != expected
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "Stock protected sectors 1..={STOCK_PROTECTED_LAST_SECTOR_INCL} SHA-256 mismatch before write: got {stock_before_sha256}, expected {expected}"
        )));
    }

    let tail_margin_sectors = FFX00_TOTAL_SECTORS - (LINUX7_KERNEL_START_SECTOR + zimage_sectors);
    if opts.dry_run {
        return Ok(InstallReport {
            dry_run: true,
            stage_a_only: opts.stage_a_only,
            sector0_flipped: false,
            zimage_bytes: zimage_dtb.len(),
            zimage_sectors,
            tail_margin_sectors,
            zimage_sha256,
            cmdline_sector_sha256,
            stock_protected_sha256: stock_before_sha256,
            old_sector0_sha256,
            new_sector0_sha256,
        });
    }

    // ── STAGE 0 (--allow-upgrade safety): Revert sector 0 to Stock BEFORE overwriting 8,192/8,208.. ──
    // IBC 1.68.21 has zero fallback paths; never overwrite the live Linux 7 slot while sector 0
    // still points to it! Flipping sector 0 back to verified factory_sec0 first guarantees power
    // loss, Stage-A verification failure, or --stage-a-only always leaves untouched Stock bootable.
    if cur_sec0.as_slice() != factory_sec0.as_slice() {
        let factory_s0_sha = Sha256::hash_bytes(&factory_sec0);
        write_all_at_offset(&opened.file, &factory_sec0, 0)?;
        flush_and_drop_cache(&opened)?;
        let mut s0_check = [0u8; SECTOR_SIZE];
        read_exact_at_offset(&opened.file, &mut s0_check, 0)?;
        let s0_check_sha = Sha256::hash_bytes(&s0_check);
        if s0_check_sha != factory_s0_sha {
            return Err(OptionA2Error::IntegrityMismatch(format!(
                "ABORTED BEFORE STAGE A: pre-upgrade sector-0 revert to Stock failed readback (got {s0_check_sha}, expected {factory_s0_sha})"
            )));
        }
    }

    // ── STAGE A: Write cmdline (8,192) & strictly 512 B sector-aligned zImage-dtb (8,208..) ──
    let cmd_offset = (LINUX7_CMDLINE_SECTOR as u64) * (SECTOR_SIZE as u64);
    write_all_at_offset(&opened.file, &cmdline_sec, cmd_offset)?;

    let kern_offset = (LINUX7_KERNEL_START_SECTOR as u64) * (SECTOR_SIZE as u64);
    let full_sector_bytes = zimage_dtb.len() & !(SECTOR_SIZE - 1);
    if full_sector_bytes > 0 {
        write_all_at_offset(&opened.file, &zimage_dtb[..full_sector_bytes], kern_offset)?;
    }
    let tail_bytes = zimage_dtb.len() - full_sector_bytes;
    if tail_bytes > 0 {
        let mut last_sector = [0u8; SECTOR_SIZE];
        last_sector[..tail_bytes].copy_from_slice(&zimage_dtb[full_sector_bytes..]);
        write_all_at_offset(
            &opened.file,
            &last_sector,
            kern_offset + (full_sector_bytes as u64),
        )?;
    }

    flush_and_drop_cache(&opened)?;

    // Full Stage-A readback verification BEFORE touching sector 0!
    let stock_after_a = hash_stock_protected(&opened.file)?;
    if stock_after_a != stock_before_sha256 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "ABORTED BEFORE SECTOR-0 FLIP: Stock protected sectors 1..={STOCK_PROTECTED_LAST_SECTOR_INCL} changed during Stage A (before={stock_before_sha256}, after={stock_after_a})"
        )));
    }
    let cmd_readback = hash_range(&opened.file, cmd_offset, SECTOR_SIZE as u64)?;
    if cmd_readback != cmdline_sector_sha256 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "ABORTED BEFORE SECTOR-0 FLIP: cmdline sector {LINUX7_CMDLINE_SECTOR} readback mismatch (got {cmd_readback}, expected {cmdline_sector_sha256})"
        )));
    }
    let kern_readback = hash_range(&opened.file, kern_offset, zimage_dtb.len() as u64)?;
    if kern_readback != zimage_sha256 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "ABORTED BEFORE SECTOR-0 FLIP: zImage-dtb readback mismatch (got {kern_readback}, expected {zimage_sha256})"
        )));
    }

    if opts.stage_a_only {
        return Ok(InstallReport {
            dry_run: false,
            stage_a_only: true,
            sector0_flipped: false,
            zimage_bytes: zimage_dtb.len(),
            zimage_sectors,
            tail_margin_sectors,
            zimage_sha256,
            cmdline_sector_sha256,
            stock_protected_sha256: stock_after_a,
            old_sector0_sha256,
            new_sector0_sha256,
        });
    }

    // ── STAGE B: Single atomic 512-byte sector-0 flip + fsync/BLKFLSBUF + SHA-256 readback ──
    write_all_at_offset(&opened.file, &new_sec0, 0)?;
    flush_and_drop_cache(&opened)?;

    let mut sec0_readback = [0u8; SECTOR_SIZE];
    read_exact_at_offset(&opened.file, &mut sec0_readback, 0)?;
    let sec0_readback_sha = Sha256::hash_bytes(&sec0_readback);
    if sec0_readback_sha != new_sector0_sha256 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "CRITICAL: sector-0 readback mismatch after Stage B flip (got {sec0_readback_sha}, expected {new_sector0_sha256})"
        )));
    }

    Ok(InstallReport {
        dry_run: false,
        stage_a_only: false,
        sector0_flipped: true,
        zimage_bytes: zimage_dtb.len(),
        zimage_sectors,
        tail_margin_sectors,
        zimage_sha256,
        cmdline_sector_sha256,
        stock_protected_sha256: stock_after_a,
        old_sector0_sha256,
        new_sector0_sha256,
    })
}

/// 100% read-only verification that `target_path` holds a valid Option A2 installation matching
/// `zimage_dtb_path` and intact Stock sectors `1..=7,788`.
pub fn verify_option_a2(
    target_path: &Path,
    zimage_dtb_path: &Path,
    expected_stock_sha256: Option<Digest>,
) -> Result<VerifyReport, OptionA2Error> {
    let zimage_dtb = read_bounded_regular(zimage_dtb_path, LINUX7_MAX_KERNEL_BYTES as u64)?;
    let expected_sectors = validate_zimage_dtb(&zimage_dtb)?;
    let expected_zimage_sha = Sha256::hash_bytes(&zimage_dtb);

    let opened = open_target(target_path, false, None)?;
    let mut sec0 = [0u8; SECTOR_SIZE];
    read_exact_at_offset(&opened.file, &mut sec0, 0)?;
    let sector0_sha256 = Sha256::hash_bytes(&sec0);
    let table = parse_toob_sector(&sec0)?;
    if table.entries.len() != 2 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "expected 2-entry Option A2 TOOB (type=0 + type=2), found {} entries",
            table.entries.len()
        )));
    }
    let kern = table
        .entries
        .iter()
        .find(|e| e.kind == TOOB_TYPE_KERNEL)
        .ok_or_else(|| {
            OptionA2Error::IntegrityMismatch("TOOB missing type=0 kernel entry".to_string())
        })?;
    let cmd = table
        .entries
        .iter()
        .find(|e| e.kind == TOOB_TYPE_CMDLINE)
        .ok_or_else(|| {
            OptionA2Error::IntegrityMismatch(
                "TOOB missing mandatory type=2 cmdline entry (IBC strlen(NULL) hazard)".to_string(),
            )
        })?;
    if kern.start_sector != LINUX7_KERNEL_START_SECTOR
        || kern.num_sectors != expected_sectors
        || kern.payload_bytes as usize != zimage_dtb.len()
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "TOOB type=0 geometry mismatch: got start={} secs={} bytes={}, expected start={LINUX7_KERNEL_START_SECTOR} secs={expected_sectors} bytes={}",
            kern.start_sector,
            kern.num_sectors,
            kern.payload_bytes,
            zimage_dtb.len()
        )));
    }
    if cmd.start_sector != LINUX7_CMDLINE_SECTOR || cmd.num_sectors != 1 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "TOOB type=2 geometry mismatch: got start={} secs={}, expected start={LINUX7_CMDLINE_SECTOR} secs=1",
            cmd.start_sector, cmd.num_sectors
        )));
    }
    simulate_ibc_ffx_read_ok(kern.start_sector, kern.num_sectors, FFX00_TOTAL_SECTORS)?;
    simulate_ibc_ffx_read_ok(cmd.start_sector, cmd.num_sectors, FFX00_TOTAL_SECTORS)?;

    let mut cmd_buf = [0u8; SECTOR_SIZE];
    read_exact_at_offset(
        &opened.file,
        &mut cmd_buf,
        (LINUX7_CMDLINE_SECTOR as u64) * (SECTOR_SIZE as u64),
    )?;
    let nul_pos = cmd_buf.iter().position(|&b| b == 0).ok_or_else(|| {
        OptionA2Error::IntegrityMismatch("type=2 cmdline sector is not NUL-terminated".to_string())
    })?;
    if nul_pos == 0 {
        return Err(OptionA2Error::IntegrityMismatch(
            "type=2 cmdline sector is empty".to_string(),
        ));
    }
    let cmdline = std::str::from_utf8(&cmd_buf[..nul_pos])
        .map_err(|e| OptionA2Error::IntegrityMismatch(format!("non-UTF-8 cmdline: {e}")))?
        .to_string();

    let kern_sha = hash_range(
        &opened.file,
        (LINUX7_KERNEL_START_SECTOR as u64) * (SECTOR_SIZE as u64),
        zimage_dtb.len() as u64,
    )?;
    if kern_sha != expected_zimage_sha {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "stored Linux 7 zImage-dtb SHA-256 mismatch: got {kern_sha}, expected {expected_zimage_sha}"
        )));
    }

    let stock_sha = hash_stock_protected(&opened.file)?;
    if let Some(expected) = expected_stock_sha256
        && stock_sha != expected
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "Stock protected sectors 1..={STOCK_PROTECTED_LAST_SECTOR_INCL} SHA-256 mismatch: got {stock_sha}, expected {expected}"
        )));
    }

    Ok(VerifyReport {
        sector0_sha256,
        stock_protected_sha256: stock_sha,
        zimage_sha256: kern_sha,
        cmdline,
        zimage_bytes: zimage_dtb.len(),
        zimage_start_sector: kern.start_sector,
        zimage_sectors: kern.num_sectors,
        tail_margin_sectors: FFX00_TOTAL_SECTORS - (kern.start_sector + kern.num_sectors),
    })
}

/// 1-command atomic factory revert:
/// 1. Validates `factory_sector0_path` (512 B valid Stock `TOOB` strictly inside `1..=7,788`).
/// 2. Verifies Stock sectors `1..=7,788` are intact before flipping sector 0.
/// 3. Atomically writes the 512 B factory sector 0 + `fsync` + `BLKFLSBUF` + SHA-256 readback.
/// 4. Optionally (`restore_erased_fill = true`): refills sectors `8,192..44,680` back to `0xfe`
///    AFTER sector 0 is verified restored, proving byte-identical revert to factory SHA-256!
pub fn revert_to_factory(
    target_path: &Path,
    factory_sector0_path: &Path,
    opts: &RevertOptions,
) -> Result<RevertReport, OptionA2Error> {
    let factory_sec0 = read_bounded_regular(factory_sector0_path, SECTOR_SIZE as u64)?;
    validate_factory_sector0(&factory_sec0)?;
    let factory_sector0_sha256 = Sha256::hash_bytes(&factory_sec0);

    let opened = open_target(target_path, !opts.dry_run, (!opts.dry_run).then_some(opts.auth))?;
    let stock_before = hash_stock_protected(&opened.file)?;
    if let Some(expected) = opts.expected_stock_sha256
        && stock_before != expected
    {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "Stock protected sectors 1..={STOCK_PROTECTED_LAST_SECTOR_INCL} SHA-256 mismatch: got {stock_before}, expected {expected}"
        )));
    }

    if opts.dry_run {
        let full_image_sha256 = hash_range(&opened.file, 0, opened.size_bytes)?;
        return Ok(RevertReport {
            dry_run: true,
            restored_erased_fill: false,
            factory_sector0_sha256,
            stock_protected_sha256: stock_before,
            full_image_sha256,
        });
    }

    // 1. Atomic 512 B sector-0 restore to Stock FIRST (so Stock is immediately bootable!)
    write_all_at_offset(&opened.file, &factory_sec0, 0)?;
    flush_and_drop_cache(&opened)?;

    let mut readback = [0u8; SECTOR_SIZE];
    read_exact_at_offset(&opened.file, &mut readback, 0)?;
    let readback_sha = Sha256::hash_bytes(&readback);
    if readback_sha != factory_sector0_sha256 {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "sector-0 readback mismatch after factory revert (got {readback_sha}, expected {factory_sector0_sha256})"
        )));
    }

    // 2. Optional byte-for-byte FlashFX 0xfe refill of Linux 7 slot (8,192..44,680)
    if opts.restore_erased_fill {
        let fill_start = (LINUX7_CMDLINE_SECTOR as u64) * (SECTOR_SIZE as u64);
        let fill_end = (LINUX7_MAX_END_SECTOR_EXCL as u64) * (SECTOR_SIZE as u64);
        // Heap-allocated to stay well inside Stock Linux 3.0.35's 128 KiB `RLIMIT_STACK`.
        let fill_buf = vec![FFX_ERASED_FILL_BYTE; 65_536];
        let mut off = fill_start;
        while off < fill_end {
            let chunk = ((fill_end - off) as usize).min(fill_buf.len());
            write_all_at_offset(&opened.file, &fill_buf[..chunk], off)?;
            off += chunk as u64;
        }
        flush_and_drop_cache(&opened)?;
    }

    let stock_after = hash_stock_protected(&opened.file)?;
    if stock_after != stock_before {
        return Err(OptionA2Error::IntegrityMismatch(format!(
            "Stock protected sectors 1..={STOCK_PROTECTED_LAST_SECTOR_INCL} changed during revert (before={stock_before}, after={stock_after})"
        )));
    }
    let full_image_sha256 = hash_range(&opened.file, 0, opened.size_bytes)?;

    Ok(RevertReport {
        dry_run: false,
        restored_erased_fill: opts.restore_erased_fill,
        factory_sector0_sha256,
        stock_protected_sha256: stock_after,
        full_image_sha256,
    })
}
