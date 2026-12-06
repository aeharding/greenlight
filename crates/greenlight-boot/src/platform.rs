//! Hardware/OS platform abstraction (`ChainloadPlatform`) for safety interlocks,
//! storage quiesce/restore, and `SYS_init_module(oc_kexec.ko)` handoff.
//!
//! - On Linux (`#[cfg(target_os = "linux")]`), [`LinuxPlatform`] talks directly to
//!   sysfs Reverse GPIO (`/sys/class/gpio/Reverse/value` or `/sys/class/gpio/gpio43/value`,
//!   unexporting GPIO 43 immediately if `greenlight-boot` itself exported it so stock
//!   `cmu_io`/`vim_app` never sees `-EBUSY`), Linux `evdev` (`O_NONBLOCK` + `EVIOCGKEY`),
//!   `sync()` + `mount(MS_REMOUNT | MS_RDONLY)` on `/tmp/mnt/data_persist` (with RW
//!   restore on failed kexec or late Reverse abort), and `SYS_init_module` (ARM EABI #128,
//!   100% compatible with stock Mazda Connect Linux 3.0.35!).
//! - On macOS/non-Linux hosts, [`HostStubPlatform`] supports `dry-run` inspection while
//!   failing closed on missing explicit `--reverse-gpio` paths and live kexec.
//! - [`MockPlatform`] provides a deterministic, inspectable mock (including multi-step
//!   Reverse sequences for TOCTOU testing).

use crate::manifest::{EscapeHatch, PayloadKind, SafeRelPath};
use crate::sha256::{Digest, Sha256};
#[cfg(target_os = "linux")]
use crate::stager::{
    HDR_OFF, MAX_STAGED_PAYLOAD_BYTES, PHYS_STAGING, StagingRegion, required_map_bytes,
};
use crate::stager::{
    MockStagingRegion, PHYS_TRAMP, StagedSummary, clear_handoff_header, plan_staged_payload,
    stage_verified_files_into_region,
};
use crate::state::state_file_path;
use crate::verify::open_contained_file;
use std::collections::VecDeque;
use std::fmt;
use std::fs;
use std::io::{self, Read};
use std::path::{Path, PathBuf};

/// Bounded UTF-8 read for sysfs/procfs files (never allocates unbounded memory).
fn read_bounded_to_string(path: &Path, max_bytes: u64) -> io::Result<String> {
    let file = fs::File::open(path)?;
    let mut raw = String::new();
    file.take(max_bytes + 1).read_to_string(&mut raw)?;
    if raw.len() as u64 > max_bytes {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("{} exceeds {max_bytes}-byte limit", path.display()),
        ));
    }
    Ok(raw)
}

/// Verified handoff payload passed to [`ChainloadPlatform::kexec_load_module`].
///
/// - In `KexecMode::Staged` (recommended for Mazda Gen-1 images > 11.86 MiB):
///   `greenlight-boot` stages the verified `zImage || dtb` into physical DDR3 `0x38000000`
///   via [`ChainloadPlatform::stage_kernel_to_ram`] (writing the FNV-1a-verified `"GLKX"`
///   handoff header at `0x37ff1000`), and then passes the tiny ~5.1 KiB `oc_kexec_jump.ko`
///   in `module_bytes` to `SYS_init_module`.
/// - In `KexecMode::Embedded` (legacy monolithic `.incbin` `oc_kexec.ko`):
///   `oc_kexec.ko` embeds the appended `zImage+dtb` internally and is bounded by stock
///   Linux 3.0.35's 11.86 MiB `MODULES_VADDR` ceiling.
///
/// In both modes the target kernel consumes bootargs from DTB `chosen/bootargs`.
#[derive(Debug)]
pub struct KexecRequest<'a> {
    /// Exact verified bytes of `oc_kexec*.ko` (zero-TOCTOU).
    pub module_bytes: &'a [u8],
    pub module_path: &'a Path,
    pub kernel_path: &'a Path,
    pub dtb_path: &'a Path,
    pub initramfs_path: &'a Path,
    pub cmdline: Option<&'a str>,
    pub module_params: &'a str,
}

/// Request passed to [`ChainloadPlatform::stage_kernel_to_ram`] in `KexecMode::Staged`.
#[derive(Debug)]
pub struct StageRequest<'a> {
    pub boot_dir: &'a Path,
    pub kernel_rel: &'a SafeRelPath,
    pub kernel_sha256: Digest,
    pub dtb_rel: &'a SafeRelPath,
    pub dtb_sha256: Digest,
}

/// Errors produced by hardware interlock checks, storage quiesce, staging, or `SYS_init_module`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlatformError {
    ReverseProbe(String),
    EscapeProbe(String),
    StorageQuiesce(String),
    KernelStaging(String),
    KexecFailed(String),
    UnsupportedHost(String),
}

impl fmt::Display for PlatformError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ReverseProbe(s) => write!(f, "reverse GPIO probe failed: {s}"),
            Self::EscapeProbe(s) => write!(f, "escape hatch probe failed: {s}"),
            Self::StorageQuiesce(s) => write!(f, "storage quiesce failed: {s}"),
            Self::KernelStaging(s) => write!(f, "DDR3 kernel+dtb staging failed: {s}"),
            Self::KexecFailed(s) => write!(f, "kexec init_module failed: {s}"),
            Self::UnsupportedHost(s) => write!(f, "unsupported host platform: {s}"),
        }
    }
}

impl std::error::Error for PlatformError {}

/// Testable boundary between chainloader logic and OS/hardware primitives.
pub trait ChainloadPlatform {
    /// Check hardware Reverse gear GPIO (FMVSS 111).
    fn is_reverse_engaged(&mut self) -> Result<bool, PlatformError>;

    /// Check whether the configured early-boot escape hatch (e.g. `hold-back`) is asserted.
    fn is_escape_hatch_triggered(&mut self, hatch: EscapeHatch) -> Result<bool, PlatformError>;

    /// Flush caches (`sync()`) and remount writable carrier storage (`/tmp/mnt/data_persist`)
    /// read-only (`MS_REMOUNT | MS_RDONLY`).
    fn quiesce_storage(&mut self) -> Result<(), PlatformError>;

    /// Best-effort rollback: if `quiesce_storage()` flipped `quiesce_mount_path` from RW to RO,
    /// remount it back RW before falling through to stock Mazda Connect (e.g., if `SYS_init_module`
    /// returned an error or a late Reverse check aborted handoff).
    fn restore_storage(&mut self) -> Result<(), PlatformError>;

    /// Stage verified `zImage || dtb` into physical DDR3 (`0x38000000`) with readback
    /// FNV-1a + SHA-256 verification and publish the `"GLKX"` header at `0x37ff1000`
    /// for decoupled `oc_kexec_jump.ko`.
    fn stage_kernel_to_ram(&mut self, req: &StageRequest<'_>) -> Result<StagedSummary, PlatformError>;

    /// Best-effort rollback: invalidate `hdr[0] = 0` at `0x37ff1000` so no stale `"GLKX"`
    /// magic remains in DDR3 on a late Reverse abort or failed `SYS_init_module`.
    fn clear_staged_kernel(&mut self) -> Result<(), PlatformError>;

    /// Load and execute the verified kexec module via `SYS_init_module`.
    /// On real silicon, a successful jump does not return.
    fn kexec_load_module(&mut self, req: &KexecRequest<'_>) -> Result<(), PlatformError>;
}

/// Configuration for the platform hardware probe paths (used by both Linux and host stub).
#[derive(Debug, Clone)]
pub struct PlatformConfig {
    /// Candidate sysfs GPIO value paths for Reverse sense (`DI_VIP_SHIFTR`, GPIO 43).
    pub reverse_gpio_paths: Vec<PathBuf>,
    /// True if caller explicitly passed `--reverse-gpio` / `GREENLIGHT_BOOT_REVERSE_GPIO_PATH`.
    pub explicit_reverse_gpio: bool,
    /// Optional sysfs GPIO number to temporarily export if none of `reverse_gpio_paths` exist yet.
    pub reverse_gpio_export_num: Option<u32>,
    /// Polarity of Reverse GPIO when no sysfs `active_low` sibling attribute is present
    /// (or when `explicit_reverse_polarity == true`).
    ///
    /// Hardware truth (`docs/mazda-gen1-hardware.md` §8.2 5-way double-inversion proof):
    /// - Raw hardware `GPIO43` (`DI_VIP_SHIFTR`) is **active-HIGH** (`0` = Park, `1` = Reverse).
    /// - Stock Mazda 3.0.35 exports `/sys/class/gpio/Reverse` with `active_low = 1`, inverting
    ///   `/sys/class/gpio/Reverse/value` to **active-low** (`1` = Park, `0` = Reverse).
    ///
    /// When `explicit_reverse_polarity == false`, `LinuxPlatform` inspects the sibling sysfs
    /// `active_low` attribute (`"1"` -> active-low, `"0"` -> raw active-HIGH) automatically so
    /// BOTH `/sys/class/gpio/Reverse/value` AND raw `/sys/class/gpio/gpio43/value` stay accurate!
    pub reverse_active_low: bool,
    /// True if caller explicitly passed `--reverse-active-low` / `--reverse-active-high`
    /// (overrides automatic sibling sysfs `active_low` detection).
    pub explicit_reverse_polarity: bool,
    /// Optional flag files that trigger the `hold-back` escape hatch if present.
    pub escape_flag_paths: Vec<PathBuf>,
    /// Input device directory scanned with `EVIOCGKEY` on Linux for `hold-back`.
    pub input_dev_dir: PathBuf,
    /// Linux `EV_KEY` keycodes treated as the Commander "Back" button (`KEY_BACK=158`, `KEY_BACKSPACE=14`, `KEY_ESC=1`).
    pub escape_keycodes: Vec<u16>,
    /// Writable stock mountpoint to remount read-only before kexec.
    pub quiesce_mount_path: PathBuf,
    /// Path to `/proc/mounts` for verifying whether `quiesce_mount_path` is mounted.
    pub proc_mounts_path: PathBuf,
    /// Carrier physical-memory device used by `KexecMode::Staged` (`/dev/mem` on Mazda Linux 3.0.35).
    pub dev_mem_path: PathBuf,
    /// Physical base offset mapped in `dev_mem_path` (default `PHYS_TRAMP = 0x37ff0000`).
    pub dev_mem_phys_offset: u64,
}

impl Default for PlatformConfig {
    fn default() -> Self {
        Self {
            reverse_gpio_paths: vec![
                PathBuf::from("/sys/class/gpio/Reverse/value"),
                PathBuf::from("/sys/class/gpio/gpio43/value"),
            ],
            explicit_reverse_gpio: false,
            reverse_gpio_export_num: Some(43),
            reverse_active_low: true,
            explicit_reverse_polarity: false,
            escape_flag_paths: vec![
                PathBuf::from("/tmp/greenlight-escape-hatch"),
                PathBuf::from("/run/greenlight-escape-hatch"),
            ],
            input_dev_dir: PathBuf::from("/dev/input"),
            escape_keycodes: vec![158, 14, 1], // KEY_BACK, KEY_BACKSPACE, KEY_ESC
            quiesce_mount_path: PathBuf::from("/tmp/mnt/data_persist"),
            proc_mounts_path: PathBuf::from("/proc/mounts"),
            dev_mem_path: PathBuf::from("/dev/mem"),
            dev_mem_phys_offset: PHYS_TRAMP,
        }
    }
}

/// Parse a sysfs GPIO value file (`"0\n"` or `"1\n"`) with configured polarity.
pub fn parse_gpio_value(raw: &str, active_low: bool) -> Result<bool, String> {
    match raw.trim() {
        "0" => Ok(active_low),
        "1" => Ok(!active_low),
        other => Err(format!("unexpected GPIO value {other:?} (expected '0' or '1')")),
    }
}

/// Return `true` if the parent directory of `value_path` is a raw numeric sysfs GPIO
/// node (e.g. `/sys/class/gpio/gpio43/value`), whose hardware polarity is active-HIGH.
fn is_raw_numbered_gpio_node(value_path: &Path) -> bool {
    let Some(name) = value_path
        .parent()
        .and_then(|p| p.file_name())
        .and_then(|n| n.to_str())
    else {
        return false;
    };
    name.strip_prefix("gpio")
        .map(|digits| !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit()))
        .unwrap_or(false)
}

/// Resolve the effective active-low polarity for a Mazda Gen-1 `DI_VIP_SHIFTR` (GPIO 43)
/// sysfs `value` path (FMVSS 111 fail-closed).
///
/// Raw `GPIO43` is active-HIGH (`0` = Park, `1` = Reverse):
/// - If `explicit_override` is `Some(flag)` (`--reverse-active-low` / `--reverse-active-high`),
///   returns `Ok(flag)` unconditionally.
/// - Otherwise inspects sibling `active_low`:
///   - `"1"` -> `Ok(true)` (stock 3.0.35 `/sys/class/gpio/Reverse`: `0` = Reverse, `1` = Park)
///   - `"0"` -> `Ok(false)` (raw `/sys/class/gpio/gpio43`: `1` = Reverse, `0` = Park)
///   - `NotFound` -> `Ok(false)` if parent dir is raw `gpio<digits>` (active-HIGH!), else `Ok(default_active_low)`
///   - Any other I/O error or unexpected content -> `Err(...)` (fail-closed -> exit 13!)
pub fn resolve_gpio_active_low(
    value_path: &Path,
    default_active_low: bool,
    explicit_override: Option<bool>,
) -> Result<bool, String> {
    if let Some(flag) = explicit_override {
        return Ok(flag);
    }
    let Some(parent) = value_path.parent() else {
        return Ok(default_active_low);
    };
    let active_low_path = parent.join("active_low");
    match read_bounded_to_string(&active_low_path, 16) {
        Ok(raw) => match raw.trim() {
            "1" => Ok(true),
            "0" => Ok(false),
            other => Err(format!(
                "corrupt sysfs {} value {other:?} (expected '0' or '1')",
                active_low_path.display()
            )),
        },
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            if is_raw_numbered_gpio_node(value_path) {
                Ok(false)
            } else {
                Ok(default_active_low)
            }
        }
        Err(e) => Err(format!(
            "failed reading {}: {e}",
            active_low_path.display()
        )),
    }
}

/// Mount status parsed from `/proc/mounts` for a target mountpoint.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum MountState {
    NotMounted,
    MountedReadOnly,
    MountedReadWrite,
}

/// Normalize a mountpoint path by stripping redundant trailing slashes (preserving `"/"`).
pub fn normalize_mount_path(path: &str) -> String {
    let trimmed = path.trim_end_matches('/');
    if trimmed.is_empty() {
        "/".to_string()
    } else {
        trimmed.to_string()
    }
}

/// Decode `/proc/mounts` octal escape sequences (e.g. `\040`, `\011`, `\012`, `\134`).
fn unescape_proc_mount_path(raw: &str) -> String {
    let bytes = raw.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'\\'
            && i + 3 < bytes.len()
            && bytes[i + 1..i + 4].iter().all(|&b| (b'0'..=b'7').contains(&b))
        {
            let val = ((bytes[i + 1] - b'0') << 6)
                | ((bytes[i + 2] - b'0') << 3)
                | (bytes[i + 3] - b'0');
            out.push(val);
            i += 4;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Parse `/proc/mounts` content to determine the current mount status of `target`.
///
/// Normalizes trailing slashes and decodes `/proc/mounts` octal escapes (`\040`, etc.).
/// Uses the *last* matching entry (shadowed mounts win in Linux VFS).
pub fn parse_proc_mounts_state(proc_mounts: &str, target: &str) -> MountState {
    let norm_target = normalize_mount_path(target);
    let mut state = MountState::NotMounted;
    for line in proc_mounts.lines() {
        let mut fields = line.split_whitespace();
        let _dev = fields.next();
        let Some(raw_mnt) = fields.next() else {
            continue;
        };
        let _fstype = fields.next();
        let Some(opts) = fields.next() else { continue };
        let mnt = normalize_mount_path(&unescape_proc_mount_path(raw_mnt));
        if mnt == norm_target {
            let is_ro = opts.split(',').any(|opt| opt == "ro");
            state = if is_ro {
                MountState::MountedReadOnly
            } else {
                MountState::MountedReadWrite
            };
        }
    }
    state
}

/// RAII volatile `/dev/mem` mapping for Layer-0 carrier staging (`0x37ff0000..0x3c000000`).
#[cfg(target_os = "linux")]
struct MappedDevMem {
    ptr: *mut u32,
    byte_len: usize,
}

#[cfg(target_os = "linux")]
impl MappedDevMem {
    fn open_and_map(path: &Path, phys_offset: u64, map_bytes: usize) -> Result<Self, PlatformError> {
        use std::os::fd::AsRawFd;
        use std::os::unix::fs::{FileTypeExt, OpenOptionsExt};

        let max_map_bytes = required_map_bytes(MAX_STAGED_PAYLOAD_BYTES).unwrap();
        if !phys_offset.is_multiple_of(4096)
            || !map_bytes.is_multiple_of(4096)
            || map_bytes == 0
            || map_bytes > max_map_bytes
        {
            return Err(PlatformError::KernelStaging(format!(
                "invalid /dev/mem mapping request: offset=0x{phys_offset:x} len={map_bytes} (max={max_map_bytes})"
            )));
        }
        let end_offset = phys_offset.checked_add(map_bytes as u64).ok_or_else(|| {
            PlatformError::KernelStaging("mapping offset + len overflow".to_string())
        })?;
        let off = libc::off_t::try_from(phys_offset).map_err(|_| {
            PlatformError::KernelStaging(format!("phys_offset 0x{phys_offset:x} overflows off_t"))
        })?;

        let file = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_SYNC | libc::O_CLOEXEC | libc::O_NOFOLLOW)
            .open(path)
            .map_err(|e| {
                PlatformError::KernelStaging(format!("open {} failed: {e}", path.display()))
            })?;

        let meta = file.metadata().map_err(|e| {
            PlatformError::KernelStaging(format!("fstat {} failed: {e}", path.display()))
        })?;
        let ft = meta.file_type();
        if ft.is_char_device() {
            // Real `/dev/mem`: enforce strict Zero-Brick galcore carveout [0x37ff0000, 0x3c000000].
            let carveout_end = PHYS_STAGING + (MAX_STAGED_PAYLOAD_BYTES as u64);
            if phys_offset != PHYS_TRAMP || end_offset > carveout_end {
                return Err(PlatformError::KernelStaging(format!(
                    "refusing char device mapping [0x{phys_offset:x}, 0x{end_offset:x}) outside galcore carveout [0x{PHYS_TRAMP:x}, 0x{carveout_end:x}]"
                )));
            }
        } else if ft.is_file() {
            // Regular backing file (Linux test harness): enforce length >= end_offset to prevent SIGBUS!
            if meta.len() < end_offset {
                return Err(PlatformError::KernelStaging(format!(
                    "backing file {} too small ({} bytes < required {end_offset} bytes)",
                    path.display(),
                    meta.len()
                )));
            }
        } else {
            return Err(PlatformError::KernelStaging(format!(
                "refusing non-char/non-regular staging target {} (block devices, FIFOs, sockets, dirs forbidden)",
                path.display()
            )));
        }

        let raw = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                map_bytes,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                off,
            )
        };
        if raw == libc::MAP_FAILED {
            let err = io::Error::last_os_error();
            return Err(PlatformError::KernelStaging(format!(
                "mmap({}, offset=0x{phys_offset:x}, len={map_bytes}) failed: {err}",
                path.display()
            )));
        }

        Ok(Self {
            ptr: raw.cast::<u32>(),
            byte_len: map_bytes,
        })
    }
}

#[cfg(target_os = "linux")]
impl StagingRegion for MappedDevMem {
    fn len_words(&self) -> usize {
        self.byte_len / 4
    }

    fn read_word(&self, word_idx: usize) -> u32 {
        assert!(word_idx < self.len_words(), "MappedDevMem read OOB");
        unsafe { std::ptr::read_volatile(self.ptr.add(word_idx)) }
    }

    fn write_word(&mut self, word_idx: usize, val: u32) {
        assert!(word_idx < self.len_words(), "MappedDevMem write OOB");
        unsafe { std::ptr::write_volatile(self.ptr.add(word_idx), val) }
    }
}

#[cfg(target_os = "linux")]
impl Drop for MappedDevMem {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr.cast::<libc::c_void>(), self.byte_len);
        }
    }
}

/// Real Linux platform implementation (ARMv7 Linux 3.0.35 carrier & mainline Linux 7).
#[cfg(target_os = "linux")]
pub struct LinuxPlatform {
    cfg: PlatformConfig,
    /// Tracks whether `quiesce_storage()` actually remounted `quiesce_mount_path` from RW -> RO.
    quiesced_rw_to_ro: bool,
    /// Normalized mountpoint saved when `quiesced_rw_to_ro == true` for rollback in `restore_storage`.
    quiesced_target: Option<String>,
    /// Tracks whether `stage_kernel_to_ram()` mapped/touched the DDR3 handoff header.
    staged_in_ram: bool,
}

#[cfg(target_os = "linux")]
impl LinuxPlatform {
    pub fn new(cfg: PlatformConfig) -> Self {
        Self {
            cfg,
            quiesced_rw_to_ro: false,
            quiesced_target: None,
            staged_in_ram: false,
        }
    }

    fn read_reverse_gpio(&self) -> Result<bool, PlatformError> {
        let explicit_override = self
            .cfg
            .explicit_reverse_polarity
            .then_some(self.cfg.reverse_active_low);

        // 1. Try existing candidate paths first without mutating sysfs.
        for path in &self.cfg.reverse_gpio_paths {
            if path.exists() {
                let raw = read_bounded_to_string(path, 64).map_err(|e| {
                    PlatformError::ReverseProbe(format!("failed reading {}: {e}", path.display()))
                })?;
                let eff_active_low =
                    resolve_gpio_active_low(path, self.cfg.reverse_active_low, explicit_override)
                        .map_err(PlatformError::ReverseProbe)?;
                return parse_gpio_value(&raw, eff_active_low).map_err(|e| {
                    PlatformError::ReverseProbe(format!("{}: {e}", path.display()))
                });
            }
        }

        // 2. Fallback: temporarily export GPIO 43 (DI_VIP_SHIFTR), read it, and ALWAYS
        //    unexport it afterward so stock Mazda `cmu_io`/`vim_app` never hits `-EBUSY`!
        //    Freshly exported raw `gpio43` has `active_low = 0` (raw hardware active-HIGH),
        //    while explicit `--reverse-active-low` / `--reverse-active-high` still takes precedence!
        if let Some(gpio_num) = self.cfg.reverse_gpio_export_num {
            let export_path = Path::new("/sys/class/gpio/export");
            let unexport_path = Path::new("/sys/class/gpio/unexport");
            let fallback = PathBuf::from(format!("/sys/class/gpio/gpio{gpio_num}/value"));
            if export_path.exists() && !fallback.exists() && fs::write(export_path, format!("{gpio_num}\n")).is_ok() {
                let result = if fallback.exists() {
                    resolve_gpio_active_low(&fallback, false, explicit_override)
                        .map_err(PlatformError::ReverseProbe)
                        .and_then(|eff_active_low| {
                            read_bounded_to_string(&fallback, 64)
                                .map_err(|e| {
                                    PlatformError::ReverseProbe(format!(
                                        "failed reading exported {}: {e}",
                                        fallback.display()
                                    ))
                                })
                                .and_then(|raw| {
                                    parse_gpio_value(&raw, eff_active_low).map_err(|e| {
                                        PlatformError::ReverseProbe(format!(
                                            "{}: {e}",
                                            fallback.display()
                                        ))
                                    })
                                })
                        })
                } else {
                    Err(PlatformError::ReverseProbe(format!(
                        "exported gpio{gpio_num} value node did not appear"
                    )))
                };
                // Unconditionally release our temporary export before returning.
                let _ = fs::write(unexport_path, format!("{gpio_num}\n"));
                return result;
            }
        }

        let tried: Vec<String> = self
            .cfg
            .reverse_gpio_paths
            .iter()
            .map(|p| p.display().to_string())
            .collect();
        Err(PlatformError::ReverseProbe(format!(
            "no Reverse GPIO sysfs node found (tried: {})",
            tried.join(", ")
        )))
    }

    fn check_evdev_hold_back(&self) -> bool {
        use std::os::fd::AsRawFd;
        use std::os::unix::fs::OpenOptionsExt;

        // Linux asm-generic/ioctl.h:
        //   EVIOCGKEY(len) = _IOC(_IOC_READ=2, 'E'=0x45, 0x18, len)
        // With len = 96 bytes (covers KEY_MAX = 0x2ff = 767):
        //   (2 << 30) | (96 << 16) | (0x45 << 8) | 0x18 = 0x80604518
        const KEY_BYTES: usize = 96;
        const EVIOCGKEY_96: libc::c_ulong =
            (2u32 << 30) as libc::c_ulong
                | ((KEY_BYTES as libc::c_ulong) << 16)
                | ((b'E' as libc::c_ulong) << 8)
                | 0x18;

        let Ok(entries) = fs::read_dir(&self.cfg.input_dev_dir) else {
            return false;
        };

        for entry in entries.flatten() {
            let name = entry.file_name();
            let Some(name_str) = name.to_str() else {
                continue;
            };
            if !name_str.starts_with("event") {
                continue;
            }
            let Ok(file) = fs::OpenOptions::new()
                .read(true)
                .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
                .open(entry.path())
            else {
                continue;
            };
            let mut key_bits = [0u8; KEY_BYTES];
            let rc = unsafe {
                libc::ioctl(
                    file.as_raw_fd(),
                    EVIOCGKEY_96 as _,
                    key_bits.as_mut_ptr(),
                )
            };
            if rc < 0 {
                continue;
            }
            for &code in &self.cfg.escape_keycodes {
                let byte_idx = (code as usize) / 8;
                let bit_mask = 1u8 << ((code as usize) % 8);
                if byte_idx < KEY_BYTES && (key_bits[byte_idx] & bit_mask) != 0 {
                    return true;
                }
            }
        }
        false
    }
}

#[cfg(target_os = "linux")]
impl ChainloadPlatform for LinuxPlatform {
    fn is_reverse_engaged(&mut self) -> Result<bool, PlatformError> {
        self.read_reverse_gpio()
    }

    fn is_escape_hatch_triggered(&mut self, hatch: EscapeHatch) -> Result<bool, PlatformError> {
        match hatch {
            EscapeHatch::None => Ok(false),
            EscapeHatch::HoldBack => {
                if std::env::var("GREENLIGHT_ESCAPE_HATCH").as_deref() == Ok("1") {
                    return Ok(true);
                }
                if self.cfg.escape_flag_paths.iter().any(|p| p.exists()) {
                    return Ok(true);
                }
                Ok(self.check_evdev_hold_back())
            }
        }
    }

    fn quiesce_storage(&mut self) -> Result<(), PlatformError> {
        use std::ffi::CString;

        // 1. Flush all dirty page-cache buffers globally (including CMUBOOT FAT32).
        unsafe {
            libc::sync();
        }

        // 2. Canonicalize (if present) and normalize target mountpoint.
        let resolved_mount = fs::canonicalize(&self.cfg.quiesce_mount_path)
            .unwrap_or_else(|_| self.cfg.quiesce_mount_path.clone());
        let raw_target = resolved_mount.to_str().ok_or_else(|| {
            PlatformError::StorageQuiesce("non-UTF-8 quiesce mount path".to_string())
        })?;
        let target_str = normalize_mount_path(raw_target);

        let known_state = read_bounded_to_string(&self.cfg.proc_mounts_path, 1024 * 1024)
            .ok()
            .map(|contents| parse_proc_mounts_state(&contents, &target_str));

        match known_state {
            Some(MountState::NotMounted) | Some(MountState::MountedReadOnly) => {
                self.quiesced_rw_to_ro = false;
                self.quiesced_target = None;
                return Ok(());
            }
            Some(MountState::MountedReadWrite) | None => {}
        }

        let c_target = CString::new(target_str.as_str()).map_err(|_| {
            PlatformError::StorageQuiesce("interior NUL in quiesce mount path".to_string())
        })?;

        let rc = unsafe {
            libc::mount(
                std::ptr::null(),
                c_target.as_ptr(),
                std::ptr::null(),
                libc::MS_REMOUNT | libc::MS_RDONLY,
                std::ptr::null(),
            )
        };
        if rc != 0 {
            let err = std::io::Error::last_os_error();
            // Only ignore ENOENT/EINVAL if /proc/mounts was unavailable and target isn't mounted.
            if known_state.is_none()
                && matches!(err.raw_os_error(), Some(libc::ENOENT) | Some(libc::EINVAL))
            {
                return Ok(());
            }
            return Err(PlatformError::StorageQuiesce(format!(
                "remount RO failed for {target_str}: {err}"
            )));
        }

        self.quiesced_rw_to_ro = true;
        self.quiesced_target = Some(target_str);

        // 3. Final sync after read-only remount.
        unsafe {
            libc::sync();
        }
        Ok(())
    }

    fn restore_storage(&mut self) -> Result<(), PlatformError> {
        use std::ffi::CString;

        if !self.quiesced_rw_to_ro {
            return Ok(());
        }
        self.quiesced_rw_to_ro = false;
        let Some(target_str) = self.quiesced_target.take() else {
            return Ok(());
        };
        let c_target = CString::new(target_str.as_str()).map_err(|_| {
            PlatformError::StorageQuiesce("interior NUL in restore mount path".to_string())
        })?;
        let rc = unsafe {
            libc::mount(
                std::ptr::null(),
                c_target.as_ptr(),
                std::ptr::null(),
                libc::MS_REMOUNT,
                std::ptr::null(),
            )
        };
        if rc != 0 {
            let err = std::io::Error::last_os_error();
            return Err(PlatformError::StorageQuiesce(format!(
                "remount RW restore failed for {target_str}: {err}"
            )));
        }
        Ok(())
    }

    fn stage_kernel_to_ram(&mut self, req: &StageRequest<'_>) -> Result<StagedSummary, PlatformError> {
        let (mut kfile, _) = open_contained_file(req.boot_dir, PayloadKind::Kernel, req.kernel_rel)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;
        let (mut dfile, _) = open_contained_file(req.boot_dir, PayloadKind::Dtb, req.dtb_rel)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;

        let plan = plan_staged_payload(&mut kfile, &mut dfile)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;

        let mut mapped = MappedDevMem::open_and_map(
            &self.cfg.dev_mem_path,
            self.cfg.dev_mem_phys_offset,
            plan.map_bytes,
        )?;
        self.staged_in_ram = true;

        let summary = stage_verified_files_into_region(
            &mut kfile,
            req.kernel_sha256,
            &mut dfile,
            req.dtb_sha256,
            &plan,
            &mut mapped,
        )
        .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;

        Ok(summary)
    }

    fn clear_staged_kernel(&mut self) -> Result<(), PlatformError> {
        if !self.staged_in_ram {
            return Ok(());
        }
        self.staged_in_ram = false;
        let hdr_map_bytes = HDR_OFF + 4096;
        let mut mapped = MappedDevMem::open_and_map(
            &self.cfg.dev_mem_path,
            self.cfg.dev_mem_phys_offset,
            hdr_map_bytes,
        )?;
        clear_handoff_header(&mut mapped);
        Ok(())
    }

    fn kexec_load_module(&mut self, req: &KexecRequest<'_>) -> Result<(), PlatformError> {
        use std::ffi::CString;

        if req.module_bytes.is_empty() {
            return Err(PlatformError::KexecFailed(
                "refusing to load empty kexec module".to_string(),
            ));
        }
        let c_params = CString::new(req.module_params).map_err(|_| {
            PlatformError::KexecFailed("module_params contains interior NUL".to_string())
        })?;

        // Use SYS_init_module (ARM EABI #128), NOT SYS_finit_module (added in Linux 3.8),
        // for full compatibility with stock Mazda Connect Linux 3.0.35!
        // Note: Mazda Gen-1 v1 `oc_kexec.ko` embeds `zImage+dtb` via `.incbin` and reads
        // bootargs from DTB `chosen/bootargs`; `req.module_params` forwards any CLI overrides.
        let rc = unsafe {
            libc::syscall(
                libc::SYS_init_module,
                req.module_bytes.as_ptr(),
                req.module_bytes.len() as libc::c_ulong,
                c_params.as_ptr(),
            )
        };
        if rc != 0 {
            let err = std::io::Error::last_os_error();
            return Err(PlatformError::KexecFailed(format!(
                "SYS_init_module({}) failed: {err}",
                req.module_path.display()
            )));
        }
        Ok(())
    }
}

/// Non-Linux host stub (macOS/desktop): allows `dry-run` testing against local files
/// while failing closed on missing explicit `--reverse-gpio` paths and live kexec.
#[cfg(not(target_os = "linux"))]
pub struct HostStubPlatform {
    cfg: PlatformConfig,
}

#[cfg(not(target_os = "linux"))]
impl HostStubPlatform {
    pub fn new(cfg: PlatformConfig) -> Self {
        Self { cfg }
    }
}

#[cfg(not(target_os = "linux"))]
impl ChainloadPlatform for HostStubPlatform {
    fn is_reverse_engaged(&mut self) -> Result<bool, PlatformError> {
        let explicit_override = self
            .cfg
            .explicit_reverse_polarity
            .then_some(self.cfg.reverse_active_low);
        for path in &self.cfg.reverse_gpio_paths {
            if path.exists() {
                let raw = read_bounded_to_string(path, 64).map_err(|e| {
                    PlatformError::ReverseProbe(format!("failed reading {}: {e}", path.display()))
                })?;
                let eff_active_low =
                    resolve_gpio_active_low(path, self.cfg.reverse_active_low, explicit_override)
                        .map_err(PlatformError::ReverseProbe)?;
                return parse_gpio_value(&raw, eff_active_low).map_err(|e| {
                    PlatformError::ReverseProbe(format!("{}: {e}", path.display()))
                });
            }
        }
        if self.cfg.explicit_reverse_gpio {
            let tried: Vec<String> = self
                .cfg
                .reverse_gpio_paths
                .iter()
                .map(|p| p.display().to_string())
                .collect();
            return Err(PlatformError::ReverseProbe(format!(
                "explicit Reverse GPIO path not found: {}",
                tried.join(", ")
            )));
        }
        Ok(false)
    }

    fn is_escape_hatch_triggered(&mut self, hatch: EscapeHatch) -> Result<bool, PlatformError> {
        match hatch {
            EscapeHatch::None => Ok(false),
            EscapeHatch::HoldBack => {
                if std::env::var("GREENLIGHT_ESCAPE_HATCH").as_deref() == Ok("1") {
                    return Ok(true);
                }
                Ok(self.cfg.escape_flag_paths.iter().any(|p| p.exists()))
            }
        }
    }

    fn quiesce_storage(&mut self) -> Result<(), PlatformError> {
        Err(PlatformError::UnsupportedHost(
            "storage quiesce (MS_REMOUNT|MS_RDONLY) requires Linux".to_string(),
        ))
    }

    fn restore_storage(&mut self) -> Result<(), PlatformError> {
        Ok(())
    }

    fn stage_kernel_to_ram(&mut self, _req: &StageRequest<'_>) -> Result<StagedSummary, PlatformError> {
        Err(PlatformError::UnsupportedHost(
            "DDR3 /dev/mem staging requires Linux ARMv7".to_string(),
        ))
    }

    fn clear_staged_kernel(&mut self) -> Result<(), PlatformError> {
        Ok(())
    }

    fn kexec_load_module(&mut self, _req: &KexecRequest<'_>) -> Result<(), PlatformError> {
        Err(PlatformError::UnsupportedHost(
            "SYS_init_module kexec handoff requires Linux ARMv7".to_string(),
        ))
    }
}

/// Construct the native platform implementation for the current OS.
pub fn native_platform(cfg: PlatformConfig) -> Box<dyn ChainloadPlatform> {
    #[cfg(target_os = "linux")]
    {
        Box::new(LinuxPlatform::new(cfg))
    }
    #[cfg(not(target_os = "linux"))]
    {
        Box::new(HostStubPlatform::new(cfg))
    }
}

/// Recorded platform call events for deterministic ordering assertions in tests.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlatformEvent {
    CheckReverse,
    CheckEscapeHatch(EscapeHatch),
    QuiesceStorage,
    RestoreStorage,
    StageKernelToRam {
        payload_bytes: usize,
        fnv1a: u32,
    },
    ClearStagedKernel,
    KexecLoadModule {
        module_len: usize,
        module_sha256: Digest,
    },
}

/// Deterministic mock implementation of [`ChainloadPlatform`] for exhaustive testing.
#[derive(Debug)]
pub struct MockPlatform {
    /// Optional per-call queue for `is_reverse_engaged()` (pops front each call; falls back to `reverse_result`).
    pub reverse_sequence: VecDeque<Result<bool, PlatformError>>,
    pub reverse_result: Result<bool, PlatformError>,
    pub escape_sequence: VecDeque<Result<bool, PlatformError>>,
    pub escape_result: Result<bool, PlatformError>,
    pub quiesce_result: Result<(), PlatformError>,
    pub restore_result: Result<(), PlatformError>,
    /// Optional forced error/override for `stage_kernel_to_ram()`. When `None`, runs the real
    /// streaming stager against `mock_ddr3` so tests inspect exact DDR3 words & `GLKX` header!
    pub stage_result: Option<Result<StagedSummary, PlatformError>>,
    /// Optional word index inside staged payload to flip during DDR3 readback (simulates RAM fault).
    pub inject_stage_readback_flip_word: Option<usize>,
    /// Populated by `stage_kernel_to_ram()` with exact `[PHYS_TRAMP..]` words (including `0x37ff1000` hdr).
    pub mock_ddr3: Option<MockStagingRegion>,
    pub kexec_result: Result<(), PlatformError>,
    /// Optional boot dir whose `cmu-boot.state` is snapshotted right at quiesce & kexec!
    pub inspect_boot_dir: Option<PathBuf>,
    pub events: Vec<PlatformEvent>,
    pub state_snapshot_at_quiesce: Option<String>,
    pub state_snapshot_at_kexec: Option<String>,
    pub last_kexec_bytes: Option<Vec<u8>>,
    pub last_kexec_cmdline: Option<String>,
    pub last_kexec_params: Option<String>,
}

impl Default for MockPlatform {
    fn default() -> Self {
        Self {
            reverse_sequence: VecDeque::new(),
            reverse_result: Ok(false),
            escape_sequence: VecDeque::new(),
            escape_result: Ok(false),
            quiesce_result: Ok(()),
            restore_result: Ok(()),
            stage_result: None,
            inject_stage_readback_flip_word: None,
            mock_ddr3: None,
            kexec_result: Ok(()),
            inspect_boot_dir: None,
            events: Vec::new(),
            state_snapshot_at_quiesce: None,
            state_snapshot_at_kexec: None,
            last_kexec_bytes: None,
            last_kexec_cmdline: None,
            last_kexec_params: None,
        }
    }
}

impl MockPlatform {
    pub fn with_state_inspection(boot_dir: &Path) -> Self {
        Self {
            inspect_boot_dir: Some(boot_dir.to_path_buf()),
            ..Self::default()
        }
    }
}

impl ChainloadPlatform for MockPlatform {
    fn is_reverse_engaged(&mut self) -> Result<bool, PlatformError> {
        self.events.push(PlatformEvent::CheckReverse);
        if let Some(next) = self.reverse_sequence.pop_front() {
            return next;
        }
        self.reverse_result.clone()
    }

    fn is_escape_hatch_triggered(&mut self, hatch: EscapeHatch) -> Result<bool, PlatformError> {
        self.events.push(PlatformEvent::CheckEscapeHatch(hatch));
        if let Some(next) = self.escape_sequence.pop_front() {
            return next;
        }
        self.escape_result.clone()
    }

    fn quiesce_storage(&mut self) -> Result<(), PlatformError> {
        self.events.push(PlatformEvent::QuiesceStorage);
        if let Some(ref dir) = self.inspect_boot_dir {
            self.state_snapshot_at_quiesce = fs::read_to_string(state_file_path(dir)).ok();
        }
        self.quiesce_result.clone()
    }

    fn restore_storage(&mut self) -> Result<(), PlatformError> {
        self.events.push(PlatformEvent::RestoreStorage);
        self.restore_result.clone()
    }

    fn stage_kernel_to_ram(&mut self, req: &StageRequest<'_>) -> Result<StagedSummary, PlatformError> {
        if let Some(ref forced) = self.stage_result {
            let res = forced.clone();
            if let Ok(summary) = res {
                self.events.push(PlatformEvent::StageKernelToRam {
                    payload_bytes: summary.payload_bytes,
                    fnv1a: summary.fnv1a,
                });
            }
            return res;
        }
        let (mut kfile, _) = open_contained_file(req.boot_dir, PayloadKind::Kernel, req.kernel_rel)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;
        let (mut dfile, _) = open_contained_file(req.boot_dir, PayloadKind::Dtb, req.dtb_rel)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;
        let plan = plan_staged_payload(&mut kfile, &mut dfile)
            .map_err(|e| PlatformError::KernelStaging(e.to_string()))?;

        let mut region = MockStagingRegion::for_payload_bytes(plan.payload_bytes);
        region.inject_readback_flip_payload_word = self.inject_stage_readback_flip_word;
        let res = stage_verified_files_into_region(
            &mut kfile,
            req.kernel_sha256,
            &mut dfile,
            req.dtb_sha256,
            &plan,
            &mut region,
        );
        self.mock_ddr3 = Some(region);
        let summary = res.map_err(|e| PlatformError::KernelStaging(e.to_string()))?;
        self.events.push(PlatformEvent::StageKernelToRam {
            payload_bytes: summary.payload_bytes,
            fnv1a: summary.fnv1a,
        });
        Ok(summary)
    }

    fn clear_staged_kernel(&mut self) -> Result<(), PlatformError> {
        self.events.push(PlatformEvent::ClearStagedKernel);
        if let Some(ref mut region) = self.mock_ddr3 {
            clear_handoff_header(region);
        }
        Ok(())
    }

    fn kexec_load_module(&mut self, req: &KexecRequest<'_>) -> Result<(), PlatformError> {
        let digest = Sha256::hash_bytes(req.module_bytes);
        self.events.push(PlatformEvent::KexecLoadModule {
            module_len: req.module_bytes.len(),
            module_sha256: digest,
        });
        if let Some(ref dir) = self.inspect_boot_dir {
            self.state_snapshot_at_kexec = fs::read_to_string(state_file_path(dir)).ok();
        }
        self.last_kexec_bytes = Some(req.module_bytes.to_vec());
        self.last_kexec_cmdline = req.cmdline.map(str::to_string);
        self.last_kexec_params = Some(req.module_params.to_string());
        self.kexec_result.clone()
    }
}
