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

use crate::manifest::EscapeHatch;
use crate::sha256::{Digest, Sha256};
use crate::state::state_file_path;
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
/// Note on Mazda Gen-1 v1 embedded-payload `oc_kexec.ko`:
/// The current freestanding ARMv7 soft-kexec module embeds the appended `zImage+dtb`
/// via `.incbin` and reads kernel bootargs from the DTB `chosen/bootargs` node; only
/// `module_bytes` and `module_params` are passed to `SYS_init_module`. The remaining
/// fields (`kernel_path`, `dtb_path`, `initramfs_path`, `cmdline`) are verified and
/// forwarded here for future non-embedded trampolines and audit logging.
#[derive(Debug)]
pub struct KexecRequest<'a> {
    /// Exact verified bytes of `oc_kexec.ko` (zero-TOCTOU).
    pub module_bytes: &'a [u8],
    pub module_path: &'a Path,
    pub kernel_path: &'a Path,
    pub dtb_path: &'a Path,
    pub initramfs_path: &'a Path,
    pub cmdline: Option<&'a str>,
    pub module_params: &'a str,
}

/// Errors produced by hardware interlock checks, storage quiesce, or `SYS_init_module`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlatformError {
    ReverseProbe(String),
    EscapeProbe(String),
    StorageQuiesce(String),
    KexecFailed(String),
    UnsupportedHost(String),
}

impl fmt::Display for PlatformError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ReverseProbe(s) => write!(f, "reverse GPIO probe failed: {s}"),
            Self::EscapeProbe(s) => write!(f, "escape hatch probe failed: {s}"),
            Self::StorageQuiesce(s) => write!(f, "storage quiesce failed: {s}"),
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
    /// Polarity of Reverse GPIO.
    ///
    /// Defaults to `true` (active-low: `'0'` = Reverse engaged, `'1'` = not in Reverse),
    /// matching real-silicon Mazda Gen-1 `74.00.324A NA` Linux 3.0.35 where
    /// `/sys/class/gpio/Reverse/value` reads `1` at rest in Park.
    pub reverse_active_low: bool,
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
            escape_flag_paths: vec![
                PathBuf::from("/tmp/greenlight-escape-hatch"),
                PathBuf::from("/run/greenlight-escape-hatch"),
            ],
            input_dev_dir: PathBuf::from("/dev/input"),
            escape_keycodes: vec![158, 14, 1], // KEY_BACK, KEY_BACKSPACE, KEY_ESC
            quiesce_mount_path: PathBuf::from("/tmp/mnt/data_persist"),
            proc_mounts_path: PathBuf::from("/proc/mounts"),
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

/// Real Linux platform implementation (ARMv7 Linux 3.0.35 carrier & mainline Linux 7).
#[cfg(target_os = "linux")]
pub struct LinuxPlatform {
    cfg: PlatformConfig,
    /// Tracks whether `quiesce_storage()` actually remounted `quiesce_mount_path` from RW -> RO.
    quiesced_rw_to_ro: bool,
    /// Normalized mountpoint saved when `quiesced_rw_to_ro == true` for rollback in `restore_storage`.
    quiesced_target: Option<String>,
}

#[cfg(target_os = "linux")]
impl LinuxPlatform {
    pub fn new(cfg: PlatformConfig) -> Self {
        Self {
            cfg,
            quiesced_rw_to_ro: false,
            quiesced_target: None,
        }
    }

    fn read_reverse_gpio(&self) -> Result<bool, PlatformError> {
        // 1. Try existing candidate paths first without mutating sysfs.
        for path in &self.cfg.reverse_gpio_paths {
            if path.exists() {
                let raw = read_bounded_to_string(path, 64).map_err(|e| {
                    PlatformError::ReverseProbe(format!("failed reading {}: {e}", path.display()))
                })?;
                return parse_gpio_value(&raw, self.cfg.reverse_active_low).map_err(|e| {
                    PlatformError::ReverseProbe(format!("{}: {e}", path.display()))
                });
            }
        }

        // 2. Fallback: temporarily export GPIO 43 (DI_VIP_SHIFTR), read it, and ALWAYS
        //    unexport it afterward so stock Mazda `cmu_io`/`vim_app` never hits `-EBUSY`!
        if let Some(gpio_num) = self.cfg.reverse_gpio_export_num {
            let export_path = Path::new("/sys/class/gpio/export");
            let unexport_path = Path::new("/sys/class/gpio/unexport");
            let fallback = PathBuf::from(format!("/sys/class/gpio/gpio{gpio_num}/value"));
            if export_path.exists() && !fallback.exists() && fs::write(export_path, format!("{gpio_num}\n")).is_ok() {
                let result = if fallback.exists() {
                    read_bounded_to_string(&fallback, 64)
                        .map_err(|e| {
                            PlatformError::ReverseProbe(format!(
                                "failed reading exported {}: {e}",
                                fallback.display()
                            ))
                        })
                        .and_then(|raw| {
                            parse_gpio_value(&raw, self.cfg.reverse_active_low).map_err(|e| {
                                PlatformError::ReverseProbe(format!("{}: {e}", fallback.display()))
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
        for path in &self.cfg.reverse_gpio_paths {
            if path.exists() {
                let raw = read_bounded_to_string(path, 64).map_err(|e| {
                    PlatformError::ReverseProbe(format!("failed reading {}: {e}", path.display()))
                })?;
                return parse_gpio_value(&raw, self.cfg.reverse_active_low).map_err(|e| {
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
