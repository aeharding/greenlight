//! Zero-brick removable SD/USB storage discovery, internal-flash guard, and
//! testable OS storage platform (`StoragePlatform`).
//!
//! Enforces Greenlight OS's non-negotiable hardware safety rule:
//! - NEVER write to internal NOR (`ecspi1`/`2008000`), NAND (`gpmi`/`00112000`/`mtd*`/`ubi*`/`ffx*`),
//!   eMMC (`usdhc3`/`2198000.mmc`), or eFuses (`ocotp`/`21bc000`).
//! - Prefer removable SD/USB `p4` Data partition (`sda4` / `sdb4`, `ext4` `noatime,sync`
//!   per `docs/boot-spec.md`), falling back cleanly to mounted removable USB storage or
//!   pure `InMemory` mode on bench/simulator hosts.

use std::fmt;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

/// Preferred mountpoint for the `p4` Data partition (`docs/boot-spec.md`).
pub const DEFAULT_DATA_MOUNT: &str = "/mnt/data";

/// Subdirectory inside a shared removable mount (e.g., `/mnt/usb`) holding persistent data.
pub const DATA_SUBDIR_NAME: &str = "greenlight-data";

/// Policy controlling which storage backends are permitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StoragePolicy {
    /// Production CMU mode: ONLY verified removable SD/USB block devices are allowed.
    /// Internal flash/eMMC/NAND/NOR and volatile tmpfs are rejected (falling back to InMemory).
    RemovableOnly,
    /// Desktop / integration test mode: allow writing to an explicitly configured directory
    /// without Linux `/proc/mounts` removable-block verification.
    ExplicitDirectory,
}

/// Active storage mode reported by the persistence manager.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StorageMode {
    /// Persisting to a verified directory (removable SD/USB on CMU, or explicit test dir).
    Persistent {
        data_dir: PathBuf,
        mount_point: Option<PathBuf>,
        backing_device: Option<String>,
        fstype: Option<String>,
    },
    /// Running purely in RAM (no safe removable storage mounted, or bench/simulator mode).
    InMemory { reason: String },
}

impl StorageMode {
    pub fn is_persistent(&self) -> bool {
        matches!(self, Self::Persistent { .. })
    }

    pub fn data_dir(&self) -> Option<&Path> {
        match self {
            Self::Persistent { data_dir, .. } => Some(data_dir.as_path()),
            Self::InMemory { .. } => None,
        }
    }

    pub fn mount_point(&self) -> Option<&Path> {
        match self {
            Self::Persistent { mount_point, .. } => mount_point.as_deref(),
            Self::InMemory { .. } => None,
        }
    }
}

/// Safety classification of a backing block device or filesystem.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeviceSafety {
    /// Verified removable USB/SD block device safe for Greenlight persistence.
    SafeRemovable,
    /// Internal CMU flash (NOR/NAND/eMMC/MTD/UBI/FlashFX/OCOTP) — STRICTLY FORBIDDEN!
    ForbiddenInternalFlash(String),
    /// Volatile RAM/pseudo filesystem (`tmpfs`, `ramfs`, `rootfs`, `squashfs`, `overlay`).
    VolatileRam(String),
    /// Cannot prove device is removable — fail closed under `StoragePolicy::RemovableOnly`.
    Unverified(String),
}

/// Parsed line from `/proc/mounts`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MountEntry {
    pub device: String,
    pub mount_point: PathBuf,
    pub fstype: String,
    pub read_only: bool,
}

/// Metadata read from `/sys/block/<base>`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SysBlockInfo {
    pub removable: Option<bool>,
    pub sysfs_target: Option<String>,
}

/// Storage / mount / quiesce errors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StorageError {
    ForbiddenDevice(String),
    MountFailed(String),
    SyncFailed(String),
    RemountFailed(String),
    Io(String),
}

impl fmt::Display for StorageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ForbiddenDevice(s) => write!(f, "forbidden internal/unsafe device: {s}"),
            Self::MountFailed(s) => write!(f, "mount failed: {s}"),
            Self::SyncFailed(s) => write!(f, "filesystem sync failed: {s}"),
            Self::RemountFailed(s) => write!(f, "remount failed: {s}"),
            Self::Io(s) => write!(f, "storage I/O error: {s}"),
        }
    }
}

impl std::error::Error for StorageError {}

/// Testable OS abstraction for mount discovery, `/sys/block` inspection, `syncfs`, and remounting.
pub trait StoragePlatform: Send {
    fn read_proc_mounts(&self) -> io::Result<String>;
    fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo;
    fn device_exists(&self, dev_path: &Path) -> bool;
    fn mount_removable(
        &mut self,
        dev_path: &Path,
        mount_point: &Path,
        fstype: &str,
    ) -> Result<(), StorageError>;
    fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError>;
    fn remount_read_only(&mut self, mount_point: &Path) -> Result<(), StorageError>;
    fn remount_read_write(&mut self, mount_point: &Path) -> Result<(), StorageError>;
}

/// Parse `/proc/mounts` contents into structured entries (unescaping `\040` spaces).
pub fn parse_proc_mounts(content: &str) -> Vec<MountEntry> {
    let mut out = Vec::new();
    for line in content.lines() {
        let mut fields = line.split_whitespace();
        let Some(dev) = fields.next() else { continue };
        let Some(mp) = fields.next() else { continue };
        let Some(fs) = fields.next() else { continue };
        let Some(opts) = fields.next() else { continue };
        let read_only = opts.split(',').any(|o| o == "ro");
        out.push(MountEntry {
            device: unescape_mount_field(dev),
            mount_point: PathBuf::from(unescape_mount_field(mp)),
            fstype: fs.to_string(),
            read_only,
        });
    }
    out
}

fn unescape_mount_field(s: &str) -> String {
    s.replace("\\040", " ")
        .replace("\\011", "\t")
        .replace("\\134", "\\")
}

/// Find the active mount entry owning `path` (deepest mountpoint wins; later shadowed entry wins).
pub fn find_mount_for_path<'a>(mounts: &'a [MountEntry], path: &Path) -> Option<&'a MountEntry> {
    let mut best: Option<(usize, &'a MountEntry)> = None;
    for m in mounts {
        if path == m.mount_point || path.starts_with(&m.mount_point) {
            let depth = m.mount_point.components().count();
            match best {
                Some((best_depth, _)) if depth < best_depth => {}
                _ => best = Some((depth, m)),
            }
        }
    }
    best.map(|(_, entry)| entry)
}

/// Derive the Linux `/sys/block/<base>` device name from `/dev/sda4`, `/dev/mmcblk0p4`, etc.
pub fn base_block_device(device: &str) -> Option<String> {
    let name = device.strip_prefix("/dev/").unwrap_or(device);
    if name.is_empty() || name.contains('/') {
        return None;
    }
    if name.starts_with("mmcblk") || name.starts_with("nvme") {
        // e.g. mmcblk0p4 -> mmcblk0
        if let Some(pos) = name.rfind('p') {
            let suffix = &name[pos + 1..];
            if !suffix.is_empty() && suffix.bytes().all(|b| b.is_ascii_digit()) {
                return Some(name[..pos].to_string());
            }
        }
        return Some(name.to_string());
    }
    let trimmed = name.trim_end_matches(|c: char| c.is_ascii_digit());
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

/// Strictly classify whether `(device, fstype, sys_info)` is safe removable storage.
///
/// Enforces Mazda Gen-1 zero-brick locks: internal NOR (`ecspi1`), NAND (`gpmi`/`mtd`/`ubi`/`ffx`),
/// eMMC (`usdhc3`/`2198000.mmc`), and eFuses (`ocotp`) are unconditionally forbidden.
pub fn classify_device(device: &str, fstype: &str, sys: &SysBlockInfo) -> DeviceSafety {
    let fs_lower = fstype.to_ascii_lowercase();
    if matches!(
        fs_lower.as_str(),
        "tmpfs"
            | "ramfs"
            | "rootfs"
            | "devtmpfs"
            | "proc"
            | "sysfs"
            | "debugfs"
            | "overlay"
            | "squashfs"
            | "cgroup"
            | "cgroup2"
    ) || matches!(device, "none" | "tmpfs" | "rootfs" | "ramfs" | "devtmpfs")
    {
        return DeviceSafety::VolatileRam(format!("{device} ({fstype})"));
    }

    let dev_name = device.strip_prefix("/dev/").unwrap_or(device);
    let dev_lower = dev_name.to_ascii_lowercase();

    // Hard blocklist for internal flash, MTD, NAND, UBI, FlashFX, eMMC boot/RPMB partitions.
    for forbidden in ["mtd", "ubi", "ffx", "loop", "zram", "ram"] {
        if dev_lower.starts_with(forbidden) {
            return DeviceSafety::ForbiddenInternalFlash(format!(
                "device `{device}` matches internal/forbidden class `{forbidden}*`"
            ));
        }
    }
    if dev_lower.contains("boot0") || dev_lower.contains("boot1") || dev_lower.contains("rpmb") {
        return DeviceSafety::ForbiddenInternalFlash(format!(
            "device `{device}` is an eMMC hardware boot/RPMB partition"
        ));
    }

    // Hard blocklist on sysfs controller paths matching Mazda Gen-1 internal flash controllers.
    if let Some(ref target) = sys.sysfs_target {
        let t_low = target.to_ascii_lowercase();
        for forbidden_ctrl in [
            "2198000", // i.MX6 usdhc3 internal MMC04G eMMC
            "usdhc3",
            "00112000", // i.MX6 gpmi NAND
            "gpmi",
            "2008000", // i.MX6 ecspi1 NOR flash
            "ecspi1",
            "21bc000", // i.MX6 ocotp eFuses
            "ocotp",
        ] {
            if t_low.contains(forbidden_ctrl) {
                return DeviceSafety::ForbiddenInternalFlash(format!(
                    "device `{device}` resolves to forbidden internal controller ({target})"
                ));
            }
        }
    }

    let is_usb_bus = sys
        .sysfs_target
        .as_deref()
        .map(|s| s.to_ascii_lowercase().contains("/usb"))
        .unwrap_or(false);

    // Removable USB mass-storage / USB SD card reader (Mazda Gen-1 usbh1 0424:4040 -> /dev/sd*).
    if dev_lower.starts_with("sd") {
        if sys.removable == Some(true) || is_usb_bus {
            return DeviceSafety::SafeRemovable;
        }
        return DeviceSafety::Unverified(format!(
            "SCSI device `{device}` is neither flagged removable nor on a USB bus"
        ));
    }

    // External SD card on mmcblk (only if explicitly removable AND not internal usdhc3/eMMC).
    if dev_lower.starts_with("mmcblk") {
        if sys.removable == Some(true) {
            return DeviceSafety::SafeRemovable;
        }
        return DeviceSafety::ForbiddenInternalFlash(format!(
            "non-removable MMC device `{device}` treated as internal eMMC"
        ));
    }

    DeviceSafety::Unverified(format!("unrecognized device `{device}` ({fstype})"))
}

/// Configuration for automatic removable data partition discovery.
#[derive(Debug, Clone)]
pub struct DiscoveryConfig {
    pub policy: StoragePolicy,
    /// Optional explicit directory (e.g. from `--data-dir` or `GREENLIGHT_DATA_DIR`).
    pub explicit_dir: Option<PathBuf>,
    /// Existing mountpoints checked in priority order under `RemovableOnly`.
    pub candidate_mounts: Vec<PathBuf>,
    /// Unmounted removable device names tried in priority order (`p4` Data first!).
    pub candidate_devices: Vec<String>,
    /// Target mountpoint when auto-mounting an unmounted removable partition.
    pub auto_mount_target: PathBuf,
    /// Whether to attempt mounting an unmounted removable partition.
    pub allow_auto_mount: bool,
}

impl Default for DiscoveryConfig {
    fn default() -> Self {
        Self {
            policy: StoragePolicy::RemovableOnly,
            explicit_dir: None,
            candidate_mounts: vec![
                PathBuf::from(DEFAULT_DATA_MOUNT),
                PathBuf::from("/mnt/greenlight-data"),
                PathBuf::from("/mnt/usb"),
            ],
            // Prefer docs/boot-spec.md p4 Data partition first, then USB flash drives.
            candidate_devices: vec![
                "sda4".to_string(),
                "sdb4".to_string(),
                "sda1".to_string(),
                "sdb1".to_string(),
                "sda".to_string(),
                "sdb".to_string(),
            ],
            auto_mount_target: PathBuf::from(DEFAULT_DATA_MOUNT),
            allow_auto_mount: true,
        }
    }
}

/// Verify whether `dir` resides on a safe writable removable device according to `/proc/mounts`.
pub fn verify_removable_dir(
    dir: &Path,
    platform: &dyn StoragePlatform,
) -> Result<MountEntry, StorageError> {
    let raw_mounts = platform
        .read_proc_mounts()
        .map_err(|e| StorageError::Io(format!("failed reading /proc/mounts: {e}")))?;
    let mounts = parse_proc_mounts(&raw_mounts);
    let canon = fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
    let Some(entry) = find_mount_for_path(&mounts, &canon) else {
        return Err(StorageError::ForbiddenDevice(format!(
            "no mount entry found for {}",
            canon.display()
        )));
    };
    let sys = base_block_device(&entry.device)
        .map(|b| platform.inspect_sys_block(&b))
        .unwrap_or_default();
    match classify_device(&entry.device, &entry.fstype, &sys) {
        DeviceSafety::SafeRemovable => {
            if entry.read_only {
                return Err(StorageError::MountFailed(format!(
                    "{} ({}) is mounted read-only",
                    entry.mount_point.display(),
                    entry.device
                )));
            }
            Ok(entry.clone())
        }
        DeviceSafety::ForbiddenInternalFlash(reason) => Err(StorageError::ForbiddenDevice(reason)),
        DeviceSafety::VolatileRam(reason) => Err(StorageError::ForbiddenDevice(format!(
            "volatile RAM filesystem rejected for persistence: {reason}"
        ))),
        DeviceSafety::Unverified(reason) => Err(StorageError::ForbiddenDevice(reason)),
    }
}

/// Discover and validate the active storage backend (gracefully falling back to `InMemory`).
pub fn discover_storage(
    cfg: &DiscoveryConfig,
    platform: &mut dyn StoragePlatform,
) -> StorageMode {
    if let Some(ref explicit) = cfg.explicit_dir {
        match cfg.policy {
            StoragePolicy::ExplicitDirectory => {
                if fs::create_dir_all(explicit).is_ok() && probe_writable(explicit) {
                    return StorageMode::Persistent {
                        data_dir: explicit.clone(),
                        mount_point: None,
                        backing_device: Some("explicit-dir".to_string()),
                        fstype: None,
                    };
                }
                return StorageMode::InMemory {
                    reason: format!("explicit directory {} is not writable", explicit.display()),
                };
            }
            StoragePolicy::RemovableOnly => {
                match verify_removable_dir(explicit, platform) {
                    Ok(entry) => {
                        if fs::create_dir_all(explicit).is_ok() && probe_writable(explicit) {
                            return StorageMode::Persistent {
                                data_dir: explicit.clone(),
                                mount_point: Some(entry.mount_point),
                                backing_device: Some(entry.device),
                                fstype: Some(entry.fstype),
                            };
                        }
                        return StorageMode::InMemory {
                            reason: format!(
                                "removable directory {} is not writable",
                                explicit.display()
                            ),
                        };
                    }
                    Err(e) => {
                        return StorageMode::InMemory {
                            reason: format!(
                                "explicit path {} rejected by zero-brick guard: {e}",
                                explicit.display()
                            ),
                        };
                    }
                }
            }
        }
    }

    // Check already-mounted removable candidates first.
    let raw_mounts = match platform.read_proc_mounts() {
        Ok(s) => s,
        Err(e) => {
            return StorageMode::InMemory {
                reason: format!("cannot inspect /proc/mounts ({e}); using in-memory fallback"),
            };
        }
    };
    let mounts = parse_proc_mounts(&raw_mounts);

    for mp in &cfg.candidate_mounts {
        let Some(entry) = find_mount_for_path(&mounts, mp) else {
            continue;
        };
        if entry.mount_point != *mp || entry.read_only {
            continue;
        }
        let sys = base_block_device(&entry.device)
            .map(|b| platform.inspect_sys_block(&b))
            .unwrap_or_default();
        if classify_device(&entry.device, &entry.fstype, &sys) != DeviceSafety::SafeRemovable {
            continue;
        }
        let data_dir = mp.join(DATA_SUBDIR_NAME);
        if fs::create_dir_all(&data_dir).is_ok() && probe_writable(&data_dir) {
            return StorageMode::Persistent {
                data_dir,
                mount_point: Some(entry.mount_point.clone()),
                backing_device: Some(entry.device.clone()),
                fstype: Some(entry.fstype.clone()),
            };
        }
    }

    // Optionally mount an unmounted removable partition (`p4` Data preferred).
    if cfg.allow_auto_mount {
        for dev in &cfg.candidate_devices {
            let dev_path = PathBuf::from(format!("/dev/{dev}"));
            if !platform.device_exists(&dev_path) {
                continue;
            }
            let dev_str = dev_path.to_string_lossy().to_string();
            let sys = base_block_device(&dev_str)
                .map(|b| platform.inspect_sys_block(&b))
                .unwrap_or_default();
            if classify_device(&dev_str, "ext4", &sys) != DeviceSafety::SafeRemovable {
                continue;
            }
            if fs::create_dir_all(&cfg.auto_mount_target).is_err() {
                continue;
            }
            for fstype in ["ext4", "vfat"] {
                if platform
                    .mount_removable(&dev_path, &cfg.auto_mount_target, fstype)
                    .is_ok()
                {
                    let data_dir = cfg.auto_mount_target.join(DATA_SUBDIR_NAME);
                    if fs::create_dir_all(&data_dir).is_ok() && probe_writable(&data_dir) {
                        return StorageMode::Persistent {
                            data_dir,
                            mount_point: Some(cfg.auto_mount_target.clone()),
                            backing_device: Some(dev_str),
                            fstype: Some(fstype.to_string()),
                        };
                    }
                }
            }
        }
    }

    StorageMode::InMemory {
        reason: "no writable removable SD/USB data partition mounted".to_string(),
    }
}

fn probe_writable(dir: &Path) -> bool {
    let probe = dir.join(".gl_write_probe");
    if fs::File::create(&probe).is_ok() {
        let _ = fs::remove_file(&probe);
        true
    } else {
        false
    }
}

// ── Real Linux Implementation ────────────────────────────────────────────────

#[cfg(target_os = "linux")]
#[derive(Debug, Default)]
pub struct LinuxStoragePlatform;

#[cfg(target_os = "linux")]
impl StoragePlatform for LinuxStoragePlatform {
    fn read_proc_mounts(&self) -> io::Result<String> {
        fs::read_to_string("/proc/mounts")
    }

    fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
        let rem_path = format!("/sys/block/{base_dev}/removable");
        let removable = fs::read_to_string(&rem_path)
            .ok()
            .and_then(|s| match s.trim() {
                "1" => Some(true),
                "0" => Some(false),
                _ => None,
            });
        let sysfs_target = fs::read_link(format!("/sys/block/{base_dev}"))
            .ok()
            .map(|p| p.to_string_lossy().to_string());
        SysBlockInfo {
            removable,
            sysfs_target,
        }
    }

    fn device_exists(&self, dev_path: &Path) -> bool {
        dev_path.exists()
    }

    fn mount_removable(
        &mut self,
        dev_path: &Path,
        mount_point: &Path,
        fstype: &str,
    ) -> Result<(), StorageError> {
        use std::ffi::CString;

        let c_dev = CString::new(dev_path.to_string_lossy().as_bytes())
            .map_err(|_| StorageError::MountFailed("NUL in device path".into()))?;
        let c_mp = CString::new(mount_point.to_string_lossy().as_bytes())
            .map_err(|_| StorageError::MountFailed("NUL in mountpoint".into()))?;
        let c_fs = CString::new(fstype)
            .map_err(|_| StorageError::MountFailed("NUL in fstype".into()))?;

        // Mount `noatime,sync` per docs/boot-spec.md p4 Data partition specification.
        let flags = libc::MS_NOATIME | libc::MS_SYNCHRONOUS;
        let rc = unsafe {
            libc::mount(
                c_dev.as_ptr(),
                c_mp.as_ptr(),
                c_fs.as_ptr(),
                flags,
                std::ptr::null(),
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            let err = io::Error::last_os_error();
            Err(StorageError::MountFailed(format!(
                "mount({}, {}, {fstype}) failed: {err}",
                dev_path.display(),
                mount_point.display()
            )))
        }
    }

    fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError> {
        use std::os::fd::AsRawFd;

        let f = fs::File::open(dir)
            .map_err(|e| StorageError::SyncFailed(format!("open {}: {e}", dir.display())))?;
        let rc = unsafe { libc::syncfs(f.as_raw_fd()) };
        if rc == 0 {
            Ok(())
        } else {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::ENOSYS) {
                unsafe {
                    libc::sync();
                }
                Ok(())
            } else {
                Err(StorageError::SyncFailed(format!(
                    "syncfs({}) failed: {err}",
                    dir.display()
                )))
            }
        }
    }

    fn remount_read_only(&mut self, mount_point: &Path) -> Result<(), StorageError> {
        remount_linux(mount_point, libc::MS_REMOUNT | libc::MS_RDONLY)
    }

    fn remount_read_write(&mut self, mount_point: &Path) -> Result<(), StorageError> {
        remount_linux(mount_point, libc::MS_REMOUNT)
    }
}

#[cfg(target_os = "linux")]
fn remount_linux(mount_point: &Path, flags: libc::c_ulong) -> Result<(), StorageError> {
    use std::ffi::CString;

    let c_mp = CString::new(mount_point.to_string_lossy().as_bytes())
        .map_err(|_| StorageError::RemountFailed("NUL in mountpoint".into()))?;
    let rc = unsafe {
        libc::mount(
            std::ptr::null(),
            c_mp.as_ptr(),
            std::ptr::null(),
            flags,
            std::ptr::null(),
        )
    };
    if rc == 0 {
        Ok(())
    } else {
        let err = io::Error::last_os_error();
        Err(StorageError::RemountFailed(format!(
            "remount({}) failed: {err}",
            mount_point.display()
        )))
    }
}

// ── Non-Linux Desktop/Host Stub ──────────────────────────────────────────────

#[cfg(not(target_os = "linux"))]
#[derive(Debug, Default)]
pub struct HostStoragePlatform;

#[cfg(not(target_os = "linux"))]
impl StoragePlatform for HostStoragePlatform {
    fn read_proc_mounts(&self) -> io::Result<String> {
        Err(io::Error::new(
            io::ErrorKind::NotFound,
            "/proc/mounts unavailable on non-Linux host",
        ))
    }

    fn inspect_sys_block(&self, _base_dev: &str) -> SysBlockInfo {
        SysBlockInfo::default()
    }

    fn device_exists(&self, _dev_path: &Path) -> bool {
        false
    }

    fn mount_removable(
        &mut self,
        _dev_path: &Path,
        _mount_point: &Path,
        _fstype: &str,
    ) -> Result<(), StorageError> {
        Err(StorageError::MountFailed(
            "auto-mounting requires Linux".to_string(),
        ))
    }

    fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError> {
        crate::integrity::fsync_dir(dir)
            .map_err(|e| StorageError::SyncFailed(format!("fsync {}: {e}", dir.display())))
    }

    fn remount_read_only(&mut self, _mount_point: &Path) -> Result<(), StorageError> {
        // Explicit directory mode on macOS has no mountpoint to remount; safe no-op.
        Ok(())
    }

    fn remount_read_write(&mut self, _mount_point: &Path) -> Result<(), StorageError> {
        Ok(())
    }
}

/// Construct the native `StoragePlatform` for the current OS.
pub fn native_storage_platform() -> Box<dyn StoragePlatform> {
    #[cfg(target_os = "linux")]
    {
        Box::new(LinuxStoragePlatform)
    }
    #[cfg(not(target_os = "linux"))]
    {
        Box::new(HostStoragePlatform)
    }
}

// ── Deterministic Mock for Unit & Integration Tests ──────────────────────────

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StorageOp {
    MountRemovable {
        dev: PathBuf,
        mount_point: PathBuf,
        fstype: String,
    },
    SyncFilesystem(PathBuf),
    RemountReadOnly(PathBuf),
    RemountReadWrite(PathBuf),
}

/// Deterministic mock platform for testing zero-brick device guards and ACC-OFF quiesce.
#[derive(Debug, Default)]
pub struct MockStoragePlatform {
    pub proc_mounts: String,
    pub sys_blocks: std::collections::BTreeMap<String, SysBlockInfo>,
    pub existing_devices: Vec<PathBuf>,
    pub mount_result: Option<Result<(), StorageError>>,
    pub sync_result: Option<Result<(), StorageError>>,
    pub remount_ro_result: Option<Result<(), StorageError>>,
    pub remount_rw_result: Option<Result<(), StorageError>>,
    pub ops: Vec<StorageOp>,
}

impl StoragePlatform for MockStoragePlatform {
    fn read_proc_mounts(&self) -> io::Result<String> {
        Ok(self.proc_mounts.clone())
    }

    fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
        self.sys_blocks.get(base_dev).cloned().unwrap_or_default()
    }

    fn device_exists(&self, dev_path: &Path) -> bool {
        self.existing_devices.iter().any(|p| p == dev_path)
    }

    fn mount_removable(
        &mut self,
        dev_path: &Path,
        mount_point: &Path,
        fstype: &str,
    ) -> Result<(), StorageError> {
        self.ops.push(StorageOp::MountRemovable {
            dev: dev_path.to_path_buf(),
            mount_point: mount_point.to_path_buf(),
            fstype: fstype.to_string(),
        });
        self.mount_result.clone().unwrap_or(Ok(()))
    }

    fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError> {
        self.ops.push(StorageOp::SyncFilesystem(dir.to_path_buf()));
        self.sync_result.clone().unwrap_or(Ok(()))
    }

    fn remount_read_only(&mut self, mount_point: &Path) -> Result<(), StorageError> {
        self.ops
            .push(StorageOp::RemountReadOnly(mount_point.to_path_buf()));
        self.remount_ro_result.clone().unwrap_or(Ok(()))
    }

    fn remount_read_write(&mut self, mount_point: &Path) -> Result<(), StorageError> {
        self.ops
            .push(StorageOp::RemountReadWrite(mount_point.to_path_buf()));
        self.remount_rw_result.clone().unwrap_or(Ok(()))
    }
}
