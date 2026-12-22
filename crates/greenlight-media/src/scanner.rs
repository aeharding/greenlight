//! Zero-Brick Removable USB Mass-Storage Scanner & Mount Watcher.
//!
//! Safety & Embedded CMU Invariants:
//! - Strictly rejects all internal flash / eMMC / NOR / NAND / UBI / pseudo-FS mounts
//!   (`/dev/mtd*`, `/dev/mmcblk*`, `/dev/ubi*`, `/dev/loop*`, `/dev/dm-*`, `jffs2`, `ubifs`, etc.).
//! - Only accepts removable SCSI/USB block devices (`/dev/sd[a-z][0-9]*`) mounted under an
//!   allowlisted mount prefix (`/mnt/usb*`, `/media`, `/run/media`) with removable filesystems.
//! - Defends against symlink escapes, FIFOs/device-node DoS, and cross-mount TOCTOU races using
//!   `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC` + `fstat` (`S_IFREG`) + `st_dev` verification on Unix.
//! - Strictly bounded traversal (`max_depth`, `max_dirs_visited`, `max_tracks`, `max_file_bytes`)
//!   with deterministic ordering for 1 GiB embedded RAM safety.

use crate::metadata::{AudioFormat, TrackMetadata, parse_metadata_from_reader};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read};
use std::path::{Component, Path, PathBuf};

#[cfg(unix)]
use std::ffi::CString;
#[cfg(unix)]
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
#[cfg(unix)]
use std::os::unix::ffi::OsStrExt;
#[cfg(unix)]
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};

/// Hard ceiling on `/proc/mounts` bytes read into memory (256 KiB).
pub const MAX_PROC_MOUNTS_BYTES: usize = 256 * 1024;
/// Maximum lines parsed from `/proc/mounts`.
pub const MAX_MOUNT_LINES: usize = 256;
/// Hard ceiling on directory recursion depth even if caller passes a larger value.
pub const MAX_DEPTH_HARD_CAP: usize = 16;
/// Hard ceiling on directory entries collected from any single directory (1 GiB CMU OOM guard).
pub const MAX_ENTRIES_PER_DIR: usize = 4_096;
/// Hard ceiling on total directories visited in a single scan.
pub const MAX_DIRS_HARD_CAP: usize = 4_096;
/// Hard ceiling on total tracks indexed in a single scan.
pub const MAX_TRACKS_HARD_CAP: usize = 10_000;
/// Hard ceiling on individual audio file size (2 GiB).
pub const MAX_FILE_BYTES_HARD_CAP: u64 = 2 * 1024 * 1024 * 1024;

/// Default allowed removable USB mount prefixes on Mazda Gen-1 / Greenlight OS.
pub const DEFAULT_ALLOWED_MOUNT_PREFIXES: &[&str] =
    &["/mnt/usb", "/mnt/usb0", "/mnt/usb1", "/media", "/run/media"];

/// Removable USB filesystem types allowed for read-only music indexing.
const ALLOWED_USB_FS_TYPES: &[&str] = &[
    "vfat", "exfat", "ntfs", "ntfs3", "fuseblk", "ext2", "ext3", "ext4", "iso9660", "udf",
];

/// OS junk directories skipped automatically on removable drives.
const IGNORED_DIR_NAMES: &[&str] = &[
    "System Volume Information",
    "$RECYCLE.BIN",
    "LOST.DIR",
    "lost+found",
];

/// Bounded scanner configuration.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScannerConfig {
    pub allowed_mount_prefixes: Vec<PathBuf>,
    /// When `true` (production default), `scan_mount_root` and `BuiltinWavDecoder` refuse
    /// paths outside `allowed_mount_prefixes`.
    pub enforce_allowed_prefixes: bool,
    /// When `true` (production default), requires the target mount root to reside on a
    /// distinct filesystem (`st_dev != parent st_dev` on Unix) so unmounted mountpoints on
    /// rootfs are never indexed or played. Set `false` via [`ScannerConfig::for_test_root`].
    pub require_distinct_mount_dev: bool,
    pub max_depth: usize,
    pub max_dirs_visited: usize,
    pub max_tracks: usize,
    pub max_file_bytes: u64,
}

impl Default for ScannerConfig {
    fn default() -> Self {
        Self::mazda_default()
    }
}

impl ScannerConfig {
    /// Production zero-brick configuration for Mazda Gen-1 CMU removable USB ports.
    pub fn mazda_default() -> Self {
        Self {
            allowed_mount_prefixes: DEFAULT_ALLOWED_MOUNT_PREFIXES
                .iter()
                .map(PathBuf::from)
                .collect(),
            enforce_allowed_prefixes: true,
            require_distinct_mount_dev: true,
            max_depth: 8,
            max_dirs_visited: 1_024,
            max_tracks: 2_000,
            max_file_bytes: 512 * 1024 * 1024,
        }
    }

    /// Test-only configuration permitting scanning a temporary host directory while preserving
    /// all traversal caps, symlink defenses, and same-filesystem checks.
    pub fn for_test_root(root: impl Into<PathBuf>) -> Self {
        Self::for_test_roots([root.into()])
    }

    /// Test-only configuration permitting multiple temporary host roots (e.g. dual USB ports).
    pub fn for_test_roots<I, P>(roots: I) -> Self
    where
        I: IntoIterator<Item = P>,
        P: Into<PathBuf>,
    {
        Self {
            allowed_mount_prefixes: roots.into_iter().map(Into::into).collect(),
            enforce_allowed_prefixes: true,
            require_distinct_mount_dev: false,
            max_depth: 8,
            max_dirs_visited: 1_024,
            max_tracks: 2_000,
            max_file_bytes: 512 * 1024 * 1024,
        }
    }

    fn effective_max_depth(&self) -> usize {
        self.max_depth.min(MAX_DEPTH_HARD_CAP)
    }

    fn effective_max_dirs(&self) -> usize {
        self.max_dirs_visited.clamp(1, MAX_DIRS_HARD_CAP)
    }

    fn effective_max_tracks(&self) -> usize {
        self.max_tracks.min(MAX_TRACKS_HARD_CAP)
    }

    fn effective_max_file_bytes(&self) -> u64 {
        self.max_file_bytes.min(MAX_FILE_BYTES_HARD_CAP)
    }
}

/// One parsed entry from `/proc/mounts`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MountEntry {
    pub device: String,
    pub mount_point: PathBuf,
    pub fs_type: String,
    pub read_only: bool,
}

/// Result of reconciling `/proc/mounts` against previously known removable USB mounts.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MountDelta {
    pub mounted: Vec<MountEntry>,
    pub unmounted: Vec<MountEntry>,
    pub active: Vec<MountEntry>,
}

/// Summary and indexed tracks produced by [`scan_mount_root`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScanReport {
    pub mount_root: PathBuf,
    pub tracks: Vec<TrackMetadata>,
    pub dirs_visited: usize,
    pub files_inspected: usize,
    pub skipped_symlinks: usize,
    pub skipped_non_regular: usize,
    pub skipped_cross_device: usize,
    pub skipped_empty: usize,
    pub skipped_oversized: usize,
    pub parse_errors: usize,
    pub truncated: bool,
}

/// Unescape Linux `/proc/mounts` octal escapes (`\040`, `\011`, `\012`, `\134`).
/// Returns `None` if the decoded bytes are invalid UTF-8 or contain NUL/control characters.
fn unescape_proc_mount_field(raw: &str) -> Option<String> {
    let bytes = raw.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'\\' && i + 3 < bytes.len() {
            let d0 = bytes[i + 1];
            let d1 = bytes[i + 2];
            let d2 = bytes[i + 3];
            if (b'0'..=b'3').contains(&d0)
                && (b'0'..=b'7').contains(&d1)
                && (b'0'..=b'7').contains(&d2)
            {
                let val = ((d0 - b'0') << 6) | ((d1 - b'0') << 3) | (d2 - b'0');
                if val == 0 {
                    return None;
                }
                out.push(val);
                i += 4;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    let s = String::from_utf8(out).ok()?;
    if s.chars().any(|c| c.is_control()) {
        return None;
    }
    Some(s)
}

/// Parse Linux `/proc/mounts` content with strict line and byte caps.
pub fn parse_proc_mounts(content: &str) -> Vec<MountEntry> {
    let mut entries = Vec::new();
    for line in content.lines().take(MAX_MOUNT_LINES) {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.len() > 4096 {
            continue;
        }
        let mut parts = trimmed.split_ascii_whitespace();
        let (Some(dev_raw), Some(mp_raw), Some(fs_raw), Some(opts_raw)) =
            (parts.next(), parts.next(), parts.next(), parts.next())
        else {
            continue;
        };

        let Some(device) = unescape_proc_mount_field(dev_raw) else {
            continue;
        };
        let Some(mount_point_str) = unescape_proc_mount_field(mp_raw) else {
            continue;
        };
        let Some(fs_type) = unescape_proc_mount_field(fs_raw) else {
            continue;
        };

        let read_only = opts_raw.split(',').any(|opt| opt == "ro");
        entries.push(MountEntry {
            device,
            mount_point: PathBuf::from(mount_point_str),
            fs_type,
            read_only,
        });
    }
    entries
}

/// Returns `true` if `device` looks like internal CMU flash, eMMC, NOR/NAND, UBI, loop, or
/// virtual block storage that must NEVER be touched by USB media indexing.
pub fn is_forbidden_internal_device(device: &str) -> bool {
    let lower = device.to_ascii_lowercase();
    let dev_name = lower
        .strip_prefix("/dev")
        .and_then(|s| s.strip_prefix('/'))
        .unwrap_or(&lower);
    const FORBIDDEN_DEV_PREFIXES: &[&str] = &[
        "loop", "dm-", "mapper/", "ram", "zram", "root", "disk", "nvme", "nand", "ubi", "mmcblk",
        "mtd",
    ];
    if FORBIDDEN_DEV_PREFIXES
        .iter()
        .any(|p| dev_name.starts_with(p))
    {
        return true;
    }
    lower.contains("mtd")
        || lower.contains("mmcblk")
        || lower.contains("ubi")
        || lower.contains("nand")
}

/// Strict allowlist check verifying a device path is specifically `/dev/sd[a-z][0-9]*`
/// (e.g. `/dev/sda`, `/dev/sda1`, `/dev/sdb15`) with no traversal or extra segments.
fn is_usb_sd_block_device(device: &str) -> bool {
    let Some(suffix) = device.strip_prefix("/dev/sd") else {
        return false;
    };
    let bytes = suffix.as_bytes();
    if bytes.is_empty() || bytes.len() > 3 {
        return false;
    }
    if !bytes[0].is_ascii_lowercase() {
        return false;
    }
    if bytes.len() > 1 {
        // Optional partition number: ASCII digits, non-zero leading digit
        if bytes[1] == b'0' || !bytes[1..].iter().all(|b| b.is_ascii_digit()) {
            return false;
        }
    }
    true
}

fn path_has_parent_traversal(path: &Path) -> bool {
    path.components().any(|c| matches!(c, Component::ParentDir))
}

fn is_path_under_allowed_prefix(path: &Path, prefixes: &[PathBuf]) -> bool {
    if !path.is_absolute() || path_has_parent_traversal(path) {
        return false;
    }
    prefixes
        .iter()
        .filter(|p| p.is_absolute() && !path_has_parent_traversal(p))
        .any(|prefix| path.starts_with(prefix))
}

/// Zero-brick mount policy gate: returns `true` ONLY for removable `/dev/sd*` USB drives
/// formatted with a supported removable filesystem and mounted under an allowlisted prefix.
pub fn is_safe_removable_usb_mount(entry: &MountEntry, cfg: &ScannerConfig) -> bool {
    if is_forbidden_internal_device(&entry.device) {
        return false;
    }
    if !is_usb_sd_block_device(&entry.device) {
        return false;
    }
    if !ALLOWED_USB_FS_TYPES
        .iter()
        .any(|fs| entry.fs_type.eq_ignore_ascii_case(fs))
    {
        return false;
    }
    if entry.mount_point == Path::new("/") {
        return false;
    }
    is_path_under_allowed_prefix(&entry.mount_point, &cfg.allowed_mount_prefixes)
}

/// Stateful watcher tracking safe removable USB mount/unmount events across `/proc/mounts` polls.
#[derive(Debug, Clone)]
pub struct UsbMountWatcher {
    cfg: ScannerConfig,
    known: BTreeMap<PathBuf, MountEntry>,
}

impl UsbMountWatcher {
    pub fn new(cfg: ScannerConfig) -> Self {
        Self {
            cfg,
            known: BTreeMap::new(),
        }
    }

    pub fn active_mounts(&self) -> Vec<MountEntry> {
        self.known.values().cloned().collect()
    }

    /// Reconcile a `/proc/mounts` snapshot, returning newly mounted and unmounted USB drives.
    ///
    /// Collapses ALL parsed entries into `BTreeMap<mount_point, MountEntry>` FIRST so the
    /// topmost (last) Linux VFS mount wins at every mount point, and THEN filters by
    /// [`is_safe_removable_usb_mount`] — ensuring an internal flash/tmpfs over-mount strictly
    /// evicts any shadowed removable USB entry.
    pub fn reconcile_proc_mounts(&mut self, proc_mounts_content: &str) -> MountDelta {
        let mut next: BTreeMap<PathBuf, MountEntry> = BTreeMap::new();
        for entry in parse_proc_mounts(proc_mounts_content) {
            next.insert(entry.mount_point.clone(), entry);
        }
        next.retain(|_, entry| is_safe_removable_usb_mount(entry, &self.cfg));

        let mut mounted = Vec::new();
        let mut unmounted = Vec::new();

        for (mp, old_entry) in &self.known {
            match next.get(mp) {
                None => unmounted.push(old_entry.clone()),
                Some(new_entry) if new_entry != old_entry => {
                    // Mount point was replaced by a different device/fs: emit unmount + mount.
                    unmounted.push(old_entry.clone());
                    mounted.push(new_entry.clone());
                }
                Some(_) => {}
            }
        }

        for (mp, new_entry) in &next {
            if !self.known.contains_key(mp) {
                mounted.push(new_entry.clone());
            }
        }

        self.known = next;
        let active = self.known.values().cloned().collect();
        MountDelta {
            mounted,
            unmounted,
            active,
        }
    }

    /// Reconcile `/proc/mounts` fail-closed: rejects oversized or line-truncated snapshots so
    /// trailing over-mounts can never be silently dropped.
    pub fn reconcile_proc_mounts_strict(
        &mut self,
        proc_mounts_content: &str,
    ) -> io::Result<MountDelta> {
        if proc_mounts_content.len() > MAX_PROC_MOUNTS_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "/proc/mounts exceeded MAX_PROC_MOUNTS_BYTES",
            ));
        }
        if proc_mounts_content.lines().count() > MAX_MOUNT_LINES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "/proc/mounts exceeded MAX_MOUNT_LINES",
            ));
        }
        Ok(self.reconcile_proc_mounts(proc_mounts_content))
    }

    /// Read `/proc/mounts` on Linux fail-closed (`<= MAX_PROC_MOUNTS_BYTES` and `<= MAX_MOUNT_LINES`).
    pub fn poll_system_mounts(&mut self) -> io::Result<MountDelta> {
        let file = File::open("/proc/mounts")?;
        let mut buf = Vec::new();
        file.take((MAX_PROC_MOUNTS_BYTES as u64).saturating_add(1))
            .read_to_end(&mut buf)?;
        if buf.len() > MAX_PROC_MOUNTS_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "/proc/mounts exceeded MAX_PROC_MOUNTS_BYTES",
            ));
        }
        let text = String::from_utf8_lossy(&buf);
        self.reconcile_proc_mounts_strict(&text)
    }
}

/// Reason a candidate file was rejected during secure opening.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpenRejectReason {
    Symlink,
    NonRegular,
    CrossDevice,
    Empty,
    Oversized,
}

/// Securely open a single audio file without following symlinks or blocking on FIFOs.
///
/// On Unix, opens with `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`, then `fstat`s the open descriptor
/// to guarantee it is a regular file (`S_IFREG`), resides on `expected_dev` (if provided), and
/// does not exceed `max_file_bytes`.
pub fn open_file_nofollow_regular(
    path: &Path,
    expected_dev: Option<u64>,
    max_file_bytes: u64,
) -> Result<Result<(File, u64), OpenRejectReason>, io::Error> {
    let mut opts = OpenOptions::new();
    opts.read(true);

    #[cfg(unix)]
    {
        opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    }

    let file = match opts.open(path) {
        Ok(f) => f,
        #[cfg(unix)]
        Err(e) if e.raw_os_error() == Some(libc::ELOOP) => {
            return Ok(Err(OpenRejectReason::Symlink));
        }
        Err(e) => return Err(e),
    };

    let meta = file.metadata()?;
    if !meta.is_file() {
        return Ok(Err(OpenRejectReason::NonRegular));
    }

    #[cfg(unix)]
    if let Some(dev) = expected_dev
        && meta.dev() != dev
    {
        return Ok(Err(OpenRejectReason::CrossDevice));
    }
    #[cfg(not(unix))]
    let _ = expected_dev;

    let file_len = meta.len();
    if file_len == 0 {
        return Ok(Err(OpenRejectReason::Empty));
    }
    if file_len > max_file_bytes {
        return Ok(Err(OpenRejectReason::Oversized));
    }

    Ok(Ok((file, file_len)))
}

#[cfg(unix)]
fn verify_dir_nofollow_get_dev(path: &Path) -> Result<Result<u64, OpenRejectReason>, io::Error> {
    let mut opts = OpenOptions::new();
    opts.read(true);
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_DIRECTORY | libc::O_CLOEXEC);
    let dir_fd = match opts.open(path) {
        Ok(f) => f,
        Err(e) if e.raw_os_error() == Some(libc::ELOOP) => {
            return Ok(Err(OpenRejectReason::Symlink));
        }
        Err(e) if e.raw_os_error() == Some(libc::ENOTDIR) => {
            // Linux returns ENOTDIR (instead of ELOOP) when O_NOFOLLOW | O_DIRECTORY hits a symlink.
            if fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
                return Ok(Err(OpenRejectReason::Symlink));
            }
            return Ok(Err(OpenRejectReason::NonRegular));
        }
        Err(e) => return Err(e),
    };
    let meta = dir_fd.metadata()?;
    if !meta.is_dir() {
        return Ok(Err(OpenRejectReason::NonRegular));
    }
    Ok(Ok(meta.dev()))
}

#[cfg(unix)]
fn verify_dir_nofollow(
    path: &Path,
    expected_dev: u64,
) -> Result<Result<(), OpenRejectReason>, io::Error> {
    match verify_dir_nofollow_get_dev(path)? {
        Ok(dev) if dev == expected_dev => Ok(Ok(())),
        Ok(_) => Ok(Err(OpenRejectReason::CrossDevice)),
        Err(reason) => Ok(Err(reason)),
    }
}

fn path_has_dot_or_parent_traversal(path: &Path) -> bool {
    path.components()
        .any(|c| matches!(c, Component::ParentDir | Component::CurDir))
}

/// Securely open an audio file enforcing [`ScannerConfig`] prefix allowlists, step-by-step
/// `openat(O_NOFOLLOW | O_DIRECTORY | O_CLOEXEC)` traversal anchored at the allowed prefix FD
/// (zero check-then-open symlink TOCTOU), distinct mount-device isolation, and same-`st_dev`
/// verification.
pub fn open_audio_file_within_config(
    path: &Path,
    cfg: &ScannerConfig,
) -> Result<Result<(File, u64), OpenRejectReason>, io::Error> {
    if !path.is_absolute() || path_has_dot_or_parent_traversal(path) {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "audio path must be absolute and contain no '.' or '..' components",
        ));
    }

    if !cfg.enforce_allowed_prefixes {
        return open_file_nofollow_regular(path, None, cfg.effective_max_file_bytes());
    }

    let matched_prefix = cfg
        .allowed_mount_prefixes
        .iter()
        .filter(|p| p.is_absolute() && !path_has_dot_or_parent_traversal(p))
        .find(|prefix| path.starts_with(prefix))
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::PermissionDenied,
                "audio path is outside allowed removable USB mount prefixes",
            )
        })?;

    let rel = path.strip_prefix(matched_prefix).map_err(|_| {
        io::Error::new(
            io::ErrorKind::PermissionDenied,
            "audio path could not be anchored under allowed mount prefix",
        )
    })?;
    let mut segments = Vec::new();
    for comp in rel.components() {
        match comp {
            Component::Normal(s) => segments.push(s),
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    "audio path contains non-normal path segment",
                ));
            }
        }
    }
    if segments.is_empty() {
        return Ok(Err(OpenRejectReason::NonRegular));
    }

    #[cfg(unix)]
    {
        let c_root = CString::new(matched_prefix.as_os_str().as_bytes()).map_err(|_| {
            io::Error::new(io::ErrorKind::InvalidInput, "mount prefix contains NUL")
        })?;
        let root_raw = unsafe {
            libc::open(
                c_root.as_ptr(),
                libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC,
            )
        };
        if root_raw < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::ELOOP)
                || (err.raw_os_error() == Some(libc::ENOTDIR)
                    && fs::symlink_metadata(matched_prefix)
                        .is_ok_and(|m| m.file_type().is_symlink()))
            {
                return Err(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    "allowed mount prefix must not be a symlink",
                ));
            }
            return Err(err);
        }
        let mut dir_file = File::from(unsafe { OwnedFd::from_raw_fd(root_raw) });
        let prefix_meta = dir_file.metadata()?;
        if !prefix_meta.is_dir() {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "allowed mount prefix must be a real directory",
            ));
        }

        let prefix_dev = prefix_meta.dev();
        let prefix_is_distinct_mount = matched_prefix
            .parent()
            .and_then(|p| fs::symlink_metadata(p).ok())
            .is_some_and(|pm| pm.dev() != prefix_dev);
        let mut expected_dev: Option<u64> =
            if !cfg.require_distinct_mount_dev || prefix_is_distinct_mount {
                Some(prefix_dev)
            } else {
                None
            };

        let mut cur_path = matched_prefix.to_path_buf();
        for (idx, seg) in segments.iter().enumerate() {
            cur_path.push(seg);
            let is_last = idx + 1 == segments.len();
            let c_seg = CString::new(seg.as_bytes()).map_err(|_| {
                io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "audio path segment contains NUL",
                )
            })?;
            let flags = if is_last {
                libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC
            } else {
                libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC
            };
            let next_raw = unsafe { libc::openat(dir_file.as_raw_fd(), c_seg.as_ptr(), flags) };
            if next_raw < 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::ELOOP) {
                    return Ok(Err(OpenRejectReason::Symlink));
                }
                if !is_last && err.raw_os_error() == Some(libc::ENOTDIR) {
                    if fs::symlink_metadata(&cur_path).is_ok_and(|m| m.file_type().is_symlink()) {
                        return Ok(Err(OpenRejectReason::Symlink));
                    }
                    return Ok(Err(OpenRejectReason::NonRegular));
                }
                return Err(err);
            }

            let next_file = File::from(unsafe { OwnedFd::from_raw_fd(next_raw) });
            let meta = next_file.metadata()?;
            if is_last {
                if !meta.is_file() {
                    return Ok(Err(OpenRejectReason::NonRegular));
                }
                if cfg.require_distinct_mount_dev && expected_dev.is_none() {
                    return Err(io::Error::new(
                        io::ErrorKind::PermissionDenied,
                        "audio path resides on rootfs rather than a distinct mounted USB filesystem",
                    ));
                }
                if let Some(dev) = expected_dev
                    && meta.dev() != dev
                {
                    return Ok(Err(OpenRejectReason::CrossDevice));
                }
                let file_len = meta.len();
                if file_len == 0 {
                    return Ok(Err(OpenRejectReason::Empty));
                }
                if file_len > cfg.effective_max_file_bytes() {
                    return Ok(Err(OpenRejectReason::Oversized));
                }
                return Ok(Ok((next_file, file_len)));
            } else {
                if !meta.is_dir() {
                    return Ok(Err(OpenRejectReason::NonRegular));
                }
                let step_dev = meta.dev();
                if let Some(dev) = expected_dev {
                    if step_dev != dev {
                        return Ok(Err(OpenRejectReason::CrossDevice));
                    }
                } else if step_dev != prefix_dev {
                    expected_dev = Some(step_dev);
                }
                dir_file = next_file;
            }
        }

        Ok(Err(OpenRejectReason::NonRegular))
    }

    #[cfg(not(unix))]
    {
        let mut cur = matched_prefix.to_path_buf();
        for seg in &segments[..segments.len() - 1] {
            cur.push(seg);
            let sm = fs::symlink_metadata(&cur)?;
            if sm.file_type().is_symlink() {
                return Ok(Err(OpenRejectReason::Symlink));
            }
            if !sm.is_dir() {
                return Ok(Err(OpenRejectReason::NonRegular));
            }
        }
        open_file_nofollow_regular(path, None, cfg.effective_max_file_bytes())
    }
}

fn should_skip_name(name: &str) -> bool {
    name.starts_with('.')
        || IGNORED_DIR_NAMES
            .iter()
            .any(|ignored| name.eq_ignore_ascii_case(ignored))
}

/// Perform a bounded, symlink-safe, read-only traversal of a mounted USB root and parse
/// sanitized metadata for all discovered WAV / FLAC / MP3 audio tracks.
pub fn scan_mount_root(root: &Path, cfg: &ScannerConfig) -> io::Result<ScanReport> {
    if path_has_parent_traversal(root) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "mount root must not contain '..' components",
        ));
    }
    if cfg.enforce_allowed_prefixes {
        let matched_prefix = cfg
            .allowed_mount_prefixes
            .iter()
            .filter(|p| p.is_absolute() && !path_has_parent_traversal(p))
            .find(|prefix| root.starts_with(prefix))
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    "mount root is outside allowed removable USB mount prefixes",
                )
            })?;

        // Defend against intermediate symlinks beneath the allowed mount prefix
        // (e.g. `/mnt/usb/symlink_escape/subdir` resolving onto internal flash).
        if let Ok(rel) = root.strip_prefix(matched_prefix) {
            let mut cur = matched_prefix.to_path_buf();
            for comp in rel.components() {
                cur.push(comp);
                let step_meta = fs::symlink_metadata(&cur)?;
                if step_meta.file_type().is_symlink() || !step_meta.is_dir() {
                    return Err(io::Error::new(
                        io::ErrorKind::PermissionDenied,
                        "mount root traverses a symlink beneath allowed prefix",
                    ));
                }
            }
        }
    }

    let root_meta = fs::symlink_metadata(root)?;
    if root_meta.file_type().is_symlink() || !root_meta.is_dir() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "mount root must be a real directory (not a symlink)",
        ));
    }

    #[cfg(unix)]
    if cfg.require_distinct_mount_dev {
        let Some(parent) = root.parent() else {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "mount root cannot be filesystem root '/'",
            ));
        };
        let parent_meta = fs::symlink_metadata(parent)?;
        if root_meta.dev() == parent_meta.dev() {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "mount root shares st_dev with parent directory (not a distinct USB mount)",
            ));
        }
    }

    #[cfg(unix)]
    let root_dev: Option<u64> = Some(root_meta.dev());
    #[cfg(not(unix))]
    let root_dev: Option<u64> = None;

    let max_depth = cfg.effective_max_depth();
    let max_dirs = cfg.effective_max_dirs();
    let max_tracks = cfg.effective_max_tracks();
    let max_file_bytes = cfg.effective_max_file_bytes();

    let mut report = ScanReport {
        mount_root: root.to_path_buf(),
        tracks: Vec::new(),
        dirs_visited: 0,
        files_inspected: 0,
        skipped_symlinks: 0,
        skipped_non_regular: 0,
        skipped_cross_device: 0,
        skipped_empty: 0,
        skipped_oversized: 0,
        parse_errors: 0,
        truncated: false,
    };

    let mut queue: VecDeque<(PathBuf, usize)> = VecDeque::new();
    queue.push_back((root.to_path_buf(), 0));

    while let Some((dir_path, depth)) = queue.pop_front() {
        if report.dirs_visited >= max_dirs {
            report.truncated = true;
            break;
        }
        if report.tracks.len() >= max_tracks {
            report.truncated = true;
            break;
        }

        #[cfg(unix)]
        if let Some(expected_dev) = root_dev {
            match verify_dir_nofollow(&dir_path, expected_dev) {
                Ok(Ok(())) => {}
                Ok(Err(OpenRejectReason::Symlink)) => {
                    report.skipped_symlinks += 1;
                    continue;
                }
                Ok(Err(OpenRejectReason::CrossDevice)) => {
                    report.skipped_cross_device += 1;
                    continue;
                }
                Ok(Err(
                    OpenRejectReason::NonRegular
                    | OpenRejectReason::Empty
                    | OpenRejectReason::Oversized,
                )) => {
                    report.skipped_non_regular += 1;
                    continue;
                }
                Err(_) => {
                    report.parse_errors += 1;
                    continue;
                }
            }
        }

        report.dirs_visited += 1;

        let read_dir = match fs::read_dir(&dir_path) {
            Ok(rd) => rd,
            Err(_) => {
                report.parse_errors += 1;
                continue;
            }
        };

        // Collect & sort directory entries deterministically with a strict per-directory cap
        // so a single flat directory with 100k junk files cannot OOM the 1 GiB CMU.
        let mut entries: Vec<(String, PathBuf)> = Vec::new();
        for entry_res in read_dir {
            if entries.len() >= MAX_ENTRIES_PER_DIR {
                report.truncated = true;
                break;
            }
            let Ok(entry) = entry_res else {
                report.parse_errors += 1;
                continue;
            };
            let os_name = entry.file_name();
            let Some(name) = os_name.to_str() else {
                continue;
            };
            if should_skip_name(name) {
                continue;
            }
            entries.push((name.to_owned(), entry.path()));
        }
        entries.sort_by(|a, b| a.0.cmp(&b.0));

        for (_name, path) in entries {
            let Ok(lmeta) = fs::symlink_metadata(&path) else {
                report.parse_errors += 1;
                continue;
            };
            let ftype = lmeta.file_type();
            if ftype.is_symlink() {
                report.skipped_symlinks += 1;
                continue;
            }

            #[cfg(unix)]
            if let Some(expected_dev) = root_dev
                && lmeta.dev() != expected_dev
            {
                report.skipped_cross_device += 1;
                continue;
            }

            if ftype.is_dir() {
                if depth < max_depth && report.dirs_visited + queue.len() < max_dirs {
                    queue.push_back((path, depth + 1));
                } else {
                    report.truncated = true;
                }
                continue;
            }

            if !ftype.is_file() {
                report.skipped_non_regular += 1;
                continue;
            }

            if AudioFormat::from_extension(&path).is_none() {
                continue;
            }

            if report.tracks.len() >= max_tracks {
                report.truncated = true;
                break;
            }

            report.files_inspected += 1;
            match open_file_nofollow_regular(&path, root_dev, max_file_bytes) {
                Ok(Ok((mut file, file_len))) => {
                    match parse_metadata_from_reader(&mut file, &path, file_len) {
                        Ok(track) => report.tracks.push(track),
                        Err(_) => report.parse_errors += 1,
                    }
                }
                Ok(Err(OpenRejectReason::Symlink)) => report.skipped_symlinks += 1,
                Ok(Err(OpenRejectReason::NonRegular)) => report.skipped_non_regular += 1,
                Ok(Err(OpenRejectReason::CrossDevice)) => report.skipped_cross_device += 1,
                Ok(Err(OpenRejectReason::Empty)) => report.skipped_empty += 1,
                Ok(Err(OpenRejectReason::Oversized)) => report.skipped_oversized += 1,
                Err(_) => report.parse_errors += 1,
            }
        }
    }

    // Deterministic presentation order: Album -> Track Number -> Title -> File Name -> Path
    report.tracks.sort_by(|a, b| {
        a.album
            .to_ascii_lowercase()
            .cmp(&b.album.to_ascii_lowercase())
            .then_with(|| {
                a.track_number
                    .unwrap_or(u16::MAX)
                    .cmp(&b.track_number.unwrap_or(u16::MAX))
            })
            .then_with(|| {
                a.title
                    .to_ascii_lowercase()
                    .cmp(&b.title.to_ascii_lowercase())
            })
            .then_with(|| {
                a.file_name
                    .to_ascii_lowercase()
                    .cmp(&b.file_name.to_ascii_lowercase())
            })
            .then_with(|| a.path.cmp(&b.path))
    });

    Ok(report)
}
