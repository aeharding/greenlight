//! Atomic, integrity-verified snapshot vaults for runtime key & pairing directories
//! (BlueZ `/var/lib/bluetooth` and CarPlay/HomeKit `/var/lib/greenlight/carplay`).
//!
//! Why atomic bundle snapshots instead of raw `cp -a`?
//! 1. **Zero torn pairings on 0.41 s ACC-OFF power drop:** An entire BlueZ adapter +
//!    device pairing tree commits in a single double-buffered `tmp -> fsync -> rename -> fsync(dir)`
//!    operation (with `.bak` rollback if primary is ever damaged).
//! 2. **POSIX permission preservation on FAT32 USB drives:** Secret pairing keys keep
//!    their exact `0600` / `0700` modes when restored into volatile tmpfs at early boot.
//! 3. **Zero wear on unchanged state:** Content fingerprinting skips SD writes completely
//!    when no new device was paired or updated.

use crate::integrity::{
    DoubleBufferLoad, IntegrityError, atomic_write_file, b64_decode, b64_encode, crc32,
    load_double_buffered, save_double_buffered,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};

/// Schema version for `.vault` GLP1 bundles.
pub const VAULT_SCHEMA_V1: u32 = 1;

/// Subdirectory inside `<data_dir>` holding persisted `.vault` snapshots.
pub const VAULTS_SUBDIR: &str = "vaults";

/// Default live runtime BlueZ pairing directory (tmpfs on initramfs).
pub const DEFAULT_BLUEZ_RUNTIME_DIR: &str = "/var/lib/bluetooth";

/// Default live runtime CarPlay/HomeKit pairing directory (tmpfs on initramfs).
pub const DEFAULT_CARPLAY_RUNTIME_DIR: &str = "/var/lib/greenlight/carplay";

/// Default maximum total raw payload size per vault (4 MiB — BlueZ/HAP trees are typically <64 KiB).
pub const DEFAULT_MAX_VAULT_RAW_BYTES: u64 = 4 * 1024 * 1024;

/// Maximum serialized `.vault` file size (accounts for base64 + JSON overhead).
pub const MAX_VAULT_ENCODED_BYTES: u64 = 8 * 1024 * 1024;

/// Maximum files permitted inside a single runtime vault snapshot.
pub const MAX_VAULT_ENTRIES: usize = 512;

/// Well-known and extensible key vault identities.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum VaultKind {
    /// BlueZ Bluetooth adapter & bonded device link keys (`/var/lib/bluetooth`).
    Bluez,
    /// HomeKit / Wireless CarPlay accessory identity & controller keys.
    CarPlayHomeKit,
    /// Additional named vault (validated lowercase `[a-z0-9_-]`).
    Custom(String),
}

impl VaultKind {
    pub fn vault_name(&self) -> &str {
        match self {
            Self::Bluez => "bluez",
            Self::CarPlayHomeKit => "carplay-homekit",
            Self::Custom(s) => s.as_str(),
        }
    }

    pub fn filename(&self) -> String {
        format!("{}.vault", self.vault_name())
    }

    pub fn validate(&self) -> Result<(), VaultError> {
        let name = self.vault_name();
        if name.is_empty()
            || name.len() > 48
            || !name
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-' || b == b'_')
        {
            return Err(VaultError::InvalidName(name.to_string()));
        }
        Ok(())
    }
}

impl fmt::Display for VaultKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.vault_name())
    }
}

/// Binding between a persisted vault and its live volatile runtime directory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VaultBinding {
    pub kind: VaultKind,
    pub runtime_dir: PathBuf,
    pub max_raw_bytes: u64,
}

impl VaultBinding {
    pub fn bluez(runtime_dir: impl Into<PathBuf>) -> Self {
        Self {
            kind: VaultKind::Bluez,
            runtime_dir: runtime_dir.into(),
            max_raw_bytes: DEFAULT_MAX_VAULT_RAW_BYTES,
        }
    }

    pub fn carplay_homekit(runtime_dir: impl Into<PathBuf>) -> Self {
        Self {
            kind: VaultKind::CarPlayHomeKit,
            runtime_dir: runtime_dir.into(),
            max_raw_bytes: DEFAULT_MAX_VAULT_RAW_BYTES,
        }
    }
}

/// Single regular file captured inside a vault snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VaultFileEntry {
    /// Strict relative POSIX path inside `runtime_dir` (no `..`, no leading `/`).
    pub rel_path: String,
    /// POSIX permission bits (e.g. `0o600`, `0o644`), masked to `0o777`.
    pub mode: u32,
    /// Raw byte length before base64 encoding.
    pub size_bytes: u64,
    /// IEEE CRC32 of raw file bytes.
    pub crc32: u32,
    /// Standard RFC 4648 base64 encoding of file contents.
    pub data_b64: String,
}

/// Complete serialized vault snapshot stored inside a `GLP1` envelope.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VaultSnapshot {
    pub vault_name: String,
    /// Deterministic fingerprint (CRC32 + total size) over sorted `(rel_path, mode, bytes)` entries.
    pub content_crc32: u32,
    pub total_raw_bytes: u64,
    pub files: Vec<VaultFileEntry>,
}

/// Result of syncing a runtime directory into persistent storage.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VaultSyncOutcome {
    /// Runtime directory changed and was atomically committed + fsync'd.
    Synced {
        vault: VaultKind,
        file_count: usize,
        raw_bytes: u64,
        generation: u64,
    },
    /// Runtime directory matches persisted vault fingerprint; 0 bytes written.
    Unchanged {
        vault: VaultKind,
        file_count: usize,
    },
    /// Runtime directory does not exist or has no files yet; skipped cleanly without overwriting backup.
    RuntimeEmpty { vault: VaultKind },
}

/// Result of restoring a persisted vault into a volatile runtime directory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VaultRestoreOutcome {
    Restored {
        vault: VaultKind,
        file_count: usize,
        raw_bytes: u64,
        recovered_from_backup: bool,
    },
    /// No persisted vault file exists yet (first boot).
    NoPersistedVault { vault: VaultKind },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VaultError {
    InvalidName(String),
    InvalidEntryPath { rel_path: String, reason: String },
    SymlinkRejected(PathBuf),
    SizeLimitExceeded { limit: u64 },
    EntryLimitExceeded { limit: usize },
    CorruptEntry { rel_path: String, reason: String },
    Integrity(IntegrityError),
    Io { path: PathBuf, source: String },
}

impl fmt::Display for VaultError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidName(n) => write!(f, "invalid vault name {n:?}"),
            Self::InvalidEntryPath { rel_path, reason } => {
                write!(f, "unsafe vault path {rel_path:?}: {reason}")
            }
            Self::SymlinkRejected(p) => write!(f, "symlink rejected in vault: {}", p.display()),
            Self::SizeLimitExceeded { limit } => {
                write!(f, "vault exceeds maximum raw byte cap of {limit} bytes")
            }
            Self::EntryLimitExceeded { limit } => {
                write!(f, "vault exceeds maximum file count of {limit}")
            }
            Self::CorruptEntry { rel_path, reason } => {
                write!(f, "corrupt vault entry {rel_path:?}: {reason}")
            }
            Self::Integrity(e) => write!(f, "vault integrity error: {e}"),
            Self::Io { path, source } => write!(f, "vault I/O error at {}: {source}", path.display()),
        }
    }
}

impl std::error::Error for VaultError {}

impl From<IntegrityError> for VaultError {
    fn from(e: IntegrityError) -> Self {
        Self::Integrity(e)
    }
}

/// Validate a relative POSIX path inside a vault snapshot (zero path traversal or escape).
pub fn validate_vault_rel_path(rel: &str) -> Result<(), VaultError> {
    if rel.is_empty()
        || rel.starts_with('/')
        || rel.ends_with('/')
        || rel.contains('\\')
        || rel.contains('\0')
        || rel.bytes().any(|b| b < 0x20 || b == 0x7f)
    {
        return Err(VaultError::InvalidEntryPath {
            rel_path: rel.to_string(),
            reason: "must be a clean relative POSIX path".to_string(),
        });
    }
    for seg in rel.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." {
            return Err(VaultError::InvalidEntryPath {
                rel_path: rel.to_string(),
                reason: "empty or traversal segment forbidden".to_string(),
            });
        }
    }
    for comp in Path::new(rel).components() {
        if !matches!(comp, Component::Normal(_)) {
            return Err(VaultError::InvalidEntryPath {
                rel_path: rel.to_string(),
                reason: "non-normal path component".to_string(),
            });
        }
    }
    Ok(())
}

/// Capture all regular files under `runtime_dir` into a deterministic, sorted [`VaultSnapshot`].
///
/// Rejects symlinks, non-regular entries (FIFOs/sockets/devices), and enforces `max_raw_bytes`.
pub fn capture_runtime_dir(
    kind: &VaultKind,
    runtime_dir: &Path,
    max_raw_bytes: u64,
) -> Result<Option<VaultSnapshot>, VaultError> {
    kind.validate()?;
    if !runtime_dir.exists() {
        return Ok(None);
    }
    let root_meta = fs::symlink_metadata(runtime_dir).map_err(|e| VaultError::Io {
        path: runtime_dir.to_path_buf(),
        source: e.to_string(),
    })?;
    if root_meta.file_type().is_symlink() {
        return Err(VaultError::SymlinkRejected(runtime_dir.to_path_buf()));
    }
    if !root_meta.file_type().is_dir() {
        return Err(VaultError::Io {
            path: runtime_dir.to_path_buf(),
            source: "runtime vault path is not a directory".to_string(),
        });
    }

    let mut files = Vec::new();
    let mut total_bytes = 0u64;
    walk_dir_capture(
        runtime_dir,
        runtime_dir,
        max_raw_bytes,
        &mut total_bytes,
        &mut files,
    )?;

    if files.is_empty() {
        return Ok(None);
    }

    files.sort_by(|a, b| a.rel_path.cmp(&b.rel_path));
    let content_crc32 = compute_snapshot_fingerprint(&files);

    Ok(Some(VaultSnapshot {
        vault_name: kind.vault_name().to_string(),
        content_crc32,
        total_raw_bytes: total_bytes,
        files,
    }))
}

fn walk_dir_capture(
    root: &Path,
    cur: &Path,
    max_raw_bytes: u64,
    total_bytes: &mut u64,
    out: &mut Vec<VaultFileEntry>,
) -> Result<(), VaultError> {
    let mut entries: Vec<PathBuf> = fs::read_dir(cur)
        .map_err(|e| VaultError::Io {
            path: cur.to_path_buf(),
            source: e.to_string(),
        })?
        .filter_map(|e| e.ok().map(|de| de.path()))
        .collect();
    entries.sort();

    for path in entries {
        let meta = fs::symlink_metadata(&path).map_err(|e| VaultError::Io {
            path: path.clone(),
            source: e.to_string(),
        })?;
        if meta.file_type().is_symlink() {
            return Err(VaultError::SymlinkRejected(path));
        }
        if meta.file_type().is_dir() {
            walk_dir_capture(root, &path, max_raw_bytes, total_bytes, out)?;
            continue;
        }
        if !meta.file_type().is_file() {
            continue;
        }

        // Ignore transient `.tmp` staging files during capture.
        if path
            .file_name()
            .and_then(|n| n.to_str())
            .is_some_and(|n| n.ends_with(".tmp"))
        {
            continue;
        }

        if out.len() >= MAX_VAULT_ENTRIES {
            return Err(VaultError::EntryLimitExceeded {
                limit: MAX_VAULT_ENTRIES,
            });
        }

        let rel = path.strip_prefix(root).map_err(|e| VaultError::Io {
            path: path.clone(),
            source: e.to_string(),
        })?;
        let rel_str = rel
            .to_str()
            .ok_or_else(|| VaultError::InvalidEntryPath {
                rel_path: rel.display().to_string(),
                reason: "non-UTF-8 path".to_string(),
            })?
            .to_string();
        validate_vault_rel_path(&rel_str)?;

        let remaining = max_raw_bytes.saturating_sub(*total_bytes);
        if meta.len() > remaining {
            return Err(VaultError::SizeLimitExceeded {
                limit: max_raw_bytes,
            });
        }

        let f = File::open(&path).map_err(|e| VaultError::Io {
            path: path.clone(),
            source: e.to_string(),
        })?;
        let mut raw = Vec::with_capacity(meta.len() as usize);
        f.take(remaining + 1)
            .read_to_end(&mut raw)
            .map_err(|e| VaultError::Io {
                path: path.clone(),
                source: e.to_string(),
            })?;
        if raw.len() as u64 > remaining {
            return Err(VaultError::SizeLimitExceeded {
                limit: max_raw_bytes,
            });
        }

        *total_bytes = total_bytes.saturating_add(raw.len() as u64);

        #[cfg(unix)]
        let mode = {
            use std::os::unix::fs::PermissionsExt;
            meta.permissions().mode() & 0o777
        };
        #[cfg(not(unix))]
        let mode = 0o600u32;

        out.push(VaultFileEntry {
            rel_path: rel_str,
            mode,
            size_bytes: raw.len() as u64,
            crc32: crc32(&raw),
            data_b64: b64_encode(&raw),
        });
    }
    Ok(())
}

/// Sync a live runtime directory (e.g., `/var/lib/bluetooth`) into `<data_dir>/vaults/<name>.vault`.
///
/// Skips writing to SD/USB when the runtime content matches the already-persisted snapshot.
pub fn sync_vault_to_disk(
    data_dir: &Path,
    binding: &VaultBinding,
) -> Result<VaultSyncOutcome, VaultError> {
    binding.kind.validate()?;
    let Some(snapshot) = capture_runtime_dir(
        &binding.kind,
        &binding.runtime_dir,
        binding.max_raw_bytes,
    )?
    else {
        return Ok(VaultSyncOutcome::RuntimeEmpty {
            vault: binding.kind.clone(),
        });
    };

    let vaults_dir = data_dir.join(VAULTS_SUBDIR);
    let filename = binding.kind.filename();

    let next_gen = match load_double_buffered::<VaultSnapshot>(
        &vaults_dir,
        &filename,
        VAULT_SCHEMA_V1,
        MAX_VAULT_ENCODED_BYTES,
    ) {
        Ok(DoubleBufferLoad::Primary { header, value })
        | Ok(DoubleBufferLoad::RecoveredFromBackup { header, value, .. }) => {
            if value.content_crc32 == snapshot.content_crc32
                && value.total_raw_bytes == snapshot.total_raw_bytes
                && value.files == snapshot.files
            {
                return Ok(VaultSyncOutcome::Unchanged {
                    vault: binding.kind.clone(),
                    file_count: snapshot.files.len(),
                });
            }
            header.generation.saturating_add(1)
        }
        Ok(DoubleBufferLoad::NotFound) | Err(_) => 1,
    };

    let header = save_double_buffered(
        &vaults_dir,
        &filename,
        VAULT_SCHEMA_V1,
        next_gen,
        &snapshot,
        0o600,
        MAX_VAULT_ENCODED_BYTES,
    )?;

    Ok(VaultSyncOutcome::Synced {
        vault: binding.kind.clone(),
        file_count: snapshot.files.len(),
        raw_bytes: snapshot.total_raw_bytes,
        generation: header.generation,
    })
}

/// Restore `<data_dir>/vaults/<name>.vault` (or `.bak`) into `binding.runtime_dir`.
///
/// Validates every path, base64 payload, and per-file CRC32 before writing atomically
/// with exact preserved Unix permissions (`0600` for secret keys, `0700` for dirs).
pub fn restore_vault_from_disk(
    data_dir: &Path,
    binding: &VaultBinding,
) -> Result<VaultRestoreOutcome, VaultError> {
    binding.kind.validate()?;
    let vaults_dir = data_dir.join(VAULTS_SUBDIR);
    let filename = binding.kind.filename();

    let (snapshot, recovered_from_backup) = match load_double_buffered::<VaultSnapshot>(
        &vaults_dir,
        &filename,
        VAULT_SCHEMA_V1,
        MAX_VAULT_ENCODED_BYTES,
    )? {
        DoubleBufferLoad::Primary { value, .. } => (value, false),
        DoubleBufferLoad::RecoveredFromBackup { value, .. } => (value, true),
        DoubleBufferLoad::NotFound => {
            return Ok(VaultRestoreOutcome::NoPersistedVault {
                vault: binding.kind.clone(),
            });
        }
    };

    // Pre-validate every entry BEFORE touching the runtime directory!
    if snapshot.files.len() > MAX_VAULT_ENTRIES {
        return Err(VaultError::EntryLimitExceeded {
            limit: MAX_VAULT_ENTRIES,
        });
    }
    let mut seen = BTreeSet::new();
    let mut decoded_files: Vec<(String, u32, Vec<u8>)> = Vec::with_capacity(snapshot.files.len());
    let mut total_bytes = 0u64;

    for entry in &snapshot.files {
        validate_vault_rel_path(&entry.rel_path)?;
        if !seen.insert(entry.rel_path.clone()) {
            return Err(VaultError::CorruptEntry {
                rel_path: entry.rel_path.clone(),
                reason: "duplicate relative path in vault".to_string(),
            });
        }
        let raw = b64_decode(&entry.data_b64).map_err(|reason| VaultError::CorruptEntry {
            rel_path: entry.rel_path.clone(),
            reason,
        })?;
        if raw.len() as u64 != entry.size_bytes {
            return Err(VaultError::CorruptEntry {
                rel_path: entry.rel_path.clone(),
                reason: format!(
                    "decoded size {} != recorded size {}",
                    raw.len(),
                    entry.size_bytes
                ),
            });
        }
        let actual_crc = crc32(&raw);
        if actual_crc != entry.crc32 {
            return Err(VaultError::CorruptEntry {
                rel_path: entry.rel_path.clone(),
                reason: format!(
                    "per-file CRC32 mismatch: expected {:08x}, got {:08x}",
                    entry.crc32, actual_crc
                ),
            });
        }
        total_bytes = total_bytes.saturating_add(raw.len() as u64);
        if total_bytes > binding.max_raw_bytes {
            return Err(VaultError::SizeLimitExceeded {
                limit: binding.max_raw_bytes,
            });
        }
        decoded_files.push((entry.rel_path.clone(), entry.mode & 0o777, raw));
    }

    fs::create_dir_all(&binding.runtime_dir).map_err(|e| VaultError::Io {
        path: binding.runtime_dir.clone(),
        source: e.to_string(),
    })?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&binding.runtime_dir, fs::Permissions::from_mode(0o700));
    }

    for (rel_path, mode, raw) in &decoded_files {
        let mut target = binding.runtime_dir.clone();
        let segs: Vec<&str> = rel_path.split('/').collect();
        for dir_seg in &segs[..segs.len() - 1] {
            target.push(dir_seg);
            if let Ok(meta) = fs::symlink_metadata(&target)
                && meta.file_type().is_symlink()
            {
                return Err(VaultError::SymlinkRejected(target));
            }
            fs::create_dir_all(&target).map_err(|e| VaultError::Io {
                path: target.clone(),
                source: e.to_string(),
            })?;
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                let _ = fs::set_permissions(&target, fs::Permissions::from_mode(0o700));
            }
        }
        let file_name = segs[segs.len() - 1];
        let full_file = target.join(file_name);
        if let Ok(meta) = fs::symlink_metadata(&full_file)
            && meta.file_type().is_symlink()
        {
            return Err(VaultError::SymlinkRejected(full_file));
        }
        atomic_write_file(&target, file_name, raw, *mode)?;
    }

    Ok(VaultRestoreOutcome::Restored {
        vault: binding.kind.clone(),
        file_count: decoded_files.len(),
        raw_bytes: total_bytes,
        recovered_from_backup,
    })
}

fn compute_snapshot_fingerprint(files: &[VaultFileEntry]) -> u32 {
    let mut buf = Vec::new();
    for f in files {
        buf.extend_from_slice(&(f.rel_path.len() as u32).to_be_bytes());
        buf.extend_from_slice(f.rel_path.as_bytes());
        buf.extend_from_slice(&f.mode.to_be_bytes());
        buf.extend_from_slice(&f.size_bytes.to_be_bytes());
        buf.extend_from_slice(&f.crc32.to_be_bytes());
    }
    crc32(&buf)
}
