//! Streaming SHA-256 payload verification with strict path/symlink containment.
//!
//! Guarantees:
//! - Every payload path in `cmu-boot.toml` resolves strictly inside `boot_dir`
//!   with zero symlinks anywhere along the path and must be a regular file.
//! - `kernel`, `dtb`, and `initramfs` are verified in streaming 64 KiB chunks.
//! - `kexec_module` can be loaded and verified in one pass (`verify_and_load_kexec`)
//!   so there is zero TOCTOU window between SHA-256 verification and `SYS_init_module`.

use crate::manifest::{BootManifest, PayloadKind, SafeRelPath};
use crate::sha256::{Digest, Sha256};
use std::fmt;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};

/// Maximum kexec `.ko` module size accepted into memory (64 MiB).
pub const MAX_KEXEC_MODULE_BYTES: u64 = 64 * 1024 * 1024;

/// Verified metadata for a single chainload payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPayload {
    pub kind: PayloadKind,
    pub rel_path: SafeRelPath,
    pub resolved_path: PathBuf,
    pub size_bytes: u64,
    pub sha256: Digest,
}

/// Complete integrity verification report for all 4 payloads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerificationReport {
    pub payloads: Vec<VerifiedPayload>,
    pub total_bytes: u64,
}

/// Failure during payload resolution or SHA-256 verification (always fail-closed).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VerifyError {
    Missing {
        kind: PayloadKind,
        path: PathBuf,
    },
    SymlinkRejected {
        kind: PayloadKind,
        path: PathBuf,
    },
    NotRegularFile {
        kind: PayloadKind,
        path: PathBuf,
    },
    EscapesBootDir {
        kind: PayloadKind,
        path: PathBuf,
    },
    TooLarge {
        kind: PayloadKind,
        size: u64,
        limit: u64,
    },
    HashMismatch {
        kind: PayloadKind,
        rel_path: String,
        expected: Digest,
        actual: Digest,
    },
    Io {
        kind: PayloadKind,
        path: PathBuf,
        source: String,
    },
}

impl fmt::Display for VerifyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Missing { kind, path } => {
                write!(f, "missing payload `{kind}` at {}", path.display())
            }
            Self::SymlinkRejected { kind, path } => {
                write!(
                    f,
                    "symlink rejected while resolving payload `{kind}` at {}",
                    path.display()
                )
            }
            Self::NotRegularFile { kind, path } => {
                write!(
                    f,
                    "payload `{kind}` at {} is not a regular file",
                    path.display()
                )
            }
            Self::EscapesBootDir { kind, path } => {
                write!(
                    f,
                    "payload `{kind}` at {} escapes boot directory root",
                    path.display()
                )
            }
            Self::TooLarge { kind, size, limit } => {
                write!(
                    f,
                    "payload `{kind}` size {size} bytes exceeds safety limit of {limit} bytes"
                )
            }
            Self::HashMismatch {
                kind,
                rel_path,
                expected,
                actual,
            } => write!(
                f,
                "SHA-256 mismatch for `{kind}` ({rel_path}): expected {expected}, got {actual}"
            ),
            Self::Io { kind, path, source } => {
                write!(
                    f,
                    "I/O error verifying `{kind}` at {}: {source}",
                    path.display()
                )
            }
        }
    }
}

impl std::error::Error for VerifyError {}

/// Resolve `rel` strictly inside `boot_dir`, rejecting symlinks, non-files, and escapes.
pub fn resolve_contained_file(
    boot_dir: &Path,
    kind: PayloadKind,
    rel: &SafeRelPath,
) -> Result<PathBuf, VerifyError> {
    let canon_root = fs::canonicalize(boot_dir).map_err(|e| VerifyError::Io {
        kind,
        path: boot_dir.to_path_buf(),
        source: e.to_string(),
    })?;

    let segments: Vec<&str> = rel.segments().collect();
    let mut cur = boot_dir.to_path_buf();
    for (idx, seg) in segments.iter().enumerate() {
        cur.push(seg);
        let meta = match fs::symlink_metadata(&cur) {
            Ok(m) => m,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                return Err(VerifyError::Missing { kind, path: cur });
            }
            Err(e) => {
                return Err(VerifyError::Io {
                    kind,
                    path: cur,
                    source: e.to_string(),
                });
            }
        };
        if meta.file_type().is_symlink() {
            return Err(VerifyError::SymlinkRejected { kind, path: cur });
        }
        let is_last = idx + 1 == segments.len();
        if is_last {
            if !meta.file_type().is_file() {
                return Err(VerifyError::NotRegularFile { kind, path: cur });
            }
        } else if !meta.file_type().is_dir() {
            return Err(VerifyError::NotRegularFile { kind, path: cur });
        }
    }

    let canon_file = fs::canonicalize(&cur).map_err(|e| VerifyError::Io {
        kind,
        path: cur.clone(),
        source: e.to_string(),
    })?;
    if !canon_file.starts_with(&canon_root) {
        return Err(VerifyError::EscapesBootDir {
            kind,
            path: canon_file,
        });
    }
    Ok(canon_file)
}

/// Verify all 4 payloads using streaming 64 KiB SHA-256 (zero large allocations).
pub fn verify_all_streaming(
    boot_dir: &Path,
    manifest: &BootManifest,
) -> Result<VerificationReport, VerifyError> {
    let mut verified = Vec::with_capacity(4);
    let mut total_bytes = 0u64;

    for (kind, rel, expected) in manifest.payloads() {
        let resolved = resolve_contained_file(boot_dir, kind, rel)?;
        let mut file = File::open(&resolved).map_err(|e| VerifyError::Io {
            kind,
            path: resolved.clone(),
            source: e.to_string(),
        })?;
        let meta = file.metadata().map_err(|e| VerifyError::Io {
            kind,
            path: resolved.clone(),
            source: e.to_string(),
        })?;
        if !meta.file_type().is_file() {
            return Err(VerifyError::NotRegularFile {
                kind,
                path: resolved,
            });
        }
        let (actual, size_bytes) = Sha256::hash_reader(&mut file).map_err(|e| VerifyError::Io {
            kind,
            path: resolved.clone(),
            source: e.to_string(),
        })?;
        if !actual.ct_eq(&expected) {
            return Err(VerifyError::HashMismatch {
                kind,
                rel_path: rel.as_str().to_string(),
                expected,
                actual,
            });
        }
        total_bytes = total_bytes.saturating_add(size_bytes);
        verified.push(VerifiedPayload {
            kind,
            rel_path: rel.clone(),
            resolved_path: resolved,
            size_bytes,
            sha256: actual,
        });
    }

    Ok(VerificationReport {
        payloads: verified,
        total_bytes,
    })
}

/// Verify all 4 payloads AND return the exact verified `kexec_module` byte buffer.
///
/// Reading and hashing `kexec_module` from the same file descriptor into a single
/// bounded buffer eliminates any TOCTOU window before `SYS_init_module`.
pub fn verify_and_load_kexec(
    boot_dir: &Path,
    manifest: &BootManifest,
) -> Result<(VerificationReport, Vec<u8>), VerifyError> {
    let mut verified = Vec::with_capacity(4);
    let mut total_bytes = 0u64;
    let mut kexec_bytes: Option<Vec<u8>> = None;

    for (kind, rel, expected) in manifest.payloads() {
        let resolved = resolve_contained_file(boot_dir, kind, rel)?;
        let mut file = File::open(&resolved).map_err(|e| VerifyError::Io {
            kind,
            path: resolved.clone(),
            source: e.to_string(),
        })?;
        let meta = file.metadata().map_err(|e| VerifyError::Io {
            kind,
            path: resolved.clone(),
            source: e.to_string(),
        })?;
        if !meta.file_type().is_file() {
            return Err(VerifyError::NotRegularFile {
                kind,
                path: resolved,
            });
        }

        let (actual, size_bytes) = if kind == PayloadKind::KexecModule {
            if meta.len() > MAX_KEXEC_MODULE_BYTES {
                return Err(VerifyError::TooLarge {
                    kind,
                    size: meta.len(),
                    limit: MAX_KEXEC_MODULE_BYTES,
                });
            }
            let mut buf = Vec::with_capacity(meta.len() as usize);
            file.by_ref()
                .take(MAX_KEXEC_MODULE_BYTES + 1)
                .read_to_end(&mut buf)
                .map_err(|e| VerifyError::Io {
                    kind,
                    path: resolved.clone(),
                    source: e.to_string(),
                })?;
            if buf.len() as u64 > MAX_KEXEC_MODULE_BYTES {
                return Err(VerifyError::TooLarge {
                    kind,
                    size: buf.len() as u64,
                    limit: MAX_KEXEC_MODULE_BYTES,
                });
            }
            let digest = Sha256::hash_bytes(&buf);
            let len = buf.len() as u64;
            if !digest.ct_eq(&expected) {
                return Err(VerifyError::HashMismatch {
                    kind,
                    rel_path: rel.as_str().to_string(),
                    expected,
                    actual: digest,
                });
            }
            kexec_bytes = Some(buf);
            (digest, len)
        } else {
            let (digest, len) = Sha256::hash_reader(&mut file).map_err(|e| VerifyError::Io {
                kind,
                path: resolved.clone(),
                source: e.to_string(),
            })?;
            if !digest.ct_eq(&expected) {
                return Err(VerifyError::HashMismatch {
                    kind,
                    rel_path: rel.as_str().to_string(),
                    expected,
                    actual: digest,
                });
            }
            (digest, len)
        };

        total_bytes = total_bytes.saturating_add(size_bytes);
        verified.push(VerifiedPayload {
            kind,
            rel_path: rel.clone(),
            resolved_path: resolved,
            size_bytes,
            sha256: actual,
        });
    }

    let module_bytes = kexec_bytes.expect("PayloadKind::KexecModule is always verified");
    Ok((
        VerificationReport {
            payloads: verified,
            total_bytes,
        },
        module_bytes,
    ))
}
