//! Crash-safe atomic framing (`GLP1`), IEEE 802.3 CRC32, standard RFC 4648 base64,
//! and double-buffered `tmp -> fsync -> rename -> fsync(dir)` persistence primitives.
//!
//! Format on disk (human-inspectable & forward-compatible):
//! ```text
//! GLP1 crc32=a1b2c3d4 schema=1 gen=7 ts=1764988800
//! <UTF-8 JSON payload bytes>
//! ```
//! The CRC32 covers the exact UTF-8 payload bytes after the first newline, so:
//! - Any torn write, bit-rot, or zeroed flash block is caught before JSON parsing.
//! - Future `#[serde(default)]` schema additions never cause false CRC mismatches.

use serde::Serialize;
use serde::de::DeserializeOwned;
use std::fmt;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

/// Framing magic prefix for Greenlight Persistence v1 files.
pub const FRAME_MAGIC: &str = "GLP1";

/// Metadata header parsed from a `GLP1` framed record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    pub crc32: u32,
    pub schema: u32,
    pub generation: u64,
    pub updated_epoch_s: u64,
}

/// Outcome of loading a double-buffered `GLP1` file (`primary` + `.bak`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DoubleBufferLoad<T> {
    /// Loaded cleanly from the primary file.
    Primary { header: FrameHeader, value: T },
    /// Primary was missing or corrupt; recovered cleanly from verified `.bak`.
    RecoveredFromBackup {
        header: FrameHeader,
        value: T,
        primary_error: String,
    },
    /// Neither primary nor backup exists (fresh data partition).
    NotFound,
}

/// Errors returned by framed atomic persistence operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IntegrityError {
    Io { path: PathBuf, source: String },
    SymlinkRejected { path: PathBuf },
    TooLarge { path: PathBuf, size: u64, limit: u64 },
    InvalidFrame { path: PathBuf, reason: String },
    CrcMismatch { path: PathBuf, expected: u32, actual: u32 },
    UnsupportedSchema { path: PathBuf, got: u32, expected: u32 },
    Serialize(String),
    Deserialize { path: PathBuf, reason: String },
}

impl fmt::Display for IntegrityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io { path, source } => write!(f, "I/O error at {}: {source}", path.display()),
            Self::SymlinkRejected { path } => {
                write!(f, "symlink rejected at {}", path.display())
            }
            Self::TooLarge { path, size, limit } => {
                write!(
                    f,
                    "file {} size {size} exceeds safety cap {limit}",
                    path.display()
                )
            }
            Self::InvalidFrame { path, reason } => {
                write!(f, "invalid GLP1 frame in {}: {reason}", path.display())
            }
            Self::CrcMismatch {
                path,
                expected,
                actual,
            } => write!(
                f,
                "CRC32 mismatch in {}: expected {expected:08x}, got {actual:08x}",
                path.display()
            ),
            Self::UnsupportedSchema {
                path,
                got,
                expected,
            } => write!(
                f,
                "unsupported schema {got} in {} (expected {expected})",
                path.display()
            ),
            Self::Serialize(s) => write!(f, "serialization failed: {s}"),
            Self::Deserialize { path, reason } => {
                write!(f, "JSON decode failed for {}: {reason}", path.display())
            }
        }
    }
}

impl std::error::Error for IntegrityError {}

/// Compute standard IEEE 802.3 CRC-32 (`0xEDB88320`).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320u32 & mask);
        }
    }
    !crc
}

/// Current Unix epoch timestamp in seconds (0 if clock precedes 1970).
pub fn now_epoch_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

/// Encode a `GLP1` framed record with CRC32 over the exact JSON payload bytes.
pub fn encode_framed<T: Serialize>(
    schema: u32,
    generation: u64,
    updated_epoch_s: u64,
    value: &T,
) -> Result<(FrameHeader, Vec<u8>), IntegrityError> {
    let mut payload =
        serde_json::to_vec_pretty(value).map_err(|e| IntegrityError::Serialize(e.to_string()))?;
    payload.push(b'\n');
    let checksum = crc32(&payload);
    let header = FrameHeader {
        crc32: checksum,
        schema,
        generation,
        updated_epoch_s,
    };
    let head_line = format!(
        "{FRAME_MAGIC} crc32={checksum:08x} schema={schema} gen={generation} ts={updated_epoch_s}\n"
    );
    let mut out = Vec::with_capacity(head_line.len() + payload.len());
    out.extend_from_slice(head_line.as_bytes());
    out.extend_from_slice(&payload);
    Ok((header, out))
}

/// Decode and CRC32-verify a `GLP1` framed record.
pub fn decode_framed<T: DeserializeOwned>(
    path: &Path,
    expected_schema: u32,
    raw: &[u8],
) -> Result<(FrameHeader, T), IntegrityError> {
    let Some(nl) = raw.iter().position(|&b| b == b'\n') else {
        return Err(IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing header newline".to_string(),
        });
    };
    let head_str = std::str::from_utf8(&raw[..nl]).map_err(|e| IntegrityError::InvalidFrame {
        path: path.to_path_buf(),
        reason: format!("header is not UTF-8: {e}"),
    })?;
    let header = parse_header_line(path, head_str.trim_end_matches('\r'))?;
    if header.schema != expected_schema {
        return Err(IntegrityError::UnsupportedSchema {
            path: path.to_path_buf(),
            got: header.schema,
            expected: expected_schema,
        });
    }
    let body = &raw[nl + 1..];
    let actual_crc = crc32(body);
    if actual_crc != header.crc32 {
        return Err(IntegrityError::CrcMismatch {
            path: path.to_path_buf(),
            expected: header.crc32,
            actual: actual_crc,
        });
    }
    let value: T = serde_json::from_slice(body).map_err(|e| IntegrityError::Deserialize {
        path: path.to_path_buf(),
        reason: e.to_string(),
    })?;
    Ok((header, value))
}

fn parse_header_line(path: &Path, line: &str) -> Result<FrameHeader, IntegrityError> {
    let mut parts = line.split_whitespace();
    let magic = parts.next().unwrap_or("");
    if magic != FRAME_MAGIC {
        return Err(IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: format!("bad magic {magic:?} (expected {FRAME_MAGIC:?})"),
        });
    }

    let mut crc: Option<u32> = None;
    let mut schema: Option<u32> = None;
    let mut generation: Option<u64> = None;
    let mut ts: Option<u64> = None;

    for tok in parts {
        let Some((k, v)) = tok.split_once('=') else {
            return Err(IntegrityError::InvalidFrame {
                path: path.to_path_buf(),
                reason: format!("malformed header token {tok:?}"),
            });
        };
        match k {
            "crc32" => {
                crc = Some(u32::from_str_radix(v, 16).map_err(|_| {
                    IntegrityError::InvalidFrame {
                        path: path.to_path_buf(),
                        reason: format!("invalid crc32 {v:?}"),
                    }
                })?);
            }
            "schema" => {
                schema = Some(v.parse::<u32>().map_err(|_| IntegrityError::InvalidFrame {
                    path: path.to_path_buf(),
                    reason: format!("invalid schema {v:?}"),
                })?);
            }
            "gen" => {
                generation = Some(v.parse::<u64>().map_err(|_| IntegrityError::InvalidFrame {
                    path: path.to_path_buf(),
                    reason: format!("invalid gen {v:?}"),
                })?);
            }
            "ts" => {
                ts = Some(v.parse::<u64>().map_err(|_| IntegrityError::InvalidFrame {
                    path: path.to_path_buf(),
                    reason: format!("invalid ts {v:?}"),
                })?);
            }
            other => {
                return Err(IntegrityError::InvalidFrame {
                    path: path.to_path_buf(),
                    reason: format!("unknown header key {other:?}"),
                });
            }
        }
    }

    Ok(FrameHeader {
        crc32: crc.ok_or_else(|| IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing crc32".to_string(),
        })?,
        schema: schema.ok_or_else(|| IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing schema".to_string(),
        })?,
        generation: generation.ok_or_else(|| IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing gen".to_string(),
        })?,
        updated_epoch_s: ts.ok_or_else(|| IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing ts".to_string(),
        })?,
    })
}

/// Read a regular non-symlink file with a hard byte cap.
pub fn read_regular_bounded(path: &Path, max_bytes: u64) -> Result<Option<Vec<u8>>, IntegrityError> {
    let meta = match fs::symlink_metadata(path) {
        Ok(m) => m,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => {
            return Err(IntegrityError::Io {
                path: path.to_path_buf(),
                source: e.to_string(),
            });
        }
    };
    if meta.file_type().is_symlink() {
        return Err(IntegrityError::SymlinkRejected {
            path: path.to_path_buf(),
        });
    }
    if !meta.file_type().is_file() {
        return Err(IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "path is not a regular file".to_string(),
        });
    }
    if meta.len() > max_bytes {
        return Err(IntegrityError::TooLarge {
            path: path.to_path_buf(),
            size: meta.len(),
            limit: max_bytes,
        });
    }

    let file = File::open(path).map_err(|e| IntegrityError::Io {
        path: path.to_path_buf(),
        source: e.to_string(),
    })?;
    let mut buf = Vec::with_capacity(meta.len() as usize);
    file.take(max_bytes + 1)
        .read_to_end(&mut buf)
        .map_err(|e| IntegrityError::Io {
            path: path.to_path_buf(),
            source: e.to_string(),
        })?;
    if buf.len() as u64 > max_bytes {
        return Err(IntegrityError::TooLarge {
            path: path.to_path_buf(),
            size: buf.len() as u64,
            limit: max_bytes,
        });
    }
    Ok(Some(buf))
}

/// Atomically write `bytes` to `dir/filename`:
/// `open(tmp, mode)` -> `write_all` -> `flush` -> `fsync(tmp)` -> `rename(tmp, final)` -> `fsync(dir)`.
pub fn atomic_write_file(
    dir: &Path,
    filename: &str,
    bytes: &[u8],
    mode: u32,
) -> Result<(), IntegrityError> {
    fs::create_dir_all(dir).map_err(|e| IntegrityError::Io {
        path: dir.to_path_buf(),
        source: e.to_string(),
    })?;

    let tmp_path = dir.join(format!("{filename}.tmp"));
    let final_path = dir.join(filename);

    {
        let mut f = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .mode(mode)
            .open(&tmp_path)
            .map_err(|e| IntegrityError::Io {
                path: tmp_path.clone(),
                source: e.to_string(),
            })?;
        // Explicitly apply permissions even if tmp already existed or umask intervened.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            // Ignore EPERM/ENOTSUP on FAT32 USB drives that lack POSIX permissions.
            let _ = f.set_permissions(fs::Permissions::from_mode(mode));
        }
        f.write_all(bytes).map_err(|e| IntegrityError::Io {
            path: tmp_path.clone(),
            source: e.to_string(),
        })?;
        f.flush().map_err(|e| IntegrityError::Io {
            path: tmp_path.clone(),
            source: e.to_string(),
        })?;
        fsync_file(&f).map_err(|e| IntegrityError::Io {
            path: tmp_path.clone(),
            source: format!("fsync failed: {e}"),
        })?;
    }

    fs::rename(&tmp_path, &final_path).map_err(|e| {
        let _ = fs::remove_file(&tmp_path);
        IntegrityError::Io {
            path: final_path.clone(),
            source: format!("rename failed: {e}"),
        }
    })?;

    fsync_dir(dir).map_err(|e| IntegrityError::Io {
        path: dir.to_path_buf(),
        source: format!("fsync parent dir failed: {e}"),
    })?;

    Ok(())
}

/// Double-buffered power-loss-safe save:
/// 1. If an existing valid `filename` is present, rotate it atomically into `filename.bak`
///    (so the previous known-good state survives even if power drops during step 2).
/// 2. Atomically write & fsync the new framed payload to `filename`.
pub fn save_double_buffered<T: Serialize>(
    dir: &Path,
    filename: &str,
    schema: u32,
    generation: u64,
    value: &T,
    mode: u32,
    max_bytes: u64,
) -> Result<FrameHeader, IntegrityError> {
    let (header, encoded) = encode_framed(schema, generation, now_epoch_s(), value)?;
    let primary_path = dir.join(filename);
    let bak_name = format!("{filename}.bak");

    // Rotate existing valid primary into `.bak` before replacing primary.
    if let Ok(Some(prev_bytes)) = read_regular_bounded(&primary_path, max_bytes)
        && verify_frame_raw(&primary_path, schema, &prev_bytes).is_ok()
    {
        atomic_write_file(dir, &bak_name, &prev_bytes, mode)?;
    }

    atomic_write_file(dir, filename, &encoded, mode)?;
    Ok(header)
}

/// Load a double-buffered `GLP1` file, automatically falling back to `.bak` on corruption.
pub fn load_double_buffered<T: DeserializeOwned>(
    dir: &Path,
    filename: &str,
    expected_schema: u32,
    max_bytes: u64,
) -> Result<DoubleBufferLoad<T>, IntegrityError> {
    let primary_path = dir.join(filename);
    let bak_path = dir.join(format!("{filename}.bak"));

    let primary_err = match read_regular_bounded(&primary_path, max_bytes) {
        Ok(Some(bytes)) => match decode_framed::<T>(&primary_path, expected_schema, &bytes) {
            Ok((header, value)) => return Ok(DoubleBufferLoad::Primary { header, value }),
            Err(e) => Some(e),
        },
        Ok(None) => None,
        Err(e) => Some(e),
    };

    match read_regular_bounded(&bak_path, max_bytes) {
        Ok(Some(bak_bytes)) => {
            let (header, value) = decode_framed::<T>(&bak_path, expected_schema, &bak_bytes)?;
            let reason = primary_err
                .map(|e| e.to_string())
                .unwrap_or_else(|| "primary file missing".to_string());
            Ok(DoubleBufferLoad::RecoveredFromBackup {
                header,
                value,
                primary_error: reason,
            })
        }
        Ok(None) => match primary_err {
            Some(e) => Err(e),
            None => Ok(DoubleBufferLoad::NotFound),
        },
        Err(bak_err) => Err(primary_err.unwrap_or(bak_err)),
    }
}

fn verify_frame_raw(
    path: &Path,
    expected_schema: u32,
    raw: &[u8],
) -> Result<FrameHeader, IntegrityError> {
    let Some(nl) = raw.iter().position(|&b| b == b'\n') else {
        return Err(IntegrityError::InvalidFrame {
            path: path.to_path_buf(),
            reason: "missing header newline".to_string(),
        });
    };
    let head_str = std::str::from_utf8(&raw[..nl]).map_err(|e| IntegrityError::InvalidFrame {
        path: path.to_path_buf(),
        reason: e.to_string(),
    })?;
    let header = parse_header_line(path, head_str.trim_end_matches('\r'))?;
    if header.schema != expected_schema {
        return Err(IntegrityError::UnsupportedSchema {
            path: path.to_path_buf(),
            got: header.schema,
            expected: expected_schema,
        });
    }
    let actual_crc = crc32(&raw[nl + 1..]);
    if actual_crc != header.crc32 {
        return Err(IntegrityError::CrcMismatch {
            path: path.to_path_buf(),
            expected: header.crc32,
            actual: actual_crc,
        });
    }
    Ok(header)
}

/// Flush a regular file descriptor to stable storage.
pub fn fsync_file(file: &File) -> io::Result<()> {
    match file.sync_all() {
        Ok(()) => Ok(()),
        Err(e) if is_fullfsync_unsupported(&e) => {
            let rc = unsafe { libc::fsync(file.as_raw_fd()) };
            if rc == 0 {
                Ok(())
            } else {
                Err(io::Error::last_os_error())
            }
        }
        Err(e) => Err(e),
    }
}

/// Flush a directory file descriptor to stable storage.
pub fn fsync_dir(dir: &Path) -> io::Result<()> {
    let d = File::open(dir)?;
    let rc = unsafe { libc::fsync(d.as_raw_fd()) };
    if rc == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

#[allow(unreachable_patterns)]
fn is_fullfsync_unsupported(err: &io::Error) -> bool {
    matches!(
        err.raw_os_error(),
        Some(libc::EINVAL) | Some(libc::ENOTSUP) | Some(libc::EOPNOTSUPP)
    )
}

// ── Minimal RFC 4648 Standard Base64 Codec (zero external deps) ──────────────

const B64_ENC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn b64_encode(input: &[u8]) -> String {
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0];
        let b1 = if chunk.len() > 1 { chunk[1] } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] } else { 0 };

        out.push(B64_ENC[(b0 >> 2) as usize] as char);
        out.push(B64_ENC[(((b0 & 0x03) << 4) | (b1 >> 4)) as usize] as char);
        if chunk.len() > 1 {
            out.push(B64_ENC[(((b1 & 0x0f) << 2) | (b2 >> 6)) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(B64_ENC[(b2 & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

pub fn b64_decode(input: &str) -> Result<Vec<u8>, String> {
    let bytes = input.as_bytes();
    if !bytes.len().is_multiple_of(4) {
        return Err(format!("invalid base64 length {}", bytes.len()));
    }
    let mut out = Vec::with_capacity((bytes.len() / 4) * 3);
    let total_chunks = bytes.len() / 4;
    for (idx, chunk) in bytes.as_chunks::<4>().0.iter().enumerate() {
        let is_last = idx + 1 == total_chunks;
        let v0 = decode_b64_char(chunk[0])?;
        let v1 = decode_b64_char(chunk[1])?;
        out.push((v0 << 2) | (v1 >> 4));

        match (chunk[2], chunk[3]) {
            (b'=', b'=') => {
                if !is_last {
                    return Err("unexpected base64 padding before end".to_string());
                }
                if (v1 & 0x0f) != 0 {
                    return Err("non-zero canonical base64 padding bits".to_string());
                }
            }
            (c2, b'=') => {
                if !is_last {
                    return Err("unexpected base64 padding before end".to_string());
                }
                let v2 = decode_b64_char(c2)?;
                if (v2 & 0x03) != 0 {
                    return Err("non-zero canonical base64 padding bits".to_string());
                }
                out.push((v1 << 4) | (v2 >> 2));
            }
            (b'=', _) => {
                return Err("malformed base64 padding".to_string());
            }
            (c2, c3) => {
                let v2 = decode_b64_char(c2)?;
                let v3 = decode_b64_char(c3)?;
                out.push((v1 << 4) | (v2 >> 2));
                out.push((v2 << 6) | v3);
            }
        }
    }
    Ok(out)
}

fn decode_b64_char(b: u8) -> Result<u8, String> {
    match b {
        b'A'..=b'Z' => Ok(b - b'A'),
        b'a'..=b'z' => Ok(b - b'a' + 26),
        b'0'..=b'9' => Ok(b - b'0' + 52),
        b'+' => Ok(62),
        b'/' => Ok(63),
        other => Err(format!("invalid base64 byte 0x{other:02x}")),
    }
}
