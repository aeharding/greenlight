//! Ed25519-signed OTA & asset manifest verification, bounded RAM staging (safe across
//! Mazda Gen-1's 0.41 s ACC-OFF USB/SD power cut), and rollback-safe A/B handoff into
//! `docs/boot-spec.md` / `greenlight-boot` v1.

use crate::crypto::{
    CryptoError, Ed25519PublicKey, Ed25519Signature, Ed25519SigningKey, Sha256, Sha256Digest,
};
use crate::wifi::DEFAULT_CA_BUNDLE_PATH;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs::{self, DirBuilder, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt, PermissionsExt};
use std::path::{Component, Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

/// Supported signed OTA manifest schema version.
pub const OTA_SCHEMA_V1: u32 = 1;

/// Domain separation prefix signed by Ed25519 release keys.
pub const OTA_SIGNING_DOMAIN: &[u8] = b"greenlight-ota-v1\n";

/// Default target board identifier.
pub const MAZDA_GEN1_BOARD_ID: &str = "mazda-gen1-imx6q";

/// Default maximum total bytes allowed in RAM staging on 1 GiB DDR3 CMU (64 MiB).
pub const DEFAULT_MAX_RAM_STAGE_BYTES: u64 = 64 * 1024 * 1024;

/// Maximum signed manifest envelope size (256 KiB).
pub const MAX_MANIFEST_ENVELOPE_BYTES: u64 = 256 * 1024;

/// Streaming I/O chunk size (64 KiB) to avoid doubling peak RAM during staging/commit.
const STREAM_CHUNK_BYTES: usize = 64 * 1024;

static TMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Atomic A/B OS partition slots per `docs/boot-spec.md`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BootSlot {
    /// Partition 2 (`p2` = `/dev/sda2`)
    SlotA,
    /// Partition 3 (`p3` = `/dev/sda3`)
    SlotB,
}

impl BootSlot {
    pub fn other(self) -> Self {
        match self {
            Self::SlotA => Self::SlotB,
            Self::SlotB => Self::SlotA,
        }
    }

    pub fn boot_subdir(self) -> &'static str {
        match self {
            Self::SlotA => "boot-a",
            Self::SlotB => "boot-b",
        }
    }

    pub fn root_device(self) -> &'static str {
        match self {
            Self::SlotA => "/dev/sda2",
            Self::SlotB => "/dev/sda3",
        }
    }
}

/// Asset categories supported by Home Wi-Fi signed sync (Issue #4 Milestone 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum OtaAssetKind {
    KexecModule,
    Kernel,
    Dtb,
    Initramfs,
    FmStationDb,
    OsmTiles,
}

impl OtaAssetKind {
    pub fn is_boot_payload(self) -> bool {
        matches!(
            self,
            Self::KexecModule | Self::Kernel | Self::Dtb | Self::Initramfs
        )
    }
}

/// Single asset entry in a signed OTA manifest.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OtaAsset {
    pub kind: OtaAssetKind,
    /// Filename / relative path (strictly validated; no `..` or absolute paths).
    pub rel_path: String,
    /// Must be a valid `https://` URL — plaintext `http://` and malformed URLs are strictly rejected.
    pub url: String,
    pub size_bytes: u64,
    pub sha256: String,
}

/// Signed OTA release manifest payload (schema v1).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OtaManifest {
    pub schema: u32,
    pub release_id: String,
    /// Monotonic anti-rollback release version counter.
    pub version_code: u64,
    pub board: String,
    pub issued_epoch_s: u64,
    pub expires_epoch_s: u64,
    #[serde(default)]
    pub cmdline: Option<String>,
    pub assets: Vec<OtaAsset>,
}

/// Signed outer envelope binding `manifest_json` exact bytes to an Ed25519 release key.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SignedOtaEnvelope {
    pub key_id: String,
    pub signature_hex: String,
    pub manifest_json: String,
}

impl SignedOtaEnvelope {
    /// Sign a manifest into a canonical [`SignedOtaEnvelope`].
    pub fn sign(
        key_id: impl Into<String>,
        signing_key: &Ed25519SigningKey,
        manifest: &OtaManifest,
    ) -> Result<Self, OtaError> {
        let manifest_json =
            serde_json::to_string_pretty(manifest).map_err(|e| OtaError::Json(e.to_string()))?;
        let mut msg = Vec::with_capacity(OTA_SIGNING_DOMAIN.len() + manifest_json.len());
        msg.extend_from_slice(OTA_SIGNING_DOMAIN);
        msg.extend_from_slice(manifest_json.as_bytes());
        let sig = signing_key.sign(&msg);
        Ok(Self {
            key_id: key_id.into(),
            signature_hex: sig.to_hex(),
            manifest_json,
        })
    }
}

/// Trusted Ed25519 release signing keyring (supports multi-key rotation by `key_id`).
#[derive(Debug, Clone, Default)]
pub struct TrustedKeyring {
    keys: BTreeMap<String, Ed25519PublicKey>,
}

impl TrustedKeyring {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_key(&mut self, key_id: impl Into<String>, key: Ed25519PublicKey) {
        self.keys.insert(key_id.into(), key);
    }

    pub fn get(&self, key_id: &str) -> Option<&Ed25519PublicKey> {
        self.keys.get(key_id)
    }
}

/// Verification policy applied to every incoming signed OTA manifest.
#[derive(Debug, Clone)]
pub struct OtaVerifyPolicy {
    pub expected_board: String,
    pub current_version_code: u64,
    /// Current verified UTC epoch seconds (`0` is rejected unless `allow_unverified_clock` is explicitly `true`).
    pub now_epoch_s: u64,
    /// Explicit opt-in to skip expiry checks when RTC/TLS time is unavailable (`now_epoch_s == 0`).
    /// Defaults to `false` (fail closed).
    pub allow_unverified_clock: bool,
    pub max_total_bytes: u64,
    pub allow_downgrade: bool,
}

impl Default for OtaVerifyPolicy {
    fn default() -> Self {
        Self {
            expected_board: MAZDA_GEN1_BOARD_ID.to_string(),
            current_version_code: 0,
            now_epoch_s: 0,
            allow_unverified_clock: false,
            max_total_bytes: DEFAULT_MAX_RAM_STAGE_BYTES,
            allow_downgrade: false,
        }
    }
}

/// Errors produced during OTA verification, RAM staging, or A/B commit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OtaError {
    UntrustedKeyId(String),
    Crypto(CryptoError),
    Json(String),
    UnsupportedSchema {
        got: u32,
        expected: u32,
    },
    InvalidManifestField {
        field: String,
        reason: String,
    },
    BoardMismatch {
        got: String,
        expected: String,
    },
    RollbackRejected {
        incoming: u64,
        current: u64,
    },
    UnverifiedClock,
    ManifestExpired {
        expires: u64,
        now: u64,
    },
    InsecureUrl(String),
    UnsafePath(String),
    DuplicateAsset(String),
    EmptyAssets,
    BudgetExceeded {
        total_bytes: u64,
        limit: u64,
    },
    SizeMismatch {
        rel_path: String,
        expected: u64,
        actual: u64,
    },
    HashMismatch {
        rel_path: String,
        expected: String,
        actual: String,
    },
    IncompleteBootBundle(String),
    Transport(String),
    Io(String),
}

impl fmt::Display for OtaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UntrustedKeyId(id) => write!(f, "untrusted OTA signing key_id {id:?}"),
            Self::Crypto(e) => write!(f, "OTA cryptographic verification failed: {e}"),
            Self::Json(s) => write!(f, "OTA JSON error: {s}"),
            Self::UnsupportedSchema { got, expected } => {
                write!(f, "unsupported OTA schema {got} (expected {expected})")
            }
            Self::InvalidManifestField { field, reason } => {
                write!(f, "invalid OTA manifest field `{field}`: {reason}")
            }
            Self::BoardMismatch { got, expected } => {
                write!(f, "OTA board mismatch: got {got:?}, expected {expected:?}")
            }
            Self::RollbackRejected { incoming, current } => write!(
                f,
                "OTA anti-rollback rejected version_code {incoming} <= current {current}"
            ),
            Self::UnverifiedClock => write!(
                f,
                "OTA verification requires a valid wall-clock epoch (now_epoch_s > 0) unless allow_unverified_clock is explicitly enabled"
            ),
            Self::ManifestExpired { expires, now } => {
                write!(f, "OTA manifest expired at {expires} (now={now})")
            }
            Self::InsecureUrl(u) => {
                write!(
                    f,
                    "OTA URL must be a valid https:// URL with host (got {u:?})"
                )
            }
            Self::UnsafePath(p) => write!(f, "unsafe OTA asset relative path {p:?}"),
            Self::DuplicateAsset(s) => write!(f, "duplicate or colliding OTA asset: {s}"),
            Self::EmptyAssets => write!(f, "OTA manifest contains zero assets"),
            Self::BudgetExceeded { total_bytes, limit } => write!(
                f,
                "OTA payload total {total_bytes} bytes exceeds limit {limit}"
            ),
            Self::SizeMismatch {
                rel_path,
                expected,
                actual,
            } => write!(
                f,
                "OTA asset `{rel_path}` size mismatch: expected {expected}, got {actual}"
            ),
            Self::HashMismatch {
                rel_path,
                expected,
                actual,
            } => write!(
                f,
                "OTA asset `{rel_path}` SHA-256 mismatch: expected {expected}, got {actual}"
            ),
            Self::IncompleteBootBundle(s) => write!(f, "incomplete A/B boot bundle: {s}"),
            Self::Transport(s) => write!(f, "OTA transport error: {s}"),
            Self::Io(s) => write!(f, "OTA I/O error: {s}"),
        }
    }
}

impl std::error::Error for OtaError {}

impl From<CryptoError> for OtaError {
    fn from(e: CryptoError) -> Self {
        Self::Crypto(e)
    }
}

fn validate_no_control_chars(
    field: &str,
    value: &str,
    require_non_empty: bool,
) -> Result<(), OtaError> {
    if require_non_empty && value.trim().is_empty() {
        return Err(OtaError::InvalidManifestField {
            field: field.to_string(),
            reason: "must not be empty".to_string(),
        });
    }
    if value.bytes().any(|b| b < 0x20 || b == 0x7f) {
        return Err(OtaError::InvalidManifestField {
            field: field.to_string(),
            reason: "ASCII control characters (including newline/CR/NUL) are forbidden".to_string(),
        });
    }
    Ok(())
}

/// Validate that `url` is a clean `https://` URL with printable ASCII characters and a valid host.
pub fn validate_https_url(url: &str) -> Result<(), OtaError> {
    let Some(rest) = url.strip_prefix("https://") else {
        return Err(OtaError::InsecureUrl(url.to_string()));
    };
    if rest.is_empty() || !url.bytes().all(|b| (0x21..=0x7e).contains(&b)) {
        return Err(OtaError::InsecureUrl(url.to_string()));
    }
    let authority_end = rest.find(['/', '?', '#']).unwrap_or(rest.len());
    let authority = &rest[..authority_end];
    if authority.is_empty() || authority.contains('@') {
        return Err(OtaError::InsecureUrl(url.to_string()));
    }

    let (host, port_opt) = if let Some(after_lbracket) = authority.strip_prefix('[') {
        let Some(rbracket) = after_lbracket.find(']') else {
            return Err(OtaError::InsecureUrl(url.to_string()));
        };
        let host = &after_lbracket[..rbracket];
        let tail = &after_lbracket[rbracket + 1..];
        if tail.is_empty() {
            (host, None)
        } else if let Some(port) = tail.strip_prefix(':') {
            (host, Some(port))
        } else {
            return Err(OtaError::InsecureUrl(url.to_string()));
        }
    } else if let Some((h, p)) = authority.rsplit_once(':') {
        if h.contains(':') {
            return Err(OtaError::InsecureUrl(url.to_string()));
        }
        (h, Some(p))
    } else {
        (authority, None)
    };

    if host.is_empty()
        || host.starts_with('-')
        || host.starts_with('.')
        || host.ends_with('.')
        || host.contains("..")
        || !host
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b':'))
    {
        return Err(OtaError::InsecureUrl(url.to_string()));
    }

    if let Some(port_str) = port_opt {
        let port: u16 = port_str
            .parse()
            .map_err(|_| OtaError::InsecureUrl(url.to_string()))?;
        if port == 0 {
            return Err(OtaError::InsecureUrl(url.to_string()));
        }
    }
    Ok(())
}

/// Strictly verify an Ed25519 [`SignedOtaEnvelope`] against `keyring` and `policy`.
pub fn verify_signed_envelope(
    envelope: &SignedOtaEnvelope,
    keyring: &TrustedKeyring,
    policy: &OtaVerifyPolicy,
) -> Result<OtaManifest, OtaError> {
    if envelope.manifest_json.len() as u64 > MAX_MANIFEST_ENVELOPE_BYTES {
        return Err(OtaError::BudgetExceeded {
            total_bytes: envelope.manifest_json.len() as u64,
            limit: MAX_MANIFEST_ENVELOPE_BYTES,
        });
    }

    let pubkey = keyring
        .get(&envelope.key_id)
        .ok_or_else(|| OtaError::UntrustedKeyId(envelope.key_id.clone()))?;
    let sig = Ed25519Signature::from_hex(&envelope.signature_hex)?;

    let mut msg = Vec::with_capacity(OTA_SIGNING_DOMAIN.len() + envelope.manifest_json.len());
    msg.extend_from_slice(OTA_SIGNING_DOMAIN);
    msg.extend_from_slice(envelope.manifest_json.as_bytes());
    pubkey.verify(&msg, &sig)?;

    let manifest: OtaManifest =
        serde_json::from_str(&envelope.manifest_json).map_err(|e| OtaError::Json(e.to_string()))?;

    if manifest.schema != OTA_SCHEMA_V1 {
        return Err(OtaError::UnsupportedSchema {
            got: manifest.schema,
            expected: OTA_SCHEMA_V1,
        });
    }

    // Reject ASCII control characters (prevent TOML comment/key injection).
    validate_no_control_chars("release_id", &manifest.release_id, true)?;
    validate_no_control_chars("board", &manifest.board, true)?;
    if let Some(ref cmd) = manifest.cmdline {
        validate_no_control_chars("cmdline", cmd, false)?;
    }

    if manifest.board != policy.expected_board {
        return Err(OtaError::BoardMismatch {
            got: manifest.board,
            expected: policy.expected_board.clone(),
        });
    }
    if !policy.allow_downgrade && manifest.version_code <= policy.current_version_code {
        return Err(OtaError::RollbackRejected {
            incoming: manifest.version_code,
            current: policy.current_version_code,
        });
    }
    if manifest.issued_epoch_s == 0 || manifest.expires_epoch_s < manifest.issued_epoch_s {
        return Err(OtaError::InvalidManifestField {
            field: "expires_epoch_s".to_string(),
            reason: format!(
                "invalid validity window (issued={}, expires={})",
                manifest.issued_epoch_s, manifest.expires_epoch_s
            ),
        });
    }
    if policy.now_epoch_s == 0 {
        if !policy.allow_unverified_clock {
            return Err(OtaError::UnverifiedClock);
        }
    } else if policy.now_epoch_s > manifest.expires_epoch_s {
        return Err(OtaError::ManifestExpired {
            expires: manifest.expires_epoch_s,
            now: policy.now_epoch_s,
        });
    }
    if manifest.assets.is_empty() {
        return Err(OtaError::EmptyAssets);
    }

    let mut total_bytes = 0u64;
    let mut seen_rel_paths = BTreeSet::new();
    let mut seen_boot_kinds = BTreeSet::new();
    let mut seen_boot_basenames = BTreeSet::new();

    for asset in &manifest.assets {
        validate_safe_rel_path(&asset.rel_path)?;
        if !seen_rel_paths.insert(asset.rel_path.as_str()) {
            return Err(OtaError::DuplicateAsset(format!(
                "duplicate rel_path {:?}",
                asset.rel_path
            )));
        }
        if asset.kind.is_boot_payload() {
            if !seen_boot_kinds.insert(asset.kind) {
                return Err(OtaError::DuplicateAsset(format!(
                    "duplicate boot payload kind {:?}",
                    asset.kind
                )));
            }
            let fname = Path::new(&asset.rel_path)
                .file_name()
                .and_then(|n| n.to_str())
                .ok_or_else(|| OtaError::UnsafePath(asset.rel_path.clone()))?;
            if !seen_boot_basenames.insert(fname) {
                return Err(OtaError::DuplicateAsset(format!(
                    "colliding boot payload basename {fname:?}"
                )));
            }
        }
        validate_https_url(&asset.url)?;
        let _ = Sha256Digest::from_hex(&asset.sha256)?;
        total_bytes = total_bytes.saturating_add(asset.size_bytes);
    }
    if total_bytes > policy.max_total_bytes {
        return Err(OtaError::BudgetExceeded {
            total_bytes,
            limit: policy.max_total_bytes,
        });
    }

    Ok(manifest)
}

/// Validate a clean POSIX relative path (zero `..`, `.`, leading `/`, `\`, `:`, or control chars).
pub fn validate_safe_rel_path(raw: &str) -> Result<(), OtaError> {
    if raw.is_empty()
        || raw.starts_with('/')
        || raw.ends_with('/')
        || raw.contains('\\')
        || raw.contains(':')
        || raw.bytes().any(|b| b < 0x20 || b == 0x7f)
    {
        return Err(OtaError::UnsafePath(raw.to_string()));
    }
    for seg in raw.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." {
            return Err(OtaError::UnsafePath(raw.to_string()));
        }
    }
    for comp in Path::new(raw).components() {
        if !matches!(comp, Component::Normal(_)) {
            return Err(OtaError::UnsafePath(raw.to_string()));
        }
    }
    Ok(())
}

/// Testable HTTPS fetch boundary for downloading signed manifests and assets.
///
/// ## Milestone 3 Linux HTTPS Transport Hardening Contract
/// Any production Linux implementation (e.g. `curl` subprocess or Rust TLS client) MUST enforce:
/// - TLS 1.2+ only (`--tlsv1.2`)
/// - Pinned/system CA bundle (`--cacert <ca_bundle_path>`)
/// - HTTPS-only protocol & redirects (`--proto =https --proto-redir =https`)
/// - Strict response size cap (`--max-filesize <max_bytes>`)
/// - Explicit `--` option terminator immediately before the URL argument
pub trait OtaTransport: Send {
    fn fetch_bytes(&mut self, url: &str, max_bytes: u64) -> Result<Vec<u8>, OtaError>;

    /// Stream an HTTPS asset into `writer` with a strict `max_bytes` upper bound.
    /// Production transports should override this to stream in 64 KiB chunks without
    /// buffering multi-megabyte payloads on the heap.
    fn fetch_to_writer(
        &mut self,
        url: &str,
        max_bytes: u64,
        writer: &mut dyn Write,
    ) -> Result<u64, OtaError> {
        let data = self.fetch_bytes(url, max_bytes)?;
        if data.len() as u64 > max_bytes {
            return Err(OtaError::BudgetExceeded {
                total_bytes: data.len() as u64,
                limit: max_bytes,
            });
        }
        writer
            .write_all(&data)
            .map_err(|e| OtaError::Io(e.to_string()))?;
        Ok(data.len() as u64)
    }
}

/// A single asset downloaded and SHA-256-verified inside the RAM staging directory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StagedAsset {
    pub kind: OtaAssetKind,
    pub rel_path: String,
    pub staged_path: PathBuf,
    pub size_bytes: u64,
    pub sha256: Sha256Digest,
}

/// Complete Ed25519 + SHA-256 verified release staged in RAM (`/dev/shm/greenlight-ota-stage`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StagedRelease {
    pub manifest: OtaManifest,
    pub stage_dir: PathBuf,
    pub assets: Vec<StagedAsset>,
    pub total_bytes: u64,
}

/// RAII cleanup guard that deletes `ram_stage_dir` on any early return or panic unless disarmed.
struct StageDirGuard<'a> {
    dir: &'a Path,
    armed: bool,
}

impl Drop for StageDirGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            let _ = fs::remove_dir_all(self.dir);
        }
    }
}

/// RAII cleanup guard that unlinks a unique temporary file on error unless disarmed after rename.
struct TempFileGuard {
    path: PathBuf,
    armed: bool,
}

impl Drop for TempFileGuard {
    fn drop(&mut self) {
        if self.armed {
            let _ = fs::remove_file(&self.path);
        }
    }
}

/// Streaming writer that hashes every byte via SHA-256 and enforces a strict byte cap while writing.
struct BoundedHashingWriter<W: Write> {
    inner: W,
    hasher: Sha256,
    written: u64,
    max_bytes: u64,
    overflowed: bool,
}

impl<W: Write> BoundedHashingWriter<W> {
    fn new(inner: W, max_bytes: u64) -> Self {
        Self {
            inner,
            hasher: Sha256::new(),
            written: 0,
            max_bytes,
            overflowed: false,
        }
    }

    fn finish(mut self) -> io::Result<(W, Sha256Digest, u64)> {
        self.inner.flush()?;
        Ok((self.inner, self.hasher.finalize(), self.written))
    }
}

impl<W: Write> Write for BoundedHashingWriter<W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let next = self.written.saturating_add(buf.len() as u64);
        if next > self.max_bytes {
            self.overflowed = true;
            return Err(io::Error::new(
                io::ErrorKind::FileTooLarge,
                format!("stream exceeded max_bytes ({})", self.max_bytes),
            ));
        }
        self.inner.write_all(buf)?;
        self.hasher.update(buf);
        self.written = next;
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

fn create_secure_stage_dir(dir: &Path) -> Result<(), OtaError> {
    DirBuilder::new()
        .recursive(true)
        .mode(0o700)
        .create(dir)
        .map_err(|e| OtaError::Io(format!("mkdir {}: {e}", dir.display())))?;
    let fd = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_DIRECTORY | libc::O_CLOEXEC)
        .open(dir)
        .map_err(|e| OtaError::Io(format!("open dir {}: {e}", dir.display())))?;
    fd.set_permissions(fs::Permissions::from_mode(0o700))
        .map_err(|e| OtaError::Io(format!("chmod 0700 {}: {e}", dir.display())))?;
    Ok(())
}

/// Phase 1: Fetch, Ed25519-verify, stream-download, and SHA-256-verify an OTA release into RAM staging.
///
/// Safe to execute during post-drive VIP power hold AFTER external SD/USB loses power at 0.41 s.
/// Creates `ram_stage_dir` with `0700` permissions, stages assets via `O_NOFOLLOW | O_EXCL | 0600`
/// using streaming 64 KiB hashing, and cleans up `ram_stage_dir` via an RAII drop-guard on ANY failure.
pub fn stage_verified_release_in_ram(
    manifest_url: &str,
    ram_stage_dir: &Path,
    keyring: &TrustedKeyring,
    policy: &OtaVerifyPolicy,
    transport: &mut dyn OtaTransport,
) -> Result<StagedRelease, OtaError> {
    validate_https_url(manifest_url)?;

    let raw_env = transport.fetch_bytes(manifest_url, MAX_MANIFEST_ENVELOPE_BYTES)?;
    if raw_env.len() as u64 > MAX_MANIFEST_ENVELOPE_BYTES {
        return Err(OtaError::BudgetExceeded {
            total_bytes: raw_env.len() as u64,
            limit: MAX_MANIFEST_ENVELOPE_BYTES,
        });
    }
    let envelope: SignedOtaEnvelope =
        serde_json::from_slice(&raw_env).map_err(|e| OtaError::Json(e.to_string()))?;
    let manifest = verify_signed_envelope(&envelope, keyring, policy)?;

    let _ = fs::remove_dir_all(ram_stage_dir);
    create_secure_stage_dir(ram_stage_dir)?;
    let mut stage_guard = StageDirGuard {
        dir: ram_stage_dir,
        armed: true,
    };

    let mut staged = Vec::with_capacity(manifest.assets.len());
    let mut total_bytes = 0u64;

    for asset in &manifest.assets {
        let expected_digest = Sha256Digest::from_hex(&asset.sha256)?;
        let dst = ram_stage_dir.join(&asset.rel_path);
        if let Some(parent) = dst.parent()
            && parent != ram_stage_dir
        {
            create_secure_stage_dir(parent)?;
        }

        let dst_file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(&dst)
            .map_err(|e| OtaError::Io(format!("create staged {}: {e}", dst.display())))?;
        dst_file
            .set_permissions(fs::Permissions::from_mode(0o600))
            .map_err(|e| OtaError::Io(format!("fchmod 0600 {}: {e}", dst.display())))?;

        let mut writer = BoundedHashingWriter::new(dst_file, asset.size_bytes);
        if let Err(e) = transport.fetch_to_writer(&asset.url, asset.size_bytes, &mut writer) {
            if writer.overflowed {
                return Err(OtaError::BudgetExceeded {
                    total_bytes: asset.size_bytes.saturating_add(1),
                    limit: asset.size_bytes,
                });
            }
            return Err(e);
        }

        let (_file, actual_digest, actual_len) = writer
            .finish()
            .map_err(|e| OtaError::Io(format!("flush staged {}: {e}", dst.display())))?;
        if actual_len != asset.size_bytes {
            return Err(OtaError::SizeMismatch {
                rel_path: asset.rel_path.clone(),
                expected: asset.size_bytes,
                actual: actual_len,
            });
        }
        if !actual_digest.ct_eq(&expected_digest) {
            return Err(OtaError::HashMismatch {
                rel_path: asset.rel_path.clone(),
                expected: expected_digest.to_hex(),
                actual: actual_digest.to_hex(),
            });
        }

        total_bytes = total_bytes.saturating_add(asset.size_bytes);
        staged.push(StagedAsset {
            kind: asset.kind,
            rel_path: asset.rel_path.clone(),
            staged_path: dst,
            size_bytes: asset.size_bytes,
            sha256: actual_digest,
        });
    }

    stage_guard.armed = false;
    Ok(StagedRelease {
        manifest,
        stage_dir: ram_stage_dir.to_path_buf(),
        assets: staged,
        total_bytes,
    })
}

/// Summary of an atomic A/B commit onto the FAT32 `CMUBOOT` partition (`docs/boot-spec.md`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AbCommitResult {
    pub target_slot: BootSlot,
    pub manifest_path: PathBuf,
    pub release_id: String,
    pub version_code: u64,
}

/// Phase 2: Commit a RAM-staged verified boot release onto the **inactive A/B slot** of
/// `cmuboot_dir` and atomically switch `cmu-boot.toml` (`schema = 1`, `max_unsettled_boots = 2`).
///
/// Only called while the removable `CMUBOOT` SD partition is powered and writable (ACC ON
/// in driveway, driver return before sleep, or B+-powered bench). Never writes to internal flash!
///
/// ## Scope of Committed Assets
/// This function commits strictly the 4 A/B chainload boot payloads (`KexecModule`, `Kernel`,
/// `Dtb`, `Initramfs`) into `CMUBOOT/boot-a/` or `CMUBOOT/boot-b/`, writes `cmu-boot.toml`
/// atomically, and resets `cmu-boot.state` so `greenlight-boot` begins with a fresh
/// `max_unsettled_boots` budget. Non-boot data assets (`OtaAssetKind::FmStationDb` and
/// `OtaAssetKind::OsmTiles`) remain verified inside `staged.stage_dir` and are **not**
/// committed onto `CMUBOOT` by this function (they are persisted separately onto data
/// partition `p4` via `greenlight-persist`).
pub fn commit_staged_release_to_cmuboot(
    staged: &StagedRelease,
    cmuboot_dir: &Path,
    active_slot: BootSlot,
) -> Result<AbCommitResult, OtaError> {
    // Re-validate manifest text fields against control-char / TOML injection (defense in depth).
    validate_no_control_chars("release_id", &staged.manifest.release_id, true)?;
    validate_no_control_chars("board", &staged.manifest.board, true)?;
    if let Some(ref cmd) = staged.manifest.cmdline {
        validate_no_control_chars("cmdline", cmd, false)?;
    }

    let kexec = find_unique_boot_asset(staged, OtaAssetKind::KexecModule)?;
    let kernel = find_unique_boot_asset(staged, OtaAssetKind::Kernel)?;
    let dtb = find_unique_boot_asset(staged, OtaAssetKind::Dtb)?;
    let initramfs = find_unique_boot_asset(staged, OtaAssetKind::Initramfs)?;

    // Reject colliding boot payload basenames before writing to the flat slot directory.
    let mut boot_basenames = BTreeSet::new();
    for asset in [kexec, kernel, dtb, initramfs] {
        let fname = Path::new(&asset.rel_path)
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or_else(|| OtaError::UnsafePath(asset.rel_path.clone()))?;
        if !boot_basenames.insert(fname) {
            return Err(OtaError::DuplicateAsset(format!(
                "colliding boot payload basename {fname:?}"
            )));
        }
    }

    let target_slot = active_slot.other();
    let expected_root = format!("root={}", target_slot.root_device());
    let cmdline = match staged.manifest.cmdline {
        Some(ref custom) => {
            for token in custom.split_ascii_whitespace() {
                if let Some(root_val) = token.strip_prefix("root=")
                    && root_val != target_slot.root_device()
                {
                    return Err(OtaError::InvalidManifestField {
                        field: "cmdline".to_string(),
                        reason: format!(
                            "conflicting `root={root_val}` does not match target inactive slot `{expected_root}`"
                        ),
                    });
                }
            }
            custom.clone()
        }
        None => format!(
            "console=ttymxc1,115200 cma=128M loglevel=3 clk_ignore_unused {} ro rdinit=/init",
            expected_root
        ),
    };

    let subdir = target_slot.boot_subdir();
    let slot_dir = cmuboot_dir.join(subdir);
    fs::create_dir_all(&slot_dir).map_err(|e| OtaError::Io(e.to_string()))?;
    fsync_dir(cmuboot_dir).map_err(|e| OtaError::Io(e.to_string()))?;

    let kexec_rel = stream_copy_and_verify_payload(kexec, cmuboot_dir, subdir)?;
    let kernel_rel = stream_copy_and_verify_payload(kernel, cmuboot_dir, subdir)?;
    let dtb_rel = stream_copy_and_verify_payload(dtb, cmuboot_dir, subdir)?;
    let initramfs_rel = stream_copy_and_verify_payload(initramfs, cmuboot_dir, subdir)?;

    let safe_release = escape_toml(&staged.manifest.release_id);
    let safe_board = escape_toml(&staged.manifest.board);
    let safe_cmdline = escape_toml(&cmdline);

    // Emit schema-v1 `cmu-boot.toml` matching `docs/boot-spec.md` & `greenlight-boot`!
    let toml = format!(
        "\
# Greenlight OS OTA A/B Chainload Descriptor (greenlight-boot v1)
# Release: {} (version_code={}, slot={:?})
schema = 1
name = \"{}\"
board = \"{}\"

kexec_module = \"{}\"
kernel = \"{}\"
dtb = \"{}\"
initramfs = \"{}\"
cmdline = \"{}\"

[sha256]
kexec_module = \"{}\"
kernel = \"{}\"
dtb = \"{}\"
initramfs = \"{}\"

[safety]
max_unsettled_boots = 2
defer_on_reverse = true
escape_hatch = \"hold-back\"
",
        safe_release,
        staged.manifest.version_code,
        target_slot,
        safe_release,
        safe_board,
        kexec_rel,
        kernel_rel,
        dtb_rel,
        initramfs_rel,
        safe_cmdline,
        kexec.sha256.to_hex(),
        kernel.sha256.to_hex(),
        dtb.sha256.to_hex(),
        initramfs.sha256.to_hex(),
    );

    atomic_write_sync(cmuboot_dir, "cmu-boot.toml", toml.as_bytes())?;

    // Reset `cmu-boot.state` so `greenlight-boot` gives the newly committed A/B slot a
    // clean fresh `max_unsettled_boots` attempt budget (and clears any stale/exhausted state).
    let state_path = cmuboot_dir.join("cmu-boot.state");
    match fs::remove_file(&state_path) {
        Ok(()) => {
            fsync_dir(cmuboot_dir).map_err(|e| OtaError::Io(e.to_string()))?;
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(OtaError::Io(e.to_string())),
    }

    Ok(AbCommitResult {
        target_slot,
        manifest_path: cmuboot_dir.join("cmu-boot.toml"),
        release_id: staged.manifest.release_id.clone(),
        version_code: staged.manifest.version_code,
    })
}

fn find_unique_boot_asset(
    staged: &StagedRelease,
    kind: OtaAssetKind,
) -> Result<&StagedAsset, OtaError> {
    let mut matches = staged.assets.iter().filter(|a| a.kind == kind);
    let Some(first) = matches.next() else {
        return Err(OtaError::IncompleteBootBundle(format!(
            "missing required {kind:?} asset"
        )));
    };
    if matches.next().is_some() {
        return Err(OtaError::DuplicateAsset(format!(
            "multiple {kind:?} boot payload assets present"
        )));
    }
    Ok(first)
}

fn unique_tmp_path(dir: &Path, filename: &str) -> PathBuf {
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    dir.join(format!("{filename}.tmp.{}.{seq}", std::process::id()))
}

/// Stream a RAM-staged payload to the target `CMUBOOT` slot directory in 64 KiB chunks while
/// computing SHA-256 on the exact bytes written; atomically renames ONLY after size & digest match.
fn stream_copy_and_verify_payload(
    asset: &StagedAsset,
    cmuboot_dir: &Path,
    subdir: &str,
) -> Result<String, OtaError> {
    let fname = Path::new(&asset.rel_path)
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| OtaError::UnsafePath(asset.rel_path.clone()))?;
    let rel_out = format!("{subdir}/{fname}");
    validate_safe_rel_path(&rel_out)?;

    let src_file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(&asset.staged_path)
        .map_err(|e| OtaError::Io(e.to_string()))?;
    let meta = src_file
        .metadata()
        .map_err(|e| OtaError::Io(e.to_string()))?;
    if !meta.file_type().is_file() {
        return Err(OtaError::Io(format!(
            "staged asset {} is not a regular file",
            asset.staged_path.display()
        )));
    }

    let slot_dir = cmuboot_dir.join(subdir);
    let tmp_path = unique_tmp_path(&slot_dir, fname);
    let dst_path = slot_dir.join(fname);
    let mut tmp_guard = TempFileGuard {
        path: tmp_path.clone(),
        armed: true,
    };

    {
        let mut tmp_file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(&tmp_path)
            .map_err(|e| OtaError::Io(e.to_string()))?;

        let mut reader = src_file.take(asset.size_bytes.saturating_add(1));
        let mut hasher = Sha256::new();
        let mut buf = vec![0u8; STREAM_CHUNK_BYTES];
        let mut total = 0u64;

        loop {
            let n = reader
                .read(&mut buf)
                .map_err(|e| OtaError::Io(e.to_string()))?;
            if n == 0 {
                break;
            }
            total = total.saturating_add(n as u64);
            if total > asset.size_bytes {
                return Err(OtaError::SizeMismatch {
                    rel_path: asset.rel_path.clone(),
                    expected: asset.size_bytes,
                    actual: total,
                });
            }
            hasher.update(&buf[..n]);
            tmp_file
                .write_all(&buf[..n])
                .map_err(|e| OtaError::Io(e.to_string()))?;
        }

        if total != asset.size_bytes {
            return Err(OtaError::SizeMismatch {
                rel_path: asset.rel_path.clone(),
                expected: asset.size_bytes,
                actual: total,
            });
        }
        let actual = hasher.finalize();
        if !actual.ct_eq(&asset.sha256) {
            return Err(OtaError::HashMismatch {
                rel_path: asset.rel_path.clone(),
                expected: asset.sha256.to_hex(),
                actual: actual.to_hex(),
            });
        }

        tmp_file.flush().map_err(|e| OtaError::Io(e.to_string()))?;
        fsync_file(&tmp_file).map_err(|e| OtaError::Io(e.to_string()))?;
    }

    fs::rename(&tmp_path, &dst_path).map_err(|e| OtaError::Io(e.to_string()))?;
    tmp_guard.armed = false;
    fsync_dir(&slot_dir).map_err(|e| OtaError::Io(e.to_string()))?;
    Ok(rel_out)
}

pub fn atomic_write_sync(dir: &Path, filename: &str, bytes: &[u8]) -> Result<(), OtaError> {
    let tmp = unique_tmp_path(dir, filename);
    let dst = dir.join(filename);
    let mut tmp_guard = TempFileGuard {
        path: tmp.clone(),
        armed: true,
    };

    {
        let mut f = OpenOptions::new()
            .create_new(true)
            .write(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(&tmp)
            .map_err(|e| OtaError::Io(e.to_string()))?;
        f.write_all(bytes)
            .map_err(|e| OtaError::Io(e.to_string()))?;
        f.flush().map_err(|e| OtaError::Io(e.to_string()))?;
        fsync_file(&f).map_err(|e| OtaError::Io(e.to_string()))?;
    }

    fs::rename(&tmp, &dst).map_err(|e| OtaError::Io(e.to_string()))?;
    tmp_guard.armed = false;
    fsync_dir(dir).map_err(|e| OtaError::Io(e.to_string()))?;
    Ok(())
}

fn fsync_file(file: &File) -> io::Result<()> {
    match file.sync_all() {
        Ok(()) => Ok(()),
        Err(e) if is_fullfsync_unsupported(&e) => {
            // SAFETY: `file.as_raw_fd()` is a valid open file descriptor owned by `file`.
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

fn fsync_dir(dir: &Path) -> io::Result<()> {
    let d = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_DIRECTORY | libc::O_CLOEXEC)
        .open(dir)?;
    // SAFETY: `d.as_raw_fd()` is a valid open directory fd opened with `O_NOFOLLOW | O_DIRECTORY`.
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

fn escape_toml(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 || c == '\x7f' => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out
}

/// Default `curl` binary invoked by [`CurlOtaTransport`].
pub const DEFAULT_CURL_BIN: &str = "curl";

/// Default TCP/TLS connect timeout for HTTPS OTA downloads (10 s).
pub const DEFAULT_CURL_CONNECT_TIMEOUT_SECS: u64 = 10;

/// Maximum allowable TCP/TLS connect timeout (60 s).
pub const MAX_CURL_CONNECT_TIMEOUT_SECS: u64 = 60;

/// Default overall transfer timeout per HTTPS request (45 s, inside post-drive hold budget).
pub const DEFAULT_CURL_MAX_TIME_SECS: u64 = 45;

/// Maximum allowable overall transfer timeout per HTTPS request (120 s).
pub const MAX_CURL_MAX_TIME_SECS: u64 = 120;

/// Default maximum HTTPS-only redirect hops (`--max-redirs`).
pub const DEFAULT_CURL_MAX_REDIRS: u8 = 3;

/// Maximum allowable HTTPS-only redirect hops.
pub const MAX_CURL_MAX_REDIRS: u8 = 5;

/// Upper bound on captured `curl` stderr diagnostic bytes (4 KiB).
const MAX_CURL_STDERR_BYTES: usize = 4_096;

/// `libcurl` exit code for `CURLE_FILESIZE_EXCEEDED`.
const CURL_EXIT_FILESIZE_EXCEEDED: i32 = 63;

/// Configuration for the production hardened [`CurlOtaTransport`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CurlOtaConfig {
    /// Executable path or name for `curl` (default `"curl"`).
    pub curl_bin: PathBuf,
    /// Absolute path to a non-symlink PEM CA bundle (default `"/etc/ssl/certs/ca-certificates.crt"`).
    pub ca_bundle_path: PathBuf,
    /// Connect timeout in seconds (clamped `1..=60`, default `10`).
    pub connect_timeout_secs: u64,
    /// Overall request timeout in seconds (clamped `1..=120`, default `45`).
    pub max_time_secs: u64,
    /// Maximum HTTPS-only redirects (clamped `0..=5`, default `3`).
    pub max_redirs: u8,
    /// Optional network interface binding passed via `--interface` (e.g. `Some("wlan0".into())`).
    pub interface: Option<String>,
}

impl Default for CurlOtaConfig {
    fn default() -> Self {
        Self {
            curl_bin: PathBuf::from(DEFAULT_CURL_BIN),
            ca_bundle_path: PathBuf::from(DEFAULT_CA_BUNDLE_PATH),
            connect_timeout_secs: DEFAULT_CURL_CONNECT_TIMEOUT_SECS,
            max_time_secs: DEFAULT_CURL_MAX_TIME_SECS,
            max_redirs: DEFAULT_CURL_MAX_REDIRS,
            interface: None,
        }
    }
}

impl CurlOtaConfig {
    pub fn new(ca_bundle_path: impl Into<PathBuf>) -> Self {
        Self {
            ca_bundle_path: ca_bundle_path.into(),
            ..Self::default()
        }
    }

    pub fn with_curl_bin(mut self, curl_bin: impl Into<PathBuf>) -> Self {
        self.curl_bin = curl_bin.into();
        self
    }

    pub fn with_interface(mut self, iface: impl Into<String>) -> Self {
        self.interface = Some(iface.into());
        self
    }

    pub fn with_timeouts(mut self, connect_timeout_secs: u64, max_time_secs: u64) -> Self {
        self.connect_timeout_secs = connect_timeout_secs;
        self.max_time_secs = max_time_secs;
        self
    }

    pub fn with_max_redirs(mut self, max_redirs: u8) -> Self {
        self.max_redirs = max_redirs;
        self
    }
}

/// RAII child guard ensuring `curl` is always killed and reaped on early abort, error, or panic.
struct ChildGuard {
    child: Option<Child>,
}

impl ChildGuard {
    fn new(child: Child) -> Self {
        Self { child: Some(child) }
    }

    fn kill_and_wait(&mut self) {
        if let Some(mut c) = self.child.take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }

    fn wait(&mut self) -> io::Result<std::process::ExitStatus> {
        let mut c = self
            .child
            .take()
            .ok_or_else(|| io::Error::other("curl child process already waited"))?;
        c.wait()
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        self.kill_and_wait();
    }
}

fn validate_curl_iface(iface: &str) -> Result<(), OtaError> {
    let bytes = iface.as_bytes();
    if bytes.is_empty()
        || bytes.len() > 15
        || !bytes[0].is_ascii_alphabetic()
        || !bytes
            .iter()
            .all(|&b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        return Err(OtaError::Transport(format!(
            "invalid curl interface name {iface:?}"
        )));
    }
    Ok(())
}

fn validate_ca_bundle_path(path: &Path) -> Result<&str, OtaError> {
    let Some(s) = path.to_str() else {
        return Err(OtaError::Transport(format!(
            "CA bundle path {} is not valid UTF-8",
            path.display()
        )));
    };
    if s.is_empty()
        || !path.is_absolute()
        || s.starts_with('-')
        || s.bytes().any(|b| b < 0x20 || b == 0x7f)
    {
        return Err(OtaError::Transport(format!(
            "invalid CA bundle path {s:?} (must be an absolute control-char-free path)"
        )));
    }
    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| {
            OtaError::Transport(format!("open CA bundle {} failed: {e}", path.display()))
        })?;
    let meta = f.metadata().map_err(|e| {
        OtaError::Transport(format!("stat CA bundle {} failed: {e}", path.display()))
    })?;
    if !meta.file_type().is_file() || meta.len() == 0 {
        return Err(OtaError::Transport(format!(
            "CA bundle {} must be a non-empty regular file",
            path.display()
        )));
    }
    Ok(s)
}

/// Production hardened HTTPS [`OtaTransport`] backed by `curl`.
///
/// Enforces every Milestone 3 transport security invariant fail-closed:
/// - Disables `~/.curlrc` (`-q` at argv index 0) and scrubs proxy/CA env vars (`HTTP_PROXY`,
///   `HTTPS_PROXY`, `CURL_CA_BUNDLE`, `SSL_CERT_FILE`, etc.) before spawn
/// - TLS 1.2+ only (`--tlsv1.2`) with explicit non-symlink regular-file CA bundle (`--cacert`)
/// - HTTPS-only protocol & redirects (`--proto =https --proto-redir =https`), URL globbing off (`--globoff`)
/// - Response size cap (`--max-filesize`) PLUS live 64 KiB chunk streaming cap in Rust that
///   immediately kills and reaps `curl` if a chunked server omits `Content-Length` and overflows `max_bytes`
/// - Explicit `--` option terminator immediately before `<url>`
#[derive(Debug, Clone)]
pub struct CurlOtaTransport {
    config: CurlOtaConfig,
    cancel: Option<Arc<AtomicBool>>,
}

impl Default for CurlOtaTransport {
    fn default() -> Self {
        Self::new(CurlOtaConfig::default())
    }
}

impl CurlOtaTransport {
    pub fn new(config: CurlOtaConfig) -> Self {
        Self {
            config,
            cancel: None,
        }
    }

    /// Attach a cooperative cancellation flag polled every `<= 50 ms` via `poll(2)` during
    /// `curl` streaming/handshake so `ACC ON` / Reverse / low-voltage yield kills `curl` promptly.
    pub fn with_cancel_flag(mut self, cancel: Arc<AtomicBool>) -> Self {
        self.cancel = Some(cancel);
        self
    }

    fn is_cancelled(&self) -> bool {
        self.cancel
            .as_ref()
            .is_some_and(|c| c.load(Ordering::Acquire))
    }

    pub fn config(&self) -> &CurlOtaConfig {
        &self.config
    }

    /// Validate URL, CA bundle, binary path, and interface, and construct the exact hardened
    /// `curl` argv vector.
    pub fn build_curl_args(&self, url: &str, max_bytes: u64) -> Result<Vec<String>, OtaError> {
        validate_https_url(url)?;

        let bin_str = self.config.curl_bin.to_str().ok_or_else(|| {
            OtaError::Transport(format!(
                "curl binary path {} is not valid UTF-8",
                self.config.curl_bin.display()
            ))
        })?;
        if bin_str.is_empty()
            || bin_str.starts_with('-')
            || bin_str.bytes().any(|b| b < 0x20 || b == 0x7f)
        {
            return Err(OtaError::Transport(format!(
                "invalid curl binary path {bin_str:?}"
            )));
        }

        let ca_str = validate_ca_bundle_path(&self.config.ca_bundle_path)?;

        if let Some(ref iface) = self.config.interface {
            validate_curl_iface(iface)?;
        }

        let connect_timeout_s = self
            .config
            .connect_timeout_secs
            .clamp(1, MAX_CURL_CONNECT_TIMEOUT_SECS);
        let max_time_s = self.config.max_time_secs.clamp(1, MAX_CURL_MAX_TIME_SECS);
        let max_redirs = self.config.max_redirs.min(MAX_CURL_MAX_REDIRS);
        // Older libcurl treats `--max-filesize 0` as unlimited; pass `>= 1` to curl while the
        // Rust streaming loop still enforces the exact `max_bytes` bound (including `0`).
        let curl_max_filesize = max_bytes.max(1);

        let mut args = vec![
            "-q".to_string(),
            "--silent".to_string(),
            "--show-error".to_string(),
            "--fail".to_string(),
            "--globoff".to_string(),
            "--tlsv1.2".to_string(),
            "--cacert".to_string(),
            ca_str.to_string(),
            "--proto".to_string(),
            "=https".to_string(),
            "--proto-redir".to_string(),
            "=https".to_string(),
            "--max-filesize".to_string(),
            curl_max_filesize.to_string(),
            "--connect-timeout".to_string(),
            connect_timeout_s.to_string(),
            "--max-time".to_string(),
            max_time_s.to_string(),
            "--max-redirs".to_string(),
            max_redirs.to_string(),
        ];
        if max_redirs > 0 {
            args.push("--location".to_string());
        }
        if let Some(ref iface) = self.config.interface {
            args.push("--interface".to_string());
            args.push(iface.clone());
        }
        args.push("--".to_string());
        args.push(url.to_string());
        Ok(args)
    }
}

impl OtaTransport for CurlOtaTransport {
    fn fetch_bytes(&mut self, url: &str, max_bytes: u64) -> Result<Vec<u8>, OtaError> {
        let mut out = Vec::with_capacity(max_bytes.min(STREAM_CHUNK_BYTES as u64) as usize);
        self.fetch_to_writer(url, max_bytes, &mut out)?;
        Ok(out)
    }

    fn fetch_to_writer(
        &mut self,
        url: &str,
        max_bytes: u64,
        writer: &mut dyn Write,
    ) -> Result<u64, OtaError> {
        if self.is_cancelled() {
            return Err(OtaError::Transport("OTA fetch cancelled".to_string()));
        }
        let args = self.build_curl_args(url, max_bytes)?;

        let mut cmd = Command::new(&self.config.curl_bin);
        cmd.args(&args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        for var in [
            "CURL_CA_BUNDLE",
            "SSL_CERT_FILE",
            "SSL_CERT_DIR",
            "SSLKEYLOGFILE",
            "CURL_HOME",
            "HTTP_PROXY",
            "HTTPS_PROXY",
            "ALL_PROXY",
            "http_proxy",
            "https_proxy",
            "all_proxy",
        ] {
            cmd.env_remove(var);
        }

        let mut child = cmd.spawn().map_err(|e| {
            OtaError::Transport(format!("spawn {}: {e}", self.config.curl_bin.display()))
        })?;
        let mut stdout = child
            .stdout
            .take()
            .ok_or_else(|| OtaError::Transport("failed to capture curl stdout".to_string()))?;
        let mut stderr = child
            .stderr
            .take()
            .ok_or_else(|| OtaError::Transport("failed to capture curl stderr".to_string()))?;

        // Drain stderr concurrently in a scoped thread (bounded to 4 KiB retained) so curl can
        // never deadlock on a full stderr pipe. `child_guard` lives INSIDE the scope closure so
        // even a panic inside `writer.write_all` kills/reaps curl BEFORE `scope` joins `stderr_handle`.
        let (stream_res, stderr_text) = std::thread::scope(|scope| {
            let stderr_handle = scope.spawn(move || {
                let mut captured = Vec::new();
                let mut scratch = [0u8; 1024];
                loop {
                    match stderr.read(&mut scratch) {
                        Ok(0) => break,
                        Ok(n) => {
                            if captured.len() < MAX_CURL_STDERR_BYTES {
                                let take = (MAX_CURL_STDERR_BYTES - captured.len()).min(n);
                                captured.extend_from_slice(&scratch[..take]);
                            }
                        }
                        Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                        Err(_) => break,
                    }
                }
                String::from_utf8_lossy(&captured).into_owned()
            });

            let mut child_guard = ChildGuard::new(child);
            let mut buf = [0u8; STREAM_CHUNK_BYTES];
            let mut total: u64 = 0;

            let res: Result<u64, OtaError> = loop {
                if self.is_cancelled() {
                    child_guard.kill_and_wait();
                    break Err(OtaError::Transport("OTA fetch cancelled".to_string()));
                }
                if self.cancel.is_some() {
                    let mut pfd = libc::pollfd {
                        fd: stdout.as_raw_fd(),
                        events: libc::POLLIN,
                        revents: 0,
                    };
                    // SAFETY: `pfd` points to a valid single `libc::pollfd` for the live stdout fd.
                    let prc = unsafe { libc::poll(&mut pfd, 1, 50) };
                    if prc == 0 {
                        continue;
                    }
                    if prc < 0 {
                        let err = io::Error::last_os_error();
                        if err.kind() == io::ErrorKind::Interrupted {
                            continue;
                        }
                    }
                }
                match stdout.read(&mut buf) {
                    Ok(0) => break Ok(total),
                    Ok(n) => {
                        let next = total.saturating_add(n as u64);
                        if next > max_bytes {
                            child_guard.kill_and_wait();
                            break Err(OtaError::BudgetExceeded {
                                total_bytes: next,
                                limit: max_bytes,
                            });
                        }
                        if let Err(e) = writer.write_all(&buf[..n]) {
                            child_guard.kill_and_wait();
                            break Err(OtaError::Io(e.to_string()));
                        }
                        total = next;
                    }
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(e) => {
                        child_guard.kill_and_wait();
                        break Err(OtaError::Io(e.to_string()));
                    }
                }
            };

            drop(stdout);

            let final_res = match res {
                Ok(written) => match child_guard.wait() {
                    Ok(status) => Ok((written, status)),
                    Err(e) => Err(OtaError::Transport(format!("wait curl: {e}"))),
                },
                Err(e) => Err(e),
            };

            let stderr_msg = stderr_handle.join().unwrap_or_default();
            (final_res, stderr_msg)
        });

        let (written, status) = stream_res?;
        if !status.success() {
            if status.code() == Some(CURL_EXIT_FILESIZE_EXCEEDED) {
                return Err(OtaError::BudgetExceeded {
                    total_bytes: max_bytes.saturating_add(1),
                    limit: max_bytes,
                });
            }
            let detail = stderr_text.trim();
            return Err(OtaError::Transport(if detail.is_empty() {
                format!("curl exited {:?}", status.code())
            } else {
                format!("curl exited {:?}: {detail}", status.code())
            }));
        }

        Ok(written)
    }
}

// ── Deterministic Mock Transport for Tests ───────────────────────────────────

#[derive(Debug, Default)]
pub struct MockOtaTransport {
    pub responses: BTreeMap<String, Vec<u8>>,
    pub fetched_urls: Vec<String>,
}

impl OtaTransport for MockOtaTransport {
    fn fetch_bytes(&mut self, url: &str, max_bytes: u64) -> Result<Vec<u8>, OtaError> {
        self.fetched_urls.push(url.to_string());
        let Some(data) = self.responses.get(url) else {
            return Err(OtaError::Transport(format!("404 not found: {url}")));
        };
        if data.len() as u64 > max_bytes {
            return Err(OtaError::BudgetExceeded {
                total_bytes: data.len() as u64,
                limit: max_bytes,
            });
        }
        Ok(data.clone())
    }

    fn fetch_to_writer(
        &mut self,
        url: &str,
        max_bytes: u64,
        writer: &mut dyn Write,
    ) -> Result<u64, OtaError> {
        self.fetched_urls.push(url.to_string());
        let Some(data) = self.responses.get(url) else {
            return Err(OtaError::Transport(format!("404 not found: {url}")));
        };
        if data.len() as u64 > max_bytes {
            return Err(OtaError::BudgetExceeded {
                total_bytes: data.len() as u64,
                limit: max_bytes,
            });
        }
        let mut written = 0u64;
        for chunk in data.chunks(STREAM_CHUNK_BYTES) {
            writer
                .write_all(chunk)
                .map_err(|e| OtaError::Io(e.to_string()))?;
            written = written.saturating_add(chunk.len() as u64);
        }
        Ok(written)
    }
}
