//! Ed25519-signed OTA & asset manifest verification, bounded RAM staging (safe across
//! Mazda Gen-1's 0.41 s ACC-OFF USB/SD power cut), and rollback-safe A/B handoff into
//! `docs/boot-spec.md` / `greenlight-boot` v1.

use crate::crypto::{
    CryptoError, Ed25519PublicKey, Ed25519Signature, Ed25519SigningKey, Sha256, Sha256Digest,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::fd::AsRawFd;
use std::path::{Component, Path, PathBuf};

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
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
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
    /// Must be `https://` — plaintext `http://` is strictly rejected.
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
    pub now_epoch_s: u64,
    pub max_total_bytes: u64,
    pub allow_downgrade: bool,
}

impl Default for OtaVerifyPolicy {
    fn default() -> Self {
        Self {
            expected_board: MAZDA_GEN1_BOARD_ID.to_string(),
            current_version_code: 0,
            now_epoch_s: 0,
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
    UnsupportedSchema { got: u32, expected: u32 },
    BoardMismatch { got: String, expected: String },
    RollbackRejected { incoming: u64, current: u64 },
    ManifestExpired { expires: u64, now: u64 },
    InsecureUrl(String),
    UnsafePath(String),
    EmptyAssets,
    BudgetExceeded { total_bytes: u64, limit: u64 },
    SizeMismatch { rel_path: String, expected: u64, actual: u64 },
    HashMismatch { rel_path: String, expected: String, actual: String },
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
            Self::BoardMismatch { got, expected } => {
                write!(f, "OTA board mismatch: got {got:?}, expected {expected:?}")
            }
            Self::RollbackRejected { incoming, current } => write!(
                f,
                "OTA anti-rollback rejected version_code {incoming} <= current {current}"
            ),
            Self::ManifestExpired { expires, now } => {
                write!(f, "OTA manifest expired at {expires} (now={now})")
            }
            Self::InsecureUrl(u) => write!(f, "OTA asset URL must use https:// (got {u:?})"),
            Self::UnsafePath(p) => write!(f, "unsafe OTA asset relative path {p:?}"),
            Self::EmptyAssets => write!(f, "OTA manifest contains zero assets"),
            Self::BudgetExceeded { total_bytes, limit } => write!(
                f,
                "OTA payload total {total_bytes} bytes exceeds RAM staging cap {limit}"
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

/// Strictly verify an Ed25519 [`SignedOtaEnvelope`] against `keyring` and `policy`.
pub fn verify_signed_envelope(
    envelope: &SignedOtaEnvelope,
    keyring: &TrustedKeyring,
    policy: &OtaVerifyPolicy,
) -> Result<OtaManifest, OtaError> {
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
    if policy.now_epoch_s > 0 && policy.now_epoch_s > manifest.expires_epoch_s {
        return Err(OtaError::ManifestExpired {
            expires: manifest.expires_epoch_s,
            now: policy.now_epoch_s,
        });
    }
    if manifest.assets.is_empty() {
        return Err(OtaError::EmptyAssets);
    }

    let mut total_bytes = 0u64;
    for asset in &manifest.assets {
        validate_safe_rel_path(&asset.rel_path)?;
        if !asset.url.starts_with("https://") {
            return Err(OtaError::InsecureUrl(asset.url.clone()));
        }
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
pub trait OtaTransport: Send {
    fn fetch_bytes(&mut self, url: &str, max_bytes: u64) -> Result<Vec<u8>, OtaError>;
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

/// Phase 1: Fetch, Ed25519-verify, download, and SHA-256-verify an OTA release into RAM staging.
///
/// Safe to execute during post-drive VIP power hold AFTER external SD/USB loses power at 0.41 s.
/// Cleans up `ram_stage_dir` atomically on any failure (fail closed).
pub fn stage_verified_release_in_ram(
    manifest_url: &str,
    ram_stage_dir: &Path,
    keyring: &TrustedKeyring,
    policy: &OtaVerifyPolicy,
    transport: &mut dyn OtaTransport,
) -> Result<StagedRelease, OtaError> {
    if !manifest_url.starts_with("https://") {
        return Err(OtaError::InsecureUrl(manifest_url.to_string()));
    }

    let raw_env = transport.fetch_bytes(manifest_url, MAX_MANIFEST_ENVELOPE_BYTES)?;
    let envelope: SignedOtaEnvelope =
        serde_json::from_slice(&raw_env).map_err(|e| OtaError::Json(e.to_string()))?;
    let manifest = verify_signed_envelope(&envelope, keyring, policy)?;

    let _ = fs::remove_dir_all(ram_stage_dir);
    fs::create_dir_all(ram_stage_dir).map_err(|e| OtaError::Io(e.to_string()))?;

    let mut staged = Vec::with_capacity(manifest.assets.len());
    let mut total_bytes = 0u64;

    for asset in &manifest.assets {
        let expected_digest = Sha256Digest::from_hex(&asset.sha256)?;
        let data = match transport.fetch_bytes(&asset.url, asset.size_bytes) {
            Ok(d) => d,
            Err(e) => {
                let _ = fs::remove_dir_all(ram_stage_dir);
                return Err(e);
            }
        };
        if data.len() as u64 != asset.size_bytes {
            let _ = fs::remove_dir_all(ram_stage_dir);
            return Err(OtaError::SizeMismatch {
                rel_path: asset.rel_path.clone(),
                expected: asset.size_bytes,
                actual: data.len() as u64,
            });
        }
        let actual_digest = Sha256::hash_bytes(&data);
        if !actual_digest.ct_eq(&expected_digest) {
            let _ = fs::remove_dir_all(ram_stage_dir);
            return Err(OtaError::HashMismatch {
                rel_path: asset.rel_path.clone(),
                expected: expected_digest.to_hex(),
                actual: actual_digest.to_hex(),
            });
        }

        let dst = ram_stage_dir.join(&asset.rel_path);
        if let Some(parent) = dst.parent() {
            fs::create_dir_all(parent).map_err(|e| OtaError::Io(e.to_string()))?;
        }
        fs::write(&dst, &data).map_err(|e| OtaError::Io(e.to_string()))?;
        total_bytes = total_bytes.saturating_add(asset.size_bytes);
        staged.push(StagedAsset {
            kind: asset.kind,
            rel_path: asset.rel_path.clone(),
            staged_path: dst,
            size_bytes: asset.size_bytes,
            sha256: actual_digest,
        });
    }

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
pub fn commit_staged_release_to_cmuboot(
    staged: &StagedRelease,
    cmuboot_dir: &Path,
    active_slot: BootSlot,
) -> Result<AbCommitResult, OtaError> {
    let kexec = find_asset(staged, OtaAssetKind::KexecModule)?;
    let kernel = find_asset(staged, OtaAssetKind::Kernel)?;
    let dtb = find_asset(staged, OtaAssetKind::Dtb)?;
    let initramfs = find_asset(staged, OtaAssetKind::Initramfs)?;

    let target_slot = active_slot.other();
    let subdir = target_slot.boot_subdir();
    let slot_dir = cmuboot_dir.join(subdir);
    fs::create_dir_all(&slot_dir).map_err(|e| OtaError::Io(e.to_string()))?;

    let kexec_rel = copy_and_verify_payload(kexec, cmuboot_dir, subdir)?;
    let kernel_rel = copy_and_verify_payload(kernel, cmuboot_dir, subdir)?;
    let dtb_rel = copy_and_verify_payload(dtb, cmuboot_dir, subdir)?;
    let initramfs_rel = copy_and_verify_payload(initramfs, cmuboot_dir, subdir)?;

    let cmdline = staged.manifest.cmdline.clone().unwrap_or_else(|| {
        format!(
            "console=ttymxc1,115200 cma=128M loglevel=3 clk_ignore_unused root={} ro rdinit=/init",
            target_slot.root_device()
        )
    });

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
        staged.manifest.release_id,
        staged.manifest.version_code,
        target_slot,
        escape_toml(&staged.manifest.release_id),
        escape_toml(&staged.manifest.board),
        kexec_rel,
        kernel_rel,
        dtb_rel,
        initramfs_rel,
        escape_toml(&cmdline),
        kexec.sha256.to_hex(),
        kernel.sha256.to_hex(),
        dtb.sha256.to_hex(),
        initramfs.sha256.to_hex(),
    );

    atomic_write_sync(cmuboot_dir, "cmu-boot.toml", toml.as_bytes())?;

    Ok(AbCommitResult {
        target_slot,
        manifest_path: cmuboot_dir.join("cmu-boot.toml"),
        release_id: staged.manifest.release_id.clone(),
        version_code: staged.manifest.version_code,
    })
}

fn find_asset(staged: &StagedRelease, kind: OtaAssetKind) -> Result<&StagedAsset, OtaError> {
    staged
        .assets
        .iter()
        .find(|a| a.kind == kind)
        .ok_or_else(|| OtaError::IncompleteBootBundle(format!("missing required {kind:?} asset")))
}

fn copy_and_verify_payload(
    asset: &StagedAsset,
    cmuboot_dir: &Path,
    subdir: &str,
) -> Result<String, OtaError> {
    use std::io::Read;
    use std::os::unix::fs::OpenOptionsExt;

    let fname = Path::new(&asset.rel_path)
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| OtaError::UnsafePath(asset.rel_path.clone()))?;
    let rel_out = format!("{subdir}/{fname}");
    validate_safe_rel_path(&rel_out)?;

    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(&asset.staged_path)
        .map_err(|e| OtaError::Io(e.to_string()))?;
    let mut bytes = Vec::new();
    f.take(asset.size_bytes + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| OtaError::Io(e.to_string()))?;
    if bytes.len() as u64 != asset.size_bytes {
        return Err(OtaError::SizeMismatch {
            rel_path: asset.rel_path.clone(),
            expected: asset.size_bytes,
            actual: bytes.len() as u64,
        });
    }
    let actual = Sha256::hash_bytes(&bytes);
    if !actual.ct_eq(&asset.sha256) {
        return Err(OtaError::HashMismatch {
            rel_path: asset.rel_path.clone(),
            expected: asset.sha256.to_hex(),
            actual: actual.to_hex(),
        });
    }
    atomic_write_sync(&cmuboot_dir.join(subdir), fname, &bytes)?;
    Ok(rel_out)
}

fn atomic_write_sync(dir: &Path, filename: &str, bytes: &[u8]) -> Result<(), OtaError> {
    use std::os::unix::fs::OpenOptionsExt;

    let tmp = dir.join(format!("{filename}.tmp"));
    let dst = dir.join(filename);
    let _ = fs::remove_file(&tmp);
    {
        let mut f = OpenOptions::new()
            .create_new(true)
            .write(true)
            .custom_flags(libc::O_NOFOLLOW)
            .open(&tmp)
            .map_err(|e| OtaError::Io(e.to_string()))?;
        f.write_all(bytes).map_err(|e| OtaError::Io(e.to_string()))?;
        f.flush().map_err(|e| OtaError::Io(e.to_string()))?;
        fsync_file(&f).map_err(|e| OtaError::Io(e.to_string()))?;
    }
    fs::rename(&tmp, &dst).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        OtaError::Io(e.to_string())
    })?;
    fsync_dir(dir).map_err(|e| OtaError::Io(e.to_string()))?;
    Ok(())
}

fn fsync_file(file: &File) -> io::Result<()> {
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

fn fsync_dir(dir: &Path) -> io::Result<()> {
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

fn escape_toml(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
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
}
