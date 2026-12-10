// SPDX-License-Identifier: GPL-3.0-or-later
//! `greenlight-sync` — Layer-2 Home Wi-Fi STA Sync and Ed25519-Signed OTA Staging.
//!
//! Post-drive power-hold & 12 V battery voltage protection live canonically in Layer 1
//! (`mzdd-core::power` in `aeharding/mzd-kit`); this crate owns strictly Guest-level Wi-Fi STA
//! orchestration, FIPS 180-4 / RFC 8032 crypto, and Ed25519-signed OTA manifest verification:
//! - [`crypto`]: Pure-Rust FIPS 180-4 SHA-256 / SHA-512 & RFC 8032 Ed25519 (zero external crates;
//!   rejects small-order public keys & signature points)
//! - [`wifi`]: Sequential AP -> STA controller with mandatory `INPUT`/`OUTPUT`/`FORWARD`
//!   firewall, IPv6 RA/disable before link UP, CarPlay IPv6 restore on AP return, and PSK zeroization
//! - [`ota`]: Ed25519-signed OTA manifest verifier, production Linux HTTPS `curl` transport,
//!   streaming RAM-first staging, and rollback-safe A/B handoff

pub mod crypto;
pub mod ota;
pub mod wifi;

pub use crypto::{
    CryptoError, Ed25519PublicKey, Ed25519Signature, Ed25519SigningKey, Sha256, Sha256Digest,
    Sha512, zeroize_bytes, zeroize_string,
};
pub use ota::{
    AbCommitResult, BootSlot, CurlOtaConfig, CurlOtaTransport, DEFAULT_CURL_BIN,
    DEFAULT_CURL_CONNECT_TIMEOUT_SECS, DEFAULT_CURL_MAX_REDIRS, DEFAULT_CURL_MAX_TIME_SECS,
    DEFAULT_MAX_RAM_STAGE_BYTES, MAX_CURL_CONNECT_TIMEOUT_SECS, MAX_CURL_MAX_REDIRS,
    MAX_CURL_MAX_TIME_SECS, MAX_MANIFEST_ENVELOPE_BYTES, MAZDA_GEN1_BOARD_ID, MockOtaTransport,
    OTA_SCHEMA_V1, OtaAsset, OtaAssetKind, OtaError, OtaManifest, OtaTransport, OtaVerifyPolicy,
    SignedOtaEnvelope, StagedAsset, StagedRelease, TrustedKeyring, atomic_write_sync,
    commit_staged_release_to_cmuboot, stage_verified_release_in_ram, validate_https_url,
    validate_safe_rel_path, verify_signed_envelope,
};
pub use wifi::{
    DEFAULT_CA_BUNDLE_PATH, DEFAULT_RUNTIME_DIR, DEFAULT_WLAN_IFACE, DEFAULT_WPA_CONF_PATH,
    HomeWifiProfile, MockWifiPlatform, StaLease, WifiError, WifiOp, WifiPlatform,
    WifiStaController, ensure_secure_dir, remove_wpa_config_secure, stop_pidfile,
    write_wpa_config_secure,
};
