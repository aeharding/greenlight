//! `greenlight-sync` — Bounded Post-Drive Power-Hold, Home Wi-Fi STA Sync,
//! and Ed25519-Signed OTA Staging (Issue #4 — strictly Layer-2 vehicle-agnostic).
//!
//! Board-specific battery ADC decoding (e.g., Mazda Gen-1 Renesas VIP SPI ATOD `0x0081`/`0x0083`)
//! lives exclusively in Layer 1 (`crates/greenlight-hal-mazda-gen1`), emitting vehicle-agnostic
//! [`greenlight_hal::PowerEvent::BatteryVoltageMv`] events consumed here via
//! [`PostDriveController::on_hal_event`].
//!
//! Modules:
//! - [`crypto`]: Pure-Rust FIPS 180-4 SHA-256 / SHA-512 & RFC 8032 Ed25519 (zero external crates;
//!   rejects small-order public keys & signature points)
//! - [`power_hold`]: Deterministic bounded power-hold FSM (wall-clock ceiling, low-voltage cutoff
//!   with hysteresis, stale telemetry yield, instant shutdown yield, FMVSS 111 Reverse inhibit
//!   & backlight restore, 0.41 s quiesce sequencing)
//! - [`wifi`]: Sequential AP -> STA controller with mandatory `INPUT`/`OUTPUT`/`FORWARD`
//!   firewall, IPv6 RA/disable before link UP, CarPlay IPv6 restore on AP return, and PSK zeroization
//! - [`ota`]: Ed25519-signed OTA manifest verifier, production Linux HTTPS `curl` transport,
//!   streaming RAM-first staging, and rollback-safe A/B handoff into `docs/boot-spec.md` / `greenlight-boot` v1

pub mod crypto;
pub mod ota;
pub mod power_hold;
pub mod wifi;

pub use crypto::{
    CryptoError, Ed25519PublicKey, Ed25519Signature, Ed25519SigningKey, Sha256, Sha256Digest,
    Sha512, zeroize_bytes, zeroize_string,
};
pub use greenlight_hal::MAX_PLAUSIBLE_BATTERY_MV;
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
pub use power_hold::{
    ABSOLUTE_MAX_HOLD_MS, BatteryTelemetryMode, DEFAULT_CALIBRATED_HOLD_MS,
    DEFAULT_CRITICAL_VOLTAGE_MV, DEFAULT_LOW_VOLTAGE_CUTOFF_MV, DEFAULT_RESTORE_BRIGHTNESS,
    DEFAULT_STORAGE_QUIESCE_DEADLINE_MS, DEFAULT_STORAGE_QUIESCE_WAIT_MS,
    DEFAULT_TEARDOWN_TIMEOUT_MS, LOW_VOLTAGE_HYSTERESIS_MV, MAX_ATOD_STALE_TIMEOUT_MS,
    MAX_LOW_VOLTAGE_DEBOUNCE, MAX_RESTORE_BRIGHTNESS, MAX_STORAGE_QUIESCE_WAIT_MS,
    MAX_TEARDOWN_TIMEOUT_MS, MIN_ATOD_STALE_TIMEOUT_MS, MIN_LOW_VOLTAGE_CUTOFF_MV,
    MIN_RESTORE_BRIGHTNESS, PostDriveController, PostDrivePolicy, PostDriveState, PowerHoldAction,
    PowerHoldEvent, UNCALIBRATED_MAX_HOLD_MS, YieldReason,
};
pub use wifi::{
    DEFAULT_CA_BUNDLE_PATH, DEFAULT_RUNTIME_DIR, DEFAULT_WLAN_IFACE, DEFAULT_WPA_CONF_PATH,
    HomeWifiProfile, MockWifiPlatform, StaLease, WifiError, WifiOp, WifiPlatform,
    WifiStaController, ensure_secure_dir, remove_wpa_config_secure, stop_pidfile,
    write_wpa_config_secure,
};
