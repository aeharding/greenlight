//! Strictly Opt-In Post-Drive Home Wi-Fi STA Sync & Signed OTA Supervisor Loop (Issue #4).
//!
//! Disabled by default (`--enable-postdrive-sync` or `GREENLIGHT_ENABLE_POSTDRIVE_SYNC=1`) so the
//! v1.0 offline daily-driver boot path has zero overhead and zero behavior change until DPS-150
//! ATOD calibration and VIP hard-cut ceiling measurements are bench-verified.
//!
//! ## Safety Architecture
//! - **Non-blocking VIP thread integration:** All blocking Wi-Fi STA transitions (`wpa_supplicant`,
//!   `iptables`, `udhcpc`), HTTPS `CurlOtaTransport` downloads, and CarPlay AP restarts run on a
//!   dedicated background `gl-postdrive-worker` thread so `run_daemon_vip_loop` NEVER stalls its
//!   `400 ms` `DO_WDI` watchdog kick, `900 ms` VIP heartbeat, or `0 ms` FMVSS 111 Reverse check.
//! - **0.41 s ACC-OFF storage ordering:** `PostDriveController` keeps `greenlight-persist`
//!   non-blocking quiesce (`<= 250 ms`) strictly ahead of `StartHomeWifiSync`, and never writes to
//!   unpowered removable `CMUBOOT` during ACC-OFF (RAM-only `/dev/shm/greenlight-ota-stage`).
//! - **FMVSS 111 unconditional Reverse inhibit:** Engaging Reverse immediately aborts post-drive
//!   sleep/darkening, restores LVDS backlight (`>= 1_500`), asserts VIP power hold, and cancels STA.
//! - **Hard 12 V battery protection & empirical VIP hard-cut margin:** Consumes Layer-2
//!   `PowerEvent::BatteryVoltageMv` emitted by Layer-1 `VipLinkState::set_atod_calibration(...)`
//!   (auto-defaulting to bench-verified `/etc/greenlight/atod-calibration.json` + active `0x0080 [0x03]`
//!   polling every `2 s` strictly when `--enable-postdrive-sync` or `--enable-prewake` is opted in),
//!   clamping Mazda Gen-1 holds to `<= 50 s` (`45 s` calibrated default / `35 s` uncalibrated fail-closed
//!   cap) to finish cleanly with `>= 10 s` margin ahead of the empirical `60.0 s` post-`0x0041`
//!   (`63.82 s` post-ACC-OFF) Renesas VIP hard-cut, and yielding on `< 11.9 V` (debounced + `150 mV`
//!   hysteresis), `<= 11.5 V` (single-sample instant), stale `> 15 s`, or `ShutdownRequested`.
//! - **PSK & IPv6 CarPlay hygiene:** Profile files require `0600`/`0400` non-symlink permissions
//!   and RAM zeroization; teardown always zeroizes & unlinks `/run/greenlight/sta-wpa.conf` and
//!   restores `disable_ipv6=0` + CarPlay AP mode on `ACC ON`.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use crate::persistence::{
    MAX_CONFIG_FILE_BYTES, load_atod_calibration_file, read_bounded_regular_file,
};
use greenlight_hal::{CameraEvent, CarEvent, DisplayCommand, IgnitionState, PowerCommand, PowerEvent};
use greenlight_hal_mazda_gen1::vip::{
    AtodCalibration, MSG_MAP_NORMAL_MODE, MSG_POWER_HOLD, VipMessage,
};
#[cfg(target_os = "linux")]
use greenlight_sync::{CurlOtaConfig, CurlOtaTransport};
use greenlight_sync::{
    BatteryTelemetryMode, DEFAULT_RESTORE_BRIGHTNESS, DEFAULT_WPA_CONF_PATH, Ed25519PublicKey,
    HomeWifiProfile, OtaTransport, OtaVerifyPolicy, PostDriveController, PostDrivePolicy,
    PostDriveState, PowerHoldAction, PowerHoldEvent, TrustedKeyring, WifiPlatform,
    WifiStaController, YieldReason, remove_wpa_config_secure, stage_verified_release_in_ram,
    validate_https_url, zeroize_bytes, zeroize_string,
};
use serde::{Deserialize, Serialize};
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::{self, JoinHandle};
use std::time::{SystemTime, UNIX_EPOCH};

/// Default RAM-staged Mazda Gen-1 bench-verified VIP ATOD calibration JSON (initramfs `tmpfs`).
pub const DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH: &str = "/etc/greenlight/atod-calibration.json";

/// Default location of the owner-only (`0600`/`0400`) post-drive Wi-Fi STA + OTA profile JSON.
pub const DEFAULT_POSTDRIVE_PROFILE_PATH: &str = "/mnt/data/greenlight-data/postdrive-sync.json";

/// Default RAM-only staging directory for verified OTA manifests/assets during ACC-OFF hold.
pub const DEFAULT_RAM_STAGE_DIR: &str = "/dev/shm/greenlight-ota-stage";

/// Hard minimum LVDS backlight restored on FMVSS 111 Reverse preemption or ACC ON return.
pub const POSTDRIVE_MIN_RESTORE_BRIGHTNESS: u16 = 1_500;

/// Empirical Mazda Gen-1 Renesas VIP hard-cut ceiling margin: real silicon cuts power at
/// `T + 63.82 s` (`60.0 s` post-`0x0041` with zero `0x00e1` warning). Clamping the Mazda Gen-1
/// daemon hold policy to `<= 50 s` (`45 s` calibrated / `35 s` uncalibrated) guarantees `>= 10 s`
/// margin for Wi-Fi STA teardown, zeroized PSK wipe, `0x0051`, and `0x0043='0'` before hard-cut.
pub const MAZDA_GEN1_MAX_HOLD_MS: u64 = 50_000;
pub const MAZDA_GEN1_DEFAULT_CALIBRATED_HOLD_MS: u64 = 45_000;
pub const MAZDA_GEN1_UNCALIBRATED_MAX_HOLD_MS: u64 = 35_000;

/// Allowlisted Mazda Gen-1 VIP ATOD request MsgIDs paired with RX responses `0x0081`/`0x0083`.
pub const MSG_ATOD_REQUEST_1: u16 = 0x0080;
pub const MSG_ATOD_REQUEST_2: u16 = 0x0082;
/// Bench-verified Mazda3 Gen-1 12 V battery ADC channel payload for `0x0080` (`[0x03]` -> `0x0081 u16le`).
pub const MAZDA_GEN1_ATOD_BATTERY_CHANNEL: u8 = 0x03;
/// Default/min/max active VIP ATOD poll cadence (ms) when `--vip-atod-poll` is opted in.
pub const DEFAULT_VIP_ATOD_POLL_INTERVAL_MS: u64 = 2_000;
pub const MIN_VIP_ATOD_POLL_INTERVAL_MS: u64 = 500;
pub const MAX_VIP_ATOD_POLL_INTERVAL_MS: u64 = 30_000;
/// Maximum in-flight/queued VIP TX messages allowed before skipping a non-critical ATOD poll.
const MAX_VIP_TX_QUEUE_FOR_ATOD_POLL: usize = 8;
/// Maximum VIP SPI frame payload length (`VipMessage::encode` hard cap).
const MAX_VIP_ATOD_PAYLOAD_BYTES: usize = 16;

/// Minimum plausible wall-clock epoch (2023-11-14 UTC) required to treat RTC clock as verified
/// for OTA manifest expiration checks.
const MIN_VERIFIED_EPOCH_S: u64 = 1_700_000_000;

/// Single trusted Ed25519 release public key entry in `postdrive-sync.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OtaTrustedKeyConfig {
    pub key_id: String,
    pub pubkey_hex: String,
}

/// Optional sanitized policy overrides in `postdrive-sync.json`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PostDrivePolicyOverrides {
    pub max_hold_ms: Option<u64>,
    pub low_voltage_cutoff_mv: Option<u32>,
    pub critical_voltage_mv: Option<u32>,
    pub low_voltage_debounce: Option<u8>,
    pub atod_stale_timeout_ms: Option<u64>,
    pub storage_quiesce_deadline_ms: Option<u64>,
    pub storage_quiesce_wait_ms: Option<u64>,
    pub teardown_timeout_ms: Option<u64>,
    pub restore_brightness: Option<u16>,
}

impl PostDrivePolicyOverrides {
    pub fn apply_sanitized(&self) -> PostDrivePolicy {
        let mut p = PostDrivePolicy {
            max_hold_ms: MAZDA_GEN1_DEFAULT_CALIBRATED_HOLD_MS,
            restore_brightness: DEFAULT_RESTORE_BRIGHTNESS,
            ..PostDrivePolicy::default()
        };
        if let Some(v) = self.max_hold_ms {
            p.max_hold_ms = v;
        }
        if let Some(v) = self.low_voltage_cutoff_mv {
            p.low_voltage_cutoff_mv = v;
        }
        if let Some(v) = self.critical_voltage_mv {
            p.critical_voltage_mv = v;
        }
        if let Some(v) = self.low_voltage_debounce {
            p.low_voltage_debounce = v;
        }
        if let Some(v) = self.atod_stale_timeout_ms {
            p.atod_stale_timeout_ms = v;
        }
        if let Some(v) = self.storage_quiesce_deadline_ms {
            p.storage_quiesce_deadline_ms = v;
        }
        if let Some(v) = self.storage_quiesce_wait_ms {
            p.storage_quiesce_wait_ms = v;
        }
        if let Some(v) = self.teardown_timeout_ms {
            p.teardown_timeout_ms = v;
        }
        if let Some(v) = self.restore_brightness {
            p.restore_brightness = v;
        }
        sanitize_daemon_policy(p)
    }
}

/// Clamp a [`PostDrivePolicy`] with all `greenlight-sync` safety bounds PLUS Mazda Gen-1's
/// empirical `<= 50 s` VIP hard-cut ceiling and `>= 1_500` LVDS restore brightness floor.
pub fn sanitize_daemon_policy(policy: PostDrivePolicy) -> PostDrivePolicy {
    let mut san = policy.sanitized();
    san.max_hold_ms = san.max_hold_ms.min(MAZDA_GEN1_MAX_HOLD_MS);
    san.restore_brightness = san
        .restore_brightness
        .max(POSTDRIVE_MIN_RESTORE_BRIGHTNESS);
    san
}

/// Compute the effective Mazda Gen-1 [`PostDrivePolicy`] for the current ATOD calibration state,
/// enforcing `<= 50 s` when calibrated and fail-closed `<= 35 s` when uncalibrated.
pub fn effective_daemon_policy(
    policy: &PostDrivePolicy,
    mode: BatteryTelemetryMode,
) -> PostDrivePolicy {
    let mut san = sanitize_daemon_policy(policy.clone());
    if !mode.is_calibrated() {
        san.max_hold_ms = san.max_hold_ms.min(MAZDA_GEN1_UNCALIBRATED_MAX_HOLD_MS);
    }
    san
}

/// Validated Home Wi-Fi STA + optional Ed25519-signed OTA profile loaded from an owner-only file.
#[derive(Clone, Serialize, Deserialize)]
pub struct PostDriveSyncProfile {
    pub wifi: HomeWifiProfile,
    #[serde(default)]
    pub manifest_url: Option<String>,
    #[serde(default)]
    pub ota_trusted_keys: Vec<OtaTrustedKeyConfig>,
    #[serde(default)]
    pub current_version_code: u64,
    #[serde(default)]
    pub allow_unverified_clock: bool,
    #[serde(default)]
    pub policy: Option<PostDrivePolicyOverrides>,
}

impl fmt::Debug for PostDriveSyncProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PostDriveSyncProfile")
            .field("wifi", &self.wifi)
            .field("manifest_url", &self.manifest_url)
            .field("ota_trusted_keys_count", &self.ota_trusted_keys.len())
            .field("current_version_code", &self.current_version_code)
            .field("allow_unverified_clock", &self.allow_unverified_clock)
            .field("policy", &self.policy)
            .finish()
    }
}

impl PostDriveSyncProfile {
    /// Validate Wi-Fi credentials, optional HTTPS manifest URL, and Ed25519 keyring (fail-closed).
    pub fn validate(&self) -> Result<TrustedKeyring, String> {
        self.wifi
            .validate()
            .map_err(|e| format!("invalid Home Wi-Fi profile: {e}"))?;

        let mut keyring = TrustedKeyring::new();
        for k in &self.ota_trusted_keys {
            if k.key_id.trim().is_empty() {
                return Err("ota_trusted_keys entry has empty key_id".to_string());
            }
            let pk = Ed25519PublicKey::from_hex(&k.pubkey_hex)
                .map_err(|e| format!("invalid Ed25519 pubkey for key_id {:?}: {e}", k.key_id))?;
            keyring.add_key(k.key_id.clone(), pk);
        }

        if let Some(ref url) = self.manifest_url {
            validate_https_url(url).map_err(|e| format!("invalid OTA manifest_url: {e}"))?;
            if self.ota_trusted_keys.is_empty() {
                return Err(
                    "manifest_url configured without any ota_trusted_keys (fail-closed)".to_string(),
                );
            }
        }
        Ok(keyring)
    }
}

/// Strictly opt-in active VIP SPI ATOD TX poll configuration (`--vip-atod-poll` / `GREENLIGHT_VIP_ATOD_POLL`).
///
/// Real Mazda Gen-1 silicon emits zero unsolicited `0x0081`/`0x0083` ATOD frames unless the host
/// transmits an ATOD query frame. Defaults to `None` (zero extra VIP TX on v1.0 daily driver) and
/// strictly allowlists only `0x0080` / `0x0082` with `0..=16` payload bytes and clamped `500..=30_000 ms`
/// cadence so reserved VIP control/powerdown/reset MsgIDs can never be injected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VipAtodPollConfig {
    pub msg_id: u16,
    payload: [u8; MAX_VIP_ATOD_PAYLOAD_BYTES],
    payload_len: u8,
    pub interval_ms: u64,
}

impl VipAtodPollConfig {
    /// Verified Mazda3 Gen-1 12 V battery ADC channel poll (`msg_id=0x0080`, `payload=[0x03]`,
    /// response `0x0081 u16le` at offset 0). Strictly opt-in via `--enable-postdrive-sync` or
    /// `--enable-prewake` (never emitted on default v1.0 daily-driver boots).
    pub fn mazda_gen1_battery_default(interval_ms: Option<u64>) -> Self {
        let mut payload = [0u8; MAX_VIP_ATOD_PAYLOAD_BYTES];
        payload[0] = MAZDA_GEN1_ATOD_BATTERY_CHANNEL;
        let clamped_ms = interval_ms
            .unwrap_or(DEFAULT_VIP_ATOD_POLL_INTERVAL_MS)
            .clamp(MIN_VIP_ATOD_POLL_INTERVAL_MS, MAX_VIP_ATOD_POLL_INTERVAL_MS);
        Self {
            msg_id: MSG_ATOD_REQUEST_1,
            payload,
            payload_len: 1,
            interval_ms: clamped_ms,
        }
    }

    /// Parse `<MSG_ID>` or `<MSG_ID>:<HEX_PAYLOAD>` (e.g. `0x0080:03` or `0x0080`).
    pub fn parse_spec(spec: &str, interval_ms: Option<u64>) -> Result<Self, String> {
        let trimmed = spec.trim();
        let (id_part, payload_part) = match trimmed.split_once(':') {
            Some((a, b)) => (a.trim(), Some(b.trim())),
            None => (trimmed, None),
        };
        let hex_id = id_part
            .strip_prefix("0x")
            .or_else(|| id_part.strip_prefix("0X"))
            .ok_or_else(|| format!("VIP ATOD poll msg_id '{id_part}' must be 0x-prefixed hex"))?;
        let msg_id = u16::from_str_radix(hex_id, 16)
            .map_err(|_| format!("invalid VIP ATOD poll msg_id '{id_part}'"))?;
        if !matches!(msg_id, MSG_ATOD_REQUEST_1 | MSG_ATOD_REQUEST_2) {
            return Err(format!(
                "VIP ATOD poll msg_id 0x{msg_id:04x} rejected (allowlist: 0x0080, 0x0082)"
            ));
        }

        let mut payload = [0u8; MAX_VIP_ATOD_PAYLOAD_BYTES];
        let mut payload_len = 0usize;
        if let Some(hex_pay) = payload_part
            && !hex_pay.is_empty()
        {
            let clean = hex_pay
                .strip_prefix("0x")
                .or_else(|| hex_pay.strip_prefix("0X"))
                .unwrap_or(hex_pay);
            if !clean.len().is_multiple_of(2) || !clean.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(format!("invalid VIP ATOD hex payload '{hex_pay}'"));
            }
            payload_len = clean.len() / 2;
            if payload_len > MAX_VIP_ATOD_PAYLOAD_BYTES {
                return Err(format!(
                    "VIP ATOD payload length {payload_len} exceeds {MAX_VIP_ATOD_PAYLOAD_BYTES} bytes"
                ));
            }
            for (i, slot) in payload.iter_mut().take(payload_len).enumerate() {
                *slot = u8::from_str_radix(&clean[i * 2..i * 2 + 2], 16)
                    .map_err(|_| format!("invalid hex byte in '{hex_pay}'"))?;
            }
        }

        let clamped_ms = interval_ms
            .unwrap_or(DEFAULT_VIP_ATOD_POLL_INTERVAL_MS)
            .clamp(MIN_VIP_ATOD_POLL_INTERVAL_MS, MAX_VIP_ATOD_POLL_INTERVAL_MS);
        Ok(Self {
            msg_id,
            payload,
            payload_len: payload_len as u8,
            interval_ms: clamped_ms,
        })
    }

    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.payload_len)]
    }

    pub fn to_vip_message(self) -> VipMessage {
        VipMessage {
            msg_id: self.msg_id,
            payload: self.payload_bytes().to_vec(),
        }
    }

    /// Returns `true` only once VIP handshake hello is observed, the VIP TX queue has headroom
    /// (`< 8` messages so `0x0030` HB / `MSG_POWER_HOLD` / camera power are never starved),
    /// and the configured poll cadence has elapsed.
    pub fn is_poll_due(
        &self,
        now_ms: u64,
        last_poll_ms: Option<u64>,
        vip_hello_seen: bool,
        tx_queue_len: usize,
    ) -> bool {
        if !vip_hello_seen || tx_queue_len >= MAX_VIP_TX_QUEUE_FOR_ATOD_POLL {
            return false;
        }
        match last_poll_ms {
            None => true,
            Some(prev) => now_ms.saturating_sub(prev) >= self.interval_ms,
        }
    }
}

/// Resolution policy for active VIP ATOD polling across `--enable-postdrive-sync`,
/// `--enable-prewake`, and explicit `--vip-atod-poll` overrides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VipAtodPollSelection {
    Auto { interval_ms: Option<u64> },
    Explicit(VipAtodPollConfig),
    Disabled,
}

/// Strictly opt-in configuration for [`PostDriveRuntime`].
#[derive(Debug, Clone)]
pub struct PostDriveDaemonConfig {
    /// Default `false`: post-drive STA sync is strictly opt-in (`--enable-postdrive-sync`).
    pub enabled: bool,
    /// Optional path to the bench-verified Layer-1 Mazda Gen-1 VIP ATOD calibration JSON
    /// (defaults to RAM-staged `/etc/greenlight/atod-calibration.json` when opted in).
    pub atod_calibration_path: Option<PathBuf>,
    /// Optional path to the owner-only (`0600`/`0400`) Home Wi-Fi STA + OTA profile JSON
    /// (retained for lazy hydration once USB SD `GL_DATA` mounts at `/mnt/data`).
    pub profile_path: Option<PathBuf>,
    /// Optional bench-verified Layer-1 Mazda Gen-1 VIP ATOD (`0x0081`/`0x0083`) calibration.
    /// When `None`, `PostDriveController` runs in `Uncalibrated` mode (conservative `35 s` cap).
    pub atod_calibration: Option<AtodCalibration>,
    /// Optional validated Home Wi-Fi STA + Ed25519 OTA profile.
    pub profile: Option<PostDriveSyncProfile>,
    /// Strictly opt-in active VIP ATOD TX poll (`--vip-atod-poll` / `GREENLIGHT_VIP_ATOD_POLL`).
    /// Auto-defaults to `0x0080 [0x03]` every `2 s` when `--enable-postdrive-sync` (or
    /// `--enable-prewake` via [`Self::effective_vip_atod_poll`]) is active; stays `None` on
    /// default v1.0 daily-driver boots.
    pub vip_atod_poll: Option<VipAtodPollConfig>,
    vip_atod_poll_selection: VipAtodPollSelection,
    /// Sanitized Mazda Gen-1 power-hold policy (`max_hold_ms <= 50 s`, `restore_brightness >= 1_500`).
    pub policy: PostDrivePolicy,
    /// Path to the `0600` temporary `wpa_supplicant.conf` file (zeroized & unlinked on teardown).
    pub wpa_conf_path: PathBuf,
    /// RAM-only OTA staging directory (`/dev/shm/greenlight-ota-stage`).
    pub ram_stage_dir: PathBuf,
}

impl Default for PostDriveDaemonConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            atod_calibration_path: None,
            profile_path: None,
            atod_calibration: None,
            profile: None,
            vip_atod_poll: None,
            vip_atod_poll_selection: VipAtodPollSelection::Auto { interval_ms: None },
            policy: sanitize_daemon_policy(PostDrivePolicy {
                max_hold_ms: MAZDA_GEN1_DEFAULT_CALIBRATED_HOLD_MS,
                restore_brightness: DEFAULT_RESTORE_BRIGHTNESS,
                ..PostDrivePolicy::default()
            }),
            wpa_conf_path: PathBuf::from(DEFAULT_WPA_CONF_PATH),
            ram_stage_dir: PathBuf::from(DEFAULT_RAM_STAGE_DIR),
        }
    }
}

fn env_truthy_lookup<F: Fn(&str) -> Option<String>>(get_env: &F, name: &str) -> bool {
    get_env(name)
        .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
        .unwrap_or(false)
}

fn cli_flag_value(args: &[String], flag: &str) -> Option<String> {
    args.iter()
        .position(|a| a == flag)
        .and_then(|idx| args.get(idx + 1))
        .filter(|v| !v.is_empty() && !v.starts_with('-'))
        .cloned()
}

fn is_not_found_open_err(path: &Path) -> bool {
    matches!(
        std::fs::symlink_metadata(path),
        Err(ref e) if e.kind() == std::io::ErrorKind::NotFound
    )
}

/// Load a [`PostDriveSyncProfile`] JSON file from an owner-only (`0600`/`0400`) non-symlink regular
/// file (`O_NOFOLLOW | O_NONBLOCK`), scrubbing raw file buffers from RAM immediately after parsing.
pub fn load_postdrive_profile_file(path: &Path) -> Result<PostDriveSyncProfile, String> {
    let raw = read_bounded_regular_file(path, MAX_CONFIG_FILE_BYTES, true)?;
    let mut text = match String::from_utf8(raw) {
        Ok(s) => s,
        Err(e) => {
            let mut bytes = e.into_bytes();
            zeroize_bytes(&mut bytes);
            return Err(format!(
                "postdrive profile {} is not valid UTF-8",
                path.display()
            ));
        }
    };
    let parsed: Result<PostDriveSyncProfile, String> = serde_json::from_str(&text)
        .map_err(|e| format!("parse postdrive profile {}: {e}", path.display()));
    zeroize_string(&mut text);

    let profile = parsed?;
    let _ = profile.validate()?;
    Ok(profile)
}

impl PostDriveDaemonConfig {
    /// Parse strictly opt-in CLI flags and environment variables with **ZERO disk I/O** so the
    /// `T = 0 ms` supervisor startup path never blocks before spawning `DO_WDI` and `GPIO43` and
    /// retains file paths for lazy hydration once USB SD `GL_DATA` mounts at `/mnt/data`.
    pub fn parse_flags(args: &[String]) -> Self {
        Self::parse_flags_with_env(args, |k| std::env::var(k).ok())
    }

    fn parse_flags_with_env<F: Fn(&str) -> Option<String>>(args: &[String], get_env: F) -> Self {
        let poll_interval_ms = cli_flag_value(args, "--vip-atod-poll-ms")
            .or_else(|| get_env("GREENLIGHT_VIP_ATOD_POLL_MS"))
            .and_then(|v| v.trim().parse::<u64>().ok());
        let vip_atod_poll_selection = match cli_flag_value(args, "--vip-atod-poll")
            .or_else(|| get_env("GREENLIGHT_VIP_ATOD_POLL"))
            .filter(|s| !s.trim().is_empty())
        {
            None => VipAtodPollSelection::Auto {
                interval_ms: poll_interval_ms,
            },
            Some(spec)
                if spec.trim().eq_ignore_ascii_case("off")
                    || spec.trim().eq_ignore_ascii_case("none") =>
            {
                VipAtodPollSelection::Disabled
            }
            Some(spec) => match VipAtodPollConfig::parse_spec(&spec, poll_interval_ms) {
                Ok(cfg) => VipAtodPollSelection::Explicit(cfg),
                Err(e) => {
                    gl_warn!("VIP_ATOD_POLL_CONFIG_WARN: {e} (failing closed with ATOD poll disabled)");
                    VipAtodPollSelection::Disabled
                }
            },
        };

        let enabled = args.iter().any(|a| a == "--enable-postdrive-sync")
            || env_truthy_lookup(&get_env, "GREENLIGHT_ENABLE_POSTDRIVE_SYNC");
        let vip_atod_poll = match vip_atod_poll_selection {
            VipAtodPollSelection::Explicit(cfg) => Some(cfg),
            VipAtodPollSelection::Disabled => None,
            VipAtodPollSelection::Auto { interval_ms } => {
                enabled.then(|| VipAtodPollConfig::mazda_gen1_battery_default(interval_ms))
            }
        };
        if !enabled {
            return Self {
                vip_atod_poll,
                vip_atod_poll_selection,
                ..Self::default()
            };
        }

        // Accept `--atod-calibration`, `GREENLIGHT_ATOD_CALIBRATION_PATH`, and `#3`-harmonized
        // `GREENLIGHT_ATOD_CALIBRATION`, defaulting to RAM-staged Mazda Gen-1 calibration JSON.
        let atod_calibration_path = cli_flag_value(args, "--atod-calibration")
            .or_else(|| get_env("GREENLIGHT_ATOD_CALIBRATION_PATH"))
            .or_else(|| get_env("GREENLIGHT_ATOD_CALIBRATION"))
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH));

        let profile_path = cli_flag_value(args, "--postdrive-profile")
            .or_else(|| get_env("GREENLIGHT_POSTDRIVE_PROFILE_PATH"))
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_POSTDRIVE_PROFILE_PATH));

        Self {
            enabled: true,
            atod_calibration_path: Some(atod_calibration_path),
            profile_path: Some(profile_path),
            vip_atod_poll,
            vip_atod_poll_selection,
            ..Self::default()
        }
    }

    /// Resolve the active VIP SPI ATOD TX poll config across `--enable-postdrive-sync` and
    /// `--enable-prewake`. Guarantees **ZERO** unsolicited VIP TX frames on default v1.0 boots
    /// while auto-enabling verified `0x0080 [0x03]` battery polling when either feature opts in.
    pub fn effective_vip_atod_poll(&self, prewake_enabled: bool) -> Option<VipAtodPollConfig> {
        if self.vip_atod_poll.is_some() {
            return self.vip_atod_poll;
        }
        match self.vip_atod_poll_selection {
            VipAtodPollSelection::Explicit(cfg) => Some(cfg),
            VipAtodPollSelection::Disabled => None,
            VipAtodPollSelection::Auto { interval_ms } => (self.enabled || prewake_enabled)
                .then(|| VipAtodPollConfig::mazda_gen1_battery_default(interval_ms)),
        }
    }

    /// Returns `true` only when the operator explicitly disabled active VIP ATOD polling
    /// (`--vip-atod-poll off|none` or an invalid rejected spec).
    pub fn is_vip_atod_poll_disabled(&self) -> bool {
        matches!(self.vip_atod_poll_selection, VipAtodPollSelection::Disabled)
    }

    /// Synchronously attempt to hydrate `atod_calibration` and `profile` from their configured paths.
    #[cfg(test)]
    pub fn hydrate_from_disk(&mut self) {
        if !self.enabled {
            return;
        }
        if self.atod_calibration.is_none()
            && let Some(ref path) = self.atod_calibration_path
        {
            match load_atod_calibration_file(path) {
                Ok(cal) => {
                    gl_log!(
                        "GREENLIGHT_POSTDRIVE_ATOD_CALIBRATED: msg_id=0x{:04x} offset={} width={:?}",
                        cal.msg_id, cal.byte_offset, cal.width
                    );
                    self.atod_calibration = Some(cal);
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_POSTDRIVE_ATOD_WARN: {e} (failing closed to 35s uncalibrated cap)"
                    );
                }
            }
        }
        if self.profile.is_none()
            && let Some(ref profile_path) = self.profile_path
            && !is_not_found_open_err(profile_path)
        {
            match load_postdrive_profile_file(profile_path) {
                Ok(profile) => {
                    if let Some(ref overrides) = profile.policy {
                        self.policy = overrides.apply_sanitized();
                    }
                    gl_log!(
                        "GREENLIGHT_POSTDRIVE_PROFILE_LOADED: ssid={:?} iface={} ota_configured={}",
                        profile.wifi.ssid,
                        profile.wifi.iface,
                        profile.manifest_url.is_some()
                    );
                    self.profile = Some(profile);
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_POSTDRIVE_PROFILE_WARN: {e} (post-drive STA sync will fail closed)"
                    );
                }
            }
        }
    }

    /// Parse strictly opt-in post-drive sync configuration from CLI args and environment and
    /// immediately attempt disk hydration.
    ///
    /// Returns `enabled: false` with zero disk I/O unless `--enable-postdrive-sync` or
    /// `GREENLIGHT_ENABLE_POSTDRIVE_SYNC=1` is explicitly supplied.
    #[cfg(test)]
    pub fn from_env_and_args(args: &[String]) -> Self {
        let mut cfg = Self::parse_flags(args);
        cfg.hydrate_from_disk();
        cfg
    }

    /// Derive the Layer-2 [`BatteryTelemetryMode`] from Layer-1 ATOD calibration state.
    pub fn telemetry_mode(&self) -> BatteryTelemetryMode {
        if self
            .atod_calibration
            .as_ref()
            .is_some_and(AtodCalibration::is_valid)
        {
            BatteryTelemetryMode::Calibrated
        } else {
            BatteryTelemetryMode::Uncalibrated
        }
    }
}

/// Testable hook for restarting CarPlay AP services (`hostapd`/`udhcpd`/`192.168.100.1/24`)
/// strictly AFTER [`WifiStaController::teardown_and_restore_ap`] restores `disable_ipv6=0`
/// and `iw dev <iface> set type __ap`.
pub trait CarPlayApRestorer: Send + 'static {
    fn restart_ap_services(&mut self, iface: &str) -> Result<(), String>;
}

/// Production Linux CarPlay AP restorer matching `board/mazda-gen1/init/init`.
#[cfg(target_os = "linux")]
#[derive(Debug, Default)]
pub struct LinuxCarPlayApRestorer;

#[cfg(target_os = "linux")]
impl LinuxCarPlayApRestorer {
    fn run_cmd(prog: &str, args: &[&str]) -> Result<(), String> {
        let out = std::process::Command::new(prog)
            .args(args)
            .output()
            .map_err(|e| format!("{prog}: {e}"))?;
        if out.status.success() {
            Ok(())
        } else {
            Err(format!(
                "{prog} {:?} exited {:?}: {}",
                args,
                out.status.code(),
                String::from_utf8_lossy(&out.stderr).trim()
            ))
        }
    }
}

#[cfg(target_os = "linux")]
impl CarPlayApRestorer for LinuxCarPlayApRestorer {
    fn restart_ap_services(&mut self, iface: &str) -> Result<(), String> {
        let bytes = iface.as_bytes();
        if bytes.is_empty()
            || bytes.len() > 15
            || !bytes[0].is_ascii_alphabetic()
            || !bytes
                .iter()
                .all(|&b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return Err(format!("invalid AP interface name {iface:?}"));
        }
        // Keep Warm Fast-Connect IPv6 link-local (fe80::) instant without 1-2 s DAD delay!
        for (knob, val) in [
            ("disable_ipv6", "0\n"),
            ("accept_dad", "0\n"),
            ("dad_transmits", "0\n"),
            ("enhanced_dad", "0\n"),
            ("autoconf", "0\n"),
        ] {
            let p = format!("/proc/sys/net/ipv6/conf/{iface}/{knob}");
            if Path::new(&p).exists() {
                let _ = std::fs::write(&p, val);
            }
        }
        Self::run_cmd("ip", &["link", "set", iface, "up"])?;
        Self::run_cmd("ip", &["addr", "replace", "192.168.100.1/24", "dev", iface])?;
        if Path::new("/tmp/hostapd.conf").is_file() {
            Self::run_cmd("hostapd", &["-B", "/tmp/hostapd.conf"])?;
        }
        let udhcpd_conf = if Path::new("/tmp/udhcpd.conf").is_file() {
            Some("/tmp/udhcpd.conf")
        } else if Path::new("/etc/udhcpd.conf").is_file() {
            Some("/etc/udhcpd.conf")
        } else {
            None
        };
        if let Some(conf) = udhcpd_conf
            && Self::run_cmd("udhcpd", &["-a", "0", conf]).is_err()
        {
            let _ = Self::run_cmd("udhcpd", &[conf]);
        }
        let _ = Self::run_cmd("iw", &["dev", iface, "set", "power_save", "off"]);
        if let Ok(entries) = std::fs::read_dir("/sys/kernel/debug/ieee80211") {
            for entry in entries.flatten() {
                let sleep_auth = entry.path().join("wlcore/sleep_auth");
                if sleep_auth.exists() {
                    let _ = std::fs::write(&sleep_auth, "0\n");
                }
            }
        }
        Ok(())
    }
}

/// Factory constructing a fresh [`OtaTransport`] for each post-drive sync run.
pub type OtaTransportFactory =
    Box<dyn Fn(&HomeWifiProfile) -> Box<dyn OtaTransport> + Send + 'static>;

/// Default production HTTPS OTA transport factory using hardened [`CurlOtaTransport`] with
/// cooperative cancellation polling (`<= 50 ms` abort latency).
#[cfg(target_os = "linux")]
pub fn production_curl_ota_factory_with_cancel(cancel: Arc<AtomicBool>) -> OtaTransportFactory {
    Box::new(move |profile: &HomeWifiProfile| {
        let cfg =
            CurlOtaConfig::new(&profile.ca_bundle_path).with_interface(profile.iface.clone());
        Box::new(CurlOtaTransport::new(cfg).with_cancel_flag(Arc::clone(&cancel)))
    })
}

/// Routing decisions produced synchronously on the VIP SPI thread by [`VipPowerModeArbiter`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VipEventRouting {
    /// Forward the HAL event into `#3` [`crate::prewake::PreWakeVipBridge`].
    pub forward_to_prewake: bool,
    /// Forward the HAL event into `#4` [`PostDriveRuntime::on_hal_event`].
    pub forward_to_postdrive: bool,
    /// Run the legacy `PersistRuntime` `AccChanged` quiesce/resume directly in `run_daemon_vip_loop`.
    pub run_legacy_acc_persist: bool,
}

/// Deterministic, zero-race `#3` Pre-Wake <-> `#4` Post-Drive VIP event router & powerdown arbiter.
///
/// Tracks `ever_saw_acc_on` synchronously on the VIP SPI thread (seeded from `prewake_init_acc_on`,
/// which defaults to `true` whenever `#3` is disabled) so co-enabled `#3 + #4` never races with
/// the asynchronous 60 Hz UI `PreWakeCoordinator`:
/// - **Pre-drive (`ever_saw_acc_on == false`):** `#3` owns cold-boot ACC-OFF stray wakes (6 s sleep)
///   and Door-Unlock Pre-Wake (preserving CarPlay AP on `wlan0` and honoring 90 s/low-V sleep).
/// - **Drive & post-drive (`ever_saw_acc_on == true`):** once ACC/IGN has been ON, `#4` owns
///   `AccChanged { on: false }` post-drive STA/OTA sync without being dropped by `#3`'s `Awake`
///   `hold_power=true` or preempted by `#3`'s `Awake -> AccOff -> request_powerdown()`, and
///   suppresses mid-sync `DoorUnlockWake` so `#3` cannot hijack active STA for BT auto-page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VipPowerModeArbiter {
    postdrive_enabled: bool,
    prewake_enabled: bool,
    ever_saw_acc_on: bool,
}

impl VipPowerModeArbiter {
    pub fn new(postdrive_enabled: bool, prewake_enabled: bool, prewake_init_acc_on: bool) -> Self {
        Self {
            postdrive_enabled,
            prewake_enabled,
            ever_saw_acc_on: if prewake_enabled {
                prewake_init_acc_on
            } else {
                true
            },
        }
    }

    #[cfg_attr(not(target_os = "linux"), allow(dead_code))]
    pub fn ever_saw_acc_on(&self) -> bool {
        self.ever_saw_acc_on
    }

    /// Route an incoming VIP SPI [`CarEvent`] synchronously on the VIP thread.
    pub fn route_vip_event(
        &mut self,
        ev: &CarEvent,
        postdrive_acc_off_active: bool,
    ) -> VipEventRouting {
        let was_acc_on = self.ever_saw_acc_on;
        if matches!(
            ev,
            CarEvent::Power(
                PowerEvent::AccChanged { on: true }
                    | PowerEvent::IgnitionChanged {
                        state: IgnitionState::Acc | IgnitionState::Run | IgnitionState::Start,
                    }
            )
        ) {
            self.ever_saw_acc_on = true;
        }

        let is_prewake_power_ev = matches!(
            ev,
            CarEvent::Power(
                PowerEvent::AccChanged { .. }
                    | PowerEvent::IgnitionChanged { .. }
                    | PowerEvent::ShutdownRequested { .. }
                    | PowerEvent::BatteryVoltageMv { .. }
                    | PowerEvent::DoorUnlockWake
            )
        );
        let suppress_prewake_acc_off = matches!(
            ev,
            CarEvent::Power(PowerEvent::AccChanged { on: false })
        ) && self.postdrive_enabled
            && self.ever_saw_acc_on;
        let suppress_prewake_door_unlock =
            matches!(ev, CarEvent::Power(PowerEvent::DoorUnlockWake)) && postdrive_acc_off_active;
        let forward_to_prewake = self.prewake_enabled
            && is_prewake_power_ev
            && !suppress_prewake_acc_off
            && !suppress_prewake_door_unlock;

        // Dual-source `state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse()` drives
        // `PostDriveRuntime::on_reverse_changed` authoritatively so bus-only `engaged: false`
        // can never override GPIO43. And cold-boot ACC-OFF (`!ever_saw_acc_on`) belongs to `#3`.
        let forward_to_postdrive = self.postdrive_enabled
            && !matches!(ev, CarEvent::Camera(CameraEvent::ReverseChanged { .. }))
            && !(matches!(ev, CarEvent::Power(PowerEvent::AccChanged { on: false }))
                && !self.ever_saw_acc_on);

        let run_legacy_acc_persist = !self.postdrive_enabled || !was_acc_on;

        VipEventRouting {
            forward_to_prewake,
            forward_to_postdrive,
            run_legacy_acc_persist,
        }
    }

    /// Returns `true` when legacy 6 s ACC-OFF debounce or `#3` Pre-Wake `VipPowerdownDecision::Execute`
    /// is permitted to trigger `execute_vip_powerdown_sleep`.
    pub fn allow_legacy_or_prewake_powerdown(
        &self,
        postdrive_acc_off_active: bool,
        prewake_powerdown_requested: bool,
    ) -> bool {
        !postdrive_acc_off_active || (!self.ever_saw_acc_on && prewake_powerdown_requested)
    }
}

/// Ordered side-effects returned synchronously in O(1) to `run_daemon_vip_loop`.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct PostDriveStepEffects {
    /// Immediate LVDS backlight brightness command (`0` dark; `>= 1_500` restored).
    pub display_brightness: Option<u16>,
    /// Current darkened state of the post-drive controller (authoritative for backlight gating).
    pub display_darkened: bool,
    /// Outbound Renesas VIP SPI frames (`MSG_POWER_HOLD`, `MSG_MAP_NORMAL_MODE`) to enqueue.
    pub vip_tx: Vec<VipMessage>,
    /// Trigger non-blocking `<= 250 ms` `greenlight-persist` ACC-OFF storage quiesce.
    pub quiesce_storage: bool,
    /// Trigger `greenlight-persist` ACC-ON writable storage resume.
    pub resume_storage: bool,
    /// True when the state machine has yielded cleanly to `0.002 A` deep sleep AND Reverse is OFF.
    pub enter_powerdown_sleep: bool,
    /// Yield reason if `enter_powerdown_sleep` is `true`.
    pub sleep_reason: Option<YieldReason>,
}

enum WorkerCmd {
    UpdateProfile(Box<PostDriveSyncProfile>),
    StartSync {
        sync_gen: u64,
    },
    TeardownForSleep {
        sync_gen: u64,
    },
    RestoreCarPlayAp {
        iface: String,
    },
    Shutdown,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum WorkerEvent {
    SyncCompleted {
        sync_gen: u64,
        staged_release_id: Option<String>,
        staged_assets: usize,
    },
    SyncFailed {
        sync_gen: u64,
        reason: String,
    },
    TeardownComplete {
        sync_gen: u64,
    },
    ApRestored {
        iface: String,
        ok: bool,
        detail: Option<String>,
    },
}

fn current_verified_epoch_s() -> u64 {
    let epoch = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    if epoch >= MIN_VERIFIED_EPOCH_S {
        epoch
    } else {
        0
    }
}

/// Non-blocking daemon runtime coordinating [`PostDriveController`] with a background
/// `gl-postdrive-worker` thread executing [`WifiStaController`] + [`CurlOtaTransport`].
pub struct PostDriveRuntime {
    controller: PostDriveController,
    policy: PostDrivePolicy,
    default_iface: String,
    wpa_conf_path: PathBuf,
    atod_calibration_path: Option<PathBuf>,
    profile_path: Option<PathBuf>,
    atod_loaded: bool,
    profile_loaded: bool,
    saw_storage_persistent: bool,
    last_hydrate_ms: Option<u64>,
    last_atod_err: Option<String>,
    last_profile_err: Option<String>,
    sync_gen: u64,
    cancel_flag: Arc<AtomicBool>,
    restore_ap_pending: Arc<AtomicBool>,
    cmd_tx: Option<Sender<WorkerCmd>>,
    evt_rx: Receiver<WorkerEvent>,
    worker: Option<JoinHandle<()>>,
    skip_join_on_drop: bool,
    last_staged_release_id: Option<String>,
}

impl PostDriveRuntime {
    /// Start the production Linux post-drive supervisor runtime (`LinuxWifiPlatform` +
    /// `CurlOtaTransport` + `LinuxCarPlayApRestorer`) with cooperative cancellation wired end-to-end.
    #[cfg(target_os = "linux")]
    pub fn start_native(cfg: &PostDriveDaemonConfig) -> Self {
        let cancel_flag = Arc::new(AtomicBool::new(false));
        let wifi = greenlight_sync::wifi::LinuxWifiPlatform::default()
            .with_cancel_flag(Arc::clone(&cancel_flag));
        let ota = production_curl_ota_factory_with_cancel(Arc::clone(&cancel_flag));
        Self::start_with_backends_and_cancel(cfg, wifi, ota, LinuxCarPlayApRestorer, cancel_flag)
    }

    /// Start the post-drive supervisor runtime with injectable Wi-Fi, OTA transport, and AP
    /// restorer backends (enables deterministic cross-platform integration tests).
    #[cfg(test)]
    pub fn start_with_backends<P, R>(
        cfg: &PostDriveDaemonConfig,
        wifi_platform: P,
        ota_factory: OtaTransportFactory,
        ap_restorer: R,
    ) -> Self
    where
        P: WifiPlatform + 'static,
        R: CarPlayApRestorer,
    {
        Self::start_with_backends_and_cancel(
            cfg,
            wifi_platform,
            ota_factory,
            ap_restorer,
            Arc::new(AtomicBool::new(false)),
        )
    }

    fn start_with_backends_and_cancel<P, R>(
        cfg: &PostDriveDaemonConfig,
        wifi_platform: P,
        ota_factory: OtaTransportFactory,
        mut ap_restorer: R,
        cancel_flag: Arc<AtomicBool>,
    ) -> Self
    where
        P: WifiPlatform + 'static,
        R: CarPlayApRestorer,
    {
        let policy = sanitize_daemon_policy(cfg.policy.clone());
        let mode = cfg.telemetry_mode();
        let controller = PostDriveController::new(effective_daemon_policy(&policy, mode), mode);
        let default_iface = cfg
            .profile
            .as_ref()
            .map(|p| p.wifi.iface.clone())
            .unwrap_or_else(|| greenlight_sync::DEFAULT_WLAN_IFACE.to_string());
        let wpa_conf_path = cfg.wpa_conf_path.clone();
        let ram_stage_dir = cfg.ram_stage_dir.clone();
        let mut profile = cfg.profile.clone();

        let restore_ap_pending = Arc::new(AtomicBool::new(false));
        let (cmd_tx, cmd_rx) = mpsc::channel::<WorkerCmd>();
        let (evt_tx, evt_rx) = mpsc::channel::<WorkerEvent>();

        let worker_cancel = Arc::clone(&cancel_flag);
        let worker_restore_pending = Arc::clone(&restore_ap_pending);
        let worker_wpa = wpa_conf_path.clone();

        let worker = thread::Builder::new()
            .name("gl-postdrive-worker".to_string())
            .spawn(move || {
                let mut wifi_ctrl =
                    WifiStaController::new(wifi_platform).with_wpa_conf_path(worker_wpa);
                while let Ok(cmd) = cmd_rx.recv() {
                    match cmd {
                        WorkerCmd::UpdateProfile(new_prof) => {
                            profile = Some(*new_prof);
                        }
                        WorkerCmd::StartSync { sync_gen } => {
                            if worker_cancel.load(Ordering::Acquire) {
                                if worker_restore_pending.load(Ordering::Acquire) {
                                    let _ = wifi_ctrl.teardown_and_restore_ap();
                                } else {
                                    let _ = wifi_ctrl.teardown_for_sleep();
                                }
                                let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                    sync_gen,
                                    reason: "cancelled before start".to_string(),
                                });
                                continue;
                            }
                            let Some(ref prof) = profile else {
                                let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                    sync_gen,
                                    reason: "postdrive profile not configured".to_string(),
                                });
                                continue;
                            };
                            let keyring = match prof.validate() {
                                Ok(kr) => kr,
                                Err(e) => {
                                    let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                        sync_gen,
                                        reason: e,
                                    });
                                    continue;
                                }
                            };

                            if let Err(e) = wifi_ctrl.connect_sta(&prof.wifi) {
                                let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                    sync_gen,
                                    reason: e.to_string(),
                                });
                                continue;
                            }

                            if worker_cancel.load(Ordering::Acquire) {
                                if worker_restore_pending.load(Ordering::Acquire) {
                                    let _ = wifi_ctrl.teardown_and_restore_ap();
                                } else {
                                    let _ = wifi_ctrl.teardown_for_sleep();
                                }
                                let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                    sync_gen,
                                    reason: "cancelled after STA associate".to_string(),
                                });
                                continue;
                            }

                            if let Some(ref manifest_url) = prof.manifest_url {
                                let mut transport = ota_factory(&prof.wifi);
                                let ota_policy = OtaVerifyPolicy {
                                    current_version_code: prof.current_version_code,
                                    now_epoch_s: current_verified_epoch_s(),
                                    allow_unverified_clock: prof.allow_unverified_clock,
                                    ..OtaVerifyPolicy::default()
                                };
                                match stage_verified_release_in_ram(
                                    manifest_url,
                                    &ram_stage_dir,
                                    &keyring,
                                    &ota_policy,
                                    transport.as_mut(),
                                ) {
                                    Ok(staged) => {
                                        let _ = evt_tx.send(WorkerEvent::SyncCompleted {
                                            sync_gen,
                                            staged_release_id: Some(staged.manifest.release_id),
                                            staged_assets: staged.assets.len(),
                                        });
                                    }
                                    Err(e) => {
                                        let _ = evt_tx.send(WorkerEvent::SyncFailed {
                                            sync_gen,
                                            reason: format!("OTA stage failed: {e}"),
                                        });
                                    }
                                }
                            } else {
                                let _ = evt_tx.send(WorkerEvent::SyncCompleted {
                                    sync_gen,
                                    staged_release_id: None,
                                    staged_assets: 0,
                                });
                            }
                        }

                        WorkerCmd::TeardownForSleep { sync_gen } => {
                            let _ = wifi_ctrl.teardown_for_sleep();
                            let _ = evt_tx.send(WorkerEvent::TeardownComplete { sync_gen });
                        }

                        WorkerCmd::RestoreCarPlayAp { iface } => {
                            worker_restore_pending.store(false, Ordering::Release);
                            let td_res = wifi_ctrl.teardown_and_restore_ap();
                            let ap_res = ap_restorer.restart_ap_services(&iface);
                            match (td_res, ap_res) {
                                (Ok(()), Ok(())) => {
                                    let _ = evt_tx.send(WorkerEvent::ApRestored {
                                        iface,
                                        ok: true,
                                        detail: None,
                                    });
                                }
                                (Err(e), _) => {
                                    let _ = evt_tx.send(WorkerEvent::ApRestored {
                                        iface,
                                        ok: false,
                                        detail: Some(e.to_string()),
                                    });
                                }
                                (Ok(()), Err(e)) => {
                                    let _ = evt_tx.send(WorkerEvent::ApRestored {
                                        iface,
                                        ok: false,
                                        detail: Some(e),
                                    });
                                }
                            }
                        }

                        WorkerCmd::Shutdown => {
                            if worker_restore_pending.load(Ordering::Acquire) {
                                let _ = wifi_ctrl.teardown_and_restore_ap();
                            } else {
                                let _ = wifi_ctrl.teardown_for_sleep();
                            }
                            break;
                        }
                    }
                }
            })
            .expect("spawn gl-postdrive-worker thread");

        Self {
            controller,
            policy,
            default_iface,
            wpa_conf_path,
            atod_calibration_path: cfg.atod_calibration_path.clone(),
            profile_path: cfg.profile_path.clone(),
            atod_loaded: cfg.atod_calibration.is_some(),
            profile_loaded: cfg.profile.is_some(),
            saw_storage_persistent: false,
            last_hydrate_ms: None,
            last_atod_err: None,
            last_profile_err: None,
            sync_gen: 0,
            cancel_flag,
            restore_ap_pending,
            cmd_tx: Some(cmd_tx),
            evt_rx,
            worker: Some(worker),
            skip_join_on_drop: false,
            last_staged_release_id: None,
        }
    }

    /// Lazily hydrate late-appearing ATOD calibration & owner-only post-drive profile files while
    /// in [`PostDriveState::Driving`] (handles the 1–2.5 s offline SD `/mnt/data` mount race after
    /// `T = 0 ms` daemon startup).
    ///
    /// Returns `Some(AtodCalibration)` when Layer-1 ATOD calibration transitions from absent to
    /// valid so the caller can immediately install it into `VipLinkState::set_atod_calibration`.
    pub fn try_hydrate_from_disk(
        &mut self,
        now_ms: u64,
        storage_persistent: bool,
        force: bool,
    ) -> Option<AtodCalibration> {
        if !matches!(self.controller.state(), PostDriveState::Driving) {
            return None;
        }
        let need_atod = !self.atod_loaded && self.atod_calibration_path.is_some();
        let need_profile = !self.profile_loaded && self.profile_path.is_some();
        if !need_atod && !need_profile {
            return None;
        }

        let newly_persistent = storage_persistent && !self.saw_storage_persistent;
        let poll_due = self
            .last_hydrate_ms
            .is_none_or(|prev| now_ms.saturating_sub(prev) >= 2_000);
        if !force && !newly_persistent && !poll_due {
            return None;
        }
        self.saw_storage_persistent |= storage_persistent;
        self.last_hydrate_ms = Some(now_ms);

        let mut hydrated_atod = None;
        if need_atod && let Some(ref path) = self.atod_calibration_path {
            match load_atod_calibration_file(path) {
                Ok(cal) => {
                    self.atod_loaded = true;
                    self.last_atod_err = None;
                    let _ = self.controller.reconfigure_while_driving(
                        effective_daemon_policy(&self.policy, BatteryTelemetryMode::Calibrated),
                        BatteryTelemetryMode::Calibrated,
                    );
                    gl_log!(
                        "GREENLIGHT_POSTDRIVE_ATOD_CALIBRATED: msg_id=0x{:04x} offset={} width={:?}",
                        cal.msg_id, cal.byte_offset, cal.width
                    );
                    hydrated_atod = Some(cal);
                }
                Err(e) => {
                    if !(is_not_found_open_err(path) && !storage_persistent)
                        && self.last_atod_err.as_deref() != Some(e.as_str())
                    {
                        gl_warn!(
                            "GREENLIGHT_POSTDRIVE_ATOD_WARN: {e} (failing closed to 35s uncalibrated cap)"
                        );
                        self.last_atod_err = Some(e);
                    }
                }
            }
        }

        if need_profile && let Some(ref path) = self.profile_path {
            match load_postdrive_profile_file(path) {
                Ok(profile) => {
                    if let Some(ref overrides) = profile.policy {
                        self.policy = overrides.apply_sanitized();
                    }
                    self.default_iface = profile.wifi.iface.clone();
                    let mode = self.controller.telemetry_mode();
                    let _ = self.controller.reconfigure_while_driving(
                        effective_daemon_policy(&self.policy, mode),
                        mode,
                    );
                    gl_log!(
                        "GREENLIGHT_POSTDRIVE_PROFILE_LOADED: ssid={:?} iface={} ota_configured={}",
                        profile.wifi.ssid,
                        profile.wifi.iface,
                        profile.manifest_url.is_some()
                    );
                    if let Some(ref tx) = self.cmd_tx {
                        let _ = tx.send(WorkerCmd::UpdateProfile(Box::new(profile)));
                    }
                    self.profile_loaded = true;
                    self.last_profile_err = None;
                }
                Err(e) => {
                    if !(is_not_found_open_err(path) && !storage_persistent)
                        && self.last_profile_err.as_deref() != Some(e.as_str())
                    {
                        gl_warn!(
                            "GREENLIGHT_POSTDRIVE_PROFILE_WARN: {e} (post-drive STA sync will fail closed)"
                        );
                        self.last_profile_err = Some(e);
                    }
                }
            }
        }

        hydrated_atod
    }

    pub fn is_profile_loaded(&self) -> bool {
        self.profile_loaded
    }

    #[cfg(test)]
    pub fn state(&self) -> &PostDriveState {
        self.controller.state()
    }

    pub fn telemetry_mode(&self) -> BatteryTelemetryMode {
        self.controller.telemetry_mode()
    }

    /// Returns `true` while waiting for `greenlight-persist` to finish its `<= 250 ms` ACC-OFF
    /// removable storage quiesce (including any partial-EBUSY retry) before starting Wi-Fi STA.
    pub fn is_quiescing_storage(&self) -> bool {
        matches!(
            self.controller.state(),
            PostDriveState::QuiescingStorage { .. }
        )
    }

    /// Returns `true` whenever the post-drive state machine owns an active ACC-OFF cycle
    /// (`QuiescingStorage`, `HoldingForSync`, `TearingDown`, or `Sleeping`).
    pub fn is_acc_off_active(&self) -> bool {
        !matches!(self.controller.state(), PostDriveState::Driving)
    }

    #[cfg(test)]
    pub fn is_display_darkened(&self) -> bool {
        self.controller.is_display_darkened()
    }

    #[cfg(test)]
    pub fn last_staged_release_id(&self) -> Option<&str> {
        self.last_staged_release_id.as_deref()
    }

    /// Immediately signal cooperative abort (`cancel_flag = true`) to kill any active `udhcpc` /
    /// `curl` / `wait_sta_associated` step and synchronously scrub `/run/greenlight/sta-wpa.conf`
    /// ahead of VIP deep-sleep `libc::sync()`.
    pub fn abort_for_powerdown_now(&self) {
        self.cancel_flag.store(true, Ordering::Release);
        let _ = remove_wpa_config_secure(&self.wpa_conf_path);
    }

    /// Mark that VIP powerdown + `libc::sync()` have completed so dropping the runtime on poweroff
    /// exit does not block waiting for a worker thread join.
    pub fn mark_powerdown_halting(&mut self) {
        self.cancel_flag.store(true, Ordering::Release);
        self.skip_join_on_drop = true;
    }

    /// Feed a vehicle-agnostic Layer-2 [`CarEvent`] (`AccChanged`, `BatteryVoltageMv`,
    /// `ShutdownRequested`, `ReverseChanged`) into the post-drive controller.
    pub fn on_hal_event(&mut self, now_ms: u64, ev: &CarEvent) -> PostDriveStepEffects {
        let actions = self.controller.on_hal_event(now_ms, ev);
        self.dispatch_actions(actions)
    }

    /// Notify that hardware Reverse state changed (e.g. dual-source GPIO43 + VIP bus OR).
    pub fn on_reverse_changed(&mut self, now_ms: u64, engaged: bool) -> PostDriveStepEffects {
        let actions = self
            .controller
            .on_event(now_ms, PowerHoldEvent::ReverseChanged { engaged });
        self.dispatch_actions(actions)
    }

    /// Notify that `greenlight-persist` completed its `<= 250 ms` ACC-OFF removable storage quiesce.
    pub fn on_storage_quiesced(&mut self, now_ms: u64) -> PostDriveStepEffects {
        let actions = self
            .controller
            .on_event(now_ms, PowerHoldEvent::RemovableStorageQuiesced);
        self.dispatch_actions(actions)
    }

    /// Drain non-blocking background worker events and advance monotonic wall-clock/stale timers.
    pub fn tick(&mut self, now_ms: u64) -> PostDriveStepEffects {
        let mut combined = PostDriveStepEffects {
            display_darkened: self.controller.is_display_darkened(),
            ..PostDriveStepEffects::default()
        };

        while let Ok(wev) = self.evt_rx.try_recv() {
            match wev {
                WorkerEvent::SyncCompleted {
                    sync_gen,
                    staged_release_id,
                    staged_assets,
                } => {
                    if sync_gen != self.sync_gen {
                        continue;
                    }
                    gl_log!(
                        "GREENLIGHT_POSTDRIVE_SYNC_OK: gen={sync_gen} staged_release={staged_release_id:?} assets={staged_assets}"
                    );
                    self.last_staged_release_id = staged_release_id;
                    let acts = self
                        .controller
                        .on_event(now_ms, PowerHoldEvent::SyncCompleted);
                    let eff = self.dispatch_actions(acts);
                    merge_effects(&mut combined, eff);
                }
                WorkerEvent::SyncFailed { sync_gen, reason } => {
                    if sync_gen != self.sync_gen {
                        continue;
                    }
                    gl_warn!("GREENLIGHT_POSTDRIVE_SYNC_FAIL: gen={sync_gen} reason={reason}");
                    let acts = self
                        .controller
                        .on_event(now_ms, PowerHoldEvent::SyncFailed { reason });
                    let eff = self.dispatch_actions(acts);
                    merge_effects(&mut combined, eff);
                }
                WorkerEvent::TeardownComplete { sync_gen } => {
                    if sync_gen != self.sync_gen {
                        continue;
                    }
                    gl_log!("GREENLIGHT_POSTDRIVE_TEARDOWN_DONE: gen={sync_gen}");
                    let acts = self
                        .controller
                        .on_event(now_ms, PowerHoldEvent::WifiTeardownComplete);
                    let eff = self.dispatch_actions(acts);
                    merge_effects(&mut combined, eff);
                }
                WorkerEvent::ApRestored { iface, ok, detail } => {
                    if ok {
                        gl_log!("GREENLIGHT_POSTDRIVE_AP_RESTORED: iface={iface}");
                    } else {
                        gl_warn!(
                            "GREENLIGHT_POSTDRIVE_AP_RESTORE_WARN: iface={iface} detail={detail:?}"
                        );
                    }
                }
            }
        }

        let tick_acts = self.controller.on_event(now_ms, PowerHoldEvent::Tick);
        let tick_eff = self.dispatch_actions(tick_acts);
        merge_effects(&mut combined, tick_eff);
        combined.display_darkened = self.controller.is_display_darkened();
        combined
    }

    fn dispatch_actions(&mut self, actions: Vec<PowerHoldAction>) -> PostDriveStepEffects {
        let mut effects = PostDriveStepEffects {
            display_darkened: self.controller.is_display_darkened(),
            ..PostDriveStepEffects::default()
        };
        let mut will_restore_ap = false;
        for a in &actions {
            if matches!(a, PowerHoldAction::RestoreCarPlayAp) {
                will_restore_ap = true;
            }
        }

        let mut want_powerdown = false;
        let mut abort_sta_sent = false;
        for action in actions {
            match action {
                PowerHoldAction::Display(DisplayCommand::SetBrightness { level }) => {
                    let eff_level = if level == 0 {
                        0
                    } else {
                        level.clamp(POSTDRIVE_MIN_RESTORE_BRIGHTNESS, 5_000)
                    };
                    effects.display_brightness = Some(eff_level);
                }
                PowerHoldAction::Display(DisplayCommand::SetNightMode { .. }) => {}
                PowerHoldAction::Power(PowerCommand::SetPowerHold { hold }) => {
                    if hold {
                        effects
                            .vip_tx
                            .push(VipMessage::ascii_bool(MSG_POWER_HOLD, true));
                    } else if !want_powerdown && !self.controller.is_reverse_engaged() {
                        effects
                            .vip_tx
                            .push(VipMessage::ascii_bool(MSG_POWER_HOLD, false));
                    }
                }
                PowerHoldAction::Power(PowerCommand::SignalNormalMode) => {
                    effects
                        .vip_tx
                        .push(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
                }
                PowerHoldAction::Power(PowerCommand::SignalPowerdownReady) => {
                    if !self.controller.is_reverse_engaged() {
                        want_powerdown = true;
                    }
                }
                PowerHoldAction::QuiesceRemovableStorage { .. } => {
                    effects.quiesce_storage = true;
                }
                PowerHoldAction::ResumeRemovableStorage => {
                    effects.resume_storage = true;
                }
                PowerHoldAction::StartHomeWifiSync => {
                    self.sync_gen = self.sync_gen.saturating_add(1);
                    self.cancel_flag.store(false, Ordering::Release);
                    self.restore_ap_pending.store(false, Ordering::Release);
                    if let Some(ref tx) = self.cmd_tx {
                        let _ = tx.send(WorkerCmd::StartSync {
                            sync_gen: self.sync_gen,
                        });
                    }
                }
                PowerHoldAction::AbortAndTeardownWifiSta => {
                    self.cancel_flag.store(true, Ordering::Release);
                    if will_restore_ap {
                        self.restore_ap_pending.store(true, Ordering::Release);
                    } else if !abort_sta_sent {
                        abort_sta_sent = true;
                        if let Some(ref tx) = self.cmd_tx {
                            let _ = tx.send(WorkerCmd::TeardownForSleep {
                                sync_gen: self.sync_gen,
                            });
                        }
                    }
                }
                PowerHoldAction::RestoreCarPlayAp => {
                    self.cancel_flag.store(true, Ordering::Release);
                    self.restore_ap_pending.store(true, Ordering::Release);
                    // Invalidate any stale in-flight sync generation when returning to Driving/AP.
                    self.sync_gen = self.sync_gen.saturating_add(1);
                    if let Some(ref tx) = self.cmd_tx {
                        let _ = tx.send(WorkerCmd::RestoreCarPlayAp {
                            iface: self.default_iface.clone(),
                        });
                    }
                }
            }
        }

        if want_powerdown && !self.controller.is_reverse_engaged() {
            effects.enter_powerdown_sleep = true;
            if let PostDriveState::Sleeping { reason } = self.controller.state() {
                effects.sleep_reason = Some(reason.clone());
            }
        }
        effects.display_darkened = self.controller.is_display_darkened();
        effects
    }
}

impl Drop for PostDriveRuntime {
    fn drop(&mut self) {
        self.cancel_flag.store(true, Ordering::Release);
        if let Some(tx) = self.cmd_tx.take() {
            let _ = tx.send(WorkerCmd::Shutdown);
        }
        if !self.skip_join_on_drop
            && let Some(h) = self.worker.take()
        {
            let _ = h.join();
        }
        let _ = remove_wpa_config_secure(&self.wpa_conf_path);
    }
}

fn merge_effects(dst: &mut PostDriveStepEffects, src: PostDriveStepEffects) {
    if src.display_brightness.is_some() {
        dst.display_brightness = src.display_brightness;
    }
    dst.display_darkened = src.display_darkened;
    dst.vip_tx.extend(src.vip_tx);
    dst.quiesce_storage |= src.quiesce_storage;
    dst.resume_storage |= src.resume_storage;
    if src.enter_powerdown_sleep {
        dst.enter_powerdown_sleep = true;
        dst.sleep_reason = src.sleep_reason;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::{PowerEvent, ShutdownReason};
    use greenlight_hal_mazda_gen1::vip::{
        AtodByteOrder, AtodSampleWidth, MSG_ATOD_RESPONSE_1, VipLinkState,
    };
    use greenlight_sync::{
        Ed25519SigningKey, MAZDA_GEN1_BOARD_ID, MockOtaTransport, MockWifiPlatform, OTA_SCHEMA_V1,
        OtaAsset, OtaAssetKind, OtaManifest, Sha256, SignedOtaEnvelope,
    };
    use std::fs;
    use std::os::unix::fs::{PermissionsExt, symlink};
    use std::sync::Mutex;
    use std::sync::atomic::AtomicU64;
    use std::time::{Duration, Instant};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    struct TestDir(PathBuf);
    impl TestDir {
        fn new(tag: &str) -> Self {
            let id = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
            let p = std::env::temp_dir().join(format!(
                "gl-postdrive-daemon-{tag}-{}-{id}",
                std::process::id()
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            Self(p)
        }
        fn path(&self) -> &Path {
            &self.0
        }
    }
    impl Drop for TestDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[derive(Clone, Default)]
    struct SharedOps {
        ops: Arc<Mutex<Vec<String>>>,
    }

    struct RecordingWifi {
        inner: MockWifiPlatform,
        log: SharedOps,
        connect_delay_ms: u64,
    }

    impl WifiPlatform for RecordingWifi {
        fn stop_ap_services(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log.ops.lock().unwrap().push(format!("stop_ap:{iface}"));
            self.inner.stop_ap_services(iface)
        }
        fn switch_to_managed_mode(
            &mut self,
            iface: &str,
        ) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("managed:{iface}"));
            self.inner.switch_to_managed_mode(iface)
        }
        fn apply_sta_firewall_and_drop_ipv6_ra(
            &mut self,
            iface: &str,
        ) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("fw_on:{iface}"));
            self.inner.apply_sta_firewall_and_drop_ipv6_ra(iface)
        }
        fn link_up(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("link_up:{iface}"));
            self.inner.link_up(iface)
        }
        fn write_wpa_config(
            &mut self,
            path: &Path,
            content: &str,
        ) -> Result<(), greenlight_sync::WifiError> {
            self.log.ops.lock().unwrap().push("write_wpa".to_string());
            greenlight_sync::write_wpa_config_secure(path, content)?;
            self.inner.write_wpa_config(path, content)
        }
        fn start_wpa_supplicant(
            &mut self,
            iface: &str,
            conf_path: &Path,
        ) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("start_wpa:{iface}"));
            self.inner.start_wpa_supplicant(iface, conf_path)
        }
        fn wait_sta_associated(
            &mut self,
            iface: &str,
            timeout: Duration,
        ) -> Result<(), greenlight_sync::WifiError> {
            if self.connect_delay_ms > 0 {
                thread::sleep(Duration::from_millis(self.connect_delay_ms));
            }
            self.log.ops.lock().unwrap().push(format!("assoc:{iface}"));
            self.inner.wait_sta_associated(iface, timeout)
        }
        fn acquire_dhcp_v4(
            &mut self,
            iface: &str,
            timeout: Duration,
        ) -> Result<greenlight_sync::StaLease, greenlight_sync::WifiError> {
            self.log.ops.lock().unwrap().push(format!("dhcp:{iface}"));
            self.inner.acquire_dhcp_v4(iface, timeout)
        }
        fn stop_sta_services(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("stop_sta:{iface}"));
            self.inner.stop_sta_services(iface)
        }
        fn remove_wpa_config(&mut self, path: &Path) -> Result<(), greenlight_sync::WifiError> {
            self.log.ops.lock().unwrap().push("remove_wpa".to_string());
            greenlight_sync::remove_wpa_config_secure(path)?;
            self.inner.remove_wpa_config(path)
        }
        fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("fw_off:{iface}"));
            self.inner.clear_sta_firewall(iface)
        }
        fn link_down(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("link_down:{iface}"));
            self.inner.link_down(iface)
        }
        fn restore_ap_mode(&mut self, iface: &str) -> Result<(), greenlight_sync::WifiError> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("restore_ap_ipv6:{iface}"));
            self.inner.restore_ap_mode(iface)
        }
    }

    struct RecordingApRestorer {
        log: SharedOps,
    }
    impl CarPlayApRestorer for RecordingApRestorer {
        fn restart_ap_services(&mut self, iface: &str) -> Result<(), String> {
            self.log
                .ops
                .lock()
                .unwrap()
                .push(format!("restart_ap_daemons:{iface}"));
            Ok(())
        }
    }

    fn sample_profile(sk: &Ed25519SigningKey) -> PostDriveSyncProfile {
        PostDriveSyncProfile {
            wifi: HomeWifiProfile {
                ssid: "GarageNet".into(),
                psk: "super-secret-home-psk".into(),
                iface: "wlan0".into(),
                country_code: "US".into(),
                assoc_timeout_ms: 5_000,
                dhcp_timeout_ms: 5_000,
                ca_bundle_path: PathBuf::from("/etc/ssl/certs/ca-certificates.crt"),
            },
            manifest_url: Some("https://ota.example.com/v4/manifest.json".into()),
            ota_trusted_keys: vec![OtaTrustedKeyConfig {
                key_id: "rel-2026".into(),
                pubkey_hex: sk.public_key().to_hex(),
            }],
            current_version_code: 3,
            allow_unverified_clock: true,
            policy: None,
        }
    }

    fn wait_for_tick_predicate(
        rt: &mut PostDriveRuntime,
        now_ms: &mut u64,
        mut pred: impl FnMut(&PostDriveRuntime, &PostDriveStepEffects) -> bool,
    ) -> PostDriveStepEffects {
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            *now_ms += 50;
            let eff = rt.tick(*now_ms);
            if pred(rt, &eff) {
                return eff;
            }
            thread::sleep(Duration::from_millis(15));
        }
        panic!("timed out waiting for PostDriveRuntime state; state={:?}", rt.state());
    }

    #[test]
    fn postdrive_config_defaults_off_and_enforces_0600_profile_and_atod_validation() {
        let off = PostDriveDaemonConfig::from_env_and_args(&["greenlightd".into(), "--cmu".into()]);
        assert!(!off.enabled);
        assert_eq!(off.telemetry_mode(), BatteryTelemetryMode::Uncalibrated);
        assert!(off.policy.restore_brightness >= POSTDRIVE_MIN_RESTORE_BRIGHTNESS);

        // Policy restore brightness is strictly floored at >= 1500
        let low_br = PostDrivePolicyOverrides {
            restore_brightness: Some(1_200),
            ..PostDrivePolicyOverrides::default()
        }
        .apply_sanitized();
        assert_eq!(low_br.restore_brightness, POSTDRIVE_MIN_RESTORE_BRIGHTNESS);

        // Profile loader rejects 0644 permissions & symlinks, accepts 0600 valid JSON
        let dir = TestDir::new("cfg");
        let sk = Ed25519SigningKey::from_seed([0x22u8; 32]);
        let prof = sample_profile(&sk);
        let prof_path = dir.path().join("postdrive-sync.json");
        fs::write(&prof_path, serde_json::to_string_pretty(&prof).unwrap()).unwrap();
        fs::set_permissions(&prof_path, fs::Permissions::from_mode(0o644)).unwrap();
        assert!(load_postdrive_profile_file(&prof_path).is_err());

        fs::set_permissions(&prof_path, fs::Permissions::from_mode(0o600)).unwrap();
        let sym = dir.path().join("prof-symlink.json");
        symlink(&prof_path, &sym).unwrap();
        assert!(load_postdrive_profile_file(&sym).is_err());

        let loaded = load_postdrive_profile_file(&prof_path).unwrap();
        assert_eq!(loaded.wifi.ssid, "GarageNet");
        assert!(!format!("{loaded:?}").contains("super-secret-home-psk"));

        // ATOD calibration file loader validates Layer-1 calibration and rejects symlinks
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        let cal_path = dir.path().join("atod.json");
        fs::write(&cal_path, serde_json::to_string_pretty(&cal).unwrap()).unwrap();
        let cal_sym = dir.path().join("atod-link.json");
        symlink(&cal_path, &cal_sym).unwrap();
        assert!(load_atod_calibration_file(&cal_sym).is_err());
        assert_eq!(load_atod_calibration_file(&cal_path).unwrap(), cal);

        // Full CLI flag wiring (`--enable-postdrive-sync --atod-calibration ... --postdrive-profile ...`)
        let cli_cfg = PostDriveDaemonConfig::from_env_and_args(&[
            "greenlightd".into(),
            "--cmu".into(),
            "--enable-postdrive-sync".into(),
            "--atod-calibration".into(),
            cal_path.to_str().unwrap().into(),
            "--postdrive-profile".into(),
            prof_path.to_str().unwrap().into(),
        ]);
        assert!(cli_cfg.enabled);
        assert_eq!(cli_cfg.telemetry_mode(), BatteryTelemetryMode::Calibrated);
        assert_eq!(cli_cfg.atod_calibration, Some(cal));
        assert!(cli_cfg.profile.is_some());
        assert!(cli_cfg.policy.restore_brightness >= POSTDRIVE_MIN_RESTORE_BRIGHTNESS);

        // Bad ATOD calibration fails closed to Uncalibrated (45 s cap)
        let bad_atod = PostDriveDaemonConfig::from_env_and_args(&[
            "greenlightd".into(),
            "--enable-postdrive-sync".into(),
            "--atod-calibration".into(),
            cal_sym.to_str().unwrap().into(),
            "--postdrive-profile".into(),
            prof_path.to_str().unwrap().into(),
        ]);
        assert!(bad_atod.enabled);
        assert_eq!(bad_atod.telemetry_mode(), BatteryTelemetryMode::Uncalibrated);
        assert!(bad_atod.atod_calibration.is_none());
    }

    #[test]
    fn postdrive_end_to_end_quiesce_first_sta_ota_stage_and_deep_sleep_with_psk_scrub() {
        let dir = TestDir::new("e2e-sleep");
        let sk = Ed25519SigningKey::from_seed([0x55u8; 32]);
        let prof = sample_profile(&sk);

        let payload = vec![0xabu8; 1024];
        let manifest = OtaManifest {
            schema: OTA_SCHEMA_V1,
            release_id: "gl-postdrive-v4".into(),
            version_code: 4,
            board: MAZDA_GEN1_BOARD_ID.into(),
            issued_epoch_s: 1_700_000_000,
            expires_epoch_s: 1_900_000_000,
            cmdline: None,
            assets: vec![OtaAsset {
                kind: OtaAssetKind::OsmTiles,
                rel_path: "maps/region.mvt".into(),
                url: "https://ota.example.com/v4/region.mvt".into(),
                size_bytes: payload.len() as u64,
                sha256: Sha256::hash_bytes(&payload).to_hex(),
            }],
        };
        let signed = SignedOtaEnvelope::sign("rel-2026", &sk, &manifest).unwrap();
        let manifest_bytes = serde_json::to_vec(&signed).unwrap();

        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        let wpa_conf = dir.path().join("run/sta-wpa.conf");
        let ram_stage = dir.path().join("shm/ota-stage");
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: Some(cal),
            profile: Some(prof),
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: wpa_conf.clone(),
            ram_stage_dir: ram_stage.clone(),
            ..PostDriveDaemonConfig::default()
        };

        let log = SharedOps::default();
        let wifi = RecordingWifi {
            inner: MockWifiPlatform::default(),
            log: log.clone(),
            connect_delay_ms: 0,
        };
        let ota_factory: OtaTransportFactory = Box::new(move |_| {
            let mut tr = MockOtaTransport::default();
            tr.responses.insert(
                "https://ota.example.com/v4/manifest.json".into(),
                manifest_bytes.clone(),
            );
            tr.responses.insert(
                "https://ota.example.com/v4/region.mvt".into(),
                payload.clone(),
            );
            Box::new(tr)
        });
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            wifi,
            ota_factory,
            RecordingApRestorer { log: log.clone() },
        );
        assert_eq!(rt.telemetry_mode(), BatteryTelemetryMode::Calibrated);

        // 1. ACC OFF -> darkens backlight immediately, asserts VIP power hold, triggers <=250ms quiesce,
        //    and MUST NOT start STA before storage quiesce completes!
        let e1 = rt.on_hal_event(1_000, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        assert_eq!(e1.display_brightness, Some(0));
        assert!(e1.display_darkened);
        assert!(e1.quiesce_storage);
        assert!(!e1.enter_powerdown_sleep);
        assert_eq!(e1.vip_tx, vec![VipMessage::ascii_bool(MSG_POWER_HOLD, true)]);
        assert!(log.ops.lock().unwrap().is_empty());

        // 2. Feed calibrated Layer-1 VIP ATOD 0x0081 frame -> Layer-2 PowerEvent::BatteryVoltageMv!
        let mut vip_state = VipLinkState::new();
        vip_state.set_atod_calibration(Some(cal));
        let ok_atod = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_1,
            payload: vec![0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8],
        }
        .encode();
        let (_, hal_evs) = vip_state.on_rx_frame(&ok_atod, false);
        assert_eq!(hal_evs.len(), 1);
        assert!(matches!(
            hal_evs[0],
            CarEvent::Power(PowerEvent::BatteryVoltageMv { .. })
        ));

        // 3. Quiesce finishes (< 410 ms) -> starts STA sync + signed OTA RAM staging + teardown -> deep sleep!
        let _ = rt.on_storage_quiesced(1_080);
        let _ = rt.on_hal_event(1_100, &hal_evs[0]);

        let mut now_ms = 1_150;
        let sleep_eff = wait_for_tick_predicate(&mut rt, &mut now_ms, |r, eff| {
            eff.enter_powerdown_sleep
                && matches!(
                    r.state(),
                    PostDriveState::Sleeping {
                        reason: YieldReason::SyncCompleted
                    }
                )
        });
        assert!(sleep_eff.enter_powerdown_sleep);
        assert_eq!(sleep_eff.display_brightness, Some(0));
        assert_eq!(rt.last_staged_release_id(), Some("gl-postdrive-v4"));
        // Verified OTA asset staged in RAM & temporary PSK config zeroized + unlinked!
        assert!(ram_stage.join("maps/region.mvt").is_file());
        assert!(!wpa_conf.exists());

        // Verify strict firewall-before-link-up and full cleanup sequence
        let ops = log.ops.lock().unwrap().clone();
        let fw_pos = ops.iter().position(|s| s == "fw_on:wlan0").unwrap();
        let up_pos = ops.iter().position(|s| s == "link_up:wlan0").unwrap();
        let wpa_pos = ops.iter().position(|s| s == "write_wpa").unwrap();
        let rm_pos = ops.iter().position(|s| s == "remove_wpa").unwrap();
        let fw_off = ops.iter().position(|s| s == "fw_off:wlan0").unwrap();
        assert!(fw_pos < up_pos && up_pos < wpa_pos && wpa_pos < rm_pos && rm_pos < fw_off);
    }

    #[test]
    fn postdrive_fmvss111_reverse_restores_backlight_and_acc_on_restores_carplay_ap_and_ipv6() {
        let dir = TestDir::new("rev-acc-on");
        let sk = Ed25519SigningKey::from_seed([0x77u8; 32]);
        let mut prof = sample_profile(&sk);
        prof.manifest_url = None; // Wi-Fi connect only

        let wpa_conf = dir.path().join("run/sta-wpa.conf");
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: None, // Uncalibrated -> conservative 45 s cap
            profile: Some(prof),
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: wpa_conf.clone(),
            ram_stage_dir: dir.path().join("shm/stage"),
            ..PostDriveDaemonConfig::default()
        };

        let log = SharedOps::default();
        let wifi = RecordingWifi {
            inner: MockWifiPlatform::default(),
            log: log.clone(),
            connect_delay_ms: 80,
        };
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            wifi,
            Box::new(|_| Box::new(MockOtaTransport::default())),
            RecordingApRestorer { log: log.clone() },
        );
        assert_eq!(rt.telemetry_mode(), BatteryTelemetryMode::Uncalibrated);

        // ACC OFF -> quiesce -> start STA sync
        let _ = rt.on_hal_event(100, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        let _ = rt.on_storage_quiesced(150);
        assert!(rt.is_display_darkened());

        // 0 ms Reverse engages mid-sync -> MUST immediately restore backlight >= 1500, assert hold,
        // abort STA, and refuse to sleep!
        let rev_eff = rt.on_reverse_changed(170, true);
        assert!(
            rev_eff
                .display_brightness
                .is_some_and(|b| b >= POSTDRIVE_MIN_RESTORE_BRIGHTNESS)
        );
        assert!(!rev_eff.display_darkened);
        assert!(!rev_eff.enter_powerdown_sleep);
        assert!(rev_eff.vip_tx.contains(&VipMessage::ascii_bool(MSG_POWER_HOLD, true)));
        assert!(rev_eff
            .vip_tx
            .contains(&VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true)));

        // SafeShutdown while Reverse is engaged MUST be inhibited (FMVSS 111)!
        let sd_rev = rt.on_hal_event(
            180,
            &CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::LowVoltage,
                deadline_ms: 0,
            }),
        );
        assert!(!sd_rev.enter_powerdown_sleep);

        // Driver turns ACC ON -> restores CarPlay AP (`disable_ipv6=0` + `iw __ap` BEFORE hostapd)
        // and resumes removable storage!
        let acc_eff = rt.on_hal_event(200, &CarEvent::Power(PowerEvent::AccChanged { on: true }));
        assert!(acc_eff.resume_storage);
        assert!(!acc_eff.enter_powerdown_sleep);

        // Wait for background worker to finish AP restoration
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut restored = false;
        while Instant::now() < deadline {
            let _ = rt.tick(250);
            {
                let ops = log.ops.lock().unwrap();
                if ops.iter().any(|s| s == "restart_ap_daemons:wlan0") {
                    let ipv6_pos = ops.iter().position(|s| s == "restore_ap_ipv6:wlan0").unwrap();
                    let ap_pos = ops
                        .iter()
                        .position(|s| s == "restart_ap_daemons:wlan0")
                        .unwrap();
                    assert!(
                        ipv6_pos < ap_pos,
                        "IPv6/__ap restore MUST precede hostapd restart"
                    );
                    restored = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(15));
        }
        assert!(restored);
        assert!(!wpa_conf.exists());
    }

    #[test]
    fn postdrive_instant_yield_on_critical_11_5v_and_safe_shutdown() {
        let dir = TestDir::new("crit-yield");
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: Some(cal),
            profile: None,
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: dir.path().join("run/sta-wpa.conf"),
            ram_stage_dir: dir.path().join("shm/stage"),
            ..PostDriveDaemonConfig::default()
        };

        let log = SharedOps::default();
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            RecordingWifi {
                inner: MockWifiPlatform::default(),
                log: log.clone(),
                connect_delay_ms: 0,
            },
            Box::new(|_| Box::new(MockOtaTransport::default())),
            RecordingApRestorer { log },
        );

        let _ = rt.on_hal_event(0, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        // Single-sample 11.45 V (<= 11.5 V critical floor) via Layer-2 BatteryVoltageMv -> instant sleep!
        let crit = rt.on_hal_event(
            80,
            &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_450 }),
        );
        assert!(crit.enter_powerdown_sleep);
        assert_eq!(crit.display_brightness, Some(0));
        assert!(matches!(
            crit.sleep_reason,
            Some(YieldReason::CriticalBatteryVoltage {
                voltage_mv: 11_450,
                ..
            })
        ));
    }

    #[test]
    fn postdrive_stale_atod_yields_cleanly_to_deep_sleep() {
        let dir = TestDir::new("stale-atod");
        let sk = Ed25519SigningKey::from_seed([0x99u8; 32]);
        let mut prof = sample_profile(&sk);
        prof.manifest_url = None;
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: Some(cal),
            profile: Some(prof),
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: dir.path().join("run/sta-wpa.conf"),
            ram_stage_dir: dir.path().join("shm/stage"),
            ..PostDriveDaemonConfig::default()
        };

        let log = SharedOps::default();
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            RecordingWifi {
                inner: MockWifiPlatform::default(),
                log: log.clone(),
                connect_delay_ms: 300,
            },
            Box::new(|_| Box::new(MockOtaTransport::default())),
            RecordingApRestorer { log },
        );

        let _ = rt.on_hal_event(0, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        let _ = rt.on_storage_quiesced(100);
        // No BatteryVoltageMv arrives for > 15 s -> stale guard triggers teardown!
        let td = rt.tick(15_200);
        assert!(!td.enter_powerdown_sleep);
        assert!(matches!(
            rt.state(),
            PostDriveState::TearingDown {
                reason: YieldReason::AtodTelemetryStale { .. },
                ..
            }
        ));
        // Teardown timeout / completion transitions cleanly into deep sleep
        let slp = rt.tick(17_000);
        assert!(slp.enter_powerdown_sleep);
        assert!(matches!(
            slp.sleep_reason,
            Some(YieldReason::AtodTelemetryStale { .. })
        ));
    }

    #[test]
    fn postdrive_debounced_11_9v_with_hysteresis_and_vip_pegged_fault_yields_to_sleep() {
        let dir = TestDir::new("debounced-11-9v");
        let sk = Ed25519SigningKey::from_seed([0x33u8; 32]);
        let mut prof = sample_profile(&sk);
        prof.manifest_url = None;

        // Exact 10 mV/LSB calibration: raw 1180 -> 11_800 mV, 1198 -> 11_980 mV, 1182 -> 11_820 mV
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            0,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            1150,
            11_500,
            1420,
            14_200,
        )
        .unwrap();
        let wpa_conf = dir.path().join("run/sta-wpa.conf");
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: Some(cal),
            profile: Some(prof),
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: wpa_conf.clone(),
            ram_stage_dir: dir.path().join("shm/stage"),
            ..PostDriveDaemonConfig::default()
        };

        let log = SharedOps::default();
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            RecordingWifi {
                inner: MockWifiPlatform::default(),
                log: log.clone(),
                connect_delay_ms: 400,
            },
            Box::new(|_| Box::new(MockOtaTransport::default())),
            RecordingApRestorer { log },
        );

        let mut vip_state = VipLinkState::new();
        vip_state.set_atod_calibration(Some(cal));

        let _ = rt.on_hal_event(0, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        let _ = rt.on_storage_quiesced(50);

        let feed_raw = |vip_st: &mut VipLinkState, rt: &mut PostDriveRuntime, t: u64, raw: u16| {
            let frame = VipMessage {
                msg_id: MSG_ATOD_RESPONSE_1,
                payload: raw.to_le_bytes().to_vec(),
            }
            .encode();
            let (_, evs) = vip_st.on_rx_frame(&frame, false);
            for ev in evs {
                let _ = rt.on_hal_event(t, &ev);
            }
        };

        // 1. First low reading (11.80 V < 11.90 V) -> streak = 1, still holding
        feed_raw(&mut vip_state, &mut rt, 1_000, 1180);
        assert!(matches!(rt.state(), PostDriveState::HoldingForSync { .. }));

        // 2. Pegged 0xFFFF fault frame -> Layer-1 drops fail-closed, streak preserved!
        feed_raw(&mut vip_state, &mut rt, 2_000, 0xffff);
        assert!(matches!(rt.state(), PostDriveState::HoldingForSync { .. }));

        // 3. Ripple 11.98 V (< 11.90 + 0.15 = 12.05 V hysteresis) -> MUST NOT clear streak!
        feed_raw(&mut vip_state, &mut rt, 3_000, 1198);
        assert!(matches!(rt.state(), PostDriveState::HoldingForSync { .. }));

        // 4. Second low reading (11.82 V < 11.90 V) -> streak reaches 2 -> TearingDown!
        feed_raw(&mut vip_state, &mut rt, 4_000, 1182);
        assert!(matches!(
            rt.state(),
            PostDriveState::TearingDown {
                reason: YieldReason::LowBatteryVoltage {
                    voltage_mv: 11_820,
                    cutoff_mv: 11_900,
                },
                ..
            }
        ));

        let mut now_ms = 4_100;
        let sleep_eff = wait_for_tick_predicate(&mut rt, &mut now_ms, |r, eff| {
            eff.enter_powerdown_sleep
                && matches!(
                    r.state(),
                    PostDriveState::Sleeping {
                        reason: YieldReason::LowBatteryVoltage { .. }
                    }
                )
        });
        assert!(sleep_eff.enter_powerdown_sleep);
        assert!(!wpa_conf.exists());
    }

    #[test]
    fn atomic_backlight_sink_dark_override_clamps_to_zero_and_releases_on_reverse() {
        use crate::subsystems::AtomicBacklightSink;
        use greenlight_hal_mazda_gen1::backlight::BacklightSink;
        use std::sync::atomic::AtomicU16;

        let target = Arc::new(AtomicU16::new(4000));
        let dark = Arc::new(AtomicBool::new(false));
        let mut sink =
            AtomicBacklightSink::new(Arc::clone(&target)).with_dark_override(Arc::clone(&dark));

        sink.apply_brightness(3200).unwrap();
        assert_eq!(target.load(Ordering::Acquire), 3200);

        // Post-drive dark mode active -> UI thread writes are clamped to 0!
        dark.store(true, Ordering::Release);
        sink.apply_brightness(3200).unwrap();
        assert_eq!(target.load(Ordering::Acquire), 0);

        // FMVSS 111 Reverse clears dark_override -> full brightness applies immediately!
        dark.store(false, Ordering::Release);
        sink.apply_brightness(4200).unwrap();
        assert_eq!(target.load(Ordering::Acquire), 4200);
    }

    #[test]
    fn postdrive_late_mount_hydrates_atod_and_profile_while_driving_and_harmonizes_env() {
        let dir = TestDir::new("late-hydrate");
        let late_atod_path = dir.path().join("mnt-data/atod.json");
        let late_prof_path = dir.path().join("mnt-data/postdrive-sync.json");

        // 1. Parse flags at T=0 BEFORE /mnt/data mounts (also verifying `#3`-harmonized
        //    `GREENLIGHT_ATOD_CALIBRATION` fallback alongside `GREENLIGHT_ATOD_CALIBRATION_PATH`).
        let mut cfg = PostDriveDaemonConfig::parse_flags_with_env(
            &["greenlightd".into(), "--cmu".into()],
            |k| match k {
                "GREENLIGHT_ENABLE_POSTDRIVE_SYNC" => Some("1".into()),
                "GREENLIGHT_ATOD_CALIBRATION" => Some(late_atod_path.to_str().unwrap().into()),
                "GREENLIGHT_POSTDRIVE_PROFILE_PATH" => Some(late_prof_path.to_str().unwrap().into()),
                _ => None,
            },
        );
        cfg.wpa_conf_path = dir.path().join("run/sta-wpa.conf");
        cfg.ram_stage_dir = dir.path().join("shm/stage");
        assert!(cfg.enabled);
        assert_eq!(cfg.atod_calibration_path, Some(late_atod_path.clone()));
        assert_eq!(cfg.profile_path, Some(late_prof_path.clone()));
        assert!(cfg.atod_calibration.is_none());
        assert!(cfg.profile.is_none());

        let log = SharedOps::default();
        let mut rt = PostDriveRuntime::start_with_backends(
            &cfg,
            RecordingWifi {
                inner: MockWifiPlatform::default(),
                log: log.clone(),
                connect_delay_ms: 0,
            },
            Box::new(|_| Box::new(MockOtaTransport::default())),
            RecordingApRestorer { log: log.clone() },
        );

        // At T=0 (storage not yet mounted): fails closed cleanly to Uncalibrated + no profile
        assert!(rt.try_hydrate_from_disk(0, false, true).is_none());
        assert_eq!(rt.telemetry_mode(), BatteryTelemetryMode::Uncalibrated);
        assert!(!rt.is_profile_loaded());

        // 2. Simulate USB SD GL_DATA mounting at T=2.1 s with calibrated ATOD + 0600 profile
        fs::create_dir_all(dir.path().join("mnt-data")).unwrap();
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        fs::write(&late_atod_path, serde_json::to_string_pretty(&cal).unwrap()).unwrap();

        let sk = Ed25519SigningKey::from_seed([0x44u8; 32]);
        let mut prof = sample_profile(&sk);
        prof.manifest_url = None;
        fs::write(&late_prof_path, serde_json::to_string_pretty(&prof).unwrap()).unwrap();
        fs::set_permissions(&late_prof_path, fs::Permissions::from_mode(0o600)).unwrap();

        // Edge-triggered hydration when `storage_persistent` transitions false -> true!
        let hydrated = rt.try_hydrate_from_disk(2_100, true, false);
        assert_eq!(hydrated, Some(cal));
        assert_eq!(rt.telemetry_mode(), BatteryTelemetryMode::Calibrated);
        assert!(rt.is_profile_loaded());

        // 3. Later ACC OFF -> quiesce -> STA sync MUST succeed using the lazily hydrated profile!
        let _ = rt.on_hal_event(10_000, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
        let _ = rt.on_storage_quiesced(10_060);
        let mut now_ms = 10_100;
        let sleep_eff = wait_for_tick_predicate(&mut rt, &mut now_ms, |r, eff| {
            eff.enter_powerdown_sleep
                && matches!(
                    r.state(),
                    PostDriveState::Sleeping {
                        reason: YieldReason::SyncCompleted
                    }
                )
        });
        assert!(sleep_eff.enter_powerdown_sleep);
        assert!(log.ops.lock().unwrap().iter().any(|s| s == "dhcp:wlan0"));
    }

    #[test]
    fn postdrive_prewake_arbiter_handles_drive_park_stray_wake_door_unlock_and_mid_sync_unlock() {
        use crate::prewake::{PreWakeVipBridge, VipPowerdownDecision};

        let dir = TestDir::new("seam-arbiter");
        let sk = Ed25519SigningKey::from_seed([0x88u8; 32]);
        let mut prof = sample_profile(&sk);
        prof.manifest_url = None;
        let cfg = PostDriveDaemonConfig {
            enabled: true,
            atod_calibration: None,
            profile: Some(prof),
            policy: sanitize_daemon_policy(PostDrivePolicy::default()),
            wpa_conf_path: dir.path().join("run/sta-wpa.conf"),
            ram_stage_dir: dir.path().join("shm/stage"),
            ..PostDriveDaemonConfig::default()
        };

        // --- Case (a) P1-1: Normal drive Awake (prewake hold_power=true) -> park AccChanged{false}
        //     MUST enter #4 PostDriveRuntime & block legacy 6 s sleep without triggering #3 powerdown! ---
        {
            let log = SharedOps::default();
            let mut rt = PostDriveRuntime::start_with_backends(
                &cfg,
                RecordingWifi {
                    inner: MockWifiPlatform::default(),
                    log: log.clone(),
                    connect_delay_ms: 80,
                },
                Box::new(|_| Box::new(MockOtaTransport::default())),
                RecordingApRestorer { log: log.clone() },
            );
            let bridge = PreWakeVipBridge::new(true);
            bridge.set_hold_power(true); // PreWakeState::Awake keeps hold_power = true!
            let mut arbiter = VipPowerModeArbiter::new(true, true, true);
            assert!(arbiter.ever_saw_acc_on());

            let acc_off = CarEvent::Power(PowerEvent::AccChanged { on: false });
            let r = arbiter.route_vip_event(&acc_off, rt.is_acc_off_active());
            assert!(r.forward_to_postdrive, "P1-1: park MUST enter #4 despite Awake hold_power=true");
            assert!(
                !r.forward_to_prewake,
                "park when #4 active MUST NOT push AccOff to #3 Awake->request_powerdown()"
            );
            assert!(!r.run_legacy_acc_persist);

            let eff = rt.on_hal_event(1_000, &acc_off);
            assert!(eff.quiesce_storage);
            assert!(rt.is_acc_off_active());
            assert!(
                !arbiter.allow_legacy_or_prewake_powerdown(
                    rt.is_acc_off_active(),
                    bridge.is_powerdown_requested()
                ),
                "6 s legacy debounce MUST be blocked while #4 holds ACC-OFF"
            );

            // P2-1: DoorUnlockWake mid-post-drive-sync MUST NOT be pushed to #3 PreWake!
            let unlock = CarEvent::Power(PowerEvent::DoorUnlockWake);
            let r_unlock = arbiter.route_vip_event(&unlock, rt.is_acc_off_active());
            assert!(
                !r_unlock.forward_to_prewake,
                "P2-1: DoorUnlockWake mid-#4 sync must not enter HeadlessPreWake"
            );
            // BatteryVoltageMv still forwards to both #3 and #4
            let batt = CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_400 });
            let r_batt = arbiter.route_vip_event(&batt, rt.is_acc_off_active());
            assert!(r_batt.forward_to_prewake && r_batt.forward_to_postdrive);
        }

        // --- Case (b) P1-2: Cold-boot ACC-OFF stray wake (init_acc_on=false) -> AccChanged{false}
        //     MUST be ignored by #4 so #3's 6 s stray-wake sleep executes cleanly! ---
        {
            let log = SharedOps::default();
            let rt = PostDriveRuntime::start_with_backends(
                &cfg,
                RecordingWifi {
                    inner: MockWifiPlatform::default(),
                    log: log.clone(),
                    connect_delay_ms: 0,
                },
                Box::new(|_| Box::new(MockOtaTransport::default())),
                RecordingApRestorer { log: log.clone() },
            );
            let bridge = PreWakeVipBridge::new(true); // ColdSleep: hold_power=false
            let mut arbiter = VipPowerModeArbiter::new(true, true, false);
            assert!(!arbiter.ever_saw_acc_on());

            let acc_off = CarEvent::Power(PowerEvent::AccChanged { on: false });
            let r = arbiter.route_vip_event(&acc_off, rt.is_acc_off_active());
            assert!(!r.forward_to_postdrive, "P1-2: stray wake must NOT start #4 STA sync");
            assert!(r.forward_to_prewake);
            assert!(r.run_legacy_acc_persist);
            assert!(!rt.is_acc_off_active());

            let dec = bridge.vip_powerdown_decision(
                false,
                false,
                Some(Duration::from_secs(6)),
                None,
            );
            assert_eq!(dec, VipPowerdownDecision::Execute);
            assert!(arbiter.allow_legacy_or_prewake_powerdown(
                rt.is_acc_off_active(),
                bridge.is_powerdown_requested()
            ));
            assert!(log.ops.lock().unwrap().is_empty());
        }

        // --- Case (c) P1-2: Cold-boot Door-Unlock Pre-Wake (init_acc_on=false) -> AccChanged{false}
        //     preserves CarPlay AP -> later AccChanged{true} latches ever_saw_acc_on -> subsequent
        //     park AccChanged{false} runs #4 end-to-end! ---
        {
            let log = SharedOps::default();
            let mut rt = PostDriveRuntime::start_with_backends(
                &cfg,
                RecordingWifi {
                    inner: MockWifiPlatform::default(),
                    log: log.clone(),
                    connect_delay_ms: 0,
                },
                Box::new(|_| Box::new(MockOtaTransport::default())),
                RecordingApRestorer { log: log.clone() },
            );
            let bridge = PreWakeVipBridge::new(true);
            let mut arbiter = VipPowerModeArbiter::new(true, true, false);

            // 1. DoorUnlockWake -> forwards to #3 (CarPlay AP warm-up)
            let unlock = CarEvent::Power(PowerEvent::DoorUnlockWake);
            let r1 = arbiter.route_vip_event(&unlock, rt.is_acc_off_active());
            assert!(r1.forward_to_prewake);
            assert!(!arbiter.ever_saw_acc_on());

            // 2. Redundant VIP AccChanged{false} during pre-wake -> MUST NOT touch #4 or CarPlay AP!
            let acc_off = CarEvent::Power(PowerEvent::AccChanged { on: false });
            let r2 = arbiter.route_vip_event(&acc_off, rt.is_acc_off_active());
            assert!(!r2.forward_to_postdrive);
            assert!(r2.forward_to_prewake);
            assert!(!rt.is_acc_off_active());

            // If pre-wake times out before ACC ON -> #3 powerdown is permitted!
            bridge.request_powerdown();
            assert!(arbiter.allow_legacy_or_prewake_powerdown(
                rt.is_acc_off_active(),
                bridge.is_powerdown_requested()
            ));
            bridge.clear_powerdown_requested();

            // 3. Driver arrives & turns ACC ON -> latches ever_saw_acc_on, routes to BOTH #3 & #4
            let acc_on = CarEvent::Power(PowerEvent::AccChanged { on: true });
            let r3 = arbiter.route_vip_event(&acc_on, rt.is_acc_off_active());
            assert!(arbiter.ever_saw_acc_on());
            assert!(r3.forward_to_prewake);
            assert!(r3.forward_to_postdrive);
            assert!(r3.run_legacy_acc_persist); // Resumes GL_DATA if pre-wake quiesced it

            // 4. Later driver parks home -> AccChanged{false} triggers #4 STA sync & blocks 6 s sleep!
            let r4 = arbiter.route_vip_event(&acc_off, rt.is_acc_off_active());
            assert!(r4.forward_to_postdrive);
            assert!(!r4.forward_to_prewake);
            let _ = rt.on_hal_event(20_000, &acc_off);
            let _ = rt.on_storage_quiesced(20_050);
            assert!(rt.is_acc_off_active());
            assert!(!arbiter.allow_legacy_or_prewake_powerdown(rt.is_acc_off_active(), false));

            let mut now_ms = 20_100;
            let sleep_eff = wait_for_tick_predicate(&mut rt, &mut now_ms, |r, eff| {
                eff.enter_powerdown_sleep
                    && matches!(
                        r.state(),
                        PostDriveState::Sleeping {
                            reason: YieldReason::SyncCompleted
                        }
                    )
            });
            assert!(sleep_eff.enter_powerdown_sleep);
            assert!(log.ops.lock().unwrap().iter().any(|s| s == "dhcp:wlan0"));
        }
    }

    #[test]
    fn vip_atod_poll_config_enforces_allowlist_payload_bounds_cadence_and_standalone_opt_in() {
        // 1. Default OFF (v1.0 zero extra VIP TX frames)
        let def = PostDriveDaemonConfig::parse_flags_with_env(&["greenlightd".into()], |_| None);
        assert!(!def.enabled);
        assert!(def.vip_atod_poll.is_none());

        // 2. Allowlisted 0x0080 (empty payload) & 0x0082 (with hex payload) + interval clamping
        let p1 = VipAtodPollConfig::parse_spec("0x0080", None).unwrap();
        assert_eq!(p1.msg_id, MSG_ATOD_REQUEST_1);
        assert_eq!(p1.payload_bytes(), &[] as &[u8]);
        assert_eq!(p1.interval_ms, DEFAULT_VIP_ATOD_POLL_INTERVAL_MS);
        assert_eq!(p1.to_vip_message(), VipMessage::empty(MSG_ATOD_REQUEST_1));

        let p2 = VipAtodPollConfig::parse_spec("0x0082:01aF", Some(100)).unwrap();
        assert_eq!(p2.msg_id, MSG_ATOD_REQUEST_2);
        assert_eq!(p2.payload_bytes(), &[0x01, 0xaf]);
        assert_eq!(p2.interval_ms, MIN_VIP_ATOD_POLL_INTERVAL_MS);
        assert_eq!(
            p2.to_vip_message(),
            VipMessage {
                msg_id: MSG_ATOD_REQUEST_2,
                payload: vec![0x01, 0xaf]
            }
        );

        let p3 = VipAtodPollConfig::parse_spec("0x0080:00", Some(999_999)).unwrap();
        assert_eq!(p3.interval_ms, MAX_VIP_ATOD_POLL_INTERVAL_MS);

        // 3. Fail-closed allowlist rejects dangerous/reserved/RX-only MsgIDs & bad payloads
        for bad in [
            "0x0037",                                    // VIP self-reset
            "0x0048",                                    // Emergency
            "0x0051",                                    // Powerdown ready
            "0x0081",                                    // RX-only ATOD response 1
            "0x0083",                                    // RX-only ATOD response 2
            "0x020a",                                    // Boot fail
            "0080",                                      // missing 0x prefix
            "0x0080:abc",                                // odd hex length
            "0x0080:zz",                                 // non-hex
            "0x0080:00112233445566778899aabbccddeeff00", // 17 bytes > 16 cap
        ] {
            assert!(
                VipAtodPollConfig::parse_spec(bad, None).is_err(),
                "expected fail-closed rejection for '{bad}'"
            );
        }

        // 4. Cadence & safety gating: waits for vip_hello_seen & TX queue headroom (< 8)
        assert!(!p1.is_poll_due(1_000, None, false, 0));
        assert!(!p1.is_poll_due(1_000, None, true, 8));
        assert!(p1.is_poll_due(1_000, None, true, 0));
        assert!(!p1.is_poll_due(2_999, Some(1_000), true, 0));
        assert!(p1.is_poll_due(3_000, Some(1_000), true, 7));

        // 5. Standalone bench opt-in via CLI/env works even when --enable-postdrive-sync is OFF
        let bench = PostDriveDaemonConfig::parse_flags_with_env(
            &[
                "greenlightd".into(),
                "--cmu".into(),
                "--vip-atod-poll".into(),
                "0x0080:01".into(),
                "--vip-atod-poll-ms".into(),
                "1500".into(),
            ],
            |_| None,
        );
        assert!(!bench.enabled);
        let poll = bench.vip_atod_poll.expect("standalone ATOD poll active");
        assert_eq!(poll.msg_id, MSG_ATOD_REQUEST_1);
        assert_eq!(poll.payload_bytes(), &[0x01]);
        assert_eq!(poll.interval_ms, 1_500);

        // Env fallback + invalid spec fails closed to None
        let env_ok = PostDriveDaemonConfig::parse_flags_with_env(
            &["greenlightd".into()],
            |k| match k {
                "GREENLIGHT_VIP_ATOD_POLL" => Some("0x0082".into()),
                "GREENLIGHT_VIP_ATOD_POLL_MS" => Some("2500".into()),
                _ => None,
            },
        );
        assert_eq!(env_ok.vip_atod_poll.unwrap().msg_id, MSG_ATOD_REQUEST_2);
        assert_eq!(env_ok.vip_atod_poll.unwrap().interval_ms, 2_500);

        let env_bad = PostDriveDaemonConfig::parse_flags_with_env(
            &["greenlightd".into()],
            |k| (k == "GREENLIGHT_VIP_ATOD_POLL").then(|| "0x0051".into()),
        );
        assert!(env_bad.vip_atod_poll.is_none());
        assert!(env_bad.effective_vip_atod_poll(true).is_none());
    }

    #[test]
    fn mazda_gen1_empirical_50s_ceiling_atod_json_and_opt_in_0x0080_ch3_default() {
        // 1. Committed bench-verified board/mazda-gen1/atod-calibration.json loads cleanly and
        //    decodes all 7 real-silicon DPS-150 sweep points (11.50 V..14.20 V) inside ±35 mV!
        let repo_cal_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../board/mazda-gen1/atod-calibration.json");
        let cal = load_atod_calibration_file(&repo_cal_path)
            .expect("board/mazda-gen1/atod-calibration.json must load cleanly");
        assert_eq!(cal.msg_id, MSG_ATOD_RESPONSE_1);
        assert_eq!(cal.byte_offset, 0);
        assert_eq!(cal.width, AtodSampleWidth::U16(AtodByteOrder::LittleEndian));

        let mut vip_state = VipLinkState::new();
        vip_state.set_atod_calibration(Some(cal));
        for &(raw, expected_mv) in &[
            (763u16, 14_200u32),
            (708, 13_200),
            (675, 12_600),
            (654, 12_200),
            (646, 12_020),
            (638, 11_900),
            (616, 11_500),
        ] {
            let frame = VipMessage {
                msg_id: MSG_ATOD_RESPONSE_1,
                payload: raw.to_le_bytes().to_vec(),
            }
            .encode();
            let (_, evs) = vip_state.on_rx_frame(&frame, false);
            assert_eq!(evs.len(), 1);
            match evs[0] {
                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }) => {
                    let residual = (voltage_mv as i64 - expected_mv as i64).abs();
                    assert!(
                        residual <= 35,
                        "raw={raw} decoded {voltage_mv} mV vs {expected_mv} mV (residual {residual} mV > 35 mV)"
                    );
                }
                ref other => panic!("expected BatteryVoltageMv, got {other:?}"),
            }
        }

        // 2. Mazda Gen-1 hold ceiling clamps cleanly inside empirical 60.0 s post-0x0041 VIP hard-cut:
        //    <= 50 s hard cap, 45 s calibrated default, 35 s uncalibrated fail-closed cap.
        let def_cfg = PostDriveDaemonConfig::default();
        assert_eq!(
            def_cfg.policy.max_hold_ms,
            MAZDA_GEN1_DEFAULT_CALIBRATED_HOLD_MS
        );
        let over_policy = PostDrivePolicyOverrides {
            max_hold_ms: Some(120_000),
            ..PostDrivePolicyOverrides::default()
        }
        .apply_sanitized();
        assert_eq!(over_policy.max_hold_ms, MAZDA_GEN1_MAX_HOLD_MS);
        assert_eq!(
            effective_daemon_policy(&over_policy, BatteryTelemetryMode::Calibrated).max_hold_ms,
            MAZDA_GEN1_MAX_HOLD_MS
        );
        assert_eq!(
            effective_daemon_policy(&over_policy, BatteryTelemetryMode::Uncalibrated).max_hold_ms,
            MAZDA_GEN1_UNCALIBRATED_MAX_HOLD_MS
        );
        let short_policy = PostDrivePolicyOverrides {
            max_hold_ms: Some(20_000),
            ..PostDrivePolicyOverrides::default()
        }
        .apply_sanitized();
        assert_eq!(
            effective_daemon_policy(&short_policy, BatteryTelemetryMode::Uncalibrated).max_hold_ms,
            20_000
        );

        // 3. Strictly opt-in active VIP ATOD 0x0080 [0x03] default & RAM calibration path:
        //    - Default v1.0 daily driver (both OFF): ZERO extra VIP TX, no default cal path.
        let v1 = PostDriveDaemonConfig::parse_flags_with_env(&["greenlightd".into()], |_| None);
        assert!(!v1.enabled);
        assert!(v1.atod_calibration_path.is_none());
        assert!(v1.vip_atod_poll.is_none());
        assert!(v1.effective_vip_atod_poll(false).is_none());

        //    - --enable-prewake alone auto-defaults to 0x0080 [0x03] @ 2 s (or --vip-atod-poll-ms).
        let prewake_poll = v1
            .effective_vip_atod_poll(true)
            .expect("prewake must auto-enable verified 0x0080 [0x03] poll");
        assert_eq!(prewake_poll.msg_id, MSG_ATOD_REQUEST_1);
        assert_eq!(prewake_poll.payload_bytes(), &[MAZDA_GEN1_ATOD_BATTERY_CHANNEL]);
        assert_eq!(prewake_poll.interval_ms, DEFAULT_VIP_ATOD_POLL_INTERVAL_MS);

        let prewake_fast = PostDriveDaemonConfig::parse_flags_with_env(
            &[
                "greenlightd".into(),
                "--vip-atod-poll-ms".into(),
                "1000".into(),
            ],
            |_| None,
        );
        assert!(prewake_fast.effective_vip_atod_poll(false).is_none());
        assert_eq!(
            prewake_fast.effective_vip_atod_poll(true).unwrap().interval_ms,
            1_000
        );

        //    - --enable-postdrive-sync auto-defaults to 0x0080 [0x03] @ 2 s + RAM /etc/greenlight/atod-calibration.json.
        let pd = PostDriveDaemonConfig::parse_flags_with_env(
            &["greenlightd".into(), "--enable-postdrive-sync".into()],
            |_| None,
        );
        assert!(pd.enabled);
        assert_eq!(
            pd.atod_calibration_path,
            Some(PathBuf::from(DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH))
        );
        let pd_poll = pd.vip_atod_poll.expect("postdrive auto-default ATOD poll");
        assert_eq!(pd_poll.msg_id, MSG_ATOD_REQUEST_1);
        assert_eq!(pd_poll.payload_bytes(), &[0x03]);
        assert_eq!(pd_poll.interval_ms, DEFAULT_VIP_ATOD_POLL_INTERVAL_MS);

        //    - Explicit `--vip-atod-poll off` or invalid MsgID fails closed to None even when opted in!
        let pd_off = PostDriveDaemonConfig::parse_flags_with_env(
            &[
                "greenlightd".into(),
                "--enable-postdrive-sync".into(),
                "--vip-atod-poll".into(),
                "off".into(),
            ],
            |_| None,
        );
        assert!(pd_off.vip_atod_poll.is_none());
        assert!(pd_off.effective_vip_atod_poll(true).is_none());

        let pd_bad = PostDriveDaemonConfig::parse_flags_with_env(
            &[
                "greenlightd".into(),
                "--enable-postdrive-sync".into(),
                "--vip-atod-poll".into(),
                "0x0051".into(),
            ],
            |_| None,
        );
        assert!(pd_bad.vip_atod_poll.is_none());
        assert!(pd_bad.effective_vip_atod_poll(true).is_none());
    }
}
