// SPDX-License-Identifier: GPL-3.0-or-later
//! Layer-2 CarPlay Continuity, Mode Arbitration, Button Routing & Night-Mode Sync.
//!
//! Pure Layer-2 coordinator consuming `greenlight-carplay` and emitting pure
//! `mzd_protocol::HalCommand`s (ZERO `greenlight-hal-mazda-gen1` or `greenlight-persist` deps!).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

#[cfg(unix)]
pub mod unix_ipc;

use crate::clock_sync::{PhoneTimeObservation, PhoneTimeUpdate};
use greenlight_carplay::modes::ResourceTransfer;
use greenlight_carplay::{
    BenchLocationFeed, BorrowReason, ButtonRouter, ButtonRouterConfig, CallStatus,
    CallTimerTracker, CarPlayHidAction, CarPlayManeuverType, CarPlayRouteGuidance,
    CarPlayRouteState, CarPlayUiUrl, CommanderHomeMapping, ContinuityCommand, ContinuityEvent,
    Entity, FavoritesMapping, GnssFix, GnssFixQuality as CarPlayGnssFixQuality,
    LAZY_TAKE_SCREEN_ENV_VAR, LazyReclaimAction, LazyTakeScreenConfig, LazyTakeScreenMachine,
    LazyTakeTickAction, MAX_NAV_GAIN_DB, MIN_NAV_GAIN_DB, ModeArbitrator, ModeChangeRequest,
    ModeEffect, ModeTransferType, NativeDestination, NightModeOverride, NightModeSync,
    NmeaSentenceMask, OemIconSet, PostIdrFrameAction, ResourceConstraint, ResourceKind,
    RouteAction, encode_gpgga, encode_gphdt, encode_gprmc, encode_gpvtg, encode_nmea_bundle,
    parse_lazy_take_screen_secs, verify_nmea_sentence,
};
use greenlight_kodo::state::{
    AudioSource, HOME_STOP_CARPLAY, HardKey, KodoEngine, KodoInput, LifecycleOpState, Screen,
    StackStr,
};
use mzd_protocol::{
    AudioStream as MzdAudioStream, BluetoothDevice, CarKey, GnssFixObservation,
    GnssFixQuality as MzdGnssFixQuality, HalCommand, HudGuidanceSource,
};
use std::collections::VecDeque;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

pub const BUTTON_DEBOUNCE_MS: u64 = 40;
pub const AC_HOME_PULSE_MS: u64 = 100;
pub const CARPLAY_FOCUS_GRACE_MS: u64 = 1_500;
/// Safety upper bound (`ms`) while holding Greenlight's native screen crisp waiting for CarPlay's
/// first real H.264 IDR frame (`CarPlayVideoReady(true)`). Mirrors `CARPLAY_ENTER_HOLD_TIMEOUT_SECS`.
pub const PENDING_CARPLAY_VIDEO_TIMEOUT_MS: u64 = 4_000;
pub const VIDEO_DISCONNECT_GRACE_MS: u64 = 750;
pub const DEFAULT_NAV_MAZDA_STEP: u8 = 28;
/// Post-bond BT coexistence guard (`ms`) keeping `bt_coex_state = 1` so BlueZ post-SSP SDP
/// (`search_cb`) and iAP2 RFCOMM ch 19 never starve (`ETIMEDOUT 110`) on WL1285Q.
pub const PAIRING_HANDOFF_COEX_GUARD_MS: u64 = 2_500;
/// Earliest post-bond age (`ms`) at which a clean `connected: true -> false` BT ACL drop on the
/// newly paired phone (iAP2 `WifiCredentialsSent` + `LMP_DETACH`) may release the BT coex guard early.
pub const PAIRING_HANDOFF_EARLY_DROP_MIN_MS: u64 = 500;
/// Hard upper bound (`ms`) for post-bond pairing handoff protection if the new phone never connects.
pub const PAIRING_HANDOFF_TIMEOUT_MS: u64 = 15_000;
/// Hard upper bound (`ms`) for a targeted explicit connect (`ConnectPairedDevice` / `new_phone_paired`).
pub const EXPLICIT_CONNECT_TARGET_TIMEOUT_MS: u64 = 20_000;
/// Window (`ms`) after receiving a valid Layer-1 hardware GNSS fix during which opt-in
/// `BenchLocationFeed` stays suppressed so real vehicle GNSS always takes precedence.
pub const REAL_GNSS_BENCH_SUPPRESS_MS: u64 = 10_000;
const MAX_OUTBOX_LEN: usize = 64;

/// Native offline Maps action produced by [`GuestSubsystems::on_gnss_fix`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GnssMapsAction {
    Fix {
        lat_deg: f64,
        lon_deg: f64,
        heading_deg: f32,
        speed_mps: f32,
        horizontal_accuracy_m: f32,
        timestamp_ms: u64,
    },
    Lost,
    None,
}

/// Convert a validated Layer-1 [`GnssFixObservation`] (`EvtGnssFix` `0x0017`) into a
/// `greenlight_carplay::GnssFix` for CarPlay iAP2 `LocationInformation`.
///
/// Fails closed (`None`) whenever `obs.fix_quality == Invalid` or coordinates are missing /
/// out of WGS84 bounds (`[-90..=90]`, `[-180..=180]`), preventing indoor antenna-open invalid
/// epochs from ever reaching `cprxd` or iOS `locationd`.
pub fn gnss_obs_to_carplay_fix(obs: &GnssFixObservation, fallback_utc_ms: u64) -> Option<GnssFix> {
    if !obs.has_valid_fix() {
        return None;
    }
    let lat_e7 = obs.lat_e7?;
    let lon_e7 = obs.lon_e7?;
    if !(-900_000_000..=900_000_000).contains(&lat_e7)
        || !(-1_800_000_000..=1_800_000_000).contains(&lon_e7)
    {
        return None;
    }
    let fix_quality = match obs.fix_quality {
        MzdGnssFixQuality::Invalid => return None,
        MzdGnssFixQuality::Gps => CarPlayGnssFixQuality::GpsFix,
        MzdGnssFixQuality::Dgps => CarPlayGnssFixQuality::DgpsFix,
        MzdGnssFixQuality::DeadReckoning => CarPlayGnssFixQuality::DeadReckoning,
    };
    let timestamp_utc_ms = obs
        .utc_ms
        .filter(|&ms| ms >= 0)
        .map_or(fallback_utc_ms, |ms| ms as u64);
    let latitude_deg = f64::from(lat_e7) * 1e-7;
    let longitude_deg = f64::from(lon_e7) * 1e-7;
    let altitude_m = obs.alt_mm.map_or(0.0, |mm| (mm as f32) * 1e-3);
    let geoid_separation_m = obs.geoid_sep_mm.map_or(0.0, |mm| (mm as f32) * 1e-3);
    let speed_kph = obs.speed_cm_s.map_or(0.0, |cm_s| (cm_s as f32) * 0.036);
    let heading_deg = obs
        .heading_mdeg
        .map_or(0.0, |mdeg| ((mdeg as f32) * 1e-3).rem_euclid(360.0));
    let hdop = obs.hdop_e2.map_or(1.0, |h| (h as f32) * 0.01);

    let fix = GnssFix {
        timestamp_utc_ms,
        latitude_deg,
        longitude_deg,
        altitude_m,
        geoid_separation_m,
        speed_kph,
        heading_deg,
        satellites: obs.satellites.min(99),
        hdop,
        fix_quality,
    };
    fix.has_valid_finite_position().then_some(fix)
}

/// Build the canonical `\r\n`-terminated NMEA-0183 sentence bundle for `cprxd`'s
/// `ContinuityCommand::SendLocation` matching iOS's active [`NmeaSentenceMask`].
///
/// Prefers Layer-1's checksum-verified `$GP*`/`$GN*` raw sentences (`$xxGGA`, `$xxRMC` already
/// 1024-week rollover-normalized by `mzdd`, `$xxVTG`, `$xxHDT`) and cleanly synthesizes any
/// requested-but-absent sentence (e.g. `$GPHDT` when Mazda's ST Teseo II omits HDT yet provides
/// valid `heading_mdeg`, or minimal synthetic fixes without NMEA TLVs). Never fabricates a
/// 1970 `$GPRMC` when `obs.utc_ms` is absent or a fake `0.0°` `$GPHDT` when heading is absent.
pub fn build_carplay_nmea_sentences(
    obs: &GnssFixObservation,
    fix: &GnssFix,
    mask: NmeaSentenceMask,
) -> Vec<String> {
    let mut raw_gga: Option<String> = None;
    let mut raw_rmc: Option<String> = None;
    let mut raw_vtg: Option<String> = None;
    let mut raw_hdt: Option<String> = None;

    for sentence in &obs.nmea_sentences {
        let trimmed = sentence.trim_end_matches(['\r', '\n']);
        if !verify_nmea_sentence(trimmed) {
            continue;
        }
        let Some(rest) = trimmed.strip_prefix('$') else {
            continue;
        };
        let Some((tag, _)) = rest.split_once(',') else {
            continue;
        };
        if tag.len() != 5 {
            continue;
        }
        // Only accept GPS (`GP`) and combined GNSS (`GN`) talkers matching `cprxd`'s allowlist.
        if !matches!(&tag[0..2], "GP" | "GN") {
            continue;
        }
        let body = rest.split_once('*').map_or(rest, |(b, _)| b);
        let canonical = format!("{trimmed}\r\n");
        match &tag[2..5] {
            "GGA" => {
                // Never forward a quality-0 GGA sentence to iOS `locationd`.
                if body
                    .split(',')
                    .nth(6)
                    .is_some_and(|q| !q.is_empty() && q != "0")
                {
                    raw_gga = Some(canonical);
                }
            }
            "RMC" => {
                // Never forward a Void (`V`) RMC sentence to iOS `locationd`.
                if body.split(',').nth(2) == Some("A") {
                    raw_rmc = Some(canonical);
                }
            }
            "VTG" => raw_vtg = Some(canonical),
            "HDT" => raw_hdt = Some(canonical),
            _ => {}
        }
    }

    let mut out = Vec::with_capacity(4);
    if mask.gpgga {
        out.push(raw_gga.unwrap_or_else(|| encode_gpgga(fix)));
    }
    if mask.gprmc {
        if let Some(rmc) = raw_rmc {
            out.push(rmc);
        } else if obs.utc_ms.is_some() {
            out.push(encode_gprmc(fix));
        }
    }
    if mask.gpvtg {
        out.push(raw_vtg.unwrap_or_else(|| encode_gpvtg(fix)));
    }
    if mask.gphdt {
        if let Some(hdt) = raw_hdt {
            out.push(hdt);
        } else if obs.heading_mdeg.is_some() {
            out.push(encode_gphdt(fix));
        }
    }
    out
}

/// Normalize a Bluetooth / CarPlay device display name for cross-subsystem comparison
/// (trims whitespace, folds Unicode curly apostrophes `’`/`‘` to ASCII `'`, lowercases).
pub fn normalize_device_name(raw: &str) -> Option<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let norm: String = trimmed
        .chars()
        .map(|c| match c {
            '\u{2018}' | '\u{2019}' | '\u{2032}' => '\'',
            other => other,
        })
        .collect::<String>()
        .to_lowercase();
    (!norm.is_empty()).then_some(norm)
}

fn push_bounded<T>(q: &mut VecDeque<T>, item: T, queue_name: &'static str) {
    if q.len() >= MAX_OUTBOX_LEN {
        gl_warn!("SUBSYS_OUTBOX_OVERFLOW: queue={queue_name} cap={MAX_OUTBOX_LEN} dropping_oldest");
        let _ = q.pop_front();
    }
    q.push_back(item);
}

const fn take_anytime(entity: Entity) -> ResourceTransfer {
    ResourceTransfer {
        transfer: ModeTransferType::Take,
        entity,
        reason: None,
        take_constraint: Some(ResourceConstraint::Anytime),
        borrow_constraint: Some(ResourceConstraint::Anytime),
    }
}

const fn transient_transfer(transfer: ModeTransferType, entity: Entity) -> ResourceTransfer {
    ResourceTransfer {
        transfer,
        entity,
        reason: Some(BorrowReason::TransientUi),
        take_constraint: None,
        borrow_constraint: None,
    }
}

pub fn mazda_nav_step_to_gain_db(step: u8, max_volume: u8) -> f32 {
    let max_v = max_volume.max(28);
    let s = step.clamp(4, max_v);
    let raw = if s < DEFAULT_NAV_MAZDA_STEP {
        -f32::from(DEFAULT_NAV_MAZDA_STEP - s)
    } else if s > DEFAULT_NAV_MAZDA_STEP {
        let span = f32::from(max_v - DEFAULT_NAV_MAZDA_STEP);
        (f32::from(s - DEFAULT_NAV_MAZDA_STEP) * (MAX_NAV_GAIN_DB / span) * 10.0).round() / 10.0
    } else {
        0.0
    };
    raw.clamp(MIN_NAV_GAIN_DB, MAX_NAV_GAIN_DB)
}

pub fn button_router_config_from_env() -> ButtonRouterConfig {
    let mut cfg = ButtonRouterConfig::default();
    if let Ok(v) = std::env::var("GREENLIGHT_HOME_MODE") {
        match v.trim().to_ascii_lowercase().as_str() {
            "fav" | "favorites" => {
                cfg.home_mapping = CommanderHomeMapping::StockMazda;
                cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
            }
            "short" => {
                cfg.home_mapping = CommanderHomeMapping::ShortExitsToGreenlight;
                cfg.favorites_mapping = FavoritesMapping::NativeFavorites;
            }
            "" => {}
            other => {
                gl_warn!(
                    "GREENLIGHT_HOME_MODE_ERR: unsupported value '{other}' (expected 'fav'|'short') — using default"
                );
            }
        }
    }
    cfg
}

/// Resolve [`LazyTakeScreenConfig`] from `GREENLIGHT_LAZY_TAKE_SCREEN_SECS`:
/// - `0` (default): disabled / legacy immediate `Take(Accessory)` on host-side away switches
///   (while Mazda OEM Return icon taps stay hot via `cprxd`'s `CPRX_OEM_RETURN_TAKE_SCREEN=0`).
/// - `1..=3600`: defer `Take(Accessory)` until continuous away idle `>= N s` and gate return on a
///   fresh post-IDR frame.
///
/// Emits a fail-loud warning and falls back safely to `0` on invalid or out-of-range values.
pub fn lazy_take_screen_config_from_env() -> LazyTakeScreenConfig {
    let raw = std::env::var(LAZY_TAKE_SCREEN_ENV_VAR).ok();
    match parse_lazy_take_screen_secs(raw.as_deref()) {
        Ok(0) => LazyTakeScreenConfig::disabled(),
        Ok(secs) => {
            let cfg = LazyTakeScreenConfig::with_idle_secs(secs);
            gl_log!(
                "CARPLAY_LAZY_TAKE_SCREEN_CONFIG: enabled=true threshold_secs={} post_idr_timeout_ms={}",
                cfg.idle_timeout_secs,
                cfg.post_idr_reveal_timeout_ms
            );
            cfg
        }
        Err(err) => {
            gl_warn!(
                "CARPLAY_LAZY_TAKE_SCREEN_CONFIG_ERR: {LAZY_TAKE_SCREEN_ENV_VAR}={} invalid ({err}) — falling back to 0 (lazy Take Screen disabled)",
                raw.as_deref().unwrap_or("")
            );
            LazyTakeScreenConfig::disabled()
        }
    }
}

pub const CANONICAL_OEM_ICON_DIR: &str = "/usr/share/mzd/guest/greenlight/assets/carplay-oem";
pub const LEGACY_OEM_ICON_DIR: &str = "/usr/share/greenlight/assets";
const EMBEDDED_OEM_ICONS: [(&str, &[u8]); 3] = [
    (
        "carplay-mazda-oem-120.png",
        include_bytes!("../../../../assets/carplay-oem/carplay-mazda-oem-120.png"),
    ),
    (
        "carplay-mazda-oem-180.png",
        include_bytes!("../../../../assets/carplay-oem/carplay-mazda-oem-180.png"),
    ),
    (
        "carplay-mazda-oem-256.png",
        include_bytes!("../../../../assets/carplay-oem/carplay-mazda-oem-256.png"),
    ),
];

fn ensure_dir_0755_no_symlink(dir: &Path) -> Result<(), String> {
    match fs::symlink_metadata(dir) {
        Ok(meta) => {
            if meta.file_type().is_symlink() {
                return Err(format!("refusing symlink oem icon dir: {}", dir.display()));
            }
            if !meta.is_dir() {
                return Err(format!("oem icon path is not a dir: {}", dir.display()));
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            fs::create_dir_all(dir)
                .map_err(|err| format!("create_dir_all({}): {err}", dir.display()))?;
        }
        Err(e) => {
            return Err(format!("symlink_metadata({}): {e}", dir.display()));
        }
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(dir, fs::Permissions::from_mode(0o755))
            .map_err(|e| format!("chmod 0755 {}: {e}", dir.display()))?;
    }
    Ok(())
}

fn write_file_atomic_0644_nofollow(dir: &Path, fname: &str, bytes: &[u8]) -> Result<(), String> {
    let dest = dir.join(fname);
    if let Ok(meta) = fs::symlink_metadata(&dest)
        && meta.file_type().is_symlink()
    {
        return Err(format!(
            "refusing to overwrite symlink oem icon: {}",
            dest.display()
        ));
    }
    let tmp = dir.join(format!(".{fname}.tmp.{}", std::process::id()));
    let _ = fs::remove_file(&tmp);

    let mut opts = OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o644).custom_flags(libc::O_NOFOLLOW);
    }
    let mut file = opts
        .open(&tmp)
        .map_err(|e| format!("open tmp {}: {e}", tmp.display()))?;
    if let Err(e) = file.write_all(bytes) {
        drop(file);
        let _ = fs::remove_file(&tmp);
        return Err(format!("write tmp {}: {e}", tmp.display()));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        if let Err(e) = file.set_permissions(fs::Permissions::from_mode(0o644)) {
            drop(file);
            let _ = fs::remove_file(&tmp);
            return Err(format!("chmod 0644 {}: {e}", tmp.display()));
        }
    }
    drop(file);

    if let Ok(meta) = fs::symlink_metadata(&dest)
        && meta.file_type().is_symlink()
    {
        let _ = fs::remove_file(&tmp);
        return Err(format!(
            "refusing to rename over symlink oem icon: {}",
            dest.display()
        ));
    }
    fs::rename(&tmp, &dest).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("rename {} -> {}: {e}", tmp.display(), dest.display())
    })
}

pub fn materialize_embedded_oem_icons(dir: &Path) -> Result<OemIconSet, String> {
    ensure_dir_0755_no_symlink(dir)?;
    for (fname, bytes) in EMBEDDED_OEM_ICONS {
        write_file_atomic_0644_nofollow(dir, fname, bytes)?;
    }
    OemIconSet::load_from_dir(dir)
        .map_err(|e| format!("validate embedded oem icons in {}: {e}", dir.display()))
}

pub fn load_oem_icons_with_search(
    env_dir: Option<&Path>,
    disk_dirs: &[&Path],
    fallback_dir: &Path,
) -> Result<(OemIconSet, PathBuf, &'static str), String> {
    if let Some(dir) = env_dir {
        match OemIconSet::load_from_dir(dir) {
            Ok(set) => return Ok((set, dir.to_path_buf(), "env")),
            Err(e) => {
                gl_warn!(
                    "CARPLAY_OEM_ICONS_ERR: explicit GL_OEM_ICON_DIR={} failed: {e}",
                    dir.display()
                );
            }
        }
    }
    for dir in disk_dirs {
        if let Ok(set) = OemIconSet::load_from_dir(dir) {
            return Ok((set, (*dir).to_path_buf(), "disk"));
        }
    }
    match materialize_embedded_oem_icons(fallback_dir) {
        Ok(set) => Ok((set, fallback_dir.to_path_buf(), "embedded")),
        Err(e) => Err(format!(
            "all disk dirs ({}) absent/invalid and embedded fallback {} failed: {e}",
            disk_dirs
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(", "),
            fallback_dir.display()
        )),
    }
}

pub fn try_load_oem_icons_in(run_dir: &Path) -> Option<OemIconSet> {
    let env_dir = std::env::var_os("GL_OEM_ICON_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    let fallback_dir = run_dir.join("greenlight-oem-icons");
    let disk_dirs = [
        Path::new(CANONICAL_OEM_ICON_DIR),
        Path::new(LEGACY_OEM_ICON_DIR),
    ];
    match load_oem_icons_with_search(env_dir.as_deref(), &disk_dirs, &fallback_dir) {
        Ok((set, dir, source)) => {
            gl_log!(
                "CARPLAY_OEM_ICONS_READY: source={source} dir={} sizes=120,180,256",
                dir.display()
            );
            Some(set)
        }
        Err(e) => {
            gl_warn!("CARPLAY_OEM_ICONS_ERR: {e}");
            None
        }
    }
}

#[allow(dead_code)]
pub fn try_load_oem_icons() -> Option<OemIconSet> {
    let run_dir = std::env::var_os("MZD_RUN_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/run/mzd"));
    try_load_oem_icons_in(&run_dir)
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DaemonDirective {
    CarPlayHidHome { pressed: bool },
    CarPlayHidBack { pressed: bool },
    StopNativeUsbAudio,
    PauseNativeUsbAudio,
    ResumeNativeUsbAudio,
    ForwardToKodo(HardKey),
    ForwardKeyReleaseToKodo(HardKey),
}

/// Authoritative Layer-2 CarPlay screen-focus state machine (`#33 #2`, `greenlight#73`).
///
/// Replaces overlapping focus booleans so mutually exclusive states (e.g. simultaneously
/// foreground + backgrounded + borrowed) are impossible to represent at compile time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarPlayFocus {
    /// No active CarPlay session.
    Disconnected {
        /// True when the user explicitly backed out (or disconnected/forgot) so a same-phone
        /// reconnect stays quietly in the background without stealing focus.
        user_backgrounded: bool,
        /// True after an explicit user connect/pair action so the next arriving session enters
        /// foreground CarPlay immediately.
        explicit_connect: bool,
        /// True only when an active foreground CarPlay session dropped involuntarily so reconnect
        /// can resume CarPlay if the driver is still idle on Home Stop 0.
        resume_on_reconnect: bool,
    },
    /// Active CarPlay session owns the screen in foreground.
    Foreground {
        /// Monotonic grace deadline (`ms`) after sending `Take(Controller)` so stale in-flight
        /// `ModesChanged(Accessory)` snapshots cannot bounce a freshly focused CarPlay session
        /// back to Greenlight Home. Cleared immediately (`0`) once `ModesChanged` confirms
        /// permanent `Entity::Controller` ownership.
        entering_until_ms: u64,
    },
    /// Active CarPlay session is intentionally backgrounded on a native Greenlight screen.
    Backgrounded {
        /// True if a backgrounded session reconnected (or asserted permanent `Controller`
        /// ownership) while hardware Reverse was active; flushes `Take(Accessory)` on Reverse exit.
        pending_accessory_sync: bool,
        /// Monotonic throttle deadline (`ms`) preventing duplicate `Take(Accessory)` bursts.
        reassert_until_ms: u64,
        /// True when the user explicitly requested connecting/switching to a phone while another
        /// session was backgrounded so the incoming session foregrounds cleanly after disconnect.
        explicit_connect: bool,
    },
    /// Active CarPlay session transiently borrowed the screen (e.g. fresh Siri / incoming Phone
    /// Call) while the user was on a native screen; Unborrow restores `prev_screen` cleanly.
    BorrowedByController {
        prev_screen: Screen,
        was_backgrounded: bool,
    },
}

impl Default for CarPlayFocus {
    fn default() -> Self {
        Self::Disconnected {
            user_backgrounded: false,
            explicit_connect: false,
            resume_on_reconnect: false,
        }
    }
}

impl CarPlayFocus {
    pub const fn is_backgrounded(self) -> bool {
        matches!(
            self,
            Self::Disconnected {
                user_backgrounded: true,
                ..
            } | Self::Backgrounded { .. }
                | Self::BorrowedByController {
                    was_backgrounded: true,
                    ..
                }
        )
    }

    pub const fn is_borrowed_by_controller(self) -> bool {
        matches!(self, Self::BorrowedByController { .. })
    }

    pub const fn in_focus_grace(self, now_ms: u64) -> bool {
        matches!(self, Self::Foreground { entering_until_ms } if now_ms < entering_until_ms)
    }
}

/// Bounded post-bond Bluetooth -> Wi-Fi CarPlay handoff shield (`Wave 10` multi-phone fix).
///
/// Immediately after bare BlueZ `Bonded=true`, iOS + BlueZ still need WL1285Q BT airtime
/// (`bt_coex_state = 1`) for post-SSP SDP (`search_cb`) and iAP2 RFCOMM ch 19 before Wi-Fi
/// credentials are sent. Holding off premature `SetRadioCoex { wifi_priority: true }` prevents
/// `ETIMEDOUT 110` on the newly paired phone even if another already-paired phone advertises mDNS.
#[derive(Debug, Clone, PartialEq, Eq)]
struct PairingHandoffState {
    target_bt_mac: Option<String>,
    started_at_ms: u64,
    bt_coex_guard_until_ms: u64,
    expires_at_ms: u64,
    deferred_wifi_priority: bool,
    target_bt_seen_connected: bool,
}

/// Target binding for an explicit user connect (`ConnectPairedDevice` or newly bonded phone) so
/// a previously disconnected / other phone reconnecting over mDNS cannot hijack foreground focus.
#[derive(Debug, Clone, PartialEq, Eq)]
struct ExplicitConnectTarget {
    bt_mac: Option<String>,
    device_name_norm: Option<String>,
    excluded_device_name_norm: Option<String>,
    expires_at_ms: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TargetMatch {
    NoTarget,
    MatchedTarget,
    AllowedUnverified,
    WrongPhone,
}

/// Pure Layer-2 CarPlay & Button Coordinator emitting `mzd_protocol::HalCommand`s.
pub struct GuestSubsystems {
    pub modes: ModeArbitrator,
    pub buttons: ButtonRouter,
    pub night_sync: NightModeSync,
    pub call_timer: CallTimerTracker,
    pub oem_icons: Option<OemIconSet>,
    oem_icons_loaded: bool,

    continuity_session_active: bool,
    continuity_hid_peer: bool,
    /// `true` once `on_continuity_connected()` has synced initial state (`SetNightMode`,
    /// `SetNavGain`, `SetNavSplit`, `SetOemIcons`) on the active `/run/cprxd/control.sock`
    /// connection so the follow-up `ContinuityEvent::Hello` 1 ms later does not duplicate them.
    continuity_boot_synced: bool,
    bt_pairing_active: bool,
    /// True when `cprxd` emitted `RadioPriority { wifi_priority: true }` while `bt_pairing_active`
    /// was latched. Kept suppressed during pairing (`PAIR_COEX_1`) and flushed to `mzdd` when an
    /// explicit cancel / timeout exits pairing mode without a new bond.
    deferred_wifi_priority_during_pairing: bool,
    /// Post-bond BT SDP / iAP2 handoff shield armed by `on_new_phone_paired()`.
    pairing_handoff: Option<PairingHandoffState>,
    /// Targeted explicit connect binding armed by `on_new_phone_paired()` / `on_connect_carplay_session()`.
    explicit_connect_target: Option<ExplicitConnectTarget>,
    /// Single-source-of-truth CarPlay screen focus state (`#33 #2`).
    carplay_focus: CarPlayFocus,
    // A media request is distinct from a temporary screen borrow or opening Maps.
    carplay_media_requested: bool,
    // Ignore our own `request_main_audio(Controller)` reply so a delayed `ModesChanged`
    // echo cannot cancel a subsequent FM selection.
    pending_controller_main_audio_until_ms: Option<u64>,
    /// Monotonic timestamp (`ms`) when `SessionState(true)` armed foreground CarPlay while waiting
    /// for the first real H.264 IDR frame (`!carplay_video_ready`) so the native screen stays crisp
    /// at `1.0` alpha until one unbroken `320 ms` sweep into live video.
    pending_carplay_foreground_since_ms: Option<u64>,
    /// Last non-empty device name reported by `ContinuityEvent::SessionState { connected: true }`,
    /// used to distinguish same-phone reconnects from a newly connected distinct device.
    last_carplay_device: Option<String>,
    /// True when the user explicitly backed out while an existing Controller phone call or Siri
    /// session was already active, suppressing re-steals until that call/speech ends and a fresh
    /// one begins.
    suppress_call_borrow: bool,
    suppress_speech_borrow: bool,
    /// Tracks whether the previous `ModesChanged` snapshot reported a Controller screen borrow
    /// so generic `TransientUi` borrows trigger only on a fresh borrow edge.
    last_remote_screen_borrowed: bool,
    /// Last remote `screen_owner` reported by `cprxd` (`ContinuityEvent::ModesChanged`) for the
    /// active CarPlay session, used on Door-Open Stealth Pre-Wake ACC ON so we only emit
    /// `ChangeModes(Take(Controller))` when iOS did not already own the screen.
    last_remote_screen_owner: Option<Entity>,
    /// True iff `on_reverse_changed(true)` sent a CarPlay `Borrow(Accessory)` so `Unborrow`
    /// is always paired 1-to-1 and never emitted to a backgrounded CarPlay session.
    reverse_sent_carplay_borrow: bool,
    suppress_stale_video_until_session: bool,
    prev_video_live: bool,
    video_drop_since_ms: Option<u64>,
    ac_home_release_at_ms: Option<u64>,
    last_button_press: Option<(CarKey, u64)>,
    call_active: bool,
    speech_active: bool,
    alt_audio_active: bool,
    reverse_borrowed: bool,
    /// True on Bose-amplified Mazdas where the hardware Bose amp already owns `nav_vol`
    /// (so `cprxd` software Nav gain MUST remain at unity `0.0 dB` to prevent clipping).
    bose_amp_present: bool,
    /// Latest `(level, max_level)` reported for `MzdAudioStream::Nav` (`HalEvent::VolumeUi`).
    last_nav_vol_step: Option<(u8, u8)>,
    /// Last software Nav gain (`dB`) pushed via `ContinuityCommand::SetNavGain` on the active
    /// `/run/cprxd/control.sock` connection (`None` until synced on this connection).
    last_sent_nav_gain_db: Option<f32>,
    /// True while Kodo's Volume HUD is open and latched on `Nav` (drives Bose `SetNavSplit.hold`).
    nav_hud_hold_active: bool,
    /// 80 ms post-HUD release tail deadline (`ms`) so Bose drops `0x0187` BEFORE `cprxd`
    /// crossfades Music back onto Ch 0 LEFT.
    nav_split_hold_release_at_ms: Option<u64>,
    /// Last `(enabled, hold)` pair pushed via `ContinuityCommand::SetNavSplit` on the active
    /// `/run/cprxd/control.sock` connection (`None` until synced on this connection).
    last_sent_nav_split: Option<(bool, bool)>,
    /// Current ACC / speaker audio-output readiness synced to `cprxd` (`SetAudioOutputReady`),
    /// `false` during Door-Open Stealth Pre-Wake / ACC-OFF and `true` once ACC/speakers wake.
    audio_output_ready: bool,
    /// Last `ready` value sent via `ContinuityCommand::SetAudioOutputReady` on the active
    /// `/run/cprxd/control.sock` connection (`None` until synced on this connection).
    last_sent_audio_output_ready: Option<bool>,
    /// Configurable lazy `Take Screen` idle timeout & post-IDR reveal state machine (`#61`).
    lazy_take: LazyTakeScreenMachine,
    /// Monotonic counter of decoded CarPlay video frames observed by the compositor, used to
    /// guarantee post-IDR reveal gating releases strictly on a fresh post-reclaim frame.
    latest_video_frame_gen: u64,
    /// Last `(maneuver, distance_m, road, speed_limit_kph)` pushed via `HalCommand::SetHudNav`
    /// for CarPlay, used to deduplicate identical updates and suppress redundant `ClearHud`.
    last_hud_nav_sent: Option<(String, u32, Option<String>, Option<u16>)>,
    /// Last `(route_state, maneuver, road)` logged via `HUD_NAV_FWD` so distance ticks never spam.
    last_hud_nav_log_key: Option<(CarPlayRouteState, String, Option<String>)>,
    bench_loc_feed: Option<BenchLocationFeed>,
    location_streaming: bool,
    location_mask: NmeaSentenceMask,
    gnss_fix_valid: bool,
    last_real_gnss_ms: Option<u64>,
    last_gnss_heading_deg: f32,

    pub outbox_continuity: VecDeque<ContinuityCommand>,
    pub outbox_hal: VecDeque<HalCommand>,
    pub outbox_directives: VecDeque<DaemonDirective>,
    pub outbox_phone_time: VecDeque<PhoneTimeUpdate>,
}

impl GuestSubsystems {
    pub fn new(button_cfg: ButtonRouterConfig, oem_icons: Option<OemIconSet>) -> Self {
        Self::new_with_lazy_take(button_cfg, oem_icons, LazyTakeScreenConfig::disabled())
    }

    pub fn new_with_lazy_take(
        button_cfg: ButtonRouterConfig,
        oem_icons: Option<OemIconSet>,
        lazy_take_cfg: LazyTakeScreenConfig,
    ) -> Self {
        let start_utc_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(1_764_966_000_000);
        let bench_loc_feed = BenchLocationFeed::madison_bench_if_enabled(start_utc_ms);
        Self {
            modes: ModeArbitrator::new(),
            buttons: ButtonRouter::new(button_cfg),
            night_sync: NightModeSync::new(false),
            call_timer: CallTimerTracker::new(),
            oem_icons_loaded: oem_icons.is_some(),
            oem_icons,
            continuity_session_active: false,
            continuity_hid_peer: false,
            continuity_boot_synced: false,
            bt_pairing_active: false,
            deferred_wifi_priority_during_pairing: false,
            pairing_handoff: None,
            explicit_connect_target: None,
            carplay_focus: CarPlayFocus::default(),
            carplay_media_requested: false,
            pending_controller_main_audio_until_ms: None,
            pending_carplay_foreground_since_ms: None,
            last_carplay_device: None,
            suppress_call_borrow: false,
            suppress_speech_borrow: false,
            last_remote_screen_borrowed: false,
            last_remote_screen_owner: None,
            reverse_sent_carplay_borrow: false,
            suppress_stale_video_until_session: false,
            prev_video_live: false,
            video_drop_since_ms: None,
            ac_home_release_at_ms: None,
            last_button_press: None,
            call_active: false,
            speech_active: false,
            alt_audio_active: false,
            reverse_borrowed: false,
            bose_amp_present: false,
            last_nav_vol_step: None,
            last_sent_nav_gain_db: None,
            nav_hud_hold_active: false,
            nav_split_hold_release_at_ms: None,
            last_sent_nav_split: None,
            audio_output_ready: true,
            last_sent_audio_output_ready: None,
            lazy_take: LazyTakeScreenMachine::new(lazy_take_cfg),
            latest_video_frame_gen: 0,
            last_hud_nav_sent: None,
            last_hud_nav_log_key: None,
            bench_loc_feed,
            location_streaming: false,
            location_mask: NmeaSentenceMask::empty(),
            gnss_fix_valid: false,
            last_real_gnss_ms: None,
            last_gnss_heading_deg: 0.0,
            outbox_continuity: VecDeque::new(),
            outbox_hal: VecDeque::new(),
            outbox_directives: VecDeque::new(),
            outbox_phone_time: VecDeque::new(),
        }
    }

    pub fn push_continuity(&mut self, cmd: ContinuityCommand) {
        push_bounded(&mut self.outbox_continuity, cmd, "continuity");
    }

    pub fn push_hal(&mut self, cmd: HalCommand) {
        push_bounded(&mut self.outbox_hal, cmd, "hal");
    }

    pub fn push_directive(&mut self, dir: DaemonDirective) {
        push_bounded(&mut self.outbox_directives, dir, "directives");
    }

    pub fn push_phone_time(&mut self, update: PhoneTimeUpdate) {
        push_bounded(&mut self.outbox_phone_time, update, "phone_time");
    }

    pub fn drain_phone_time_updates(&mut self) -> impl Iterator<Item = PhoneTimeUpdate> + '_ {
        self.outbox_phone_time.drain(..)
    }

    pub const fn is_audio_output_ready(&self) -> bool {
        self.audio_output_ready
    }

    pub const fn is_screen_taken_by_accessory(&self) -> bool {
        self.lazy_take.is_screen_taken_by_accessory()
    }

    pub const fn is_awaiting_post_idr_reveal(&self) -> bool {
        self.lazy_take.is_awaiting_post_idr_reveal()
    }

    pub const fn lazy_take_config(&self) -> LazyTakeScreenConfig {
        self.lazy_take.config()
    }

    /// Synchronize the lazy `Take Screen` post-IDR reveal gate into `KodoEngine` so ALL native
    /// touch/Commander/`Back`/`Home`/`Nav` CarPlay re-entries hold the outgoing native screen
    /// crisp and route through `focus_carplay()` instead of flashing a stale pre-take buffer.
    #[inline]
    pub fn sync_post_idr_gate_to_engine(&self, engine: &mut KodoEngine) {
        engine.set_carplay_post_idr_gate(
            self.lazy_take.is_screen_taken_by_accessory()
                || self.lazy_take.is_awaiting_post_idr_reveal(),
        );
    }

    const fn is_lazy_take_away_screen(screen: Screen) -> bool {
        matches!(
            screen,
            Screen::Home | Screen::Settings | Screen::Fm | Screen::Maps | Screen::Vehicle
        )
    }

    pub fn is_carplay_tbt_active(&self) -> bool {
        self.modes.turn_by_turn_owner() == Some(Entity::Controller)
    }

    pub const fn is_bt_pairing_active(&self) -> bool {
        self.bt_pairing_active
    }

    pub fn is_pairing_handoff_active(&self) -> bool {
        self.pairing_handoff.is_some()
    }

    pub const fn is_pending_carplay_foreground(&self) -> bool {
        self.pending_carplay_foreground_since_ms.is_some()
    }

    pub fn last_carplay_device(&self) -> Option<&str> {
        self.last_carplay_device.as_deref()
    }

    pub const fn carplay_focus(&self) -> CarPlayFocus {
        self.carplay_focus
    }

    pub fn take_carplay_media_request(&mut self) -> bool {
        std::mem::take(&mut self.carplay_media_requested)
    }

    pub fn can_switch_main_audio(&self) -> bool {
        self.audio_output_ready
            && !self.reverse_borrowed
            && !self.speech_active
            && !self.call_active
            && !self.alt_audio_active
            && !self.carplay_focus.is_borrowed_by_controller()
            && !self.modes.is_borrowed(ResourceKind::MainAudio)
    }

    /// Only transfer main audio. Keep video, calls and guidance in the same session.
    pub fn request_main_audio(&mut self, entity: Entity, now_ms: u64) {
        if self.modes.carplay_connected() {
            self.pending_controller_main_audio_until_ms = if entity == Entity::Controller
                && self.modes.main_audio_permanent_owner() != Entity::Controller
            {
                Some(now_ms.saturating_add(3_000))
            } else {
                None
            };
            self.push_continuity(ContinuityCommand::ChangeModes {
                request: ModeChangeRequest {
                    main_audio: Some(take_anytime(entity)),
                    ..Default::default()
                },
            });
        }
    }

    pub const fn is_carplay_backgrounded(&self) -> bool {
        self.carplay_focus.is_backgrounded()
    }

    /// Attach OEM return icons loaded asynchronously after Frame 1 swaps, immediately
    /// pushing `SetOemIcons` if `/run/cprxd/control.sock` is already connected (or logging
    /// loudly if loading failed).
    pub fn set_oem_icons(&mut self, oem_icons: Option<OemIconSet>) {
        self.oem_icons_loaded = true;
        self.oem_icons = oem_icons;
        if self.continuity_hid_peer {
            if let Some(ref icons) = self.oem_icons {
                self.push_continuity(icons.to_set_oem_icons_command());
            } else {
                gl_warn!(
                    "CARPLAY_OEM_ICONS_ERR: deferred OEM icon load completed with oem_icons=None"
                );
            }
        }
    }

    fn arm_explicit_connect_target(
        &mut self,
        bt_mac: Option<String>,
        device_name: Option<String>,
        previous_device_name: Option<String>,
        now_ms: u64,
    ) {
        let target_norm = device_name.as_deref().and_then(normalize_device_name);
        let excluded_norm = previous_device_name
            .as_deref()
            .and_then(normalize_device_name)
            .filter(|prev| target_norm.as_deref() != Some(prev.as_str()));
        self.explicit_connect_target = Some(ExplicitConnectTarget {
            bt_mac,
            device_name_norm: target_norm,
            excluded_device_name_norm: excluded_norm,
            expires_at_ms: now_ms.saturating_add(EXPLICIT_CONNECT_TARGET_TIMEOUT_MS),
        });
        self.arm_explicit_connect_focus();
    }

    fn arm_explicit_connect_focus(&mut self) {
        match &mut self.carplay_focus {
            CarPlayFocus::Disconnected {
                user_backgrounded,
                explicit_connect,
                ..
            } => {
                *user_backgrounded = false;
                *explicit_connect = true;
            }
            CarPlayFocus::Backgrounded {
                explicit_connect, ..
            } => {
                *explicit_connect = true;
            }
            CarPlayFocus::Foreground { .. } | CarPlayFocus::BorrowedByController { .. } => {}
        }
    }

    fn evaluate_explicit_target(
        &mut self,
        incoming_name: Option<&str>,
        now_ms: u64,
    ) -> TargetMatch {
        if let Some(ref t) = self.explicit_connect_target
            && now_ms >= t.expires_at_ms
        {
            self.explicit_connect_target = None;
        }
        let Some(ref target) = self.explicit_connect_target else {
            return TargetMatch::NoTarget;
        };
        let inc_norm = incoming_name.and_then(normalize_device_name);
        if let (Some(excl), Some(inc)) = (
            target.excluded_device_name_norm.as_deref(),
            inc_norm.as_deref(),
        ) && inc == excl
        {
            return TargetMatch::WrongPhone;
        }
        if let (Some(expected), Some(inc)) =
            (target.device_name_norm.as_deref(), inc_norm.as_deref())
        {
            if inc == expected {
                return TargetMatch::MatchedTarget;
            }
            return TargetMatch::WrongPhone;
        }
        TargetMatch::AllowedUnverified
    }

    /// Transition cleanly out of active Bluetooth discoverability after a newly bonded (or
    /// SSP re-paired) phone completes bare BlueZ `Bonded=true`.
    ///
    /// Critical WL1285Q / multi-phone invariants (`Wave 10`):
    /// - Does **NOT** emit `SetPairingMode { active: false }` or flush `SetRadioCoex { wifi_priority: true }`
    ///   immediately on bare `Bonded=true` — BlueZ still needs BT airtime (`bt_coex_state = 1`) for
    ///   post-SSP SDP (`search_cb`) and iAP2 RFCOMM ch 19 (`ETIMEDOUT 110` if Wi-Fi steals the radio!).
    /// - Emits `ContinuityCommand::ConnectSession { bt_mac }` targeted at the newly bonded phone and
    ///   binds `explicit_connect_target` to it so a previously disconnected phone cannot hijack focus.
    pub fn on_new_phone_paired(
        &mut self,
        bt_mac: Option<String>,
        device_name: Option<String>,
        target_bt_connected: bool,
        now_ms: u64,
    ) {
        self.bt_pairing_active = false;
        self.deferred_wifi_priority_during_pairing = false;
        if !self.continuity_hid_peer {
            self.suppress_stale_video_until_session = false;
        }
        // Keep WL1285Q BT airtime protected (`bt_coex_state = 1`) through post-SSP SDP + iAP2.
        self.push_hal(HalCommand::SetRadioCoex {
            wifi_priority: false,
        });
        let prev_device = self.last_carplay_device.clone();
        self.pairing_handoff = Some(PairingHandoffState {
            target_bt_mac: bt_mac.clone(),
            started_at_ms: now_ms,
            bt_coex_guard_until_ms: now_ms.saturating_add(PAIRING_HANDOFF_COEX_GUARD_MS),
            expires_at_ms: now_ms.saturating_add(PAIRING_HANDOFF_TIMEOUT_MS),
            deferred_wifi_priority: false,
            target_bt_seen_connected: target_bt_connected,
        });
        self.arm_explicit_connect_target(bt_mac.clone(), device_name, prev_device, now_ms);
        self.push_continuity(ContinuityCommand::ConnectSession { bt_mac });
    }

    /// Observe live `HalEvent::Bluetooth` snapshots during post-bond handoff so a clean target BT
    /// ACL detach after iAP2 `WifiCredentialsSent` + `LMP_DETACH` (`>= 500 ms` post-bond) releases
    /// the BT coex guard early and flushes any deferred `SetRadioCoex { wifi_priority: true }`.
    pub fn on_bt_devices_observed(&mut self, devices: &[BluetoothDevice], now_ms: u64) {
        let mut flush_coex = false;
        if let Some(ref mut handoff) = self.pairing_handoff
            && let Some(ref target_mac) = handoff.target_bt_mac
        {
            let target_connected = devices
                .iter()
                .any(|d| d.address.eq_ignore_ascii_case(target_mac) && d.connected);
            if target_connected {
                handoff.target_bt_seen_connected = true;
            } else if handoff.target_bt_seen_connected
                && now_ms.saturating_sub(handoff.started_at_ms) >= PAIRING_HANDOFF_EARLY_DROP_MIN_MS
            {
                handoff.bt_coex_guard_until_ms = now_ms;
                flush_coex = std::mem::take(&mut handoff.deferred_wifi_priority);
            }
        }
        if flush_coex {
            self.push_hal(HalCommand::SetRadioCoex {
                wifi_priority: true,
            });
        }
    }

    /// Explicitly request `cprxd` to connect/resume a CarPlay session for `target_bt_mac`
    /// (`IPC_V1.md` §3.3 #14), clearing any standalone user-disconnect suppression without racing
    /// `mzdd` with raw `HalCommand::BtConnect`.
    ///
    /// During a 2-phone hot-swap (`force_local_teardown || carplay_connected`), strictly enqueues
    /// `DisconnectSession` for the active phone BEFORE `ConnectSession { bt_mac: target_bt_mac }`
    /// so `cprxd` tears down the active session first (releasing `wifi_carplay_active`) and then
    /// clears `user_disconnected` and dials `target_bt_mac` cleanly in FIFO order.
    #[allow(clippy::too_many_arguments)]
    pub fn on_connect_carplay_session(
        &mut self,
        target_bt_mac: Option<String>,
        target_device_name: Option<String>,
        active_bt_mac_to_preempt: Option<String>,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pairing_handoff = None;
        let prev_device = self.last_carplay_device.clone();
        if force_local_teardown || self.modes.carplay_connected() {
            self.push_continuity(ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: active_bt_mac_to_preempt,
            });
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
        self.arm_explicit_connect_target(
            target_bt_mac.clone(),
            target_device_name,
            prev_device,
            now_ms,
        );
        self.push_continuity(ContinuityCommand::ConnectSession {
            bt_mac: target_bt_mac,
        });
    }

    /// Cancel an in-flight CarPlay connect/paging attempt cleanly without sending `BtCancelPairing`
    /// or clearing saved pairings.
    ///
    /// When another CarPlay session is currently live (`carplay_live`), disarms only pending
    /// `explicit_connect` and NEVER emits `DisconnectSession` (preserving the live session!).
    /// When disconnected, emits `DisconnectSession { clear_bt_last: false, bt_mac }` to halt paging.
    pub fn on_cancel_carplay_connect_session(
        &mut self,
        bt_mac: Option<String>,
        carplay_live: bool,
    ) {
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        if carplay_live || self.modes.carplay_connected() {
            if let CarPlayFocus::Backgrounded {
                explicit_connect, ..
            } = &mut self.carplay_focus
            {
                *explicit_connect = false;
            }
            return;
        }
        self.on_cancel_carplay_connect();
        self.push_continuity(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac,
        });
    }

    /// Re-arm foreground CarPlay focus after an unbound explicit user connect request.
    pub fn on_explicit_carplay_connect_requested(&mut self) {
        self.explicit_connect_target = None;
        self.arm_explicit_connect_focus();
    }

    /// Disarm pending explicit connect launch if the user cancels connecting.
    pub fn on_cancel_carplay_connect(&mut self) {
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        match &mut self.carplay_focus {
            CarPlayFocus::Disconnected {
                user_backgrounded,
                explicit_connect,
                resume_on_reconnect,
            } => {
                *user_backgrounded = true;
                *explicit_connect = false;
                *resume_on_reconnect = false;
            }
            CarPlayFocus::Backgrounded {
                explicit_connect, ..
            } => {
                *explicit_connect = false;
            }
            CarPlayFocus::Foreground { .. } | CarPlayFocus::BorrowedByController { .. } => {
                self.carplay_focus = CarPlayFocus::Backgrounded {
                    pending_accessory_sync: false,
                    reassert_until_ms: 0,
                    explicit_connect: false,
                };
            }
        }
    }

    fn set_local_mode_screen_owner(&mut self, entity: Entity) {
        let req = ModeChangeRequest {
            screen: Some(take_anytime(entity)),
            ..Default::default()
        };
        let _ = self.modes.apply_remote_mode_change(&req);
    }

    fn clear_local_controller_screen_borrow(&mut self) {
        for reason in [
            BorrowReason::TransientUi,
            BorrowReason::PhoneCall,
            BorrowReason::Speech,
        ] {
            let req = ModeChangeRequest {
                screen: Some(ResourceTransfer {
                    transfer: ModeTransferType::Unborrow,
                    entity: Entity::Controller,
                    reason: Some(reason),
                    take_constraint: None,
                    borrow_constraint: None,
                }),
                ..Default::default()
            };
            let _ = self.modes.apply_remote_mode_change(&req);
        }
    }

    fn reassert_accessory_screen_if_due(&mut self, now_ms: u64) {
        if self.lazy_take.is_enabled() && !self.lazy_take.is_screen_taken_by_accessory() {
            // Lazy Take Screen mode keeps Screen TCP hot while away until the idle threshold
            // expires; do not prematurely force Take(Accessory) on handshake replays.
            return;
        }
        let CarPlayFocus::Backgrounded {
            reassert_until_ms, ..
        } = &mut self.carplay_focus
        else {
            return;
        };
        if now_ms < *reassert_until_ms {
            return;
        }
        *reassert_until_ms = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
        let req = ModeChangeRequest {
            screen: Some(take_anytime(Entity::Accessory)),
            ..Default::default()
        };
        self.push_continuity(ContinuityCommand::ChangeModes { request: req });
    }

    fn mark_backgrounded_after_disconnect_intent(&mut self, keep_boot_armed_if_disconnected: bool) {
        if self.modes.carplay_connected() {
            self.carplay_focus = CarPlayFocus::Backgrounded {
                pending_accessory_sync: false,
                reassert_until_ms: 0,
                explicit_connect: false,
            };
        } else {
            let prev_bg = self.carplay_focus.is_backgrounded();
            self.carplay_focus = CarPlayFocus::Disconnected {
                user_backgrounded: if keep_boot_armed_if_disconnected {
                    prev_bg
                } else {
                    true
                },
                explicit_connect: false,
                resume_on_reconnect: false,
            };
        }
    }

    fn emit_audio_output_ready_if_changed(&mut self, ready: bool) {
        if !self.continuity_hid_peer {
            return;
        }
        if self.last_sent_audio_output_ready != Some(ready) {
            self.last_sent_audio_output_ready = Some(ready);
            gl_log!("CARPLAY_AUDIO_OUTPUT_READY_TX: ready={ready}");
            self.push_continuity(ContinuityCommand::SetAudioOutputReady { ready });
        }
    }

    /// Synchronize vehicle speaker / ACC audio-output readiness with `cprxd`
    /// (`IPC_V1.md` §3.3 #16): `false` while in Door-Open Stealth Pre-Wake / ACC-OFF so incoming
    /// phone-call audio setup defers cleanly until speakers wake; `true` immediately on ACC-ON.
    /// Edge-deduplicated on the active connection and automatically re-synced on reconnect/`Hello`.
    pub fn set_audio_output_ready(&mut self, ready: bool) {
        self.audio_output_ready = ready;
        self.emit_audio_output_ready_if_changed(ready);
    }

    /// Notify lazy `Take Screen` / post-IDR reveal state that the display entered sleep or
    /// Door-Open Stealth Pre-Wake dark mode.
    pub fn on_sleep_or_dark(&mut self) {
        self.lazy_take.on_sleep_or_dark();
    }

    /// Observe arrival of a newly decoded CarPlay video frame (`frame_gen` strictly monotonic).
    /// Releases post-IDR reveal gating strictly on a fresh post-reclaim frame (`frame_gen >
    /// baseline_frame_gen`) and transitions smoothly into `Screen::CarPlay`.
    pub fn on_carplay_video_frame(
        &mut self,
        frame_gen: u64,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        self.latest_video_frame_gen = self.latest_video_frame_gen.max(frame_gen);
        match self
            .lazy_take
            .on_fresh_video_frame(self.latest_video_frame_gen, now_ms)
        {
            PostIdrFrameAction::None => false,
            PostIdrFrameAction::RevealFreshFrame {
                waited_ms,
                frame_gen,
            } => {
                gl_log!(
                    "CARPLAY_POST_IDR_REVEAL: status=fresh_frame waited_ms={waited_ms} frame_gen={frame_gen}"
                );
                self.sync_post_idr_gate_to_engine(engine);
                engine.clear_pending_carplay_foreground();
                if self.modes.carplay_connected()
                    && !self.reverse_borrowed
                    && engine.frame().awake
                    && matches!(self.carplay_focus, CarPlayFocus::Foreground { .. })
                    && engine.frame().screen != Screen::CarPlay
                {
                    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                    return engine.frame().screen == Screen::CarPlay;
                }
                false
            }
        }
    }

    pub fn on_night_mode_changed(&mut self, night_mode: bool) {
        if let Some(cmd) = self.night_sync.on_illumination_changed(night_mode) {
            self.push_continuity(cmd);
        }
    }

    pub fn set_night_override(&mut self, ov: NightModeOverride) {
        if let Some(cmd) = self.night_sync.set_override(ov) {
            self.push_continuity(cmd);
        }
    }

    fn emit_nav_gain_if_changed(&mut self, target_db: f32) {
        if !self.continuity_hid_peer {
            return;
        }
        let changed = self
            .last_sent_nav_gain_db
            .is_none_or(|prev| (prev - target_db).abs() > 0.01);
        if changed {
            self.last_sent_nav_gain_db = Some(target_db);
            self.push_continuity(ContinuityCommand::SetNavGain { gain_db: target_db });
        }
    }

    fn emit_nav_split_if_changed(&mut self, enabled: bool, hold: bool) {
        if !self.continuity_hid_peer {
            return;
        }
        let pair = (enabled, enabled && hold);
        if self.last_sent_nav_split != Some(pair) && (pair.0 || self.last_sent_nav_split.is_some())
        {
            self.last_sent_nav_split = Some(pair);
            self.push_continuity(ContinuityCommand::SetNavSplit {
                enabled: pair.0,
                hold: pair.1,
            });
        }
    }

    fn sync_nav_split(&mut self, now_ms: u64) {
        let enabled = self.bose_amp_present;
        if !enabled {
            self.nav_split_hold_release_at_ms = None;
            self.emit_nav_split_if_changed(false, false);
            return;
        }
        let tail_active = self
            .nav_split_hold_release_at_ms
            .is_some_and(|dl| now_ms < dl);
        if !tail_active {
            self.nav_split_hold_release_at_ms = None;
        }
        let hold = self.nav_hud_hold_active || tail_active;
        self.emit_nav_split_if_changed(true, hold);
    }

    /// Synchronize Bose amplifier presence (`HalHello` / `HalEvent::Audio`):
    /// - On Bose cars, Bose hardware owns `nav_vol`, so `cprxd` software Nav gain MUST stay at
    ///   unity (`0.0 dB`) — immediately cancelling any pre-discovery software boost (`+12 dB`) —
    ///   and Bose L/R `SetNavSplit { enabled: true, hold }` is activated.
    /// - On non-Bose cars, disable `SetNavSplit` and re-apply `mazda_nav_step_to_gain_db` if known.
    pub fn on_bose_amp_changed(&mut self, bose_amp: bool, now_ms: u64) {
        self.bose_amp_present = bose_amp;
        if bose_amp {
            if self
                .last_sent_nav_gain_db
                .is_some_and(|prev| prev.abs() > 0.01)
                || (self.continuity_hid_peer && self.last_sent_nav_gain_db.is_none())
            {
                self.emit_nav_gain_if_changed(0.0);
            }
        } else if let Some((level, max_level)) = self.last_nav_vol_step {
            let gain_db = mazda_nav_step_to_gain_db(level, max_level);
            self.emit_nav_gain_if_changed(gain_db);
        }
        self.sync_nav_split(now_ms);
    }

    /// Synchronize Bose Ch-0 LEFT hold while Kodo's Volume HUD is open and latched on `Nav`.
    /// When `nav_hud_hold_active` transitions `true -> false` on Bose, arms an 80 ms release tail
    /// so Bose finishes dropping `0x0187` BEFORE `cprxd` crossfades Music back onto Ch 0 LEFT.
    pub fn sync_nav_hud_hold(&mut self, nav_hud_hold_active: bool, now_ms: u64) {
        const BOSE_NAV_SPLIT_HOLD_TAIL_MS: u64 = 80;
        if nav_hud_hold_active {
            self.nav_hud_hold_active = true;
            self.nav_split_hold_release_at_ms = None;
        } else if self.nav_hud_hold_active {
            self.nav_hud_hold_active = false;
            if self.bose_amp_present {
                self.nav_split_hold_release_at_ms =
                    Some(now_ms.saturating_add(BOSE_NAV_SPLIT_HOLD_TAIL_MS));
            }
        }
        self.sync_nav_split(now_ms);
    }

    /// Synchronize `MzdAudioStream::Nav` volume updates from `mzdd` (`HalEvent::VolumeUi`):
    /// - Bose cars: strictly unity (`0.0 dB`, never boost/attenuate in `cprxd` software).
    /// - Non-Bose cars: apply Mazda Nav curve (`mazda_nav_step_to_gain_db`), deduplicated.
    pub fn on_nav_volume_ui(&mut self, level: u8, max_level: u8) {
        self.last_nav_vol_step = Some((level, max_level));
        let gain_db = if self.bose_amp_present {
            0.0
        } else {
            mazda_nav_step_to_gain_db(level, max_level)
        };
        self.emit_nav_gain_if_changed(gain_db);
    }

    /// True while Layer-1 hardware Reverse (`state.shm` `is_reverse()`) is synchronized as active
    /// inside `GuestSubsystems` and `ModeArbitrator`.
    #[inline]
    pub const fn is_reverse_active(&self) -> bool {
        self.reverse_borrowed
    }

    /// Idempotent, level-driven hardware Reverse synchronization (Wave 25 single source of truth).
    ///
    /// Reconciles `self.reverse_borrowed`, `self.modes`, CarPlay `Borrow`/`Unborrow`/`Take` focus,
    /// and `engine` (`hw_reverse_engaged` + `Screen::Reverse`) against the authoritative hardware
    /// level `hw_reverse`. Safe to call on cold-boot Reverse, DRM reclaim, edge transitions, AND
    /// per-tick desync recovery — NEVER drops an exit edge even if `engine` entered cold Reverse
    /// before `subsys` was synced!
    pub fn sync_reverse_state(
        &mut self,
        hw_reverse: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if hw_reverse {
            let was_active = self.reverse_borrowed;
            self.reverse_borrowed = true;
            self.pending_carplay_foreground_since_ms = None;
            let was_awaiting_post_idr = self.lazy_take.is_awaiting_post_idr_reveal();
            self.lazy_take.on_reverse_engaged();
            if was_awaiting_post_idr {
                gl_log!("CARPLAY_POST_IDR_REVEAL: status=preempted_by_reverse");
                engine.clear_pending_carplay_foreground();
            }
            let _ = self.modes.set_reverse_engaged(true);
            if !was_active {
                let carplay_owns_screen = self.modes.carplay_connected()
                    && !self.lazy_take.is_screen_taken_by_accessory()
                    && (self.modes.screen_permanent_owner() == Entity::Controller
                        || self.carplay_focus.is_borrowed_by_controller());
                if carplay_owns_screen {
                    self.reverse_sent_carplay_borrow = true;
                    let req = ModeChangeRequest {
                        screen: Some(transient_transfer(
                            ModeTransferType::Borrow,
                            Entity::Accessory,
                        )),
                        ..Default::default()
                    };
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                } else {
                    self.reverse_sent_carplay_borrow = false;
                }
            }
            if !engine.hw_reverse_engaged() || engine.frame().screen != Screen::Reverse {
                engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now_s);
            }
            self.sync_post_idr_gate_to_engine(engine);
        } else if self.reverse_borrowed || engine.hw_reverse_engaged() {
            self.reverse_borrowed = false;
            let _ = self.modes.set_reverse_engaged(false);
            let sent_borrow = std::mem::take(&mut self.reverse_sent_carplay_borrow);
            // Drive `engine` FIRST so CarPlay focus/modes reconcile against the exact post-Reverse
            // destination (`Screen::CarPlay` vs native `Home`/`Settings`/`FM`/`Maps`).
            engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now_s);
            let dest_screen = engine.frame().screen;

            if sent_borrow {
                if self.modes.carplay_connected() {
                    if dest_screen == Screen::CarPlay
                        && matches!(self.carplay_focus, CarPlayFocus::Foreground { .. })
                    {
                        // Arm post-Reverse focus grace so any delayed `Borrow(Accessory)`
                        // `ModesChanged` snapshot arriving during the `Unborrow` round-trip
                        // cannot falsely kick `CarPlay -> Home` mid-exit!
                        self.carplay_focus = CarPlayFocus::Foreground {
                            entering_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
                        };
                    }
                    let req = ModeChangeRequest {
                        screen: Some(transient_transfer(
                            ModeTransferType::Unborrow,
                            Entity::Accessory,
                        )),
                        ..Default::default()
                    };
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                    if dest_screen == Screen::CarPlay {
                        self.lazy_take.reset();
                        self.push_continuity(ContinuityCommand::RequestKeyframe);
                    } else if matches!(self.carplay_focus, CarPlayFocus::Foreground { .. }) {
                        let target_sync = if dest_screen == Screen::CarPlayStandby {
                            Screen::Home
                        } else {
                            dest_screen
                        };
                        self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
                    }
                }
            } else if dest_screen == Screen::CarPlay && self.modes.carplay_connected() {
                // CarPlay attached while hardware Reverse was active (cold-boot Reverse OR
                // Boot Veil Reverse): land straight in foreground CarPlay with focus grace,
                // sending `Take(Controller)` strictly if iOS did not already report Controller,
                // plus an IDR keyframe and `StopNativeUsbAudio`!
                self.suppress_call_borrow = false;
                self.suppress_speech_borrow = false;
                self.lazy_take.reset();
                let ios_already_controller =
                    self.last_remote_screen_owner == Some(Entity::Controller);
                self.carplay_focus = CarPlayFocus::Foreground {
                    entering_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
                };
                self.set_local_mode_screen_owner(Entity::Controller);
                if !ios_already_controller {
                    let req = ModeChangeRequest {
                        screen: Some(take_anytime(Entity::Controller)),
                        ..Default::default()
                    };
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                self.push_directive(DaemonDirective::StopNativeUsbAudio);
            } else if let CarPlayFocus::Backgrounded {
                pending_accessory_sync,
                ..
            } = &mut self.carplay_focus
                && *pending_accessory_sync
            {
                *pending_accessory_sync = false;
                if self.modes.carplay_connected() {
                    self.clear_local_controller_screen_borrow();
                    self.set_local_mode_screen_owner(Entity::Accessory);
                    self.reassert_accessory_screen_if_due(now_ms);
                }
            } else if self.modes.carplay_connected()
                && matches!(self.carplay_focus, CarPlayFocus::Foreground { .. })
            {
                // CarPlay attached during Reverse, but `engine` returned to a native screen
                // (e.g. user disarmed auto-launch or was on Settings/FM/Maps before Reverse):
                // reconcile `carplay_focus` & `cprxd` cleanly to `Entity::Accessory`.
                let target_sync = if dest_screen == Screen::CarPlayStandby {
                    Screen::Home
                } else {
                    dest_screen
                };
                self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
            } else if self.modes.carplay_connected()
                && Self::is_lazy_take_away_screen(dest_screen)
                && self.lazy_take.is_enabled()
                && !self.lazy_take.is_screen_taken_by_accessory()
            {
                // Start a fresh continuous away-idle timer after Reverse exits back onto a native
                // screen (Reverse duration itself never counts toward lazy Take Screen).
                self.lazy_take.note_away_from_carplay(now_ms);
            }
            self.sync_post_idr_gate_to_engine(engine);
        }
    }

    pub fn on_reverse_changed(
        &mut self,
        engaged: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.sync_reverse_state(engaged, now_ms, engine, now_s);
    }

    fn resolve_pending_carplay_foreground_on_video_live(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        self.pending_carplay_foreground_since_ms = None;
        if engine.frame().screen == Screen::CarPlay {
            return true;
        }
        if engine.is_pending_carplay_foreground() && !self.reverse_borrowed {
            engine.clear_pending_carplay_foreground();
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
            if engine.frame().screen == Screen::CarPlay {
                return true;
            }
        }
        // If `engine.pending_carplay_foreground` was disarmed (user rotated/touched off Stop 0
        // before `tick()`, OR a modal / `!awake` / lifecycle op blocked entering CarPlay on IDR),
        // yield `Entity::Accessory` immediately so `modes.screen_owner()` never strands on Controller!
        let cur_screen = engine.frame().screen;
        if self.modes.carplay_connected() && cur_screen != Screen::CarPlay && !self.reverse_borrowed
        {
            let target_sync = if cur_screen == Screen::CarPlayStandby {
                Screen::Home
            } else {
                cur_screen
            };
            self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
        }
        false
    }

    pub fn on_video_stream_live(
        &mut self,
        video_live: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        if self.bt_pairing_active && video_live {
            return false;
        }
        if self.suppress_stale_video_until_session {
            if video_live {
                return false;
            }
            self.prev_video_live = false;
            self.video_drop_since_ms = None;
            if !self.continuity_hid_peer {
                self.suppress_stale_video_until_session = false;
            }
            return false;
        }
        if video_live {
            self.video_drop_since_ms = None;
        }
        if video_live == self.prev_video_live {
            if video_live
                && self.pending_carplay_foreground_since_ms.is_some()
                && !self.lazy_take.is_awaiting_post_idr_reveal()
            {
                return self
                    .resolve_pending_carplay_foreground_on_video_live(now_ms, engine, now_s);
            }
            return false;
        }
        self.prev_video_live = video_live;
        let was_connected = self.modes.carplay_connected();
        let was_pending_fg = self.pending_carplay_foreground_since_ms.is_some();
        let promoted_pending =
            if video_live && was_pending_fg && !self.lazy_take.is_awaiting_post_idr_reveal() {
                self.resolve_pending_carplay_foreground_on_video_live(now_ms, engine, now_s)
            } else {
                false
            };
        if !self.continuity_session_active {
            if video_live {
                self.on_carplay_connected(true, now_ms, engine, now_s);
            } else if was_connected {
                self.video_drop_since_ms = Some(now_ms);
            }
        }
        video_live
            && ((!was_connected && engine.frame().screen == Screen::CarPlay) || promoted_pending)
    }

    pub fn on_disconnect_carplay_session(
        &mut self,
        bt_mac: Option<String>,
        clear_bt_last: bool,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        self.pending_carplay_foreground_since_ms = None;
        engine.clear_pending_carplay_foreground();
        // Mark backgrounded when explicitly disconnecting a live/prior session (or any direct
        // non-pairing disconnect), while leaving first-time pairing on a fresh boot armed.
        let mark_bg =
            force_local_teardown || self.modes.carplay_connected() || !self.bt_pairing_active;
        self.mark_backgrounded_after_disconnect_intent(!mark_bg);
        if mark_bg {
            engine.disarm_boot_auto_launch();
        }
        self.push_continuity(ContinuityCommand::DisconnectSession {
            clear_bt_last,
            bt_mac,
        });
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Notify `cprxd` when the Bluetooth pairing window opens or closes (`IPC_V1.md` §3.3).
    pub fn on_set_pairing_mode(&mut self, active: bool) {
        self.bt_pairing_active = active;
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        if active {
            self.pending_carplay_foreground_since_ms = None;
            self.deferred_wifi_priority_during_pairing = false;
            self.suppress_stale_video_until_session = true;
        } else {
            if !self.continuity_hid_peer {
                self.suppress_stale_video_until_session = false;
            }
            if std::mem::take(&mut self.deferred_wifi_priority_during_pairing) {
                self.push_hal(HalCommand::SetRadioCoex {
                    wifi_priority: true,
                });
            }
        }
        self.push_continuity(ContinuityCommand::SetPairingMode { active });
    }

    /// Forget a single paired CarPlay/Bluetooth device in `cprxd` (`IPC_V1.md` §3.3).
    pub fn on_forget_carplay_device(
        &mut self,
        bt_mac: Option<String>,
        controller_id: Option<String>,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        self.pending_carplay_foreground_since_ms = None;
        engine.clear_pending_carplay_foreground();
        self.mark_backgrounded_after_disconnect_intent(false);
        engine.disarm_boot_auto_launch();
        self.push_continuity(ContinuityCommand::ForgetDevice {
            bt_mac,
            controller_id,
        });
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Clear all paired CarPlay controllers from `cprxd`'s HAP `PairingStore` (`IPC_V1.md` §3.3).
    pub fn on_clear_carplay_pairings(
        &mut self,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        self.pending_carplay_foreground_since_ms = None;
        engine.clear_pending_carplay_foreground();
        self.mark_backgrounded_after_disconnect_intent(false);
        engine.disarm_boot_auto_launch();
        self.push_continuity(ContinuityCommand::ClearPairings);
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Synchronize initial Continuity commands immediately upon connecting (or reconnecting)
    /// to `/run/cprxd/control.sock` so `cprxd` receives Mazda OEM icons, night mode, and pairing
    /// state BEFORE the first CarPlay RTSP `/info` exchange.
    pub fn on_continuity_connected(&mut self) {
        self.continuity_hid_peer = true;
        self.continuity_boot_synced = true;
        self.last_sent_nav_gain_db = None;
        self.last_sent_nav_split = None;
        self.last_sent_audio_output_ready = None;
        self.emit_audio_output_ready_if_changed(self.audio_output_ready);
        self.push_continuity(ContinuityCommand::SetNightMode {
            enabled: self.night_sync.effective_night_mode(),
        });
        if self.bose_amp_present {
            self.emit_nav_gain_if_changed(0.0);
            let hold = self.nav_hud_hold_active || self.nav_split_hold_release_at_ms.is_some();
            self.emit_nav_split_if_changed(true, hold);
        } else if let Some((level, max_level)) = self.last_nav_vol_step {
            let gain_db = mazda_nav_step_to_gain_db(level, max_level);
            self.emit_nav_gain_if_changed(gain_db);
        }
        if self.bt_pairing_active {
            self.push_continuity(ContinuityCommand::SetPairingMode { active: true });
        }
        if let Some(ref icons) = self.oem_icons {
            self.push_continuity(icons.to_set_oem_icons_command());
        } else if self.oem_icons_loaded {
            gl_warn!("CARPLAY_OEM_ICONS_ERR: continuity connected with oem_icons=None");
        }
    }

    /// Handle EOF/drop on `/run/cprxd/control.sock` (e.g. `cprxd` restart): clear active
    /// CarPlay session state and immediately restore balanced Wi-Fi/BT radio coexistence in `mzdd`.
    pub fn on_continuity_disconnected(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        self.continuity_hid_peer = false;
        self.continuity_boot_synced = false;
        self.last_sent_nav_gain_db = None;
        self.last_sent_nav_split = None;
        self.last_sent_audio_output_ready = None;
        self.lazy_take.reset();
        self.continuity_session_active = false;
        self.deferred_wifi_priority_during_pairing = false;
        self.pairing_handoff = None;
        self.explicit_connect_target = None;
        self.pending_carplay_foreground_since_ms = None;
        self.last_remote_screen_owner = None;
        self.location_streaming = false;
        self.location_mask = NmeaSentenceMask::empty();
        engine.clear_pending_carplay_foreground();
        self.push_hal(HalCommand::SetRadioCoex {
            wifi_priority: false,
        });
        if self.modes.carplay_connected() {
            self.on_carplay_connected(false, now_ms, engine, now_s);
        }
        self.clear_carplay_hud_if_active("continuity_disconnect");
        self.push_phone_time(PhoneTimeUpdate::Disconnected);
        self.sync_post_idr_gate_to_engine(engine);
    }

    fn force_local_carplay_teardown(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        self.suppress_stale_video_until_session = true;
        self.continuity_session_active = false;
        self.prev_video_live = false;
        self.video_drop_since_ms = None;
        self.on_carplay_connected(false, now_ms, engine, now_s);
    }

    pub fn on_carplay_connected(
        &mut self,
        connected: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.on_carplay_connected_inner(connected, false, false, now_ms, engine, now_s);
    }

    fn on_carplay_connected_inner(
        &mut self,
        connected: bool,
        distinct_device: bool,
        target_mismatch: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if connected && self.bt_pairing_active {
            return;
        }
        let was = self.modes.carplay_connected();
        let prev_focus = self.carplay_focus;
        let was_backgrounded = prev_focus.is_backgrounded() && !distinct_device;
        let was_foreground_carplay = was
            && !prev_focus.is_backgrounded()
            && (matches!(prev_focus, CarPlayFocus::Foreground { .. })
                || engine.frame().screen == Screen::CarPlay
                || self.modes.screen_permanent_owner() == Entity::Controller);
        let (explicit_connect_requested, resume_on_reconnect) = match prev_focus {
            CarPlayFocus::Disconnected {
                explicit_connect,
                resume_on_reconnect,
                ..
            } => (explicit_connect, resume_on_reconnect),
            CarPlayFocus::Backgrounded {
                explicit_connect, ..
            } => (explicit_connect, false),
            CarPlayFocus::Foreground { .. } | CarPlayFocus::BorrowedByController { .. } => {
                (false, false)
            }
        };
        let restore_after_borrow = if !connected {
            match prev_focus {
                CarPlayFocus::BorrowedByController { prev_screen, .. } => Some(prev_screen),
                _ => None,
            }
        } else {
            None
        };

        let effects = if connected {
            self.modes.on_carplay_connected()
        } else {
            self.modes.on_carplay_disconnected()
        };
        if !connected {
            self.carplay_media_requested = false;
            self.pending_controller_main_audio_until_ms = None;
            self.pending_carplay_foreground_since_ms = None;
            self.lazy_take.reset();
            engine.clear_pending_carplay_foreground();
            self.carplay_focus = CarPlayFocus::Disconnected {
                user_backgrounded: prev_focus.is_backgrounded() && !explicit_connect_requested,
                explicit_connect: explicit_connect_requested,
                resume_on_reconnect: was_foreground_carplay && !explicit_connect_requested,
            };
        } else if !was || distinct_device {
            self.lazy_take.reset();
        }
        self.apply_mode_effects(&effects, now_ms, engine, now_s);
        if connected && (was_backgrounded || target_mismatch) {
            // Ensure Kodo updates the CarPlay tile/status silently without launching CarPlay.
            engine.disarm_boot_auto_launch();
            if target_mismatch {
                engine.disarm_explicit_launch();
            }
        }
        engine.handle_input(KodoInput::CarPlayConnected(connected), now_s);
        if let Some(restore) = restore_after_borrow
            && !self.reverse_borrowed
            && engine.frame().screen != restore
        {
            engine.handle_input(KodoInput::GoScreen(restore), now_s);
        }
        if connected && (!was || distinct_device) {
            let night_cmd = self.night_sync.on_carplay_connected();
            self.push_continuity(night_cmd);
            if let Some(ref icons) = self.oem_icons {
                self.push_continuity(icons.to_set_oem_icons_command());
            }
            let frame = engine.frame();
            let kodo_launched =
                frame.screen == Screen::CarPlay || engine.is_pending_carplay_foreground();
            let kodo_allows_foreground = frame.awake
                && !self.reverse_borrowed
                && !self.bt_pairing_active
                && !frame.pairing_active
                && frame.confirm_active.is_none()
                && matches!(frame.lifecycle_op_visible, LifecycleOpState::Idle);
            let can_resume_dropped_active = resume_on_reconnect
                && frame.screen == Screen::Home
                && frame.home_idx == HOME_STOP_CARPLAY
                && !frame.device_horizon_open;
            let can_foreground_new_or_explicit = !target_mismatch
                && (distinct_device || explicit_connect_requested)
                && !frame.device_horizon_open;
            let should_foreground = !was_backgrounded
                && !target_mismatch
                && kodo_allows_foreground
                && (kodo_launched
                    || frame.screen == Screen::CarPlayStandby
                    || can_resume_dropped_active
                    || can_foreground_new_or_explicit);
            // Wave 23B: Door-Open Stealth Pre-Wake (`!awake && boot_auto_launch_armed`):
            // Let iOS retain `screen=Controller` while dark so its first live H.264 IDR is
            // already decoded and hot in `mzd-vpu`'s DMABUF ring before ACC ON! Never emit
            // `CHANGE_MODES_TX: screen=take:acc`, never disarm `boot_auto_launch_armed`, and
            // defer `StopNativeUsbAudio` until ACC ON wakes into CarPlay (`on_wake_from_sleep`).
            let stealth_prewake_auto_launch = !frame.awake
                && frame.boot_auto_launch_armed
                && !was_backgrounded
                && !target_mismatch
                && !self.reverse_borrowed
                && !self.bt_pairing_active
                && !frame.pairing_active
                && frame.confirm_active.is_none()
                && matches!(frame.lifecycle_op_visible, LifecycleOpState::Idle);
            if should_foreground {
                self.carplay_focus = CarPlayFocus::Foreground {
                    entering_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
                };
                self.set_local_mode_screen_owner(Entity::Controller);
                if frame.carplay_video_ready {
                    self.pending_carplay_foreground_since_ms = None;
                    engine.clear_pending_carplay_foreground();
                    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                } else {
                    // Hold Greenlight's current native screen crisp at 1.0 alpha until the first
                    // real H.264 IDR binds (`CarPlayVideoReady(true)`), then sweep unbroken in
                    // one 320 ms easeOutCubic pass into live CarPlay (zero mid-entry dim/pause).
                    self.pending_carplay_foreground_since_ms = Some(now_ms);
                    engine.arm_pending_carplay_foreground();
                }
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                self.push_directive(DaemonDirective::StopNativeUsbAudio);
            } else if stealth_prewake_auto_launch {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                self.carplay_focus = CarPlayFocus::Foreground {
                    entering_until_ms: 0,
                };
                self.set_local_mode_screen_owner(Entity::Controller);
                self.push_continuity(ContinuityCommand::RequestKeyframe);
            } else if !self.reverse_borrowed {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                // Keep CarPlay connected in the background without stealing screen focus or
                // disturbing native audio; mark backgrounded so handshake `ModesChanged` replays
                // also stay out of the foreground, and inform receiver that Accessory keeps screen.
                // When `target_mismatch` fired, preserve `explicit_connect: true` so the actual
                // newly paired / user-selected target phone still foregrounds when it arrives.
                self.carplay_focus = CarPlayFocus::Backgrounded {
                    pending_accessory_sync: false,
                    reassert_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
                    explicit_connect: target_mismatch && explicit_connect_requested,
                };
                self.clear_local_controller_screen_borrow();
                self.set_local_mode_screen_owner(Entity::Accessory);
                if self.lazy_take.is_enabled() {
                    if engine.frame().awake && Self::is_lazy_take_away_screen(engine.frame().screen)
                    {
                        self.lazy_take.note_away_from_carplay(now_ms);
                    }
                } else {
                    let req = ModeChangeRequest {
                        screen: Some(take_anytime(Entity::Accessory)),
                        ..Default::default()
                    };
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            } else if was_backgrounded || target_mismatch {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                // Reconnected while backgrounded (or unintended phone during Reverse): defer
                // `Take(Accessory)` until Reverse disengages so `cprxd` stays synchronized (`P2-1`).
                self.carplay_focus = CarPlayFocus::Backgrounded {
                    pending_accessory_sync: true,
                    reassert_until_ms: 0,
                    explicit_connect: target_mismatch && explicit_connect_requested,
                };
                self.clear_local_controller_screen_borrow();
                self.set_local_mode_screen_owner(Entity::Accessory);
            } else {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                self.carplay_focus = CarPlayFocus::Foreground {
                    entering_until_ms: 0,
                };
            }
        } else if !connected && was {
            self.night_sync.on_carplay_disconnected();
            self.call_active = false;
            self.speech_active = false;
            self.alt_audio_active = false;
            self.location_streaming = false;
            self.location_mask = NmeaSentenceMask::empty();
            self.suppress_call_borrow = false;
            self.suppress_speech_borrow = false;
            self.last_remote_screen_borrowed = false;
            self.last_remote_screen_owner = None;
            self.reverse_sent_carplay_borrow = false;
            self.call_timer.clear();
            engine.handle_input(KodoInput::CallTimerSync(None), now_s);
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Call,
                active: false,
            });
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Voice,
                active: false,
            });
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Nav,
                active: false,
            });
            self.clear_carplay_hud_if_active("session_disconnect");
        }
        self.sync_post_idr_gate_to_engine(engine);
    }

    pub fn on_continuity_event(
        &mut self,
        ev: ContinuityEvent,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match ev {
            ContinuityEvent::Hello { .. } => {
                if !self.continuity_boot_synced {
                    self.on_continuity_connected();
                }
            }
            ContinuityEvent::SessionState {
                connected,
                device_name,
                ..
            } => {
                self.continuity_hid_peer = true;
                if connected && self.bt_pairing_active {
                    // P1: Never allow a bouncing/auto-reconnecting already-paired phone to hijack
                    // the screen or auto-cancel an active Bluetooth pairing window (`PAIR_COEX_1`).
                    self.continuity_session_active = false;
                    self.suppress_stale_video_until_session = true;
                    self.push_continuity(ContinuityCommand::SetPairingMode { active: true });
                    self.push_continuity(ContinuityCommand::DisconnectSession {
                        clear_bt_last: false,
                        bt_mac: None,
                    });
                    self.push_phone_time(PhoneTimeUpdate::Disconnected);
                    return;
                }
                self.continuity_session_active = connected;
                let mut distinct_device = false;
                let mut target_mismatch = false;
                if connected {
                    self.suppress_stale_video_until_session = false;
                    let target_match =
                        self.evaluate_explicit_target(device_name.as_deref(), now_ms);
                    match target_match {
                        TargetMatch::WrongPhone => {
                            target_mismatch = true;
                            let expected = self
                                .explicit_connect_target
                                .as_ref()
                                .and_then(|t| t.device_name_norm.as_deref().or(t.bt_mac.as_deref()))
                                .unwrap_or("<target>");
                            gl_warn!(
                                "CARPLAY_TARGET_MISMATCH: incoming='{}' expected='{}' — keeping backgrounded",
                                device_name.as_deref().unwrap_or("<unnamed>"),
                                expected
                            );
                        }
                        TargetMatch::MatchedTarget | TargetMatch::AllowedUnverified => {
                            self.explicit_connect_target = None;
                            if let Some(handoff) = self.pairing_handoff.take()
                                && handoff.deferred_wifi_priority
                            {
                                self.push_hal(HalCommand::SetRadioCoex {
                                    wifi_priority: true,
                                });
                            }
                        }
                        TargetMatch::NoTarget => {
                            if let Some(handoff) = self.pairing_handoff.take()
                                && handoff.deferred_wifi_priority
                            {
                                self.push_hal(HalCommand::SetRadioCoex {
                                    wifi_priority: true,
                                });
                            }
                        }
                    }
                    if let Some(trimmed) = device_name
                        .as_deref()
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                    {
                        if let Some(ref prev) = self.last_carplay_device
                            && normalize_device_name(prev) != normalize_device_name(trimmed)
                        {
                            distinct_device = true;
                        }
                        self.last_carplay_device = Some(trimmed.to_string());
                    }
                }
                if let Some(name) = device_name {
                    engine.handle_input(
                        KodoInput::CarPlayDeviceName(StackStr::from_str_trunc(&name)),
                        now_s,
                    );
                }
                self.on_carplay_connected_inner(
                    connected,
                    distinct_device,
                    target_mismatch,
                    now_ms,
                    engine,
                    now_s,
                );
                if !connected {
                    self.clear_carplay_hud_if_active("session_disconnect");
                    self.push_phone_time(PhoneTimeUpdate::Disconnected);
                }
            }
            ContinuityEvent::ModesChanged { snapshot } => {
                // Once `cprxd` confirms permanent `Controller` ownership after `focus_carplay()`,
                // clear focus grace immediately so a subsequent Mazda OEM Return icon responds in 0 ms!
                if let CarPlayFocus::Foreground { entering_until_ms } = &mut self.carplay_focus
                    && snapshot.carplay_connected
                    && snapshot.screen_permanent_owner == Entity::Controller
                    && !snapshot.screen_borrowed
                {
                    *entering_until_ms = 0;
                }
                let in_focus_grace = self.carplay_focus.in_focus_grace(now_ms);
                let speech_now = snapshot.speech.is_some();
                if speech_now != self.speech_active {
                    self.speech_active = speech_now;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Voice,
                        active: speech_now,
                    });
                }

                let prev_call_ctrl = self.modes.phone_call_owner() == Some(Entity::Controller);
                let prev_speech_ctrl =
                    self.modes.speech_state().map(|s| s.entity) == Some(Entity::Controller);
                let call_ctrl_now = snapshot.phone_call == Some(Entity::Controller);
                let speech_ctrl_now = snapshot.speech.map(|s| s.entity) == Some(Entity::Controller);
                if !call_ctrl_now {
                    self.suppress_call_borrow = false;
                }
                if !speech_ctrl_now {
                    self.suppress_speech_borrow = false;
                }
                let new_call_borrow = call_ctrl_now && !prev_call_ctrl;
                let new_speech_borrow = speech_ctrl_now && !prev_speech_ctrl;
                let prev_remote_borrowed = self.last_remote_screen_borrowed;
                let remote_borrowed_now =
                    snapshot.screen_owner == Entity::Controller && snapshot.screen_borrowed;
                self.last_remote_screen_borrowed = remote_borrowed_now;
                self.last_remote_screen_owner =
                    snapshot.carplay_connected.then_some(snapshot.screen_owner);

                let is_bg = self.carplay_focus.is_backgrounded();
                let is_borrowed = self.carplay_focus.is_borrowed_by_controller();
                let unsuppressed_call_borrow = call_ctrl_now && !self.suppress_call_borrow;
                let unsuppressed_speech_borrow = speech_ctrl_now && !self.suppress_speech_borrow;
                let pure_transient_borrow = snapshot.screen_borrowed
                    && !call_ctrl_now
                    && !speech_ctrl_now
                    && (!is_bg || !prev_remote_borrowed || is_borrowed);
                let controller_borrowing_screen = snapshot.screen_owner == Entity::Controller
                    && (snapshot.screen_borrowed
                        || new_call_borrow
                        || new_speech_borrow
                        || is_borrowed)
                    && (unsuppressed_call_borrow
                        || unsuppressed_speech_borrow
                        || pure_transient_borrow);

                let prev_main_audio = self.modes.main_audio_owner();
                let _ = self.modes.set_turn_by_turn(snapshot.turn_by_turn);
                let _ = self.modes.set_phone_call(snapshot.phone_call);
                let _ = self.modes.set_speech(snapshot.speech);
                if !self.bt_pairing_active && snapshot.carplay_connected {
                    if snapshot.main_audio_permanent_owner == Entity::Controller
                        && self.modes.main_audio_permanent_owner() != Entity::Controller
                        && !snapshot.main_audio_borrowed
                    {
                        let expected_echo = self
                            .pending_controller_main_audio_until_ms
                            .take()
                            .is_some_and(|until| now_ms < until);
                        if !expected_echo {
                            self.carplay_media_requested = true;
                        }
                    } else if self
                        .pending_controller_main_audio_until_ms
                        .is_some_and(|until| now_ms >= until)
                    {
                        self.pending_controller_main_audio_until_ms = None;
                    }
                    self.modes.sync_main_audio_snapshot(
                        snapshot.main_audio_permanent_owner,
                        snapshot.main_audio_owner,
                        snapshot.main_audio_borrowed,
                    );
                    let new_main_audio = self.modes.main_audio_owner();
                    if new_main_audio != prev_main_audio {
                        gl_log!(
                            "CARPLAY_MAIN_AUDIO: {:?} -> {:?} (perm={:?} borrowed={})",
                            prev_main_audio,
                            new_main_audio,
                            self.modes.main_audio_permanent_owner(),
                            self.modes.is_borrowed(ResourceKind::MainAudio),
                        );
                    }
                }

                if self.reverse_borrowed {
                    if let CarPlayFocus::Backgrounded {
                        pending_accessory_sync,
                        ..
                    } = &mut self.carplay_focus
                        && self.modes.carplay_connected()
                        && snapshot.carplay_connected
                        && snapshot.screen_owner == Entity::Controller
                        && !controller_borrowing_screen
                    {
                        *pending_accessory_sync = true;
                        self.clear_local_controller_screen_borrow();
                        self.set_local_mode_screen_owner(Entity::Accessory);
                    }
                } else if !self.bt_pairing_active && self.modes.carplay_connected() {
                    if snapshot.carplay_connected && controller_borrowing_screen {
                        // Honest transient screen Borrow (fresh Siri / Phone Call / TransientUi):
                        // temporarily display CarPlay while preserving `was_backgrounded` &
                        // `prev_screen` so Unborrow restores the exact native screen cleanly.
                        let (prev_screen, was_backgrounded) = match self.carplay_focus {
                            CarPlayFocus::BorrowedByController {
                                prev_screen,
                                was_backgrounded,
                            } => (prev_screen, was_backgrounded),
                            other => (
                                if engine.frame().screen != Screen::CarPlay {
                                    engine.frame().screen
                                } else {
                                    Screen::Home
                                },
                                other.is_backgrounded(),
                            ),
                        };
                        self.carplay_focus = CarPlayFocus::BorrowedByController {
                            prev_screen,
                            was_backgrounded,
                        };
                        if !unsuppressed_call_borrow && !unsuppressed_speech_borrow {
                            let _ = self.modes.apply_remote_mode_change(&ModeChangeRequest {
                                screen: Some(transient_transfer(
                                    ModeTransferType::Borrow,
                                    Entity::Controller,
                                )),
                                ..Default::default()
                            });
                        }
                        self.lazy_take.reset();
                        self.pending_carplay_foreground_since_ms = None;
                        engine.clear_pending_carplay_foreground();
                        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                        self.push_continuity(ContinuityCommand::RequestKeyframe);
                    } else if let CarPlayFocus::BorrowedByController {
                        prev_screen,
                        was_backgrounded,
                    } = self.carplay_focus
                    {
                        // Transient Controller screen Borrow ended (Unborrow).
                        self.clear_local_controller_screen_borrow();
                        if was_backgrounded || snapshot.screen_owner == Entity::Accessory {
                            self.carplay_focus = CarPlayFocus::Backgrounded {
                                pending_accessory_sync: false,
                                reassert_until_ms: 0,
                                explicit_connect: false,
                            };
                            self.set_local_mode_screen_owner(Entity::Accessory);
                            if engine.frame().screen == Screen::CarPlay {
                                engine.handle_input(KodoInput::GoScreen(prev_screen), now_s);
                            }
                            if snapshot.screen_permanent_owner == Entity::Accessory {
                                self.lazy_take.mark_screen_taken_by_accessory();
                            } else if self.lazy_take.is_enabled()
                                && engine.frame().awake
                                && Self::is_lazy_take_away_screen(engine.frame().screen)
                            {
                                self.lazy_take.note_away_from_carplay(now_ms);
                            }
                            if was_backgrounded && snapshot.screen_owner == Entity::Controller {
                                self.reassert_accessory_screen_if_due(now_ms);
                            }
                        } else {
                            self.lazy_take.reset();
                            self.carplay_focus = CarPlayFocus::Foreground {
                                entering_until_ms: 0,
                            };
                        }
                    } else if snapshot.carplay_connected
                        && snapshot.screen_owner == Entity::Controller
                    {
                        // Permanent screen Take / handshake status replay / ongoing backed-out
                        // call replay: NEVER steal focus if the user explicitly backed out.
                        if self.carplay_focus.is_backgrounded() {
                            self.clear_local_controller_screen_borrow();
                            self.set_local_mode_screen_owner(Entity::Accessory);
                            self.reassert_accessory_screen_if_due(now_ms);
                        } else if self.pending_carplay_foreground_since_ms.is_some()
                            && !engine.is_pending_carplay_foreground()
                            && engine.frame().screen != Screen::CarPlay
                        {
                            // User disarmed pending foreground (e.g., rotated knob / tapped native UI)
                            // before `tick()` ran: yield `Entity::Accessory` immediately so handshake
                            // `ModesChanged(Controller)` never hijacks back to CarPlay!
                            let cur_screen = engine.frame().screen;
                            let target_sync = if cur_screen == Screen::CarPlayStandby {
                                Screen::Home
                            } else {
                                cur_screen
                            };
                            self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
                        } else if self.lazy_take.is_awaiting_post_idr_reveal() {
                            // Post-IDR reveal gate is active after reclaiming from `Take(Accessory)`:
                            // keep holding the crisp outgoing native screen until a genuinely fresh
                            // decoded video frame arrives (`on_carplay_video_frame`) or the bounded
                            // fail-safe timeout elapses.
                            self.set_local_mode_screen_owner(Entity::Controller);
                        } else if engine.frame().awake {
                            self.lazy_take.reset();
                            self.carplay_focus = CarPlayFocus::Foreground {
                                entering_until_ms: 0,
                            };
                            self.set_local_mode_screen_owner(Entity::Controller);
                            if self.pending_carplay_foreground_since_ms.is_some()
                                && !engine.frame().carplay_video_ready
                            {
                                // Keep the visible native screen crisp while awaiting the first
                                // real H.264 IDR frame; `CarPlayVideoReady(true)` fires the sweep.
                                self.push_continuity(ContinuityCommand::RequestKeyframe);
                            } else {
                                self.pending_carplay_foreground_since_ms = None;
                                engine.clear_pending_carplay_foreground();
                                engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                                self.push_continuity(ContinuityCommand::RequestKeyframe);
                            }
                        }
                    } else if !in_focus_grace
                        && !self.lazy_take.is_awaiting_post_idr_reveal()
                        && (engine.frame().screen == Screen::CarPlay
                            || self.pending_carplay_foreground_since_ms.is_some())
                    {
                        // CarPlay yielded screen back to Accessory (e.g. Mazda OEM Return icon):
                        // treat permanent Accessory ownership as explicit user back-out.
                        self.pending_carplay_foreground_since_ms = None;
                        engine.clear_pending_carplay_foreground();
                        if !snapshot.screen_borrowed
                            && snapshot.screen_permanent_owner == Entity::Accessory
                        {
                            self.carplay_focus = CarPlayFocus::Backgrounded {
                                pending_accessory_sync: false,
                                reassert_until_ms: 0,
                                explicit_connect: false,
                            };
                            self.suppress_call_borrow = call_ctrl_now;
                            self.suppress_speech_borrow = speech_ctrl_now;
                            engine.disarm_boot_auto_launch();
                            self.clear_local_controller_screen_borrow();
                            self.set_local_mode_screen_owner(Entity::Accessory);
                            if self.lazy_take.is_enabled() && engine.frame().awake {
                                self.lazy_take.note_away_from_carplay(now_ms);
                            }
                        }
                        if engine.frame().screen == Screen::CarPlay {
                            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                        }
                    }
                }
                self.sync_post_idr_gate_to_engine(engine);
            }
            ContinuityEvent::CallState { call } => {
                let active = matches!(
                    call.status,
                    CallStatus::Active
                        | CallStatus::Dialing
                        | CallStatus::Incoming
                        | CallStatus::Holding
                );
                if active != self.call_active {
                    self.call_active = active;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Call,
                        active,
                    });
                    if active {
                        self.push_directive(DaemonDirective::PauseNativeUsbAudio);
                    } else {
                        self.push_directive(DaemonDirective::ResumeNativeUsbAudio);
                    }
                }
                self.call_timer.update(&call, now_ms);
                engine.handle_input(
                    KodoInput::CallTimerSync(self.call_timer.elapsed_secs(now_ms)),
                    now_s,
                );
            }
            ContinuityEvent::AltAudioState { active } => {
                if active != self.alt_audio_active {
                    self.alt_audio_active = active;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Nav,
                        active,
                    });
                }
            }
            ContinuityEvent::RouteGuidance { guidance } => {
                self.handle_route_guidance(&guidance);
            }
            ContinuityEvent::OemIconRequested { .. } => {
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::LocationControl { active, mask } => {
                let eff_mask = if active {
                    mask
                } else {
                    NmeaSentenceMask::empty()
                };
                if self.location_streaming != active || self.location_mask != eff_mask {
                    self.location_streaming = active;
                    self.location_mask = eff_mask;
                    gl_log!(
                        "CARPLAY_LOCATION_CONTROL: active={active} gpgga={} gprmc={} gpvtg={} gphdt={}",
                        eff_mask.gpgga,
                        eff_mask.gprmc,
                        eff_mask.gpvtg,
                        eff_mask.gphdt
                    );
                }
            }
            ContinuityEvent::RadioPriority { wifi_priority } => {
                if self.bt_pairing_active && wifi_priority {
                    self.deferred_wifi_priority_during_pairing = true;
                } else if wifi_priority
                    && let Some(ref mut handoff) = self.pairing_handoff
                    && now_ms < handoff.bt_coex_guard_until_ms
                {
                    // Protect BlueZ post-SSP SDP + iAP2 RFCOMM ch 19 airtime on WL1285Q until the
                    // brief guard window elapses (or the new phone finishes iAP2 LMP_DETACH).
                    handoff.deferred_wifi_priority = true;
                } else {
                    self.deferred_wifi_priority_during_pairing = false;
                    if let Some(ref mut handoff) = self.pairing_handoff {
                        handoff.deferred_wifi_priority = false;
                    }
                    self.push_hal(HalCommand::SetRadioCoex { wifi_priority });
                }
            }
            ContinuityEvent::DiagDump {
                uptime_ms,
                errors,
                sessions_connected,
                truncated,
                lines,
                ..
            } => {
                gl_log!(
                    "CPRXD_DIAG_DUMP: uptime_ms={uptime_ms} errors={errors} sessions={sessions_connected} lines={} truncated={truncated}",
                    lines.len()
                );
            }
            ContinuityEvent::TimeObservation {
                source,
                valid,
                observed_mono_ms,
                utc_ms,
                utc_offset_min,
                dst_offset_min,
                uncertainty_ms,
            } => {
                self.push_phone_time(PhoneTimeUpdate::Observation(PhoneTimeObservation {
                    source,
                    valid,
                    observed_mono_ms,
                    utc_ms,
                    utc_offset_min,
                    dst_offset_min,
                    uncertainty_ms,
                }));
            }
            ContinuityEvent::NightModeAck { .. }
            | ContinuityEvent::HidSetInputMode { .. }
            | ContinuityEvent::DisableBluetooth { .. } => {}
        }
    }

    fn clear_carplay_hud_if_active(&mut self, reason: &str) {
        if self.last_hud_nav_sent.take().is_some() {
            self.last_hud_nav_log_key = None;
            gl_log!("HUD_NAV_FWD: clear reason={reason}");
            self.push_hal(HalCommand::ClearHud {
                source: HudGuidanceSource::Carplay,
            });
        }
    }

    fn handle_route_guidance(&mut self, g: &CarPlayRouteGuidance) {
        let (maneuver, distance_m, road) = match g.route_state {
            CarPlayRouteState::NotSet => {
                self.clear_carplay_hud_if_active("not_set");
                return;
            }
            CarPlayRouteState::Cancelled => {
                self.clear_carplay_hud_if_active("cancelled");
                return;
            }
            CarPlayRouteState::Paused => {
                self.clear_carplay_hud_if_active("paused");
                return;
            }
            CarPlayRouteState::Rerouting
                if g.maneuver == CarPlayManeuverType::NoTurn
                    && g.distance_to_maneuver_m.is_none() =>
            {
                // Keep HUD quiet/unchanged while iOS recalculates instead of flashing 0 m NoTurn.
                return;
            }
            CarPlayRouteState::Arrived => {
                let maneuver = if g.maneuver_raw_code == Some(24)
                    || g.maneuver == CarPlayManeuverType::ArriveLeft
                {
                    "ArriveLeft".to_string()
                } else if g.maneuver_raw_code == Some(25)
                    || g.maneuver == CarPlayManeuverType::ArriveRight
                {
                    "ArriveRight".to_string()
                } else {
                    "Arrive".to_string()
                };
                let road = clean_hud_road(g.destination_name.as_deref())
                    .or_else(|| clean_hud_road(g.road_name.as_deref()));
                (maneuver, g.distance_to_maneuver_m.unwrap_or(0), road)
            }
            CarPlayRouteState::Active | CarPlayRouteState::Rerouting => {
                let maneuver = format_carplay_hud_maneuver(g);
                let is_arriving =
                    matches!(maneuver.as_str(), "Arrive" | "ArriveLeft" | "ArriveRight");
                let road = clean_hud_road(g.road_name.as_deref())
                    .or_else(|| clean_hud_road(g.current_road_name.as_deref()))
                    .or_else(|| {
                        if is_arriving {
                            clean_hud_road(g.destination_name.as_deref())
                        } else {
                            None
                        }
                    });
                (maneuver, g.distance_to_maneuver_m.unwrap_or(0), road)
            }
        };

        let payload = (maneuver, distance_m, road, g.speed_limit_kph);
        if self.last_hud_nav_sent.as_ref() == Some(&payload) {
            return;
        }
        let log_key = (g.route_state, payload.0.clone(), payload.2.clone());
        if self.last_hud_nav_log_key.as_ref() != Some(&log_key) {
            gl_log!(
                "HUD_NAV_FWD: state={:?} maneuver={} dist_m={} road={:?} speed_limit_kph={:?}",
                g.route_state,
                payload.0,
                payload.1,
                payload.2.as_deref().unwrap_or(""),
                payload.3,
            );
            self.last_hud_nav_log_key = Some(log_key);
        }
        let (maneuver, distance_m, road, speed_limit_kph) = payload.clone();
        self.last_hud_nav_sent = Some(payload);
        self.push_hal(HalCommand::SetHudNav {
            source: HudGuidanceSource::Carplay,
            maneuver,
            distance_m,
            road,
            speed_limit_kph,
        });
    }

    pub fn sync_local_screen_owner(
        &mut self,
        screen: Screen,
        now_ms: u64,
        engine: &mut KodoEngine,
        _now_s: f64,
    ) {
        self.pending_carplay_foreground_since_ms = None;
        if screen == Screen::CarPlay {
            self.suppress_call_borrow = false;
            self.suppress_speech_borrow = false;
            if !self.modes.carplay_connected() {
                self.lazy_take.reset();
                engine.clear_pending_carplay_foreground();
                self.carplay_focus = CarPlayFocus::Disconnected {
                    user_backgrounded: false,
                    explicit_connect: false,
                    resume_on_reconnect: false,
                };
                return;
            }
            self.carplay_media_requested = true;
            let grace_ms = if engine.frame().screen == Screen::CarPlay {
                // Caller already moved `engine` onto `Screen::CarPlay` — never arm
                // `AwaitingPostIdrReveal` + `pending_carplay_foreground` while already on
                // `Screen::CarPlay` (where direct overlay scanout defers `bind_pending_dmabuf`).
                self.lazy_take.reset();
                engine.clear_pending_carplay_foreground();
                CARPLAY_FOCUS_GRACE_MS
            } else {
                match self
                    .lazy_take
                    .on_reclaim_carplay(now_ms, self.latest_video_frame_gen)
                {
                    LazyReclaimAction::ImmediateHot => {
                        engine.clear_pending_carplay_foreground();
                        CARPLAY_FOCUS_GRACE_MS
                    }
                    LazyReclaimAction::WaitForFreshIdr {
                        baseline_frame_gen,
                        timeout_ms,
                    } => {
                        gl_log!(
                            "CARPLAY_POST_IDR_REVEAL: status=armed baseline_gen={baseline_frame_gen} timeout_ms={timeout_ms}"
                        );
                        engine.arm_pending_carplay_foreground();
                        CARPLAY_FOCUS_GRACE_MS.max(timeout_ms)
                    }
                }
            };
            self.sync_post_idr_gate_to_engine(engine);
            self.carplay_focus = CarPlayFocus::Foreground {
                entering_until_ms: now_ms.saturating_add(grace_ms),
            };
            self.set_local_mode_screen_owner(Entity::Controller);
            let req = ModeChangeRequest {
                screen: Some(take_anytime(Entity::Controller)),
                ..Default::default()
            };
            self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            self.push_continuity(ContinuityCommand::RequestKeyframe);
        } else if screen != Screen::Reverse && screen != Screen::CarPlayStandby {
            engine.clear_pending_carplay_foreground();
            self.suppress_call_borrow = self.modes.phone_call_owner() == Some(Entity::Controller);
            self.suppress_speech_borrow =
                self.modes.speech_state().map(|s| s.entity) == Some(Entity::Controller);
            engine.disarm_boot_auto_launch();
            if !self.modes.carplay_connected() {
                self.lazy_take.reset();
                self.sync_post_idr_gate_to_engine(engine);
                self.carplay_focus = CarPlayFocus::Disconnected {
                    user_backgrounded: true,
                    explicit_connect: false,
                    resume_on_reconnect: false,
                };
                return;
            }
            self.carplay_focus = CarPlayFocus::Backgrounded {
                pending_accessory_sync: false,
                reassert_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
                explicit_connect: false,
            };
            self.clear_local_controller_screen_borrow();
            self.set_local_mode_screen_owner(Entity::Accessory);
            let was_awaiting_post_idr = self.lazy_take.is_awaiting_post_idr_reveal();
            if self.lazy_take.is_enabled() {
                if was_awaiting_post_idr {
                    // Cancelling an in-flight post-IDR reclaim after `Take(Controller)` was sent:
                    // keep `ScreenTakenByAccessory` AND re-emit `Take(Accessory)` so iOS and our
                    // local stale-frame reveal gate stay 100% consistent.
                    self.lazy_take.note_away_from_carplay(now_ms);
                    let req = ModeChangeRequest {
                        screen: Some(take_anytime(Entity::Accessory)),
                        ..Default::default()
                    };
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                } else if !self.lazy_take.is_screen_taken_by_accessory() {
                    self.lazy_take.note_away_from_carplay(now_ms);
                }
            } else {
                let req = ModeChangeRequest {
                    screen: Some(take_anytime(Entity::Accessory)),
                    ..Default::default()
                };
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            }
            self.sync_post_idr_gate_to_engine(engine);
        } else {
            engine.clear_pending_carplay_foreground();
            self.sync_post_idr_gate_to_engine(engine);
        }
    }

    /// Reconcile CarPlay focus & mode ownership right after `KodoEngine` transitions
    /// `awake: false -> true` (Wave 23B Door-Open Stealth Pre-Wake -> ACC ON):
    /// - If `engine` woke straight into `Screen::CarPlay` (or armed `pending_carplay_foreground`
    ///   while holding Boot Veil for an imminent first IDR), ensure `CarPlayFocus::Foreground`
    ///   (with focus grace), `Entity::Controller`, `RequestKeyframe`, and `StopNativeUsbAudio`,
    ///   sending `Take(Controller)` strictly when iOS did not already report `Entity::Controller`.
    /// - If a blocking modal (e.g. USB OS bundle prompt) kept `engine` off CarPlay even though
    ///   Stealth Pre-Wake left `carplay_focus == Foreground`, cleanly yield `Entity::Accessory`
    ///   so CarPlay cannot hijack the modal.
    pub fn on_wake_from_sleep(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        if !self.modes.carplay_connected() || self.reverse_borrowed {
            return;
        }
        let screen = engine.frame().screen;
        let pending_fg = engine.is_pending_carplay_foreground();
        if screen == Screen::CarPlay || pending_fg {
            self.suppress_call_borrow = false;
            self.suppress_speech_borrow = false;
            self.lazy_take.reset();
            self.sync_post_idr_gate_to_engine(engine);
            let ios_already_controller = self.last_remote_screen_owner == Some(Entity::Controller);
            self.carplay_focus = CarPlayFocus::Foreground {
                entering_until_ms: now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS),
            };
            self.set_local_mode_screen_owner(Entity::Controller);
            if screen == Screen::CarPlay && engine.frame().carplay_video_ready {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
            } else {
                self.pending_carplay_foreground_since_ms = Some(now_ms);
            }
            if !ios_already_controller {
                let req = ModeChangeRequest {
                    screen: Some(take_anytime(Entity::Controller)),
                    ..Default::default()
                };
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            }
            self.push_continuity(ContinuityCommand::RequestKeyframe);
            self.push_directive(DaemonDirective::StopNativeUsbAudio);
        } else if matches!(self.carplay_focus, CarPlayFocus::Foreground { .. }) {
            let target_sync = if screen == Screen::CarPlayStandby {
                Screen::Home
            } else {
                screen
            };
            self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
        }
    }

    pub fn focus_carplay(
        &mut self,
        deep_link_maps: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pending_carplay_foreground_since_ms = None;
        self.suppress_call_borrow = false;
        self.suppress_speech_borrow = false;
        if !self.modes.carplay_connected() {
            self.lazy_take.reset();
            self.sync_post_idr_gate_to_engine(engine);
            engine.clear_pending_carplay_foreground();
            self.carplay_focus = CarPlayFocus::Disconnected {
                user_backgrounded: false,
                explicit_connect: true,
                resume_on_reconnect: false,
            };
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), now_s);
            return;
        }
        if !deep_link_maps {
            self.carplay_media_requested = true;
        }
        let target_grace_until = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
        if !deep_link_maps
            && matches!(
                self.carplay_focus,
                CarPlayFocus::Foreground { entering_until_ms } if entering_until_ms == target_grace_until
            )
            && self.modes.screen_owner() == Entity::Controller
            && engine.frame().screen == Screen::CarPlay
            && !self.lazy_take.is_awaiting_post_idr_reveal()
        {
            return;
        }
        let reclaim = if engine.frame().screen == Screen::CarPlay {
            // Caller already moved `engine` onto `Screen::CarPlay` — reset `lazy_take` cleanly
            // instead of arming `AwaitingPostIdrReveal` + `pending_carplay_foreground` on CarPlay.
            self.lazy_take.reset();
            LazyReclaimAction::ImmediateHot
        } else {
            self.lazy_take
                .on_reclaim_carplay(now_ms, self.latest_video_frame_gen)
        };
        let grace_ms = match reclaim {
            LazyReclaimAction::ImmediateHot => CARPLAY_FOCUS_GRACE_MS,
            LazyReclaimAction::WaitForFreshIdr { timeout_ms, .. } => {
                CARPLAY_FOCUS_GRACE_MS.max(timeout_ms)
            }
        };
        self.carplay_focus = CarPlayFocus::Foreground {
            entering_until_ms: now_ms.saturating_add(grace_ms),
        };
        self.set_local_mode_screen_owner(Entity::Controller);
        let req = ModeChangeRequest {
            screen: Some(take_anytime(Entity::Controller)),
            ..Default::default()
        };
        self.push_continuity(ContinuityCommand::ChangeModes { request: req });
        let url = if deep_link_maps {
            CarPlayUiUrl::Maps.as_url_str().to_string()
        } else {
            String::new()
        };
        self.push_continuity(ContinuityCommand::RequestUi { url });
        self.push_continuity(ContinuityCommand::RequestKeyframe);
        self.push_directive(DaemonDirective::StopNativeUsbAudio);
        self.sync_post_idr_gate_to_engine(engine);
        match reclaim {
            LazyReclaimAction::ImmediateHot => {
                engine.clear_pending_carplay_foreground();
                engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
            }
            LazyReclaimAction::WaitForFreshIdr {
                baseline_frame_gen,
                timeout_ms,
            } => {
                // Hold the crisp outgoing native screen at 1.0 alpha while awaiting the first
                // fresh decoded CarPlay IDR frame (bounded by `timeout_ms` fail-safe).
                gl_log!(
                    "CARPLAY_POST_IDR_REVEAL: status=armed baseline_gen={baseline_frame_gen} timeout_ms={timeout_ms}"
                );
                engine.arm_pending_carplay_foreground();
            }
        }
    }

    pub fn return_from_carplay(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        if engine.frame().screen == Screen::CarPlay {
            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
        }
        let target = engine.frame().screen;
        self.sync_local_screen_owner(target, now_ms, engine, now_s);
    }

    pub fn on_native_nav_cancelled(&mut self, clear_hud: bool) {
        if clear_hud {
            self.push_hal(HalCommand::ClearHud {
                source: HudGuidanceSource::NativeMaps,
            });
        }
    }

    pub fn handle_button(
        &mut self,
        key: CarKey,
        pressed: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if pressed {
            if let Some((prev_k, prev_ms)) = self.last_button_press
                && prev_k == key
                && now_ms.saturating_sub(prev_ms) < BUTTON_DEBOUNCE_MS
            {
                return;
            }
            self.last_button_press = Some((key, now_ms));
        }

        let modal_blocking = !self.reverse_borrowed
            && (engine.frame().confirm_active.is_some()
                || !matches!(engine.frame().lifecycle_op_visible, LifecycleOpState::Idle));

        if !pressed {
            if let Some(hk) = car_key_to_hard_key(key) {
                self.push_directive(DaemonDirective::ForwardKeyReleaseToKodo(hk));
            }
            if modal_blocking {
                // Cancel any pre-modal in-flight `Home` press so releasing `Home` while a modal
                // or lifecycle overlay is visible cannot trigger navigation behind the overlay.
                self.buttons.cancel_pending_home();
                return;
            }
            let act = self.buttons.handle_button(key, false, now_ms, &self.modes);
            if is_logged_hard_button(key) && !matches!(act, RouteAction::None) {
                gl_log!(
                    "BUTTON_ROUTE: key={key:?} pressed=false action={act:?} screen={:?} cp_conn={} main_audio={:?}",
                    engine.frame().screen,
                    self.modes.carplay_connected(),
                    self.modes.main_audio_owner(),
                );
            }
            self.apply_route_action(act, now_ms, engine, now_s);
            return;
        }

        if modal_blocking {
            self.buttons.cancel_pending_home();
            let modal_hk = car_key_to_hard_key(key)
                .or_else(|| (key == CarKey::Favorites).then_some(HardKey::Back));
            if let Some(hk) = modal_hk {
                // While a Kodo confirmation modal or lifecycle overlay is visible (even over CarPlay),
                // route Commander / console navigation buttons (including Favorites) directly to Kodo
                // so overlays operate cleanly without leaking into CarPlay or disrupting SWC audio/calls.
                if is_logged_hard_button(key) {
                    gl_log!(
                        "BUTTON_ROUTE: key={key:?} pressed=true action=ModalForward({hk:?}) screen={:?} cp_conn={} main_audio={:?}",
                        engine.frame().screen,
                        self.modes.carplay_connected(),
                        self.modes.main_audio_owner(),
                    );
                }
                self.push_directive(DaemonDirective::ForwardToKodo(hk));
                return;
            }
        }

        if !self.reverse_borrowed
            && (self.pending_carplay_foreground_since_ms.is_some()
                || self.lazy_take.is_awaiting_post_idr_reveal())
            && engine.frame().screen != Screen::CarPlay
            && (car_key_to_hard_key(key).is_some() || key == CarKey::Favorites)
        {
            let was_awaiting_post_idr = self.lazy_take.is_awaiting_post_idr_reveal();
            let (
                cur_screen,
                is_home_carplay_tile,
                short_home_jumps_to_carplay,
                back_on_native_home,
            ) = {
                let f = engine.frame();
                let on_home_clear = f.screen == Screen::Home
                    && !f.device_horizon_open
                    && !f.pairing_horizon_open
                    && !f.pairing_active
                    && f.confirm_active.is_none();
                (
                    f.screen,
                    on_home_clear
                        && f.home_idx == HOME_STOP_CARPLAY
                        && !engine.is_boot_veil_active(),
                    on_home_clear
                        && f.awake
                        && f.carplay_live
                        && f.boot_veil_phase != greenlight_kodo::state::BootVeilPhase::Active
                        && matches!(f.lifecycle_op_visible, LifecycleOpState::Idle)
                        && f.home_idx != greenlight_kodo::state::HOME_STOP_SETTINGS,
                    f.screen == Screen::Home
                        && !f.pairing_horizon_open
                        && !f.device_horizon_open
                        && f.confirm_active.is_none(),
                )
            };
            let nav_targets_carplay = self.modes.carplay_connected()
                && self.modes.turn_by_turn_owner() != Some(Entity::Accessory);
            let music_targets_carplay = self.modes.carplay_connected()
                && self.modes.main_audio_owner() == Entity::Controller;
            let fav_toggles_carplay = self.buttons.config().favorites_mapping
                == greenlight_carplay::FavoritesMapping::ToggleCarPlayGreenlight;

            if key == CarKey::CommanderPush && is_home_carplay_tile {
                // Driver pressed Commander on the CarPlay tile while CarPlay is already armed for
                // first-IDR entry: keep pending foreground active and nudge keyframe without churn.
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                return;
            }
            if was_awaiting_post_idr && key == CarKey::Nav && nav_targets_carplay {
                // Nav targeting CarPlay while already awaiting fresh IDR: preserve the reveal gate
                // and deep-link Maps + nudge keyframe instead of tearing down and jumping hot.
                self.push_continuity(ContinuityCommand::RequestUi {
                    url: CarPlayUiUrl::Maps.as_url_str().to_string(),
                });
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                return;
            }
            if was_awaiting_post_idr && key == CarKey::Music && music_targets_carplay {
                // Music targeting CarPlay while already awaiting fresh IDR: preserve the reveal
                // gate and request NowPlaying + nudge keyframe instead of jumping onto stale frame.
                self.push_continuity(ContinuityCommand::RequestUi {
                    url: CarPlayUiUrl::NowPlaying.as_url_str().to_string(),
                });
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                return;
            }
            if was_awaiting_post_idr && key == CarKey::Home && short_home_jumps_to_carplay {
                // Short-press Home on Home Stop 0 targets CarPlay: keep `AwaitingPostIdrReveal`
                // armed across key-down while letting `ButtonRouter` track hold duration for
                // short-press vs long-press cancel.
                self.push_continuity(ContinuityCommand::RequestKeyframe);
            } else {
                // Native screen is still visibly in the foreground: disarm pending auto-launch /
                // post-IDR reclaim and yield `Entity::Accessory` BEFORE `ButtonRouter` routes this
                // key so Commander / Back / Home / Favorites operate cleanly without stale flashes.
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                if self.modes.carplay_connected() {
                    let target_sync = if cur_screen == Screen::CarPlayStandby {
                        Screen::Home
                    } else {
                        cur_screen
                    };
                    self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
                }
                if (key == CarKey::Favorites && fav_toggles_carplay)
                    || (key == CarKey::Back && back_on_native_home)
                {
                    // Cancelling a pending CarPlay return on `Favorites` toggle or `Back` on Home
                    // keeps the driver on the visible native screen instead of falling through to
                    // immediately re-enter CarPlay.
                    return;
                }
            }
        }

        let act = self.buttons.handle_button(key, true, now_ms, &self.modes);
        if matches!(act, RouteAction::None) {
            if matches!(key, CarKey::SwcTrackNext | CarKey::SwcTrackPrev)
                && self.modes.main_audio_owner() == Entity::Accessory
            {
                let up = key == CarKey::SwcTrackNext;
                let src = engine.frame().audio_source;
                match src {
                    AudioSource::Fm => {
                        gl_log!(
                            "BUTTON_ROUTE: key={key:?} pressed=true action=NativeFmSeek(up={up}) screen={:?} cp_conn={} main_audio=Accessory",
                            engine.frame().screen,
                            self.modes.carplay_connected(),
                        );
                        self.push_hal(HalCommand::SeekRadio { up });
                    }
                    AudioSource::Usb => {
                        let delta = if up { 1 } else { -1 };
                        let stepped = engine.step_usb_track(delta);
                        gl_log!(
                            "BUTTON_ROUTE: key={key:?} pressed=true action=NativeUsbTrack(idx={stepped:?}) screen={:?} cp_conn={} main_audio=Accessory",
                            engine.frame().screen,
                            self.modes.carplay_connected(),
                        );
                    }
                }
                return;
            }
            if is_logged_hard_button(key) {
                gl_log!(
                    "BUTTON_ROUTE: key={key:?} pressed=true action=None screen={:?} cp_conn={} main_audio={:?}",
                    engine.frame().screen,
                    self.modes.carplay_connected(),
                    self.modes.main_audio_owner(),
                );
            }
            // `ButtonRouter` is the SINGLE owner of `CarKey::Home` press/hold/release across
            // both CarPlay and native Greenlight screens (short press -> native Home or CarPlay
            // AC Home pulse; 600 ms long press -> CarPlay <-> Greenlight Home toggle). Never leak
            // raw `HardKey::Home` key-down to Kodo while `ButtonRouter` is timing the press!
            if key != CarKey::Home
                && let Some(hk) = car_key_to_hard_key(key)
            {
                self.push_directive(DaemonDirective::ForwardToKodo(hk));
            }
        } else {
            if is_logged_hard_button(key) {
                gl_log!(
                    "BUTTON_ROUTE: key={key:?} pressed=true action={act:?} screen={:?} cp_conn={} main_audio={:?}",
                    engine.frame().screen,
                    self.modes.carplay_connected(),
                    self.modes.main_audio_owner(),
                );
            }
            self.apply_route_action(act, now_ms, engine, now_s);
        }
    }

    fn apply_route_action(
        &mut self,
        act: RouteAction,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match act {
            RouteAction::EnterNative(dest) => {
                let target = match dest {
                    NativeDestination::Home => Screen::Home,
                    NativeDestination::Entertainment | NativeDestination::Favorites => Screen::Fm,
                    NativeDestination::Navigation => Screen::Maps,
                    NativeDestination::Settings => Screen::Settings,
                };
                if target == Screen::Home && engine.frame().confirm_active.is_none() {
                    let ef = engine.frame();
                    let short_home_jumps_to_carplay = ef.screen == Screen::Home
                        && ef.awake
                        && ef.carplay_live
                        && !ef.pairing_horizon_open
                        && !ef.device_horizon_open
                        && ef.boot_veil_phase != greenlight_kodo::state::BootVeilPhase::Active
                        && matches!(ef.lifecycle_op_visible, LifecycleOpState::Idle)
                        && ef.home_idx != greenlight_kodo::state::HOME_STOP_SETTINGS;
                    if short_home_jumps_to_carplay
                        && (self.lazy_take.is_screen_taken_by_accessory()
                            || self.lazy_take.is_awaiting_post_idr_reveal())
                    {
                        // Hold Home crisp at 1.0 alpha while awaiting the fresh post-IDR frame
                        // instead of jumping onto `Screen::CarPlay` and flashing the stale buffer.
                        engine.disarm_boot_auto_launch();
                        self.focus_carplay(false, now_ms, engine, now_s);
                    } else {
                        // Preserves Pairing/Device Horizon dismissal, wake, Home-stop matching, and
                        // short-press Home -> CarPlay jump when settled on a non-Settings Home stop!
                        engine.handle_input(KodoInput::KeyPress(HardKey::Home), now_s);
                        let resulting = engine.frame().screen;
                        if resulting == Screen::CarPlay {
                            self.focus_carplay(false, now_ms, engine, now_s);
                        } else {
                            self.sync_local_screen_owner(resulting, now_ms, engine, now_s);
                        }
                    }
                } else {
                    engine.handle_input(KodoInput::GoScreen(target), now_s);
                    self.sync_local_screen_owner(engine.frame().screen, now_ms, engine, now_s);
                }
            }
            RouteAction::ToggleReturnToNative => {
                engine.handle_input(KodoInput::ToggleReturnFromCarPlay, now_s);
                let resulting = engine.frame().screen;
                self.sync_local_screen_owner(resulting, now_ms, engine, now_s);
            }
            RouteAction::EnterCarPlay { request_ui } => {
                self.focus_carplay(
                    matches!(request_ui, Some(CarPlayUiUrl::Maps)),
                    now_ms,
                    engine,
                    now_s,
                );
            }
            RouteAction::CarPlayRequestUi(url) => {
                self.push_continuity(ContinuityCommand::RequestUi {
                    url: url.as_url_str().to_string(),
                });
            }
            RouteAction::CarPlayHid(hid) => match hid {
                CarPlayHidAction::AcHomePulse => {
                    self.push_directive(DaemonDirective::CarPlayHidHome { pressed: true });
                    self.ac_home_release_at_ms = Some(now_ms.saturating_add(AC_HOME_PULSE_MS));
                }
                CarPlayHidAction::AcBack { pressed } => {
                    self.push_directive(DaemonDirective::CarPlayHidBack { pressed });
                }
                other => {
                    self.push_continuity(ContinuityCommand::SendHid { action: other });
                }
            },
            RouteAction::NativeBack => {
                self.push_directive(DaemonDirective::ForwardToKodo(HardKey::Back));
            }
            RouteAction::None | RouteAction::BlockedByReverse => {}
        }
    }

    fn apply_mode_effects(
        &mut self,
        effects: &[ModeEffect],
        _now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        for eff in effects {
            match eff {
                ModeEffect::FocusCarPlayScreen => {
                    if !self.reverse_borrowed
                        && !self.bt_pairing_active
                        && (!self.carplay_focus.is_backgrounded()
                            || self.carplay_focus.is_borrowed_by_controller())
                    {
                        if self.lazy_take.is_awaiting_post_idr_reveal()
                            || (self.pending_carplay_foreground_since_ms.is_some()
                                && !engine.frame().carplay_video_ready)
                        {
                            self.push_continuity(ContinuityCommand::RequestKeyframe);
                        } else {
                            self.lazy_take.reset();
                            self.pending_carplay_foreground_since_ms = None;
                            engine.clear_pending_carplay_foreground();
                            engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                            self.push_continuity(ContinuityCommand::RequestKeyframe);
                        }
                    }
                }
                ModeEffect::RequestCarPlayKeyframe => {
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                }
                ModeEffect::ShowNativeScreen | ModeEffect::ReturnToNativeHome => {
                    if !self.reverse_borrowed && engine.frame().screen == Screen::CarPlay {
                        engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                    }
                }
                ModeEffect::StopNativeAudio => {
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                }
                ModeEffect::PauseNativeAudio => {
                    self.push_directive(DaemonDirective::PauseNativeUsbAudio);
                }
                ModeEffect::ResumeNativeAudio => {
                    self.push_directive(DaemonDirective::ResumeNativeUsbAudio);
                }
                _ => {}
            }
        }
    }

    /// 60 Hz non-blocking timer tick (AC Home pulse release, long-press timers, call timer, bench GNSS).
    /// Ingest a Layer-1 `HalEvent::GnssFix` (`0x0017`) epoch from Mazda's onboard ST Teseo II
    /// GNSS receiver (`mzd-kit#22` -> `cprxd#3` & offline Maps).
    ///
    /// - Valid fixes (`fix_quality > 0` with finite WGS84 coordinates):
    ///   - Forward to `cprxd` via `ContinuityCommand::SendLocation` ONLY when iOS has requested
    ///     location streaming (`LocationControl { active: true }`), reusing Layer-1's verified
    ///     rollover-normalized NMEA sentences and synthesizing missing masked sentences (e.g.
    ///     `$GPHDT` when heading is valid).
    ///   - Return [`GnssMapsAction::Fix`] so Greenlight's native offline Maps cursor & guidance
    ///     engine follow the real vehicle position smoothly.
    /// - Invalid fixes (`fix_quality == Invalid`, e.g., indoor bench with open antenna):
    ///   - NEVER forward to `cprxd` and NEVER spam logs at 1 Hz; emit a single `MapGpsLost` edge
    ///     only when transitioning out of a previously valid lock.
    pub fn on_gnss_fix(&mut self, obs: &GnssFixObservation, now_ms: u64) -> GnssMapsAction {
        let fallback_utc_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_millis() as u64);
        let Some(fix) = gnss_obs_to_carplay_fix(obs, fallback_utc_ms) else {
            if self.gnss_fix_valid {
                self.gnss_fix_valid = false;
                gl_log!("GNSS_FIX_STATE: locked=false");
                return GnssMapsAction::Lost;
            }
            return GnssMapsAction::None;
        };

        if !self.gnss_fix_valid {
            self.gnss_fix_valid = true;
            gl_log!(
                "GNSS_FIX_STATE: locked=true quality={:?} sats={} nmea={}",
                obs.fix_quality,
                obs.satellites,
                obs.nmea_sentences.len()
            );
        }
        self.last_real_gnss_ms = Some(now_ms);
        if let Some(mdeg) = obs.heading_mdeg {
            self.last_gnss_heading_deg = ((mdeg as f32) * 1e-3).rem_euclid(360.0);
        }

        if self.location_streaming {
            let nmea_sentences = build_carplay_nmea_sentences(obs, &fix, self.location_mask);
            if !nmea_sentences.is_empty() {
                self.push_continuity(ContinuityCommand::SendLocation {
                    fix,
                    nmea_sentences,
                });
            }
        }

        let speed_mps = obs
            .speed_cm_s
            .map_or(0.0, |cm_s| ((cm_s as f32) * 0.01).clamp(0.0, 120.0));
        let horizontal_accuracy_m = obs
            .hdop_e2
            .map_or(10.0, |h| ((h as f32) * 0.01 * 5.0).clamp(1.0, 200.0));
        GnssMapsAction::Fix {
            lat_deg: fix.latitude_deg,
            lon_deg: fix.longitude_deg,
            heading_deg: self.last_gnss_heading_deg,
            speed_mps,
            horizontal_accuracy_m,
            timestamp_ms: obs.observed_mono_ms.max(now_ms),
        }
    }

    pub fn tick(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        let mut flush_handoff_coex = false;
        let mut handoff_expired = false;
        if let Some(ref mut handoff) = self.pairing_handoff {
            if now_ms >= handoff.bt_coex_guard_until_ms && handoff.deferred_wifi_priority {
                handoff.deferred_wifi_priority = false;
                flush_handoff_coex = true;
            }
            if now_ms >= handoff.expires_at_ms {
                handoff_expired = true;
            }
        }
        if flush_handoff_coex {
            self.push_hal(HalCommand::SetRadioCoex {
                wifi_priority: true,
            });
        }
        if handoff_expired {
            self.pairing_handoff = None;
        }
        if let Some(ref target) = self.explicit_connect_target
            && now_ms >= target.expires_at_ms
        {
            self.explicit_connect_target = None;
        }
        if let Some(armed_ms) = self.pending_carplay_foreground_since_ms {
            let timed_out = now_ms.saturating_sub(armed_ms) >= PENDING_CARPLAY_VIDEO_TIMEOUT_MS;
            let waiting_on_dark_cp_idr =
                engine.frame().screen == Screen::CarPlay && !engine.frame().carplay_video_ready;
            let kodo_disarmed = !engine.is_pending_carplay_foreground() && !waiting_on_dark_cp_idr;
            if timed_out || kodo_disarmed {
                self.pending_carplay_foreground_since_ms = None;
                engine.clear_pending_carplay_foreground();
                if self.modes.carplay_connected() && !self.reverse_borrowed {
                    if timed_out
                        && (engine.frame().screen != Screen::CarPlay || waiting_on_dark_cp_idr)
                    {
                        gl_warn!(
                            "CARPLAY_PENDING_FG_TIMEOUT: no first IDR after {} ms — keeping native screen",
                            PENDING_CARPLAY_VIDEO_TIMEOUT_MS
                        );
                        engine.dismiss_boot_veil_if_active(true);
                        if matches!(
                            engine.frame().screen,
                            Screen::CarPlayStandby | Screen::CarPlay
                        ) {
                            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                        }
                    }
                    if engine.frame().screen != Screen::CarPlay
                        && engine.frame().screen != Screen::CarPlayStandby
                    {
                        self.sync_local_screen_owner(engine.frame().screen, now_ms, engine, now_s);
                    }
                }
            }
        }

        if self.lazy_take.is_awaiting_post_idr_reveal()
            && !engine.is_pending_carplay_foreground()
            && engine.frame().screen != Screen::CarPlay
            && !self.reverse_borrowed
        {
            // User interacted with the visible native screen (e.g. touch/rotary) and cancelled
            // post-IDR CarPlay reclaim: restore native background focus cleanly.
            let target_sync = if engine.frame().screen == Screen::CarPlayStandby {
                Screen::Home
            } else {
                engine.frame().screen
            };
            self.sync_local_screen_owner(target_sync, now_ms, engine, now_s);
        }

        let on_away_screen = Self::is_lazy_take_away_screen(engine.frame().screen);
        match self.lazy_take.tick(
            now_ms,
            self.modes.carplay_connected(),
            on_away_screen,
            engine.frame().awake,
            self.reverse_borrowed,
        ) {
            LazyTakeTickAction::None => {}
            LazyTakeTickAction::EmitTakeAccessory {
                idle_ms,
                threshold_secs,
            } => {
                gl_log!(
                    "CARPLAY_LAZY_TAKE_SCREEN: action=take_accessory idle_ms={idle_ms} threshold_secs={threshold_secs} screen={:?}",
                    engine.frame().screen
                );
                if let CarPlayFocus::Backgrounded {
                    reassert_until_ms, ..
                } = &mut self.carplay_focus
                {
                    *reassert_until_ms = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
                }
                self.clear_local_controller_screen_borrow();
                self.set_local_mode_screen_owner(Entity::Accessory);
                let req = ModeChangeRequest {
                    screen: Some(take_anytime(Entity::Accessory)),
                    ..Default::default()
                };
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            }
            LazyTakeTickAction::RevealFailSafeTimeout { waited_ms } => {
                gl_warn!(
                    "CARPLAY_POST_IDR_REVEAL_TIMEOUT: waited_ms={waited_ms} — releasing reveal gate cleanly"
                );
                engine.clear_pending_carplay_foreground();
                if self.modes.carplay_connected()
                    && !self.reverse_borrowed
                    && engine.frame().awake
                    && matches!(self.carplay_focus, CarPlayFocus::Foreground { .. })
                    && engine.frame().screen != Screen::CarPlay
                {
                    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                }
            }
        }
        self.sync_post_idr_gate_to_engine(engine);

        if let Some(rel_at) = self.ac_home_release_at_ms
            && now_ms >= rel_at
        {
            self.ac_home_release_at_ms = None;
            self.push_directive(DaemonDirective::CarPlayHidHome { pressed: false });
        }

        if let Some(rel_at) = self.nav_split_hold_release_at_ms
            && now_ms >= rel_at
        {
            self.nav_split_hold_release_at_ms = None;
            self.sync_nav_split(now_ms);
        }

        if let Some(drop_since) = self.video_drop_since_ms
            && now_ms.saturating_sub(drop_since) >= VIDEO_DISCONNECT_GRACE_MS
        {
            self.video_drop_since_ms = None;
            if !self.continuity_session_active && !self.prev_video_live {
                self.on_carplay_connected(false, now_ms, engine, now_s);
            }
        }

        if !self.reverse_borrowed
            && (engine.frame().confirm_active.is_some()
                || !matches!(engine.frame().lifecycle_op_visible, LifecycleOpState::Idle))
        {
            // Cancel any in-flight `Home` long-press timer while a modal or lifecycle overlay is
            // active so 600 ms timer expiry cannot fire navigation behind the overlay.
            self.buttons.cancel_pending_home();
        } else {
            let timed = self.buttons.tick(now_ms, &self.modes);
            if !matches!(timed, RouteAction::None) {
                gl_log!(
                    "BUTTON_ROUTE: key=Home pressed=hold action={timed:?} screen={:?} cp_conn={} main_audio={:?}",
                    engine.frame().screen,
                    self.modes.carplay_connected(),
                    self.modes.main_audio_owner(),
                );
                self.apply_route_action(timed, now_ms, engine, now_s);
            }
        }

        if self.call_active {
            engine.handle_input(
                KodoInput::CallTimerSync(self.call_timer.elapsed_secs(now_ms)),
                now_s,
            );
        }

        let real_gnss_active = self
            .last_real_gnss_ms
            .is_some_and(|t| now_ms.saturating_sub(t) < REAL_GNSS_BENCH_SUPPRESS_MS);
        if self.location_streaming
            && !real_gnss_active
            && let Some(ref mut feed) = self.bench_loc_feed
            && let Some(fix) = feed.tick(now_ms)
        {
            let nmea_sentences = encode_nmea_bundle(&fix, self.location_mask);
            self.push_continuity(ContinuityCommand::SendLocation {
                fix,
                nmea_sentences,
            });
        }
    }
}

/// Human-rate steering-wheel & console mode keys logged to `mzd-guest.log` for real-car routing
/// transparency (excludes high-rate Commander D-pad scrolling/push navigation).
pub const fn is_logged_hard_button(key: CarKey) -> bool {
    matches!(
        key,
        CarKey::SwcVoice
            | CarKey::SwcTrackNext
            | CarKey::SwcTrackPrev
            | CarKey::SwcCallAnswer
            | CarKey::SwcCallHangup
            | CarKey::Music
            | CarKey::Nav
            | CarKey::Home
            | CarKey::Favorites
    )
}

pub const fn car_key_to_hard_key(key: CarKey) -> Option<HardKey> {
    match key {
        CarKey::Home => Some(HardKey::Home),
        CarKey::Back => Some(HardKey::Back),
        CarKey::Nav => Some(HardKey::Nav),
        CarKey::Music => Some(HardKey::Music),
        CarKey::CommanderPush => Some(HardKey::CommanderPush),
        CarKey::CommanderUp => Some(HardKey::Up),
        CarKey::CommanderDown => Some(HardKey::Down),
        CarKey::CommanderLeft => Some(HardKey::Left),
        CarKey::CommanderRight => Some(HardKey::Right),
        _ => None,
    }
}

fn clean_hud_road(raw: Option<&str>) -> Option<String> {
    let filtered: String = raw?.chars().filter(|c| !c.is_control()).collect();
    let trimmed = filtered.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

/// Format a CarPlay route-guidance maneuver into the canonical string consumed by `mzdd`'s
/// `HalCommand::SetHudNav` handler (zero `mzd-protocol` ABI changes).
fn format_carplay_hud_maneuver(g: &CarPlayRouteGuidance) -> String {
    match g.maneuver_raw_code {
        Some(9) => return "OnRamp".to_string(),
        Some(15) => return "Ferry".to_string(),
        Some(16) => return "ExitFerry".to_string(),
        Some(24) => return "ArriveLeft".to_string(),
        Some(25) => return "ArriveRight".to_string(),
        _ => {}
    }

    let side = if g.driving_side_left == Some(true) {
        'L'
    } else {
        'R'
    };
    if let CarPlayManeuverType::RoundaboutExit { exit_number } = g.maneuver {
        if let Some(deg) = g.junction_exit_angle_deg {
            return format!("RoundaboutAngle:{side}:{deg}");
        }
        return format!("RoundaboutExit:{side}:{}", exit_number.max(1));
    }
    if g.junction_type == Some(1)
        && let Some(deg) = g.junction_exit_angle_deg
    {
        return format!("RoundaboutAngle:{side}:{deg}");
    }

    match g.maneuver {
        CarPlayManeuverType::NoTurn => "NoTurn",
        CarPlayManeuverType::Straight => "Straight",
        CarPlayManeuverType::SlightLeft => "SlightLeft",
        CarPlayManeuverType::Left => "Left",
        CarPlayManeuverType::SharpLeft => "SharpLeft",
        CarPlayManeuverType::SlightRight => "SlightRight",
        CarPlayManeuverType::Right => "Right",
        CarPlayManeuverType::SharpRight => "SharpRight",
        CarPlayManeuverType::UTurnLeft => "UTurnLeft",
        CarPlayManeuverType::UTurnRight => "UTurnRight",
        CarPlayManeuverType::RoundaboutExit { .. } => "RoundaboutExit:R:1",
        CarPlayManeuverType::MergeLeft => "MergeLeft",
        CarPlayManeuverType::MergeRight => "MergeRight",
        CarPlayManeuverType::KeepLeft => "KeepLeft",
        CarPlayManeuverType::KeepRight => "KeepRight",
        CarPlayManeuverType::OffRampLeft => "OffRampLeft",
        CarPlayManeuverType::OffRampRight => "OffRampRight",
        CarPlayManeuverType::Arrive => "Arrive",
        CarPlayManeuverType::ArriveLeft => "ArriveLeft",
        CarPlayManeuverType::ArriveRight => "ArriveRight",
        CarPlayManeuverType::OffRoute => "OffRoute",
    }
    .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_carplay::ModeStateSnapshot;
    use greenlight_kodo::state::KodoAction;

    #[test]
    fn v1_silicon_p1_pairing_mode_blocks_bouncing_carplay_session_video_modes_and_wifi_coex() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Existing paired phone is live in CarPlay (SessionState + live video IDR)
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();
        let _ = engine.drain_actions().count();

        // 2. Enter Pair New Phone: SetPairingMode(true) MUST precede DisconnectSession!
        subsys.on_set_pairing_mode(true);
        subsys.on_disconnect_carplay_session(
            Some("AA:BB:CC:DD:EE:FF".into()),
            false,
            true,
            2_000,
            &mut engine,
            2.0,
        );
        engine.disarm_boot_auto_launch();
        engine.set_pairing_state(true, 120.0, false, "Mazda Greenlight");
        assert!(subsys.is_bt_pairing_active());
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Home);

        let cmds: Vec<ContinuityCommand> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(
            cmds.first(),
            Some(&ContinuityCommand::SetPairingMode { active: true }),
            "SetPairingMode(true) must precede DisconnectSession on wire"
        );
        assert!(matches!(
            cmds.get(1),
            Some(ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: Some(mac),
            }) if mac == "AA:BB:CC:DD:EE:FF"
        ));
        subsys.outbox_hal.clear();
        let _ = engine.drain_actions().count();

        // 3. Simulate +1.92 s already-paired phone bounce: SessionState, ModesChanged,
        //    RadioPriority(wifi=true), live video frames, and cprxd Hello reconnect!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_920,
            &mut engine,
            3.92,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ModeStateSnapshot {
                    carplay_connected: true,
                    screen_owner: Entity::Controller,
                    screen_permanent_owner: Entity::Controller,
                    screen_borrowed: false,
                    main_audio_owner: Entity::Controller,
                    main_audio_permanent_owner: Entity::Controller,
                    main_audio_borrowed: false,
                    turn_by_turn: None,
                    phone_call: None,
                    speech: None,
                    reverse_active: false,
                },
            },
            3_930,
            &mut engine,
            3.93,
        );
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            3_940,
            &mut engine,
            3.94,
        );
        assert!(!subsys.on_video_stream_live(true, 3_950, &mut engine, 3.95));
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "1.0".into(),
                capabilities: vec!["pairing_control".into()],
            },
            4_000,
            &mut engine,
            4.0,
        );

        assert!(subsys.is_bt_pairing_active());
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(engine.frame().pairing_active);
        let kodo_actions: Vec<KodoAction> = engine.drain_actions().collect();
        assert!(
            !kodo_actions
                .iter()
                .any(|a| matches!(a, KodoAction::CancelBtPairing { .. })),
            "bouncing CarPlay reconnect must NEVER emit CancelBtPairing: {kodo_actions:?}"
        );
        assert!(
            !subsys.outbox_hal.iter().any(|c| matches!(
                c,
                HalCommand::SetRadioCoex {
                    wifi_priority: true
                }
            )),
            "wifi_priority=true must be suppressed while BT pairing is active"
        );
        let bounce_cmds: Vec<ContinuityCommand> = subsys.outbox_continuity.drain(..).collect();
        assert!(
            bounce_cmds.contains(&ContinuityCommand::SetPairingMode { active: true }),
            "must re-assert SetPairingMode(true) on bounce and Hello"
        );
        assert!(
            bounce_cmds.contains(&ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: None,
            }),
            "must disconnect unwanted bouncing CarPlay session during BT pairing"
        );

        // 4. Close pairing window (e.g. new phone paired) -> new CarPlay session connects cleanly
        //    and sweeps unbroken into CarPlay once first IDR binds!
        subsys.on_set_pairing_mode(false);
        engine.set_pairing_state(false, 0.0, false, "Mazda Greenlight");
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("New iPhone".into()),
                wireless: true,
            },
            6_000,
            &mut engine,
            6.0,
        );
        assert!(!subsys.is_bt_pairing_active());
        assert!(subsys.modes.carplay_connected());
        assert!(subsys.is_pending_carplay_foreground());
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 6.2);
        assert!(subsys.on_video_stream_live(true, 6_200, &mut engine, 6.2));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
    }

    fn mode_snapshot(
        screen_owner: Entity,
        screen_permanent_owner: Entity,
        screen_borrowed: bool,
    ) -> ModeStateSnapshot {
        ModeStateSnapshot {
            carplay_connected: true,
            screen_owner,
            screen_permanent_owner,
            screen_borrowed,
            main_audio_owner: Entity::Accessory,
            main_audio_permanent_owner: Entity::Accessory,
            main_audio_borrowed: false,
            turn_by_turn: None,
            phone_call: None,
            speech: None,
            reverse_active: false,
        }
    }

    #[test]
    fn greenlight_73_explicit_back_out_blocks_reconnect_and_status_replay_focus_steal() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Fresh boot: initial CarPlay arrival foregrounds CarPlay cleanly once first IDR binds.
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert!(subsys.modes.carplay_connected());
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_carplay_backgrounded());
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();

        // 2. User explicitly backs out of CarPlay (e.g. ReturnFromCarPlay -> Home) and opens FM Radio.
        subsys.return_from_carplay(2_000, &mut engine, 2.0);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
        )));
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), 2.1);
        subsys.sync_local_screen_owner(Screen::Fm, 2_100, &mut engine, 2.1);
        assert_eq!(engine.frame().screen, Screen::Fm);
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();

        // 3. Stray status replay (duplicate SessionState + ModesChanged with permanent Controller)
        //    MUST NOT steal focus or stop native audio!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_200,
            &mut engine,
            2.2,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            2_250,
            &mut engine,
            2.25,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(subsys.is_carplay_backgrounded());
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio),
            "stray status replay must never stop native audio"
        );
        // Inside 500 ms cooldown -> no redundant ChangeModes spam.
        assert!(subsys.outbox_continuity.is_empty());

        // 4. Transient drop + auto-reconnect of the same phone + renegotiation ModesChanged:
        //    MUST stay on FM Radio with zero audio stop, while CarPlay tile updates to Connected!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_000,
            &mut engine,
            3.0,
        );
        assert!(!subsys.modes.carplay_connected());
        assert!(!engine.frame().carplay_live);
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.is_carplay_backgrounded());

        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_500,
            &mut engine,
            3.5,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            3_550,
            &mut engine,
            3.55,
        );
        assert!(subsys.modes.carplay_connected());
        assert!(engine.frame().carplay_live);
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(subsys.is_carplay_backgrounded());
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio),
            "background auto-reconnect must never stop native USB audio"
        );
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
        )));

        // 5. Control socket EOF (cprxd restart) + unnamed SessionState(true) + video stream resume:
        //    still zero focus steal and zero native audio stop!
        subsys.on_continuity_disconnected(4_500, &mut engine, 4.5);
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Fm);
        subsys.outbox_directives.clear();
        assert!(!subsys.on_video_stream_live(true, 5_000, &mut engine, 5.0));
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: None,
                wireless: true,
            },
            5_100,
            &mut engine,
            5.1,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.is_carplay_backgrounded());

        // 6. Explicit user re-entry (e.g. CarPlay Home tile or Favorites toggle) enters cleanly!
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();
        subsys.focus_carplay(false, 6_000, &mut engine, 6.0);
        assert!(!subsys.is_carplay_backgrounded());
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.entity == Entity::Controller)
        )));
    }

    #[test]
    fn greenlight_73_physical_home_favorites_oem_return_and_explicit_disconnect_all_suppress_steal()
    {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Connect Driver iPhone -> foreground CarPlay
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // (a0) StockMazda short-press Home inside CarPlay sends AC Home HID without leaking
        //      HardKey::Home to Kodo or exiting CarPlay.
        subsys.outbox_directives.clear();
        subsys.handle_button(CarKey::Home, true, 1_500, &mut engine, 1.5);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Home)),
            "Home key-down inside CarPlay must not bypass ButtonRouter into Kodo"
        );
        subsys.handle_button(CarKey::Home, false, 1_600, &mut engine, 1.6);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::CarPlayHidHome { pressed: true })
        );
        assert!(!subsys.is_carplay_backgrounded());

        // (a) StockMazda Commander Home 600 ms long-press exits CarPlay -> Home, blocking reconnect steal
        subsys.handle_button(CarKey::Home, true, 2_000, &mut engine, 2.0);
        subsys.tick(2_650, &mut engine, 2.65);
        subsys.handle_button(CarKey::Home, false, 2_700, &mut engine, 2.7);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_000,
            &mut engine,
            3.0,
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_500,
            &mut engine,
            3.5,
        );
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(engine.frame().carplay_live);

        // (b) Favorites toggle re-enters CarPlay, then toggles back out cleanly
        subsys.handle_button(CarKey::Favorites, true, 4_000, &mut engine, 4.0);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        subsys.handle_button(CarKey::Favorites, true, 4_200, &mut engine, 4.2);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        // (c) Re-enter CarPlay, then user taps Mazda OEM Return icon inside CarPlay
        //     (ModesChanged permanent screen_owner = Accessory after focus grace expires)
        subsys.focus_carplay(false, 5_000, &mut engine, 5.0);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        let after_grace_ms = 5_000 + CARPLAY_FOCUS_GRACE_MS + 100;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            after_grace_ms,
            &mut engine,
            after_grace_ms as f64 / 1000.0,
        );
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());

        // Drop + reconnect after OEM Return icon must NOT hijack focus
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            after_grace_ms + 500,
            &mut engine,
            (after_grace_ms + 500) as f64 / 1000.0,
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            after_grace_ms + 1_000,
            &mut engine,
            (after_grace_ms + 1_000) as f64 / 1000.0,
        );
        assert_eq!(engine.frame().screen, Screen::Home);

        // (d) Explicit Disconnect -> same phone bounces back -> stays on Settings (no focus steal)
        subsys.focus_carplay(false, after_grace_ms + 2_000, &mut engine, 9.0);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.on_disconnect_carplay_session(
            Some("AA:BB:CC:DD:EE:FF".into()),
            false,
            true,
            8_500,
            &mut engine,
            8.5,
        );
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), 8.6);
        assert!(subsys.is_carplay_backgrounded());
        subsys.outbox_directives.clear();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            9_500,
            &mut engine,
            9.5,
        );
        assert_eq!(engine.frame().screen, Screen::Settings);
        assert!(engine.frame().carplay_live);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
    }

    #[test]
    fn greenlight_73_borrow_unborrow_preserves_native_screen_and_background_intent() {
        use greenlight_carplay::{SpeechMode, SpeechState};

        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Connect -> back out -> switch to FM Radio
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        subsys.return_from_carplay(2_000, &mut engine, 2.0);
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), 2.1);
        subsys.sync_local_screen_owner(Screen::Fm, 2_100, &mut engine, 2.1);
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.is_carplay_backgrounded());
        subsys.outbox_directives.clear();

        // 1. Siri transiently BORROWS Screen -> honors Borrow without clearing background intent
        //    and without stopping native USB audio permanently.
        let mut siri_borrow = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        siri_borrow.speech = Some(SpeechState {
            entity: Entity::Controller,
            mode: SpeechMode::Speaking,
        });
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: siri_borrow,
            },
            3_000,
            &mut engine,
            3.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert!(subsys.is_carplay_backgrounded());
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // 2. Siri UNBORROWS Screen -> restores exact pre-borrow screen (Screen::Fm), keeping
        //    CarPlay backgrounded!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            4_000,
            &mut engine,
            4.0,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(subsys.is_carplay_backgrounded());

        // 3. Incoming Phone Call borrows Screen, then session drops mid-call -> restores Screen::Fm
        //    and subsequent reconnect still does NOT steal focus!
        let mut call_borrow = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        call_borrow.phone_call = Some(Entity::Controller);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: call_borrow,
            },
            5_000,
            &mut engine,
            5.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            5_500,
            &mut engine,
            5.5,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.is_carplay_backgrounded());

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            6_000,
            &mut engine,
            6.0,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.modes.carplay_connected());
    }

    #[test]
    fn greenlight_73_distinct_device_or_explicit_connect_rearms_foreground_focus() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Driver iPhone connects, user backs out to Settings
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        subsys.return_from_carplay(2_000, &mut engine, 2.0);
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), 2.1);
        subsys.sync_local_screen_owner(Screen::Settings, 2_100, &mut engine, 2.1);
        assert!(subsys.is_carplay_backgrounded());

        // 2. Driver iPhone disconnects and a distinct device ("Passenger iPhone") connects ->
        //    re-arms foreground focus, holds Settings crisp until first IDR, then sweeps into CarPlay!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_000,
            &mut engine,
            3.0,
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Passenger iPhone".into()),
                wireless: true,
            },
            3_500,
            &mut engine,
            3.5,
        );
        assert!(!subsys.is_carplay_backgrounded());
        assert!(subsys.is_pending_carplay_foreground());
        assert_eq!(engine.frame().screen, Screen::Settings);
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 3.7);
        assert!(subsys.on_video_stream_live(true, 3_700, &mut engine, 3.7));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        // 3. Back out & disconnect Passenger iPhone, then explicitly request connecting it ->
        //    re-arms foreground focus so arrival enters CarPlay cleanly once first IDR arrives!
        subsys.on_disconnect_carplay_session(None, false, true, 4_000, &mut engine, 4.0);
        assert!(subsys.is_carplay_backgrounded());
        subsys.on_explicit_carplay_connect_requested();
        assert!(!subsys.is_carplay_backgrounded());
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Passenger iPhone".into()),
                wireless: true,
            },
            4_500,
            &mut engine,
            4.5,
        );
        assert!(subsys.is_pending_carplay_foreground());
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 4.7);
        assert!(subsys.on_video_stream_live(true, 4_700, &mut engine, 4.7));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
    }

    #[test]
    fn greenlight_73_reverse_gear_never_interrupted_and_preserves_background_intent() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Connect -> back out -> FM Radio
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        subsys.return_from_carplay(2_000, &mut engine, 2.0);
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), 2.1);
        subsys.sync_local_screen_owner(Screen::Fm, 2_100, &mut engine, 2.1);
        subsys.outbox_continuity.clear();

        // Engage Reverse while CarPlay is backgrounded -> no CarPlay Borrow needed
        subsys.on_reverse_changed(true, 3_000, &mut engine, 3.0);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        assert!(subsys.outbox_continuity.is_empty());

        // CarPlay drops + reconnects + sends ModesChanged(Controller) during Reverse ->
        // MUST stay on Reverse!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_200,
            &mut engine,
            3.2,
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_400,
            &mut engine,
            3.4,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            3_450,
            &mut engine,
            3.45,
        );
        assert_eq!(engine.frame().screen, Screen::Reverse);

        // Disengage Reverse -> restores FM Radio cleanly (NOT CarPlay!) and flushes deferred
        // `Take(Accessory)` so `cprxd` stays synchronized after the Reverse-window reconnect (P2-1).
        subsys.outbox_continuity.clear();
        subsys.on_reverse_changed(false, 4_000, &mut engine, 4.0);
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert!(subsys.is_carplay_backgrounded());
        assert!(subsys.modes.carplay_connected());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
        )));
    }

    #[test]
    fn greenlight_73_active_session_resumes_on_drop_and_pre_connect_native_screen_stays() {
        // Part A: User IS actively in CarPlay (never backed out) -> brief drop falls back to Home
        //         -> reconnect seamlessly resumes CarPlay once first IDR binds!
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_carplay_backgrounded());

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_000,
            &mut engine,
            2.0,
        );
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(!subsys.is_carplay_backgrounded());

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_500,
            &mut engine,
            2.5,
        );
        assert!(subsys.is_pending_carplay_foreground());
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 2.7);
        assert!(subsys.on_video_stream_live(true, 2_700, &mut engine, 2.7));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        // Part B: Fresh boot where user already opened Settings before CarPlay ever arrives ->
        //         SessionState(true) + handshake ModesChanged(Controller) stay in background!
        let mut engine2 = KodoEngine::new_live();
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine2.handle_input(KodoInput::GoScreen(Screen::Settings), 0.5);
        engine2.disarm_boot_auto_launch();

        subsys2.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_000,
            &mut engine2,
            3.0,
        );
        subsys2.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            3_050,
            &mut engine2,
            3.05,
        );
        assert_eq!(engine2.frame().screen, Screen::Settings);
        assert!(subsys2.modes.carplay_connected());
        assert!(engine2.frame().carplay_live);
        assert!(subsys2.is_carplay_backgrounded());
        assert!(
            !subsys2
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
    }

    #[test]
    fn greenlight_73_p1_1_back_out_during_active_call_keeps_native_routing_and_blocks_steal() {
        use greenlight_carplay::{SpeechMode, SpeechState};

        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Connect CarPlay and enter an active Phone Call (inserts BorrowReason::PhoneCall
        //    on ModeArbitrator's screen slot).
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        let mut call_snap = mode_snapshot(Entity::Controller, Entity::Controller, true);
        call_snap.phone_call = Some(Entity::Controller);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: call_snap,
            },
            1_500,
            &mut engine,
            1.5,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert_eq!(subsys.modes.phone_call_owner(), Some(Entity::Controller));

        // 2. User explicitly backs out of CarPlay during the ongoing call (Kodo shows top-bar
        //    emerald mid-call timer on native UI) -> modes.screen_owner() MUST become Accessory!
        subsys.handle_button(CarKey::Favorites, true, 2_000, &mut engine, 2.0);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(
            subsys.modes.screen_owner(),
            Entity::Accessory,
            "backing out during active call must clear Controller PhoneCall screen borrow"
        );
        assert_eq!(
            subsys.modes.phone_call_owner(),
            Some(Entity::Controller),
            "phone call domain state remains active for mid-call timer"
        );

        // Navigate to FM Radio and verify Commander Home routes natively (never CarPlayHidHome!)
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), 2.1);
        subsys.sync_local_screen_owner(Screen::Fm, 2_100, &mut engine, 2.1);
        subsys.outbox_directives.clear();
        subsys.handle_button(CarKey::Home, true, 2_200, &mut engine, 2.2);
        subsys.handle_button(CarKey::Home, false, 2_300, &mut engine, 2.3);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::CarPlayHidHome { pressed: true }),
            "Home press on native UI during active call must NOT leak AcHomePulse to CarPlay"
        );
        assert_eq!(engine.frame().screen, Screen::Home);

        // Move back to FM and verify replayed ModesChanged snapshots for the SAME ongoing call
        // (both screen_borrowed=false and screen_borrowed=true) do NOT steal focus!
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), 2.4);
        subsys.sync_local_screen_owner(Screen::Fm, 2_400, &mut engine, 2.4);
        for (ts_ms, borrowed) in [(2_450_u64, false), (3_000_u64, true)] {
            let mut replay = mode_snapshot(Entity::Controller, Entity::Controller, borrowed);
            replay.phone_call = Some(Entity::Controller);
            subsys.on_continuity_event(
                ContinuityEvent::ModesChanged { snapshot: replay },
                ts_ms,
                &mut engine,
                ts_ms as f64 / 1000.0,
            );
            assert_eq!(
                engine.frame().screen,
                Screen::Fm,
                "ongoing backed-out call replay (borrowed={borrowed}) must not steal focus"
            );
            assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        }

        // 3. A FRESH Siri activation while backed out during the call IS honored transiently,
        //    and ending Siri restores Screen::Fm without re-stealing for the ongoing call!
        let mut siri_snap = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        siri_snap.phone_call = Some(Entity::Controller);
        siri_snap.speech = Some(SpeechState {
            entity: Entity::Controller,
            mode: SpeechMode::Speaking,
        });
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: siri_snap,
            },
            3_500,
            &mut engine,
            3.5,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        let mut siri_end = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        siri_end.phone_call = Some(Entity::Controller);
        siri_end.speech = None;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: siri_end },
            4_000,
            &mut engine,
            4.0,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        // 4. Call finally ends -> a brand-new incoming call later DOES borrow Screen cleanly,
        //    and restores Screen::Fm on Unborrow.
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            4_500,
            &mut engine,
            4.5,
        );
        let mut new_call = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        new_call.phone_call = Some(Entity::Controller);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: new_call },
            5_000,
            &mut engine,
            5.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            5_500,
            &mut engine,
            5.5,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
    }

    #[test]
    fn greenlight_73_p1_2_fresh_boot_home_knob_device_horizon_and_sleep_never_hijacked() {
        use greenlight_kodo::state::PairedDeviceUi;

        // (a) Fresh boot -> driver rotates Commander knob on Home to Stop 1 (FM tile, disarms
        //     boot_auto_launch_armed) -> CarPlay connects quietly in background with zero hijack!
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine.handle_input(KodoInput::CommanderRotate(1), 0.5);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert_eq!(engine.frame().home_idx, 1);
        assert!(!engine.frame().boot_auto_launch_armed);

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            1_050,
            &mut engine,
            1.05,
        );
        assert_eq!(engine.frame().screen, Screen::Home);
        assert_eq!(engine.frame().home_idx, 1);
        assert!(engine.frame().carplay_live);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio),
            "fresh-boot CarPlay arrival while browsing Home carousel must not stop native audio"
        );

        // (b) Fresh boot -> driver opens Home Spatial Device Horizon -> CarPlay connects quietly
        //     without closing Device Horizon or hijacking focus!
        let mut engine2 = KodoEngine::new_live();
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine2.set_paired_devices(&[
            PairedDeviceUi::new("Driver iPhone", true, false),
            PairedDeviceUi::new("Passenger iPhone", false, false),
        ]);
        engine2.handle_input(KodoInput::KeyPress(HardKey::Down), 0.5);
        assert!(engine2.frame().device_horizon_open);
        assert!(!engine2.frame().boot_auto_launch_armed);

        subsys2.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine2,
            1.0,
        );
        assert_eq!(engine2.frame().screen, Screen::Home);
        assert!(engine2.frame().device_horizon_open);
        assert!(engine2.frame().carplay_live);
        assert!(
            !subsys2
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // (c) Fresh boot in Stealth-Dark sleep (!awake) -> CarPlay connects quietly without
        //     waking or stealing screen!
        let mut engine3 = KodoEngine::new_live();
        let mut subsys3 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine3.handle_input(KodoInput::WakeSleep { awake: false }, 0.5);
        assert!(!engine3.frame().awake);

        subsys3.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine3,
            1.0,
        );
        assert_eq!(engine3.frame().screen, Screen::Home);
        assert!(!engine3.frame().awake);
        assert!(engine3.frame().carplay_live);
        assert!(
            !subsys3
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // (d) Active CarPlay drops involuntarily -> falls back to Home Stop 0 -> BEFORE reconnect,
        //     driver rotates knob to Stop 1 (FM) -> reconnect respects navigation (no focus steal)!
        let mut engine4 = KodoEngine::new_live();
        let mut subsys4 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        engine4.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys4.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine4,
            1.0,
        );
        assert_eq!(engine4.frame().screen, Screen::CarPlay);
        subsys4.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_000,
            &mut engine4,
            2.0,
        );
        assert_eq!(engine4.frame().screen, Screen::Home);
        engine4.handle_input(KodoInput::CommanderRotate(1), 2.1);
        assert_eq!(engine4.frame().home_idx, 1);
        subsys4.outbox_directives.clear();

        subsys4.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_500,
            &mut engine4,
            2.5,
        );
        assert_eq!(engine4.frame().screen, Screen::Home);
        assert_eq!(engine4.frame().home_idx, 1);
        assert!(subsys4.is_carplay_backgrounded());
        assert!(
            !subsys4
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );
    }

    #[test]
    fn usb_os_modal_over_carplay_routes_commander_to_kodo_and_preserves_carplay_audio() {
        let mut engine = KodoEngine::new_live();
        engine.set_system_lifecycle(greenlight_kodo::state::SystemLifecycleUiState::default());
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Bring up active CarPlay foreground session + audio.
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        // Insert USB OS bundle while parked on CarPlay -> modal opens WITHOUT stealing CarPlay screen/audio!
        let bundle =
            greenlight_kodo::state::UsbOsBundleUi::new("Greenlight", "2.1.0", "fp-cp-usb", true);
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();
        engine.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), 1.5);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(engine.frame().confirm_active.is_some());
        assert!(subsys.outbox_continuity.is_empty());

        // Commander Home/Back/Push/Right MUST route directly to Kodo (NOT CarPlay AcHomePulse!).
        subsys.handle_button(CarKey::CommanderRight, true, 1_600, &mut engine, 1.6);
        subsys.handle_button(CarKey::Home, true, 1_700, &mut engine, 1.7);
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Right))
        );
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Home))
        );
        assert!(
            !subsys
                .outbox_directives
                .iter()
                .any(|d| matches!(d, DaemonDirective::CarPlayHidHome { .. }))
        );
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
    }

    #[test]
    fn pair_coex_1_defers_wifi_priority_during_pairing_and_flushes_on_close() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Enter BT pairing -> RadioPriority(true) MUST stay blocked (`PAIR_COEX_1`)!
        subsys.on_set_pairing_mode(true);
        subsys.outbox_hal.clear();
        subsys.outbox_continuity.clear();

        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert!(
            subsys.outbox_hal.is_empty(),
            "RadioPriority(true) MUST NOT emit SetRadioCoex(true) while BT pairing is active"
        );

        // 2. If RadioPriority(false) arrives before pairing ends, deferred latch clears cleanly.
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: false,
            },
            1_100,
            &mut engine,
            1.1,
        );
        assert_eq!(
            subsys.outbox_hal.drain(..).collect::<Vec<_>>(),
            vec![HalCommand::SetRadioCoex {
                wifi_priority: false,
            }]
        );
        subsys.on_set_pairing_mode(false);
        assert!(
            subsys.outbox_hal.is_empty(),
            "closing pairing after RadioPriority(false) must not spuriously emit wifi_priority=true"
        );

        // 3. Race case: cprxd WifiCredentialsSent -> RadioPriority(true) arrives right before
        //    pairing closes -> stays suppressed during pairing, then flushes IMMEDIATELY when
        //    on_set_pairing_mode(false) runs!
        subsys.on_set_pairing_mode(true);
        subsys.outbox_hal.clear();
        subsys.outbox_continuity.clear();
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            2_000,
            &mut engine,
            2.0,
        );
        assert!(subsys.outbox_hal.is_empty());

        subsys.on_set_pairing_mode(false);
        assert_eq!(
            subsys.outbox_hal.drain(..).collect::<Vec<_>>(),
            vec![HalCommand::SetRadioCoex {
                wifi_priority: true,
            }],
            "closing pairing must immediately flush deferred SetRadioCoex(wifi_priority=true)"
        );
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![ContinuityCommand::SetPairingMode { active: false }]
        );

        // 4. Continuity disconnect clears any pending deferred latch.
        subsys.on_set_pairing_mode(true);
        subsys.outbox_hal.clear();
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            3_000,
            &mut engine,
            3.0,
        );
        subsys.on_continuity_disconnected(3_100, &mut engine, 3.1);
        subsys.outbox_hal.clear();
        subsys.on_set_pairing_mode(false);
        assert!(subsys.outbox_hal.is_empty());
    }

    #[test]
    fn walkup3_hold_home_on_greenlight_home_enters_and_stays_in_carplay_and_hold_returns_home() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. CarPlay connects live in foreground, then user backs out to Greenlight Home.
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alex's iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground { .. }
        ));

        // Hold Home inside CarPlay for 600 ms -> cleanly exits to Greenlight Home (Backgrounded).
        subsys.outbox_directives.clear();
        subsys.handle_button(CarKey::Home, true, 2_000, &mut engine, 2.0);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Home)),
            "Home key-down in CarPlay must not leak ForwardToKodo(Home)"
        );
        subsys.tick(2_600, &mut engine, 2.6);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Backgrounded { .. }
        ));
        subsys.handle_button(CarKey::Home, false, 2_800, &mut engine, 2.8);
        assert_eq!(engine.frame().screen, Screen::Home);

        // 2. Walk-Up #3 bug repro: HOLD Home on Greenlight Home with background CarPlay!
        //    - Key-down at t=4000 MUST NOT leak HardKey::Home to Kodo (which used to jump into
        //      CarPlay at t=0 so ButtonRouter::tick(600) bounced back to Home!).
        //    - Tick at t=4600 MUST enter CarPlay smoothly and STAY in CarPlay!
        //    - Release at t=4900 MUST keep Screen::CarPlay!
        subsys.outbox_directives.clear();
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Home, true, 4_000, &mut engine, 4.0);
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Home)),
            "Home key-down on Greenlight Home must be owned exclusively by ButtonRouter"
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Home,
            "Home key-down must wait for hold/release rather than jumping prematurely"
        );

        subsys.tick(4_600, &mut engine, 4.6);
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "Holding Home on Greenlight Home for 600 ms must focus background CarPlay"
        );
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground { entering_until_ms } if entering_until_ms == 4_600 + CARPLAY_FOCUS_GRACE_MS
        ));

        subsys.handle_button(CarKey::Home, false, 4_900, &mut engine, 4.9);
        subsys.tick(5_100, &mut engine, 5.1);
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "Releasing Home after 600 ms hold MUST STAY in CarPlay (zero ~1 s bounceback!)"
        );

        // 3. Stale pre-ACK ModesChanged(Accessory) arriving at +900 ms (within 1500 ms grace)
        //    MUST NOT bounce CarPlay back to Home!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            5_500,
            &mut engine,
            5.5,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "stale pre-ACK ModesChanged(Accessory) within 1500 ms grace must not bounce back"
        );

        // 4. ModesChanged confirming permanent Controller clears grace immediately so a subsequent
        //    Mazda OEM Return icon (Accessory) responds right away!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            5_600,
            &mut engine,
            5.6,
        );
        assert_eq!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground {
                entering_until_ms: 0
            }
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Accessory, Entity::Accessory, false),
            },
            5_700,
            &mut engine,
            5.7,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Home,
            "OEM Return icon must exit CarPlay immediately once Controller ACK cleared grace"
        );
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Backgrounded { .. }
        ));
    }

    #[test]
    fn walkup3_oem_icons_fallback_atomic_0644_nofollow_and_immediate_connect_push() {
        let base =
            std::env::temp_dir().join(format!("gl-walkup3-oem-icons-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(&base).unwrap();

        // 1. Missing disk paths -> materializes embedded 120/180/256 PNGs atomically with 0755/0644!
        let missing = base.join("does-not-exist");
        let fallback = base.join("greenlight-oem-icons");
        let (set, dir, source) =
            load_oem_icons_with_search(None, &[missing.as_path()], &fallback).unwrap();
        assert_eq!(source, "embedded");
        assert_eq!(dir, fallback);
        assert_eq!(set.get(120).unwrap().width_px, 120);
        assert_eq!(set.get(180).unwrap().width_px, 180);
        assert_eq!(set.get(256).unwrap().width_px, 256);
        let embedded_total: usize = EMBEDDED_OEM_ICONS.iter().map(|(_, b)| b.len()).sum();
        assert!(
            embedded_total <= greenlight_carplay::MAX_OEM_ICON_TOTAL_IW10_BYTES,
            "embedded OEM PNG total ({embedded_total} B) must stay <= {} B IPv6+HAP IW10 ceiling",
            greenlight_carplay::MAX_OEM_ICON_TOTAL_IW10_BYTES
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                fs::metadata(&fallback).unwrap().permissions().mode() & 0o777,
                0o755
            );
            for fname in [
                "carplay-mazda-oem-120.png",
                "carplay-mazda-oem-180.png",
                "carplay-mazda-oem-256.png",
            ] {
                let p = fallback.join(fname);
                assert_eq!(
                    fs::metadata(&p).unwrap().permissions().mode() & 0o777,
                    0o644
                );
            }
        }

        // 2. Symlink refusal (`O_NOFOLLOW` / symlink_metadata): refuses symlink dir AND symlink file!
        #[cfg(unix)]
        {
            let real_dir = base.join("real-target");
            fs::create_dir_all(&real_dir).unwrap();
            let sym_dir = base.join("sym-dir");
            std::os::unix::fs::symlink(&real_dir, &sym_dir).unwrap();
            assert!(
                materialize_embedded_oem_icons(&sym_dir).is_err(),
                "must refuse symlink oem icon directory"
            );

            let file_sym_dir = base.join("file-sym-dir");
            fs::create_dir_all(&file_sym_dir).unwrap();
            std::os::unix::fs::symlink(
                fallback.join("carplay-mazda-oem-120.png"),
                file_sym_dir.join("carplay-mazda-oem-120.png"),
            )
            .unwrap();
            assert!(
                materialize_embedded_oem_icons(&file_sym_dir).is_err(),
                "must refuse symlink oem icon file"
            );
        }

        // 3. Explicit env dir overrides disk & embedded cleanly!
        let (env_set, env_dir, env_src) =
            load_oem_icons_with_search(Some(&fallback), &[missing.as_path()], &base.join("unused"))
                .unwrap();
        assert_eq!(env_src, "env");
        assert_eq!(env_dir, fallback);
        assert_eq!(env_set.icons.len(), 3);

        // 4. `on_continuity_connected()` pushes `SetOemIcons` IMMEDIATELY before any Hello/SessionState!
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), Some(set.clone()));
        subsys.on_continuity_connected();
        let cmds: Vec<ContinuityCommand> = subsys.outbox_continuity.drain(..).collect();
        assert!(
            cmds.iter().any(|c| matches!(
                c,
                ContinuityCommand::SetOemIcons { icons, .. }
                    if icons.len() == 3 && icons.iter().all(|i| i.path.is_some())
            )),
            "on_continuity_connected() must immediately push SetOemIcons with on-disk paths: {cmds:?}"
        );

        // 4. Deferred `set_oem_icons` after `on_continuity_connected` pushes `SetOemIcons` immediately!
        let mut deferred = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        deferred.on_continuity_connected();
        assert!(
            !deferred
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::SetOemIcons { .. })),
            "before background OEM icon load completes, no SetOemIcons is queued yet"
        );
        deferred.set_oem_icons(Some(set.clone()));
        assert!(
            deferred.outbox_continuity.iter().any(
                |c| matches!(c, ContinuityCommand::SetOemIcons { icons, .. } if icons.len() == 3)
            ),
            "set_oem_icons after continuity connect must immediately enqueue SetOemIcons"
        );

        // 5. ConnectSession / Cancel connect wire commands (zero HalCommand::BtConnect / BtCancelPairing!)
        let mut eng = KodoEngine::new_live();
        deferred.outbox_continuity.clear();
        deferred.outbox_hal.clear();
        deferred.on_connect_carplay_session(
            Some("02:00:00:00:00:01".into()),
            Some("Phone A".into()),
            None,
            false,
            1_000,
            &mut eng,
            1.0,
        );
        assert_eq!(
            deferred.outbox_continuity.pop_front(),
            Some(ContinuityCommand::ConnectSession {
                bt_mac: Some("02:00:00:00:00:01".into()),
            })
        );
        assert!(
            deferred.outbox_hal.is_empty(),
            "ConnectPairedDevice must route through cprxd ConnectSession, not race mzdd BtConnect"
        );

        deferred.on_cancel_carplay_connect_session(Some("02:00:00:00:00:01".into()), false);
        assert_eq!(
            deferred.outbox_continuity.pop_front(),
            Some(ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: Some("02:00:00:00:00:01".into()),
            })
        );
        assert!(
            !deferred
                .outbox_hal
                .iter()
                .any(|c| matches!(c, HalCommand::BtCancelPairing)),
            "CancelBtConnect must never emit BtCancelPairing"
        );

        // 6. P1-1: 2-phone hot-swap while Phone A is live MUST emit DisconnectSession STRICTLY
        //    BEFORE ConnectSession { bt_mac: Some(MAC_B) } in FIFO order, and preserve Phone B's
        //    explicit_connect focus + Kodo connecting state!
        eng.set_paired_devices(&[
            greenlight_kodo::state::PairedDeviceUi::new("Phone A", true, false),
            greenlight_kodo::state::PairedDeviceUi::new("Phone B", false, false),
        ]);
        deferred.on_carplay_connected(true, 2_000, &mut eng, 2.0);
        assert!(deferred.modes.carplay_connected());
        // Canceling Phone B while Phone A is STILL live MUST NOT emit DisconnectSession or kill Phone A!
        deferred.outbox_continuity.clear();
        deferred.on_cancel_carplay_connect_session(Some("02:00:00:00:00:02".into()), true);
        assert!(
            deferred.outbox_continuity.is_empty(),
            "CancelBtConnect while live CarPlay is active must never send DisconnectSession"
        );
        assert!(deferred.modes.carplay_connected());

        // Switching from live Phone A -> Phone B: Kodo marks Phone B connecting first, then
        // supervisor calls on_connect_carplay_session which tears down Phone A first and sends
        // DisconnectSession(MAC_A) strictly before ConnectSession(MAC_B)!
        eng.set_paired_devices(&[
            greenlight_kodo::state::PairedDeviceUi::new("Phone A", true, false),
            greenlight_kodo::state::PairedDeviceUi::new("Phone B", false, true),
        ]);
        deferred.outbox_continuity.clear();
        deferred.on_connect_carplay_session(
            Some("02:00:00:00:00:02".into()),
            Some("Phone B".into()),
            Some("02:00:00:00:00:01".into()),
            true,
            2_500,
            &mut eng,
            2.5,
        );
        let fifo: Vec<_> = deferred.outbox_continuity.drain(..).collect();
        assert_eq!(
            fifo,
            vec![
                ContinuityCommand::DisconnectSession {
                    clear_bt_last: false,
                    bt_mac: Some("02:00:00:00:00:01".into()),
                },
                ContinuityCommand::ConnectSession {
                    bt_mac: Some("02:00:00:00:00:02".into()),
                },
            ],
            "2-phone hot-swap must send DisconnectSession strictly before ConnectSession"
        );
        assert!(
            matches!(
                deferred.carplay_focus(),
                CarPlayFocus::Disconnected {
                    user_backgrounded: false,
                    explicit_connect: true,
                    ..
                }
            ),
            "2-phone hot-swap must leave explicit_connect=true and user_backgrounded=false"
        );
        assert!(
            eng.is_device_carplay_connecting(1),
            "2-phone hot-swap teardown must preserve Phone B connecting state in Kodo"
        );
        assert_eq!(
            eng.frame().carplay_device_name.as_str(),
            "Phone B",
            "2-phone hot-swap teardown must surface Phone B as active connecting target on Home"
        );

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn wave8_stateful_long_press_home_and_short_press_home_rules() {
        use greenlight_kodo::state::{
            HOME_STOP_CARPLAY, HOME_STOP_MAPS, HOME_STOP_SETTINGS, SettingCategoryId, SettingsZone,
        };

        let mut eng = KodoEngine::new_live();
        eng.step(0.5, 0.5);
        eng.step(0.5, 1.0);
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Boot auto-launch into CarPlay -> long-press Home falls back cleanly to Home Stop 0.
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alex's iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut eng,
            1.0,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        subsys.handle_button(CarKey::Home, true, 2_000, &mut eng, 2.0);
        subsys.tick(2_650, &mut eng, 2.65);
        subsys.handle_button(CarKey::Home, false, 2_700, &mut eng, 2.7);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        // 2. Navigate deep into Settings -> Display -> Pane -> Row 2, then long-press Home into
        //    CarPlay and long-press Home back: MUST restore exact Settings subpage/row verbatim!
        eng.handle_input(KodoInput::GoScreen(Screen::Settings), 3.0);
        eng.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
            3.01,
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::Down), 3.02);
        eng.handle_input(KodoInput::CommanderRotate(2), 3.03);
        let saved_cat = eng.frame().set_cat_idx;
        assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
        assert_eq!(eng.frame().set_row_idx, 2);

        subsys.handle_button(CarKey::Home, true, 4_000, &mut eng, 4.0);
        subsys.tick(4_650, &mut eng, 4.65);
        subsys.handle_button(CarKey::Home, false, 4_700, &mut eng, 4.7);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

        // Long-press Home inside CarPlay -> returns verbatim to Settings -> Display -> Pane -> Row 2
        // with ZERO duplicate `KodoAction::ReturnFromCarPlay` and strictly 1 `ChangeModes` command!
        let _ = eng.drain_actions().count();
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Home, true, 5_000, &mut eng, 5.0);
        subsys.tick(5_650, &mut eng, 5.65);
        subsys.handle_button(CarKey::Home, false, 5_700, &mut eng, 5.7);
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(eng.frame().set_cat_idx, saved_cat);
        assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
        assert_eq!(eng.frame().set_row_idx, 2);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
        assert_eq!(
            eng.drain_actions().count(),
            0,
            "ToggleReturnToNative must NOT push duplicate KodoAction::ReturnFromCarPlay"
        );
        let change_modes_count = subsys
            .outbox_continuity
            .iter()
            .filter(|c| matches!(c, ContinuityCommand::ChangeModes { .. }))
            .count();
        assert_eq!(
            change_modes_count, 1,
            "ToggleReturnToNative must emit strictly 1 ChangeModes command (got {change_modes_count})"
        );

        // 3. Short-press Home from Settings -> Home Stop 3 (Settings).
        subsys.handle_button(CarKey::Home, true, 6_000, &mut eng, 6.0);
        subsys.handle_button(CarKey::Home, false, 6_100, &mut eng, 6.1);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_SETTINGS);

        // 4. Short-press Home on Home Stop 3 (Settings) while CarPlay is live -> glides calmly
        //    to Home Stop 0 WITHOUT entering CarPlay!
        subsys.handle_button(CarKey::Home, true, 6_500, &mut eng, 6.5);
        subsys.handle_button(CarKey::Home, false, 6_600, &mut eng, 6.6);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        // 5. Short-press Home on Home Stop 0 (or Stop 2 Maps) while CarPlay is live -> jumps
        //    straight into CarPlay AND claims Controller screen ownership (zero focus fight!).
        eng.handle_input(KodoInput::CommanderRotate(2), 7.0);
        assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);
        subsys.handle_button(CarKey::Home, true, 7_100, &mut eng, 7.1);
        subsys.handle_button(CarKey::Home, false, 7_200, &mut eng, 7.2);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(
            subsys.modes.screen_owner(),
            Entity::Controller,
            "short-press Home -> CarPlay must sync Controller screen ownership cleanly"
        );

        // Long-press Home again returns verbatim to Home Stop 2 (Maps)!
        subsys.handle_button(CarKey::Home, true, 8_000, &mut eng, 8.0);
        subsys.tick(8_650, &mut eng, 8.65);
        subsys.handle_button(CarKey::Home, false, 8_700, &mut eng, 8.7);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);
    }

    #[test]
    fn wave10_targeted_explicit_connect_blocks_old_phone_hijack_and_foregrounds_target() {
        let mut eng = KodoEngine::new_live();
        eng.begin_cold_boot_reveal();
        for i in 1..=60 {
            eng.step(1.0 / 60.0, i as f64 / 60.0);
        }
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Phone A ("Alexander’s iPhone") connects live in foreground.
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander\u{2019}s iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut eng,
            1.0,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 2. User backs out to Home and taps Connect on Phone B ("iPhone").
        subsys.return_from_carplay(1_500, &mut eng, 1.5);
        assert_eq!(eng.frame().screen, Screen::Home);
        subsys.outbox_continuity.clear();
        subsys.on_connect_carplay_session(
            Some("02:00:00:00:00:5E".into()),
            Some("iPhone".into()),
            Some("02:00:00:00:00:17".into()),
            true,
            2_000,
            &mut eng,
            2.0,
        );
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![
                ContinuityCommand::DisconnectSession {
                    clear_bt_last: false,
                    bt_mac: Some("02:00:00:00:00:17".into()),
                },
                ContinuityCommand::ConnectSession {
                    bt_mac: Some("02:00:00:00:00:5E".into()),
                },
            ]
        );

        // 3. Old Phone A bounces back over mDNS -> MUST stay backgrounded (NEVER steal focus!)
        //    and keep explicit_connect armed for Phone B!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander's iPhone".into()),
                wireless: true,
            },
            2_300,
            &mut eng,
            2.3,
        );
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_carplay_backgrounded());
        assert_eq!(subsys.modes.screen_owner(), Entity::Accessory);

        // 4. Target Phone B ("iPhone") connects -> arms pending foreground until first IDR, then
        //    sweeps unbroken into CarPlay!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone".into()),
                wireless: true,
            },
            3_200,
            &mut eng,
            3.2,
        );
        assert!(subsys.is_pending_carplay_foreground());
        assert_eq!(eng.frame().screen, Screen::Home);
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 3.4);
        assert!(subsys.on_video_stream_live(true, 3_400, &mut eng, 3.4));
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
    }

    #[test]
    fn wave11b_gnss_fix_forwards_to_carplay_only_when_valid_and_streaming_and_updates_maps() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        let valid_obs = GnssFixObservation {
            observed_mono_ms: 42_500,
            utc_ms: Some(1_775_845_797_000),
            fix_quality: MzdGnssFixQuality::Gps,
            satellites: 9,
            lat_e7: Some(430_730_510),
            lon_e7: Some(-894_012_300),
            alt_mm: Some(265_400),
            geoid_sep_mm: Some(-34_200),
            speed_cm_s: Some(1_250), // 12.5 m/s = 45.0 km/h
            heading_mdeg: Some(180_250),
            hdop_e2: Some(95),
            nmea_sentences: vec![
                // Valid checksum-verified $GPGGA and $GPRMC (no \r\n, matching mzd-protocol wire)
                greenlight_carplay::format_nmea_sentence(
                    "GPGGA,182957.00,4304.3831,N,08924.0738,W,1,09,0.95,265.4,M,-34.2,M,,",
                )
                .trim_end()
                .to_owned(),
                greenlight_carplay::format_nmea_sentence(
                    "GPRMC,182957.00,A,4304.3831,N,08924.0738,W,24.30,180.25,100426,,,A",
                )
                .trim_end()
                .to_owned(),
                greenlight_carplay::format_nmea_sentence("GPVTG,180.25,T,,M,24.30,N,45.00,K,A")
                    .trim_end()
                    .to_owned(),
            ],
        };

        // 1. Indoor antenna-open invalid fix (fix_quality == Invalid): MUST NOT emit SendLocation
        //    even if iOS has LocationControl { active: true }, and MUST NOT spam MapGpsLost!
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: true,
                mask: NmeaSentenceMask::iap2_standard(),
            },
            1_000,
            &mut eng,
            1.0,
        );
        let invalid_obs = GnssFixObservation::default();
        assert_eq!(
            subsys.on_gnss_fix(&invalid_obs, 1_100),
            GnssMapsAction::None
        );
        assert!(
            subsys.outbox_continuity.is_empty(),
            "invalid indoor GNSS fix (fix_quality == 0) must never emit SendLocation"
        );

        // 2. Valid fix with LocationControl { active: false }: updates Maps only, zero SendLocation!
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: false,
                mask: NmeaSentenceMask::iap2_standard(),
            },
            1_200,
            &mut eng,
            1.2,
        );
        match subsys.on_gnss_fix(&valid_obs, 1_300) {
            GnssMapsAction::Fix {
                lat_deg,
                lon_deg,
                heading_deg,
                speed_mps,
                ..
            } => {
                assert!((lat_deg - 43.073_051).abs() < 1e-6);
                assert!((lon_deg + 89.401_230).abs() < 1e-6);
                assert!((heading_deg - 180.25).abs() < 1e-2);
                assert!((speed_mps - 12.5).abs() < 1e-2);
            }
            other => panic!("expected GnssMapsAction::Fix, got {other:?}"),
        }
        assert!(
            subsys.outbox_continuity.is_empty(),
            "LocationControl active=false must not emit SendLocation"
        );

        // 3. Valid fix with LocationControl { active: true, mask: iap2_standard (GGA+RMC+HDT) }:
        //    forwards verified raw $GPGGA + $GPRMC (with \r\n), filters out unrequested $GPVTG,
        //    and synthesizes $GPHDT from valid heading_mdeg!
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: true,
                mask: NmeaSentenceMask::iap2_standard(),
            },
            1_400,
            &mut eng,
            1.4,
        );
        let _ = subsys.on_gnss_fix(&valid_obs, 1_500);
        let cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(cmds.len(), 1);
        match &cmds[0] {
            ContinuityCommand::SendLocation {
                fix,
                nmea_sentences,
            } => {
                assert_eq!(fix.fix_quality, CarPlayGnssFixQuality::GpsFix);
                assert_eq!(fix.satellites, 9);
                assert_eq!(fix.timestamp_utc_ms, 1_775_845_797_000);
                assert!((fix.speed_kph - 45.0).abs() < 0.05);
                assert_eq!(nmea_sentences.len(), 3, "expected [GPGGA, GPRMC, GPHDT]");
                assert!(nmea_sentences[0].starts_with("$GPGGA,"));
                assert!(nmea_sentences[1].starts_with("$GPRMC,"));
                assert!(
                    nmea_sentences[2].starts_with("$GPHDT,180.3,T*"),
                    "unexpected HDT: {}",
                    nmea_sentences[2]
                );
                for s in nmea_sentences {
                    assert!(s.ends_with("\r\n"), "canonical CRLF expected: {s:?}");
                    assert!(verify_nmea_sentence(s), "checksum must verify: {s:?}");
                }
            }
            other => panic!("expected SendLocation, got {other:?}"),
        }

        // 4. Multi-constellation $GNGGA/$GNRMC accepted; unsupported $GLGGA/corrupt checksum/void
        //    sentences rejected cleanly with safe fallback; missing heading suppresses synthetic $GPHDT!
        let mut gn_obs = valid_obs.clone();
        gn_obs.heading_mdeg = None;
        gn_obs.nmea_sentences = vec![
            greenlight_carplay::format_nmea_sentence(
                "GNGGA,182958.00,4304.3831,N,08924.0738,W,2,11,0.90,265.4,M,-34.2,M,,",
            )
            .trim_end()
            .to_owned(),
            "$GPRMC,182958.00,V,4304.3831,N,08924.0738,W,0.0,0.0,100426,,,N*00".to_owned(),
            greenlight_carplay::format_nmea_sentence(
                "GLGGA,182958.00,4304.3831,N,08924.0738,W,1,08,1.1,265.4,M,-34.2,M,,",
            )
            .trim_end()
            .to_owned(),
        ];
        // Stopped (heading_mdeg == None): Maps preserves last valid heading (180.25) instead of snapping to 0!
        match subsys.on_gnss_fix(&gn_obs, 2_500) {
            GnssMapsAction::Fix { heading_deg, .. } => {
                assert!((heading_deg - 180.25).abs() < 1e-2);
            }
            other => panic!("expected Fix preserving heading, got {other:?}"),
        }
        match subsys.outbox_continuity.pop_front() {
            Some(ContinuityCommand::SendLocation { nmea_sentences, .. }) => {
                assert_eq!(
                    nmea_sentences.len(),
                    2,
                    "expected [$GNGGA, synthesized $GPRMC] and NO fake $GPHDT when heading is absent"
                );
                assert!(nmea_sentences[0].starts_with("$GNGGA,"));
                assert!(nmea_sentences[1].starts_with("$GPRMC,"));
                assert!(verify_nmea_sentence(&nmea_sentences[0]));
                assert!(verify_nmea_sentence(&nmea_sentences[1]));
            }
            other => panic!("expected SendLocation, got {other:?}"),
        }

        // 5. Transition valid -> invalid emits MapGpsLost ONCE and zero SendLocation; repeated
        //    invalid ticks emit GnssMapsAction::None (zero spam).
        assert_eq!(
            subsys.on_gnss_fix(&invalid_obs, 3_500),
            GnssMapsAction::Lost
        );
        assert!(subsys.outbox_continuity.is_empty());
        assert_eq!(
            subsys.on_gnss_fix(&invalid_obs, 4_500),
            GnssMapsAction::None
        );
        assert!(subsys.outbox_continuity.is_empty());
    }

    #[test]
    fn wave12_pending_carplay_foreground_holds_native_until_idr_routes_buttons_and_times_out() {
        // 1. SE cold connect on Settings: `SessionState(true)` + `ModesChanged(Controller)` while
        //    `!carplay_video_ready` keep Settings crisp at 1.0 alpha until `CarPlayVideoReady(true)`!
        let mut eng = KodoEngine::new_live();
        eng.step(0.5, 0.5);
        eng.step(0.5, 1.0);
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        eng.handle_input(KodoInput::GoScreen(Screen::Settings), 1.1);
        subsys.on_explicit_carplay_connect_requested();
        subsys.outbox_continuity.clear();

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_200,
            &mut eng,
            1.2,
        );
        assert!(subsys.is_pending_carplay_foreground());
        assert!(eng.is_pending_carplay_foreground());
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert!(
            subsys
                .outbox_continuity
                .contains(&ContinuityCommand::RequestKeyframe)
        );
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // Handshake ModesChanged(Controller) BEFORE first IDR MUST NOT flip UI prematurely!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            1_350,
            &mut eng,
            1.35,
        );
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert!(subsys.is_pending_carplay_foreground());

        // First real H.264 IDR arrives -> ONE unbroken transition straight to Screen::CarPlay with
        // ZERO duplicate KodoAction::FocusCarPlay!
        let _ = eng.drain_actions().count();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.7);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(eng.frame().cp_enter_from, Some(Screen::Settings));
        assert_eq!(eng.drain_actions().count(), 0);
        assert!(subsys.on_video_stream_live(true, 1_700, &mut eng, 1.7));
        assert!(!subsys.is_pending_carplay_foreground());
        assert!(!eng.is_pending_carplay_foreground());

        // 2. Physical Back key pressed while pending_carplay_foreground is armed MUST route to Kodo
        //    (NOT invisible CarPlay HID!) and cleanly background CarPlay (`Take(Accessory)`).
        let mut eng2 = KodoEngine::new_live();
        eng2.step(0.5, 0.5);
        eng2.step(0.5, 1.0);
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        eng2.handle_input(KodoInput::GoScreen(Screen::Settings), 1.1);
        subsys2.on_explicit_carplay_connect_requested();
        subsys2.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_200,
            &mut eng2,
            1.2,
        );
        assert!(subsys2.is_pending_carplay_foreground());
        subsys2.outbox_directives.clear();
        subsys2.outbox_continuity.clear();

        subsys2.handle_button(CarKey::Back, true, 1_300, &mut eng2, 1.3);
        assert!(!subsys2.is_pending_carplay_foreground());
        assert!(!eng2.is_pending_carplay_foreground());
        assert!(subsys2.is_carplay_backgrounded());
        assert_eq!(subsys2.modes.screen_owner(), Entity::Accessory);
        assert!(
            subsys2
                .outbox_directives
                .contains(&DaemonDirective::ForwardToKodo(HardKey::Back)),
            "Back key while native screen is still visible must route to Kodo, not invisible CarPlay HID"
        );
        assert!(
            !subsys2
                .outbox_directives
                .contains(&DaemonDirective::CarPlayHidBack { pressed: true })
        );

        // 3. Commander rotation on Home disarming engine.pending_carplay_foreground causes tick()
        //    to yield Entity::Accessory so CarPlay settles quietly in background.
        let mut eng3 = KodoEngine::new_live();
        eng3.step(0.5, 0.5);
        eng3.step(0.5, 1.0);
        let mut subsys3 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys3.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            2_000,
            &mut eng3,
            2.0,
        );
        assert!(subsys3.is_pending_carplay_foreground());
        eng3.handle_input(KodoInput::CommanderRotate(1), 2.1);
        assert!(!eng3.is_pending_carplay_foreground());
        subsys3.tick(2_120, &mut eng3, 2.12);
        assert!(!subsys3.is_pending_carplay_foreground());
        assert!(subsys3.is_carplay_backgrounded());
        assert_eq!(subsys3.modes.screen_owner(), Entity::Accessory);

        // 4. Safety timeout (`PENDING_CARPLAY_VIDEO_TIMEOUT_MS = 4000 ms`): if iOS never delivers
        //    an IDR frame, disarms cleanly and restores Entity::Accessory ownership!
        let mut eng4 = KodoEngine::new_live();
        eng4.step(0.5, 0.5);
        eng4.step(0.5, 1.0);
        let mut subsys4 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys4.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Broken Stream iPhone".into()),
                wireless: true,
            },
            5_000,
            &mut eng4,
            5.0,
        );
        assert!(subsys4.is_pending_carplay_foreground());
        subsys4.tick(
            5_000 + PENDING_CARPLAY_VIDEO_TIMEOUT_MS - 10,
            &mut eng4,
            8.99,
        );
        assert!(subsys4.is_pending_carplay_foreground());
        subsys4.tick(5_000 + PENDING_CARPLAY_VIDEO_TIMEOUT_MS, &mut eng4, 9.0);
        assert!(!subsys4.is_pending_carplay_foreground());
        assert!(!eng4.is_pending_carplay_foreground());
        assert!(subsys4.is_carplay_backgrounded());
        assert_eq!(subsys4.modes.screen_owner(), Entity::Accessory);
        assert_eq!(eng4.frame().screen, Screen::Home);

        // 5. P1-1 Trigger A: CommanderRotate(1) disarms `engine.pending_carplay_foreground`, then
        //    first IDR arrives (`CarPlayVideoReady(true)` + `on_video_stream_live(true)`) BEFORE
        //    `subsys.tick()` runs -> MUST yield `Entity::Accessory` and background CarPlay!
        let mut eng5 = KodoEngine::new_live();
        eng5.step(0.5, 0.5);
        eng5.step(0.5, 1.0);
        let mut subsys5 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys5.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_000,
            &mut eng5,
            1.0,
        );
        assert!(subsys5.is_pending_carplay_foreground());
        eng5.handle_input(KodoInput::CommanderRotate(1), 1.1);
        assert!(!eng5.is_pending_carplay_foreground());
        // IDR arrives BEFORE `subsys5.tick()`!
        eng5.handle_input(KodoInput::CarPlayVideoReady(true), 1.2);
        assert!(!subsys5.on_video_stream_live(true, 1_200, &mut eng5, 1.2));
        assert!(!subsys5.is_pending_carplay_foreground());
        assert_eq!(eng5.frame().screen, Screen::Home);
        assert_eq!(eng5.frame().home_idx, 1);
        assert!(subsys5.is_carplay_backgrounded());
        assert_eq!(subsys5.modes.screen_owner(), Entity::Accessory);

        // 6. P1-1 Trigger B: USB OS confirmation modal opens while pending_carplay_foreground is
        //    armed -> `CarPlayVideoReady(true)` blocks entering CarPlay and `on_video_stream_live`
        //    MUST yield `Entity::Accessory` instead of stranding `Controller` behind the modal!
        let mut eng6 = KodoEngine::new_live();
        eng6.step(0.5, 0.5);
        eng6.step(0.5, 1.0);
        eng6.set_system_lifecycle(greenlight_kodo::state::SystemLifecycleUiState::default());
        let mut subsys6 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys6.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_000,
            &mut eng6,
            1.0,
        );
        assert!(subsys6.is_pending_carplay_foreground());
        let bundle =
            greenlight_kodo::state::UsbOsBundleUi::new("Greenlight", "2.1.0", "fp-p1-1", true);
        eng6.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), 1.1);
        assert!(eng6.frame().confirm_active.is_some());
        eng6.handle_input(KodoInput::CarPlayVideoReady(true), 1.2);
        assert!(!subsys6.on_video_stream_live(true, 1_200, &mut eng6, 1.2));
        assert_eq!(eng6.frame().screen, Screen::Home);
        assert!(subsys6.is_carplay_backgrounded());
        assert_eq!(subsys6.modes.screen_owner(), Entity::Accessory);

        // 7. P1-1 Trigger C: Handshake `ModesChanged(Controller)` arriving after `CommanderRotate(1)`
        //    and BEFORE `tick()` MUST yield `Entity::Accessory` instead of hijacking back!
        let mut eng7 = KodoEngine::new_live();
        eng7.step(0.5, 0.5);
        eng7.step(0.5, 1.0);
        let mut subsys7 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys7.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_000,
            &mut eng7,
            1.0,
        );
        eng7.handle_input(KodoInput::CommanderRotate(1), 1.1);
        subsys7.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            1_150,
            &mut eng7,
            1.15,
        );
        assert_eq!(eng7.frame().screen, Screen::Home);
        assert_eq!(eng7.frame().home_idx, 1);
        assert!(subsys7.is_carplay_backgrounded());
        assert_eq!(subsys7.modes.screen_owner(), Entity::Accessory);

        // 8. P1-2: Explicit `focus_carplay()` 4.0 s cold-IDR timeout emits `ReturnFromCarPlay`,
        //    preserving `Settings` AND restoring `CarPlayFocus::Backgrounded` + `Entity::Accessory`!
        let mut eng8 = KodoEngine::new_live();
        eng8.step(0.5, 0.5);
        eng8.step(0.5, 1.0);
        let mut subsys8 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        eng8.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        subsys8.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone SE".into()),
                wireless: true,
            },
            1_000,
            &mut eng8,
            1.0,
        );
        subsys8.return_from_carplay(1_500, &mut eng8, 1.5);
        eng8.handle_input(KodoInput::GoScreen(Screen::Settings), 1.6);
        subsys8.sync_local_screen_owner(Screen::Settings, 1_600, &mut eng8, 1.6);
        eng8.handle_input(KodoInput::CarPlayVideoReady(false), 1.7);
        subsys8.focus_carplay(false, 2_000, &mut eng8, 2.0);
        assert_eq!(eng8.frame().screen, Screen::CarPlay);
        assert_eq!(subsys8.modes.screen_owner(), Entity::Controller);
        let _ = eng8.drain_actions().count();
        let mut t8 = 2.0;
        for _ in 0..250 {
            t8 += 1.0 / 60.0;
            eng8.step(1.0 / 60.0, t8);
        }
        assert_eq!(eng8.frame().screen, Screen::Settings);
        assert!(
            eng8.drain_actions()
                .any(|a| a == KodoAction::ReturnFromCarPlay),
            "4.0 s FocusCarPlay cold-IDR abort must emit ReturnFromCarPlay"
        );
        subsys8.return_from_carplay(6_200, &mut eng8, t8);
        assert_eq!(eng8.frame().screen, Screen::Settings);
        assert!(subsys8.is_carplay_backgrounded());
        assert_eq!(subsys8.modes.screen_owner(), Entity::Accessory);
    }

    #[test]
    fn wave17a_modes_changed_syncs_main_audio_unlocking_carplay_swc_tracks_and_music_button() {
        let mut eng = KodoEngine::new_live();
        eng.step(0.5, 0.5);
        eng.step(0.5, 1.0);
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Connect CarPlay + foreground it.
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut eng,
            1.0,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.main_audio_owner(), Entity::Accessory);
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();

        // 2. ModesChanged grants mainAudio to Controller -> unlocks SwcTrackNext/Prev + Music NowPlaying!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ModeStateSnapshot {
                    carplay_connected: true,
                    screen_owner: Entity::Controller,
                    screen_permanent_owner: Entity::Controller,
                    screen_borrowed: false,
                    main_audio_owner: Entity::Controller,
                    main_audio_permanent_owner: Entity::Controller,
                    main_audio_borrowed: false,
                    turn_by_turn: None,
                    phone_call: None,
                    speech: None,
                    reverse_active: false,
                },
            },
            1_100,
            &mut eng,
            1.1,
        );
        assert_eq!(subsys.modes.main_audio_owner(), Entity::Controller);
        assert_eq!(
            subsys.modes.main_audio_permanent_owner(),
            Entity::Controller
        );
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();

        subsys.handle_button(CarKey::SwcTrackNext, true, 1_200, &mut eng, 1.2);
        subsys.handle_button(CarKey::SwcTrackPrev, true, 1_300, &mut eng, 1.3);
        subsys.handle_button(CarKey::Music, true, 1_400, &mut eng, 1.4);
        assert_eq!(
            subsys.outbox_continuity.iter().cloned().collect::<Vec<_>>(),
            vec![
                ContinuityCommand::SendHid {
                    action: CarPlayHidAction::NextTrackPulse,
                },
                ContinuityCommand::SendHid {
                    action: CarPlayHidAction::PrevTrackPulse,
                },
                ContinuityCommand::RequestUi {
                    url: "nowplaying:".to_string(),
                },
            ]
        );
        assert!(
            subsys.outbox_hal.is_empty(),
            "CarPlay-owned mainAudio must not emit native SeekRadio"
        );

        // 3. During Reverse while CarPlay owns mainAudio, SwcTrackNext must NOT leak native FM SeekRadio!
        subsys.on_reverse_changed(true, 1_500, &mut eng, 1.5);
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();
        subsys.handle_button(CarKey::SwcTrackNext, true, 1_600, &mut eng, 1.6);
        assert!(
            subsys.outbox_hal.is_empty(),
            "Reverse lockout while CarPlay owns mainAudio must not seek native FM"
        );
        subsys.on_reverse_changed(false, 1_700, &mut eng, 1.7);

        // 4. ModesChanged returns mainAudio to Accessory -> SwcTrackNext seeks native FM cleanly!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            1_800,
            &mut eng,
            1.8,
        );
        assert_eq!(subsys.modes.main_audio_owner(), Entity::Accessory);
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();
        subsys.handle_button(CarKey::SwcTrackNext, true, 1_900, &mut eng, 1.9);
        assert_eq!(
            subsys.outbox_hal.iter().cloned().collect::<Vec<_>>(),
            vec![HalCommand::SeekRadio { up: true }]
        );
        assert!(subsys.outbox_continuity.is_empty());
    }

    #[test]
    fn wave17a_native_fm_and_usb_swc_track_next_prev_routing() {
        use greenlight_kodo::state::{UsbDriveState, UsbTrack};

        let mut eng = KodoEngine::new_live();
        eng.step(0.5, 0.5);
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Verify logged-button allowlist covers steering-wheel & console mode keys without D-pad spam.
        for key in [
            CarKey::SwcVoice,
            CarKey::SwcTrackNext,
            CarKey::SwcTrackPrev,
            CarKey::SwcCallAnswer,
            CarKey::SwcCallHangup,
            CarKey::Music,
            CarKey::Nav,
            CarKey::Home,
            CarKey::Favorites,
        ] {
            assert!(is_logged_hard_button(key), "{key:?} should be logged");
        }
        for key in [
            CarKey::CommanderPush,
            CarKey::CommanderUp,
            CarKey::CommanderDown,
            CarKey::CommanderLeft,
            CarKey::CommanderRight,
        ] {
            assert!(!is_logged_hard_button(key), "{key:?} should not spam logs");
        }

        // 1. Native FM (CarPlay disconnected): SwcTrackNext/Prev emit SeekRadio up/down.
        eng.set_audio_source_silent(AudioSource::Fm);
        subsys.handle_button(CarKey::SwcTrackNext, true, 1_000, &mut eng, 1.0);
        subsys.handle_button(CarKey::SwcTrackPrev, true, 1_100, &mut eng, 1.1);
        assert_eq!(
            subsys.outbox_hal.iter().cloned().collect::<Vec<_>>(),
            vec![
                HalCommand::SeekRadio { up: true },
                HalCommand::SeekRadio { up: false },
            ]
        );
        subsys.outbox_hal.clear();

        // 2. Native USB with empty library: cleanly no-op without panic or HAL seek.
        eng.set_audio_source_silent(AudioSource::Usb);
        eng.set_usb_tracks(UsbDriveState::MountedEmpty, &[]);
        let _ = eng.drain_actions().count();
        subsys.handle_button(CarKey::SwcTrackNext, true, 1_200, &mut eng, 1.2);
        assert!(subsys.outbox_hal.is_empty());
        assert_eq!(eng.drain_actions().count(), 0);

        // 3. Native USB with 3 tracks: SwcTrackNext/Prev wrap cleanly and queue UsbSelectTrack!
        let tracks = [
            UsbTrack::new(
                "Track One",
                "Artist A",
                "Album",
                "FLAC",
                180.0,
                0.0,
                0.5,
                120.0,
            ),
            UsbTrack::new(
                "Track Two",
                "Artist B",
                "Album",
                "FLAC",
                210.0,
                0.0,
                0.5,
                120.0,
            ),
            UsbTrack::new(
                "Track Three",
                "Artist C",
                "Album",
                "FLAC",
                240.0,
                0.0,
                0.5,
                120.0,
            ),
        ];
        eng.set_usb_tracks(UsbDriveState::Ready, &tracks);
        assert_eq!(eng.frame().usb_idx, 0);
        let _ = eng.drain_actions().count();

        subsys.handle_button(CarKey::SwcTrackNext, true, 1_300, &mut eng, 1.3);
        assert_eq!(eng.frame().usb_idx, 1);
        assert_eq!(
            eng.drain_actions().collect::<Vec<_>>(),
            vec![KodoAction::UsbSelectTrack(1)]
        );

        // Wrap backward 1 -> 0 -> 2.
        subsys.handle_button(CarKey::SwcTrackPrev, true, 1_400, &mut eng, 1.4);
        assert_eq!(eng.frame().usb_idx, 0);
        assert_eq!(
            eng.drain_actions().collect::<Vec<_>>(),
            vec![KodoAction::UsbSelectTrack(0)]
        );

        subsys.handle_button(CarKey::SwcTrackPrev, true, 1_500, &mut eng, 1.5);
        assert_eq!(eng.frame().usb_idx, 2);
        assert_eq!(
            eng.drain_actions().collect::<Vec<_>>(),
            vec![KodoAction::UsbSelectTrack(2)]
        );
        assert!(subsys.outbox_hal.is_empty());
    }

    #[test]
    fn wave19c_bose_nav_gain_unity_and_nav_split_hold_with_80ms_tail() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.on_continuity_connected();
        subsys.outbox_continuity.clear();

        // 1. Non-Bose car applies Mazda Nav gain curve (+12.0 dB at max step 63/63).
        subsys.on_nav_volume_ui(63, 63);
        let non_bose_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(
            non_bose_cmds,
            vec![ContinuityCommand::SetNavGain { gain_db: 12.0 }]
        );

        // 2. Bose amp discovered mid-boot (real-car `bose=false -> bose=true` transition!):
        //    IMMEDIATELY resets `SetNavGain` to `0.0 dB` AND enables `SetNavSplit { enabled: true, hold: false }`.
        subsys.on_bose_amp_changed(true, 1_000);
        let bose_init_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(
            bose_init_cmds,
            vec![
                ContinuityCommand::SetNavGain { gain_db: 0.0 },
                ContinuityCommand::SetNavSplit {
                    enabled: true,
                    hold: false,
                },
            ]
        );

        // 3. Subsequent Nav volume turns on Bose MUST NEVER send +12 dB (stays deduplicated at 0.0 dB!).
        subsys.on_nav_volume_ui(63, 63);
        subsys.on_nav_volume_ui(10, 63);
        assert!(
            subsys.outbox_continuity.is_empty(),
            "Bose nav volume changes must never emit software gain boost/attenuation: {:?}",
            subsys.outbox_continuity
        );

        // 4. Nav Volume HUD opens -> immediately sets `SetNavSplit { enabled: true, hold: true }`.
        subsys.sync_nav_hud_hold(true, 2_000);
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![ContinuityCommand::SetNavSplit {
                enabled: true,
                hold: true,
            }]
        );

        // 5. Nav Volume HUD dismisses at t=5000 -> holds Ch 0 LEFT clear for 80 ms tail so Bose
        //    drops `0x0187` BEFORE `cprxd` restores Music onto Ch 0 LEFT!
        subsys.sync_nav_hud_hold(false, 5_000);
        subsys.tick(5_079, &mut eng, 5.079);
        assert!(
            subsys.outbox_continuity.is_empty(),
            "hold must stay asserted throughout the 80 ms Bose 0x0187 drop tail"
        );
        subsys.tick(5_080, &mut eng, 5.080);
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![ContinuityCommand::SetNavSplit {
                enabled: true,
                hold: false,
            }]
        );

        // 6. Continuity reconnect re-syncs unity `SetNavGain(0.0)` and `SetNavSplit(true, false)`.
        subsys.on_continuity_disconnected(6_000, &mut eng, 6.0);
        subsys.outbox_continuity.clear();
        subsys.on_continuity_connected();
        let reconn_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        assert!(reconn_cmds.contains(&ContinuityCommand::SetNavGain { gain_db: 0.0 }));
        assert!(reconn_cmds.contains(&ContinuityCommand::SetNavSplit {
            enabled: true,
            hold: false,
        }));
    }

    #[test]
    fn wave21c_boot_emits_exactly_one_set_nav_split_across_pre_connect_and_hello() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Pre-connect HAL events (`HalFrame::Hello` + `HalEvent::Audio` + `VolumeUi` + HUD sync)
        //    record local state without pre-queueing stale `SetNavSplit` / `SetNavGain` commands!
        subsys.on_bose_amp_changed(true, 100);
        subsys.on_bose_amp_changed(true, 150);
        subsys.on_nav_volume_ui(40, 63);
        subsys.sync_nav_hud_hold(false, 200);
        assert!(
            subsys.outbox_continuity.is_empty(),
            "pre-connect Bose/Nav state updates must not queue duplicate commands before connect: {:?}",
            subsys.outbox_continuity
        );

        // 2. `/run/cprxd/control.sock` connects -> emits strictly 1 `SetNavSplit` + 1 `SetNavGain`.
        subsys.on_continuity_connected();
        // 3. Follow-up `ContinuityEvent::Hello` 1 ms later on the same connection MUST NOT
        //    re-clear dedup latches or duplicate `SetNavSplit` / `SetNavGain` / `SetNightMode`!
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.1.0".into(),
                capabilities: vec!["pairing_control".into()],
            },
            300,
            &mut eng,
            0.3,
        );
        let boot_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        let split_count = boot_cmds
            .iter()
            .filter(|c| {
                matches!(
                    c,
                    ContinuityCommand::SetNavSplit {
                        enabled: true,
                        hold: false
                    }
                )
            })
            .count();
        let gain_count = boot_cmds
            .iter()
            .filter(
                |c| matches!(c, ContinuityCommand::SetNavGain { gain_db } if gain_db.abs() < 0.01),
            )
            .count();
        assert_eq!(
            split_count, 1,
            "boot must emit strictly 1 SetNavSplit (never 3x): {boot_cmds:?}"
        );
        assert_eq!(
            gain_count, 1,
            "boot must emit strictly 1 SetNavGain(0.0): {boot_cmds:?}"
        );

        // 4. Subsequent disconnect + reconnect + follow-up Hello re-syncs cleanly once again!
        subsys.on_continuity_disconnected(1_000, &mut eng, 1.0);
        subsys.on_bose_amp_changed(true, 1_100);
        assert!(
            subsys.outbox_continuity.is_empty(),
            "disconnected Bose update must wait for reconnect sync: {:?}",
            subsys.outbox_continuity
        );
        subsys.on_continuity_connected();
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.1.0".into(),
                capabilities: vec![],
            },
            1_200,
            &mut eng,
            1.2,
        );
        let reconn_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        let reconn_split_count = reconn_cmds
            .iter()
            .filter(|c| {
                matches!(
                    c,
                    ContinuityCommand::SetNavSplit {
                        enabled: true,
                        hold: false
                    }
                )
            })
            .count();
        assert_eq!(
            reconn_split_count, 1,
            "reconnect + Hello must emit strictly 1 SetNavSplit: {reconn_cmds:?}"
        );

        // 5. Direct `ContinuityEvent::Hello` without prior `on_continuity_connected()` still syncs
        //    once, while a repeated `Hello` on the same connection stays a no-op.
        let mut direct_hello = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        direct_hello.on_bose_amp_changed(true, 100);
        assert!(direct_hello.outbox_continuity.is_empty());
        direct_hello.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.1.0".into(),
                capabilities: vec![],
            },
            200,
            &mut eng,
            0.2,
        );
        direct_hello.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.1.0".into(),
                capabilities: vec![],
            },
            210,
            &mut eng,
            0.21,
        );
        let direct_split_count = direct_hello
            .outbox_continuity
            .drain(..)
            .filter(|c| {
                matches!(
                    c,
                    ContinuityCommand::SetNavSplit {
                        enabled: true,
                        hold: false
                    }
                )
            })
            .count();
        assert_eq!(direct_split_count, 1);
    }

    #[test]
    fn wave19c_reverse_exit_arms_carplay_focus_grace_against_late_borrow_modes_changed() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Connect live CarPlay and enter foreground CarPlay.
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alex's iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );
        subsys.focus_carplay(false, 200, &mut eng, 0.2);
        // Clear initial focus grace as settled CarPlay does when Controller confirms screen.
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ModeStateSnapshot {
                    carplay_connected: true,
                    screen_owner: Entity::Controller,
                    screen_permanent_owner: Entity::Controller,
                    screen_borrowed: false,
                    main_audio_owner: Entity::Controller,
                    main_audio_permanent_owner: Entity::Controller,
                    main_audio_borrowed: false,
                    turn_by_turn: None,
                    phone_call: None,
                    speech: None,
                    reverse_active: false,
                },
            },
            300,
            &mut eng,
            0.3,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // Engage Reverse (sends Borrow(Accessory)) then disengage Reverse (sends Unborrow(Accessory)).
        subsys.on_reverse_changed(true, 1_000, &mut eng, 1.0);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        subsys.on_reverse_changed(false, 2_000, &mut eng, 2.0);
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // Delayed `ModesChanged(screen_owner=Accessory)` arrives 50 ms after Reverse exit during
        // the `Unborrow` round-trip -> focus grace MUST prevent kicking CarPlay -> Home!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ModeStateSnapshot {
                    carplay_connected: true,
                    screen_owner: Entity::Accessory,
                    screen_permanent_owner: Entity::Accessory,
                    screen_borrowed: false,
                    main_audio_owner: Entity::Controller,
                    main_audio_permanent_owner: Entity::Controller,
                    main_audio_borrowed: false,
                    turn_by_turn: None,
                    phone_call: None,
                    speech: None,
                    reverse_active: false,
                },
            },
            2_050,
            &mut eng,
            2.05,
        );
        assert_eq!(
            eng.frame().screen,
            Screen::CarPlay,
            "delayed Borrow(Accessory) ModesChanged right after Reverse exit must not hijack CarPlay -> Home"
        );
    }

    #[test]
    fn wave22b_boot_veil_commander_push_during_pending_idr_and_reverse_exit_carplay() {
        // 1. CommanderPush on active Boot Veil while `pending_carplay_foreground` is waiting for
        //    first IDR MUST disarm pending CarPlay foreground and dissolve Veil straight to Home!
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        assert!(eng.try_arm_boot_veil());
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut eng,
            1.0,
        );
        assert!(subsys.is_pending_carplay_foreground());
        assert!(eng.is_boot_veil_active());

        subsys.handle_button(CarKey::CommanderPush, true, 1_100, &mut eng, 1.1);
        assert!(
            !subsys.is_pending_carplay_foreground(),
            "CommanderPush on Boot Veil must disarm pending CarPlay foreground"
        );
        assert!(!eng.is_pending_carplay_foreground());

        // 2. CarPlay connects while in hardware Reverse during Boot Veil -> exiting Reverse must
        //    request a keyframe and enter CarPlay directly!
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng2 = KodoEngine::new_live();
        eng2.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        assert!(eng2.try_arm_boot_veil());
        subsys2.on_reverse_changed(true, 1_000, &mut eng2, 1.0);
        subsys2.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            1_500,
            &mut eng2,
            1.5,
        );
        eng2.handle_input(KodoInput::CarPlayVideoReady(true), 1.6);
        subsys2.outbox_continuity.clear();
        subsys2.on_reverse_changed(false, 2_000, &mut eng2, 2.0);
        assert_eq!(eng2.frame().screen, Screen::CarPlay);
        assert!(
            subsys2
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe)),
            "exiting Reverse into freshly connected CarPlay must request an IDR keyframe"
        );
    }

    #[test]
    fn wave23b_stealth_prewake_preserves_controller_screen_and_wakes_straight_to_carplay() {
        let ctrl_snap = ModeStateSnapshot {
            carplay_connected: true,
            screen_owner: Entity::Controller,
            screen_permanent_owner: Entity::Controller,
            screen_borrowed: false,
            main_audio_owner: Entity::Controller,
            main_audio_permanent_owner: Entity::Controller,
            main_audio_borrowed: false,
            turn_by_turn: None,
            phone_call: None,
            speech: None,
            reverse_active: false,
        };

        // 1. Pre-wake dark + SessionState(true) + ModesChanged(Controller) + IDR ready:
        //    MUST NOT send `screen=take:acc` while asleep, MUST keep `boot_auto_launch_armed`,
        //    and on ACC ON wakes straight into `Screen::CarPlay` with ZERO redundant ChangeModes!
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng.enter_cold_stealth_sleep();
        eng.arm_boot_veil_for_wake();

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_800,
            &mut eng,
            5.8,
        );
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(!eng.frame().awake);
        assert!(eng.frame().boot_auto_launch_armed);
        assert_eq!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground {
                entering_until_ms: 0
            }
        );
        assert!(
            !subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
            "Stealth pre-wake MUST NOT send screen=take:acc while asleep!"
        );
        assert!(
            !subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // Remote iOS reports Controller ownership while still dark -> stays asleep, zero ChangeModes!
        subsys.outbox_continuity.clear();
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ctrl_snap.clone(),
            },
            5_900,
            &mut eng,
            5.9,
        );
        assert!(!eng.frame().awake);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.outbox_continuity.is_empty());

        // First IDR binds in mzd-vpu while dark, then ACC ON arrives at t = 24.5 s!
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 6.0);
        eng.handle_input(KodoInput::WakeSleep { awake: true }, 24.5);
        subsys.on_wake_from_sleep(24_500, &mut eng, 24.5);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground {
                entering_until_ms
            } if entering_until_ms > 24_500
        ));
        assert!(
            !subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
            "iOS already owned Controller screen -> no redundant ChangeModes on ACC ON"
        );
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // 2. If iOS had NOT yet reported `screen_owner == Controller` before ACC ON,
        //    `on_wake_from_sleep` MUST send `Take(Controller)` + `RequestKeyframe`!
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng2 = KodoEngine::new_live();
        eng2.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng2.enter_cold_stealth_sleep();
        eng2.arm_boot_veil_for_wake();
        subsys2.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_800,
            &mut eng2,
            5.8,
        );
        subsys2.outbox_continuity.clear();
        eng2.handle_input(KodoInput::CarPlayVideoReady(true), 5.9);
        eng2.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
        subsys2.on_wake_from_sleep(6_000, &mut eng2, 6.0);
        assert_eq!(eng2.frame().screen, Screen::CarPlay);
        assert!(
            subsys2.outbox_continuity.iter().any(|c| matches!(
                c,
                ContinuityCommand::ChangeModes { request }
                    if request.screen.is_some_and(|s| s.entity == Entity::Controller)
            )),
            "must send Take(Controller) on ACC ON when iOS had not reported Controller"
        );

        // 3. Wave 25: Pre-wake SessionState(true) WITHOUT IDR yet -> ACC ON opens straight into
        //    dark `Screen::CarPlay` (NEVER replaying Boot Veil!) while `pending_carplay_foreground`
        //    timer guards the first IDR -> first IDR lifts live CarPlay cleanly!
        let mut subsys3 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng3 = KodoEngine::new_live();
        eng3.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng3.enter_cold_stealth_sleep();
        eng3.arm_boot_veil_for_wake();
        subsys3.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_950,
            &mut eng3,
            5.95,
        );
        subsys3.outbox_continuity.clear();
        eng3.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
        subsys3.on_wake_from_sleep(6_000, &mut eng3, 6.0);
        assert!(!eng3.is_boot_veil_active());
        assert_eq!(eng3.frame().screen, Screen::CarPlay);
        assert!(eng3.frame().cp_enter_from_boot_veil);
        assert!(subsys3.is_pending_carplay_foreground());
        assert!(
            subsys3
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );

        eng3.handle_input(KodoInput::CarPlayVideoReady(true), 6.1);
        assert!(subsys3.on_video_stream_live(true, 6_100, &mut eng3, 6.1));
        assert_eq!(eng3.frame().screen, Screen::CarPlay);
        assert!(!subsys3.is_pending_carplay_foreground());

        // 3b. If first IDR stalls past `PENDING_CARPLAY_VIDEO_TIMEOUT_MS`, `tick()` exits dark
        //     `Screen::CarPlay` cleanly back to Home and yields `Entity::Accessory`!
        let mut subsys3b = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng3b = KodoEngine::new_live();
        eng3b.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng3b.enter_cold_stealth_sleep();
        eng3b.arm_boot_veil_for_wake();
        subsys3b.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_950,
            &mut eng3b,
            5.95,
        );
        eng3b.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
        subsys3b.on_wake_from_sleep(6_000, &mut eng3b, 6.0);
        assert!(!eng3b.is_boot_veil_active());
        assert_eq!(eng3b.frame().screen, Screen::CarPlay);
        assert!(subsys3b.is_pending_carplay_foreground());
        subsys3b.outbox_continuity.clear();
        subsys3b.tick(6_000 + PENDING_CARPLAY_VIDEO_TIMEOUT_MS, &mut eng3b, 10.5);
        assert!(!eng3b.is_boot_veil_active());
        assert_eq!(eng3b.frame().screen, Screen::Home);
        assert!(!subsys3b.is_pending_carplay_foreground());
        assert!(subsys3b.is_carplay_backgrounded());
        assert!(
            subsys3b.outbox_continuity.iter().any(|c| matches!(
                c,
                ContinuityCommand::ChangeModes { request }
                    if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
            )),
            "IDR stall timeout must fall back to Home and yield Entity::Accessory"
        );

        // 4. Pre-wake SessionState(true) + USB OS bundle modal at ACC ON -> modal wins AND
        //    `on_wake_from_sleep` yields `Entity::Accessory` so CarPlay cannot hijack the modal!
        let mut subsys4 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng4 = KodoEngine::new_live();
        eng4.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng4.enter_cold_stealth_sleep();
        eng4.arm_boot_veil_for_wake();
        subsys4.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_000,
            &mut eng4,
            5.0,
        );
        eng4.handle_input(KodoInput::CarPlayVideoReady(true), 5.1);
        eng4.handle_input(
            KodoInput::UsbOsBundleChanged(Some(greenlight_kodo::state::UsbOsBundleUi {
                label: StackStr::from_str_trunc("Greenlight 2.3.0"),
                name: StackStr::from_str_trunc("Greenlight"),
                version: StackStr::from_str_trunc("2.3.0"),
                fingerprint: StackStr::from_str_trunc("fp-w23b-modal"),
                can_install: true,
            })),
            5.2,
        );
        subsys4.outbox_continuity.clear();
        eng4.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
        subsys4.on_wake_from_sleep(6_000, &mut eng4, 6.0);
        assert_eq!(eng4.frame().screen, Screen::Home);
        assert!(subsys4.is_carplay_backgrounded());
        assert!(
            subsys4.outbox_continuity.iter().any(|c| matches!(
                c,
                ContinuityCommand::ChangeModes { request }
                    if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
            )),
            "modal at ACC ON must yield Entity::Accessory so pre-wake CarPlay cannot hijack modal"
        );
    }

    #[test]
    fn wave25_level_driven_sync_reverse_state_cold_boot_recovery_and_carplay_jump() {
        // 1. Exact `boot-004`/`boot-005` scenario: cold-boot into hardware Reverse, sync `subsys`
        //    at boot -> CarPlay connects during Reverse (MUST NOT send `Take(Accessory)`!) ->
        //    shift out of Reverse -> exits on Tick 0 straight into `Screen::CarPlay` with
        //    `Entity::Controller`, focus grace, `RequestKeyframe`, and `StopNativeUsbAudio`!
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alexander’s iPhone",
            false,
            true,
        )]);
        eng.enter_cold_reverse_boot(true, false);
        subsys.sync_reverse_state(true, 100, &mut eng, 0.1);
        assert!(subsys.is_reverse_active());
        assert!(eng.hw_reverse_engaged());
        assert_eq!(eng.frame().screen, Screen::Reverse);

        // Idempotent repeated `sync_reverse_state(true)` is a clean no-op.
        subsys.outbox_continuity.clear();
        subsys.sync_reverse_state(true, 150, &mut eng, 0.15);
        assert!(subsys.outbox_continuity.is_empty());

        // CarPlay connects during cold Reverse: MUST NOT send `Take(Accessory)`!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            4_500,
            &mut eng,
            4.5,
        );
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 4.6);
        assert!(
            !subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
            "CarPlay connect during cold Reverse MUST NOT emit screen=take:acc!"
        );
        assert_eq!(eng.frame().screen, Screen::Reverse);

        // Driver shifts out of Reverse: exits on Tick 0 directly into `Screen::CarPlay`!
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();
        subsys.sync_reverse_state(false, 9_500, &mut eng, 9.5);
        assert!(!subsys.is_reverse_active());
        assert!(!eng.hw_reverse_engaged());
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(matches!(
            subsys.carplay_focus(),
            CarPlayFocus::Foreground {
                entering_until_ms
            } if entering_until_ms > 9_500
        ));
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert!(
            subsys.outbox_continuity.iter().any(|c| matches!(
                c,
                ContinuityCommand::ChangeModes { request }
                    if request.screen.is_some_and(|s| s.entity == Entity::Controller)
            )),
            "must send Take(Controller) when iOS hadn't yet reported Controller ownership"
        );
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );
        assert!(
            subsys
                .outbox_directives
                .contains(&DaemonDirective::StopNativeUsbAudio)
        );

        // Idempotent repeated `sync_reverse_state(false)` is a clean no-op.
        subsys.outbox_continuity.clear();
        subsys.sync_reverse_state(false, 9_600, &mut eng, 9.6);
        assert!(subsys.outbox_continuity.is_empty());

        // 2. Unsynced defense-in-depth recovery: even if `engine` entered cold Reverse without
        //    `subsys` knowing (`!subsys.is_reverse_active() && eng.hw_reverse_engaged()`),
        //    `sync_reverse_state(false)` STILL exits Reverse immediately (zero 17-18 s latch!).
        let mut subsys_desync = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng_desync = KodoEngine::new_live();
        eng_desync.enter_cold_reverse_boot(true, false);
        assert!(!subsys_desync.is_reverse_active());
        assert!(eng_desync.hw_reverse_engaged());
        subsys_desync.sync_reverse_state(false, 2_000, &mut eng_desync, 2.0);
        assert!(!subsys_desync.is_reverse_active());
        assert!(!eng_desync.hw_reverse_engaged());
        assert_eq!(eng_desync.frame().screen, Screen::Home);

        // 3. Settings -> Reverse -> CarPlay connects -> Exit Reverse returns to Settings AND
        //    yields `Entity::Accessory` so iOS knows Accessory keeps screen!
        let mut subsys_set = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng_set = KodoEngine::new_live();
        eng_set.handle_input(KodoInput::GoScreen(Screen::Settings), 0.5);
        assert_eq!(eng_set.frame().screen, Screen::Settings);
        subsys_set.sync_reverse_state(true, 1_000, &mut eng_set, 1.0);
        subsys_set.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            1_500,
            &mut eng_set,
            1.5,
        );
        subsys_set.outbox_continuity.clear();
        subsys_set.sync_reverse_state(false, 2_000, &mut eng_set, 2.0);
        assert_eq!(eng_set.frame().screen, Screen::Settings);
        assert!(subsys_set.is_carplay_backgrounded());
        assert!(subsys_set.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.entity == Entity::Accessory)
        )));
    }

    fn base_route_guidance(
        route_state: CarPlayRouteState,
        maneuver: CarPlayManeuverType,
    ) -> CarPlayRouteGuidance {
        CarPlayRouteGuidance {
            route_state,
            maneuver,
            distance_to_maneuver_m: None,
            distance_units: None,
            road_name: None,
            current_road_name: None,
            destination_name: None,
            speed_limit_kph: None,
            eta_seconds: None,
            distance_display: None,
            maneuver_state: None,
            driving_side_left: None,
            junction_type: None,
            junction_exit_angle_deg: None,
            maneuver_raw_code: None,
        }
    }

    #[test]
    fn wave27_route_guidance_hud_fidelity_dedup_and_disconnect_clear() {
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut eng = KodoEngine::new_live();

        // 1. Idle `NotSet` / `Cancelled` / `Paused` before any active HUD emits zero `ClearHud`.
        for state in [
            CarPlayRouteState::NotSet,
            CarPlayRouteState::Cancelled,
            CarPlayRouteState::Paused,
        ] {
            let g = base_route_guidance(state, CarPlayManeuverType::NoTurn);
            subsys.on_continuity_event(
                ContinuityEvent::RouteGuidance { guidance: g },
                100,
                &mut eng,
                0.1,
            );
        }
        assert!(subsys.outbox_hal.is_empty());

        // 2. Active standard turn forwards maneuver, distance, road name, and `speed_limit_kph`.
        let mut active = base_route_guidance(CarPlayRouteState::Active, CarPlayManeuverType::Right);
        active.distance_to_maneuver_m = Some(250);
        active.road_name = Some("  E Washington Ave\n ".into());
        active.current_road_name = Some("S Blair St".into());
        active.speed_limit_kph = Some(50);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: active.clone(),
            },
            200,
            &mut eng,
            0.2,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "Right".into(),
                distance_m: 250,
                road: Some("E Washington Ave".into()),
                speed_limit_kph: Some(50),
            })
        );

        // Identical duplicate is deduplicated (0 HAL commands).
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: active.clone(),
            },
            250,
            &mut eng,
            0.25,
        );
        assert!(subsys.outbox_hal.is_empty());

        // Road fallback: empty `road_name` -> `current_road_name`.
        let mut fallback = active.clone();
        fallback.road_name = Some("   ".into());
        fallback.distance_to_maneuver_m = Some(200);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance { guidance: fallback },
            300,
            &mut eng,
            0.3,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "Right".into(),
                distance_m: 200,
                road: Some("S Blair St".into()),
                speed_limit_kph: Some(50),
            })
        );

        // 3. High-fidelity raw iAP2 codes (`OnRamp`, `Ferry`, `ExitFerry`, `ArriveLeft`, `ArriveRight`).
        for (raw_code, fallback_maneuver, expected) in [
            (9u16, CarPlayManeuverType::MergeRight, "OnRamp"),
            (15u16, CarPlayManeuverType::Straight, "Ferry"),
            (16u16, CarPlayManeuverType::Straight, "ExitFerry"),
            (24u16, CarPlayManeuverType::Arrive, "ArriveLeft"),
            (25u16, CarPlayManeuverType::Arrive, "ArriveRight"),
        ] {
            let mut g = base_route_guidance(CarPlayRouteState::Active, fallback_maneuver);
            g.maneuver_raw_code = Some(raw_code);
            g.distance_to_maneuver_m = Some(100);
            g.destination_name = Some("Capitol Square".into());
            subsys.on_continuity_event(
                ContinuityEvent::RouteGuidance { guidance: g },
                400,
                &mut eng,
                0.4,
            );
            let cmd = subsys.outbox_hal.pop_front();
            let expected_road = if matches!(expected, "ArriveLeft" | "ArriveRight") {
                Some("Capitol Square".into())
            } else {
                None
            };
            assert_eq!(
                cmd,
                Some(HalCommand::SetHudNav {
                    source: HudGuidanceSource::Carplay,
                    maneuver: expected.into(),
                    distance_m: 100,
                    road: expected_road,
                    speed_limit_kph: None,
                })
            );
        }

        // 4. Roundabout encoding: RHT angle, LHT angle, junction_type=1 angle, and exit-number fallback.
        let mut rht_angle = base_route_guidance(
            CarPlayRouteState::Active,
            CarPlayManeuverType::RoundaboutExit { exit_number: 2 },
        );
        rht_angle.distance_to_maneuver_m = Some(150);
        rht_angle.driving_side_left = Some(false);
        rht_angle.junction_type = Some(1);
        rht_angle.junction_exit_angle_deg = Some(-90);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: rht_angle,
            },
            500,
            &mut eng,
            0.5,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "RoundaboutAngle:R:-90".into(),
                distance_m: 150,
                road: None,
                speed_limit_kph: None,
            })
        );

        let mut lht_angle = base_route_guidance(
            CarPlayRouteState::Active,
            CarPlayManeuverType::RoundaboutExit { exit_number: 3 },
        );
        lht_angle.distance_to_maneuver_m = Some(140);
        lht_angle.driving_side_left = Some(true);
        lht_angle.junction_type = Some(1);
        lht_angle.junction_exit_angle_deg = Some(90);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: lht_angle,
            },
            550,
            &mut eng,
            0.55,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "RoundaboutAngle:L:90".into(),
                distance_m: 140,
                road: None,
                speed_limit_kph: None,
            })
        );

        let mut junc_angle =
            base_route_guidance(CarPlayRouteState::Active, CarPlayManeuverType::Straight);
        junc_angle.distance_to_maneuver_m = Some(130);
        junc_angle.junction_type = Some(1);
        junc_angle.junction_exit_angle_deg = Some(-45);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: junc_angle,
            },
            575,
            &mut eng,
            0.575,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "RoundaboutAngle:R:-45".into(),
                distance_m: 130,
                road: None,
                speed_limit_kph: None,
            })
        );

        let mut exit_only = base_route_guidance(
            CarPlayRouteState::Active,
            CarPlayManeuverType::RoundaboutExit { exit_number: 0 },
        );
        exit_only.distance_to_maneuver_m = Some(120);
        exit_only.driving_side_left = Some(true);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: exit_only,
            },
            590,
            &mut eng,
            0.59,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "RoundaboutExit:L:1".into(),
                distance_m: 120,
                road: None,
                speed_limit_kph: None,
            })
        );

        // 5. `Rerouting` with `NoTurn` + `None` distance keeps HUD quiet/unchanged;
        //    `Rerouting` with a real maneuver passes through normally.
        let quiet_reroute =
            base_route_guidance(CarPlayRouteState::Rerouting, CarPlayManeuverType::NoTurn);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: quiet_reroute,
            },
            600,
            &mut eng,
            0.6,
        );
        assert!(subsys.outbox_hal.is_empty());

        let mut active_reroute =
            base_route_guidance(CarPlayRouteState::Rerouting, CarPlayManeuverType::Left);
        active_reroute.distance_to_maneuver_m = Some(90);
        active_reroute.road_name = Some("State St".into());
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: active_reroute,
            },
            650,
            &mut eng,
            0.65,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "Left".into(),
                distance_m: 90,
                road: Some("State St".into()),
                speed_limit_kph: None,
            })
        );

        // 6. `Arrived` emits `Arrive` / `ArriveLeft` / `ArriveRight` with destination fallback!
        let mut arrived =
            base_route_guidance(CarPlayRouteState::Arrived, CarPlayManeuverType::Arrive);
        arrived.destination_name = Some("Home".into());
        arrived.road_name = Some("Maple St".into());
        arrived.speed_limit_kph = Some(40);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance { guidance: arrived },
            700,
            &mut eng,
            0.7,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "Arrive".into(),
                distance_m: 0,
                road: Some("Home".into()),
                speed_limit_kph: Some(40),
            })
        );

        let mut arrived_left =
            base_route_guidance(CarPlayRouteState::Arrived, CarPlayManeuverType::Arrive);
        arrived_left.maneuver_raw_code = Some(24);
        arrived_left.road_name = Some("Maple St".into());
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: arrived_left,
            },
            720,
            &mut eng,
            0.72,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "ArriveLeft".into(),
                distance_m: 0,
                road: Some("Maple St".into()),
                speed_limit_kph: None,
            })
        );

        let mut arrived_right =
            base_route_guidance(CarPlayRouteState::Arrived, CarPlayManeuverType::ArriveRight);
        arrived_right.maneuver_raw_code = Some(25);
        arrived_right.destination_name = Some("Coffee Shop".into());
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: arrived_right,
            },
            740,
            &mut eng,
            0.74,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav {
                source: HudGuidanceSource::Carplay,
                maneuver: "ArriveRight".into(),
                distance_m: 0,
                road: Some("Coffee Shop".into()),
                speed_limit_kph: None,
            })
        );

        // 7. `Cancelled` clears once; repeat `NotSet` / `Paused` does NOT spam `ClearHud`.
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: base_route_guidance(
                    CarPlayRouteState::Cancelled,
                    CarPlayManeuverType::NoTurn,
                ),
            },
            800,
            &mut eng,
            0.8,
        );
        assert_eq!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::ClearHud {
                source: HudGuidanceSource::Carplay,
            })
        );
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: base_route_guidance(
                    CarPlayRouteState::NotSet,
                    CarPlayManeuverType::NoTurn,
                ),
            },
            850,
            &mut eng,
            0.85,
        );
        assert!(subsys.outbox_hal.is_empty());

        // 8. `SessionState { connected: false }` auto-clears active CarPlay HUD exactly once!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            900,
            &mut eng,
            0.9,
        );
        subsys.outbox_hal.clear();
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance { guidance: active },
            950,
            &mut eng,
            0.95,
        );
        assert!(matches!(
            subsys.outbox_hal.pop_front(),
            Some(HalCommand::SetHudNav { .. })
        ));
        subsys.outbox_hal.clear();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            1_000,
            &mut eng,
            1.0,
        );
        let clear_count = subsys
            .outbox_hal
            .iter()
            .filter(|c| {
                matches!(
                    c,
                    HalCommand::ClearHud {
                        source: HudGuidanceSource::Carplay
                    }
                )
            })
            .count();
        assert_eq!(clear_count, 1);

        // Repeated disconnect must NOT emit another `ClearHud`.
        subsys.outbox_hal.clear();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            1_050,
            &mut eng,
            1.05,
        );
        assert!(subsys.outbox_hal.is_empty());
    }

    #[test]
    fn set_audio_output_ready_pre_acc_edge_dedup_and_reconnect_resync() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Stealth Pre-Wake before control.sock connects: stores ready=false without queueing.
        subsys.set_audio_output_ready(false);
        assert!(!subsys.is_audio_output_ready());
        assert!(subsys.outbox_continuity.is_empty());

        // 2. control.sock connects -> immediately pushes SetAudioOutputReady { ready: false }.
        subsys.on_continuity_connected();
        let ready_cmds: Vec<bool> = subsys
            .outbox_continuity
            .iter()
            .filter_map(|c| match c {
                ContinuityCommand::SetAudioOutputReady { ready } => Some(*ready),
                _ => None,
            })
            .collect();
        assert_eq!(ready_cmds, vec![false]);

        // 3. Follow-up Hello and duplicate set_audio_output_ready(false) must NOT spam.
        subsys.outbox_continuity.clear();
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.4.1".into(),
                capabilities: vec![],
            },
            100,
            &mut eng,
            0.1,
        );
        subsys.set_audio_output_ready(false);
        assert!(subsys.outbox_continuity.is_empty());

        // 4. ACC-ON -> emits SetAudioOutputReady { ready: true } once (deduplicated).
        subsys.set_audio_output_ready(true);
        subsys.set_audio_output_ready(true);
        let ready_cmds: Vec<bool> = subsys
            .outbox_continuity
            .iter()
            .filter_map(|c| match c {
                ContinuityCommand::SetAudioOutputReady { ready } => Some(*ready),
                _ => None,
            })
            .collect();
        assert_eq!(ready_cmds, vec![true]);

        // 5. cprxd disconnect + reconnect via Hello resyncs exact current state (`true`).
        subsys.on_continuity_disconnected(500, &mut eng, 0.5);
        subsys.outbox_continuity.clear();
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "cprxd-0.4.1".into(),
                capabilities: vec![],
            },
            600,
            &mut eng,
            0.6,
        );
        let ready_cmds: Vec<bool> = subsys
            .outbox_continuity
            .iter()
            .filter_map(|c| match c {
                ContinuityCommand::SetAudioOutputReady { ready } => Some(*ready),
                _ => None,
            })
            .collect();
        assert_eq!(ready_cmds, vec![true]);
    }

    #[test]
    fn lazy_take_screen_idle_trigger_post_idr_reveal_failsafe_and_reverse_preempt() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let _ = subsys.on_carplay_video_frame(1, 100, &mut eng, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 1. Switch away to FM -> Screen TCP stays HOT initially (zero immediate Take(Accessory)!).
        subsys.outbox_continuity.clear();
        eng.handle_input(KodoInput::GoScreen(Screen::Fm), 1.0);
        subsys.sync_local_screen_owner(Screen::Fm, 1_000, &mut eng, 1.0);
        assert!(subsys.outbox_continuity.is_empty());
        assert!(!subsys.is_screen_taken_by_accessory());

        // Short visit (< 2 s) returns immediately hot without post-IDR gating.
        subsys.tick(2_500, &mut eng, 2.5);
        assert!(subsys.outbox_continuity.is_empty());
        subsys.focus_carplay(false, 2_600, &mut eng, 2.6);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_awaiting_post_idr_reveal());

        // 2. Stay away >= 2 s on FM -> emits Take(Accessory) once.
        subsys.outbox_continuity.clear();
        eng.handle_input(KodoInput::GoScreen(Screen::Fm), 3.0);
        subsys.sync_local_screen_owner(Screen::Fm, 3_000, &mut eng, 3.0);
        assert!(subsys.outbox_continuity.is_empty());
        subsys.tick(4_999, &mut eng, 4.999);
        assert!(!subsys.is_screen_taken_by_accessory());
        subsys.tick(5_000, &mut eng, 5.0);
        assert!(subsys.is_screen_taken_by_accessory());
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Accessory)
        )));

        // 3. Return to CarPlay while screen_taken_by_accessory == true:
        //    emits Take(Controller) + RequestKeyframe AND holds native FM screen crisp until fresh IDR!
        subsys.outbox_continuity.clear();
        subsys.focus_carplay(false, 6_000, &mut eng, 6.0);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(
            eng.frame().screen,
            Screen::Fm,
            "post-IDR reveal gate must hold outgoing native screen crisp before fresh IDR"
        );
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Controller)
        )));
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );

        // Stale frame_gen == 1 and ModesChanged(Controller) MUST NOT prematurely drop the reveal gate!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: mode_snapshot(Entity::Controller, Entity::Controller, false),
            },
            6_050,
            &mut eng,
            6.05,
        );
        assert!(!subsys.on_carplay_video_frame(1, 6_100, &mut eng, 6.1));
        assert!(!subsys.on_video_stream_live(true, 6_120, &mut eng, 6.12));
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Fm);

        // Fresh decoded frame_gen == 2 immediately clears the gate and enters CarPlay!
        assert!(subsys.on_carplay_video_frame(2, 6_250, &mut eng, 6.25));
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 4. Delayed/dropped IDR hits bounded 1500 ms fail-safe timeout and still enters CarPlay.
        eng.handle_input(KodoInput::GoScreen(Screen::Home), 10.0);
        subsys.sync_local_screen_owner(Screen::Home, 10_000, &mut eng, 10.0);
        subsys.tick(12_000, &mut eng, 12.0);
        assert!(subsys.is_screen_taken_by_accessory());
        subsys.focus_carplay(false, 13_000, &mut eng, 13.0);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);
        subsys.tick(14_499, &mut eng, 14.499);
        assert!(subsys.is_awaiting_post_idr_reveal());
        subsys.tick(14_500, &mut eng, 14.5);
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 5. FMVSS 111 Reverse preempts post-IDR reveal wait immediately (0 ms) and never triggers
        //    Take(Accessory) during Reverse.
        eng.handle_input(KodoInput::GoScreen(Screen::Settings), 20.0);
        subsys.sync_local_screen_owner(Screen::Settings, 20_000, &mut eng, 20.0);
        subsys.tick(22_000, &mut eng, 22.0);
        assert!(subsys.is_screen_taken_by_accessory());
        subsys.focus_carplay(false, 23_000, &mut eng, 23.0);
        assert!(subsys.is_awaiting_post_idr_reveal());
        subsys.sync_reverse_state(true, 23_100, &mut eng, 23.1);
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Reverse);
        subsys.sync_reverse_state(false, 25_000, &mut eng, 25.0);
        assert!(!subsys.is_screen_taken_by_accessory());

        // 6. CarPlay disconnect resets ScreenTakenByAccessory cleanly.
        eng.handle_input(KodoInput::GoScreen(Screen::Home), 30.0);
        subsys.sync_local_screen_owner(Screen::Home, 30_000, &mut eng, 30.0);
        subsys.tick(32_000, &mut eng, 32.0);
        assert!(subsys.is_screen_taken_by_accessory());
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            32_500,
            &mut eng,
            32.5,
        );
        assert!(!subsys.is_screen_taken_by_accessory());
        assert!(!subsys.is_awaiting_post_idr_reveal());
    }

    #[test]
    fn lazy_take_screen_borrow_reverse_unborrow_wake_and_reverse_exit_never_wedge() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let _ = subsys.on_carplay_video_frame(1, 100, &mut eng, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // Settle away on Home >= 2 s -> ScreenTakenByAccessory.
        eng.handle_input(KodoInput::GoScreen(Screen::Home), 1.0);
        subsys.sync_local_screen_owner(Screen::Home, 1_000, &mut eng, 1.0);
        subsys.tick(3_000, &mut eng, 3.0);
        assert!(subsys.is_screen_taken_by_accessory());

        // 1. Incoming Phone Call / Siri Borrow while in ScreenTakenByAccessory MUST reset
        //    lazy_take so engaging hardware Reverse during the call emits Borrow(Accessory)!
        subsys.outbox_continuity.clear();
        let mut call_borrow = mode_snapshot(Entity::Controller, Entity::Accessory, true);
        call_borrow.phone_call = Some(Entity::Controller);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: call_borrow,
            },
            3_500,
            &mut eng,
            3.5,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_screen_taken_by_accessory());

        subsys.outbox_continuity.clear();
        subsys.sync_reverse_state(true, 3_600, &mut eng, 3.6);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert!(
            subsys.outbox_continuity.iter().any(|c| matches!(
                c,
                ContinuityCommand::ChangeModes { request }
                    if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Borrow && s.entity == Entity::Accessory)
            )),
            "Reverse during BorrowedByController must emit Borrow(Accessory)"
        );
        subsys.sync_reverse_state(false, 3_900, &mut eng, 3.9);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_screen_taken_by_accessory());

        // 2. Borrow -> Unborrow back to Home with permanent Accessory owner re-enters
        //    ScreenTakenByAccessory cleanly (so returning later still gates on fresh IDR).
        let unborrow_acc = mode_snapshot(Entity::Accessory, Entity::Accessory, false);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: unborrow_acc,
            },
            4_100,
            &mut eng,
            4.1,
        );
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_screen_taken_by_accessory());

        // 3. Borrow -> Unborrow back to Home when permanent owner is Controller restarts idle count
        //    and eventually triggers Take(Accessory) again after >= 2 s.
        let mut siri_borrow = mode_snapshot(Entity::Controller, Entity::Controller, true);
        siri_borrow.speech = Some(greenlight_carplay::SpeechState {
            entity: Entity::Controller,
            mode: greenlight_carplay::SpeechMode::Speaking,
        });
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: siri_borrow,
            },
            4_300,
            &mut eng,
            4.3,
        );
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_screen_taken_by_accessory());

        subsys.outbox_continuity.clear();
        let unborrow_ctrl = mode_snapshot(Entity::Controller, Entity::Controller, false);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: unborrow_ctrl,
            },
            4_500,
            &mut eng,
            4.5,
        );
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(!subsys.is_screen_taken_by_accessory());
        subsys.tick(6_500, &mut eng, 6.5);
        assert!(
            subsys.is_screen_taken_by_accessory(),
            "away idle timer must resume after Borrow->Unborrow when permanent owner is Controller"
        );

        // 4. Wake from sleep straight into CarPlay after ScreenTakenByAccessory MUST reset
        //    lazy_take so future away visits still arm the idle timer.
        subsys.on_sleep_or_dark();
        assert!(subsys.is_screen_taken_by_accessory());
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 7.0);
        subsys.on_wake_from_sleep(7_000, &mut eng, 7.0);
        assert!(
            !subsys.is_screen_taken_by_accessory(),
            "on_wake_from_sleep into CarPlay must reset ScreenTakenByAccessory"
        );
        eng.handle_input(KodoInput::GoScreen(Screen::Fm), 7.1);
        subsys.sync_local_screen_owner(Screen::Fm, 7_100, &mut eng, 7.1);
        assert!(!subsys.is_screen_taken_by_accessory());
        subsys.tick(9_100, &mut eng, 9.1);
        assert!(
            subsys.is_screen_taken_by_accessory(),
            "leaving CarPlay after wake must trigger Take(Accessory) again"
        );

        // 5. Hardware Reverse exit landing on Screen::CarPlay without prior Borrow MUST reset
        //    lazy_take as well.
        subsys.sync_reverse_state(true, 9_200, &mut eng, 9.2);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        // Simulate cold/veil Reverse exit landing directly on CarPlay.
        eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 9.3);
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 9.3);
        eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 9.35);
        subsys.sync_reverse_state(false, 9_400, &mut eng, 9.4);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(
            !subsys.is_screen_taken_by_accessory(),
            "Reverse exit landing on CarPlay must reset ScreenTakenByAccessory"
        );
    }

    #[test]
    fn lazy_take_screen_short_home_and_sync_local_screen_owner_post_idr_gating() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let _ = subsys.on_carplay_video_frame(1, 100, &mut eng, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );

        // Settle on Home Stop 0 past the 2 s lazy threshold -> ScreenTakenByAccessory.
        eng.handle_input(KodoInput::GoScreen(Screen::Home), 1.0);
        subsys.sync_local_screen_owner(Screen::Home, 1_000, &mut eng, 1.0);
        subsys.tick(3_000, &mut eng, 3.0);
        assert!(subsys.is_screen_taken_by_accessory());
        assert_eq!(eng.frame().screen, Screen::Home);

        // 1. Short-press physical Home on Home Stop 0 MUST hold Home crisp at 1.0 alpha while
        //    waiting for a fresh post-IDR frame (never flash stale CarPlay buffer first!).
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Home, true, 3_500, &mut eng, 3.5);
        subsys.handle_button(CarKey::Home, false, 3_550, &mut eng, 3.55);
        assert_eq!(
            eng.frame().screen,
            Screen::Home,
            "short-press Home must hold Home crisp until fresh IDR lands"
        );
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert!(eng.is_pending_carplay_foreground());
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Controller)
        )));
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );

        // Stale frame_gen=1 does not release gate; fresh frame_gen=2 switches to CarPlay cleanly!
        assert!(!subsys.on_carplay_video_frame(1, 3_600, &mut eng, 3.6));
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.on_carplay_video_frame(2, 3_720, &mut eng, 3.72));
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(!eng.is_pending_carplay_foreground());

        // 2. If a caller ALREADY moved `engine` onto Screen::CarPlay before calling
        //    `sync_local_screen_owner(Screen::CarPlay)` or `focus_carplay(...)`, neither may arm
        //    `AwaitingPostIdrReveal` / `pending_carplay_foreground` while already on CarPlay!
        eng.handle_input(KodoInput::GoScreen(Screen::Fm), 10.0);
        subsys.sync_local_screen_owner(Screen::Fm, 10_000, &mut eng, 10.0);
        subsys.tick(12_000, &mut eng, 12.0);
        assert!(subsys.is_screen_taken_by_accessory());

        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 12.5);
        subsys.sync_local_screen_owner(Screen::CarPlay, 12_500, &mut eng, 12.5);
        assert!(!subsys.is_screen_taken_by_accessory());
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(!eng.is_pending_carplay_foreground());

        // Same invariant for `focus_carplay` when caller already moved `engine` onto Screen::CarPlay.
        eng.handle_input(KodoInput::GoScreen(Screen::Fm), 15.0);
        subsys.sync_local_screen_owner(Screen::Fm, 15_000, &mut eng, 15.0);
        subsys.tick(17_000, &mut eng, 17.0);
        assert!(subsys.is_screen_taken_by_accessory());
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 17.5);
        subsys.focus_carplay(false, 17_500, &mut eng, 17.5);
        assert!(!subsys.is_screen_taken_by_accessory());
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(!eng.is_pending_carplay_foreground());
    }

    #[test]
    fn lazy_take_screen_native_ui_commander_touch_and_back_honor_post_idr_gate() {
        use greenlight_kodo::layout::{HIT_HOME_CARPLAY_STATUS, HIT_SUB_CARPLAY_STATUS};
        use greenlight_kodo::state::{KodoAction, TouchEventKind};

        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let mut frame_gen = 1u64;
        let _ = subsys.on_carplay_video_frame(frame_gen, 100, &mut eng, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );

        let drain_focus = |eng: &mut KodoEngine,
                           subsys: &mut GuestSubsystems,
                           now_ms: u64,
                           now_s: f64|
         -> usize {
            let mut focused = 0usize;
            let actions: Vec<KodoAction> = eng.drain_actions().collect();
            for act in actions {
                if let KodoAction::FocusCarPlay { deep_link_maps } = act {
                    subsys.focus_carplay(deep_link_maps, now_ms, eng, now_s);
                    focused += 1;
                }
            }
            focused
        };

        let settle_taken =
            |eng: &mut KodoEngine, subsys: &mut GuestSubsystems, scr: Screen, t_ms: u64| {
                let t_s = (t_ms as f64) / 1000.0;
                eng.handle_input(KodoInput::GoScreen(scr), t_s);
                let _ = eng.drain_actions().count();
                subsys.sync_local_screen_owner(scr, t_ms, eng, t_s);
                subsys.tick(t_ms + 2_000, eng, t_s + 2.0);
                assert!(subsys.is_screen_taken_by_accessory());
                assert!(eng.carplay_post_idr_gate());
            };

        // 1. CommanderPush on Home Stop 0 holds Home crisp until fresh IDR lands!
        settle_taken(&mut eng, &mut subsys, Screen::Home, 1_000);
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 3.2);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(drain_focus(&mut eng, &mut subsys, 3_200, 3.2), 1);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert!(!subsys.on_carplay_video_frame(frame_gen, 3_250, &mut eng, 3.25));
        assert_eq!(eng.frame().screen, Screen::Home);
        frame_gen += 1;
        assert!(subsys.on_carplay_video_frame(frame_gen, 3_320, &mut eng, 3.32));
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!eng.carplay_post_idr_gate());

        // 2. Back from Native Home holds Home crisp until fresh IDR lands!
        settle_taken(&mut eng, &mut subsys, Screen::Home, 10_000);
        eng.handle_input(KodoInput::KeyPress(HardKey::Back), 12.2);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(drain_focus(&mut eng, &mut subsys, 12_200, 12.2), 1);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_awaiting_post_idr_reveal());
        frame_gen += 1;
        assert!(subsys.on_carplay_video_frame(frame_gen, 12_350, &mut eng, 12.35));
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 3. Touch tap on Home top-left CarPlay pill holds Home crisp until fresh IDR lands!
        settle_taken(&mut eng, &mut subsys, Screen::Home, 20_000);
        let (hx, hy) = HIT_HOME_CARPLAY_STATUS.center();
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: hx,
                y: hy,
            },
            22.2,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: hx,
                y: hy,
            },
            22.22,
        );
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(drain_focus(&mut eng, &mut subsys, 22_220, 22.22), 1);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_awaiting_post_idr_reveal());
        frame_gen += 1;
        assert!(subsys.on_carplay_video_frame(frame_gen, 22_350, &mut eng, 22.35));
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        // 4. Touch tap on Settings & FM top-right CarPlay pills holds native screen crisp!
        let (sx, sy) = HIT_SUB_CARPLAY_STATUS.center();
        for (idx, scr) in [Screen::Settings, Screen::Fm].into_iter().enumerate() {
            let base_ms = 30_000 + (idx as u64) * 10_000;
            let tap_s = ((base_ms + 2_200) as f64) / 1000.0;
            settle_taken(&mut eng, &mut subsys, scr, base_ms);
            eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Down,
                    x: sx,
                    y: sy,
                },
                tap_s,
            );
            eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Up,
                    x: sx,
                    y: sy,
                },
                tap_s + 0.02,
            );
            assert_eq!(eng.frame().screen, scr);
            assert_eq!(
                drain_focus(&mut eng, &mut subsys, base_ms + 2_220, tap_s + 0.02),
                1
            );
            assert_eq!(eng.frame().screen, scr);
            assert!(subsys.is_awaiting_post_idr_reveal());
            frame_gen += 1;
            assert!(subsys.on_carplay_video_frame(
                frame_gen,
                base_ms + 2_350,
                &mut eng,
                tap_s + 0.15
            ));
            assert_eq!(eng.frame().screen, Screen::CarPlay);
        }
    }

    #[test]
    fn lazy_take_screen_buttons_during_awaiting_post_idr_never_bypass_gate() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let _ = subsys.on_carplay_video_frame(1, 100, &mut eng, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut eng,
            0.1,
        );

        // Settle on Home Stop 0 past 2 s -> ScreenTakenByAccessory.
        eng.handle_input(KodoInput::GoScreen(Screen::Home), 1.0);
        subsys.sync_local_screen_owner(Screen::Home, 1_000, &mut eng, 1.0);
        subsys.tick(3_000, &mut eng, 3.0);
        assert!(subsys.is_screen_taken_by_accessory());

        // 1. Favorites first press arms AwaitingPostIdrReveal; second press (double-tap cancel)
        //    MUST cancel cleanly back to ScreenTakenByAccessory + re-emit Take(Accessory) without
        //    jumping onto the stale CarPlay frame!
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Favorites, true, 3_100, &mut eng, 3.1);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);

        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Favorites, true, 3_200, &mut eng, 3.2);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(subsys.is_screen_taken_by_accessory());
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Accessory)
        )));

        // 2. Back on Home while AwaitingPostIdrReveal cancels cleanly back to ScreenTakenByAccessory
        //    + Take(Accessory) without forwarding HardKey::Back to Kodo!
        subsys.outbox_directives.clear();
        subsys.handle_button(CarKey::Favorites, true, 3_400, &mut eng, 3.4);
        assert!(subsys.is_awaiting_post_idr_reveal());
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();
        subsys.handle_button(CarKey::Back, true, 3_500, &mut eng, 3.5);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.is_screen_taken_by_accessory());
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(subsys.outbox_directives.is_empty());
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Accessory)
        )));

        // 3. Short-press Home on Home Stop 0 while AwaitingPostIdrReveal preserves the reveal gate
        //    and NEVER slams onto stale CarPlay!
        subsys.handle_button(CarKey::Favorites, true, 3_700, &mut eng, 3.7);
        assert!(subsys.is_awaiting_post_idr_reveal());
        subsys.handle_button(CarKey::Home, true, 3_800, &mut eng, 3.8);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);
        subsys.handle_button(CarKey::Home, false, 3_850, &mut eng, 3.85);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);

        // 4. Nav targeting CarPlay while AwaitingPostIdrReveal preserves gate & sends RequestUi(maps:) + RequestKeyframe.
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Nav, true, 3_900, &mut eng, 3.9);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::RequestUi { url } if url == "maps:"
        )));
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );

        // 5. Music targeting CarPlay (main_audio == Controller) while AwaitingPostIdrReveal preserves
        //    gate & sends RequestUi(nowplaying:) + RequestKeyframe.
        let mut snap = mode_snapshot(Entity::Controller, Entity::Controller, false);
        snap.main_audio_owner = Entity::Controller;
        snap.main_audio_permanent_owner = Entity::Controller;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: snap },
            3_950,
            &mut eng,
            3.95,
        );
        subsys.outbox_continuity.clear();
        subsys.handle_button(CarKey::Music, true, 4_000, &mut eng, 4.0);
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert_eq!(eng.frame().screen, Screen::Home);
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::RequestUi { url } if url == "nowplaying:"
        )));
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestKeyframe))
        );

        // Fresh IDR frame_gen=2 finally reveals CarPlay cleanly!
        assert!(subsys.on_carplay_video_frame(2, 4_120, &mut eng, 4.12));
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_awaiting_post_idr_reveal());
    }

    #[test]
    fn continuity_time_observation_and_disconnect_queue_phone_time_updates() {
        use greenlight_carplay::TimeObservationSource;

        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        subsys.on_continuity_event(
            ContinuityEvent::TimeObservation {
                source: TimeObservationSource::Iap2DeviceTime,
                valid: true,
                observed_mono_ms: 1_234,
                utc_ms: Some(1_765_315_200_000),
                utc_offset_min: Some(-360),
                dst_offset_min: Some(0),
                uncertainty_ms: Some(1_000),
            },
            1_240,
            &mut eng,
            1.24,
        );
        let updates: Vec<_> = subsys.drain_phone_time_updates().collect();
        assert_eq!(
            updates,
            vec![PhoneTimeUpdate::Observation(PhoneTimeObservation {
                source: TimeObservationSource::Iap2DeviceTime,
                valid: true,
                observed_mono_ms: 1_234,
                utc_ms: Some(1_765_315_200_000),
                utc_offset_min: Some(-360),
                dst_offset_min: Some(0),
                uncertainty_ms: Some(1_000),
            })]
        );

        // Session disconnect queues `PhoneTimeUpdate::Disconnected`.
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            2_000,
            &mut eng,
            2.0,
        );
        assert_eq!(
            subsys.drain_phone_time_updates().collect::<Vec<_>>(),
            vec![PhoneTimeUpdate::Disconnected]
        );

        // Continuity socket EOF also queues `PhoneTimeUpdate::Disconnected`.
        subsys.on_continuity_disconnected(3_000, &mut eng, 3.0);
        assert_eq!(
            subsys.drain_phone_time_updates().collect::<Vec<_>>(),
            vec![PhoneTimeUpdate::Disconnected]
        );
    }

    #[test]
    fn location_control_disconnect_clears_streaming_and_mask_fail_closed() {
        let mut eng = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // Enable selective LocationControl even without an active CarPlay session, then drop
        // `/run/cprxd/control.sock`: BOTH `location_streaming` and `location_mask` must reset!
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: true,
                mask: NmeaSentenceMask {
                    gpgga: true,
                    gprmc: true,
                    gpvtg: false,
                    gphdt: false,
                },
            },
            1_000,
            &mut eng,
            1.0,
        );
        assert!(subsys.location_streaming);
        assert!(subsys.location_mask.gpgga && subsys.location_mask.gprmc);

        subsys.on_continuity_disconnected(1_500, &mut eng, 1.5);
        assert!(!subsys.location_streaming);
        assert_eq!(subsys.location_mask, NmeaSentenceMask::empty());

        // Subsequent valid GNSS fix MUST NOT emit `SendLocation` after disconnect.
        subsys.outbox_continuity.clear();
        let obs = GnssFixObservation {
            observed_mono_ms: 2_000,
            utc_ms: Some(1_765_315_200_000),
            fix_quality: MzdGnssFixQuality::Gps,
            satellites: 9,
            lat_e7: Some(430_747_000),
            lon_e7: Some(-894_012_000),
            alt_mm: Some(266_000),
            geoid_sep_mm: Some(-34_000),
            speed_cm_s: Some(640),
            heading_mdeg: Some(180_500),
            hdop_e2: Some(90),
            nmea_sentences: Vec::new(),
        };
        assert!(matches!(
            subsys.on_gnss_fix(&obs, 2_000),
            GnssMapsAction::Fix { .. }
        ));
        assert!(
            !subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::SendLocation { .. })),
            "must not emit SendLocation after continuity disconnect"
        );

        // Re-enable LocationControl with active=false and bogus mask bits -> mask forced zero!
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: false,
                mask: NmeaSentenceMask::all(),
            },
            2_500,
            &mut eng,
            2.5,
        );
        assert!(!subsys.location_streaming);
        assert_eq!(subsys.location_mask, NmeaSentenceMask::empty());
    }
}
