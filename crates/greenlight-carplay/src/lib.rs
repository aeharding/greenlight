//! Greenlight OS CarPlay Continuity & iAP2 Bridge (`greenlight-carplay`).
//!
//! Pure-Rust, clean-room Layer 2 crate bridging Apple CarPlay sessions
//! (`cprxd`) with `greenlight-daemon`, `greenlight-kodo`, and `mzd-protocol`:
//!
//! - [`modes`]: Apple CarPlay Modes & Resource Arbitration (`screen`, `mainAudio`,
//!   `turnByTurn`, `phoneCall`, `speech`) with Take vs. Borrow/Unborrow semantics,
//!   FMVSS 111 Reverse camera safety priority, and the smart physical Commander button
//!   router (short/long `Home`, `Music`, `Nav`, `Favorites`, `Back`).
//! - [`ipc`]: Versioned Unix-socket NDJSON continuity protocol between
//!   `cprxd` (`/run/cprxd/control.sock`) and `greenlightd`, covering VIP `0x00e0` `SetNightMode`
//!   sync, brushed-silver Mazda OEM return icon loader/validator (`120`/`180`/`256px`
//!   PNGs), CarPlay Turn-by-Turn -> `HudCommand` mapper, and active phone-call
//!   monotonic duration tracking for Kodo's `(400, 34)` mid-call timer.
//! - [`location`]: Strict NMEA 0183 (`$GPGGA`, `$GPRMC`, `$GPVTG` with XOR checksums)
//!   and Apple iAP2 `LocationInformation` binary framing + deterministic bench mock
//!   GNSS feed to suppress indoor iOS `locationd` Wi-Fi scans.

pub mod ipc;
pub mod lazy_screen;
pub mod location;
pub mod modes;

#[cfg(test)]
mod tests;

pub use ipc::{
    CONTINUITY_API_VERSION, CallDirection, CallStatus, CallTimerTracker, CarPlayCallState,
    CarPlayManeuverType, CarPlayRouteGuidance, CarPlayRouteState, ContinuityCommand,
    ContinuityEnvelope, ContinuityEvent, ContinuityIpcError, ContinuityMessage,
    DEFAULT_CPRXD_CONTROL_SOCK, DEFAULT_CPRXD_HID_SOCK, DEFAULT_CPRXD_RUN_DIR,
    DEFAULT_OEM_ICON_LABEL, DistanceUnits, HidInputMode, MAX_NAV_GAIN_DB,
    MAX_OEM_ICON_TOTAL_IW10_BYTES, MIN_NAV_GAIN_DB, NightModeOverride, NightModeSync,
    OEM_ICON_FILENAMES, OEM_ICON_SIZES_PX, OemIconAsset, OemIconDescriptor, OemIconError,
    OemIconSet, PngInfo, TimeObservationSource, format_call_duration_mm_ss, png_crc32,
    validate_png_header,
};
#[cfg(unix)]
pub use ipc::{ContinuityUnixConn, ContinuityUnixServer};
pub use lazy_screen::{
    DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS, LAZY_TAKE_SCREEN_ENV_VAR, LazyReclaimAction,
    LazyTakeScreenConfig, LazyTakeScreenMachine, LazyTakeScreenPhase, LazyTakeTickAction,
    MAX_LAZY_TAKE_SCREEN_SECS, PostIdrFrameAction, parse_lazy_take_screen_secs,
};
pub use location::{
    BENCH_GPS_ENV_VAR, BenchLocationFeed, BenchLocationProfile, GnssFix, GnssFixQuality,
    IAP2_MSG_LOCATION_INFORMATION, IAP2_MSG_START_LOCATION_INFORMATION,
    IAP2_MSG_STOP_LOCATION_INFORMATION, Iap2LocationComponentConfig, LocationError,
    NmeaSentenceMask, StartLocationRequest, bench_gps_enabled, bench_gps_enabled_from,
    decode_iap2_location_information, decode_iap2_start_location,
    decode_iap2_start_location_request, encode_gpgga, encode_gphdt, encode_gprmc, encode_gpvtg,
    encode_iap2_location_information, encode_iap2_start_location, encode_iap2_stop_location,
    encode_nmea_bundle, format_nmea_sentence, is_iap2_stop_location, nmea_checksum,
    verify_nmea_sentence,
};
pub use modes::{
    AppStateKind, BorrowEntry, BorrowReason, ButtonRouter, ButtonRouterConfig, CarPlayHidAction,
    CarPlayUiUrl, CommanderHomeMapping, DEFAULT_LONG_PRESS_MS, Entity, FavoritesMapping,
    HID_CONSUMER_PAGE, HID_TELEPHONY_PAGE, HID_USAGE_AC_BACK, HID_USAGE_AC_HOME,
    HID_USAGE_DROP_CALL, HID_USAGE_HOOK_SWITCH, HID_USAGE_PLAY_PAUSE, HID_USAGE_SCAN_NEXT_TRACK,
    HID_USAGE_SCAN_PREV_TRACK, HID_USAGE_VOICE_COMMAND, ModeArbitrator, ModeChangeRequest,
    ModeEffect, ModeStateSnapshot, ModeTransferType, NativeDestination, ResourceConstraint,
    ResourceKind, ResourceTransfer, RouteAction, SpeechMode, SpeechState,
};
