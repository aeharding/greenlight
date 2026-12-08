//! Greenlight OS CarPlay Continuity & iAP2 Bridge (`greenlight-carplay`).
//!
//! Pure-Rust, clean-room Layer 2 crate bridging Apple CarPlay sessions
//! (`greenlight-carplay-rx`) with `greenlight-daemon`, `greenlight-kodo`, and
//! `greenlight-hal` v1:
//!
//! - [`modes`]: Apple CarPlay Modes & Resource Arbitration (`screen`, `mainAudio`,
//!   `turnByTurn`, `phoneCall`, `speech`) with Take vs. Borrow/Unborrow semantics,
//!   FMVSS 111 Reverse camera safety priority, and the smart physical Commander button
//!   router (short/long `Home`, `Music`, `Nav`, `Favorites`, `Back`).
//! - [`ipc`]: Versioned Unix-socket / localhost UDP NDJSON continuity protocol between
//!   `greenlight-carplay-rx` and `greenlightd`, covering VIP `0x00e0` `SetNightMode`
//!   sync, brushed-silver Mazda OEM return icon loader/validator (`120`/`180`/`256px`
//!   PNGs), CarPlay Turn-by-Turn -> `greenlight_hal::HudCommand` mapper, and active
//!   phone-call monotonic duration tracking for Kodo's `(400, 34)` mid-call timer.
//! - [`location`]: Strict NMEA 0183 (`$GPGGA`, `$GPRMC`, `$GPVTG` with XOR checksums)
//!   and Apple iAP2 `LocationInformation` binary framing + deterministic bench mock
//!   GNSS feed to suppress indoor iOS `locationd` Wi-Fi scans.

pub mod conformance;
pub mod hid;
pub mod ipc;
pub mod location;
pub mod modes;

#[cfg(test)]
mod tests;

pub use conformance::{
    contains_sps_pps_idr, encode_vpu_frame, has_annex_b_start_code, read_vpu_frame,
    synthetic_sps_pps_idr_frame, write_vpu_frame, LegacyHidDatagram, LegacyHidError,
    MockCarPlayReceiver, ReceiverEnvSpec, SoftHomePulseRecord, VpuStreamError,
    AC_HOME_PULSE_MIN_MS, CARPLAY_DISPLAY_HEIGHT, CARPLAY_DISPLAY_WIDTH, CARPLAY_FOCUS_GRACE_MS,
    DEFAULT_VPU_STREAM_SOCK, MAX_LEGACY_HID_LINE_BYTES, MAX_VPU_FRAME_BYTES,
    REQUIRED_RECEIVER_ENV_VARS, VIDEO_DISCONNECT_GRACE_MS,
};
#[cfg(unix)]
pub use conformance::ConformanceHost;
pub use hid::{
    validate_hid_descriptor_byte_aligned, ActiveInputSource, CommanderHidReport,
    CommanderKnobProfile, HidDescriptorError, HidInputMode, MixedInputFocusTracker,
    PrimaryInputDevice,
};
pub use ipc::{
    format_call_duration_mm_ss, png_crc32, validate_png_header, CallDirection, CallStatus,
    CallTimerTracker, CarPlayCallState, CarPlayManeuverType, CarPlayRouteGuidance,
    CarPlayRouteState, ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError,
    ContinuityMessage, ContinuityUdpEndpoint, DistanceUnits, NightModeOverride, NightModeSync,
    OemIconAsset, OemIconDescriptor, OemIconError, OemIconSet, PngInfo, CONTINUITY_API_VERSION,
    DEFAULT_CARPLAY_CMD_UDP_ADDR, DEFAULT_CARPLAY_EVT_UDP_ADDR, DEFAULT_CONTINUITY_SOCKET_PATH,
    DEFAULT_CPRXD_CONTROL_SOCK, DEFAULT_CPRXD_HID_SOCK, DEFAULT_CPRXD_RUN_DIR,
    DEFAULT_OEM_ICON_LABEL, LEGACY_CARPLAY_HID_UDP_ADDR, MAX_NAV_GAIN_DB, MIN_NAV_GAIN_DB,
    OEM_ICON_FILENAMES, OEM_ICON_SIZES_PX,
};
#[cfg(unix)]
pub use ipc::{ContinuityUnixConn, ContinuityUnixServer};
pub use location::{
    bench_gps_enabled, bench_gps_enabled_from, decode_iap2_location_information,
    decode_iap2_start_location, decode_iap2_start_location_request, encode_gpgga, encode_gphdt,
    encode_gprmc, encode_gpvtg, encode_iap2_location_information, encode_iap2_start_location,
    encode_iap2_stop_location, encode_nmea_bundle, format_nmea_sentence, is_iap2_stop_location,
    nmea_checksum, verify_nmea_sentence, BenchLocationFeed, BenchLocationProfile, GnssFix,
    GnssFixQuality, Iap2LocationComponentConfig, LocationError, NmeaSentenceMask,
    StartLocationRequest, BENCH_GPS_ENV_VAR, IAP2_MSG_LOCATION_INFORMATION,
    IAP2_MSG_START_LOCATION_INFORMATION, IAP2_MSG_STOP_LOCATION_INFORMATION,
};
pub use modes::{
    AppStateKind, BorrowEntry, BorrowReason, ButtonRouter, ButtonRouterConfig, CarPlayHidAction,
    CarPlayUiUrl, CommanderHomeMapping, Entity, FavoritesMapping, ModeArbitrator,
    ModeChangeRequest, ModeEffect, ModeStateSnapshot, ModeTransferType, NativeDestination,
    ResourceConstraint, ResourceKind, ResourceTransfer, RouteAction, SpeechMode, SpeechState,
    DEFAULT_LONG_PRESS_MS, HID_CONSUMER_PAGE, HID_TELEPHONY_PAGE, HID_USAGE_AC_BACK,
    HID_USAGE_AC_HOME, HID_USAGE_DROP_CALL, HID_USAGE_HOOK_SWITCH, HID_USAGE_PLAY_PAUSE,
    HID_USAGE_SCAN_NEXT_TRACK, HID_USAGE_SCAN_PREV_TRACK, HID_USAGE_VOICE_COMMAND,
};
