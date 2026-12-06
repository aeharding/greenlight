//! `greenlight-aa` — Clean-Room Pure-Rust Wireless Android Auto (AAP) & Pluggable Projection Switcher
//!
//! Architecture:
//! - [`wpp`]: Bluetooth RFCOMM Wi-Fi Projection Bootstrap (SDP UUID `4de17a00-52cb-11e6-bdf4-0800200c9a66`,
//!   TCP `:5277` endpoint advertisement, AP credentials, and BT A2DP-block / HFP-keepalive directives).
//! - [`frame`]: AAP multiplexed binary framing (`FIRST`/`LAST`/`CONTROL`/`ENCRYPTED` flags,
//!   16 KiB automatic fragmentation, bounded 1 MiB per-channel reassembly, and pluggable [`frame::AapCipher`]).
//! - [`channels`]: Control channel, Mazda Gen-1 `800×480@60` + Coolwalk DPI (`160`/`120`/`110`)
//!   `ServiceDiscoveryResponse`, audio focus arbitration, vehicle sensors, and Mazda ADD HUD nav translation.
//! - [`video`]: H.264 Annex-B video sink (`VideoSink`) + [`video::VpuPipeVideoSink`] matching the exact
//!   `greenlight-vpu` (`CODA960` DMABUF -> `/run/greenlight/video.sock`) length-prefixed pipe contract.
//! - [`input`]: Gearhead `"Fling fix"` compliant 10-slot multi-touch + Mazda Commander rotary/D-pad/SWC
//!   encoder with guaranteed release-on-focus-loss hygiene.
//! - [`session`]: Sans-I/O [`session::AaSession`] implementing both `greenlight_hal::ProjectionProvider`
//!   and [`switcher::ManagedProjectionProvider`].
//! - [`switcher`]: [`switcher::ProjectionSwitcher`] providing `< 50 ms` atomic plane + audio focus swaps
//!   between concurrent warm Wireless CarPlay and Wireless Android Auto sessions with unconditional
//!   `0 ms` FMVSS 111 Backup Camera preemption.
//! - [`tcp_tuning`]: Mazda Gen-1 TCP `:5277` tuning (`TCP_NODELAY`, 256 KiB `SO_RCVBUF`, one-shot
//!   `TCP_QUICKACK` flush) and pre-TLS wall-clock sanity check.

pub mod channels;
pub mod frame;
pub mod input;
pub mod proto;
pub mod session;
pub mod switcher;
pub mod tcp_tuning;
pub mod video;
pub mod wpp;

pub use channels::{DisplayDensity, HeadUnitProfile, SensorType, VehicleSensorSnapshot};
pub use frame::{
    AapCipher, AapDeframer, AapMessage, FrameError, LoopbackTestCipher, TlsFramePolicy,
};
pub use input::{AaInputEncoder, AaInputReport, MAX_TOUCH_SLOTS, MAZDA_SUPPORTED_KEYCODES};
pub use session::{AaError, AaEvent, AaSession, AaSessionState, AudioSink, NullAudioSink};
pub use switcher::{
    ManagedProjectionProvider, PlaneSwapAction, ProjectionFocusMode, ProjectionSurface,
    ProjectionSwitcher, SwitchOutcome,
};
pub use video::{AaVideoChannel, H264NalInfo, VideoFocusMode, VideoSink, VpuPipeVideoSink};
pub use wpp::{
    AAP_TCP_PORT, AccessPointType, WPP_RFCOMM_UUID, WifiApConfig, WifiSecurityMode, WppAction,
    WppBootstrapSession, WppFrameDecoder, WppMessage, WppState,
};
