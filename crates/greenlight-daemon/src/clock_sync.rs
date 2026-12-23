// SPDX-License-Identifier: GPL-3.0-or-later
//! Stock-parity standard Linux clock synchronization (`CLOCK_REALTIME` + `/dev/rtc0`).
//!
//! Combines Layer-1 hardware time observations (`HalEvent::TimeObservation`: GNSS, hardware RTC,
//! simulator) with Layer-2 CarPlay phone time (`ContinuityEvent::TimeObservation`: iAP2
//! `DeviceTimeUpdate` and AirPlay timing sync) using `mzd_protocol::time_helper::TimePolicyTracker`.
//!
//! Design invariants:
//! - Strictly monotonic (`CLOCK_MONOTONIC` ms) for all age, forward projection, and rate-limit
//!   math — completely immune to `CLOCK_REALTIME` steps.
//! - Normalizes `mzdd` / `mzd-vm` process-relative `observed_mono_ms` against `state.shm.mono_ms`
//!   into `greenlightd`'s `CLOCK_MONOTONIC` epoch before inserting into `TimePolicyTracker`.
//! - Priority order: `Gnss > Phone (Iap2DeviceTime > AirplayTimesync) > Rtc > Sim`.
//!   `TimeSource::VehicleBus` and `TimeSource::Unknown` are explicitly excluded.
//! - Hardware mutations (`clock_settime(2)` + `/dev/rtc0` `RTC_SET_TIME`) are enabled **only** on
//!   real Linux CMU hardware (`target_os = "linux"`, `!test`, `geteuid() == 0`, default
//!   `/run/mzd` runtime dir, no `MZD_SIM_DISPLAY_SHM`, non-virtual DRM device). Desktop sim,
//!   `mzd-vm`, CI runners, and tests never mutate host `CLOCK_REALTIME` or `/dev/rtc0`.
//! - Hardware `/dev/rtc0` write-back runs strictly for external authoritative sources (`Gnss` or
//!   `Phone`), never looping `Rtc -> Rtc` or `Sim -> Rtc`.

use greenlight_carplay::TimeObservationSource;
use mzd_protocol::time_helper::{BestTimeSelection, ClockSample, ClockSourceId, TimePolicyTracker};
use mzd_protocol::{TimeObservation, TimeSource};
use std::io;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

/// Default observation freshness TTL (`5 min`, matching `TimePolicyTracker::default()`).
pub const DEFAULT_TIME_MAX_AGE_MS: u64 = 300_000;

/// Minimum accepted UTC wall-clock timestamp (`2020-01-01T00:00:00Z`).
///
/// Rejects uninitialized / battery-disconnected SNVS RTC epochs (`1970-01-01`) so they never step
/// `CLOCK_REALTIME` backward or poison the UI clock.
pub const CLOCK_SYNC_MIN_VALID_UTC_MS: i64 = 1_577_836_800_000;

/// Maximum accepted UTC wall-clock timestamp (`9999-12-31T23:59:59.999Z`).
pub const CLOCK_SYNC_MAX_VALID_UTC_MS: i64 = 253_402_300_799_999;

/// Minimum representable Linux `struct rtc_time` UTC timestamp (`1970-01-01T00:00:00Z`,
/// `tm_year == 70`).
pub const RTC_MIN_VALID_UTC_MS: i64 = 0;

/// Maximum representable Linux `struct rtc_time` UTC timestamp (`9999-12-31T23:59:59.999Z`).
pub const RTC_MAX_VALID_UTC_MS: i64 = 253_402_300_799_999;

/// Minimum drift between authoritative UTC and `CLOCK_REALTIME` required to step the system clock
/// when `CLOCK_REALTIME` is already valid (`>= 2020-01-01`).
pub const SYSTEM_CLOCK_STEP_THRESHOLD_MS: u64 = 2_000;

/// Minimum monotonic interval between steady `clock_settime()` calls or error retries.
pub const SYSTEM_CLOCK_MIN_INTERVAL_MS: u64 = 10_000;

/// Periodic `/dev/rtc0` write-back cadence (`10 min`) while an external authoritative source
/// (`Gnss` or `Phone`) remains locked.
pub const RTC_SYNC_CADENCE_MS: u64 = 600_000;

/// Drift threshold vs projected last `/dev/rtc0` write that triggers an early hardware RTC update.
pub const RTC_STEP_THRESHOLD_MS: u64 = 2_000;

/// Minimum monotonic interval between drift-triggered `/dev/rtc0` writes.
pub const RTC_STEP_MIN_INTERVAL_MS: u64 = 10_000;

/// Retry backoff after a failed `/dev/rtc0` write so missing/faulty RTC hardware does not spam logs.
pub const RTC_ERROR_BACKOFF_MS: u64 = 30_000;

/// Maximum tolerated forward skew on peer `CLOCK_MONOTONIC` timestamps before clamping to local
/// `now_mono_ms` (absorbs intra-frame scheduling jitter while preventing immortal future samples).
const FUTURE_MONO_CLAMP_TOLERANCE_MS: u64 = 1_000;

/// Standard Linux hardware RTC device node (`i.MX6Q` SNVS RTC on Mazda Connect Gen-1 hardware).
pub const RTC0_DEV_PATH: &str = "/dev/rtc0";

/// Linux `_IOW('p', 0x0a, struct rtc_time)` (`0x4024700a` on ARMv7, ARM64, and x86_64 Linux).
#[cfg(target_os = "linux")]
const RTC_SET_TIME: libc::Ioctl = 0x4024_700au32 as libc::Ioctl;

/// C-ABI `struct rtc_time` matching `<linux/rtc.h>` byte-for-byte (`36` bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RtcTime {
    pub tm_sec: libc::c_int,
    pub tm_min: libc::c_int,
    pub tm_hour: libc::c_int,
    pub tm_mday: libc::c_int,
    pub tm_mon: libc::c_int,
    pub tm_year: libc::c_int,
    pub tm_wday: libc::c_int,
    pub tm_yday: libc::c_int,
    pub tm_isdst: libc::c_int,
}

const _: () = assert!(std::mem::size_of::<RtcTime>() == 36);

/// Pure-integer Howard Hinnant Gregorian civil date breakdown from days since `1970-01-01`.
fn civil_from_days(days_since_1970: i64) -> (i64, u32, u32) {
    let z = days_since_1970 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(month <= 2);
    (year, month as u32, day as u32)
}

/// Pure-integer Howard Hinnant days since `1970-01-01` for `(year, month, day)`.
fn days_from_civil(year: i64, month: u32, day: u32) -> i64 {
    let y = year - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = (y - era * 400) as u64;
    let m_adj = if month > 2 { month - 3 } else { month + 9 } as u64;
    let doy = (153 * m_adj + 2) / 5 + u64::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe as i64 - 719_468
}

/// Convert Unix epoch milliseconds (`UTC`) to Linux `struct rtc_time` (`tm_year = year - 1900`,
/// `tm_mon = month - 1`, `tm_isdst = 0`).
///
/// Uses floor UTC seconds (`utc_ms / 1_000`) and rejects pre-1970 (`tm_year < 70`) or `> 9999`
/// timestamps fail-closed with [`io::ErrorKind::InvalidInput`].
pub fn utc_ms_to_rtc_time(utc_ms: i64) -> io::Result<RtcTime> {
    if !(RTC_MIN_VALID_UTC_MS..=RTC_MAX_VALID_UTC_MS).contains(&utc_ms) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("utc_ms {utc_ms} outside valid Linux rtc_time range 1970..=9999"),
        ));
    }
    let utc_secs = utc_ms / 1_000;
    let days = utc_secs / 86_400;
    let sec_of_day = (utc_secs % 86_400) as i32;
    let (year, month, day) = civil_from_days(days);
    if !(1970..=9999).contains(&year) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("computed UTC year {year} outside valid rtc_time range 1970..=9999"),
        ));
    }
    let jan1_days = days_from_civil(year, 1, 1);
    let yday = days - jan1_days;
    let wday = (days + 4).rem_euclid(7);
    Ok(RtcTime {
        tm_sec: sec_of_day % 60,
        tm_min: (sec_of_day / 60) % 60,
        tm_hour: sec_of_day / 3_600,
        tm_mday: day as libc::c_int,
        tm_mon: (month - 1) as libc::c_int,
        tm_year: (year - 1900) as libc::c_int,
        tm_wday: wday as libc::c_int,
        tm_yday: yday as libc::c_int,
        tm_isdst: 0,
    })
}

/// Normalized phone-time observation forwarded from `cprxd` (`/run/cprxd/control.sock`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhoneTimeObservation {
    pub source: TimeObservationSource,
    pub valid: bool,
    pub observed_mono_ms: u64,
    pub utc_ms: Option<i64>,
    pub utc_offset_min: Option<i16>,
    pub dst_offset_min: Option<i16>,
    pub uncertainty_ms: Option<u32>,
}

/// Phone-time lifecycle update queued by `GuestSubsystems` for `ClockSyncController`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhoneTimeUpdate {
    Observation(PhoneTimeObservation),
    Disconnected,
}

/// Read current host/CMU `SystemTime::now()` as signed Unix epoch milliseconds (read-only).
pub fn current_system_time_utc_ms() -> Option<i64> {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(d) => i64::try_from(d.as_millis()).ok(),
        Err(e) => i64::try_from(e.duration().as_millis())
            .ok()
            .and_then(i64::checked_neg),
    }
}

/// Abstraction over OS wall-clock & `/dev/rtc0` mutation so tests and simulators stay 100% pure.
pub trait SystemClockSink {
    /// Returns `true` when this sink actually writes `CLOCK_REALTIME` and `/dev/rtc0`.
    fn is_hardware_live(&self) -> bool;
    /// Current system wall clock in signed UTC milliseconds.
    fn current_system_utc_ms(&self) -> Option<i64>;
    /// Step system `CLOCK_REALTIME` to `utc_ms`.
    fn set_system_clock_utc_ms(&mut self, utc_ms: i64) -> io::Result<()>;
    /// Write broken-down UTC time to hardware RTC (`/dev/rtc0`).
    fn write_rtc_utc(&mut self, rtc: RtcTime) -> io::Result<()>;
}

/// Read-only sink for macOS, non-root Linux, `mzd-vm`, virtual DRM, and tests.
///
/// Guarantees host/CI `CLOCK_REALTIME` and `/dev/rtc0` are never mutated.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoopSystemClockSink;

impl SystemClockSink for NoopSystemClockSink {
    fn is_hardware_live(&self) -> bool {
        false
    }

    fn current_system_utc_ms(&self) -> Option<i64> {
        current_system_time_utc_ms()
    }

    fn set_system_clock_utc_ms(&mut self, _utc_ms: i64) -> io::Result<()> {
        Ok(())
    }

    fn write_rtc_utc(&mut self, _rtc: RtcTime) -> io::Result<()> {
        Ok(())
    }
}

/// Live Linux CMU hardware sink calling `clock_settime(CLOCK_REALTIME)` and `RTC_SET_TIME` on
/// `/dev/rtc0`.
#[derive(Debug, Default, Clone, Copy)]
pub struct LinuxSystemClockSink;

impl SystemClockSink for LinuxSystemClockSink {
    fn is_hardware_live(&self) -> bool {
        true
    }

    fn current_system_utc_ms(&self) -> Option<i64> {
        current_system_time_utc_ms()
    }

    fn set_system_clock_utc_ms(&mut self, utc_ms: i64) -> io::Result<()> {
        mzd_protocol::time_helper::set_system_clock_utc_ms(utc_ms)
    }

    fn write_rtc_utc(&mut self, rtc: RtcTime) -> io::Result<()> {
        write_rtc_device(Path::new(RTC0_DEV_PATH), rtc)
    }
}

#[cfg(target_os = "linux")]
fn write_rtc_device(path: &Path, rtc: RtcTime) -> io::Result<()> {
    use std::fs::OpenOptions;
    use std::os::unix::fs::{FileTypeExt, OpenOptionsExt};
    use std::os::unix::io::AsRawFd;

    let file = OpenOptions::new()
        .write(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)?;
    if !file.metadata()?.file_type().is_char_device() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!(
                "refusing RTC_SET_TIME on non-character device {}",
                path.display()
            ),
        ));
    }
    let rc = unsafe { libc::ioctl(file.as_raw_fd(), RTC_SET_TIME, &rtc) };
    if rc == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

#[cfg(not(target_os = "linux"))]
fn write_rtc_device(_path: &Path, _rtc: RtcTime) -> io::Result<()> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "RTC_SET_TIME requires Linux /dev/rtc0",
    ))
}

/// Static dispatch wrapper selecting [`LinuxSystemClockSink`] on real CMU hardware and
/// [`NoopSystemClockSink`] everywhere else (zero heap allocation).
#[derive(Debug, Clone, Copy)]
pub enum RuntimeClockSink {
    Linux(LinuxSystemClockSink),
    Noop(NoopSystemClockSink),
}

impl SystemClockSink for RuntimeClockSink {
    fn is_hardware_live(&self) -> bool {
        match self {
            Self::Linux(s) => s.is_hardware_live(),
            Self::Noop(s) => s.is_hardware_live(),
        }
    }

    fn current_system_utc_ms(&self) -> Option<i64> {
        match self {
            Self::Linux(s) => s.current_system_utc_ms(),
            Self::Noop(s) => s.current_system_utc_ms(),
        }
    }

    fn set_system_clock_utc_ms(&mut self, utc_ms: i64) -> io::Result<()> {
        match self {
            Self::Linux(s) => s.set_system_clock_utc_ms(utc_ms),
            Self::Noop(s) => s.set_system_clock_utc_ms(utc_ms),
        }
    }

    fn write_rtc_utc(&mut self, rtc: RtcTime) -> io::Result<()> {
        match self {
            Self::Linux(s) => s.write_rtc_utc(rtc),
            Self::Noop(s) => s.write_rtc_utc(rtc),
        }
    }
}

#[cfg(unix)]
fn current_euid_is_root() -> bool {
    unsafe { libc::geteuid() == 0 }
}

#[cfg(not(unix))]
fn current_euid_is_root() -> bool {
    false
}

/// Pure testable gate deciding whether live Linux `CLOCK_REALTIME` & `/dev/rtc0` writes are armed.
pub fn is_real_cmu_clock_sync_env_with(
    is_linux_non_test: bool,
    is_root: bool,
    run_dir: &Path,
    sim_display_shm_set: bool,
    virtual_drm_device: bool,
) -> bool {
    is_linux_non_test
        && is_root
        && run_dir == Path::new("/run/mzd")
        && !sim_display_shm_set
        && !virtual_drm_device
}

/// Returns `true` strictly on real Linux CMU hardware running as root against `/run/mzd` outside
/// simulators and unit tests.
pub fn is_real_cmu_clock_sync_env(run_dir: &Path) -> bool {
    let sim_display_shm_set =
        std::env::var_os("MZD_SIM_DISPLAY_SHM").is_some_and(|v| !v.is_empty());
    let virtual_drm_device = std::env::var_os("MZD_DRM_DEVICE")
        .and_then(|v| v.into_string().ok())
        .is_some_and(|v| v.starts_with("virtual:"));
    is_real_cmu_clock_sync_env_with(
        cfg!(all(target_os = "linux", not(test))),
        current_euid_is_root(),
        run_dir,
        sim_display_shm_set,
        virtual_drm_device,
    )
}

/// Outcome of one [`ClockSyncController::sync_if_needed`] evaluation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ClockSyncStepReport {
    pub selected: Option<BestTimeSelection>,
    pub system_clock_stepped: bool,
    pub rtc_written: bool,
    pub system_clock_err: bool,
    pub rtc_err: bool,
}

#[inline]
const fn source_label(src: ClockSourceId) -> &'static str {
    match src {
        ClockSourceId::Gnss => "gnss",
        ClockSourceId::Phone => "phone",
        ClockSourceId::Rtc => "rtc",
        ClockSourceId::Sim => "sim",
        ClockSourceId::VehicleBus => "vehicle_bus",
        ClockSourceId::Manual => "manual",
        ClockSourceId::Unknown => "unknown",
        ClockSourceId::Custom(_) => "custom",
    }
}

#[inline]
const fn phone_transport_label(src: TimeObservationSource) -> &'static str {
    match src {
        TimeObservationSource::Iap2DeviceTime => "iap2_device_time",
        TimeObservationSource::AirplayTimesync => "airplay_timesync",
    }
}

#[inline]
const fn source_rank(src: ClockSourceId) -> u8 {
    match src {
        ClockSourceId::Gnss => 0,
        ClockSourceId::Phone => 1,
        ClockSourceId::Rtc => 2,
        ClockSourceId::Sim => 3,
        _ => u8::MAX,
    }
}

#[inline]
const fn source_writes_hardware_rtc(src: ClockSourceId) -> bool {
    matches!(src, ClockSourceId::Gnss | ClockSourceId::Phone)
}

#[inline]
const fn is_plausible_wall_utc_ms(utc_ms: i64) -> bool {
    utc_ms >= CLOCK_SYNC_MIN_VALID_UTC_MS && utc_ms <= CLOCK_SYNC_MAX_VALID_UTC_MS
}

/// Deterministic Layer-2 clock synchronization controller built directly on
/// [`mzd_protocol::time_helper::TimePolicyTracker`].
pub struct ClockSyncController<S: SystemClockSink> {
    tracker: TimePolicyTracker,
    max_age_ms: u64,
    phone_iap2: Option<ClockSample>,
    phone_airplay: Option<ClockSample>,
    active_phone_transport: Option<TimeObservationSource>,
    sink: S,
    last_selected_source: Option<ClockSourceId>,
    last_selected_phone_transport: Option<TimeObservationSource>,
    last_sys_attempt_mono_ms: Option<u64>,
    last_sys_attempt_failed: bool,
    last_sys_sync_source: Option<ClockSourceId>,
    last_rtc_attempt_mono_ms: Option<u64>,
    last_rtc_attempt_failed: bool,
    last_rtc_ok: Option<(u64, i64)>,
    sys_sync_count: u64,
    sys_sync_errors: u64,
    rtc_sync_count: u64,
    rtc_sync_errors: u64,
}

impl ClockSyncController<RuntimeClockSink> {
    /// Construct a runtime controller for `run_dir` — arms live Linux `CLOCK_REALTIME` /
    /// `/dev/rtc0` writes strictly on real CMU hardware, and uses [`NoopSystemClockSink`]
    /// everywhere else.
    pub fn for_runtime(run_dir: &Path) -> Self {
        let sink = if is_real_cmu_clock_sync_env(run_dir) {
            RuntimeClockSink::Linux(LinuxSystemClockSink)
        } else {
            RuntimeClockSink::Noop(NoopSystemClockSink)
        };
        Self::with_sink(sink, DEFAULT_TIME_MAX_AGE_MS)
    }
}

impl<S: SystemClockSink> ClockSyncController<S> {
    /// Construct a controller with an explicit [`SystemClockSink`] and observation TTL.
    pub fn with_sink(sink: S, max_age_ms: u64) -> Self {
        let priority = vec![
            ClockSourceId::Gnss,
            ClockSourceId::Phone,
            ClockSourceId::Rtc,
            ClockSourceId::Sim,
        ];
        Self {
            tracker: TimePolicyTracker::new(priority, max_age_ms),
            max_age_ms,
            phone_iap2: None,
            phone_airplay: None,
            active_phone_transport: None,
            sink,
            last_selected_source: None,
            last_selected_phone_transport: None,
            last_sys_attempt_mono_ms: None,
            last_sys_attempt_failed: false,
            last_sys_sync_source: None,
            last_rtc_attempt_mono_ms: None,
            last_rtc_attempt_failed: false,
            last_rtc_ok: None,
            sys_sync_count: 0,
            sys_sync_errors: 0,
            rtc_sync_count: 0,
            rtc_sync_errors: 0,
        }
    }

    #[inline]
    pub fn is_hardware_live(&self) -> bool {
        self.sink.is_hardware_live()
    }

    #[inline]
    pub fn sink(&self) -> &S {
        &self.sink
    }

    #[inline]
    pub const fn sys_sync_count(&self) -> u64 {
        self.sys_sync_count
    }

    #[inline]
    pub const fn sys_sync_errors(&self) -> u64 {
        self.sys_sync_errors
    }

    #[inline]
    pub const fn rtc_sync_count(&self) -> u64 {
        self.rtc_sync_count
    }

    #[inline]
    pub const fn rtc_sync_errors(&self) -> u64 {
        self.rtc_sync_errors
    }

    #[inline]
    pub const fn active_phone_transport(&self) -> Option<TimeObservationSource> {
        self.active_phone_transport
    }

    #[inline]
    fn is_sample_fresh(&self, sample: &ClockSample, now_mono_ms: u64) -> bool {
        sample.valid
            && sample.utc_ms.is_some()
            && (self.max_age_ms == 0 || sample.age_ms(now_mono_ms) <= self.max_age_ms)
    }

    fn refresh_phone_slot(&mut self, now_mono_ms: u64) {
        if let Some(sample) = self.phone_iap2
            && self.is_sample_fresh(&sample, now_mono_ms)
        {
            self.active_phone_transport = Some(TimeObservationSource::Iap2DeviceTime);
            self.tracker.update(sample);
            return;
        }
        if let Some(sample) = self.phone_airplay
            && self.is_sample_fresh(&sample, now_mono_ms)
        {
            self.active_phone_transport = Some(TimeObservationSource::AirplayTimesync);
            self.tracker.update(sample);
            return;
        }
        self.active_phone_transport = None;
        self.tracker.update(ClockSample {
            source: ClockSourceId::Phone,
            valid: false,
            observed_mono_ms: now_mono_ms,
            utc_ms: None,
            utc_offset_min: None,
            dst_offset_min: None,
            uncertainty_ms: None,
        });
    }

    /// Ingest a Layer-1 `HalEvent::TimeObservation` from `mzdd` / `mzd-vm`.
    ///
    /// - Explicitly ignores `TimeSource::VehicleBus` and `TimeSource::Unknown`.
    /// - When `hal_mono_ms` (`state.shm.mono_ms`) is provided, translates `mzdd`'s process-uptime
    ///   `observed_mono_ms` into `greenlightd`'s `CLOCK_MONOTONIC` domain (`now_mono_ms`) so
    ///   projection and freshness TTL stay exact across daemons and simulators.
    /// - Returns `true` if the observation affected tracked clock state.
    pub fn on_hal_time_observation(
        &mut self,
        obs: TimeObservation,
        now_mono_ms: u64,
        hal_mono_ms: Option<u64>,
    ) -> bool {
        let source = match obs.source {
            TimeSource::Gnss => ClockSourceId::Gnss,
            TimeSource::Rtc => ClockSourceId::Rtc,
            TimeSource::Sim => ClockSourceId::Sim,
            TimeSource::VehicleBus | TimeSource::Unknown => return false,
        };

        let Some(utc_ms) = obs.utc_ms.filter(|_| obs.valid) else {
            self.tracker.update(ClockSample {
                source,
                valid: false,
                observed_mono_ms: now_mono_ms,
                utc_ms: None,
                utc_offset_min: None,
                dst_offset_min: None,
                uncertainty_ms: None,
            });
            return true;
        };

        if !is_plausible_wall_utc_ms(utc_ms) {
            gl_warn!(
                "GREENLIGHT_CLOCK_SYNC_REJECT: source={} utc_ms={utc_ms} reason=out_of_range",
                source_label(source)
            );
            self.tracker.update(ClockSample {
                source,
                valid: false,
                observed_mono_ms: now_mono_ms,
                utc_ms: None,
                utc_offset_min: None,
                dst_offset_min: None,
                uncertainty_ms: None,
            });
            return true;
        }

        let (normalized_mono_ms, adjusted_utc_ms) = match hal_mono_ms {
            Some(hal_now) => {
                let obs_age_ms = hal_now.saturating_sub(obs.observed_mono_ms);
                if self.max_age_ms > 0 && obs_age_ms > self.max_age_ms {
                    self.tracker.update(ClockSample {
                        source,
                        valid: false,
                        observed_mono_ms: now_mono_ms,
                        utc_ms: None,
                        utc_offset_min: None,
                        dst_offset_min: None,
                        uncertainty_ms: None,
                    });
                    return true;
                }
                if obs_age_ms <= now_mono_ms {
                    (now_mono_ms - obs_age_ms, utc_ms)
                } else {
                    let carry_ms = obs_age_ms - now_mono_ms;
                    let Some(carried) = i64::try_from(carry_ms)
                        .ok()
                        .and_then(|dt| utc_ms.checked_add(dt))
                        .filter(|v| is_plausible_wall_utc_ms(*v))
                    else {
                        self.tracker.update(ClockSample {
                            source,
                            valid: false,
                            observed_mono_ms: now_mono_ms,
                            utc_ms: None,
                            utc_offset_min: None,
                            dst_offset_min: None,
                            uncertainty_ms: None,
                        });
                        return true;
                    };
                    (0, carried)
                }
            }
            None => {
                let clamped_mono = if obs.observed_mono_ms
                    > now_mono_ms.saturating_add(FUTURE_MONO_CLAMP_TOLERANCE_MS)
                {
                    now_mono_ms
                } else {
                    obs.observed_mono_ms
                };
                let obs_age_ms = now_mono_ms.saturating_sub(clamped_mono);
                if self.max_age_ms > 0 && obs_age_ms > self.max_age_ms {
                    self.tracker.update(ClockSample {
                        source,
                        valid: false,
                        observed_mono_ms: now_mono_ms,
                        utc_ms: None,
                        utc_offset_min: None,
                        dst_offset_min: None,
                        uncertainty_ms: None,
                    });
                    return true;
                }
                (clamped_mono, utc_ms)
            }
        };

        self.tracker.update(ClockSample {
            source,
            valid: true,
            observed_mono_ms: normalized_mono_ms,
            utc_ms: Some(adjusted_utc_ms),
            utc_offset_min: obs.utc_offset_min,
            dst_offset_min: obs.dst_offset_min,
            uncertainty_ms: obs.uncertainty_ms,
        });
        true
    }

    /// Ingest a Layer-2 `ContinuityEvent::TimeObservation` from `cprxd`.
    ///
    /// Both `Iap2DeviceTime` and `AirplayTimesync` share `ClockSourceId::Phone` with
    /// `Iap2DeviceTime` preferred whenever both are fresh. Invalidating one transport cleanly falls
    /// back to the other if still fresh.
    pub fn on_phone_time_observation(&mut self, obs: PhoneTimeObservation, now_mono_ms: u64) {
        let slot = match obs.source {
            TimeObservationSource::Iap2DeviceTime => &mut self.phone_iap2,
            TimeObservationSource::AirplayTimesync => &mut self.phone_airplay,
        };

        let Some(utc_ms) = obs.utc_ms.filter(|_| obs.valid) else {
            *slot = None;
            self.refresh_phone_slot(now_mono_ms);
            return;
        };

        if !is_plausible_wall_utc_ms(utc_ms) {
            gl_warn!(
                "GREENLIGHT_CLOCK_SYNC_REJECT: source=phone transport={} utc_ms={utc_ms} reason=out_of_range",
                phone_transport_label(obs.source)
            );
            *slot = None;
            self.refresh_phone_slot(now_mono_ms);
            return;
        }

        let clamped_mono =
            if obs.observed_mono_ms > now_mono_ms.saturating_add(FUTURE_MONO_CLAMP_TOLERANCE_MS) {
                now_mono_ms
            } else {
                obs.observed_mono_ms
            };
        let obs_age_ms = now_mono_ms.saturating_sub(clamped_mono);
        if self.max_age_ms > 0 && obs_age_ms > self.max_age_ms {
            *slot = None;
            self.refresh_phone_slot(now_mono_ms);
            return;
        }

        *slot = Some(ClockSample {
            source: ClockSourceId::Phone,
            valid: true,
            observed_mono_ms: clamped_mono,
            utc_ms: Some(utc_ms),
            utc_offset_min: obs.utc_offset_min,
            dst_offset_min: obs.dst_offset_min,
            uncertainty_ms: obs.uncertainty_ms,
        });
        self.refresh_phone_slot(now_mono_ms);
    }

    /// Clear all cached phone-time transports on CarPlay session disconnect or `cprxd` socket EOF.
    pub fn on_phone_disconnected(&mut self, now_mono_ms: u64) {
        self.phone_iap2 = None;
        self.phone_airplay = None;
        self.refresh_phone_slot(now_mono_ms);
    }

    /// Select the highest-priority valid fresh time source projected to `now_mono_ms`.
    pub fn select_best(&mut self, now_mono_ms: u64) -> Option<BestTimeSelection> {
        self.refresh_phone_slot(now_mono_ms);
        let sel = self.tracker.select_best(now_mono_ms)?;
        is_plausible_wall_utc_ms(sel.projected_utc_ms).then_some(sel)
    }

    /// Return projected Unix UTC seconds for the 1 Hz UI clock display if an authoritative fresh
    /// observation is active (falls back to `SystemTime::now()` in the caller when `None`).
    pub fn display_unix_secs(&mut self, now_mono_ms: u64) -> Option<i64> {
        self.select_best(now_mono_ms)
            .map(|sel| sel.projected_utc_ms.div_euclid(1_000))
    }

    /// Evaluate current best time, log source transitions, and (when running on live Linux CMU
    /// hardware) step `CLOCK_REALTIME` and/or write `/dev/rtc0` according to Stock-parity policy.
    pub fn sync_if_needed(&mut self, now_mono_ms: u64) -> ClockSyncStepReport {
        let mut report = ClockSyncStepReport::default();
        let Some(sel) = self.select_best(now_mono_ms) else {
            if self.last_selected_source.take().is_some() {
                self.last_selected_phone_transport = None;
                gl_log!(
                    "GREENLIGHT_CLOCK_SYNC: state=cleared hw_sink={}",
                    self.sink.is_hardware_live()
                );
            }
            return report;
        };
        report.selected = Some(sel);

        let cur_phone_transport = (sel.source == ClockSourceId::Phone)
            .then_some(self.active_phone_transport)
            .flatten();
        if self.last_selected_source != Some(sel.source)
            || self.last_selected_phone_transport != cur_phone_transport
        {
            self.last_selected_source = Some(sel.source);
            self.last_selected_phone_transport = cur_phone_transport;
            if let Some(tr) = cur_phone_transport {
                gl_log!(
                    "GREENLIGHT_CLOCK_SYNC: state=selected source={} transport={} utc_ms={} age_ms={} hw_sink={}",
                    source_label(sel.source),
                    phone_transport_label(tr),
                    sel.projected_utc_ms,
                    sel.age_ms,
                    self.sink.is_hardware_live()
                );
            } else {
                gl_log!(
                    "GREENLIGHT_CLOCK_SYNC: state=selected source={} utc_ms={} age_ms={} hw_sink={}",
                    source_label(sel.source),
                    sel.projected_utc_ms,
                    sel.age_ms,
                    self.sink.is_hardware_live()
                );
            }
        }

        if !self.sink.is_hardware_live() {
            return report;
        }

        // 1. Linux `CLOCK_REALTIME` synchronization via `clock_settime(2)`.
        let sys_utc_ms = self.sink.current_system_utc_ms();
        let sys_invalid = sys_utc_ms.is_none_or(|cur| cur < CLOCK_SYNC_MIN_VALID_UTC_MS);
        let drift_ms = sys_utc_ms
            .map(|cur| sel.projected_utc_ms.abs_diff(cur))
            .unwrap_or(u64::MAX);
        let need_sys_step = sys_invalid || drift_ms >= SYSTEM_CLOCK_STEP_THRESHOLD_MS;
        if need_sys_step {
            let source_upgraded = !self.last_sys_attempt_failed
                && self
                    .last_sys_sync_source
                    .is_some_and(|prev| source_rank(sel.source) < source_rank(prev));
            let sys_rate_ok = self.last_sys_attempt_mono_ms.is_none_or(|last| {
                source_upgraded || now_mono_ms.saturating_sub(last) >= SYSTEM_CLOCK_MIN_INTERVAL_MS
            });
            if sys_rate_ok {
                self.last_sys_attempt_mono_ms = Some(now_mono_ms);
                match self.sink.set_system_clock_utc_ms(sel.projected_utc_ms) {
                    Ok(()) => {
                        self.last_sys_attempt_failed = false;
                        self.last_sys_sync_source = Some(sel.source);
                        self.sys_sync_count = self.sys_sync_count.saturating_add(1);
                        report.system_clock_stepped = true;
                        gl_log!(
                            "GREENLIGHT_CLOCK_SYNC: action=set_system_clock source={} utc_ms={} drift_ms={} sys_invalid={}",
                            source_label(sel.source),
                            sel.projected_utc_ms,
                            drift_ms,
                            sys_invalid
                        );
                    }
                    Err(e) => {
                        self.last_sys_attempt_failed = true;
                        self.sys_sync_errors = self.sys_sync_errors.saturating_add(1);
                        report.system_clock_err = true;
                        gl_warn!(
                            "GREENLIGHT_CLOCK_SYNC_ERR: action=set_system_clock source={} utc_ms={} err={e}",
                            source_label(sel.source),
                            sel.projected_utc_ms
                        );
                    }
                }
            }
        }

        // 2. Hardware `/dev/rtc0` write-back (`RTC_SET_TIME`) strictly for external authoritative
        //    sources (`Gnss` or `Phone`) — NEVER looping `Rtc -> Rtc` or `Sim -> Rtc`.
        if source_writes_hardware_rtc(sel.source) {
            let rtc_backoff_ok = !self.last_rtc_attempt_failed
                || self
                    .last_rtc_attempt_mono_ms
                    .is_none_or(|last| now_mono_ms.saturating_sub(last) >= RTC_ERROR_BACKOFF_MS);
            if rtc_backoff_ok {
                let rtc_reason = match self.last_rtc_ok {
                    None => Some("initial_lock"),
                    Some((last_ok_mono, last_ok_utc)) => {
                        let elapsed_ms = now_mono_ms.saturating_sub(last_ok_mono);
                        let expected_rtc_utc = i64::try_from(elapsed_ms)
                            .ok()
                            .and_then(|dt| last_ok_utc.checked_add(dt));
                        let rtc_drift_ms = expected_rtc_utc
                            .map(|exp| sel.projected_utc_ms.abs_diff(exp))
                            .unwrap_or(u64::MAX);
                        if elapsed_ms >= RTC_SYNC_CADENCE_MS {
                            Some("periodic_10m")
                        } else if rtc_drift_ms >= RTC_STEP_THRESHOLD_MS
                            && self.last_rtc_attempt_mono_ms.is_none_or(|last| {
                                now_mono_ms.saturating_sub(last) >= RTC_STEP_MIN_INTERVAL_MS
                            })
                        {
                            Some("step_2s")
                        } else {
                            None
                        }
                    }
                };
                if let Some(reason) = rtc_reason {
                    self.last_rtc_attempt_mono_ms = Some(now_mono_ms);
                    match utc_ms_to_rtc_time(sel.projected_utc_ms)
                        .and_then(|rtc| self.sink.write_rtc_utc(rtc).map(|()| rtc))
                    {
                        Ok(rtc) => {
                            self.last_rtc_attempt_failed = false;
                            self.last_rtc_ok = Some((now_mono_ms, sel.projected_utc_ms));
                            self.rtc_sync_count = self.rtc_sync_count.saturating_add(1);
                            report.rtc_written = true;
                            gl_log!(
                                "GREENLIGHT_CLOCK_SYNC: action=rtc_write reason={reason} source={} utc_ms={} rtc={:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
                                source_label(sel.source),
                                sel.projected_utc_ms,
                                rtc.tm_year + 1900,
                                rtc.tm_mon + 1,
                                rtc.tm_mday,
                                rtc.tm_hour,
                                rtc.tm_min,
                                rtc.tm_sec
                            );
                        }
                        Err(e) => {
                            self.last_rtc_attempt_failed = true;
                            self.rtc_sync_errors = self.rtc_sync_errors.saturating_add(1);
                            report.rtc_err = true;
                            gl_warn!(
                                "GREENLIGHT_RTC_SYNC_ERR: reason={reason} source={} utc_ms={} err={e}",
                                source_label(sel.source),
                                sel.projected_utc_ms
                            );
                        }
                    }
                }
            }
        }

        report
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic in-memory sink that never touches host `CLOCK_REALTIME` or `/dev/rtc0`.
    #[derive(Debug, Default)]
    struct MockClockSink {
        live: bool,
        sys_utc_ms: Option<i64>,
        sys_writes: Vec<i64>,
        rtc_writes: Vec<RtcTime>,
        fail_sys: bool,
        fail_rtc: bool,
    }

    impl MockClockSink {
        fn live_at(sys_utc_ms: i64) -> Self {
            Self {
                live: true,
                sys_utc_ms: Some(sys_utc_ms),
                sys_writes: Vec::new(),
                rtc_writes: Vec::new(),
                fail_sys: false,
                fail_rtc: false,
            }
        }
    }

    impl SystemClockSink for MockClockSink {
        fn is_hardware_live(&self) -> bool {
            self.live
        }

        fn current_system_utc_ms(&self) -> Option<i64> {
            self.sys_utc_ms
        }

        fn set_system_clock_utc_ms(&mut self, utc_ms: i64) -> io::Result<()> {
            if self.fail_sys {
                return Err(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    "mock EPERM",
                ));
            }
            self.sys_utc_ms = Some(utc_ms);
            self.sys_writes.push(utc_ms);
            Ok(())
        }

        fn write_rtc_utc(&mut self, rtc: RtcTime) -> io::Result<()> {
            if self.fail_rtc {
                return Err(io::Error::new(io::ErrorKind::NotFound, "mock ENOENT"));
            }
            self.rtc_writes.push(rtc);
            Ok(())
        }
    }

    fn obs_hal(source: TimeSource, mono_ms: u64, utc_ms: i64) -> TimeObservation {
        TimeObservation {
            source,
            valid: true,
            observed_mono_ms: mono_ms,
            utc_ms: Some(utc_ms),
            utc_offset_min: None,
            dst_offset_min: None,
            uncertainty_ms: Some(50),
        }
    }

    fn obs_phone(
        source: TimeObservationSource,
        mono_ms: u64,
        utc_ms: i64,
        offset_min: Option<i16>,
    ) -> PhoneTimeObservation {
        PhoneTimeObservation {
            source,
            valid: true,
            observed_mono_ms: mono_ms,
            utc_ms: Some(utc_ms),
            utc_offset_min: offset_min,
            dst_offset_min: offset_min.map(|_| 0),
            uncertainty_ms: Some(100),
        }
    }

    #[test]
    fn utc_ms_to_rtc_time_exact_leap_years_century_and_pre_1970_reject() {
        // 1970-01-01T00:00:00Z (Thursday, yday=0, tm_year=70)
        let epoch = utc_ms_to_rtc_time(0).unwrap();
        assert_eq!(
            epoch,
            RtcTime {
                tm_sec: 0,
                tm_min: 0,
                tm_hour: 0,
                tm_mday: 1,
                tm_mon: 0,
                tm_year: 70,
                tm_wday: 4,
                tm_yday: 0,
                tm_isdst: 0,
            }
        );

        // 2024-02-29T23:59:59.999Z (leap day, Thursday, yday=59)
        let leap_2024 = utc_ms_to_rtc_time(1_709_251_199_999).unwrap();
        assert_eq!(
            leap_2024,
            RtcTime {
                tm_sec: 59,
                tm_min: 59,
                tm_hour: 23,
                tm_mday: 29,
                tm_mon: 1,
                tm_year: 124,
                tm_wday: 4,
                tm_yday: 59,
                tm_isdst: 0,
            }
        );

        // 2026-03-01T00:00:00Z (non-leap year, Sunday, yday=59)
        let non_leap_2026 = utc_ms_to_rtc_time(1_772_323_200_000).unwrap();
        assert_eq!(
            non_leap_2026,
            RtcTime {
                tm_sec: 0,
                tm_min: 0,
                tm_hour: 0,
                tm_mday: 1,
                tm_mon: 2,
                tm_year: 126,
                tm_wday: 0,
                tm_yday: 59,
                tm_isdst: 0,
            }
        );

        // 2028-02-29T12:34:56Z (leap day, Tuesday, yday=59)
        let leap_2028 = utc_ms_to_rtc_time(1_835_440_496_000).unwrap();
        assert_eq!(
            leap_2028,
            RtcTime {
                tm_sec: 56,
                tm_min: 34,
                tm_hour: 12,
                tm_mday: 29,
                tm_mon: 1,
                tm_year: 128,
                tm_wday: 2,
                tm_yday: 59,
                tm_isdst: 0,
            }
        );

        // 2100-02-28T23:59:59Z -> +1s = 2100-03-01T00:00:00Z (century non-leap year! NO Feb 29)
        let feb28_2100_ms = days_from_civil(2100, 2, 28) * 86_400_000 + 86_399_000;
        let feb28_2100 = utc_ms_to_rtc_time(feb28_2100_ms).unwrap();
        assert_eq!(
            (
                feb28_2100.tm_year + 1900,
                feb28_2100.tm_mon + 1,
                feb28_2100.tm_mday,
                feb28_2100.tm_yday,
                feb28_2100.tm_wday
            ),
            (2100, 2, 28, 58, 0)
        );
        let mar1_2100 = utc_ms_to_rtc_time(feb28_2100_ms + 1_000).unwrap();
        assert_eq!(
            (
                mar1_2100.tm_year + 1900,
                mar1_2100.tm_mon + 1,
                mar1_2100.tm_mday,
                mar1_2100.tm_yday,
                mar1_2100.tm_wday
            ),
            (2100, 3, 1, 59, 1)
        );

        // 2400-02-29T00:00:00Z (400-year leap year)
        let leap_2400 = utc_ms_to_rtc_time(days_from_civil(2400, 2, 29) * 86_400_000).unwrap();
        assert_eq!(
            (
                leap_2400.tm_year + 1900,
                leap_2400.tm_mon + 1,
                leap_2400.tm_mday,
                leap_2400.tm_yday
            ),
            (2400, 2, 29, 59)
        );

        // Pre-1970 rejected fail-closed (`tm_year < 70` forbidden)
        assert_eq!(
            utc_ms_to_rtc_time(-1).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
        assert_eq!(
            utc_ms_to_rtc_time(-86_400_000).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
        assert_eq!(
            utc_ms_to_rtc_time(RTC_MAX_VALID_UTC_MS + 1)
                .unwrap_err()
                .kind(),
            io::ErrorKind::InvalidInput
        );
    }

    #[test]
    fn priority_gnss_over_phone_iap2_over_airplay_over_rtc_and_excludes_vehicle_bus() {
        let base_utc: i64 = 1_765_315_200_000; // 2025-12-09T21:20:00Z
        let mut ctrl = ClockSyncController::with_sink(NoopSystemClockSink, DEFAULT_TIME_MAX_AGE_MS);

        // VehicleBus and Unknown are explicitly excluded from clock sync.
        assert!(!ctrl.on_hal_time_observation(
            obs_hal(TimeSource::VehicleBus, 1_000, base_utc),
            1_000,
            None
        ));
        assert!(!ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Unknown, 1_000, base_utc),
            1_000,
            None
        ));
        assert_eq!(ctrl.select_best(1_000), None);

        // Sim < Rtc < Phone (AirPlay < iAP2) < Gnss.
        assert!(ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Sim, 1_000, base_utc + 100),
            1_000,
            None
        ));
        assert_eq!(ctrl.select_best(1_000).unwrap().source, ClockSourceId::Sim);

        assert!(ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Rtc, 1_000, base_utc + 200),
            1_000,
            None
        ));
        assert_eq!(ctrl.select_best(1_000).unwrap().source, ClockSourceId::Rtc);

        ctrl.on_phone_time_observation(
            obs_phone(
                TimeObservationSource::AirplayTimesync,
                1_000,
                base_utc + 300,
                None,
            ),
            1_000,
        );
        let sel_ap = ctrl.select_best(1_000).unwrap();
        assert_eq!(sel_ap.source, ClockSourceId::Phone);
        assert_eq!(sel_ap.projected_utc_ms, base_utc + 300);
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::AirplayTimesync)
        );

        // Fresh iAP2 beats AirPlay within Phone and carries timezone offset.
        ctrl.on_phone_time_observation(
            obs_phone(
                TimeObservationSource::Iap2DeviceTime,
                1_100,
                base_utc + 400,
                Some(-360),
            ),
            1_100,
        );
        let sel_iap2 = ctrl.select_best(1_200).unwrap();
        assert_eq!(sel_iap2.source, ClockSourceId::Phone);
        assert_eq!(sel_iap2.projected_utc_ms, base_utc + 500);
        assert_eq!(sel_iap2.utc_offset_min, Some(-360));
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::Iap2DeviceTime)
        );

        // GNSS beats Phone (and borrows timezone metadata from Phone!).
        assert!(ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Gnss, 1_200, base_utc + 550),
            1_200,
            None
        ));
        let sel_gnss = ctrl.select_best(2_200).unwrap();
        assert_eq!(sel_gnss.source, ClockSourceId::Gnss);
        assert_eq!(sel_gnss.projected_utc_ms, base_utc + 1_550);
        assert_eq!(sel_gnss.utc_offset_min, Some(-360));

        // Monotonic forward projection works smoothly with zero host clock mutation.
        assert_eq!(
            ctrl.display_unix_secs(12_200),
            Some((base_utc + 11_550).div_euclid(1_000))
        );

        // Invalidating GNSS falls back to Phone (iAP2); invalidating iAP2 falls back to AirPlay!
        ctrl.on_hal_time_observation(
            TimeObservation::invalid(TimeSource::Gnss, 2_500),
            2_500,
            None,
        );
        assert_eq!(
            ctrl.select_best(2_500).unwrap().source,
            ClockSourceId::Phone
        );
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::Iap2DeviceTime)
        );

        ctrl.on_phone_time_observation(
            PhoneTimeObservation {
                source: TimeObservationSource::Iap2DeviceTime,
                valid: false,
                observed_mono_ms: 2_600,
                utc_ms: None,
                utc_offset_min: None,
                dst_offset_min: None,
                uncertainty_ms: None,
            },
            2_600,
        );
        let sel_fallback_ap = ctrl.select_best(2_600).unwrap();
        assert_eq!(sel_fallback_ap.source, ClockSourceId::Phone);
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::AirplayTimesync)
        );
        assert_eq!(sel_fallback_ap.projected_utc_ms, base_utc + 300 + 1_600);

        // `cprxd` disconnect clears ALL phone transports and falls back cleanly to RTC.
        ctrl.on_phone_disconnected(2_700);
        assert_eq!(ctrl.active_phone_transport(), None);
        assert_eq!(ctrl.select_best(2_700).unwrap().source, ClockSourceId::Rtc);
    }

    #[test]
    fn phone_iap2_expiry_falls_back_automatically_to_fresher_airplay_sample() {
        let base_utc: i64 = 1_765_315_200_000;
        let mut ctrl = ClockSyncController::with_sink(NoopSystemClockSink, DEFAULT_TIME_MAX_AGE_MS);

        ctrl.on_phone_time_observation(
            obs_phone(
                TimeObservationSource::Iap2DeviceTime,
                10_000,
                base_utc,
                Some(-300),
            ),
            10_000,
        );
        ctrl.on_phone_time_observation(
            obs_phone(
                TimeObservationSource::AirplayTimesync,
                200_000,
                base_utc + 190_000,
                None,
            ),
            200_000,
        );
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::Iap2DeviceTime)
        );

        // At t=350_000: iAP2 age = 340_000 (> 300_000 expired), AirPlay age = 150_000 (still fresh!).
        let sel = ctrl.select_best(350_000).expect("airplay still fresh");
        assert_eq!(sel.source, ClockSourceId::Phone);
        assert_eq!(
            ctrl.active_phone_transport(),
            Some(TimeObservationSource::AirplayTimesync)
        );
        assert_eq!(sel.projected_utc_ms, base_utc + 340_000);
    }

    #[test]
    fn hal_process_relative_mono_normalizes_against_state_shm_and_rejects_expired_replays() {
        let base_utc: i64 = 1_765_315_200_000;
        let mut ctrl = ClockSyncController::with_sink(NoopSystemClockSink, DEFAULT_TIME_MAX_AGE_MS);

        // Simulate host/CMU up for 6 days (`now_mono_ms = 518_400_000`), while `mzdd` / `mzd-vm`
        // started 1.5 s ago (`hal_mono_ms = 1_500`) and probed `/dev/rtc0` at boot (`obs_mono = 0`).
        let host_now = 518_400_000u64;
        assert!(ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Rtc, 0, base_utc),
            host_now,
            Some(1_500)
        ));
        let sel = ctrl
            .select_best(host_now)
            .expect("normalized boot RTC fresh");
        assert_eq!(sel.source, ClockSourceId::Rtc);
        assert_eq!(sel.age_ms, 1_500);
        assert_eq!(sel.projected_utc_ms, base_utc + 1_500);

        // Replayed observation already past `max_age_ms` in `mzdd`'s clock domain is rejected cleanly.
        assert!(ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Rtc, 0, base_utc),
            2_000,
            Some(400_000)
        ));
        assert_eq!(ctrl.select_best(2_000), None);
    }

    #[test]
    fn system_clock_drift_threshold_rtc_loop_prevention_and_10min_rtc_cadence() {
        let base_utc: i64 = 1_765_315_200_000; // 2025-12-09T21:20:00Z
        // Boot with uninitialized 1970 system clock (invalid < 2020-01-01).
        let mut ctrl =
            ClockSyncController::with_sink(MockClockSink::live_at(5_000), DEFAULT_TIME_MAX_AGE_MS);

        // 1. Uninitialized 1970 RTC sample MUST be rejected (never steps clock to 1970).
        ctrl.on_hal_time_observation(obs_hal(TimeSource::Rtc, 1_000, 12_000), 1_000, None);
        let r0 = ctrl.sync_if_needed(1_000);
        assert_eq!(r0.selected, None);
        assert!(!r0.system_clock_stepped);
        assert!(ctrl.sink().sys_writes.is_empty());

        // 2. Valid RTC steps invalid CLOCK_REALTIME immediately, but NEVER writes `/dev/rtc0`!
        ctrl.on_hal_time_observation(obs_hal(TimeSource::Rtc, 2_000, base_utc), 2_000, None);
        let r1 = ctrl.sync_if_needed(2_000);
        assert!(r1.system_clock_stepped);
        assert!(!r1.rtc_written);
        assert_eq!(ctrl.sink().sys_writes, vec![base_utc]);
        assert!(ctrl.sink().rtc_writes.is_empty());

        // 3. Sim source also NEVER writes `/dev/rtc0`.
        ctrl.on_hal_time_observation(
            TimeObservation::invalid(TimeSource::Rtc, 2_500),
            2_500,
            None,
        );
        ctrl.on_hal_time_observation(obs_hal(TimeSource::Sim, 2_500, base_utc + 500), 2_500, None);
        let r_sim = ctrl.sync_if_needed(2_500);
        assert!(!r_sim.rtc_written);
        assert!(ctrl.sink().rtc_writes.is_empty());

        // 4. Drift < 2,000 ms (1,999 ms) does NOT step valid CLOCK_REALTIME, but initial external
        //    authoritative Phone lock DOES write `/dev/rtc0` once!
        ctrl.sink.sys_utc_ms = Some(base_utc + 1_000);
        ctrl.on_phone_time_observation(
            obs_phone(
                TimeObservationSource::Iap2DeviceTime,
                3_000,
                base_utc + 2_999, // drift = 1_999 ms < 2_000 ms
                Some(-360),
            ),
            3_000,
        );
        let r2 = ctrl.sync_if_needed(3_000);
        assert!(!r2.system_clock_stepped);
        assert!(r2.rtc_written);
        assert_eq!(ctrl.sink().sys_writes.len(), 1);
        assert_eq!(ctrl.sink().rtc_writes.len(), 1);

        // 5. GNSS upgrade with exact >= 2,000 ms drift steps CLOCK_REALTIME immediately (upgrade!),
        //    while `/dev/rtc0` respects step cooldown until >= 10 s after initial write.
        ctrl.on_hal_time_observation(
            obs_hal(TimeSource::Gnss, 4_000, base_utc + 5_000), // drift vs sys (base+1000) = 4_000 ms
            4_000,
            None,
        );
        let r3 = ctrl.sync_if_needed(4_000);
        assert!(r3.system_clock_stepped);
        assert!(!r3.rtc_written);
        assert_eq!(ctrl.sink().sys_writes.len(), 2);
        assert_eq!(ctrl.sink().rtc_writes.len(), 1);

        // 6. Steady GNSS with < 2 s drift does NOT spam `/dev/rtc0` before 10 minutes (600,000 ms).
        let t_9m = 3_000 + RTC_SYNC_CADENCE_MS - 1_000;
        ctrl.sink.sys_utc_ms = Some(base_utc + 2_999 + (t_9m - 3_000) as i64);
        ctrl.on_hal_time_observation(
            obs_hal(
                TimeSource::Gnss,
                t_9m,
                base_utc + 2_999 + (t_9m - 3_000) as i64,
            ),
            t_9m,
            None,
        );
        let r4 = ctrl.sync_if_needed(t_9m);
        assert!(!r4.system_clock_stepped);
        assert!(!r4.rtc_written);
        assert_eq!(ctrl.sink().rtc_writes.len(), 1);

        // 7. At exact 10-minute cadence, `/dev/rtc0` writes cleanly!
        let t_10m = 3_000 + RTC_SYNC_CADENCE_MS;
        ctrl.sink.sys_utc_ms = Some(base_utc + 2_999 + (t_10m - 3_000) as i64);
        ctrl.on_hal_time_observation(
            obs_hal(
                TimeSource::Gnss,
                t_10m,
                base_utc + 2_999 + (t_10m - 3_000) as i64,
            ),
            t_10m,
            None,
        );
        let r5 = ctrl.sync_if_needed(t_10m);
        assert!(!r5.system_clock_stepped);
        assert!(r5.rtc_written);
        assert_eq!(ctrl.sink().rtc_writes.len(), 2);
        assert_eq!(ctrl.rtc_sync_count(), 2);
        assert_eq!(ctrl.sys_sync_count(), 2);
    }

    #[test]
    fn fail_loud_sink_errors_increment_counters_and_respect_backoff() {
        let base_utc: i64 = 1_765_315_200_000;
        let mut sink = MockClockSink::live_at(0);
        sink.fail_sys = true;
        sink.fail_rtc = true;
        let mut ctrl = ClockSyncController::with_sink(sink, DEFAULT_TIME_MAX_AGE_MS);

        ctrl.on_hal_time_observation(obs_hal(TimeSource::Gnss, 1_000, base_utc), 1_000, None);
        let r1 = ctrl.sync_if_needed(1_000);
        assert!(r1.system_clock_err);
        assert!(r1.rtc_err);
        assert_eq!(ctrl.sys_sync_errors(), 1);
        assert_eq!(ctrl.rtc_sync_errors(), 1);

        // Within backoff windows -> zero spam retries.
        let r2 = ctrl.sync_if_needed(5_000);
        assert!(!r2.system_clock_err);
        assert!(!r2.rtc_err);
        assert_eq!(ctrl.sys_sync_errors(), 1);
        assert_eq!(ctrl.rtc_sync_errors(), 1);

        // After 10 s sys backoff, sys retries (and succeeds once cleared); RTC still in 30 s backoff.
        ctrl.sink.fail_sys = false;
        let r3 = ctrl.sync_if_needed(11_000);
        assert!(r3.system_clock_stepped);
        assert!(!r3.rtc_written);
        assert!(!r3.rtc_err);
        assert_eq!(ctrl.sys_sync_count(), 1);

        // After 30 s RTC backoff, RTC retries and succeeds cleanly.
        ctrl.sink.fail_rtc = false;
        let r4 = ctrl.sync_if_needed(31_000);
        assert!(r4.rtc_written);
        assert!(!r4.rtc_err);
        assert_eq!(ctrl.rtc_sync_count(), 1);
    }

    #[test]
    fn real_cmu_hardware_gate_blocks_macos_non_root_tests_and_simulators() {
        let prod = Path::new("/run/mzd");
        let tmp = Path::new("/tmp/mzd-vm-run");
        assert!(is_real_cmu_clock_sync_env_with(
            true, true, prod, false, false
        ));
        assert!(!is_real_cmu_clock_sync_env_with(
            false, true, prod, false, false
        ));
        assert!(!is_real_cmu_clock_sync_env_with(
            true, false, prod, false, false
        ));
        assert!(!is_real_cmu_clock_sync_env_with(
            true, true, tmp, false, false
        ));
        assert!(!is_real_cmu_clock_sync_env_with(
            true, true, prod, true, false
        ));
        assert!(!is_real_cmu_clock_sync_env_with(
            true, true, prod, false, true
        ));
        // Inside `#[cfg(test)]`, `for_runtime` MUST ALWAYS select non-mutating Noop sink.
        assert!(!ClockSyncController::for_runtime(prod).is_hardware_live());
    }
}
