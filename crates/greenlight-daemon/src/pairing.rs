// SPDX-License-Identifier: GPL-3.0-or-later
//! Timezone Civil Date Formatter & Layer-2 Bluetooth Pairing UI Mirror.
//!
//! BlueZ D-Bus, SSP agent, and Stock recovery live in Layer 1 (`mzdd`). This pure-Rust module
//! formats the civil clock/date for Kodo and mirrors `HalEvent::Bluetooth` / `EvtBtSspRequest` /
//! `EvtBtSspCleared` onto `KodoEngine`.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_kodo::state::{KodoEngine, KodoInput, PairedDeviceUi, StackStr};
use mzd_protocol::BluetoothDevice;

pub const MIN_VALID_UNIX_SECS: i64 = 1_577_836_800;
pub const MAX_VALID_UNIX_SECS: i64 = 253_402_300_799;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum TimezoneChoice {
    Eastern = 0,
    #[default]
    Central = 1,
    Mountain = 2,
    Pacific = 3,
    Utc = 4,
}

impl TimezoneChoice {
    pub const fn from_index(idx: i32) -> Self {
        match idx {
            0 => Self::Eastern,
            1 => Self::Central,
            2 => Self::Mountain,
            3 => Self::Pacific,
            _ => Self::Utc,
        }
    }

    pub const fn standard_offset_hours(self) -> i32 {
        match self {
            Self::Eastern => -5,
            Self::Central => -6,
            Self::Mountain => -7,
            Self::Pacific => -8,
            Self::Utc => 0,
        }
    }

    pub const fn observes_us_dst(self) -> bool {
        !matches!(self, Self::Utc)
    }

    pub const fn to_iana(self) -> &'static str {
        match self {
            Self::Eastern => "America/New_York",
            Self::Central => "America/Chicago",
            Self::Mountain => "America/Denver",
            Self::Pacific => "America/Los_Angeles",
            Self::Utc => "UTC",
        }
    }

    pub fn from_iana(tz: &str) -> Self {
        let l = tz.trim().to_ascii_lowercase();
        if l.contains("new_york")
            || l.contains("eastern")
            || l.starts_with("est")
            || l.starts_with("edt")
        {
            Self::Eastern
        } else if l.contains("chicago")
            || l.contains("central")
            || l.starts_with("cst")
            || l.starts_with("cdt")
        {
            Self::Central
        } else if l.contains("denver")
            || l.contains("mountain")
            || l.contains("phoenix")
            || l.starts_with("mst")
            || l.starts_with("mdt")
        {
            Self::Mountain
        } else if l.contains("los_angeles")
            || l.contains("pacific")
            || l.starts_with("pst")
            || l.starts_with("pdt")
        {
            Self::Pacific
        } else if l == "utc" || l == "gmt" || l.contains("utc") {
            Self::Utc
        } else {
            Self::Central
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalClockSnapshot {
    pub hour_24: u8,
    pub minute: u8,
    pub date_label: StackStr<24>,
    pub valid: bool,
}

fn civil_from_days(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (
        (y + i64::from(m <= 2)).clamp(1970, 9999) as i32,
        m as u32,
        d as u32,
    )
}

fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = i64::from(y) - i64::from(m <= 2);
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u64;
    let m_adj = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * m_adj + 2) / 5 + u64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe as i64 - 719_468
}

fn weekday_from_days(days: i64) -> usize {
    (days + 4).rem_euclid(7) as usize
}

fn nth_sunday_day(year: i32, month: u32, nth: u32) -> u32 {
    let w1 = weekday_from_days(days_from_civil(year, month, 1)) as u32;
    let first_sun = 1 + ((7 - w1) % 7);
    first_sun + (nth - 1) * 7
}

fn is_us_dst_utc(unix_secs: i64, std_offset_hours: i32) -> bool {
    let std_local = unix_secs + i64::from(std_offset_hours) * 3600;
    let (year, _, _) = civil_from_days(std_local.div_euclid(86_400));
    let start_day = nth_sunday_day(year, 3, 2);
    let end_day = nth_sunday_day(year, 11, 1);
    let start_utc = days_from_civil(year, 3, start_day) * 86_400 + 2 * 3600
        - i64::from(std_offset_hours) * 3600;
    let end_utc = days_from_civil(year, 11, end_day) * 86_400 + 2 * 3600
        - i64::from(std_offset_hours + 1) * 3600;
    unix_secs >= start_utc && unix_secs < end_utc
}

pub fn format_local_clock_and_date(unix_secs: i64, tz: TimezoneChoice) -> LocalClockSnapshot {
    if !(MIN_VALID_UNIX_SECS..=MAX_VALID_UNIX_SECS).contains(&unix_secs) {
        return LocalClockSnapshot {
            hour_24: 0,
            minute: 0,
            date_label: StackStr::new(),
            valid: false,
        };
    }
    let mut off_h = tz.standard_offset_hours();
    if tz.observes_us_dst() && is_us_dst_utc(unix_secs, off_h) {
        off_h += 1;
    }
    let local_secs = unix_secs + i64::from(off_h) * 3600;
    let days = local_secs.div_euclid(86_400);
    let sec_of_day = local_secs.rem_euclid(86_400) as u32;
    let hour_24 = (sec_of_day / 3600) as u8;
    let minute = ((sec_of_day % 3600) / 60) as u8;

    let (_, month, day) = civil_from_days(days);
    const WDAYS: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let wday = WDAYS[weekday_from_days(days)];
    let mon = MONTHS[(month.saturating_sub(1) as usize).min(11)];
    let label = format!("{wday}, {mon} {day}");
    LocalClockSnapshot {
        hour_24,
        minute,
        date_label: StackStr::from_str_trunc(&label),
        valid: true,
    }
}

/// Mirror `HalEvent::Bluetooth` from `mzdd` into `KodoEngine`.
#[allow(clippy::too_many_arguments)]
pub fn apply_bt_event_to_kodo(
    engine: &mut KodoEngine,
    adapter_name: &str,
    discoverable: bool,
    remaining_s: u16,
    expired: bool,
    devices: &[BluetoothDevice],
    fault: Option<&str>,
    now_s: f64,
) {
    engine.set_pairing_state(
        discoverable,
        f32::from(remaining_s),
        expired,
        adapter_name.trim(),
    );
    let fault_val = fault.map(StackStr::from_str_trunc);
    engine.handle_input(KodoInput::CarPlayFault(fault_val), now_s);
    let ui_devs: Vec<PairedDeviceUi> = devices
        .iter()
        .take(6)
        .map(|d| PairedDeviceUi::new(&d.name, d.connected, d.connecting))
        .collect();
    engine.set_paired_devices(&ui_devs);
}

/// Mirror `HalEvent::BtSspRequest` into Kodo's 6-digit confirmation modal.
pub fn apply_bt_ssp_to_kodo(engine: &mut KodoEngine, name: &str, passkey: u32, now_s: f64) {
    engine.handle_input(
        KodoInput::SspConfirmRequest {
            device_name: StackStr::from_str_trunc(name),
            passkey,
        },
        now_s,
    );
}

pub fn clear_bt_ssp_in_kodo(engine: &mut KodoEngine, now_s: f64) {
    engine.handle_input(KodoInput::SspConfirmCleared, now_s);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timezone_civil_date_handles_dst_and_bounds() {
        // 2026-07-04 18:30:00 UTC -> 13:30 CDT (Sat, Jul 4)
        let snap = format_local_clock_and_date(1_783_189_800, TimezoneChoice::Central);
        assert!(snap.valid);
        assert_eq!(snap.hour_24, 13);
        assert_eq!(snap.minute, 30);
        assert_eq!(snap.date_label.as_str(), "Sat, Jul 4");

        let invalid = format_local_clock_and_date(100, TimezoneChoice::Central);
        assert!(!invalid.valid);
    }

    #[test]
    fn bt_event_ignores_empty_or_blank_adapter_name_and_preserves_default() {
        let mut engine = KodoEngine::new_live();
        assert_eq!(engine.frame().bt_adapter_name.as_str(), "Mazda Greenlight");

        apply_bt_event_to_kodo(&mut engine, "", true, 120, false, &[], None, 1.0);
        assert_eq!(engine.frame().bt_adapter_name.as_str(), "Mazda Greenlight");

        apply_bt_event_to_kodo(&mut engine, "   \t\n ", true, 115, false, &[], None, 2.0);
        assert_eq!(engine.frame().bt_adapter_name.as_str(), "Mazda Greenlight");

        apply_bt_event_to_kodo(
            &mut engine,
            " Mazda Greenlight ",
            true,
            110,
            false,
            &[],
            None,
            3.0,
        );
        assert_eq!(engine.frame().bt_adapter_name.as_str(), "Mazda Greenlight");

        // Real timeout expiry must set `pairing_expired = true` without being wiped.
        apply_bt_event_to_kodo(
            &mut engine,
            "Mazda Greenlight",
            false,
            0,
            true,
            &[],
            None,
            4.0,
        );
        assert!(!engine.frame().pairing_active);
        assert!(engine.frame().pairing_expired);
    }
}
