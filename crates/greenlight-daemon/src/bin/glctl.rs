//! `glctl` — Greenlight OS Control & OEM Vehicle HAL Capability CLI (#31 Track 3).
//!
//! Speaks two clean local transports:
//! 1. **Vehicle HAL Unix IPC** (`/run/greenlight/vehicle-hal.sock`, `--sock <PATH>` /
//!    `GREENLIGHT_VEHICLE_HAL_SOCK`): structured NDJSON `v: 1` query & control for Kodo Rule 05
//!    `HalCapabilities`, binary-verified `VBS_AM` `0x0189` Bose EQ, ADD HUD, and BCM settings.
//!    Returns explicit non-zero exit codes on `DISABLED_BY_POLICY`, `UNSUPPORTED`,
//!    `INHIBITED_BY_REVERSE`, `INHIBITED_BY_TBT_OWNER`, and `INVALID_VALUE` — NEVER reports silent OK!
//! 2. **Legacy UDP Control Passthrough** (`127.0.0.1:49875`, `GREENLIGHT_CTL_ADDR`): preserves
//!    100% compatibility with existing `glctl home|view|knob|reverse|mark|...` bench scripts.

use greenlight_daemon::vehicle_hal_ipc::{
    DEFAULT_CLIENT_IO_TIMEOUT, HudGuidanceSource, VehicleHalRequest, VehicleHalResponse,
    VehicleHalStatus, default_socket_path, parse_audio_eq_param, parse_vehicle_setting_key,
    parse_vehicle_setting_value,
};
#[cfg(unix)]
use greenlight_daemon::vehicle_hal_ipc::send_vehicle_hal_request;
use std::net::UdpSocket;
use std::path::PathBuf;
use std::process::ExitCode;

const DEFAULT_UDP_CTL_ADDR: &str = "127.0.0.1:49875";

#[derive(Debug, Clone, PartialEq, Eq)]
enum ParsedCli {
    Help,
    VehicleHal {
        sock: PathBuf,
        json: bool,
        req: VehicleHalRequest,
    },
    LegacyUdp {
        line: String,
    },
}

fn usage() -> &'static str {
    "Usage:
  glctl [--sock <PATH>] [--json] capabilities
  glctl [--sock <PATH>] [--json] system <status|reboot-stock|uninstall|usb-update|dismiss-first-boot|dismiss-blocked>
  glctl [--sock <PATH>] [--json] eq set <bass|treble|fade|balance|speed_volume|centerpoint|audiopilot> <value>
  glctl [--sock <PATH>] [--json] setting set <key> <true|false|int>
  glctl [--sock <PATH>] [--json] hud brightness <0..=100>
  glctl [--sock <PATH>] [--json] hud clear
  glctl <legacy-udp-command...>   (e.g. home, view settings, knob 1, reverse 1, mark <reason>)"
}

fn parse_cli(args: &[String]) -> Result<ParsedCli, String> {
    let mut sock = default_socket_path();
    let mut json = false;
    let mut rest: Vec<&str> = Vec::new();
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => return Ok(ParsedCli::Help),
            "--json" => {
                json = true;
                i += 1;
            }
            "--sock" => {
                let val = args
                    .get(i + 1)
                    .ok_or_else(|| "--sock requires a Unix socket path".to_string())?;
                if val.trim().is_empty() || val.starts_with('-') {
                    return Err("--sock requires a valid Unix socket path".to_string());
                }
                sock = PathBuf::from(val);
                i += 2;
            }
            other => {
                rest.push(other);
                i += 1;
            }
        }
    }

    if rest.is_empty() {
        return Ok(ParsedCli::Help);
    }

    match rest[0] {
        "capabilities" | "caps" => {
            if rest.len() != 1 {
                return Err("expected: glctl capabilities".to_string());
            }
            Ok(ParsedCli::VehicleHal {
                sock,
                json,
                req: VehicleHalRequest::GetCapabilities,
            })
        }
        "system" => {
            if rest.len() != 2 {
                return Err(
                    "expected: glctl system <status|reboot-stock|uninstall|usb-update|dismiss-first-boot|dismiss-blocked>"
                        .to_string(),
                );
            }
            let req = match rest[1] {
                "status" => VehicleHalRequest::GetSystemLifecycle,
                "reboot-stock" => VehicleHalRequest::RebootToStock,
                "uninstall" => VehicleHalRequest::UninstallGreenlight,
                "usb-update" => VehicleHalRequest::UsbUpdate,
                "dismiss-first-boot" => VehicleHalRequest::DismissFirstBootNotice,
                "dismiss-blocked" => VehicleHalRequest::DismissTransitionBlocked,
                other => {
                    return Err(format!(
                        "unknown system subcommand '{other}' (expected status|reboot-stock|uninstall|usb-update|dismiss-first-boot|dismiss-blocked)"
                    ));
                }
            };
            Ok(ParsedCli::VehicleHal { sock, json, req })
        }
        "eq" => {
            if rest.len() != 4 || rest[1] != "set" {
                return Err("expected: glctl eq set <param> <i8>".to_string());
            }
            let param = parse_audio_eq_param(rest[2]).ok_or_else(|| {
                format!(
                    "unknown EQ param '{}' (expected bass|treble|fade|balance|speed_volume|centerpoint|audiopilot)",
                    rest[2]
                )
            })?;
            let value = rest[3]
                .parse::<i8>()
                .map_err(|_| format!("invalid i8 EQ value '{}'", rest[3]))?;
            Ok(ParsedCli::VehicleHal {
                sock,
                json,
                req: VehicleHalRequest::SetAudioEq { param, value },
            })
        }
        "setting" => {
            if rest.len() != 4 || rest[1] != "set" {
                return Err("expected: glctl setting set <key> <bool|int>".to_string());
            }
            let key = parse_vehicle_setting_key(rest[2])
                .ok_or_else(|| format!("unknown vehicle setting key '{}'", rest[2]))?;
            let value = parse_vehicle_setting_value(rest[3])
                .ok_or_else(|| format!("invalid setting value '{}' (expected true|false|int)", rest[3]))?;
            Ok(ParsedCli::VehicleHal {
                sock,
                json,
                req: VehicleHalRequest::SetVehicleSetting { key, value },
            })
        }
        "hud" => match rest.get(1).copied() {
            Some("brightness") => {
                if rest.len() != 3 {
                    return Err("expected: glctl hud brightness <0..=100>".to_string());
                }
                let percent = rest[2]
                    .parse::<u8>()
                    .map_err(|_| format!("invalid HUD brightness '{}' (expected 0..=100)", rest[2]))?;
                Ok(ParsedCli::VehicleHal {
                    sock,
                    json,
                    req: VehicleHalRequest::SetHudBrightness { percent },
                })
            }
            Some("clear") => {
                if rest.len() != 2 {
                    return Err("expected: glctl hud clear".to_string());
                }
                Ok(ParsedCli::VehicleHal {
                    sock,
                    json,
                    req: VehicleHalRequest::ClearHud {
                        source: HudGuidanceSource::Manual,
                    },
                })
            }
            _ => Err("expected: glctl hud <brightness 0..=100 | clear>".to_string()),
        },
        _ => Ok(ParsedCli::LegacyUdp {
            line: rest.join(" "),
        }),
    }
}

fn status_exit_code(status: VehicleHalStatus) -> ExitCode {
    match status {
        VehicleHalStatus::Ok => ExitCode::SUCCESS,
        VehicleHalStatus::Unsupported
        | VehicleHalStatus::DisabledByPolicy
        | VehicleHalStatus::InhibitedByReverse
        | VehicleHalStatus::InhibitedByTbtOwner
        | VehicleHalStatus::BlockedByInterlock
        | VehicleHalStatus::InvalidValue
        | VehicleHalStatus::BadRequest => ExitCode::from(2),
    }
}

fn format_response_human(resp: &VehicleHalResponse) -> String {
    if let Some(ref sys) = resp.system_lifecycle {
        let usb_summary = match sys.usb_key {
            Some(ref k) => format!("{:?} v{} ({})", k.kind, k.version, k.layout),
            None => "none".to_string(),
        };
        let blocks: Vec<String> = sys
            .interlocks
            .block_reasons
            .iter()
            .map(|b| format!("{b:?}"))
            .collect();
        format!(
            "STATUS: {} — {}\n\
             install_mode={:?} storage={} ({:?}) sd_inserted={} sd_maps={} first_boot_usb={}\n\
             interlocks: ready={} reverse={} acc_on={} speed_kph_x10={:?} parked={:?} batt_mv={:?} bench={} backup_ok={} blocks=[{}]\n\
             usb_key={} transition={:?}",
            resp.status.as_code(),
            resp.detail,
            sys.install_mode,
            sys.storage_label,
            sys.storage_mode,
            sys.sd_card_inserted,
            sys.optional_sd_maps_present,
            sys.first_boot_usb_present,
            sys.interlocks.ready_for_flash,
            sys.interlocks.reverse_active,
            sys.interlocks.acc_on,
            sys.interlocks.speed_kph_x10,
            sys.interlocks.parked,
            sys.interlocks.battery_mv,
            sys.interlocks.bench_override,
            sys.interlocks.stock_backup_verified,
            blocks.join(","),
            usb_summary,
            sys.transition,
        )
    } else if let Some(ref caps) = resp.capabilities {
        let eq_list: Vec<&str> = caps.bose_eq_verified.iter().map(|p| p.as_str()).collect();
        let bcm_list: Vec<&str> = caps
            .bcm_settings_verified
            .iter()
            .map(|k| k.as_str())
            .collect();
        format!(
            "STATUS: {}\n\
             board_id={} display={}x{} reverse_active={} tbt_owner={:?}\n\
             bose_amp_present={} bose_eq_verified=[{}] vbs_am_eq_tx={}\n\
             add_hud_present={} add_hud_verified={} add_hud_tx={} hud_active={} hud_brightness={}%\n\
             bcm_settings_verified=[{}] bcm_settings_tx={}",
            resp.status.as_code(),
            caps.hal.board_id,
            caps.hal.display_width,
            caps.hal.display_height,
            caps.reverse_active,
            caps.active_tbt_owner,
            caps.bose_amp_present,
            eq_list.join(","),
            caps.tx_policy.vbs_am_eq_tx_enabled,
            caps.add_hud_present,
            caps.add_hud_verified,
            caps.tx_policy.add_hud_tx_enabled,
            caps.hud_guidance_active,
            caps.hud_brightness_percent,
            bcm_list.join(","),
            caps.tx_policy.bcm_settings_tx_enabled,
        )
    } else {
        format!(
            "STATUS: {} (vip_tx={} persisted={}) — {}",
            resp.status.as_code(),
            resp.vip_frames_queued,
            resp.persisted,
            resp.detail
        )
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let parsed = match parse_cli(&args) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("glctl error: {e}\n{}", usage());
            return ExitCode::from(1);
        }
    };

    match parsed {
        ParsedCli::Help => {
            println!("{}", usage());
            ExitCode::SUCCESS
        }
        ParsedCli::LegacyUdp { line } => {
            let addr = std::env::var("GREENLIGHT_CTL_ADDR")
                .ok()
                .filter(|s| !s.trim().is_empty())
                .unwrap_or_else(|| DEFAULT_UDP_CTL_ADDR.to_string());
            let Ok(sock) = UdpSocket::bind("127.0.0.1:0") else {
                eprintln!("glctl error: failed to bind local UDP socket");
                return ExitCode::from(1);
            };
            if let Err(e) = sock.send_to(format!("{line}\n").as_bytes(), &addr) {
                eprintln!("glctl error: failed to send to udp://{addr}: {e}");
                return ExitCode::from(1);
            }
            ExitCode::SUCCESS
        }
        #[cfg(unix)]
        ParsedCli::VehicleHal { sock, json, req } => {
            match send_vehicle_hal_request(&sock, req, DEFAULT_CLIENT_IO_TIMEOUT) {
                Ok(resp) => {
                    if json {
                        match serde_json::to_string_pretty(&resp) {
                            Ok(s) => println!("{s}"),
                            Err(e) => {
                                eprintln!("glctl error: serialize response: {e}");
                                return ExitCode::from(1);
                            }
                        }
                    } else {
                        println!("{}", format_response_human(&resp));
                    }
                    status_exit_code(resp.status)
                }
                Err(e) => {
                    eprintln!("glctl error: failed to contact {}: {e}", sock.display());
                    ExitCode::from(1)
                }
            }
        }
        #[cfg(not(unix))]
        ParsedCli::VehicleHal { .. } => {
            eprintln!("glctl error: Unix domain sockets are required for Vehicle HAL IPC");
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::{AudioEqParam, VehicleSettingKey, VehicleSettingValue};

    #[test]
    fn cli_parser_supports_capabilities_eq_settings_hud_and_legacy_udp() {
        let caps = parse_cli(&["--json".into(), "capabilities".into()]).unwrap();
        assert!(matches!(
            caps,
            ParsedCli::VehicleHal {
                json: true,
                req: VehicleHalRequest::GetCapabilities,
                ..
            }
        ));

        let eq = parse_cli(&[
            "--sock".into(),
            "/tmp/test.sock".into(),
            "eq".into(),
            "set".into(),
            "centerpoint".into(),
            "1".into(),
        ])
        .unwrap();
        assert!(matches!(
            eq,
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::SetAudioEq {
                    param: AudioEqParam::Centerpoint,
                    value: 1,
                },
                ..
            }
        ));

        let setting = parse_cli(&[
            "setting".into(),
            "set".into(),
            "walk_away_lock".into(),
            "true".into(),
        ])
        .unwrap();
        assert!(matches!(
            setting,
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::SetVehicleSetting {
                    key: VehicleSettingKey::WalkAwayLock,
                    value: VehicleSettingValue::Bool(true),
                },
                ..
            }
        ));

        let hud = parse_cli(&["hud".into(), "brightness".into(), "75".into()]).unwrap();
        assert!(matches!(
            hud,
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::SetHudBrightness { percent: 75 },
                ..
            }
        ));

        let legacy = parse_cli(&["view".into(), "settings".into()]).unwrap();
        assert_eq!(
            legacy,
            ParsedCli::LegacyUdp {
                line: "view settings".into()
            }
        );

        assert!(parse_cli(&["eq".into(), "set".into(), "bogus".into(), "1".into()]).is_err());
        assert!(parse_cli(&["setting".into(), "set".into(), "nope".into(), "1".into()]).is_err());
        assert!(parse_cli(&["capabilities".into(), "extra".into()]).is_err());
        assert!(parse_cli(&["hud".into(), "clear".into(), "extra".into()]).is_err());
        assert!(parse_cli(&["--sock".into(), "--json".into(), "capabilities".into()]).is_err());

        assert!(matches!(
            parse_cli(&["system".into(), "status".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::GetSystemLifecycle,
                ..
            }
        ));
        assert!(matches!(
            parse_cli(&["system".into(), "reboot-stock".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::RebootToStock,
                ..
            }
        ));
        assert!(matches!(
            parse_cli(&["system".into(), "uninstall".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::UninstallGreenlight,
                ..
            }
        ));
        assert!(matches!(
            parse_cli(&["system".into(), "usb-update".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::UsbUpdate,
                ..
            }
        ));
        assert!(matches!(
            parse_cli(&["system".into(), "dismiss-first-boot".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::DismissFirstBootNotice,
                ..
            }
        ));
        assert!(matches!(
            parse_cli(&["system".into(), "dismiss-blocked".into()]).unwrap(),
            ParsedCli::VehicleHal {
                req: VehicleHalRequest::DismissTransitionBlocked,
                ..
            }
        ));
        assert!(parse_cli(&["system".into(), "bogus".into()]).is_err());
    }

    #[test]
    fn exit_codes_are_explicitly_nonzero_on_disabled_by_policy_and_unsupported() {
        assert_eq!(status_exit_code(VehicleHalStatus::Ok), ExitCode::SUCCESS);
        assert_ne!(
            status_exit_code(VehicleHalStatus::DisabledByPolicy),
            ExitCode::SUCCESS
        );
        assert_ne!(
            status_exit_code(VehicleHalStatus::Unsupported),
            ExitCode::SUCCESS
        );
        assert_ne!(
            status_exit_code(VehicleHalStatus::InhibitedByReverse),
            ExitCode::SUCCESS
        );
        assert_ne!(
            status_exit_code(VehicleHalStatus::BlockedByInterlock),
            ExitCode::SUCCESS
        );
        assert_ne!(
            status_exit_code(VehicleHalStatus::InvalidValue),
            ExitCode::SUCCESS
        );

        let rej = VehicleHalResponse::rejected(
            VehicleHalStatus::DisabledByPolicy,
            "VBS_AM TX disabled by default",
        );
        let text = format_response_human(&rej);
        assert!(text.contains("DISABLED_BY_POLICY"));
        assert!(!text.contains("STATUS: OK"));
    }
}
