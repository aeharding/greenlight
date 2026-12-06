//! Layer-1 Mazda Connect Gen-1 Renesas VIP SPI ATOD (`0x0081`/`0x0083`) Bench Calibration CLI.
//!
//! Derives and validates a serialized [`AtodCalibration`] from two DPS-150 bench reference points
//! (e.g., `11_500 mV` and `14_200 mV`), optionally verifying intermediate sweep points against a
//! maximum residual tolerance (`--max-residual-mv`, default `50 mV`).

use greenlight_hal::MAX_PLAUSIBLE_BATTERY_MV;
use greenlight_hal_mazda_gen1::vip::{
    AtodByteOrder, AtodCalibration, AtodSampleWidth, MSG_ATOD_RESPONSE_1,
};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const DEFAULT_MAX_RESIDUAL_MV: u32 = 50;

fn print_usage() {
    println!(
        "\
greenlight-mazda-atod {} — Mazda Gen-1 VIP SPI ATOD (0x0081/0x0083) Bench Calibration Tool

USAGE:
  greenlight-mazda-atod calibrate \\
    --raw-low <U16> --mv-low <MV> \\
    --raw-high <U16> --mv-high <MV> \\
    [--msg-id <0x0081|0x0083>] [--byte-offset <0..15>] [--width <u8|u16le|u16be>] \\
    [--min-valid-mv <MV>] [--max-valid-mv <MV>] \\
    [--check-raw <U16>[@<EXPECTED_MV>]]... [--max-residual-mv <MV>] \\
    [--out <JSON_PATH>]",
        env!("CARGO_PKG_VERSION")
    );
}

fn next_val(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`"))
}

fn parse_u16_auto(raw: &str) -> Result<u16, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u16::from_str_radix(hex, 16).map_err(|_| format!("invalid hex u16 `{raw}`"))
    } else {
        raw.parse::<u16>()
            .map_err(|_| format!("invalid u16 `{raw}`"))
    }
}

fn parse_sample_width(raw: &str) -> Result<AtodSampleWidth, String> {
    match raw.to_ascii_lowercase().as_str() {
        "u8" => Ok(AtodSampleWidth::U8),
        "u16le" | "u16-le" | "le" => Ok(AtodSampleWidth::U16(AtodByteOrder::LittleEndian)),
        "u16be" | "u16-be" | "be" => Ok(AtodSampleWidth::U16(AtodByteOrder::BigEndian)),
        _ => Err(format!(
            "invalid --width `{raw}` (expected u8, u16le, or u16be)"
        )),
    }
}

fn parse_check_spec(raw: &str) -> Result<(u16, Option<u32>), String> {
    if let Some((raw_part, mv_part)) = raw.split_once('@') {
        let sample = parse_u16_auto(raw_part)?;
        let expected_mv = mv_part
            .parse::<u32>()
            .map_err(|_| format!("invalid expected mV in --check-raw `{raw}`"))?;
        Ok((sample, Some(expected_mv)))
    } else {
        Ok((parse_u16_auto(raw)?, None))
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if matches!(args[0].as_str(), "-V" | "--version") {
        println!("greenlight-mazda-atod {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    let code = match args[0].as_str() {
        "calibrate" => cmd_calibrate(&args[1..]),
        other => {
            eprintln!("error: unknown subcommand `{other}`\n");
            print_usage();
            1
        }
    };
    ExitCode::from(code as u8)
}

fn cmd_calibrate(args: &[String]) -> i32 {
    let mut raw_low: Option<u16> = None;
    let mut mv_low: Option<u32> = None;
    let mut raw_high: Option<u16> = None;
    let mut mv_high: Option<u32> = None;
    let mut msg_id: u16 = MSG_ATOD_RESPONSE_1;
    let mut byte_offset: usize = 0;
    let mut width = AtodSampleWidth::U16(AtodByteOrder::LittleEndian);
    let mut min_valid_mv: Option<u32> = None;
    let mut max_valid_mv: Option<u32> = None;
    let mut checks: Vec<(u16, Option<u32>)> = Vec::new();
    let mut max_residual_mv: u32 = DEFAULT_MAX_RESIDUAL_MV;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--raw-low" => {
                    raw_low = Some(parse_u16_auto(&next_val(args, &mut i, "--raw-low")?)?);
                }
                "--mv-low" => {
                    mv_low = Some(
                        next_val(args, &mut i, "--mv-low")?
                            .parse()
                            .map_err(|_| "bad --mv-low")?,
                    );
                }
                "--raw-high" => {
                    raw_high = Some(parse_u16_auto(&next_val(args, &mut i, "--raw-high")?)?);
                }
                "--mv-high" => {
                    mv_high = Some(
                        next_val(args, &mut i, "--mv-high")?
                            .parse()
                            .map_err(|_| "bad --mv-high")?,
                    );
                }
                "--msg-id" => {
                    msg_id = parse_u16_auto(&next_val(args, &mut i, "--msg-id")?)?;
                }
                "--byte-offset" => {
                    byte_offset = next_val(args, &mut i, "--byte-offset")?
                        .parse()
                        .map_err(|_| "bad --byte-offset")?;
                }
                "--width" => {
                    width = parse_sample_width(&next_val(args, &mut i, "--width")?)?;
                }
                "--min-valid-mv" => {
                    min_valid_mv = Some(
                        next_val(args, &mut i, "--min-valid-mv")?
                            .parse()
                            .map_err(|_| "bad --min-valid-mv")?,
                    );
                }
                "--max-valid-mv" => {
                    max_valid_mv = Some(
                        next_val(args, &mut i, "--max-valid-mv")?
                            .parse()
                            .map_err(|_| "bad --max-valid-mv")?,
                    );
                }
                "--check-raw" => {
                    checks.push(parse_check_spec(&next_val(args, &mut i, "--check-raw")?)?);
                }
                "--max-residual-mv" => {
                    max_residual_mv = next_val(args, &mut i, "--max-residual-mv")?
                        .parse()
                        .map_err(|_| "bad --max-residual-mv")?;
                }
                "--out" => {
                    out_path = Some(PathBuf::from(next_val(args, &mut i, "--out")?));
                }
                other => return Err(format!("unknown arg `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = r {
            eprintln!("error: {e}");
            return 1;
        }
        i += 1;
    }

    let (Some(rl), Some(ml), Some(rh), Some(mh)) = (raw_low, mv_low, raw_high, mv_high) else {
        eprintln!("error: --raw-low, --mv-low, --raw-high, and --mv-high are required");
        return 1;
    };

    let mut cal = match AtodCalibration::from_two_points(msg_id, byte_offset, width, rl, ml, rh, mh)
    {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    if let Some(min_mv) = min_valid_mv {
        cal.min_valid_mv = min_mv;
    }
    if let Some(max_mv) = max_valid_mv {
        if max_mv > MAX_PLAUSIBLE_BATTERY_MV {
            eprintln!(
                "error: --max-valid-mv ({max_mv} mV) exceeds MAX_PLAUSIBLE_BATTERY_MV ({MAX_PLAUSIBLE_BATTERY_MV} mV)"
            );
            return 1;
        }
        cal.max_valid_mv = max_mv;
    }
    if !cal.is_valid() {
        eprintln!("error: resulting calibration failed validity checks (min_valid_mv > max_valid_mv?)");
        return 1;
    }

    let mut residual_failed = false;
    for (sample, expected_opt) in checks {
        match (cal.raw_to_mv(sample), expected_opt) {
            (Some(actual_mv), Some(expected_mv)) => {
                let err = actual_mv as i64 - expected_mv as i64;
                let abs_err = err.unsigned_abs();
                let status = if abs_err <= u64::from(max_residual_mv) {
                    "PASS"
                } else {
                    residual_failed = true;
                    "FAIL"
                };
                eprintln!(
                    "check raw={sample} -> {actual_mv} mV (expected={expected_mv} mV, residual={err:+} mV, tol=±{max_residual_mv} mV: {status})"
                );
            }
            (Some(actual_mv), None) => {
                eprintln!("check raw={sample} -> {actual_mv} mV");
            }
            (None, Some(expected_mv)) => {
                residual_failed = true;
                eprintln!(
                    "check raw={sample} -> OUT_OF_RANGE (expected={expected_mv} mV: FAIL)"
                );
            }
            (None, None) => {
                eprintln!("check raw={sample} -> OUT_OF_RANGE (fault)");
            }
        }
    }

    if residual_failed {
        eprintln!("error: one or more sweep check points exceeded ±{max_residual_mv} mV tolerance");
        return 2;
    }

    let json = serde_json::to_string_pretty(&cal).expect("serialize AtodCalibration");
    if let Some(path) = out_path {
        if let Err(e) = write_json_atomic(&path, &format!("{json}\n")) {
            eprintln!("error writing {}: {e}", path.display());
            return 1;
        }
        eprintln!("CALIBRATION_OK: wrote {}", path.display());
    } else {
        println!("{json}");
    }
    0
}

fn write_json_atomic(path: &Path, body: &str) -> Result<(), String> {
    if let Ok(meta) = fs::symlink_metadata(path)
        && (meta.file_type().is_symlink() || meta.file_type().is_dir())
    {
        return Err("output path must not be a symlink or directory".to_string());
    }
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| "invalid output filename".to_string())?;
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let tmp = parent.join(format!(".{fname}.tmp.{}", std::process::id()));
    let _ = fs::remove_file(&tmp);
    let mut f = OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(&tmp)
        .map_err(|e| format!("create temp {}: {e}", tmp.display()))?;
    if let Err(e) = f.write_all(body.as_bytes()).and_then(|()| f.sync_all()) {
        drop(f);
        let _ = fs::remove_file(&tmp);
        return Err(e.to_string());
    }
    drop(f);
    if let Err(e) = fs::rename(&tmp, path) {
        let _ = fs::remove_file(&tmp);
        return Err(e.to_string());
    }
    Ok(())
}
