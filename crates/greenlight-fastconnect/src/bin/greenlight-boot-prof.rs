//! Standalone boot-stage latency profiler & timestamp emitter for Greenlight OS (Issue #3).
//!
//! Streams log files or stdin line-by-line under strict memory bounds (`64 KiB/line`,
//! `32 MiB/input`, AGENTS.md §4) — safe on the 1 GiB i.MX6Q CMU.
//!
//! Usage on bench CMU or host:
//!   # Stamp a shell milestone with exact CLOCK_MONOTONIC microseconds:
//!   greenlight-boot-prof --emit-stage hostapd_ready --detail wlan0
//!
//!   # Analyze one or more bench logs (dmesg, vpu.log, greenlightd.log, hostapd.log, NDJSON):
//!   greenlight-boot-prof /tmp/dmesg.log /tmp/vpu.log /tmp/greenlightd.log
//!   greenlight-boot-prof --json --strict /tmp/boot-capture.log

use greenlight_fastconnect::profiler::{BootProfiler, BootStage, LatencyBudget};
use std::env;
use std::fs::File;
use std::io::{self, BufReader};
use std::process::ExitCode;

/// Maximum bytes buffered for any single log line (AGENTS.md §4 bounded read).
const MAX_LINE_BYTES: usize = 64 * 1024;
/// Maximum bytes streamed from any single file or stdin input (32 MiB).
const MAX_INPUT_BYTES: u64 = 32 * 1024 * 1024;

#[cfg(unix)]
fn monotonic_now_us() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    if rc == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
        (ts.tv_sec as u64)
            .saturating_mul(1_000_000)
            .saturating_add((ts.tv_nsec as u64) / 1_000)
    } else {
        0
    }
}

#[cfg(not(unix))]
fn monotonic_now_us() -> u64 {
    0
}

fn print_usage() {
    eprintln!(
        "Usage: greenlight-boot-prof [options] [log_files...]\n\
         \n\
         Modes:\n\
         \x20 --emit-stage <stage>       Print a CLOCK_MONOTONIC BOOT_STAGE line and exit\n\
         \x20 --detail <text>            Optional detail token for --emit-stage\n\
         \n\
         Analysis Options (streams stdin if no log_files are given):\n\
         \x20 --json                     Output structured JSON report\n\
         \x20 --strict                   Exit 1 if any Issue #3 budget fails or no budgets evaluated\n\
         \x20 --warm-budget-ms <u64>     Warm connect budget in ms (default: 6000)\n\
         \x20 --perceived-budget-ms <u64> Perceived ACC->IDR budget in ms (default: 2000)\n\
         \x20 --vpu-budget-ms <u64>      Pre-warmed VPU attach->IDR budget in ms (default: 40)\n\
         \x20 --mdns-budget-ms <u64>     hostapd->fe80 mDNS budget in ms (default: 250)\n\
         \x20 -h, --help                 Show this help"
    );
}

fn parse_u64_arg(flag: &str, value: Option<String>) -> Result<u64, String> {
    let raw = value.ok_or_else(|| format!("missing value for {flag}"))?;
    raw.parse::<u64>()
        .map_err(|_| format!("invalid integer for {flag}: '{raw}'"))
}

fn main() -> ExitCode {
    let mut args = env::args().skip(1);
    let mut emit_stage: Option<String> = None;
    let mut emit_detail: Option<String> = None;
    let mut json_output = false;
    let mut strict = false;
    let mut budget = LatencyBudget::default();
    let mut files: Vec<String> = Vec::new();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--emit-stage" => {
                emit_stage = args.next();
                if emit_stage.is_none() {
                    eprintln!("error: --emit-stage requires a stage name");
                    return ExitCode::from(2);
                }
            }
            "--detail" => {
                emit_detail = args.next();
                if emit_detail.is_none() {
                    eprintln!("error: --detail requires a value");
                    return ExitCode::from(2);
                }
            }
            "--json" => json_output = true,
            "--strict" => strict = true,
            "--warm-budget-ms" => match parse_u64_arg("--warm-budget-ms", args.next()) {
                Ok(v) => budget.warm_connect_max_ms = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return ExitCode::from(2);
                }
            },
            "--perceived-budget-ms" => match parse_u64_arg("--perceived-budget-ms", args.next()) {
                Ok(v) => budget.perceived_acc_to_glass_max_ms = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return ExitCode::from(2);
                }
            },
            "--vpu-budget-ms" => match parse_u64_arg("--vpu-budget-ms", args.next()) {
                Ok(v) => budget.vpu_first_frame_max_ms = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return ExitCode::from(2);
                }
            },
            "--mdns-budget-ms" => match parse_u64_arg("--mdns-budget-ms", args.next()) {
                Ok(v) => budget.mdns_after_hostapd_max_ms = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return ExitCode::from(2);
                }
            },
            "-h" | "--help" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "-" => files.push("-".to_string()),
            other if other.starts_with("--") => {
                eprintln!("error: unknown option '{other}'");
                print_usage();
                return ExitCode::from(2);
            }
            path => files.push(path.to_string()),
        }
    }

    if let Some(stage_name) = emit_stage {
        let Some(stage) = BootStage::parse(&stage_name) else {
            eprintln!("error: unknown boot stage '{stage_name}'");
            return ExitCode::from(2);
        };
        let ts_us = monotonic_now_us();
        println!(
            "{}",
            BootProfiler::format_log_line(stage, ts_us, emit_detail.as_deref())
        );
        return ExitCode::SUCCESS;
    }

    let mut profiler = BootProfiler::new();
    if files.is_empty() {
        let stdin = io::stdin();
        let mut reader = BufReader::new(stdin.lock());
        if let Err(e) = profiler.ingest_reader(&mut reader, MAX_LINE_BYTES, MAX_INPUT_BYTES) {
            eprintln!("error: failed to stream stdin: {e}");
            return ExitCode::from(1);
        }
    } else {
        for path in &files {
            if path == "-" {
                let stdin = io::stdin();
                let mut reader = BufReader::new(stdin.lock());
                if let Err(e) =
                    profiler.ingest_reader(&mut reader, MAX_LINE_BYTES, MAX_INPUT_BYTES)
                {
                    eprintln!("error: failed to stream stdin: {e}");
                    return ExitCode::from(1);
                }
            } else {
                match File::open(path) {
                    Ok(file) => {
                        let mut reader = BufReader::new(file);
                        if let Err(e) =
                            profiler.ingest_reader(&mut reader, MAX_LINE_BYTES, MAX_INPUT_BYTES)
                        {
                            eprintln!("error: failed to stream '{path}': {e}");
                            return ExitCode::from(1);
                        }
                    }
                    Err(e) => {
                        eprintln!("error: failed to open '{path}': {e}");
                        return ExitCode::from(1);
                    }
                }
            }
        }
    }

    let report = profiler.build_report(budget);
    if json_output {
        match serde_json::to_string_pretty(&report) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: JSON serialization failed: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        print!("{}", report.render_table());
    }

    // P1-3: `--strict` must fail if NO budgets were evaluated (never vacuously PASS!).
    if strict
        && (report.waterfall.is_empty()
            || report.budget_checks.is_empty()
            || !report.all_budgets_passed)
    {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}
