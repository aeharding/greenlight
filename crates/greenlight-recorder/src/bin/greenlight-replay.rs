//! `greenlight-replay` — Deterministic Flight-Recorder Inspector & Replay CLI
//!
//! Runs natively on BOTH macOS (host analysis) and ARMv7 Linux CMU (live deterministic replay!):
//! - `greenlight-replay info <events.glrec>`:
//!   Prints session summary, anomalies, and exact hop-by-hop p50/p95/max latencies
//!   (`TOUCH_POLL`, `EV_QUEUE`, `EV_RTT`, `SC_PIPE`, `VPU`, `DRM_FLIP`).
//! - `greenlight-replay input <events.glrec> [--target 127.0.0.1:49876] [--speed 1.0] [--start-ms A] [--end-ms B] [--raw-touch]`:
//!   Deterministically replays recorded physical touch swipes & Commander knob clicks with
//!   microsecond-accurate original timing into live CarPlay (`49876`) or `greenlightd` (`49875`)!
//! - `greenlight-replay video <video.glvid> [--decoder /tmp/greenlight-h264-shm] [--speed 1.0]`:
//!   Deterministically feeds recorded real-car H.264 Annex-B frames with exact original inter-frame
//!   timing directly into `greenlight-vpu` (`CODA960`) -> `greenlightd` (`imx-drm`) — zero phone needed!
//! - `greenlight-replay extract-h264 <video.glvid> <out.h264> [out.pts.json]`:
//!   Extracts standard Annex-B H.264 bitstream + exact per-frame monotonic timestamps for video rendering.

use greenlight_recorder::{FlightEvent, read_glrec, read_glvid};
use std::fs::File;
use std::io::Write;
use std::net::UdpSocket;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

fn pct(sorted: &[u32], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = (((sorted.len() - 1) as f64) * p).round() as usize;
    f64::from(sorted[idx.min(sorted.len() - 1)]) / 1000.0
}

fn print_stat(label: &str, vals: &mut [u32]) {
    if vals.is_empty() {
        println!("  {label:<18} n=0");
        return;
    }
    vals.sort_unstable();
    println!(
        "  {label:<18} n={:<6} min={:6.2}ms  p50={:6.2}ms  p95={:6.2}ms  max={:6.2}ms",
        vals.len(),
        pct(vals, 0.0),
        pct(vals, 0.50),
        pct(vals, 0.95),
        pct(vals, 1.0)
    );
}

fn cmd_info(path: &str) {
    let f = File::open(path).expect("open glrec");
    let (recs, skipped) = read_glrec(f);
    if recs.is_empty() {
        println!("Empty recording ({skipped} truncated tail blocks).");
        return;
    }
    let t0 = recs.first().unwrap().ts_us;
    let t1 = recs.last().unwrap().ts_us;
    println!(
        "=== GLREC SUMMARY: {path} ===\nRecords: {}  Duration: {:.2}s  Truncated tail blocks: {}",
        recs.len(),
        (t1.saturating_sub(t0)) as f64 / 1e6,
        skipped
    );

    let mut touch_poll = Vec::new();
    let mut ev_q = Vec::new();
    let mut ev_rtt = Vec::new();
    let mut pipe_us = Vec::new();
    let mut vpu_us = Vec::new();
    let mut drm_us = Vec::new();
    let mut anomalies = Vec::new();

    for r in &recs {
        if let Some((reason, manual)) = r.anomaly_trigger() {
            anomalies.push((r.ts_us.saturating_sub(t0) as f64 / 1000.0, reason, manual));
        }
        match &r.ev {
            FlightEvent::TouchRaw { poll_us, .. } => touch_poll.push(*poll_us),
            FlightEvent::CpEvTx { queue_us, .. } => ev_q.push(*queue_us),
            FlightEvent::CpEvRx { rtt_us, .. } => ev_rtt.push(*rtt_us),
            FlightEvent::CpScRx { pipe_us: pu, .. } => pipe_us.push(*pu),
            FlightEvent::VpuFrame { vpu_us: vu, .. } => vpu_us.push(*vu),
            FlightEvent::DrmFlip { flip_us, .. } => drm_us.push(*flip_us),
            _ => {}
        }
    }

    println!("\nHop Latency Percentiles:");
    print_stat("LVDS touch poll", &mut touch_poll);
    print_stat("CarPlay EV queue", &mut ev_q);
    print_stat("CarPlay EV RTT", &mut ev_rtt);
    print_stat("CarPlay pipe wr", &mut pipe_us);
    print_stat("CODA960 VPU dec", &mut vpu_us);
    print_stat("DRM plane flip", &mut drm_us);

    println!("\nAnomalies & Bookmarks ({}):", anomalies.len());
    for (dt_ms, reason, manual) in anomalies.iter().take(40) {
        println!(
            "  +{:8.1}ms  [{}] {}",
            dt_ms,
            if *manual { "MANUAL" } else { "AUTO" },
            reason
        );
    }
}

fn cmd_replay_input(args: &[String]) {
    let path = &args[0];
    let mut target = "127.0.0.1:49876".to_string();
    let mut speed = 1.0f64;
    let mut start_ms: Option<f64> = None;
    let mut end_ms: Option<f64> = None;
    let mut use_raw_touch = false;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--target" if i + 1 < args.len() => {
                target = args[i + 1].clone();
                i += 2;
            }
            "--speed" if i + 1 < args.len() => {
                speed = args[i + 1].parse::<f64>().unwrap_or(1.0).max(0.05);
                i += 2;
            }
            "--start-ms" if i + 1 < args.len() => {
                start_ms = args[i + 1].parse().ok();
                i += 2;
            }
            "--end-ms" if i + 1 < args.len() => {
                end_ms = args[i + 1].parse().ok();
                i += 2;
            }
            "--raw-touch" => {
                use_raw_touch = true;
                i += 1;
            }
            _ => i += 1,
        }
    }

    let f = File::open(path).expect("open glrec");
    let (recs, _) = read_glrec(f);
    if recs.is_empty() {
        eprintln!("No records to replay.");
        return;
    }
    let t0_rec = recs.first().unwrap().ts_us;
    let mut schedule: Vec<(u64, String)> = Vec::new();
    for r in &recs {
        let rel_ms = (r.ts_us.saturating_sub(t0_rec)) as f64 / 1000.0;
        if let Some(s) = start_ms
            && rel_ms < s
        {
            continue;
        }
        if let Some(e) = end_ms
            && rel_ms > e
        {
            continue;
        }
        match &r.ev {
            FlightEvent::TouchRaw { phase, x, y, .. } if use_raw_touch => {
                let down = if *phase == 2 { 0 } else { 1 };
                schedule.push((r.ts_us, format!("T {down} {x} {y}")));
            }
            FlightEvent::TouchHid {
                action,
                down,
                x,
                y,
            } if !use_raw_touch && action != "held" => {
                schedule.push((r.ts_us, format!("T {} {x} {y}", i32::from(*down))));
            }
            FlightEvent::KnobHid {
                sel,
                back,
                home,
                dx,
                dy,
                wheel,
            } => {
                schedule.push((
                    r.ts_us,
                    format!(
                        "K {} {} {} {dx} {dy} {wheel}",
                        i32::from(*sel),
                        i32::from(*back),
                        i32::from(*home)
                    ),
                ));
            }
            _ => {}
        }
    }

    if schedule.is_empty() {
        eprintln!("No touch/knob input events found in selected window.");
        return;
    }

    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind udp");
    let base_us = schedule[0].0;
    let wall_t0 = Instant::now();
    println!(
        "Replaying {} input events to {} at {:.2}x speed (span {:.2}s)...",
        schedule.len(),
        target,
        speed,
        (schedule.last().unwrap().0.saturating_sub(base_us)) as f64 / 1e6
    );
    for (ts, payload) in &schedule {
        let target_us = (((*ts).saturating_sub(base_us)) as f64 / speed) as u64;
        let target_dur = Duration::from_micros(target_us);
        let elapsed = wall_t0.elapsed();
        if target_dur > elapsed {
            thread::sleep(target_dur - elapsed);
        }
        let _ = sock.send_to(payload.as_bytes(), &target);
    }
    println!("Input replay complete.");
}

fn cmd_replay_video(args: &[String]) {
    let path = &args[0];
    let mut decoder = "/tmp/greenlight-h264-shm".to_string();
    let mut shm_path = "/dev/shm/greenlight-projection.bgra".to_string();
    let mut speed = 1.0f64;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--decoder" if i + 1 < args.len() => {
                decoder = args[i + 1].clone();
                i += 2;
            }
            "--shm" if i + 1 < args.len() => {
                shm_path = args[i + 1].clone();
                i += 2;
            }
            "--speed" if i + 1 < args.len() => {
                speed = args[i + 1].parse::<f64>().unwrap_or(1.0).max(0.05);
                i += 2;
            }
            _ => i += 1,
        }
    }

    let f = File::open(path).expect("open glvid");
    let clip = read_glvid(f).expect("parse glvid");
    if clip.frames.is_empty() {
        eprintln!("No video frames in {path}.");
        return;
    }

    println!(
        "Replaying {} H.264 frames ({}x{}, sps={}B) into {} at {:.2}x speed...",
        clip.frames.len(),
        clip.width,
        clip.height,
        clip.sps_pps.len(),
        decoder,
        speed
    );

    let mut child = Command::new(&decoder)
        .arg(&shm_path)
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn decoder");
    let mut stdin = child.stdin.take().expect("decoder stdin");

    if !clip.sps_pps.is_empty() {
        let len = (clip.sps_pps.len() as u32).to_le_bytes();
        let _ = stdin.write_all(&len);
        let _ = stdin.write_all(&clip.sps_pps);
        let _ = stdin.flush();
    }

    let base_us = clip.frames[0].mono_us;
    let wall_t0 = Instant::now();
    for fr in &clip.frames {
        let target_us = ((fr.mono_us.saturating_sub(base_us)) as f64 / speed) as u64;
        let target_dur = Duration::from_micros(target_us);
        let elapsed = wall_t0.elapsed();
        if target_dur > elapsed {
            thread::sleep(target_dur - elapsed);
        }
        let len = (fr.data.len() as u32).to_le_bytes();
        if stdin.write_all(&len).is_err() || stdin.write_all(&fr.data).is_err() {
            break;
        }
        let _ = stdin.flush();
    }
    drop(stdin);
    let _ = child.wait();
    println!("Video replay complete.");
}

fn cmd_extract_h264(args: &[String]) {
    let src = &args[0];
    let dst_h264 = &args[1];
    let dst_pts = args.get(2);

    let f = File::open(src).expect("open glvid");
    let clip = read_glvid(f).expect("parse glvid");
    let mut out = File::create(dst_h264).expect("create h264");
    if !clip.sps_pps.is_empty() {
        out.write_all(&clip.sps_pps).expect("write sps");
    }
    let mut pts_meta = Vec::with_capacity(clip.frames.len());
    for fr in &clip.frames {
        out.write_all(&fr.data).expect("write frame");
        pts_meta.push(serde_json::json!({
            "mono_us": fr.mono_us,
            "seq": fr.seq,
            "flags": fr.flags,
            "bytes": fr.data.len(),
        }));
    }
    if let Some(pts_path) = dst_pts {
        let meta = serde_json::json!({
            "width": clip.width,
            "height": clip.height,
            "sps_bytes": clip.sps_pps.len(),
            "frames": pts_meta,
        });
        std::fs::write(pts_path, serde_json::to_string(&meta).unwrap()).expect("write pts");
    }
    println!(
        "Extracted {} frames ({}x{}) to {}",
        clip.frames.len(),
        clip.width,
        clip.height,
        dst_h264
    );
}

fn usage() {
    eprintln!(
        "Usage:\n  greenlight-replay info <events.glrec>\n  greenlight-replay input <events.glrec> [--target 127.0.0.1:49876] [--speed 1.0] [--start-ms A] [--end-ms B] [--raw-touch]\n  greenlight-replay video <video.glvid> [--decoder /tmp/greenlight-h264-shm] [--speed 1.0]\n  greenlight-replay extract-h264 <video.glvid> <out.h264> [out.pts.json]"
    );
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        usage();
        std::process::exit(2);
    }
    match args[0].as_str() {
        "info" => cmd_info(&args[1]),
        "input" => cmd_replay_input(&args[1..]),
        "video" => cmd_replay_video(&args[1..]),
        "extract-h264" if args.len() >= 3 => cmd_extract_h264(&args[1..]),
        _ => {
            usage();
            std::process::exit(2);
        }
    }
}
