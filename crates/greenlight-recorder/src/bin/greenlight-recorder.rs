//! `greenlight-recorder` — Greenlight OS Black-Box Flight Recorder Daemon
//!
//! Runs at low priority (`nice +10`) so hot paths (`greenlightd`, `greenlight-vpu`,
//! `greenlight-carplay-rx`) never stall by even 1 us:
//! - Listens on `/run/greenlight/flightrec.sock` (`AF_UNIX`, `SOCK_DGRAM`, 2 MiB rcvbuf)
//! - Tails `/dev/kmsg` live for kernel warnings, `wlcore`, `coda`, `imx-uart`, `imx-drm`
//! - Samples 1 Hz system/RF/UART/CPU/thermal telemetry
//! - Persists CRC32-framed `.glrec` sessions onto removable USB/SD (`/mnt/recorder/greenlight-recorder`)
//!   with strict auto-pruning quotas (ZERO internal flash writes!)
//! - Automatically pins ±30s incident bundles (events + raw H.264 `.glvid` from `/dev/shm/greenlight-h264-ring`
//!   + full system snapshot) on any hitch/crash/anomaly OR manual `glctl mark` / Commander hold-Mute!
//! - Optionally mirrors events & pinned incident bundles to a bench collector (`GL_COLLECTOR_HOST`,
//!   unset/disabled by default; UDP `:5514` + TCP `:5515` when explicitly configured).

#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("greenlight-recorder daemon targets Linux CMU; use greenlight-replay on host.");
}

#[cfg(target_os = "linux")]
fn main() {
    linux_daemon::run();
}

#[cfg(target_os = "linux")]
mod linux_daemon {
    use greenlight_recorder::{
        FLIGHTREC_SOCK_PATH, FlightEvent, FlightRecord, GlrecWriter, H264_RING_HEADER_BYTES,
        H264_RING_SHM_PATH, H264_RING_TOTAL_BYTES, h264_ring_snapshot_read_len, mono_us,
        write_h264_ring_snapshot,
    };
    use std::collections::VecDeque;
    use std::fs::{self, File, OpenOptions};
    use std::io::{BufWriter, Read, Write};
    use std::net::{TcpStream, UdpSocket};
    use std::os::unix::io::AsRawFd;
    use std::os::unix::net::UnixDatagram;
    use std::path::{Path, PathBuf};
    use std::process::Command;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::mpsc::{self, SyncSender, TrySendError};
    use std::sync::{Arc, Mutex};
    use std::thread::{self, JoinHandle};
    use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

    const MAX_RING_EVENTS: usize = 16_000;
    const SESSIONS_QUOTA_BYTES: u64 = 1024 * 1024 * 1024; // 1 GiB rolling drive sessions
    const INCIDENTS_QUOTA_BYTES: u64 = 4 * 1024 * 1024 * 1024; // 4 GiB pinned incidents
    const AUTO_COOLDOWN_SECS: u64 = 60;
    const POST_TRIGGER_SECS: u64 = 4;
    const FINALIZE_QUEUE_DEPTH: usize = 4;

    static STOP_FLAG: AtomicBool = AtomicBool::new(false);

    extern "C" fn on_signal(_sig: libc::c_int) {
        STOP_FLAG.store(true, Ordering::SeqCst);
    }

    struct PendingIncident {
        id: String,
        reason: String,
        manual: bool,
        trigger_ts_us: u64,
        finalize_at: Instant,
    }

    struct FinalizeJob {
        id: String,
        boot_id: String,
        reason: String,
        manual: bool,
        trigger_ts_us: u64,
        incidents_dir: PathBuf,
        ring_shm_path: PathBuf,
        collector_host: Option<String>,
        capture_sys_snapshot: bool,
        events: Vec<Arc<[u8]>>,
    }

    fn is_removable_block(dev_name: &str) -> bool {
        // Strictly reject internal eMMC/NAND/MTD even if ever enabled; allow USB sd* or removable mmcblk0
        if dev_name.starts_with("mtd") || dev_name.starts_with("mmcblk2") {
            return false;
        }
        let base = if dev_name.starts_with("mmcblk") {
            dev_name.split('p').next().unwrap_or(dev_name)
        } else {
            dev_name.trim_end_matches(|c: char| c.is_ascii_digit())
        };
        let sys_rem = format!("/sys/block/{base}/removable");
        if let Ok(s) = fs::read_to_string(&sys_rem)
            && s.trim() == "1"
        {
            return true;
        }
        // USB mass storage drives on i.MX6 may report removable=0 on some hubs; check sysfs usb path
        if let Ok(link) = fs::read_link(format!("/sys/block/{base}")) {
            let p = link.to_string_lossy();
            if p.contains("/usb") {
                return true;
            }
        }
        false
    }

    fn try_writable_root(mount_point: &Path) -> Option<PathBuf> {
        let root = mount_point.join("greenlight-recorder");
        fs::create_dir_all(&root).ok()?;
        let probe = root.join(".write_probe");
        File::create(&probe).ok()?;
        let _ = fs::remove_file(&probe);
        Some(root)
    }

    /// Safely use or mount the first writable removable USB flash drive or SD partition.
    /// Checks `/mnt/recorder` and `/mnt/usb` (if already mounted rw), otherwise mounts removable
    /// `/dev/sd*` or `/dev/mmcblk0*` `noatime` at `/mnt/recorder`. Falls back to RAM-only `/tmp`.
    fn mount_recorder_root() -> (PathBuf, bool) {
        let mounts = fs::read_to_string("/proc/mounts").unwrap_or_default();
        for mp in ["/mnt/recorder", "/mnt/usb"] {
            if mounts.lines().any(|l| l.split_whitespace().nth(1) == Some(mp))
                && let Some(root) = try_writable_root(Path::new(mp))
            {
                eprintln!("GLREC_STORAGE_EXISTING: {}", root.display());
                return (root, true);
            }
        }

        let mnt = Path::new("/mnt/recorder");
        let _ = fs::create_dir_all(mnt);
        let candidates = ["sda1", "sda", "sdb1", "sdb", "mmcblk0p1", "mmcblk0"];
        for dev in candidates {
            let dev_path = format!("/dev/{dev}");
            if !Path::new(&dev_path).exists() || !is_removable_block(dev) {
                continue;
            }
            for fstype in ["vfat", "ext4"] {
                let opts = if fstype == "vfat" {
                    "rw,noatime,shortname=mixed,utf8"
                } else {
                    "rw,noatime"
                };
                let ok = Command::new("/bin/mount")
                    .args(["-t", fstype, "-o", opts, &dev_path, "/mnt/recorder"])
                    .status()
                    .map(|s| s.success())
                    .unwrap_or(false);
                if ok {
                    if let Some(root) = try_writable_root(mnt) {
                        eprintln!("GLREC_STORAGE_MOUNTED: {dev_path} ({fstype}) -> {}", root.display());
                        return (root, true);
                    }
                    let _ = Command::new("/bin/umount").arg("/mnt/recorder").status();
                }
            }
        }

        let fallback = PathBuf::from("/tmp/greenlight-recorder");
        let _ = fs::create_dir_all(&fallback);
        eprintln!("GLREC_STORAGE_RAM_ONLY: {}", fallback.display());
        (fallback, false)
    }

    fn dir_size_bytes(path: &Path) -> u64 {
        let mut total = 0u64;
        if let Ok(rd) = fs::read_dir(path) {
            for ent in rd.flatten() {
                let p = ent.path();
                if let Ok(md) = ent.metadata() {
                    if md.is_dir() {
                        total = total.saturating_add(dir_size_bytes(&p));
                    } else {
                        total = total.saturating_add(md.len());
                    }
                }
            }
        }
        total
    }

    fn prune_oldest_dirs(parent: &Path, quota_bytes: u64, keep_name: Option<&str>) {
        let mut entries: Vec<(String, PathBuf, u64)> = Vec::new();
        let Ok(rd) = fs::read_dir(parent) else { return };
        let mut total = 0u64;
        for ent in rd.flatten() {
            let p = ent.path();
            if p.is_dir() {
                let name = ent.file_name().to_string_lossy().into_owned();
                let sz = dir_size_bytes(&p);
                total = total.saturating_add(sz);
                entries.push((name, p, sz));
            }
        }
        entries.sort_by(|a, b| a.0.cmp(&b.0));
        for (name, p, sz) in entries {
            if total <= quota_bytes {
                break;
            }
            if keep_name == Some(name.as_str()) {
                continue;
            }
            if fs::remove_dir_all(&p).is_ok() {
                total = total.saturating_sub(sz);
                eprintln!("GLREC_PRUNED: {} ({} KB)", p.display(), sz / 1024);
            }
        }
    }

    fn next_boot_id(sessions_dir: &Path) -> String {
        let mut max_seq = 0u32;
        if let Ok(rd) = fs::read_dir(sessions_dir) {
            for ent in rd.flatten() {
                let n = ent.file_name().to_string_lossy().into_owned();
                if let Some(rest) = n.strip_prefix("boot-")
                    && let Some(num_str) = rest.split('-').next()
                    && let Ok(v) = num_str.parse::<u32>()
                {
                    max_seq = max_seq.max(v);
                }
            }
        }
        let epoch = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        format!("boot-{:05}-{}", max_seq + 1, epoch)
    }

    fn sanitize_reason(s: &str) -> String {
        let out: String = s
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .take(36)
            .collect();
        if out.is_empty() { "mark".into() } else { out }
    }

    fn capture_system_snapshot() -> String {
        let mut out = String::with_capacity(16 * 1024);
        let add = |out: &mut String, title: &str, body: String| {
            out.push_str("=== ");
            out.push_str(title);
            out.push_str(" ===\n");
            out.push_str(&body);
            if !body.ends_with('\n') {
                out.push('\n');
            }
        };
        let run = |prog: &str, args: &[&str]| -> String {
            Command::new(prog)
                .args(args)
                .output()
                .map(|o| String::from_utf8_lossy(&o.stdout).into_owned())
                .unwrap_or_else(|e| format!("err: {e}\n"))
        };
        let readf = |p: &str| fs::read_to_string(p).unwrap_or_else(|e| format!("err: {e}\n"));

        add(&mut out, "MONO_US", format!("{}\n", mono_us()));
        add(&mut out, "UPTIME", readf("/proc/uptime"));
        add(&mut out, "MEMINFO", readf("/proc/meminfo").lines().take(12).collect::<Vec<_>>().join("\n"));
        add(&mut out, "IMX_UART", readf("/proc/tty/driver/IMX-uart"));
        add(&mut out, "INTERRUPTS", readf("/proc/interrupts"));
        add(&mut out, "VIFS_STATE", readf("/sys/kernel/debug/ieee80211/phy0/wlcore/vifs_state"));
        add(&mut out, "SLEEP_AUTH", readf("/sys/kernel/debug/ieee80211/phy0/wlcore/sleep_auth"));
        add(&mut out, "BT_COEX", readf("/sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state"));
        add(&mut out, "IW_STATION", run("/usr/bin/iw", &["dev", "wlan0", "station", "dump"]));
        add(&mut out, "TCP6", readf("/proc/net/tcp6"));
        add(&mut out, "PS", run("/bin/ps", &["w"]));
        add(&mut out, "DMESG_TAIL", {
            let d = run("/bin/dmesg", &[]);
            let lines: Vec<&str> = d.lines().collect();
            let start = lines.len().saturating_sub(80);
            lines[start..].join("\n")
        });
        out
    }

    fn snapshot_h264_ring_to_file_from(src: &Path, dst: &Path) -> Option<(usize, usize)> {
        let mut f = File::open(src).ok()?;
        let md = f.metadata().ok()?;
        let file_len = (md.len() as usize).min(H264_RING_TOTAL_BYTES);
        if file_len < H264_RING_HEADER_BYTES + 24 {
            return None;
        }
        // Read only the 4 KiB header first so unwrapped rings allocate only active bytes
        // (`4 KiB + write_pos`) instead of blindly allocating the full 16 MiB ring.
        let mut hdr = [0u8; H264_RING_HEADER_BYTES];
        f.read_exact(&mut hdr).ok()?;
        let read_len = h264_ring_snapshot_read_len(&hdr, file_len)?;
        let mut buf = vec![0u8; read_len];
        buf[..H264_RING_HEADER_BYTES].copy_from_slice(&hdr);
        f.read_exact(&mut buf[H264_RING_HEADER_BYTES..]).ok()?;

        // Stream directly from `&buf` into a buffered writer with ZERO per-frame cloning
        // (eliminating the ~32 MiB double-copy RAM spike on 1 GiB CMU).
        let out_f = File::create(dst).ok()?;
        let mut bw = BufWriter::with_capacity(64 * 1024, out_f);
        match write_h264_ring_snapshot(&buf, &mut bw) {
            Ok(Some(stats)) => {
                if let Ok(inner) = bw.into_inner() {
                    let _ = inner.sync_data();
                }
                Some(stats)
            }
            _ => {
                drop(bw);
                let _ = fs::remove_file(dst);
                None
            }
        }
    }

    fn finalize_incident_job(job: FinalizeJob) {
        let inc_dir = job.incidents_dir.join(&job.id);
        let _ = fs::create_dir_all(&inc_dir);

        let ev_count = job.events.len();
        if let Ok(f) = File::create(inc_dir.join("events.glrec")) {
            let mut iw = GlrecWriter::new(f);
            for line in &job.events {
                let _ = iw.push_raw_line(line);
            }
            if let Ok(f2) = iw.into_inner() {
                let _ = f2.sync_data();
            }
        }

        // Snapshot rolling H.264 bitstream ring -> video.glvid (single buffer, bounded 20-30s clip)
        let vid_info = snapshot_h264_ring_to_file_from(&job.ring_shm_path, &inc_dir.join("video.glvid"));

        // Point-in-time hardware/kernel snapshot (runs on worker thread, never blocks ingest loop;
        // skipped during SIGTERM/ACC_OFF shutdown so we stay well inside the 3s powerdown window)
        if job.capture_sys_snapshot && !STOP_FLAG.load(Ordering::Relaxed) {
            let snap = capture_system_snapshot();
            let _ = fs::write(inc_dir.join("snapshot.txt"), snap);
        }

        let inc_meta = serde_json::json!({
            "id": job.id,
            "boot_id": job.boot_id,
            "reason": job.reason,
            "manual": job.manual,
            "trigger_ts_us": job.trigger_ts_us,
            "events_captured": ev_count,
            "video_frames": vid_info.map(|v| v.0).unwrap_or(0),
            "video_bytes": vid_info.map(|v| v.1).unwrap_or(0),
        });
        let _ = fs::write(
            inc_dir.join("incident.json"),
            serde_json::to_string_pretty(&inc_meta).unwrap_or_default(),
        );
        eprintln!(
            "GLREC_INCIDENT_SAVED: {} events={} video_frames={}",
            inc_dir.display(),
            ev_count,
            vid_info.map(|v| v.0).unwrap_or(0)
        );

        prune_oldest_dirs(&job.incidents_dir, INCIDENTS_QUOTA_BYTES, Some(&job.id));

        // Async mirror incident bundle to optional bench collector if configured and reachable
        if let Some(ch) = job.collector_host {
            let idir = inc_dir.clone();
            let iid = job.id.clone();
            thread::spawn(move || push_incident_to_bench(&ch, &idir, &iid));
        }
    }

    fn spawn_incident_worker() -> (SyncSender<FinalizeJob>, JoinHandle<()>) {
        let (tx, rx) = mpsc::sync_channel::<FinalizeJob>(FINALIZE_QUEUE_DEPTH);
        let handle = thread::spawn(move || {
            while let Ok(job) = rx.recv() {
                finalize_incident_job(job);
            }
        });
        (tx, handle)
    }

    /// Push a finalized incident folder to an optional bench collector (`<host>:5515` TCP) if reachable.
    /// Simple length-prefixed framing: `GLINC1\n` + `<incident_id>\n` + repeated (`<filename>\n<u64_le_len><bytes>`) + `END\n`.
    fn push_incident_to_bench(collector_host: &str, incident_dir: &Path, incident_id: &str) {
        let addr = format!("{collector_host}:5515");
        let Ok(addr_parsed) = addr.parse() else { return };
        let Ok(mut stream) = TcpStream::connect_timeout(&addr_parsed, Duration::from_millis(800)) else {
            return;
        };
        let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
        if stream
            .write_all(format!("GLINC1\n{incident_id}\n").as_bytes())
            .is_err()
        {
            return;
        }
        for name in ["incident.json", "events.glrec", "snapshot.txt", "video.glvid"] {
            let p = incident_dir.join(name);
            if let Ok(bytes) = fs::read(&p) {
                if stream.write_all(format!("{name}\n").as_bytes()).is_err() {
                    return;
                }
                if stream.write_all(&(bytes.len() as u64).to_le_bytes()).is_err() {
                    return;
                }
                if stream.write_all(&bytes).is_err() {
                    return;
                }
            }
        }
        let _ = stream.write_all(b"END\n");
        let _ = stream.flush();
    }

    fn spawn_kmsg_thread(internal_tx: Arc<Mutex<VecDeque<Vec<u8>>>>) {
        thread::spawn(move || {
            let Ok(mut f) = OpenOptions::new().read(true).open("/dev/kmsg") else {
                return;
            };
            // Seek to current end? No, read from boot so early kernel boot warnings are captured too!
            let mut buf = [0u8; 2048];
            while !STOP_FLAG.load(Ordering::Relaxed) {
                match f.read(&mut buf) {
                    Ok(n) if n > 0 => {
                        let raw = String::from_utf8_lossy(&buf[..n]);
                        // /dev/kmsg format: "<prio>,<seq>,<ts_us>,<flags>;<message>\n"
                        if let Some((hdr, body)) = raw.split_once(';') {
                            let parts: Vec<&str> = hdr.split(',').collect();
                            let level = parts.first().and_then(|s| s.parse::<u8>().ok()).unwrap_or(6) & 7;
                            let seq = parts.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                            let k_ts = parts.get(2).and_then(|s| s.parse::<u64>().ok()).unwrap_or_else(mono_us);
                            let msg = body.trim().to_string();
                            let rec = FlightRecord {
                                ts_us: k_ts,
                                src: "kmsg".into(),
                                ev: FlightEvent::Kmsg { seq, level, msg },
                            };
                            if let Ok(bytes) = serde_json::to_vec(&rec)
                                && let Ok(mut q) = internal_tx.lock()
                                && q.len() < 1024
                            {
                                q.push_back(bytes);
                            }
                        }
                    }
                    _ => thread::sleep(Duration::from_millis(50)),
                }
            }
        });
    }

    fn parse_cpu_totals() -> Option<[(u64, u64); 2]> {
        let s = fs::read_to_string("/proc/stat").ok()?;
        let mut out = [(0u64, 0u64); 2];
        for (idx, prefix) in ["cpu0 ", "cpu1 "].iter().enumerate() {
            if let Some(line) = s.lines().find(|l| l.starts_with(prefix)) {
                let nums: Vec<u64> = line
                    .split_whitespace()
                    .skip(1)
                    .filter_map(|v| v.parse::<u64>().ok())
                    .collect();
                if nums.len() >= 4 {
                    let idle = nums[3] + nums.get(4).copied().unwrap_or(0);
                    let total: u64 = nums.iter().sum();
                    out[idx] = (idle, total);
                }
            }
        }
        Some(out)
    }

    fn spawn_telemetry_thread(internal_tx: Arc<Mutex<VecDeque<Vec<u8>>>>) {
        thread::spawn(move || {
            let mut prev_cpu = parse_cpu_totals().unwrap_or([(0, 0); 2]);
            while !STOP_FLAG.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_secs(1));
                let cur_cpu = parse_cpu_totals().unwrap_or(prev_cpu);
                let pct = |i: usize| -> u8 {
                    let di = cur_cpu[i].0.saturating_sub(prev_cpu[i].0);
                    let dt = cur_cpu[i].1.saturating_sub(prev_cpu[i].1);
                    (dt.saturating_sub(di) * 100)
                        .checked_div(dt)
                        .map(|v| v.min(100) as u8)
                        .unwrap_or(0)
                };
                let cpu0_pct = pct(0);
                let cpu1_pct = pct(1);
                prev_cpu = cur_cpu;

                let mem_avail_mb = fs::read_to_string("/proc/meminfo")
                    .ok()
                    .and_then(|s| {
                        s.lines()
                            .find(|l| l.starts_with("MemAvailable:"))
                            .and_then(|l| l.split_whitespace().nth(1))
                            .and_then(|v| v.parse::<u32>().ok())
                            .map(|kb| kb / 1024)
                    })
                    .unwrap_or(0);

                let temp_mc = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
                    .ok()
                    .and_then(|s| s.trim().parse::<i32>().ok())
                    .unwrap_or(0);

                let (mut uart_rx, mut uart_fe, mut uart_pe, mut uart_brk) = (0u64, 0u64, 0u64, 0u64);
                if let Ok(s) = fs::read_to_string("/proc/tty/driver/IMX-uart")
                    && let Some(line) = s.lines().find(|l| l.starts_with("0:"))
                {
                    for tok in line.split_whitespace() {
                        if let Some(v) = tok.strip_prefix("rx:") {
                            uart_rx = v.parse().unwrap_or(0);
                        } else if let Some(v) = tok.strip_prefix("fe:") {
                            uart_fe = v.parse().unwrap_or(0);
                        } else if let Some(v) = tok.strip_prefix("pe:") {
                            uart_pe = v.parse().unwrap_or(0);
                        } else if let Some(v) = tok.strip_prefix("brk:") {
                            uart_brk = v.parse().unwrap_or(0);
                        }
                    }
                }

                let (mut rssi_dbm, mut rx_mbps_x10, mut tx_retries, mut tx_failed) = (0i32, 0u32, 0u64, 0u64);
                if let Ok(out) = Command::new("/usr/bin/iw")
                    .args(["dev", "wlan0", "station", "dump"])
                    .output()
                {
                    let txt = String::from_utf8_lossy(&out.stdout);
                    for line in txt.lines() {
                        let t = line.trim();
                        if let Some(rest) = t.strip_prefix("signal avg:") {
                            rssi_dbm = rest.split_whitespace().next().and_then(|v| v.parse().ok()).unwrap_or(0);
                        } else if let Some(rest) = t.strip_prefix("rx bitrate:") {
                            if let Some(v) = rest.split_whitespace().next().and_then(|v| v.parse::<f64>().ok()) {
                                rx_mbps_x10 = (v * 10.0).round() as u32;
                            }
                        } else if let Some(rest) = t.strip_prefix("tx retries:") {
                            tx_retries = rest.trim().parse().unwrap_or(0);
                        } else if let Some(rest) = t.strip_prefix("tx failed:") {
                            tx_failed = rest.trim().parse().unwrap_or(0);
                        }
                    }
                }

                let bt_coex = fs::read_to_string("/sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state")
                    .ok()
                    .and_then(|s| s.lines().next().and_then(|l| l.trim().parse::<i8>().ok()))
                    .unwrap_or(-1);
                let sleep_auth = fs::read_to_string("/sys/kernel/debug/ieee80211/phy0/wlcore/sleep_auth")
                    .ok()
                    .and_then(|s| s.trim().parse::<i8>().ok())
                    .unwrap_or(-1);
                let beacon_int = fs::read_to_string("/sys/kernel/debug/ieee80211/phy0/wlcore/vifs_state")
                    .ok()
                    .and_then(|s| {
                        s.lines()
                            .find(|l| l.starts_with("beacon_int"))
                            .and_then(|l| l.split('=').nth(1))
                            .and_then(|v| v.trim().parse::<u16>().ok())
                    })
                    .unwrap_or(0);

                let rec = FlightRecord::now(
                    "telem",
                    FlightEvent::Telem {
                        cpu0_pct,
                        cpu1_pct,
                        mem_avail_mb,
                        temp_mc,
                        uart_rx,
                        uart_fe,
                        uart_pe,
                        uart_brk,
                        rssi_dbm,
                        rx_mbps_x10,
                        tx_retries,
                        tx_failed,
                        bt_coex,
                        sleep_auth,
                        beacon_int,
                    },
                );
                if let Ok(bytes) = serde_json::to_vec(&rec)
                    && let Ok(mut q) = internal_tx.lock()
                    && q.len() < 1024
                {
                    q.push_back(bytes);
                }
            }
        });
    }

    pub fn run() {
        unsafe {
            // Run at low priority so 60 fps display/VPU/Wi-Fi/touch hot paths are NEVER perturbed.
            libc::setpriority(libc::PRIO_PROCESS, 0, 10);
            libc::signal(libc::SIGTERM, on_signal as *const () as libc::sighandler_t);
            libc::signal(libc::SIGINT, on_signal as *const () as libc::sighandler_t);
        }

        let _ = fs::create_dir_all("/run/greenlight");
        let _ = fs::remove_file(FLIGHTREC_SOCK_PATH);
        let sock = UnixDatagram::bind(FLIGHTREC_SOCK_PATH).expect("bind flightrec.sock");
        let _ = sock.set_read_timeout(Some(Duration::from_millis(50)));
        unsafe {
            let sz: libc::c_int = 2 * 1024 * 1024;
            libc::setsockopt(
                sock.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RCVBUF,
                &sz as *const _ as *const libc::c_void,
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }

        let (root_dir, on_removable) = mount_recorder_root();
        let sessions_dir = root_dir.join("sessions");
        let incidents_dir = root_dir.join("incidents");
        let _ = fs::create_dir_all(&sessions_dir);
        let _ = fs::create_dir_all(&incidents_dir);

        let boot_id = next_boot_id(&sessions_dir);
        let session_dir = sessions_dir.join(&boot_id);
        let _ = fs::create_dir_all(&session_dir);
        prune_oldest_dirs(&sessions_dir, SESSIONS_QUOTA_BYTES, Some(&boot_id));
        prune_oldest_dirs(&incidents_dir, INCIDENTS_QUOTA_BYTES, None);

        let uname = Command::new("/bin/uname")
            .arg("-a")
            .output()
            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
            .unwrap_or_default();
        let meta = serde_json::json!({
            "boot_id": boot_id,
            "uname": uname,
            "removable_storage": on_removable,
            "storage_root": root_dir.to_string_lossy(),
            "started_mono_us": mono_us(),
        });
        let _ = fs::write(
            session_dir.join("session.json"),
            serde_json::to_string_pretty(&meta).unwrap_or_default(),
        );

        let ev_file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(session_dir.join("events.glrec"))
            .expect("open events.glrec");
        let mut writer = GlrecWriter::new(ev_file);

        let collector_host: Option<String> = std::env::var("GL_COLLECTOR_HOST")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let udp_mirror = collector_host.as_ref().and_then(|_| {
            let sock = UdpSocket::bind("0.0.0.0:0").ok()?;
            let _ = sock.set_nonblocking(true);
            Some(sock)
        });
        let udp_target = collector_host.as_ref().map(|h| format!("{h}:5514"));

        let internal_q: Arc<Mutex<VecDeque<Vec<u8>>>> = Arc::new(Mutex::new(VecDeque::with_capacity(256)));
        spawn_kmsg_thread(Arc::clone(&internal_q));
        spawn_telemetry_thread(Arc::clone(&internal_q));
        let (finalize_tx, finalize_worker) = spawn_incident_worker();

        eprintln!(
            "GREENLIGHT_RECORDER_READY: sock={} dir={} removable={} collector={}",
            FLIGHTREC_SOCK_PATH,
            session_dir.display(),
            on_removable,
            collector_host.as_deref().unwrap_or("disabled")
        );

        let mut ring: VecDeque<(u64, Arc<[u8]>)> = VecDeque::with_capacity(MAX_RING_EVENTS);
        let mut rx_buf = [0u8; 8192];
        let mut last_sync = Instant::now();
        let mut last_auto_incident = Instant::now() - Duration::from_secs(AUTO_COOLDOWN_SECS);
        let mut pending_inc: Option<PendingIncident> = None;
        let mut incident_seq = 0u32;

        let ingest_line = |raw: &[u8],
                               ring: &mut VecDeque<(u64, Arc<[u8]>)>,
                               writer: &mut GlrecWriter<File>,
                               pending_inc: &mut Option<PendingIncident>,
                               last_auto_incident: &mut Instant,
                               incident_seq: &mut u32| {
            if let (Some(u), Some(target)) = (udp_mirror.as_ref(), udp_target.as_deref()) {
                let _ = u.send_to(raw, target);
            }
            let _ = writer.push_raw_line(raw);
            let parsed = serde_json::from_slice::<FlightRecord>(raw).ok();
            let ts = parsed.as_ref().map(|r| r.ts_us).unwrap_or_else(mono_us);
            if ring.len() >= MAX_RING_EVENTS {
                ring.pop_front();
            }
            ring.push_back((ts, Arc::<[u8]>::from(raw)));

            if let Some(rec) = parsed
                && let Some((reason, bypass)) = rec.anomaly_trigger()
            {
                let can_start = pending_inc.is_none()
                    && (bypass || last_auto_incident.elapsed() >= Duration::from_secs(AUTO_COOLDOWN_SECS));
                if can_start {
                    if !bypass {
                        *last_auto_incident = Instant::now();
                    }
                    *incident_seq += 1;
                    let id = format!(
                        "{}-inc{:03}-{}",
                        boot_id,
                        *incident_seq,
                        sanitize_reason(&reason)
                    );
                    eprintln!("GLREC_INCIDENT_TRIGGER: id={id} reason={reason} manual={bypass}");
                    *pending_inc = Some(PendingIncident {
                        id,
                        reason,
                        manual: bypass,
                        trigger_ts_us: ts,
                        finalize_at: Instant::now() + Duration::from_secs(POST_TRIGGER_SECS),
                    });
                } else if bypass && let Some(ref mut cur) = *pending_inc && !cur.manual {
                    // Upgrade an in-flight auto-incident to the user's manual bookmark so it is never lost!
                    cur.manual = true;
                    cur.reason = reason.clone();
                    cur.id = format!("{}-inc{:03}-{}", boot_id, *incident_seq, sanitize_reason(&reason));
                    cur.finalize_at = Instant::now() + Duration::from_secs(POST_TRIGGER_SECS);
                    eprintln!("GLREC_INCIDENT_UPGRADED_MANUAL: id={} reason={reason}", cur.id);
                }
            }
        };

        while !STOP_FLAG.load(Ordering::Relaxed) {
            // 1. Drain Unix datagram socket events
            let mut drained = 0usize;
            while drained < 256 {
                match sock.recv(&mut rx_buf) {
                    Ok(n) if n > 0 => {
                        ingest_line(
                            &rx_buf[..n],
                            &mut ring,
                            &mut writer,
                            &mut pending_inc,
                            &mut last_auto_incident,
                            &mut incident_seq,
                        );
                        drained += 1;
                    }
                    _ => break,
                }
            }

            // 2. Drain internal kmsg + 1 Hz telemetry queue
            if let Ok(mut q) = internal_q.lock() {
                while let Some(line) = q.pop_front() {
                    ingest_line(
                        &line,
                        &mut ring,
                        &mut writer,
                        &mut pending_inc,
                        &mut last_auto_incident,
                        &mut incident_seq,
                    );
                }
            }

            // 3. Periodic power-loss-safe block flush + fdatasync every 2s
            if last_sync.elapsed() >= Duration::from_secs(2) {
                let _ = writer.flush_block();
                let _ = writer.inner_mut().sync_data();
                last_sync = Instant::now();
            }

            // 4. Offload any ready incident to the single background worker thread!
            //    Only cheap `Arc<[u8]>` refcount clones happen on the ingest loop so `sock.recv()`
            //    NEVER stalls during SD I/O, H.264 snapshot, or `iw`/`ps`/`dmesg` subprocesses.
            let ready = pending_inc
                .as_ref()
                .is_some_and(|p| Instant::now() >= p.finalize_at);
            if ready && let Some(inc) = pending_inc.take() {
                let window_start = inc.trigger_ts_us.saturating_sub(35_000_000);
                let events: Vec<Arc<[u8]>> = ring
                    .iter()
                    .filter(|(ets, _)| *ets >= window_start)
                    .map(|(_, line)| Arc::clone(line))
                    .collect();
                let job = FinalizeJob {
                    id: inc.id.clone(),
                    boot_id: boot_id.clone(),
                    reason: inc.reason,
                    manual: inc.manual,
                    trigger_ts_us: inc.trigger_ts_us,
                    incidents_dir: incidents_dir.clone(),
                    ring_shm_path: PathBuf::from(H264_RING_SHM_PATH),
                    collector_host: collector_host.clone(),
                    capture_sys_snapshot: true,
                    events,
                };
                if let Err(TrySendError::Full(_)) = finalize_tx.try_send(job) {
                    eprintln!("GLREC_INCIDENT_QUEUE_FULL: dropped {}", inc.id);
                }
            }
        }

        // Flush and durably sync the main session `.glrec` FIRST (<5ms) on SIGTERM / ACC_OFF
        // before joining the background incident worker so the 3s powerdown window never drops
        // the final session block even if an SD incident dump is in flight!
        let _ = writer.flush_block();
        let _ = writer.inner_mut().sync_all();
        drop(finalize_tx);
        let _ = finalize_worker.join();
        eprintln!("GREENLIGHT_RECORDER_STOPPED_CLEANLY");
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use greenlight_recorder::{
            H264_ENTRY_MAGIC, H264_FLAG_IDR, H264_RING_MAGIC, read_glrec, read_glvid,
        };

        fn write_test_ring(path: &Path, frames: &[(u32, u64, u32)]) {
            let ring_size = 64 * 1024usize;
            let mut buf = vec![0u8; H264_RING_HEADER_BYTES + ring_size];
            let sps = [0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1e];
            buf[0..4].copy_from_slice(&H264_RING_MAGIC.to_le_bytes());
            buf[4..8].copy_from_slice(&1u32.to_le_bytes());
            buf[8..12].copy_from_slice(&(ring_size as u32).to_le_bytes());
            buf[32..36].copy_from_slice(&800u32.to_le_bytes());
            buf[36..40].copy_from_slice(&480u32.to_le_bytes());
            buf[40..44].copy_from_slice(&(sps.len() as u32).to_le_bytes());
            buf[48..48 + sps.len()].copy_from_slice(&sps);

            let mut pos = 0usize;
            for &(seq, ts_us, flags) in frames {
                let payload = [0, 0, 0, 1, if flags != 0 { 0x65 } else { 0x41 }, (seq & 0xff) as u8];
                let off = H264_RING_HEADER_BYTES + pos;
                buf[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
                buf[off + 4..off + 8].copy_from_slice(&(payload.len() as u32).to_le_bytes());
                buf[off + 8..off + 16].copy_from_slice(&ts_us.to_le_bytes());
                buf[off + 16..off + 20].copy_from_slice(&seq.to_le_bytes());
                buf[off + 20..off + 24].copy_from_slice(&flags.to_le_bytes());
                buf[off + 24..off + 24 + payload.len()].copy_from_slice(&payload);
                pos += (24 + payload.len() + 7) & !7;
            }
            buf[12..16].copy_from_slice(&(pos as u32).to_le_bytes());
            buf[16..24].copy_from_slice(&(pos as u64).to_le_bytes());
            fs::write(path, &buf).unwrap();
        }

        #[test]
        fn background_incident_worker_finalizes_events_and_bounded_video_nonblockingly() {
            let tmp = std::env::temp_dir().join(format!(
                "glrec-worker-test-{}-{}",
                std::process::id(),
                mono_us()
            ));
            let incidents_dir = tmp.join("incidents");
            fs::create_dir_all(&incidents_dir).unwrap();
            let ring_path = tmp.join("h264.ring");

            // 90s clip with only session-start IDR -> must save bounded 20s clip (21 frames)!
            let frames: Vec<(u32, u64, u32)> = (0..=90u32)
                .map(|s| (s + 1, u64::from(s) * 1_000_000, if s == 0 { H264_FLAG_IDR } else { 0 }))
                .collect();
            write_test_ring(&ring_path, &frames);

            let rec = FlightRecord {
                ts_us: 90_000_000,
                src: "daemon".into(),
                ev: FlightEvent::Mark {
                    reason: "test_mark".into(),
                    manual: true,
                },
            };
            let ev_bytes: Arc<[u8]> = Arc::from(serde_json::to_vec(&rec).unwrap());

            let (tx, worker) = spawn_incident_worker();
            let job = FinalizeJob {
                id: "boot-00001-inc001-test".into(),
                boot_id: "boot-00001".into(),
                reason: "test_mark".into(),
                manual: true,
                trigger_ts_us: 90_000_000,
                incidents_dir: incidents_dir.clone(),
                ring_shm_path: ring_path,
                collector_host: None,
                capture_sys_snapshot: false,
                events: vec![ev_bytes],
            };
            tx.try_send(job).expect("non-blocking enqueue");
            drop(tx);
            worker.join().expect("worker finished cleanly");

            let inc_dir = incidents_dir.join("boot-00001-inc001-test");
            let (recs, skipped) = read_glrec(File::open(inc_dir.join("events.glrec")).unwrap());
            assert_eq!(skipped, 0);
            assert_eq!(recs.len(), 1);
            assert_eq!(recs[0], rec);

            let clip = read_glvid(File::open(inc_dir.join("video.glvid")).unwrap()).unwrap();
            assert_eq!(clip.frames.len(), 21);
            assert_eq!(clip.frames.first().unwrap().mono_us, 70_000_000);
            assert_eq!(clip.frames.last().unwrap().mono_us, 90_000_000);

            let meta_str = fs::read_to_string(inc_dir.join("incident.json")).unwrap();
            let meta: serde_json::Value = serde_json::from_str(&meta_str).unwrap();
            assert_eq!(meta["events_captured"], 1);
            assert_eq!(meta["video_frames"], 21);

            let _ = fs::remove_dir_all(&tmp);
        }
    }
}
