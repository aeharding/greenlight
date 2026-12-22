//! Greenlight OS Black-Box Flight Recorder & Deterministic Replay Library
//!
//! Zero-hot-path-stall event logging, power-loss-safe CRC32-framed `.glrec` storage,
//! lock-free 16 MiB `/dev/shm/greenlight-h264-ring` raw H.264 bitstream capture, and
//! `.glvid` video replay container support.

use serde::{Deserialize, Serialize};
use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicU64, Ordering};

pub const FLIGHTREC_SOCK_PATH: &str = "/run/mzd/flightrec.sock";
pub const H264_RING_SHM_PATH: &str = "/dev/shm/greenlight-h264-ring";

pub const GLREC_BLOCK_MAGIC: [u8; 4] = *b"GLR1";
pub const GLVID_FILE_MAGIC: [u8; 8] = *b"GLVID001";

pub const H264_RING_MAGIC: u32 = 0x3152_4C47; // "GLR1"
pub const H264_ENTRY_MAGIC: u32 = 0x4652_4C47; // "GLRF"
pub const H264_WRAP_MAGIC: u32 = 0x5752_4C47; // "GLRW"
pub const H264_RING_HEADER_BYTES: usize = 4096;
pub const H264_RING_DATA_BYTES: usize = 16 * 1024 * 1024;
pub const H264_RING_TOTAL_BYTES: usize = H264_RING_HEADER_BYTES + H264_RING_DATA_BYTES;
pub const H264_FLAG_IDR: u32 = 1 << 0;
pub const H264_FLAG_HAS_SPS: u32 = 1 << 1;

/// Nominal incident clip duration before the latest captured frame (20 s).
pub const H264_CLIP_TARGET_US: u64 = 20_000_000;
/// Maximum extra backward scan before `cutoff` when looking for an IDR keyframe
/// (caps total incident clip length at 30 s even if only a session-start IDR exists).
pub const H264_IDR_LOOKBACK_US: u64 = 10_000_000;
/// Maximum leading P-frame duration to trim forward to an in-window IDR keyframe.
/// Late IDRs further into the window do NOT amputate pre-incident footage.
pub const H264_FORWARD_IDR_TRIM_US: u64 = 3_000_000;

/// Monotonic clock in microseconds (shared across `greenlightd`, `greenlight-vpu`,
/// `greenlight-carplay-rx`, and `greenlight-recorder`).
pub fn mono_us() -> u64 {
    #[cfg(target_os = "linux")]
    unsafe {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
        (ts.tv_sec as u64)
            .saturating_mul(1_000_000)
            .saturating_add((ts.tv_nsec as u64) / 1_000)
    }
    #[cfg(not(target_os = "linux"))]
    {
        use std::sync::OnceLock;
        use std::time::Instant;
        static T0: OnceLock<Instant> = OnceLock::new();
        T0.get_or_init(Instant::now).elapsed().as_micros() as u64
    }
}

/// Standard IEEE 802.3 CRC32 (table-free, zero dependencies).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Unified flight-recorder event record stamped with `CLOCK_MONOTONIC` microseconds.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FlightRecord {
    pub ts_us: u64,
    pub src: String,
    #[serde(flatten)]
    pub ev: FlightEvent,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "t", rename_all = "snake_case")]
pub enum FlightEvent {
    /// Manual bookmark (`glctl mark` or Commander long-press Mute) or auto-incident trigger.
    Mark { reason: String, manual: bool },
    /// Monotonic boot / fast-connect waterfall milestone (`greenlight-boot-prof` compatible).
    BootStage {
        stage: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        detail: Option<String>,
    },
    /// Raw LVDS UART1 touch sample (`phase`: 0=Down, 1=Move, 2=Up).
    TouchRaw {
        slot: u8,
        phase: u8,
        x: u16,
        y: u16,
        poll_us: u32,
    },
    /// `input.rs` coalescing/pacing decision (`action`: "sent" | "held" | "flushed_pre_up").
    TouchHid {
        action: String,
        down: bool,
        x: u16,
        y: u16,
    },
    /// UART1 touch poll anomaly (timeout / slow poll).
    TouchPollAnomaly { reason: String, poll_us: u32 },
    /// Raw Mazda VIP SPI frame (Commander rotary/buttons, reverse, ACC).
    VipRaw { id: u16, data: Vec<u8> },
    /// Exact Commander HID packet sent to CarPlay (`K sel back home dx dy wheel`).
    KnobHid {
        sel: bool,
        back: bool,
        home: bool,
        dx: i8,
        dy: i8,
        wheel: i8,
    },
    /// `greenlightd` DRM plane presentation event.
    DrmFlip {
        seq: u32,
        plane: u32,
        fb: u32,
        flip_us: u32,
        gap_us: u32,
        view: String,
        live: bool,
        dmabuf: bool,
    },
    /// Native UI view / focus / reverse-camera transition.
    UiState { view: String, reason: String },
    /// VPU SPS/PPS codec parameter update.
    VpuSps { bytes: u32, w: u16, h: u16 },
    /// VPU decoded frame timing & lag.
    VpuFrame {
        seq: u32,
        in_seq: u32,
        lag: i32,
        bytes: u32,
        idr: bool,
        read_gap_us: u32,
        vpu_us: u32,
        present_us: u32,
    },
    /// VPU / V4L2 error or fallback.
    VpuErr { msg: String },
    /// CarPlay RTSP / session lifecycle event.
    CpLifecycle { stage: String, detail: String },
    /// CarPlay receiver UDP HID ingress.
    CpHidUdp { kind: String, detail: String },
    /// CarPlay `EventsClient` outbound TCP send.
    CpEvTx {
        req_seq: u32,
        kind: String,
        bytes: u32,
        queue_us: u32,
    },
    /// CarPlay `EventsClient` TCP response received.
    CpEvRx {
        req_seq: u32,
        status: u16,
        rtt_us: u32,
    },
    /// CarPlay `ScreenReceiverSession` frame ingress & pipe write latency.
    CpScRx {
        seq: u32,
        bytes: u32,
        idr: bool,
        gap_us: u32,
        pipe_us: u32,
    },
    /// iPhone `ScreenSenderStats` periodic telemetry (`loss_x10000` = `loss_avg * 10000`).
    CpStats {
        tx_bps: u64,
        enc_fps: u16,
        sent_fps: u16,
        queued_fps: u16,
        loss_x10000: u32,
    },
    /// Kernel `/dev/kmsg` line.
    Kmsg { seq: u64, level: u8, msg: String },
    /// 1 Hz system / RF / UART / thermal telemetry sample.
    Telem {
        cpu0_pct: u8,
        cpu1_pct: u8,
        mem_avail_mb: u32,
        temp_mc: i32,
        uart_rx: u64,
        uart_fe: u64,
        uart_pe: u64,
        uart_brk: u64,
        rssi_dbm: i32,
        rx_mbps_x10: u32,
        tx_retries: u64,
        tx_failed: u64,
        bt_coex: i8,
        sleep_auth: i8,
        beacon_int: u16,
    },
    /// Process panic, signal crash, or unexpected supervisor exit.
    Crash { proc_name: String, detail: String },
}

impl FlightRecord {
    pub fn now(src: impl Into<String>, ev: FlightEvent) -> Self {
        Self {
            ts_us: mono_us(),
            src: src.into(),
            ev,
        }
    }

    /// Returns `Some((reason, bypass_cooldown))` if this record should automatically pin an incident.
    pub fn anomaly_trigger(&self) -> Option<(String, bool)> {
        match &self.ev {
            FlightEvent::Mark { reason, manual } => Some((reason.clone(), *manual)),
            FlightEvent::Crash { proc_name, detail } => {
                Some((format!("crash:{proc_name}:{detail}"), true))
            }
            FlightEvent::VpuErr { msg } => Some((format!("vpu_err:{msg}"), false)),
            FlightEvent::CpStats { loss_x10000, .. } if *loss_x10000 >= 2000 => Some((
                format!("carplay_loss_{:.1}pct", f64::from(*loss_x10000) / 100.0),
                false,
            )),
            FlightEvent::CpScRx { pipe_us, .. } if *pipe_us >= 10_000 => {
                Some((format!("pipe_stall_{}ms", pipe_us / 1000), false))
            }
            FlightEvent::CpEvRx { rtt_us, .. } if *rtt_us >= 80_000 => {
                Some((format!("ev_rtt_{}ms", rtt_us / 1000), false))
            }
            FlightEvent::VpuFrame { seq, vpu_us, .. } if *seq > 2 && *vpu_us >= 25_000 => {
                Some((format!("vpu_slow_{}ms", vpu_us / 1000), false))
            }
            FlightEvent::DrmFlip { flip_us, .. } if *flip_us >= 25_000 => {
                Some((format!("drm_flip_slow_{}ms", flip_us / 1000), false))
            }
            FlightEvent::Kmsg { msg, .. }
                if msg.contains("Oops:")
                    || msg.contains("BUG:")
                    || msg.contains("Kernel panic")
                    || msg.contains("RX flood")
                    || msg.contains("ELP wakeup") =>
            {
                Some((
                    format!("kmsg:{}", msg.chars().take(48).collect::<String>()),
                    false,
                ))
            }
            _ => None,
        }
    }
}

/// Power-loss-safe CRC32-framed `.glrec` block writer.
pub struct GlrecWriter<W: Write> {
    inner: W,
    pending: Vec<u8>,
    block_bytes: usize,
}

impl<W: Write> GlrecWriter<W> {
    pub fn new(inner: W) -> Self {
        Self {
            inner,
            pending: Vec::with_capacity(16 * 1024),
            block_bytes: 16 * 1024,
        }
    }

    pub fn push_raw_line(&mut self, json_line: &[u8]) -> io::Result<()> {
        self.pending.extend_from_slice(json_line);
        if !json_line.ends_with(b"\n") {
            self.pending.push(b'\n');
        }
        if self.pending.len() >= self.block_bytes {
            self.flush_block()?;
        }
        Ok(())
    }

    pub fn push_record(&mut self, rec: &FlightRecord) -> io::Result<()> {
        serde_json::to_writer(&mut self.pending, rec)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        self.pending.push(b'\n');
        if self.pending.len() >= self.block_bytes {
            self.flush_block()?;
        }
        Ok(())
    }

    pub fn flush_block(&mut self) -> io::Result<()> {
        if self.pending.is_empty() {
            return Ok(());
        }
        let len = self.pending.len() as u32;
        let crc = crc32_ieee(&self.pending);
        self.inner.write_all(&GLREC_BLOCK_MAGIC)?;
        self.inner.write_all(&len.to_le_bytes())?;
        self.inner.write_all(&crc.to_le_bytes())?;
        self.inner.write_all(&self.pending)?;
        self.inner.flush()?;
        self.pending.clear();
        Ok(())
    }

    pub fn into_inner(mut self) -> io::Result<W> {
        self.flush_block()?;
        Ok(self.inner)
    }

    pub fn inner_mut(&mut self) -> &mut W {
        &mut self.inner
    }
}

/// Read all intact records from a `.glrec` file, stopping cleanly at any truncated or corrupt tail
/// block caused by an abrupt power cut (IGN-OFF).
pub fn read_glrec<R: Read>(mut reader: R) -> (Vec<FlightRecord>, usize) {
    let mut records = Vec::new();
    let mut skipped_tail_blocks = 0usize;
    let mut hdr = [0u8; 12];
    loop {
        match reader.read_exact(&mut hdr) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(_) => {
                skipped_tail_blocks += 1;
                break;
            }
        }
        if hdr[0..4] != GLREC_BLOCK_MAGIC {
            skipped_tail_blocks += 1;
            break;
        }
        let len = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as usize;
        let want_crc = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        if len == 0 || len > 4 * 1024 * 1024 {
            skipped_tail_blocks += 1;
            break;
        }
        let mut payload = vec![0u8; len];
        if reader.read_exact(&mut payload).is_err() {
            skipped_tail_blocks += 1;
            break;
        }
        if crc32_ieee(&payload) != want_crc {
            skipped_tail_blocks += 1;
            break;
        }
        for line in payload.split(|&b| b == b'\n') {
            if line.is_empty() {
                continue;
            }
            if let Ok(rec) = serde_json::from_slice::<FlightRecord>(line) {
                records.push(rec);
            }
        }
    }
    (records, skipped_tail_blocks)
}

/// One frame in a `.glvid` deterministic video replay file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GlvidFrame {
    pub mono_us: u64,
    pub seq: u32,
    pub flags: u32,
    pub data: Vec<u8>,
}

/// Write a `.glvid` video replay file (`GLVID001` header + SPS/PPS + timestamped H.264 frames).
pub fn write_glvid<W: Write>(
    mut w: W,
    width: u16,
    height: u16,
    sps_pps: &[u8],
    frames: &[GlvidFrame],
) -> io::Result<()> {
    w.write_all(&GLVID_FILE_MAGIC)?;
    w.write_all(&width.to_le_bytes())?;
    w.write_all(&height.to_le_bytes())?;
    w.write_all(&(sps_pps.len() as u32).to_le_bytes())?;
    w.write_all(sps_pps)?;
    for f in frames {
        w.write_all(&f.mono_us.to_le_bytes())?;
        w.write_all(&f.seq.to_le_bytes())?;
        w.write_all(&f.flags.to_le_bytes())?;
        w.write_all(&(f.data.len() as u32).to_le_bytes())?;
        w.write_all(&f.data)?;
    }
    w.flush()
}

/// Parsed `.glvid` video clip.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GlvidClip {
    pub width: u16,
    pub height: u16,
    pub sps_pps: Vec<u8>,
    pub frames: Vec<GlvidFrame>,
}

/// Read a `.glvid` video replay file cleanly (tolerates truncated final frame).
pub fn read_glvid<R: Read>(mut r: R) -> io::Result<GlvidClip> {
    let mut hdr = [0u8; 16];
    r.read_exact(&mut hdr)?;
    if hdr[0..8] != GLVID_FILE_MAGIC {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "bad GLVID magic",
        ));
    }
    let width = u16::from_le_bytes([hdr[8], hdr[9]]);
    let height = u16::from_le_bytes([hdr[10], hdr[11]]);
    let sps_len = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]) as usize;
    if sps_len > 65536 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "oversized SPS/PPS",
        ));
    }
    let mut sps_pps = vec![0u8; sps_len];
    r.read_exact(&mut sps_pps)?;

    let mut frames = Vec::new();
    let mut fhdr = [0u8; 20];
    while r.read_exact(&mut fhdr).is_ok() {
        let mono_us = u64::from_le_bytes(fhdr[0..8].try_into().unwrap());
        let seq = u32::from_le_bytes(fhdr[8..12].try_into().unwrap());
        let flags = u32::from_le_bytes(fhdr[12..16].try_into().unwrap());
        let len = u32::from_le_bytes(fhdr[16..20].try_into().unwrap()) as usize;
        if len == 0 || len > 2 * 1024 * 1024 {
            break;
        }
        let mut data = vec![0u8; len];
        if r.read_exact(&mut data).is_err() {
            break;
        }
        frames.push(GlvidFrame {
            mono_us,
            seq,
            flags,
            data,
        });
    }
    Ok(GlvidClip {
        width,
        height,
        sps_pps,
        frames,
    })
}

/// Shared-memory lock-free H.264 bitstream ring header (`4096` bytes at `/dev/shm/greenlight-h264-ring`).
/// Layout matches the C++ struct in `tools/greenlight-vpu/greenlight_vpu.cpp` byte-for-byte.
#[repr(C)]
pub struct H264RingHeader {
    pub magic: u32,
    pub version: u32,
    pub ring_size: u32,
    pub write_pos: u32,
    pub write_epoch: u64,
    pub total_frames: u64,
    pub width: u32,
    pub height: u32,
    pub sps_len: u32,
    pub reserved: u32,
    pub sps_data: [u8; 2048],
}

#[derive(Debug, Clone, Copy)]
struct RingFrameSpan {
    mono_us: u64,
    seq: u32,
    flags: u32,
    data_off: usize,
    data_len: usize,
}

struct ParsedRingSnapshot<'a> {
    width: u16,
    height: u16,
    sps_pps: &'a [u8],
    data: &'a [u8],
    frames: Vec<RingFrameSpan>,
}

/// Inspect the 4096-byte ring header and return the minimum byte count (`header + active data`)
/// needed to snapshot the ring. Before the ring wraps (`write_epoch <= ring_size`), only
/// `H264_RING_HEADER_BYTES + write_pos` bytes are needed instead of the full 16 MiB ring.
pub fn h264_ring_snapshot_read_len(hdr: &[u8], file_len: usize) -> Option<usize> {
    if hdr.len() < 48 || file_len < H264_RING_HEADER_BYTES + 24 {
        return None;
    }
    let magic = u32::from_le_bytes(hdr[0..4].try_into().ok()?);
    let version = u32::from_le_bytes(hdr[4..8].try_into().ok()?);
    let ring_size = u32::from_le_bytes(hdr[8..12].try_into().ok()?) as usize;
    let write_pos = u32::from_le_bytes(hdr[12..16].try_into().ok()?) as usize;
    let write_epoch = u64::from_le_bytes(hdr[16..24].try_into().ok()?);
    if magic != H264_RING_MAGIC || version != 1 || ring_size < 64 || write_pos > ring_size {
        return None;
    }
    let need_data = if write_epoch > ring_size as u64 {
        ring_size
    } else {
        write_pos
    };
    if need_data < 24 {
        return None;
    }
    let total = H264_RING_HEADER_BYTES.checked_add(need_data)?;
    if total > file_len || total > H264_RING_TOTAL_BYTES {
        return None;
    }
    Some(total)
}

fn parse_h264_ring_snapshot(buf: &[u8]) -> Option<ParsedRingSnapshot<'_>> {
    if buf.len() < H264_RING_HEADER_BYTES {
        return None;
    }
    let magic = u32::from_le_bytes(buf[0..4].try_into().ok()?);
    let version = u32::from_le_bytes(buf[4..8].try_into().ok()?);
    let ring_size = u32::from_le_bytes(buf[8..12].try_into().ok()?) as usize;
    let write_pos = u32::from_le_bytes(buf[12..16].try_into().ok()?) as usize;
    let write_epoch = u64::from_le_bytes(buf[16..24].try_into().ok()?);
    let width = u32::from_le_bytes(buf[32..36].try_into().ok()?) as u16;
    let height = u32::from_le_bytes(buf[36..40].try_into().ok()?) as u16;
    let sps_len = (u32::from_le_bytes(buf[40..44].try_into().ok()?) as usize).min(2048);

    if magic != H264_RING_MAGIC || version != 1 || ring_size < 64 || write_pos > ring_size {
        return None;
    }
    let data = &buf[H264_RING_HEADER_BYTES..];
    let wrapped = write_epoch > ring_size as u64;
    if wrapped {
        if data.len() < ring_size {
            return None;
        }
    } else if data.len() < write_pos {
        return None;
    }
    let sps_pps = &buf[48..48 + sps_len];

    // Zero-copy index pass over `&buf`: collect lightweight `RingFrameSpan` descriptors
    // before slicing/copying any H.264 payloads so we never double-allocate the 16 MiB ring!
    let mut spans = Vec::new();
    let parse_range = |mut pos: usize, end: usize, out: &mut Vec<RingFrameSpan>| {
        while pos + 24 <= end {
            let emagic = u32::from_le_bytes(data[pos..pos + 4].try_into().unwrap());
            if emagic == H264_WRAP_MAGIC {
                break;
            }
            if emagic != H264_ENTRY_MAGIC {
                // Re-sync forward on 8-byte alignment if scanning post-wrap tail
                pos += 8;
                continue;
            }
            let len = u32::from_le_bytes(data[pos + 4..pos + 8].try_into().unwrap()) as usize;
            let mono_us = u64::from_le_bytes(data[pos + 8..pos + 16].try_into().unwrap());
            let seq = u32::from_le_bytes(data[pos + 16..pos + 20].try_into().unwrap());
            let flags = u32::from_le_bytes(data[pos + 20..pos + 24].try_into().unwrap());
            if len == 0 || len > 1024 * 1024 {
                break;
            }
            let total = (24 + len + 7) & !7;
            let Some(next_pos) = pos.checked_add(total) else {
                break;
            };
            if next_pos > end {
                break;
            }
            out.push(RingFrameSpan {
                mono_us,
                seq,
                flags,
                data_off: pos + 24,
                data_len: len,
            });
            pos = next_pos;
        }
    };

    if wrapped {
        let guard = (write_pos + 256 * 1024).min(ring_size);
        let tail_start = (guard + 7) & !7;
        if tail_start < ring_size {
            parse_range(tail_start, ring_size, &mut spans);
        }
    }
    parse_range(0, write_pos, &mut spans);

    // Ensure strictly increasing sequence numbers across any wrap boundary
    let mut clean: Vec<RingFrameSpan> = Vec::with_capacity(spans.len());
    for sp in spans {
        if clean.last().is_none_or(|prev| sp.seq > prev.seq) {
            clean.push(sp);
        }
    }

    // Cap incident clips to the last ~20 s (with at most 10 s backward IDR lookback -> 30 s hard
    // max) so a single session-start IDR from minutes ago NEVER bypasses the cap and dumps 16 MiB!
    let mut start_idx = 0usize;
    if let Some(last_ts) = clean.last().map(|f| f.mono_us) {
        let cutoff = last_ts.saturating_sub(H264_CLIP_TARGET_US);
        let earliest_idr = cutoff.saturating_sub(H264_IDR_LOOKBACK_US);
        if let Some(cut_idx) = clean.iter().position(|f| f.mono_us >= cutoff) {
            let mut found_idr = None;
            for idx in (0..=cut_idx).rev() {
                let f = clean[idx];
                if f.mono_us < earliest_idr {
                    break;
                }
                if (f.flags & H264_FLAG_IDR) != 0 {
                    found_idr = Some(idx);
                    break;
                }
            }
            start_idx = found_idr.unwrap_or(cut_idx);
        }
    }

    // Only trim leading P-frames forward to an in-window IDR if that IDR arrives within the
    // first 3 s of the kept window; otherwise preserve pre-incident P-frames (decodable with
    // `-flags2 +showall`) instead of amputating footage right before the trigger!
    if let Some(window_start_ts) = clean.get(start_idx).map(|f| f.mono_us) {
        let max_trim_ts = window_start_ts.saturating_add(H264_FORWARD_IDR_TRIM_US);
        if let Some(rel_idr) = clean[start_idx..]
            .iter()
            .take_while(|f| f.mono_us <= max_trim_ts)
            .position(|f| (f.flags & H264_FLAG_IDR) != 0)
        {
            start_idx += rel_idr;
        }
    }

    if start_idx > 0 {
        clean.drain(..start_idx);
    }

    Some(ParsedRingSnapshot {
        width: if width == 0 { 800 } else { width },
        height: if height == 0 { 480 } else { height },
        sps_pps,
        data,
        frames: clean,
    })
}

/// Stream a bounded 20–30 s `.glvid` snapshot directly from `&buf` to `w` with ZERO
/// per-frame payload cloning. Returns `Ok(Some((frame_count, payload_bytes)))` when frames
/// were written, or `Ok(None)` if the ring header is invalid or empty.
pub fn write_h264_ring_snapshot<W: Write>(
    buf: &[u8],
    mut w: W,
) -> io::Result<Option<(usize, usize)>> {
    let Some(parsed) = parse_h264_ring_snapshot(buf) else {
        return Ok(None);
    };
    if parsed.frames.is_empty() {
        return Ok(None);
    }
    w.write_all(&GLVID_FILE_MAGIC)?;
    w.write_all(&parsed.width.to_le_bytes())?;
    w.write_all(&parsed.height.to_le_bytes())?;
    w.write_all(&(parsed.sps_pps.len() as u32).to_le_bytes())?;
    w.write_all(parsed.sps_pps)?;

    let mut total_bytes = 0usize;
    for sp in &parsed.frames {
        let payload = &parsed.data[sp.data_off..sp.data_off + sp.data_len];
        w.write_all(&sp.mono_us.to_le_bytes())?;
        w.write_all(&sp.seq.to_le_bytes())?;
        w.write_all(&sp.flags.to_le_bytes())?;
        w.write_all(&(payload.len() as u32).to_le_bytes())?;
        w.write_all(payload)?;
        total_bytes += payload.len();
    }
    w.flush()?;
    Ok(Some((parsed.frames.len(), total_bytes)))
}

/// Snapshot intact H.264 frames from a raw ring buffer byte slice (`header + data`),
/// returning a bounded 20–30 s clip without cloning discarded frames' payloads!
pub fn snapshot_h264_ring_bytes(buf: &[u8]) -> Option<GlvidClip> {
    let parsed = parse_h264_ring_snapshot(buf)?;
    let frames = parsed
        .frames
        .iter()
        .map(|sp| GlvidFrame {
            mono_us: sp.mono_us,
            seq: sp.seq,
            flags: sp.flags,
            data: parsed.data[sp.data_off..sp.data_off + sp.data_len].to_vec(),
        })
        .collect();
    Some(GlvidClip {
        width: parsed.width,
        height: parsed.height,
        sps_pps: parsed.sps_pps.to_vec(),
        frames,
    })
}

/// Zero-overhead non-blocking Unix datagram flight-recorder client.
/// Never blocks, never panics, and degrades cleanly to a no-op if `greenlight-recorder` is absent.
pub struct FlightEmitter {
    src: String,
    #[cfg(unix)]
    sock: Option<std::os::unix::net::UnixDatagram>,
    dropped: AtomicU64,
}

impl FlightEmitter {
    pub fn new(src: impl Into<String>) -> Self {
        #[cfg(unix)]
        let sock = {
            let s = std::os::unix::net::UnixDatagram::unbound().ok();
            if let Some(ref ud) = s {
                let _ = ud.set_nonblocking(true);
                #[cfg(target_os = "linux")]
                unsafe {
                    use std::os::unix::io::AsRawFd;
                    let sz: libc::c_int = 512 * 1024;
                    libc::setsockopt(
                        ud.as_raw_fd(),
                        libc::SOL_SOCKET,
                        libc::SO_SNDBUF,
                        &sz as *const _ as *const libc::c_void,
                        std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                    );
                }
            }
            s
        };
        Self {
            src: src.into(),
            #[cfg(unix)]
            sock,
            dropped: AtomicU64::new(0),
        }
    }

    #[inline]
    pub fn emit(&self, ev: FlightEvent) {
        self.emit_at(mono_us(), ev);
    }

    #[inline]
    pub fn emit_at(&self, ts_us: u64, ev: FlightEvent) {
        #[cfg(unix)]
        if let Some(ref sock) = self.sock {
            let rec = FlightRecord {
                ts_us,
                src: self.src.clone(),
                ev,
            };
            if let Ok(bytes) = serde_json::to_vec(&rec)
                && sock.send_to(&bytes, FLIGHTREC_SOCK_PATH).is_err()
            {
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
        #[cfg(not(unix))]
        let _ = (ts_us, ev);
    }

    pub fn dropped_count(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glrec_roundtrip_and_power_loss_truncation_recovery() {
        let mut raw = Vec::new();
        {
            let mut w = GlrecWriter::new(&mut raw);
            w.push_record(&FlightRecord {
                ts_us: 1000,
                src: "daemon".into(),
                ev: FlightEvent::TouchRaw {
                    slot: 0,
                    phase: 0,
                    x: 400,
                    y: 240,
                    poll_us: 900,
                },
            })
            .unwrap();
            w.flush_block().unwrap();
            w.push_record(&FlightRecord {
                ts_us: 2000,
                src: "carplay".into(),
                ev: FlightEvent::CpEvRx {
                    req_seq: 1,
                    status: 200,
                    rtt_us: 3900,
                },
            })
            .unwrap();
            w.flush_block().unwrap();
            w.push_record(&FlightRecord {
                ts_us: 3000,
                src: "vpu".into(),
                ev: FlightEvent::VpuFrame {
                    seq: 10,
                    in_seq: 10,
                    lag: 0,
                    bytes: 18432,
                    idr: true,
                    read_gap_us: 16600,
                    vpu_us: 3800,
                    present_us: 15,
                },
            })
            .unwrap();
            w.flush_block().unwrap();
        }
        // Simulate abrupt IGN-OFF cutting the last 10 bytes off block #3!
        let truncated = &raw[..raw.len() - 10];
        let (recs, skipped) = read_glrec(truncated);
        assert_eq!(
            recs.len(),
            2,
            "first two CRC-verified blocks must survive power loss"
        );
        assert_eq!(skipped, 1);
        assert_eq!(recs[0].ts_us, 1000);
        assert_eq!(recs[1].ts_us, 2000);
    }

    #[test]
    fn glvid_roundtrip_and_ring_snapshot_trims_to_idr() {
        // Construct a small synthetic ring buffer (4096 hdr + 1024 data)
        let ring_size = 1024usize;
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
        let write_frame =
            |buf: &mut [u8], pos: &mut usize, seq: u32, flags: u32, payload: &[u8]| {
                let off = H264_RING_HEADER_BYTES + *pos;
                buf[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
                buf[off + 4..off + 8].copy_from_slice(&(payload.len() as u32).to_le_bytes());
                buf[off + 8..off + 16].copy_from_slice(&(u64::from(seq) * 16_667).to_le_bytes());
                buf[off + 16..off + 20].copy_from_slice(&seq.to_le_bytes());
                buf[off + 20..off + 24].copy_from_slice(&flags.to_le_bytes());
                buf[off + 24..off + 24 + payload.len()].copy_from_slice(payload);
                *pos += (24 + payload.len() + 7) & !7;
            };
        // Frame 1: non-IDR P-frame (should be trimmed!)
        write_frame(&mut buf, &mut pos, 1, 0, &[0, 0, 0, 1, 0x41, 0x11]);
        // Frame 2: IDR keyframe (snapshot must start here!)
        write_frame(
            &mut buf,
            &mut pos,
            2,
            H264_FLAG_IDR,
            &[0, 0, 0, 1, 0x65, 0x22, 0x33],
        );
        // Frame 3: P-frame following IDR
        write_frame(&mut buf, &mut pos, 3, 0, &[0, 0, 0, 1, 0x41, 0x44]);
        buf[12..16].copy_from_slice(&(pos as u32).to_le_bytes());
        buf[16..24].copy_from_slice(&(pos as u64).to_le_bytes());

        let clip = snapshot_h264_ring_bytes(&buf).expect("snapshot");
        assert_eq!(clip.width, 800);
        assert_eq!(clip.height, 480);
        assert_eq!(clip.sps_pps, sps);
        assert_eq!(clip.frames.len(), 2);
        assert_eq!(clip.frames[0].seq, 2);
        assert_eq!(clip.frames[1].seq, 3);

        let mut encoded = Vec::new();
        write_glvid(
            &mut encoded,
            clip.width,
            clip.height,
            &clip.sps_pps,
            &clip.frames,
        )
        .unwrap();
        let decoded = read_glvid(encoded.as_slice()).unwrap();
        assert_eq!(decoded, clip);
    }

    #[test]
    fn anomaly_triggers_detect_hitches_and_crashes() {
        let mild_loss = FlightRecord {
            ts_us: 100,
            src: "carplay".into(),
            ev: FlightEvent::CpStats {
                tx_bps: 350_000,
                enc_fps: 60,
                sent_fps: 20,
                queued_fps: 20,
                loss_x10000: 850,
            },
        };
        assert!(mild_loss.anomaly_trigger().is_none());

        let severe_loss = FlightRecord {
            ts_us: 100,
            src: "carplay".into(),
            ev: FlightEvent::CpStats {
                tx_bps: 350_000,
                enc_fps: 60,
                sent_fps: 20,
                queued_fps: 20,
                loss_x10000: 2500,
            },
        };
        assert!(severe_loss.anomaly_trigger().is_some());

        let ok = FlightRecord {
            ts_us: 100,
            src: "carplay".into(),
            ev: FlightEvent::CpEvRx {
                req_seq: 5,
                status: 200,
                rtt_us: 3900,
            },
        };
        assert!(ok.anomaly_trigger().is_none());
    }

    fn build_synthetic_ring(ring_size: usize, frames: &[(u32, u64, u32)]) -> Vec<u8> {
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
        for &(seq, mono_us, flags) in frames {
            let payload = if (flags & H264_FLAG_IDR) != 0 {
                [0, 0, 0, 1, 0x65, (seq & 0xff) as u8]
            } else {
                [0, 0, 0, 1, 0x41, (seq & 0xff) as u8]
            };
            let off = H264_RING_HEADER_BYTES + pos;
            buf[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
            buf[off + 4..off + 8].copy_from_slice(&(payload.len() as u32).to_le_bytes());
            buf[off + 8..off + 16].copy_from_slice(&mono_us.to_le_bytes());
            buf[off + 16..off + 20].copy_from_slice(&seq.to_le_bytes());
            buf[off + 20..off + 24].copy_from_slice(&flags.to_le_bytes());
            buf[off + 24..off + 24 + payload.len()].copy_from_slice(&payload);
            pos += (24 + payload.len() + 7) & !7;
        }
        buf[12..16].copy_from_slice(&(pos as u32).to_le_bytes());
        buf[16..24].copy_from_slice(&(pos as u64).to_le_bytes());
        buf
    }

    #[test]
    fn ring_snapshot_caps_clip_when_only_session_start_idr_exists() {
        // 120 seconds at 1 fps: ONLY frame 0 (t=0s) is an IDR; all others are P-frames.
        // Previously unbounded rposition(IDR) returned all 121 frames (bypassing the 20s cap!).
        let frames: Vec<(u32, u64, u32)> = (0..=120u32)
            .map(|s| {
                let flags = if s == 0 { H264_FLAG_IDR } else { 0 };
                (s + 1, u64::from(s) * 1_000_000, flags)
            })
            .collect();
        let buf = build_synthetic_ring(64 * 1024, &frames);

        let clip = snapshot_h264_ring_bytes(&buf).expect("snapshot");
        // Must start at cutoff (t = 100s), NOT jump back to session-start IDR at t = 0s!
        assert_eq!(clip.frames.first().unwrap().mono_us, 100_000_000);
        assert_eq!(clip.frames.last().unwrap().mono_us, 120_000_000);
        assert_eq!(clip.frames.len(), 21);

        // Zero-clone streaming writer produces byte-identical GLVID output
        let mut streamed = Vec::new();
        let (cnt, bytes) = write_h264_ring_snapshot(&buf, &mut streamed)
            .unwrap()
            .expect("streamed");
        assert_eq!(cnt, clip.frames.len());
        assert_eq!(bytes, clip.frames.len() * 6);
        assert_eq!(read_glvid(streamed.as_slice()).unwrap(), clip);
    }

    #[test]
    fn ring_snapshot_uses_recent_idr_within_10s_lookback_but_caps_at_30s() {
        // IDR at t=0s and t=94s (6s before 100s cutoff, within 10s lookback) -> starts at t=94s!
        let frames: Vec<(u32, u64, u32)> = (0..=120u32)
            .map(|s| {
                let flags = if s == 0 || s == 94 { H264_FLAG_IDR } else { 0 };
                (s + 1, u64::from(s) * 1_000_000, flags)
            })
            .collect();
        let buf = build_synthetic_ring(64 * 1024, &frames);
        let clip = snapshot_h264_ring_bytes(&buf).expect("snapshot");
        assert_eq!(clip.frames.first().unwrap().mono_us, 94_000_000);
        assert_eq!(
            clip.frames.first().unwrap().flags & H264_FLAG_IDR,
            H264_FLAG_IDR
        );
        assert_eq!(clip.frames.last().unwrap().mono_us, 120_000_000);

        // IDR at t=89s (11s before 100s cutoff, OUTSIDE 10s lookback) -> stays capped at t=100s!
        let frames_old: Vec<(u32, u64, u32)> = (0..=120u32)
            .map(|s| {
                let flags = if s == 89 { H264_FLAG_IDR } else { 0 };
                (s + 1, u64::from(s) * 1_000_000, flags)
            })
            .collect();
        let buf_old = build_synthetic_ring(64 * 1024, &frames_old);
        let clip_old = snapshot_h264_ring_bytes(&buf_old).expect("snapshot");
        assert_eq!(clip_old.frames.first().unwrap().mono_us, 100_000_000);
        assert_eq!(clip_old.frames.last().unwrap().mono_us, 120_000_000);
    }

    #[test]
    fn ring_snapshot_preserves_pre_incident_p_frames_when_late_idr_arrives() {
        // Wrapped ring with P-frames from t=40s..58s and a late IDR at t=58s (2s before dump).
        // Must NOT amputate 40s..58s!
        let frames: Vec<(u32, u64, u32)> = (40..=60u32)
            .map(|s| {
                let flags = if s == 58 { H264_FLAG_IDR } else { 0 };
                (s, u64::from(s) * 1_000_000, flags)
            })
            .collect();
        let buf = build_synthetic_ring(64 * 1024, &frames);
        let clip = snapshot_h264_ring_bytes(&buf).expect("snapshot");
        assert_eq!(clip.frames.first().unwrap().mono_us, 40_000_000);
        assert_eq!(clip.frames.last().unwrap().mono_us, 60_000_000);
        assert_eq!(clip.frames.len(), 21);

        // Conversely, an early IDR at t=42s (2s into the 40s..60s window, <=3s) trims cleanly to t=42s!
        let frames_early: Vec<(u32, u64, u32)> = (40..=60u32)
            .map(|s| {
                let flags = if s == 42 { H264_FLAG_IDR } else { 0 };
                (s, u64::from(s) * 1_000_000, flags)
            })
            .collect();
        let buf_early = build_synthetic_ring(64 * 1024, &frames_early);
        let clip_early = snapshot_h264_ring_bytes(&buf_early).expect("snapshot");
        assert_eq!(clip_early.frames.first().unwrap().mono_us, 42_000_000);
        assert_eq!(clip_early.frames.last().unwrap().mono_us, 60_000_000);
    }

    #[test]
    fn ring_snapshot_active_read_len_avoids_reading_unused_tail_before_wrap() {
        let frames = vec![(1, 1_000_000, H264_FLAG_IDR), (2, 2_000_000, 0)];
        let full_buf = build_synthetic_ring(64 * 1024, &frames);
        let read_len =
            h264_ring_snapshot_read_len(&full_buf[..H264_RING_HEADER_BYTES], full_buf.len())
                .expect("read_len");
        assert!(read_len < H264_RING_HEADER_BYTES + 256);

        // Snapshotting the truncated active-only buffer works identically without allocating 64 KiB!
        let clip = snapshot_h264_ring_bytes(&full_buf[..read_len]).expect("partial snapshot");
        assert_eq!(clip.frames.len(), 2);
        assert_eq!(clip.frames[0].seq, 1);
        assert_eq!(clip.frames[1].seq, 2);
    }

    #[test]
    fn ring_snapshot_wrapped_ring_streams_in_seq_order_and_respects_cap() {
        // Construct a wrapped ring larger than the 256 KiB guard window (512 KiB data)
        let ring_size = 512 * 1024usize;
        let mut buf = vec![0u8; H264_RING_HEADER_BYTES + ring_size];
        let sps = [0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1e];
        buf[0..4].copy_from_slice(&H264_RING_MAGIC.to_le_bytes());
        buf[4..8].copy_from_slice(&1u32.to_le_bytes());
        buf[8..12].copy_from_slice(&(ring_size as u32).to_le_bytes());
        buf[32..36].copy_from_slice(&800u32.to_le_bytes());
        buf[36..40].copy_from_slice(&480u32.to_le_bytes());
        buf[40..44].copy_from_slice(&(sps.len() as u32).to_le_bytes());
        buf[48..48 + sps.len()].copy_from_slice(&sps);

        let write_at = |buf: &mut [u8], pos: &mut usize, seq: u32, mono_us: u64, flags: u32| {
            let payload = [
                0,
                0,
                0,
                1,
                if flags != 0 { 0x65 } else { 0x41 },
                (seq & 0xff) as u8,
            ];
            let off = H264_RING_HEADER_BYTES + *pos;
            buf[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
            buf[off + 4..off + 8].copy_from_slice(&(payload.len() as u32).to_le_bytes());
            buf[off + 8..off + 16].copy_from_slice(&mono_us.to_le_bytes());
            buf[off + 16..off + 20].copy_from_slice(&seq.to_le_bytes());
            buf[off + 20..off + 24].copy_from_slice(&flags.to_le_bytes());
            buf[off + 24..off + 24 + payload.len()].copy_from_slice(&payload);
            *pos += (24 + payload.len() + 7) & !7;
        };

        // Older tail segment after the 256 KiB guard (starting at 300 KiB):
        // seq 10 at t=5s (IDR, outside 30s cap), seq 11 at t=45s (P), seq 12 at t=50s (P)
        let mut tail_pos = 300 * 1024usize;
        write_at(&mut buf, &mut tail_pos, 10, 5_000_000, H264_FLAG_IDR);
        write_at(&mut buf, &mut tail_pos, 11, 45_000_000, 0);
        write_at(&mut buf, &mut tail_pos, 12, 50_000_000, 0);
        // Wrap sentinel at end of tail
        let wrap_off = H264_RING_HEADER_BYTES + tail_pos;
        buf[wrap_off..wrap_off + 4].copy_from_slice(&H264_WRAP_MAGIC.to_le_bytes());

        // Newer wrapped head segment [0..write_pos):
        // seq 13 at t=55s (P), seq 14 at t=60s (P), seq 15 at t=62s (IDR, late!), seq 16 at t=64s (P)
        let mut head_pos = 0usize;
        write_at(&mut buf, &mut head_pos, 13, 55_000_000, 0);
        write_at(&mut buf, &mut head_pos, 14, 60_000_000, 0);
        write_at(&mut buf, &mut head_pos, 15, 62_000_000, H264_FLAG_IDR);
        write_at(&mut buf, &mut head_pos, 16, 64_000_000, 0);

        buf[12..16].copy_from_slice(&(head_pos as u32).to_le_bytes());
        buf[16..24].copy_from_slice(&((ring_size + head_pos) as u64).to_le_bytes());

        assert_eq!(
            h264_ring_snapshot_read_len(&buf[..H264_RING_HEADER_BYTES], buf.len()),
            Some(H264_RING_HEADER_BYTES + ring_size)
        );

        let mut streamed = Vec::new();
        let (cnt, _) = write_h264_ring_snapshot(&buf, &mut streamed)
            .unwrap()
            .expect("wrapped snapshot");
        let clip = read_glvid(streamed.as_slice()).unwrap();
        // last_ts = 64s -> cutoff = 44s, earliest_idr = 34s -> drops t=5s IDR, preserves 45s..64s
        // despite late IDR at 62s!
        let seqs: Vec<u32> = clip.frames.iter().map(|f| f.seq).collect();
        assert_eq!(cnt, 6);
        assert_eq!(seqs, vec![11, 12, 13, 14, 15, 16]);
    }

    #[test]
    fn ring_snapshot_tolerates_corrupt_huge_frame_len_without_overflow() {
        let mut buf = build_synthetic_ring(1024, &[(1, 1_000_000, H264_FLAG_IDR)]);
        // Append a corrupt entry right after frame 1 with len = 0xFFFF_FFF0 (would overflow 32-bit `24 + len + 7`)
        let write_pos = u32::from_le_bytes(buf[12..16].try_into().unwrap()) as usize;
        let off = H264_RING_HEADER_BYTES + write_pos;
        buf[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
        buf[off + 4..off + 8].copy_from_slice(&0xFFFF_FFF0u32.to_le_bytes());
        let new_pos = write_pos + 32;
        buf[12..16].copy_from_slice(&(new_pos as u32).to_le_bytes());
        buf[16..24].copy_from_slice(&(new_pos as u64).to_le_bytes());

        let clip = snapshot_h264_ring_bytes(&buf).expect("should keep valid frame 1 cleanly");
        assert_eq!(clip.frames.len(), 1);
        assert_eq!(clip.frames[0].seq, 1);
    }

    #[test]
    fn boot_stage_event_roundtrips_json_and_never_triggers_anomaly() {
        let rec = FlightRecord {
            ts_us: 420_000,
            src: "daemon".into(),
            ev: FlightEvent::BootStage {
                stage: "drm_ready".into(),
                detail: Some("backend=kodo_gles2,exec_ms=138".into()),
            },
        };
        assert_eq!(rec.anomaly_trigger(), None);
        let json = serde_json::to_string(&rec).unwrap();
        assert!(json.contains("\"t\":\"boot_stage\""));
        assert!(json.contains("\"stage\":\"drm_ready\""));
        let decoded: FlightRecord = serde_json::from_str(&json).unwrap();
        assert_eq!(decoded, rec);
    }
}
