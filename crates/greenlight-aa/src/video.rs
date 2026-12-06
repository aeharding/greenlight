//! AAP H.264 `800×480 @ 60 fps` Video Sink & `greenlight-vpu` (CODA960 / `video_ipc`) Contract.
//!
//! Decodes AAP Media channel (`CH_VIDEO = 3`) setup, start/stop, video focus, and H.264
//! Annex-B payloads, tracks SPS and PPS codec parameters independently for instant IDR
//! recovery on focus switches, gates all `VideoSink` writes strictly on `VideoFocusMode::Projected`
//! (never corrupting CODA960 during CarPlay or FMVSS 111 Reverse!), enforces low-latency
//! `MediaAck` flow control, and ships `VpuPipeVideoSink<W>` emitting the exact
//! `[u32_le len][Annex-B NAL bytes]` framing read by `tools/greenlight-vpu/greenlight_vpu.cpp`.

use crate::proto::{ProtoError, ProtoReader, ProtoWriter};
use serde::{Deserialize, Serialize};
use std::io::{self, Write};

// ── AAP Media / Video Channel Wire Message IDs ───────────────────────────────

pub const MEDIA_DATA_WITH_TIMESTAMP: u16 = 0x0000;
pub const MEDIA_DATA: u16 = 0x0001;
pub const MEDIA_SETUP_REQUEST: u16 = 0x8000;
pub const MEDIA_START_INDICATION: u16 = 0x8001;
pub const MEDIA_STOP_INDICATION: u16 = 0x8002;
pub const MEDIA_SETUP_RESPONSE: u16 = 0x8003;
pub const MEDIA_ACK_INDICATION: u16 = 0x8004;
pub const MEDIA_VIDEO_FOCUS_REQUEST: u16 = 0x8007;
pub const MEDIA_VIDEO_FOCUS_NOTIFICATION: u16 = 0x8008;

/// Default maximum unacknowledged frames advertised in `MediaSetupResponse`.
/// Keeping `max_unacked = 2` minimizes CODA960 pipeline latency while absorbing Wi-Fi jitter.
pub const DEFAULT_VIDEO_MAX_UNACKED: u32 = 2;
/// Hard per-parameter-set bound for cached SPS / PPS NAL buffers (`2 KiB` each).
pub const MAX_CODEC_PARAM_BYTES: usize = 2048;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u32)]
pub enum VideoFocusMode {
    /// Android Auto owns the display plane and should stream 60 fps H.264.
    Projected = 1,
    /// Native Greenlight OS UI (or CarPlay) owns the display plane; AA pauses video.
    Native = 2,
    /// Transient native interruption (e.g., FMVSS 111 Reverse Camera); AA stays warm
    /// for instant `< 50 ms` resumption once Reverse disengages!
    NativeTransient = 3,
}

impl VideoFocusMode {
    pub fn from_wire(v: u32) -> Self {
        match v {
            1 => Self::Projected,
            3 => Self::NativeTransient,
            _ => Self::Native,
        }
    }
}

/// Summary of H.264 Annex-B NAL unit types discovered inside a video payload.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct H264NalInfo {
    pub has_sps: bool,
    pub has_pps: bool,
    pub has_idr: bool,
    /// True if payload contains any VCL video slice (`nal_type == 1` non-IDR or `nal_type == 5` IDR).
    pub has_vcl: bool,
    pub nal_count: usize,
}

/// Scan an Annex-B H.264 buffer (`00 00 01` or `00 00 00 01` start codes) for SPS/PPS/IDR/VCL.
pub fn inspect_h264_annex_b(data: &[u8]) -> H264NalInfo {
    let mut info = H264NalInfo::default();
    let mut i = 0usize;
    while i + 3 < data.len() {
        let start_len = if data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 {
            3
        } else if i + 4 < data.len()
            && data[i] == 0
            && data[i + 1] == 0
            && data[i + 2] == 0
            && data[i + 3] == 1
        {
            4
        } else {
            i += 1;
            continue;
        };
        let nal_idx = i + start_len;
        if nal_idx < data.len() {
            let nal_type = data[nal_idx] & 0x1F;
            info.nal_count += 1;
            match nal_type {
                1 => info.has_vcl = true,
                5 => {
                    info.has_idr = true;
                    info.has_vcl = true;
                }
                7 => info.has_sps = true,
                8 => info.has_pps = true,
                _ => {}
            }
        }
        i = nal_idx + 1;
    }
    info
}

/// Extract Annex-B SPS (`nal_type == 7`) and PPS (`nal_type == 8`) NAL units separately
/// (preserving original 3-byte or 4-byte start codes), each capped at `MAX_CODEC_PARAM_BYTES`.
pub fn extract_sps_and_pps_annex_b(data: &[u8]) -> (Vec<u8>, Vec<u8>) {
    let mut starts: Vec<(usize, usize)> = Vec::new();
    let mut i = 0usize;
    while i + 3 < data.len() {
        if data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 {
            starts.push((i, i + 3));
            i += 3;
        } else if i + 4 < data.len()
            && data[i] == 0
            && data[i + 1] == 0
            && data[i + 2] == 0
            && data[i + 3] == 1
        {
            starts.push((i, i + 4));
            i += 4;
        } else {
            i += 1;
        }
    }

    let mut sps = Vec::new();
    let mut pps = Vec::new();
    for (idx, &(sc_start, nal_start)) in starts.iter().enumerate() {
        if nal_start >= data.len() {
            continue;
        }
        let nal_end = starts.get(idx + 1).map_or(data.len(), |&(next, _)| next);
        let slice = &data[sc_start..nal_end];
        let nal_type = data[nal_start] & 0x1F;
        if nal_type == 7 && slice.len() <= MAX_CODEC_PARAM_BYTES {
            sps.clear();
            sps.extend_from_slice(slice);
        } else if nal_type == 8 && slice.len() <= MAX_CODEC_PARAM_BYTES {
            pps.clear();
            pps.extend_from_slice(slice);
        }
    }
    (sps, pps)
}

/// Extract concatenated H.264 Annex-B SPS + PPS NAL units from an access unit.
pub fn extract_sps_pps_annex_b(data: &[u8]) -> Vec<u8> {
    let (sps, pps) = extract_sps_and_pps_annex_b(data);
    let mut out = Vec::with_capacity(sps.len() + pps.len());
    out.extend_from_slice(&sps);
    out.extend_from_slice(&pps);
    out
}

/// Hardware-agnostic H.264 video sink contract implemented by `VpuPipeVideoSink`
/// (CODA960 -> `/run/greenlight/video.sock` DMABUF overlay) and test sinks.
pub trait VideoSink: Send {
    /// Called when SPS/PPS codec configuration is received or re-injected on focus restore.
    fn on_codec_config(&mut self, sps_pps: &[u8]) -> io::Result<()>;

    /// Called for every H.264 Annex-B video access unit from Android Auto.
    fn on_video_frame(
        &mut self,
        timestamp_us: Option<u64>,
        annex_b: &[u8],
        nal: H264NalInfo,
    ) -> io::Result<()>;

    /// Called whenever video focus changes (`Projected` / `Native` / `NativeTransient`).
    fn on_focus_changed(&mut self, _focus: VideoFocusMode) {}

    /// Called when the video channel stops or disconnects.
    fn on_stream_stopped(&mut self) {}
}

/// Length-prefixed Annex-B pipe writer matching `tools/greenlight-vpu/greenlight_vpu.cpp`
/// (`[u32_le len][Annex-B NAL bytes]` -> CODA960 V4L2 M2M -> `video_ipc` DMABUF).
pub struct VpuPipeVideoSink<W: Write + Send> {
    writer: W,
    frames_written: u64,
    bytes_written: u64,
    config_packets: u64,
}

impl<W: Write + Send> VpuPipeVideoSink<W> {
    pub fn new(writer: W) -> Self {
        Self {
            writer,
            frames_written: 0,
            bytes_written: 0,
            config_packets: 0,
        }
    }

    pub fn into_inner(self) -> W {
        self.writer
    }

    pub fn frames_written(&self) -> u64 {
        self.frames_written
    }

    pub fn bytes_written(&self) -> u64 {
        self.bytes_written
    }

    pub fn config_packets(&self) -> u64 {
        self.config_packets
    }

    fn write_vpu_packet(&mut self, payload: &[u8]) -> io::Result<bool> {
        if payload.is_empty() {
            return Ok(false);
        }
        let len = u32::try_from(payload.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "H.264 packet > 4 GiB"))?;
        self.writer.write_all(&len.to_le_bytes())?;
        self.writer.write_all(payload)?;
        self.writer.flush()?;
        self.bytes_written += payload.len() as u64;
        Ok(true)
    }
}

impl<W: Write + Send> VideoSink for VpuPipeVideoSink<W> {
    fn on_codec_config(&mut self, sps_pps: &[u8]) -> io::Result<()> {
        if self.write_vpu_packet(sps_pps)? {
            self.config_packets += 1;
        }
        Ok(())
    }

    fn on_video_frame(
        &mut self,
        _timestamp_us: Option<u64>,
        annex_b: &[u8],
        _nal: H264NalInfo,
    ) -> io::Result<()> {
        if self.write_vpu_packet(annex_b)? {
            self.frames_written += 1;
        }
        Ok(())
    }
}

/// Outgoing AAP video control message produced by `AaVideoChannel`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VideoTxMessage {
    pub msg_type: u16,
    pub payload: Vec<u8>,
}

/// AAP `CH_VIDEO` stream & flow-control state machine.
#[derive(Debug)]
pub struct AaVideoChannel {
    pub session_id: i32,
    pub config_index: u32,
    pub streaming: bool,
    /// Always explicitly initialized (`Native` by default — NEVER defaults to `Projected`
    /// so connecting while Reverse or CarPlay is active can never steal the display/VPU!).
    pub focus: VideoFocusMode,
    pub max_unacked: u32,
    pub frames_received: u64,
    pub idr_frames_received: u64,
    cached_sps: Vec<u8>,
    cached_pps: Vec<u8>,
    needs_sps_reinject: bool,
}

impl Default for AaVideoChannel {
    fn default() -> Self {
        Self::new()
    }
}

impl AaVideoChannel {
    pub fn new() -> Self {
        Self {
            session_id: 0,
            config_index: 0,
            streaming: false,
            focus: VideoFocusMode::Native,
            max_unacked: DEFAULT_VIDEO_MAX_UNACKED,
            frames_received: 0,
            idr_frames_received: 0,
            cached_sps: Vec::new(),
            cached_pps: Vec::new(),
            needs_sps_reinject: false,
        }
    }

    pub fn has_cached_params(&self) -> bool {
        !self.cached_sps.is_empty() || !self.cached_pps.is_empty()
    }

    /// Concatenated cached SPS + PPS Annex-B parameter sets (capped at `<= 4 KiB`).
    pub fn cached_sps_pps(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(self.cached_sps.len() + self.cached_pps.len());
        out.extend_from_slice(&self.cached_sps);
        out.extend_from_slice(&self.cached_pps);
        out
    }

    /// Build an unsolicited `VideoFocusNotification` (`0x8008`) for instant focus switching
    /// (`Projected` on AA focus, `Native` on CarPlay/Home swap, `NativeTransient` on Reverse).
    pub fn set_focus(
        &mut self,
        mode: VideoFocusMode,
        unsolicited: bool,
        sink: &mut dyn VideoSink,
    ) -> VideoTxMessage {
        let prev = self.focus;
        self.focus = mode;
        if mode == VideoFocusMode::Projected && prev != VideoFocusMode::Projected {
            self.needs_sps_reinject = self.has_cached_params();
        }
        sink.on_focus_changed(mode);
        VideoTxMessage {
            msg_type: MEDIA_VIDEO_FOCUS_NOTIFICATION,
            payload: encode_video_focus_notification(mode, unsolicited),
        }
    }

    fn update_cached_params(&mut self, annex_b: &[u8]) {
        let (sps, pps) = extract_sps_and_pps_annex_b(annex_b);
        if !sps.is_empty() {
            self.cached_sps = sps;
        }
        if !pps.is_empty() {
            self.cached_pps = pps;
        }
    }

    /// Process an incoming `CH_VIDEO` message and return any immediate reply (`SetupResponse`,
    /// `VideoFocusNotification`, or `MediaAck`).
    ///
    /// Writes to `sink` (`VpuPipeVideoSink` / CODA960) ONLY when `self.focus == VideoFocusMode::Projected`.
    /// While backgrounded (`Native` / `NativeTransient`), SPS/PPS remain cached and `MediaAck`
    /// credits continue flowing so warm sessions never drop or corrupt another provider's VPU!
    pub fn on_message(
        &mut self,
        msg_type: u16,
        payload: &[u8],
        sink: &mut dyn VideoSink,
    ) -> Result<Option<VideoTxMessage>, io::Error> {
        match msg_type {
            MEDIA_SETUP_REQUEST => Ok(Some(VideoTxMessage {
                msg_type: MEDIA_SETUP_RESPONSE,
                payload: encode_media_setup_response(2, self.max_unacked, 0),
            })),
            MEDIA_START_INDICATION => {
                let (sid, cfg_idx) = decode_media_start(payload)
                    .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
                self.session_id = sid;
                self.config_index = cfg_idx;
                self.streaming = true;
                self.needs_sps_reinject = self.has_cached_params();
                Ok(None)
            }
            MEDIA_STOP_INDICATION => {
                self.streaming = false;
                sink.on_stream_stopped();
                Ok(None)
            }
            MEDIA_VIDEO_FOCUS_REQUEST => {
                // Reply strictly with our current authority-owned focus (never default to Projected!).
                Ok(Some(VideoTxMessage {
                    msg_type: MEDIA_VIDEO_FOCUS_NOTIFICATION,
                    payload: encode_video_focus_notification(self.focus, false),
                }))
            }
            MEDIA_DATA_WITH_TIMESTAMP | MEDIA_DATA => {
                let (ts_us, annex_b) = if msg_type == MEDIA_DATA_WITH_TIMESTAMP {
                    if payload.len() < 8 {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "MEDIA_DATA_WITH_TIMESTAMP shorter than 8-byte timestamp",
                        ));
                    }
                    let ts = u64::from_be_bytes(payload[0..8].try_into().unwrap());
                    (Some(ts), &payload[8..])
                } else {
                    (None, payload)
                };

                let nal = inspect_h264_annex_b(annex_b);
                if nal.has_sps || nal.has_pps {
                    self.update_cached_params(annex_b);
                }

                let is_config_only = !nal.has_vcl && (nal.has_sps || nal.has_pps);
                let is_projected = self.focus == VideoFocusMode::Projected;

                if is_projected {
                    if is_config_only {
                        self.needs_sps_reinject = false;
                        sink.on_codec_config(annex_b)?;
                    } else if nal.has_sps || nal.has_pps {
                        // Combined SPS/PPS + VCL frame — already carries fresh params
                        self.needs_sps_reinject = false;
                        self.frames_received += 1;
                        if nal.has_idr {
                            self.idr_frames_received += 1;
                        }
                        sink.on_video_frame(ts_us, annex_b, nal)?;
                    } else {
                        if self.needs_sps_reinject && self.has_cached_params() {
                            let cfg = self.cached_sps_pps();
                            sink.on_codec_config(&cfg)?;
                            self.needs_sps_reinject = false;
                        }
                        self.frames_received += 1;
                        if nal.has_idr {
                            self.idr_frames_received += 1;
                        }
                        sink.on_video_frame(ts_us, annex_b, nal)?;
                    }
                } else if self.has_cached_params() {
                    // While backgrounded or in Reverse, never write to CODA960 — ensure re-inject on resume!
                    self.needs_sps_reinject = true;
                }

                Ok(Some(VideoTxMessage {
                    msg_type: MEDIA_ACK_INDICATION,
                    payload: encode_media_ack(self.session_id, 1),
                }))
            }
            _ => Ok(None),
        }
    }
}

pub fn encode_media_setup_response(status: u32, max_unacked: u32, config_index: u32) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(16);
    w.write_uint32(1, status);
    w.write_uint32(2, max_unacked);
    w.write_uint32(3, config_index);
    w.into_bytes()
}

pub fn decode_media_start(payload: &[u8]) -> Result<(i32, u32), ProtoError> {
    let mut r = ProtoReader::new(payload);
    let mut session_id = 0i32;
    let mut config_index = 0u32;
    while let Some((f, v)) = r.next_field()? {
        match f {
            1 => session_id = v.as_i32(f)?,
            2 => config_index = v.as_u32(f)?,
            _ => {}
        }
    }
    Ok((session_id, config_index))
}

pub fn encode_media_ack(session_id: i32, ack_count: u32) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(12);
    w.write_int32(1, session_id);
    w.write_uint32(2, ack_count);
    w.into_bytes()
}

pub fn encode_video_focus_notification(mode: VideoFocusMode, unsolicited: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(8);
    w.write_uint32(1, mode as u32);
    w.write_bool(2, unsolicited);
    w.into_bytes()
}
