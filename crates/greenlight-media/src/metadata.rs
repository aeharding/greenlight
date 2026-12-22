//! Bounded, Fuzz-Hardened USB Audio Metadata Parser (WAV RIFF/INFO, FLAC Vorbis, MP3 ID3v2/v1).
//!
//! Safety & Embedded CMU Invariants:
//! - Strictly bounded header/tag reads (`MAX_TAG_READ_BYTES = 256 KiB` total per file);
//!   oversized embedded album art (`APIC` / `PICTURE`) is skipped via seek without allocating.
//! - Zero `fs::read()` calls; never panics on truncated, corrupted, or adversarial byte streams.
//! - All tag strings are sanitized (control chars stripped, truncated cleanly on UTF-8 char
//!   boundaries to `<= MAX_TAG_STRING_BYTES = 128` bytes) with clean fallbacks to filename stem.
//! - Overflow-free `u128` duration calculations for 32-bit ARMv7 safety.

use serde::{Deserialize, Serialize};
use std::io::{self, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

/// Hard cap on metadata bytes read into memory from a single audio file (256 KiB).
pub const MAX_TAG_READ_BYTES: usize = 256 * 1024;
/// Hard cap on sanitized metadata UTF-8 string length (title / artist / album).
pub const MAX_TAG_STRING_BYTES: usize = 128;
/// Maximum RIFF chunks inspected in a WAV file (guards against corrupt chunk loops).
const MAX_RIFF_CHUNKS: usize = 128;
/// Maximum FLAC metadata blocks inspected before stopping.
const MAX_FLAC_BLOCKS: usize = 64;
/// Maximum Vorbis comments parsed inside a FLAC `VORBIS_COMMENT` block.
const MAX_VORBIS_COMMENTS: usize = 256;
/// Maximum single Vorbis comment or ID3v2 text frame bytes decoded into memory.
const MAX_SINGLE_TAG_FRAME_BYTES: usize = 4096;
/// Maximum ID3v2 frames inspected in one tag header.
const MAX_ID3_FRAMES: usize = 256;
/// Maximum bytes scanned after ID3v2 header looking for the first MPEG audio sync frame.
const MAX_MP3_SYNC_SCAN_BYTES: usize = 16 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioFormat {
    Wav,
    Flac,
    Mp3,
}

impl AudioFormat {
    /// Detect supported audio format from a case-insensitive file extension.
    pub fn from_extension(path: &Path) -> Option<Self> {
        let ext = path.extension()?.to_str()?;
        if ext.eq_ignore_ascii_case("wav") {
            Some(Self::Wav)
        } else if ext.eq_ignore_ascii_case("flac") {
            Some(Self::Flac)
        } else if ext.eq_ignore_ascii_case("mp3") {
            Some(Self::Mp3)
        } else {
            None
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Wav => "WAV",
            Self::Flac => "FLAC",
            Self::Mp3 => "MP3",
        }
    }
}

/// Complete sanitized metadata for one USB audio library track.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TrackMetadata {
    pub path: PathBuf,
    pub file_name: String,
    pub format: AudioFormat,
    pub title: String,
    pub artist: String,
    pub album: String,
    pub track_number: Option<u16>,
    pub year: Option<u16>,
    pub sample_rate_hz: u32,
    pub channels: u8,
    pub bits_per_sample: u8,
    pub bitrate_kbps: Option<u32>,
    pub duration_ms: u64,
    /// Human-readable badge formatted for Kodo Obsidian UI (e.g. `"24-BIT · FLAC"`, `"320 KBPS · MP3"`).
    pub format_badge: String,
}

impl TrackMetadata {
    fn compute_format_badge(
        format: AudioFormat,
        bits_per_sample: u8,
        bitrate_kbps: Option<u32>,
    ) -> String {
        match format {
            AudioFormat::Wav | AudioFormat::Flac => {
                if bits_per_sample > 0 {
                    format!("{bits_per_sample}-BIT · {}", format.label())
                } else {
                    format.label().into()
                }
            }
            AudioFormat::Mp3 => {
                if let Some(kbps) = bitrate_kbps.filter(|&k| k > 0) {
                    format!("{kbps} KBPS · MP3")
                } else {
                    "MP3".into()
                }
            }
        }
    }
}

/// Strip ASCII/Unicode control characters, trim whitespace, and truncate safely on a UTF-8
/// char boundary to `<= MAX_TAG_STRING_BYTES`.
pub fn sanitize_tag_string(raw: &str) -> Option<String> {
    let mut out = String::new();
    for ch in raw.chars() {
        if ch == '\0' {
            break;
        }
        if ch.is_control() {
            continue;
        }
        if out.len() + ch.len_utf8() > MAX_TAG_STRING_BYTES {
            break;
        }
        out.push(ch);
    }
    let trimmed = out.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_owned())
    }
}

fn parse_track_number(s: &str) -> Option<u16> {
    let head = s.split('/').next()?.trim();
    head.parse::<u16>().ok().filter(|&n| n > 0)
}

fn parse_year(s: &str) -> Option<u16> {
    let digits: String = s
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .take(4)
        .collect();
    if digits.len() == 4 {
        digits
            .parse::<u16>()
            .ok()
            .filter(|&y| (1900..=2100).contains(&y))
    } else {
        None
    }
}

#[derive(Default)]
struct ParsedFields {
    title: Option<String>,
    artist: Option<String>,
    album: Option<String>,
    track_number: Option<u16>,
    year: Option<u16>,
    sample_rate_hz: u32,
    channels: u8,
    bits_per_sample: u8,
    bitrate_kbps: Option<u32>,
    duration_ms: u64,
}

/// Parse metadata from any seekable reader (`File` or `Cursor<&[u8]>`) with strictly bounded reads.
pub fn parse_metadata_from_reader<R: Read + Seek>(
    reader: &mut R,
    path: &Path,
    file_len: u64,
) -> io::Result<TrackMetadata> {
    let format = AudioFormat::from_extension(path).ok_or_else(|| {
        io::Error::new(io::ErrorKind::InvalidInput, "unsupported audio extension")
    })?;

    reader.seek(SeekFrom::Start(0))?;
    let fields = match format {
        AudioFormat::Wav => parse_wav(reader, file_len)?,
        AudioFormat::Flac => parse_flac(reader, file_len)?,
        AudioFormat::Mp3 => parse_mp3(reader, file_len)?,
    };

    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(sanitize_tag_string)
        .unwrap_or_else(|| "Track".into());

    let stem_fallback = path
        .file_stem()
        .and_then(|s| s.to_str())
        .and_then(sanitize_tag_string)
        .unwrap_or_else(|| file_name.clone());

    let title = fields.title.unwrap_or(stem_fallback);
    let artist = fields.artist.unwrap_or_else(|| "Unknown Artist".into());
    let album = fields.album.unwrap_or_else(|| "Unknown Album".into());
    let format_badge =
        TrackMetadata::compute_format_badge(format, fields.bits_per_sample, fields.bitrate_kbps);

    Ok(TrackMetadata {
        path: path.to_path_buf(),
        file_name,
        format,
        title,
        artist,
        album,
        track_number: fields.track_number,
        year: fields.year,
        sample_rate_hz: fields.sample_rate_hz,
        channels: fields.channels,
        bits_per_sample: fields.bits_per_sample,
        bitrate_kbps: fields.bitrate_kbps,
        duration_ms: fields.duration_ms,
        format_badge,
    })
}

fn read_exact_bounded<R: Read>(r: &mut R, buf: &mut [u8], budget: &mut usize) -> io::Result<bool> {
    if buf.len() > *budget {
        return Ok(false);
    }
    match r.read_exact(buf) {
        Ok(()) => {
            *budget -= buf.len();
            Ok(true)
        }
        Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => Ok(false),
        Err(e) => Err(e),
    }
}

// ── 1. WAV (RIFF / WAVE + fmt + data + LIST/INFO) ────────────────────────────

fn parse_wav<R: Read + Seek>(r: &mut R, file_len: u64) -> io::Result<ParsedFields> {
    let mut fields = ParsedFields::default();
    let mut budget = MAX_TAG_READ_BYTES;

    let mut riff_hdr = [0u8; 12];
    if !read_exact_bounded(r, &mut riff_hdr, &mut budget)? {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "truncated WAV header",
        ));
    }
    if &riff_hdr[0..4] != b"RIFF" || &riff_hdr[8..12] != b"WAVE" {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "not a RIFF/WAVE file",
        ));
    }

    let mut byte_rate = 0u32;
    let mut data_bytes = 0u64;
    let mut pos = 12u64;

    for _ in 0..MAX_RIFF_CHUNKS {
        if pos.checked_add(8).is_none_or(|e| e > file_len) {
            break;
        }
        r.seek(SeekFrom::Start(pos))?;
        let mut chdr = [0u8; 8];
        if !read_exact_bounded(r, &mut chdr, &mut budget)? {
            break;
        }
        let cid = &chdr[0..4];
        let clen = u64::from(u32::from_le_bytes([chdr[4], chdr[5], chdr[6], chdr[7]]));
        let payload_start = pos + 8;
        let available = file_len.saturating_sub(payload_start);
        let bounded_len = clen.min(available);

        match cid {
            b"fmt " if bounded_len >= 16 => {
                let mut fmt_buf = [0u8; 16];
                if read_exact_bounded(r, &mut fmt_buf, &mut budget)? {
                    let ch = u16::from_le_bytes([fmt_buf[2], fmt_buf[3]]);
                    let sr = u32::from_le_bytes([fmt_buf[4], fmt_buf[5], fmt_buf[6], fmt_buf[7]]);
                    byte_rate =
                        u32::from_le_bytes([fmt_buf[8], fmt_buf[9], fmt_buf[10], fmt_buf[11]]);
                    let bps = u16::from_le_bytes([fmt_buf[14], fmt_buf[15]]);
                    fields.channels = ch.min(8) as u8;
                    fields.sample_rate_hz = sr;
                    fields.bits_per_sample = bps.min(64) as u8;
                }
            }
            b"data" => {
                data_bytes = bounded_len;
            }
            b"LIST" if (4..=64 * 1024).contains(&bounded_len) => {
                let list_len = bounded_len as usize;
                if list_len <= budget {
                    let mut list_buf = vec![0u8; list_len];
                    if read_exact_bounded(r, &mut list_buf, &mut budget)?
                        && &list_buf[0..4] == b"INFO"
                    {
                        parse_wav_info_subchunks(&list_buf[4..], &mut fields);
                    }
                }
            }
            _ => {}
        }

        let padded = clen.saturating_add(clen & 1);
        let Some(next_pos) = payload_start.checked_add(padded) else {
            break;
        };
        if next_pos <= pos {
            break;
        }
        pos = next_pos;
    }

    if byte_rate > 0 && data_bytes > 0 {
        fields.duration_ms = ((u128::from(data_bytes) * 1000) / u128::from(byte_rate))
            .min(u128::from(u64::MAX)) as u64;
        fields.bitrate_kbps =
            Some(((u64::from(byte_rate) * 8) / 1000).min(u64::from(u32::MAX)) as u32);
    }

    Ok(fields)
}

fn parse_wav_info_subchunks(info: &[u8], fields: &mut ParsedFields) {
    let mut off = 0usize;
    let mut count = 0usize;
    while off.checked_add(8).is_some_and(|e| e <= info.len()) && count < 64 {
        count += 1;
        let id = &info[off..off + 4];
        let len = u32::from_le_bytes([info[off + 4], info[off + 5], info[off + 6], info[off + 7]])
            as usize;
        off += 8;
        let end = off.saturating_add(len).min(info.len());
        let text = decode_latin1_or_utf8(&info[off..end]);
        match id {
            b"INAM" => fields.title = sanitize_tag_string(&text),
            b"IART" => fields.artist = sanitize_tag_string(&text),
            b"IPRD" => fields.album = sanitize_tag_string(&text),
            b"ICRD" => fields.year = parse_year(&text),
            b"ITRK" | b"IPRT" => fields.track_number = parse_track_number(&text),
            _ => {}
        }
        let step = len.saturating_add(len & 1);
        let Some(next) = off.checked_add(step) else {
            break;
        };
        if next > info.len() {
            break;
        }
        off = next;
    }
}

// ── 2. FLAC (fLaC + STREAMINFO + VORBIS_COMMENT) ─────────────────────────────

fn parse_flac<R: Read + Seek>(r: &mut R, file_len: u64) -> io::Result<ParsedFields> {
    let mut fields = ParsedFields::default();
    let mut budget = MAX_TAG_READ_BYTES;

    let mut magic = [0u8; 4];
    if !read_exact_bounded(r, &mut magic, &mut budget)? || &magic != b"fLaC" {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "not a FLAC stream",
        ));
    }

    let mut pos = 4u64;
    for _ in 0..MAX_FLAC_BLOCKS {
        if pos.checked_add(4).is_none_or(|e| e > file_len) {
            break;
        }
        r.seek(SeekFrom::Start(pos))?;
        let mut bhdr = [0u8; 4];
        if !read_exact_bounded(r, &mut bhdr, &mut budget)? {
            break;
        }
        let is_last = (bhdr[0] & 0x80) != 0;
        let btype = bhdr[0] & 0x7F;
        let blen = u64::from(u32::from_be_bytes([0, bhdr[1], bhdr[2], bhdr[3]]));
        let payload_start = pos + 4;

        match btype {
            0 if blen >= 34 => {
                // STREAMINFO block (exact 34-byte header)
                let mut si = [0u8; 34];
                if read_exact_bounded(r, &mut si, &mut budget)? {
                    let sr = (u32::from(si[10]) << 12)
                        | (u32::from(si[11]) << 4)
                        | (u32::from(si[12]) >> 4);
                    let ch = ((si[12] >> 1) & 0x07) + 1;
                    let bps = (((si[12] & 0x01) << 4) | (si[13] >> 4)) + 1;
                    let total_samples = (u64::from(si[13] & 0x0F) << 32)
                        | (u64::from(si[14]) << 24)
                        | (u64::from(si[15]) << 16)
                        | (u64::from(si[16]) << 8)
                        | u64::from(si[17]);
                    fields.sample_rate_hz = sr;
                    fields.channels = ch;
                    fields.bits_per_sample = bps;
                    if sr > 0 && total_samples > 0 {
                        fields.duration_ms = ((u128::from(total_samples) * 1000) / u128::from(sr))
                            .min(u128::from(u64::MAX))
                            as u64;
                    }
                }
            }
            4 if blen <= 128 * 1024 => {
                // VORBIS_COMMENT block (bounded read!)
                let clen = blen.min(file_len.saturating_sub(payload_start)) as usize;
                if clen <= budget {
                    let mut vc = vec![0u8; clen];
                    if read_exact_bounded(r, &mut vc, &mut budget)? {
                        parse_vorbis_comments(&vc, &mut fields);
                    }
                }
            }
            _ => {
                // Skip PICTURE / SEEKTABLE / PADDING without loading into RAM!
            }
        }

        let Some(next_pos) = payload_start.checked_add(blen) else {
            break;
        };
        pos = next_pos;
        if is_last {
            break;
        }
    }

    if fields.duration_ms > 0 && file_len > 0 {
        let kbps = ((u128::from(file_len) * 8) / u128::from(fields.duration_ms))
            .min(u128::from(u32::MAX)) as u32;
        if kbps > 0 {
            fields.bitrate_kbps = Some(kbps);
        }
    }

    Ok(fields)
}

fn parse_vorbis_comments(data: &[u8], fields: &mut ParsedFields) {
    if data.len() < 4 {
        return;
    }
    let vendor_len = u32::from_le_bytes([data[0], data[1], data[2], data[3]]) as usize;
    let Some(mut pos) = 4usize.checked_add(vendor_len) else {
        return;
    };
    let Some(count_end) = pos.checked_add(4) else {
        return;
    };
    if count_end > data.len() {
        return;
    }
    let count = (u32::from_le_bytes([data[pos], data[pos + 1], data[pos + 2], data[pos + 3]])
        as usize)
        .min(MAX_VORBIS_COMMENTS);
    pos = count_end;

    for _ in 0..count {
        let Some(len_end) = pos.checked_add(4) else {
            break;
        };
        if len_end > data.len() {
            break;
        }
        let len =
            u32::from_le_bytes([data[pos], data[pos + 1], data[pos + 2], data[pos + 3]]) as usize;
        pos = len_end;
        let Some(end) = pos.checked_add(len) else {
            break;
        };
        if end > data.len() {
            break;
        }
        if len <= MAX_SINGLE_TAG_FRAME_BYTES
            && let Ok(kv) = std::str::from_utf8(&data[pos..end])
            && let Some((k, v)) = kv.split_once('=')
        {
            if k.eq_ignore_ascii_case("TITLE") {
                fields.title = sanitize_tag_string(v);
            } else if k.eq_ignore_ascii_case("ARTIST") {
                fields.artist = sanitize_tag_string(v);
            } else if k.eq_ignore_ascii_case("ALBUM") {
                fields.album = sanitize_tag_string(v);
            } else if k.eq_ignore_ascii_case("TRACKNUMBER") {
                fields.track_number = parse_track_number(v);
            } else if k.eq_ignore_ascii_case("DATE") || k.eq_ignore_ascii_case("YEAR") {
                fields.year = parse_year(v);
            }
        }
        pos = end;
    }
}

// ── 3. MP3 (ID3v2.2 / v2.3 / v2.4 + MPEG Audio Frame + Xing/Info + ID3v1) ────

fn decode_synchsafe_u32(b: [u8; 4]) -> Option<u32> {
    if (b[0] | b[1] | b[2] | b[3]) & 0x80 != 0 {
        return None;
    }
    Some(
        (u32::from(b[0]) << 21)
            | (u32::from(b[1]) << 14)
            | (u32::from(b[2]) << 7)
            | u32::from(b[3]),
    )
}

fn parse_mp3<R: Read + Seek>(r: &mut R, file_len: u64) -> io::Result<ParsedFields> {
    let mut fields = ParsedFields::default();
    let mut budget = MAX_TAG_READ_BYTES;
    let mut audio_start = 0u64;
    let mut has_id3v2 = false;

    // Check ID3v2 header
    let mut hdr = [0u8; 10];
    if file_len >= 10 && read_exact_bounded(r, &mut hdr, &mut budget)? && &hdr[0..3] == b"ID3" {
        let ver_major = hdr[3];
        let flags = hdr[5];
        if (2..=4).contains(&ver_major)
            && let Some(tag_size) = decode_synchsafe_u32([hdr[6], hdr[7], hdr[8], hdr[9]])
        {
            has_id3v2 = true;
            let tag_end = (10u64.saturating_add(u64::from(tag_size))).min(file_len);
            audio_start = tag_end;
            let mut pos = 10u64;

            // Skip optional ID3v2.3/v2.4 extended header
            if (flags & 0x40) != 0
                && ver_major >= 3
                && pos.checked_add(4).is_some_and(|e| e <= tag_end)
            {
                r.seek(SeekFrom::Start(pos))?;
                let mut ex = [0u8; 4];
                if read_exact_bounded(r, &mut ex, &mut budget)? {
                    let ext_sz = if ver_major == 4 {
                        decode_synchsafe_u32(ex).unwrap_or(0)
                    } else {
                        u32::from_be_bytes(ex).saturating_add(4)
                    };
                    pos = pos.saturating_add(u64::from(ext_sz)).min(tag_end);
                }
            }

            let tag_unsync = (flags & 0x80) != 0;
            parse_id3v2_frames(
                r,
                ver_major,
                tag_unsync,
                pos,
                tag_end,
                &mut budget,
                &mut fields,
            )?;
        }
    }

    // Fallback: trailing 128-byte ID3v1 tag when no ID3v2 text metadata was found
    let mut audio_end = file_len;
    let mut has_id3v1 = false;
    if file_len >= 128 {
        r.seek(SeekFrom::Start(file_len - 128))?;
        let mut tail = [0u8; 128];
        if read_exact_bounded(r, &mut tail, &mut budget)? && &tail[0..3] == b"TAG" {
            has_id3v1 = true;
            audio_end = file_len - 128;
            if !has_id3v2 || fields.title.is_none() {
                fields.title = fields
                    .title
                    .or_else(|| sanitize_tag_string(&decode_latin1_or_utf8(&tail[3..33])));
            }
            if !has_id3v2 || fields.artist.is_none() {
                fields.artist = fields
                    .artist
                    .or_else(|| sanitize_tag_string(&decode_latin1_or_utf8(&tail[33..63])));
            }
            if !has_id3v2 || fields.album.is_none() {
                fields.album = fields
                    .album
                    .or_else(|| sanitize_tag_string(&decode_latin1_or_utf8(&tail[63..93])));
            }
            if fields.year.is_none() {
                fields.year = parse_year(&decode_latin1_or_utf8(&tail[93..97]));
            }
            if fields.track_number.is_none() && tail[125] == 0 && tail[126] != 0 {
                fields.track_number = Some(u16::from(tail[126]));
            }
        }
    }

    // Scan first MPEG audio frame header (bounded <= 16 KiB) for sample rate, bitrate, VBR Xing
    if audio_start < audio_end {
        r.seek(SeekFrom::Start(audio_start))?;
        let scan_len = (audio_end - audio_start)
            .min(MAX_MP3_SYNC_SCAN_BYTES as u64)
            .min(budget as u64) as usize;
        if scan_len >= 4 {
            let mut scan = vec![0u8; scan_len];
            if read_exact_bounded(r, &mut scan, &mut budget)? {
                parse_mpeg_audio_props(&scan, audio_end.saturating_sub(audio_start), &mut fields);
            }
        }
    }

    if !has_id3v2 && !has_id3v1 && fields.sample_rate_hz == 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "not a valid MP3 stream (missing ID3 tag and MPEG audio sync)",
        ));
    }

    Ok(fields)
}

fn deunsync_id3(raw: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(raw.len());
    let mut i = 0usize;
    while i < raw.len() {
        out.push(raw[i]);
        if raw[i] == 0xFF && i + 1 < raw.len() && raw[i + 1] == 0x00 {
            i += 2;
        } else {
            i += 1;
        }
    }
    out
}

fn parse_id3v2_frames<R: Read + Seek>(
    r: &mut R,
    ver_major: u8,
    tag_unsync: bool,
    mut pos: u64,
    tag_end: u64,
    budget: &mut usize,
    fields: &mut ParsedFields,
) -> io::Result<()> {
    let hdr_size = if ver_major == 2 { 6u64 } else { 10u64 };

    for _ in 0..MAX_ID3_FRAMES {
        if pos.checked_add(hdr_size).is_none_or(|e| e > tag_end) {
            break;
        }
        r.seek(SeekFrom::Start(pos))?;
        let mut fhdr = [0u8; 10];
        if !read_exact_bounded(r, &mut fhdr[..hdr_size as usize], budget)? {
            break;
        }
        // Padding zeros mark end of ID3v2 frames
        if fhdr[0] == 0 {
            break;
        }

        let (frame_id, frame_size) = if ver_major == 2 {
            let id = &fhdr[0..3];
            let sz = u32::from_be_bytes([0, fhdr[3], fhdr[4], fhdr[5]]);
            (id, sz)
        } else {
            let id = &fhdr[0..4];
            let sz = if ver_major == 4 {
                match decode_synchsafe_u32([fhdr[4], fhdr[5], fhdr[6], fhdr[7]]) {
                    Some(v) => v,
                    None => break,
                }
            } else {
                u32::from_be_bytes([fhdr[4], fhdr[5], fhdr[6], fhdr[7]])
            };
            (id, sz)
        };

        let payload_start = pos + hdr_size;
        let Some(next_pos) = payload_start.checked_add(u64::from(frame_size)) else {
            break;
        };
        if next_pos > tag_end {
            break;
        }

        let is_target_text = matches!(
            frame_id,
            b"TIT2"
                | b"TPE1"
                | b"TALB"
                | b"TRCK"
                | b"TYER"
                | b"TDRC"
                | b"TT2"
                | b"TP1"
                | b"TAL"
                | b"TRK"
                | b"TYE"
        );

        let skip_encoded_frame = if ver_major == 3 {
            // Skip compressed (0x80) or encrypted (0x40) ID3v2.3 frames
            (fhdr[9] & 0xC0) != 0
        } else if ver_major == 4 {
            // Skip compressed (0x08) or encrypted (0x04) ID3v2.4 frames
            (fhdr[9] & 0x0C) != 0
        } else {
            false
        };
        let has_v24_dli = ver_major == 4 && (fhdr[9] & 0x01) != 0;
        let frame_unsync = tag_unsync || (ver_major == 4 && (fhdr[9] & 0x02) != 0);

        if is_target_text
            && !skip_encoded_frame
            && frame_size > 0
            && (frame_size as usize) <= MAX_SINGLE_TAG_FRAME_BYTES
        {
            let sz = frame_size as usize;
            if sz <= *budget {
                let mut fbuf = vec![0u8; sz];
                if read_exact_bounded(r, &mut fbuf, budget)? {
                    let clean_buf;
                    let payload: &[u8] = if frame_unsync {
                        clean_buf = deunsync_id3(&fbuf);
                        &clean_buf
                    } else {
                        &fbuf
                    };
                    let text_slice = if has_v24_dli && payload.len() > 4 {
                        &payload[4..]
                    } else {
                        payload
                    };
                    let decoded = decode_id3_text(text_slice);
                    match frame_id {
                        b"TIT2" | b"TT2" => fields.title = sanitize_tag_string(&decoded),
                        b"TPE1" | b"TP1" => fields.artist = sanitize_tag_string(&decoded),
                        b"TALB" | b"TAL" => fields.album = sanitize_tag_string(&decoded),
                        b"TRCK" | b"TRK" => fields.track_number = parse_track_number(&decoded),
                        b"TYER" | b"TDRC" | b"TYE" => fields.year = parse_year(&decoded),
                        _ => {}
                    }
                }
            }
        }
        // Binary frames (APIC album art, PRIV, GEOB) are skipped cleanly via next seek!
        pos = next_pos;
    }

    Ok(())
}

fn decode_latin1_or_utf8(bytes: &[u8]) -> String {
    let trimmed = match bytes.iter().position(|&b| b == 0) {
        Some(n) => &bytes[..n],
        None => bytes,
    };
    if let Ok(s) = std::str::from_utf8(trimmed) {
        s.to_owned()
    } else {
        trimmed.iter().map(|&b| char::from(b)).collect()
    }
}

fn decode_id3_text(raw: &[u8]) -> String {
    if raw.is_empty() {
        return String::new();
    }
    let enc = raw[0];
    let body = &raw[1..];
    match enc {
        0 => {
            // ISO-8859-1 (Latin-1)
            let end = body.iter().position(|&b| b == 0).unwrap_or(body.len());
            body[..end].iter().map(|&b| char::from(b)).collect()
        }
        1 => {
            // UTF-16 with BOM
            if body.len() < 2 {
                return String::new();
            }
            let (be, data) = match (body[0], body[1]) {
                (0xFE, 0xFF) => (true, &body[2..]),
                (0xFF, 0xFE) => (false, &body[2..]),
                _ => (false, body),
            };
            decode_utf16_bytes(data, be)
        }
        2 => {
            // UTF-16BE without BOM
            decode_utf16_bytes(body, true)
        }
        3 => {
            // UTF-8
            let end = body.iter().position(|&b| b == 0).unwrap_or(body.len());
            String::from_utf8_lossy(&body[..end]).into_owned()
        }
        _ => decode_latin1_or_utf8(body),
    }
}

fn decode_utf16_bytes(data: &[u8], big_endian: bool) -> String {
    let mut units = Vec::with_capacity(data.len() / 2);
    for pair in data.as_chunks::<2>().0 {
        let u = if big_endian {
            u16::from_be_bytes([pair[0], pair[1]])
        } else {
            u16::from_le_bytes([pair[0], pair[1]])
        };
        if u == 0 {
            break;
        }
        units.push(u);
    }
    String::from_utf16_lossy(&units)
}

fn parse_mpeg_audio_props(scan: &[u8], audio_bytes: u64, fields: &mut ParsedFields) {
    const MPEG1_L3_BITRATES: [u32; 16] = [
        0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0,
    ];
    const MPEG2_L3_BITRATES: [u32; 16] = [
        0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0,
    ];
    const MPEG1_SR: [u32; 4] = [44_100, 48_000, 32_000, 0];
    const MPEG2_SR: [u32; 4] = [22_050, 24_000, 16_000, 0];
    const MPEG25_SR: [u32; 4] = [11_025, 12_000, 8_000, 0];

    for i in 0..scan.len().saturating_sub(3) {
        if scan[i] != 0xFF || (scan[i + 1] & 0xE0) != 0xE0 {
            continue;
        }
        let ver_bits = (scan[i + 1] >> 3) & 0x03;
        let layer_bits = (scan[i + 1] >> 1) & 0x03;
        let br_idx = ((scan[i + 2] >> 4) & 0x0F) as usize;
        let sr_idx = ((scan[i + 2] >> 2) & 0x03) as usize;
        let chan_mode = (scan[i + 3] >> 6) & 0x03;

        // Require Layer III (0b01) and valid MPEG version (!= 0b01)
        if ver_bits == 1 || layer_bits != 1 {
            continue;
        }
        let sr = match ver_bits {
            3 => MPEG1_SR[sr_idx],
            2 => MPEG2_SR[sr_idx],
            0 => MPEG25_SR[sr_idx],
            _ => 0,
        };
        let bitrate_kbps = if ver_bits == 3 {
            MPEG1_L3_BITRATES[br_idx]
        } else {
            MPEG2_L3_BITRATES[br_idx]
        };
        if sr == 0 || bitrate_kbps == 0 {
            continue;
        }

        let channels = if chan_mode == 3 { 1 } else { 2 };
        let samples_per_frame = if ver_bits == 3 { 1152u64 } else { 576u64 };

        fields.sample_rate_hz = sr;
        fields.channels = channels;
        fields.bits_per_sample = 16;
        fields.bitrate_kbps = Some(bitrate_kbps);

        // Check for Xing / Info VBR frame count header inside this first frame
        let side_info_len = match (ver_bits == 3, channels == 1) {
            (true, true) => 17usize,
            (true, false) => 32usize,
            (false, true) => 9usize,
            (false, false) => 17usize,
        };
        let xing_off = i + 4 + side_info_len;
        if xing_off + 12 <= scan.len()
            && (&scan[xing_off..xing_off + 4] == b"Xing"
                || &scan[xing_off..xing_off + 4] == b"Info")
        {
            let xflags = u32::from_be_bytes([
                scan[xing_off + 4],
                scan[xing_off + 5],
                scan[xing_off + 6],
                scan[xing_off + 7],
            ]);
            if (xflags & 0x01) != 0 {
                let total_frames = u32::from_be_bytes([
                    scan[xing_off + 8],
                    scan[xing_off + 9],
                    scan[xing_off + 10],
                    scan[xing_off + 11],
                ]);
                if total_frames > 0 {
                    let total_samples = u128::from(total_frames) * u128::from(samples_per_frame);
                    fields.duration_ms =
                        ((total_samples * 1000) / u128::from(sr)).min(u128::from(u64::MAX)) as u64;
                    if fields.duration_ms > 0 {
                        let kbps = ((u128::from(audio_bytes) * 8) / u128::from(fields.duration_ms))
                            .min(u128::from(u32::MAX)) as u32;
                        if kbps > 0 {
                            fields.bitrate_kbps = Some(kbps);
                        }
                    }
                    return;
                }
            }
        }

        // CBR duration fallback: (audio_bytes * 8) / bitrate_kbps (in milliseconds)
        fields.duration_ms = ((u128::from(audio_bytes) * 8) / u128::from(bitrate_kbps))
            .min(u128::from(u64::MAX)) as u64;
        return;
    }
}
