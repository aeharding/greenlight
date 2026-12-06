//! Media subsystem: USB ALSA audio playback & FM radio tuner table.

use std::sync::{Mutex, OnceLock};
use std::time::Instant;

static CACHED_USB_TRACKS: OnceLock<Mutex<Vec<(String, String)>>> = OnceLock::new();

fn usb_track_cache() -> &'static Mutex<Vec<(String, String)>> {
    CACHED_USB_TRACKS.get_or_init(|| Mutex::new(Vec::new()))
}

/// Scan mounted USB music directories off the 60 Hz compositor thread and refresh the
/// in-memory track path cache so compositor play/select actions never perform disk I/O (P1-3).
pub fn refresh_usb_music_cache() -> Vec<(String, String)> {
    let tracks = scan_usb_music();
    if let Ok(mut guard) = usb_track_cache().lock() {
        *guard = tracks.clone();
    }
    tracks
}

/// Read the cached USB audio file path for `idx` in O(1) without touching the filesystem (P1-3).
pub fn cached_usb_track_path(idx: usize) -> Option<String> {
    usb_track_cache()
        .try_lock()
        .ok()
        .and_then(|g| g.get(idx).map(|(_, path)| path.clone()))
}

pub const FM_PRESETS: &[u32] = &[88700, 89900, 91700, 94100, 101500, 105500];

pub fn lookup_fm_station(khz: u32) -> &'static str {
    match khz {
        88700 => "WERN · Wisconsin Public Radio",
        89900 => "WORT · Community Radio Madison",
        91700 => "WSUM · UW-Madison Student Radio",
        94100 => "WJJO · Solid Rock 94.1",
        96300 => "WMAD · Star Country",
        101500 => "WIBA-FM · Classic Rock",
        105500 => "WMMM · Triple M Madison",
        _ => "FM Stereo · Open Car HAL Tuner",
    }
}

pub fn scan_usb_music() -> Vec<(String, String)> {
    let mut tracks = Vec::new();
    for dir in ["/mnt/usb", "/media/usb", "/tmp/usb-music"] {
        if let Ok(rd) = std::fs::read_dir(dir) {
            for entry in rd.flatten() {
                if let Some(name) = entry.file_name().to_str() {
                    let up = name.to_ascii_uppercase();
                    if up.ends_with(".FLAC")
                        || up.ends_with(".MP3")
                        || up.ends_with(".WAV")
                        || up.ends_with(".M4A")
                    {
                        let full = entry.path().to_string_lossy().into_owned();
                        tracks.push((name.to_string(), full));
                    }
                }
            }
        }
    }
    tracks.sort_by(|a, b| a.0.cmp(&b.0));
    tracks
}

pub struct UsbAudioPlayer {
    child: Option<std::process::Child>,
    started: Option<Instant>,
    duration_s: f32,
    current_path: Option<String>,
}

impl UsbAudioPlayer {
    pub fn new() -> Self {
        Self {
            child: None,
            started: None,
            duration_s: 30.0,
            current_path: None,
        }
    }

    pub fn is_playing(&self) -> bool {
        self.child.is_some()
    }

    /// Return the currently playing file path in O(1) without filesystem I/O (P1-3).
    pub fn current_path(&self) -> Option<&str> {
        if self.child.is_some() {
            self.current_path.as_deref()
        } else {
            None
        }
    }

    pub fn stop(&mut self) {
        if let Some(mut c) = self.child.take() {
            let _ = c.kill();
            let _ = c.wait();
        }
        self.started = None;
        self.current_path = None;
    }

    fn wav_duration_secs(path: &str) -> f32 {
        let Ok(meta) = std::fs::metadata(path) else {
            return 30.0;
        };
        let len = meta.len();
        if let Ok(mut f) = std::fs::File::open(path) {
            use std::io::Read;
            let mut hdr = [0u8; 44];
            if f.read_exact(&mut hdr).is_ok() && &hdr[0..4] == b"RIFF" {
                let byte_rate = u32::from_le_bytes([hdr[28], hdr[29], hdr[30], hdr[31]]);
                if byte_rate > 0 && len > 44 {
                    return ((len - 44) as f32 / byte_rate as f32).max(1.0);
                }
            }
        }
        ((len as f32) / 192_000.0).max(1.0)
    }

    pub fn play(&mut self, path: &str) {
        self.stop();
        let dur = Self::wav_duration_secs(path);
        let child = std::process::Command::new("/usr/bin/aplay")
            .args(["-q", "-D", "hw:0,0", path])
            .spawn()
            .or_else(|_| std::process::Command::new("aplay").args(["-q", path]).spawn())
            .ok();
        if let Some(c) = child {
            println!("GREENLIGHT_AUDIO_PLAY: {path} ({dur:.1}s)");
            self.child = Some(c);
            self.started = Some(Instant::now());
            self.duration_s = dur;
            self.current_path = Some(path.to_string());
        } else {
            eprintln!("GREENLIGHT_AUDIO_ERR: failed to spawn aplay for {path}");
        }
    }

    pub fn poll(&mut self) -> (bool, f32) {
        if let Some(ref mut c) = self.child {
            if let Ok(Some(_)) = c.try_wait() {
                self.child = None;
                self.started = None;
                self.current_path = None;
                return (false, 0.0);
            }
            let prog = self
                .started
                .map(|t| (t.elapsed().as_secs_f32() / self.duration_s).clamp(0.0, 1.0))
                .unwrap_or(0.0);
            return (true, prog);
        }
        (false, 0.0)
    }
}

impl Drop for UsbAudioPlayer {
    fn drop(&mut self) {
        self.stop();
    }
}
