use greenlight_media::{
    AlsaConfig, AlsaPipeSink, AudioFormat, AudioOutSink, BuiltinWavDecoder, MAX_TAG_STRING_BYTES,
    MediaError, MediaFocusState, MockAudioSink, OpenRejectReason, PcmSource, PcmSourceFactory,
    PlaybackController, PlaybackState, PumpOutcome, RepeatMode, ResamplingPcmStage, RmsConfig,
    ScannerConfig, SilkRmsAnalyzer, StaticPcmSource, TARGET_CHANNELS, TARGET_SAMPLE_RATE_HZ,
    TrackMetadata, UsbMountWatcher, WavPcmSource, apply_duck_db_in_place,
    is_forbidden_internal_device, is_safe_removable_usb_mount, open_file_nofollow_regular,
    parse_metadata_from_reader, parse_proc_mounts, sanitize_tag_string, scan_mount_root,
};
use mzd_protocol::{AudioStream, HalCommand};
use std::fs;
use std::io::{self, Cursor};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

static TMP_COUNTER: AtomicUsize = AtomicUsize::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(label: &str) -> Self {
        let id = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "greenlight_media_test_{label}_{}_{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

// ── Binary Audio Fixture Builders ────────────────────────────────────────────

fn build_wav_pcm16_with_info(
    sample_rate: u32,
    channels: u16,
    samples: &[i16],
    info_tags: &[(&[u8; 4], &str)],
) -> Vec<u8> {
    let block_align = channels * 2;
    let byte_rate = sample_rate * u32::from(block_align);
    let data_bytes = (samples.len() * 2) as u32;

    let mut body = Vec::new();
    // fmt chunk
    body.extend_from_slice(b"fmt ");
    body.extend_from_slice(&16u32.to_le_bytes());
    body.extend_from_slice(&1u16.to_le_bytes()); // PCM
    body.extend_from_slice(&channels.to_le_bytes());
    body.extend_from_slice(&sample_rate.to_le_bytes());
    body.extend_from_slice(&byte_rate.to_le_bytes());
    body.extend_from_slice(&block_align.to_le_bytes());
    body.extend_from_slice(&16u16.to_le_bytes());

    // Optional LIST/INFO chunk (including odd-length subchunks to test RIFF word padding)
    if !info_tags.is_empty() {
        let mut info = Vec::from(&b"INFO"[..]);
        for (tag_id, val) in info_tags {
            let mut raw = val.as_bytes().to_vec();
            raw.push(0); // NUL-terminated RIFF INFO value
            info.extend_from_slice(*tag_id);
            info.extend_from_slice(&(raw.len() as u32).to_le_bytes());
            info.extend_from_slice(&raw);
            if raw.len() % 2 == 1 {
                info.push(0);
            }
        }
        body.extend_from_slice(b"LIST");
        body.extend_from_slice(&(info.len() as u32).to_le_bytes());
        body.extend_from_slice(&info);
        if info.len() % 2 == 1 {
            body.push(0);
        }
    }

    // data chunk
    body.extend_from_slice(b"data");
    body.extend_from_slice(&data_bytes.to_le_bytes());
    for &s in samples {
        body.extend_from_slice(&s.to_le_bytes());
    }

    let mut wav = Vec::with_capacity(12 + body.len());
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&((4 + body.len()) as u32).to_le_bytes());
    wav.extend_from_slice(b"WAVE");
    wav.extend_from_slice(&body);
    wav
}

fn build_sine_samples(sample_rate: u32, channels: u16, duration_ms: u64, amp: f64) -> Vec<i16> {
    let frames = ((u128::from(duration_ms) * u128::from(sample_rate)) / 1000) as usize;
    let mut out = Vec::with_capacity(frames * usize::from(channels));
    for i in 0..frames {
        let t = (i as f64) / f64::from(sample_rate);
        let s = (std::f64::consts::TAU * 440.0 * t).sin() * amp * 32767.0;
        let val = s.round().clamp(-32768.0, 32767.0) as i16;
        for _ in 0..channels {
            out.push(val);
        }
    }
    out
}

fn build_wav_custom(
    fmt_tag: u16,
    sample_rate: u32,
    channels: u16,
    bits_per_sample: u16,
    extensible_subformat: Option<u16>,
    raw_data: &[u8],
) -> Vec<u8> {
    let block_align = channels * (bits_per_sample / 8);
    let byte_rate = sample_rate * u32::from(block_align);

    let mut fmt_payload = Vec::new();
    fmt_payload.extend_from_slice(&fmt_tag.to_le_bytes());
    fmt_payload.extend_from_slice(&channels.to_le_bytes());
    fmt_payload.extend_from_slice(&sample_rate.to_le_bytes());
    fmt_payload.extend_from_slice(&byte_rate.to_le_bytes());
    fmt_payload.extend_from_slice(&block_align.to_le_bytes());
    fmt_payload.extend_from_slice(&bits_per_sample.to_le_bytes());

    if let Some(sub) = extensible_subformat {
        fmt_payload.extend_from_slice(&22u16.to_le_bytes()); // cbSize
        fmt_payload.extend_from_slice(&bits_per_sample.to_le_bytes()); // validBits
        fmt_payload.extend_from_slice(&3u32.to_le_bytes()); // channelMask
        // KSDATAFORMAT_SUBTYPE_PCM / IEEE_FLOAT canonical 16-byte GUID
        let mut guid = [
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38,
            0x9B, 0x71,
        ];
        guid[0..2].copy_from_slice(&sub.to_le_bytes());
        fmt_payload.extend_from_slice(&guid);
    }

    let mut body = Vec::new();
    body.extend_from_slice(b"fmt ");
    body.extend_from_slice(&(fmt_payload.len() as u32).to_le_bytes());
    body.extend_from_slice(&fmt_payload);
    body.extend_from_slice(b"data");
    body.extend_from_slice(&(raw_data.len() as u32).to_le_bytes());
    body.extend_from_slice(raw_data);

    let mut wav = Vec::new();
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&((4 + body.len()) as u32).to_le_bytes());
    wav.extend_from_slice(b"WAVE");
    wav.extend_from_slice(&body);
    wav
}

fn build_flac_fixture(
    sample_rate: u32,
    channels: u8,
    bits_per_sample: u8,
    total_samples: u64,
    picture_skip_bytes: usize,
    comments: &[&str],
) -> Vec<u8> {
    let mut out = Vec::from(&b"fLaC"[..]);

    // Block 0: STREAMINFO (34 bytes, not last)
    let mut si = [0u8; 34];
    si[10] = ((sample_rate >> 12) & 0xFF) as u8;
    si[11] = ((sample_rate >> 4) & 0xFF) as u8;
    let ch_enc = (channels - 1) & 0x07;
    let bps_enc = (bits_per_sample - 1) & 0x1F;
    si[12] = (((sample_rate & 0x0F) as u8) << 4) | (ch_enc << 1) | ((bps_enc >> 4) & 0x01);
    si[13] = ((bps_enc & 0x0F) << 4) | (((total_samples >> 32) & 0x0F) as u8);
    si[14] = ((total_samples >> 24) & 0xFF) as u8;
    si[15] = ((total_samples >> 16) & 0xFF) as u8;
    si[16] = ((total_samples >> 8) & 0xFF) as u8;
    si[17] = (total_samples & 0xFF) as u8;

    out.push(0x00); // not-last, type 0 = STREAMINFO
    out.extend_from_slice(&[0, 0, 34]);
    out.extend_from_slice(&si);

    // Optional oversized PICTURE block (type 6) to prove skip-via-seek without budget exhaustion
    if picture_skip_bytes > 0 {
        let len = picture_skip_bytes as u32;
        out.push(0x06); // not-last, type 6 = PICTURE
        out.extend_from_slice(&[
            ((len >> 16) & 0xFF) as u8,
            ((len >> 8) & 0xFF) as u8,
            (len & 0xFF) as u8,
        ]);
        out.resize(out.len() + picture_skip_bytes, 0xAA);
    }

    // Block 4: VORBIS_COMMENT (last block)
    let mut vc = Vec::new();
    let vendor = b"greenlight-test";
    vc.extend_from_slice(&(vendor.len() as u32).to_le_bytes());
    vc.extend_from_slice(vendor);
    vc.extend_from_slice(&(comments.len() as u32).to_le_bytes());
    for c in comments {
        vc.extend_from_slice(&(c.len() as u32).to_le_bytes());
        vc.extend_from_slice(c.as_bytes());
    }
    let vlen = vc.len() as u32;
    out.push(0x84); // is_last | type 4 = VORBIS_COMMENT
    out.extend_from_slice(&[
        ((vlen >> 16) & 0xFF) as u8,
        ((vlen >> 8) & 0xFF) as u8,
        (vlen & 0xFF) as u8,
    ]);
    out.extend_from_slice(&vc);

    // Trailing dummy audio payload
    out.extend_from_slice(&[0xFF, 0xF8, 0x00, 0x00]);
    out
}

fn encode_synchsafe(val: u32) -> [u8; 4] {
    [
        ((val >> 21) & 0x7F) as u8,
        ((val >> 14) & 0x7F) as u8,
        ((val >> 7) & 0x7F) as u8,
        (val & 0x7F) as u8,
    ]
}

fn build_mpeg1_l3_frame_44k_128k_with_xing(total_vbr_frames: Option<u32>) -> Vec<u8> {
    // MPEG-1 (ver=3), Layer III (layer=1), no CRC (1) -> byte1 = 0xFB
    // 128 kbps (br_idx=9), 44100 Hz (sr_idx=0), no pad -> byte2 = 0x90
    // Stereo (chan_mode=0) -> byte3 = 0x00
    let mut frame = vec![0u8; 417];
    frame[0] = 0xFF;
    frame[1] = 0xFB;
    frame[2] = 0x90;
    frame[3] = 0x00;

    if let Some(total) = total_vbr_frames {
        // MPEG-1 stereo side info length = 32 bytes -> Xing offset = 4 + 32 = 36
        frame[36..40].copy_from_slice(b"Xing");
        frame[40..44].copy_from_slice(&1u32.to_be_bytes()); // frames flag
        frame[44..48].copy_from_slice(&total.to_be_bytes());
    }
    frame
}

// ── 1. Zero-Brick /proc/mounts & Mount Watcher Tests ─────────────────────────

#[test]
fn test_proc_mounts_and_zero_brick_policy() {
    let sample_proc_mounts = "\
/dev/root / ext4 ro,relatime 0 0
proc /proc proc rw,nosuid,nodev,noexec 0 0
sysfs /sys sysfs rw,nosuid,nodev,noexec 0 0
/dev/mtdblock0 /mnt/usb jffs2 rw 0 0
/dev/mmcblk0p1 /mnt/usb ext4 rw 0 0
/dev/ubi0_0 /media/flash ubifs rw 0 0
/dev/loop0 /mnt/usb squashfs ro 0 0
/dev/dm-0 /mnt/usb ext4 rw 0 0
/dev/nvme0n1p1 /mnt/usb vfat rw 0 0
/dev/sda1 / vfat rw 0 0
/dev/sda1 /boot vfat rw 0 0
/dev/sda1 /mnt/usb_evil vfat rw 0 0
/dev/sda1 /mnt/usb/../etc vfat rw 0 0
/dev/sda1 /mnt/usb squashfs ro 0 0
/dev/sda0 /mnt/usb vfat rw 0 0
/dev/sda1 /mnt/usb vfat ro,utf8 0 0
/dev/sdb2 /media/road\\040trip exfat rw,nosuid,nodev 0 0
/dev/sdc1 /run/media/root/FLAC ext4 ro 0 0
";

    let entries = parse_proc_mounts(sample_proc_mounts);
    assert_eq!(entries.len(), 18);

    // Internal flash rejection checks
    for bad in [
        "/dev/mtd0",
        "/dev/mtdblock3",
        "/dev/mmcblk0p1",
        "/dev/ubi0_1",
        "/dev/loop0",
        "/dev/dm-1",
        "/dev/nvme0n1p1",
    ] {
        assert!(is_forbidden_internal_device(bad), "must forbid {bad}");
    }
    assert!(!is_forbidden_internal_device("/dev/sda1"));

    let cfg = ScannerConfig::mazda_default();
    let allowed: Vec<_> = entries
        .iter()
        .filter(|e| is_safe_removable_usb_mount(e, &cfg))
        .collect();

    assert_eq!(allowed.len(), 3);
    assert_eq!(allowed[0].device, "/dev/sda1");
    assert_eq!(allowed[0].mount_point, Path::new("/mnt/usb"));
    assert!(allowed[0].read_only);
    assert_eq!(allowed[1].device, "/dev/sdb2");
    assert_eq!(allowed[1].mount_point, Path::new("/media/road trip"));
    assert_eq!(allowed[2].device, "/dev/sdc1");
    assert_eq!(allowed[2].mount_point, Path::new("/run/media/root/FLAC"));

    // Stateful UsbMountWatcher mount -> device swap -> unmount lifecycle
    let mut watcher = UsbMountWatcher::new(cfg);
    let d1 = watcher.reconcile_proc_mounts(sample_proc_mounts);
    assert_eq!(d1.mounted.len(), 3);
    assert!(d1.unmounted.is_empty());
    assert_eq!(d1.active.len(), 3);

    // Swap /mnt/usb to /dev/sdd1 and unplug /run/media/root/FLAC
    let next_mounts = "\
/dev/sdd1 /mnt/usb exfat ro 0 0
/dev/sdb2 /media/road\\040trip exfat rw,nosuid,nodev 0 0
";
    let d2 = watcher.reconcile_proc_mounts(next_mounts);
    assert_eq!(d2.unmounted.len(), 2);
    assert_eq!(d2.mounted.len(), 1);
    assert_eq!(d2.mounted[0].device, "/dev/sdd1");
    assert_eq!(d2.active.len(), 2);
}

// ── 2. Real Filesystem Scanner Security, Symlinks, FIFO & Bounds ─────────────

#[test]
fn test_scanner_symlinks_dotfiles_fifo_bounds_and_sorting() {
    let tmp = TempDir::new("scanner");
    let usb_root = tmp.path().join("usb_stick");
    let outside = tmp.path().join("outside_secret");
    fs::create_dir_all(usb_root.join("AlbumB")).unwrap();
    fs::create_dir_all(usb_root.join("deep/a/b/c")).unwrap();
    fs::create_dir_all(usb_root.join(".Spotlight-V100")).unwrap();
    fs::create_dir_all(usb_root.join("System Volume Information")).unwrap();
    fs::create_dir_all(&outside).unwrap();

    // Production Mazda config MUST refuse arbitrary host temp paths!
    let prod_err = scan_mount_root(&usb_root, &ScannerConfig::mazda_default()).unwrap_err();
    assert_eq!(prod_err.kind(), io::ErrorKind::PermissionDenied);

    // Reject '..' traversal
    let trav = usb_root.join("..").join("usb_stick");
    let trav_err = scan_mount_root(&trav, &ScannerConfig::for_test_root(&usb_root)).unwrap_err();
    assert_eq!(trav_err.kind(), io::ErrorKind::InvalidInput);

    // Write valid WAV, FLAC, and corrupt MP3
    let wav_bytes = build_wav_pcm16_with_info(
        48_000,
        2,
        &build_sine_samples(48_000, 2, 100, 0.5),
        &[
            (b"INAM", "Zeta Drive"),
            (b"IART", "Mazda"),
            (b"IPRD", "Night"),
            (b"ITRK", "2"),
        ],
    );
    let flac_bytes = build_flac_fixture(
        96_000,
        2,
        24,
        96_000 * 10,
        0,
        &[
            "TITLE=Alpha Dawn",
            "ARTIST=Kodo",
            "ALBUM=Night",
            "TRACKNUMBER=1/8",
            "DATE=2026",
        ],
    );

    fs::write(usb_root.join("AlbumB/02_zeta.wav"), &wav_bytes).unwrap();
    fs::write(usb_root.join("01_alpha.flac"), &flac_bytes).unwrap();
    fs::write(usb_root.join("corrupt.mp3"), b"not an mp3 at all").unwrap();
    fs::write(usb_root.join("notes.txt"), b"ignored text").unwrap();
    // macOS AppleDouble & OS junk must be ignored completely
    fs::write(usb_root.join("._01_alpha.flac"), &flac_bytes).unwrap();
    fs::write(usb_root.join(".Spotlight-V100/hidden.wav"), &wav_bytes).unwrap();
    fs::write(
        usb_root.join("System Volume Information/junk.wav"),
        &wav_bytes,
    )
    .unwrap();
    // Deep track beyond max_depth = 2
    fs::write(usb_root.join("deep/a/b/c/too_deep.wav"), &wav_bytes).unwrap();
    // External file targeted by symlink escape
    let secret_wav = outside.join("secret.wav");
    fs::write(&secret_wav, &wav_bytes).unwrap();

    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        symlink(&secret_wav, usb_root.join("escape.wav")).unwrap();
        symlink(&usb_root, usb_root.join("loop_dir")).unwrap();

        // Create a live FIFO named `trap.wav` to verify O_NONBLOCK + fstat never hangs!
        let fifo_path = usb_root.join("trap.wav");
        let c_fifo = std::ffi::CString::new(fifo_path.to_str().unwrap()).unwrap();
        let rc = unsafe { libc::mkfifo(c_fifo.as_ptr(), 0o600) };
        assert_eq!(rc, 0, "mkfifo should succeed");

        // Direct open_file_nofollow_regular checks
        assert_eq!(
            open_file_nofollow_regular(&usb_root.join("escape.wav"), None, 1024 * 1024)
                .unwrap()
                .unwrap_err(),
            OpenRejectReason::Symlink
        );
        assert_eq!(
            open_file_nofollow_regular(&fifo_path, None, 1024 * 1024)
                .unwrap()
                .unwrap_err(),
            OpenRejectReason::NonRegular
        );

        // Intermediate symlink beneath an allowed mount prefix must be refused by scan_mount_root
        let outside_sub = outside.join("nested");
        fs::create_dir_all(&outside_sub).unwrap();
        symlink(&outside, usb_root.join("escape_dir")).unwrap();
        let intermediate_err = scan_mount_root(
            &usb_root.join("escape_dir/nested"),
            &ScannerConfig::for_test_root(&usb_root),
        )
        .unwrap_err();
        assert_eq!(intermediate_err.kind(), io::ErrorKind::PermissionDenied);
    }

    let mut cfg = ScannerConfig::for_test_root(&usb_root);
    cfg.max_depth = 2;
    let report = scan_mount_root(&usb_root, &cfg).expect("scan usb root");

    assert_eq!(report.tracks.len(), 2);
    // Deterministic sorting: same album "Night", Track 1 before Track 2
    assert_eq!(report.tracks[0].title, "Alpha Dawn");
    assert_eq!(report.tracks[0].format, AudioFormat::Flac);
    assert_eq!(report.tracks[0].format_badge, "24-BIT · FLAC");
    assert_eq!(report.tracks[1].title, "Zeta Drive");
    assert_eq!(report.tracks[1].format, AudioFormat::Wav);
    assert_eq!(report.tracks[1].format_badge, "16-BIT · WAV");

    assert!(report.truncated, "deep/a/b/c exceeds max_depth=2");
    assert_eq!(report.parse_errors, 1, "corrupt.mp3 counted cleanly");
    #[cfg(unix)]
    {
        assert!(report.skipped_symlinks >= 2);
        assert!(report.skipped_non_regular >= 1);
    }

    // Verify BuiltinWavDecoder::default() (production config) rejects host temp paths (P0-4)
    let prod_dec = BuiltinWavDecoder::default();
    let out_of_prefix_err = prod_dec
        .open(&report.tracks[1])
        .err()
        .expect("production BuiltinWavDecoder must reject host temp path");
    assert_eq!(out_of_prefix_err.kind(), io::ErrorKind::PermissionDenied);

    // Verify BuiltinWavDecoder::with_config returns Unsupported cleanly for FLAC metadata tracks
    let dec = BuiltinWavDecoder::with_config(ScannerConfig::for_test_root(&usb_root));
    let flac_err = dec
        .open(&report.tracks[0])
        .err()
        .expect("FLAC decode should be Unsupported");
    assert_eq!(flac_err.kind(), io::ErrorKind::Unsupported);

    // Verify BuiltinWavDecoder also blocks BOTH leaf symlinks and intermediate-dir symlinks (P0-4)
    #[cfg(unix)]
    {
        let mut sym_track = report.tracks[1].clone();
        sym_track.path = usb_root.join("escape.wav");
        let sym_err = dec
            .open(&sym_track)
            .err()
            .expect("leaf symlink WAV must fail");
        assert_eq!(sym_err.kind(), io::ErrorKind::PermissionDenied);

        let mut inter_track = report.tracks[1].clone();
        inter_track.path = usb_root.join("escape_dir/secret.wav");
        let inter_err = dec
            .open(&inter_track)
            .err()
            .expect("intermediate-dir symlink WAV must fail");
        assert_eq!(inter_err.kind(), io::ErrorKind::PermissionDenied);
    }

    // Verify P1-1 require_distinct_mount_dev rejects a non-mounted host directory sharing parent st_dev
    #[cfg(unix)]
    {
        let mut distinct_cfg = ScannerConfig::for_test_root(&usb_root);
        distinct_cfg.require_distinct_mount_dev = true;
        let distinct_err = scan_mount_root(&usb_root, &distinct_cfg).unwrap_err();
        assert_eq!(distinct_err.kind(), io::ErrorKind::PermissionDenied);
    }

    // Verify P2-3: 0-byte audio file reports OpenRejectReason::Empty & skipped_empty
    let empty_wav = usb_root.join("zero.wav");
    fs::write(&empty_wav, b"").unwrap();
    assert_eq!(
        open_file_nofollow_regular(&empty_wav, None, 1024 * 1024)
            .unwrap()
            .unwrap_err(),
        OpenRejectReason::Empty
    );
    let report_with_empty = scan_mount_root(&usb_root, &cfg).unwrap();
    assert_eq!(report_with_empty.skipped_empty, 1);
    assert_eq!(report_with_empty.skipped_oversized, 0);

    // Verify max_tracks hard cap truncates cleanly
    let mut capped_cfg = ScannerConfig::for_test_root(&usb_root);
    capped_cfg.max_tracks = 1;
    let capped = scan_mount_root(&usb_root, &capped_cfg).unwrap();
    assert_eq!(capped.tracks.len(), 1);
    assert!(capped.truncated);
}

// ── 3. Metadata Parser Tests (WAV, FLAC, MP3 ID3v2.2/2.3/2.4 + VBR + ID3v1) ──

#[test]
fn test_wav_metadata_riff_info_and_sanitization() {
    let long_title = format!("Kodo\x07\x1b[31m {}", "é".repeat(100));
    let wav = build_wav_pcm16_with_info(
        44_100,
        2,
        &build_sine_samples(44_100, 2, 2_000, 0.25),
        &[
            (b"INAM", &long_title),
            (b"IART", "Hiroshima\nSound"),
            (b"IPRD", "Soul Red"),
            (b"ICRD", "2026-04-12"),
            (b"ITRK", "3/12"),
        ],
    );
    let mut cur = Cursor::new(wav.as_slice());
    let meta = parse_metadata_from_reader(
        &mut cur,
        Path::new("/mnt/usb/03_song.wav"),
        wav.len() as u64,
    )
    .expect("parse wav");

    assert!(meta.title.len() <= MAX_TAG_STRING_BYTES);
    assert!(!meta.title.chars().any(char::is_control));
    assert_eq!(meta.artist, "HiroshimaSound");
    assert_eq!(meta.album, "Soul Red");
    assert_eq!(meta.year, Some(2026));
    assert_eq!(meta.track_number, Some(3));
    assert_eq!(meta.sample_rate_hz, 44_100);
    assert_eq!(meta.channels, 2);
    assert_eq!(meta.bits_per_sample, 16);
    assert_eq!(meta.duration_ms, 2_000);
    assert_eq!(meta.format_badge, "16-BIT · WAV");

    // Fallback to filename stem when LIST/INFO is absent
    let plain = build_wav_pcm16_with_info(48_000, 2, &[0; 192], &[]);
    let mut cur2 = Cursor::new(plain.as_slice());
    let meta2 = parse_metadata_from_reader(
        &mut cur2,
        Path::new("/mnt/usb/Highway_Cruise.WAV"),
        plain.len() as u64,
    )
    .expect("parse plain wav");
    assert_eq!(meta2.title, "Highway_Cruise");
    assert_eq!(meta2.artist, "Unknown Artist");
    assert_eq!(meta2.album, "Unknown Album");

    // Control-only string sanitizes to None
    assert_eq!(sanitize_tag_string("\x01\x02\r\n   "), None);
}

#[test]
fn test_flac_metadata_skips_oversized_picture_block() {
    // Embed a 512 KiB PICTURE block (> MAX_TAG_READ_BYTES = 256 KiB) BEFORE VORBIS_COMMENT
    // to prove the parser skips album art via seek without exhausting its read budget!
    let flac = build_flac_fixture(
        96_000,
        2,
        24,
        96_000 * 185, // 185 s
        512 * 1024,
        &[
            "TITLE=Skyactiv Nocturne",
            "ARTIST=Ginzan Quartet",
            "ALBUM=Obsidian",
            "TRACKNUMBER=07/10",
            "DATE=2025-11-01",
        ],
    );

    let mut cur = Cursor::new(flac.as_slice());
    let meta = parse_metadata_from_reader(
        &mut cur,
        Path::new("/mnt/usb/nocturne.flac"),
        flac.len() as u64,
    )
    .expect("parse flac");

    assert_eq!(meta.title, "Skyactiv Nocturne");
    assert_eq!(meta.artist, "Ginzan Quartet");
    assert_eq!(meta.album, "Obsidian");
    assert_eq!(meta.track_number, Some(7));
    assert_eq!(meta.year, Some(2025));
    assert_eq!(meta.sample_rate_hz, 96_000);
    assert_eq!(meta.channels, 2);
    assert_eq!(meta.bits_per_sample, 24);
    assert_eq!(meta.duration_ms, 185_000);
    assert_eq!(meta.format_badge, "24-BIT · FLAC");
}

#[test]
fn test_mp3_id3v23_utf16_id3v24_utf8_v22_xing_and_id3v1() {
    // 1) ID3v2.3: UTF-16LE BOM TIT2 + giant 300 KiB APIC skipped via seek + Latin-1 TPE1 + Xing VBR
    let mut frames_v23 = Vec::new();
    // TIT2 (UTF-16LE with BOM)
    let mut tit2 = vec![1u8, 0xFF, 0xFE];
    for u in "Midnight Run".encode_utf16() {
        tit2.extend_from_slice(&u.to_le_bytes());
    }
    frames_v23.extend_from_slice(b"TIT2");
    frames_v23.extend_from_slice(&(tit2.len() as u32).to_be_bytes());
    frames_v23.extend_from_slice(&[0, 0]);
    frames_v23.extend_from_slice(&tit2);

    // Huge 300 KiB APIC frame (> MAX_TAG_READ_BYTES)
    let apic_len = 300 * 1024u32;
    frames_v23.extend_from_slice(b"APIC");
    frames_v23.extend_from_slice(&apic_len.to_be_bytes());
    frames_v23.extend_from_slice(&[0, 0]);
    frames_v23.resize(frames_v23.len() + apic_len as usize, 0x55);

    // TPE1 (Latin-1) placed AFTER the 300 KiB APIC to verify seek-skip preserved read budget!
    let tpe1 = b"\x00Tokyo Drift";
    frames_v23.extend_from_slice(b"TPE1");
    frames_v23.extend_from_slice(&(tpe1.len() as u32).to_be_bytes());
    frames_v23.extend_from_slice(&[0, 0]);
    frames_v23.extend_from_slice(tpe1);

    let mut mp3_v23 = Vec::new();
    mp3_v23.extend_from_slice(b"ID3");
    mp3_v23.extend_from_slice(&[3, 0, 0]);
    mp3_v23.extend_from_slice(&encode_synchsafe(frames_v23.len() as u32));
    mp3_v23.extend_from_slice(&frames_v23);
    // Append Xing VBR frame claiming 3828 frames (~100.0 s at 44.1 kHz)
    mp3_v23.extend_from_slice(&build_mpeg1_l3_frame_44k_128k_with_xing(Some(3_828)));

    let mut cur = Cursor::new(mp3_v23.as_slice());
    let m23 = parse_metadata_from_reader(
        &mut cur,
        Path::new("/mnt/usb/run.mp3"),
        mp3_v23.len() as u64,
    )
    .expect("parse id3v2.3 mp3");
    assert_eq!(m23.title, "Midnight Run");
    assert_eq!(m23.artist, "Tokyo Drift");
    assert_eq!(m23.sample_rate_hz, 44_100);
    assert_eq!(m23.channels, 2);
    assert!((99_900..=100_100).contains(&m23.duration_ms));

    // 2) ID3v2.4 with synchsafe frame sizes + DLI flag + UTF-8
    let mut frames_v24 = Vec::new();
    let title_body = b"\x03Soul\xC2\xB7Red";
    let mut dli_payload = Vec::new();
    dli_payload.extend_from_slice(&encode_synchsafe(title_body.len() as u32));
    dli_payload.extend_from_slice(title_body);
    frames_v24.extend_from_slice(b"TIT2");
    frames_v24.extend_from_slice(&encode_synchsafe(dli_payload.len() as u32));
    frames_v24.extend_from_slice(&[0, 0x01]); // Data Length Indicator flag
    frames_v24.extend_from_slice(&dli_payload);

    let year_body = b"\x032024";
    frames_v24.extend_from_slice(b"TDRC");
    frames_v24.extend_from_slice(&encode_synchsafe(year_body.len() as u32));
    frames_v24.extend_from_slice(&[0, 0]);
    frames_v24.extend_from_slice(year_body);

    let mut mp3_v24 = Vec::new();
    mp3_v24.extend_from_slice(b"ID3");
    mp3_v24.extend_from_slice(&[4, 0, 0]);
    mp3_v24.extend_from_slice(&encode_synchsafe(frames_v24.len() as u32));
    mp3_v24.extend_from_slice(&frames_v24);
    mp3_v24.extend_from_slice(&build_mpeg1_l3_frame_44k_128k_with_xing(None));

    let mut cur24 = Cursor::new(mp3_v24.as_slice());
    let m24 = parse_metadata_from_reader(
        &mut cur24,
        Path::new("/mnt/usb/v24.mp3"),
        mp3_v24.len() as u64,
    )
    .expect("parse id3v2.4");
    assert_eq!(m24.title, "Soul·Red");
    assert_eq!(m24.year, Some(2024));
    assert_eq!(m24.format_badge, "128 KBPS · MP3");

    // 3) ID3v1 fallback + ID3v2.2 3-byte frames
    let mut mp3_v1 = build_mpeg1_l3_frame_44k_128k_with_xing(None);
    mp3_v1.resize(16_000, 0);
    let mut id3v1 = [0u8; 128];
    id3v1[0..3].copy_from_slice(b"TAG");
    id3v1[3..13].copy_from_slice(b"Old School");
    id3v1[33..42].copy_from_slice(b"Analog FM");
    id3v1[63..71].copy_from_slice(b"Tape One");
    id3v1[93..97].copy_from_slice(b"1998");
    id3v1[125] = 0;
    id3v1[126] = 5;
    mp3_v1.extend_from_slice(&id3v1);

    let mut cur1 = Cursor::new(mp3_v1.as_slice());
    let m1 =
        parse_metadata_from_reader(&mut cur1, Path::new("/mnt/usb/v1.mp3"), mp3_v1.len() as u64)
            .expect("parse id3v1");
    assert_eq!(m1.title, "Old School");
    assert_eq!(m1.artist, "Analog FM");
    assert_eq!(m1.album, "Tape One");
    assert_eq!(m1.year, Some(1998));
    assert_eq!(m1.track_number, Some(5));
    assert_eq!(m1.duration_ms, 1_000); // 16000 bytes @ 128 kbps = 1000 ms

    // 4) Adversarial / malformed inputs must never panic
    for bad in [
        &[][..],
        b"RIFF",
        b"fLaC\xFF\xFF\xFF",
        b"ID3\x04\x00\x00\xFF\xFF\xFF\xFF",
    ] {
        let mut c = Cursor::new(bad);
        let _ = parse_metadata_from_reader(&mut c, Path::new("/mnt/usb/a.wav"), bad.len() as u64);
        let _ = parse_metadata_from_reader(&mut c, Path::new("/mnt/usb/a.flac"), bad.len() as u64);
        let _ = parse_metadata_from_reader(&mut c, Path::new("/mnt/usb/a.mp3"), bad.len() as u64);
    }
}

// ── 4. Streaming WAV Decoder, 44.1 -> 48 kHz Resampler & Software Ducking ───

#[test]
fn test_wav_encodings_resampling_seek_and_software_ducking() {
    // 1) IEEE 32-bit float WAV with NaN, +Inf, -Inf, +0.5, -1.0 -> must sanitize cleanly
    let float_vals: [f32; 6] = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.5, -1.0, 2.5];
    let mut raw_f32 = Vec::new();
    for v in float_vals {
        raw_f32.extend_from_slice(&v.to_le_bytes());
    }
    let wav_f32 = build_wav_custom(3, 48_000, 2, 32, None, &raw_f32);
    let mut src = WavPcmSource::new(Cursor::new(wav_f32.as_slice()), wav_f32.len() as u64)
        .expect("open float wav");
    let mut out = [0i16; 16];
    let n = src.read_stereo_i16(&mut out).unwrap();
    assert_eq!(n, 3);
    assert_eq!(&out[..6], &[0, 0, 0, 16_384, -32_767, 32_767]);

    // 2) 24-bit mono WAVE_FORMAT_EXTENSIBLE (duplicating mono to stereo L/R)
    // Sample 0: 0x008000 -> +32768 >> 8 = +128; Sample 1: 0x800000 -> i16::MIN (-32768)
    let raw_24 = [0x00, 0x80, 0x00, 0x00, 0x00, 0x80];
    let wav_24 = build_wav_custom(0xFFFE, 48_000, 1, 24, Some(1), &raw_24);
    let mut src24 = WavPcmSource::new(Cursor::new(wav_24.as_slice()), wav_24.len() as u64)
        .expect("open 24-bit extensible wav");
    let n24 = src24.read_stereo_i16(&mut out).unwrap();
    assert_eq!(n24, 2);
    assert_eq!(&out[..4], &[128, 128, i16::MIN, i16::MIN]);

    // 3) 44.1 kHz -> 48 kHz streaming resampling & seek accuracy
    let samples_44k = build_sine_samples(44_100, 2, 1_000, 0.8);
    let wav_44k = build_wav_pcm16_with_info(44_100, 2, &samples_44k, &[]);
    let wav_44k_len = wav_44k.len() as u64;
    let wav_src = WavPcmSource::new(Cursor::new(wav_44k), wav_44k_len).unwrap();
    let mut stage = ResamplingPcmStage::new(Box::new(wav_src)).unwrap();
    assert_eq!(stage.source_sample_rate_hz(), 44_100);
    assert_eq!(stage.duration_ms(), 1_000);

    let mut chunk = vec![0i16; 960 * 2];
    let mut total_48k_frames = 0usize;
    loop {
        let frames = stage.read_48k_stereo_i16(&mut chunk).unwrap();
        if frames == 0 {
            break;
        }
        total_48k_frames += frames;
    }
    // 1.000 s @ 48 kHz must yield ~48,000 frames (within +-2 frames for linear endpoint)
    assert!(
        (47_998..=48_002).contains(&total_48k_frames),
        "got {total_48k_frames}"
    );

    // Seek to 500 ms and confirm remaining half is ~24,000 frames
    let pos = stage.seek_ms(500).unwrap();
    assert_eq!(pos, 500);
    let mut second_half = 0usize;
    loop {
        let frames = stage.read_48k_stereo_i16(&mut chunk).unwrap();
        if frames == 0 {
            break;
        }
        second_half += frames;
    }
    assert!(
        (23_998..=24_002).contains(&second_half),
        "got {second_half}"
    );

    // 4) Software polite-ducking Q15 accuracy & i16::MIN safety
    let mut pcm = [i16::MIN, 20_000, -20_000, 32_767];
    apply_duck_db_in_place(&mut pcm, 0);
    assert_eq!(pcm, [i16::MIN, 20_000, -20_000, 32_767]);

    apply_duck_db_in_place(&mut pcm, 6); // -6 dB ~= 0.5012x
    assert!((pcm[1] - 10_024).abs() <= 20, "got {}", pcm[1]);
    assert!((pcm[2] + 10_024).abs() <= 20, "got {}", pcm[2]);

    apply_duck_db_in_place(&mut pcm, 60);
    assert_eq!(pcm, [0, 0, 0, 0]);
}

// ── 5. Smoothed Silk-Wave RMS Envelope & ALSA Device Validation ──────────────

#[test]
fn test_silk_rms_analyzer_and_alsa_device_validation() {
    // Non-finite config values must be sanitized without panics or NaN outputs
    let mut rms = SilkRmsAnalyzer::new(RmsConfig {
        attack_alpha: f32::NAN,
        release_alpha: f32::INFINITY,
        noise_floor_db: 10.0,
        headroom_db: -20.0,
    });
    assert!(rms.config().noise_floor_db <= rms.config().headroom_db - 1.0);

    // Silence -> 0.0
    let silence = [0i16; 960 * 2];
    assert_eq!(rms.process_pcm_i16(&silence), 0.0);

    // Full-scale i16::MIN burst -> finite, rises rapidly on attack
    let loud = [i16::MIN; 960 * 2];
    let after_1 = rms.process_pcm_i16(&loud);
    let after_2 = rms.process_pcm_i16(&loud);
    assert!(after_1.is_finite() && after_1 > 0.3 && after_1 <= 1.0);
    assert!(after_2 > after_1 && after_2 <= 1.0);

    // Release decay is slower than attack and converges cleanly to exact 0.0
    let mut level = rms.decay_to_silence();
    assert!(level < after_2 && level > 0.0);
    for _ in 0..80 {
        level = rms.decay_to_silence();
    }
    assert_eq!(level, 0.0);

    // ALSA device name injection protection
    for ok in ["hw:0,0", "plughw:0,0", "default", "dmix:CARD=tlv320,DEV=0"] {
        assert!(AlsaConfig::validate_device(ok).is_ok(), "should allow {ok}");
        assert!(AlsaPipeSink::new(AlsaConfig::new(ok)).is_ok());
    }
    for bad in ["", "-D", "--help", "hw:0,0;id", "hw:0,0\n", &"a".repeat(65)] {
        assert!(
            AlsaConfig::validate_device(bad).is_err(),
            "should reject {bad}"
        );
        assert!(AlsaPipeSink::new(AlsaConfig::new(bad)).is_err());
    }
}

// ── 6. Full End-to-End PlaybackController Automotive Lifecycle ───────────────

struct StaticTestFactory {
    duration_ms: u64,
    amplitude: f64,
}

impl PcmSourceFactory for StaticTestFactory {
    fn open(&self, track: &TrackMetadata) -> io::Result<Box<dyn PcmSource>> {
        let sr = if track.sample_rate_hz == 0 {
            48_000
        } else {
            track.sample_rate_hz
        };
        Ok(Box::new(StaticPcmSource::sine(
            sr,
            self.duration_ms,
            440.0,
            self.amplitude,
        )))
    }
}

#[test]
fn test_playback_controller_full_automotive_lifecycle() {
    let tmp = TempDir::new("e2e_player");
    let usb_a = tmp.path().join("usb_port_a");
    let usb_b = tmp.path().join("usb_port_b");
    fs::create_dir_all(&usb_a).unwrap();
    fs::create_dir_all(&usb_b).unwrap();

    // Create 2 real WAV tracks on Port A (44.1 kHz & 48 kHz) and 1 on Port B (48 kHz)
    let wav_a1 = build_wav_pcm16_with_info(
        44_100,
        2,
        &build_sine_samples(44_100, 2, 100, 0.8),
        &[(b"INAM", "Track One"), (b"IPRD", "Album A"), (b"ITRK", "1")],
    );
    let wav_a2 = build_wav_pcm16_with_info(
        48_000,
        2,
        &build_sine_samples(48_000, 2, 100, 0.6),
        &[(b"INAM", "Track Two"), (b"IPRD", "Album A"), (b"ITRK", "2")],
    );
    let wav_b1 = build_wav_pcm16_with_info(
        48_000,
        2,
        &build_sine_samples(48_000, 2, 100, 0.7),
        &[
            (b"INAM", "Port B Track"),
            (b"IPRD", "Album B"),
            (b"ITRK", "1"),
        ],
    );
    fs::write(usb_a.join("01.wav"), &wav_a1).unwrap();
    fs::write(usb_a.join("02.wav"), &wav_a2).unwrap();
    fs::write(usb_b.join("01_b.wav"), &wav_b1).unwrap();

    let report_a = scan_mount_root(&usb_a, &ScannerConfig::for_test_root(&usb_a)).unwrap();
    let report_b = scan_mount_root(&usb_b, &ScannerConfig::for_test_root(&usb_b)).unwrap();

    let mut ctrl = PlaybackController::with_builtin_wav_config(
        MockAudioSink::default(),
        ScannerConfig::for_test_roots([usb_a.clone(), usb_b.clone()]),
    );
    ctrl.upsert_mount_tracks(usb_a.clone(), report_a.tracks);
    ctrl.upsert_mount_tracks(usb_b.clone(), report_b.tracks);
    assert_eq!(ctrl.library().len(), 3);

    // 1. Start playing Track 0 (44.1 kHz WAV resampled on-the-fly to 48 kHz stereo!)
    ctrl.play().expect("start playback");
    assert_eq!(ctrl.state(), PlaybackState::Playing);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Owned);
    assert_eq!(ctrl.sink().sample_rate_hz(), TARGET_SAMPLE_RATE_HZ);
    assert_eq!(ctrl.sink().channels(), TARGET_CHANNELS);
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: true,
        }]
    );

    // Pump 2 chunks -> live RMS rises > 0 and frames hit sink
    let out1 = ctrl.pump_chunk().unwrap();
    let rms_full = match out1 {
        PumpOutcome::Rendered {
            frames_written,
            rms_level,
            ..
        } => {
            assert_eq!(frames_written, 960);
            assert!(rms_level > 0.1 && rms_level <= 1.0);
            rms_level
        }
        other => panic!("expected Rendered, got {other:?}"),
    };
    let peak_full = ctrl.sink().peak_abs_sample();
    assert!(peak_full > 20_000);

    // 2. Polite software ducking (-18 dB for Nav prompt) -> lowers PCM amplitude without HAL churn
    ctrl.sink_mut().clear_captured();
    ctrl.set_polite_duck_db(18);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Ducked { duck_db: 18 });
    assert!(ctrl.drain_hal_commands().is_empty());
    ctrl.pump_chunk().unwrap();
    let peak_ducked = ctrl.sink().peak_abs_sample();
    assert!(
        peak_ducked < peak_full / 4,
        "expected ducked peak < {}/4, got {peak_ducked}",
        peak_full
    );
    assert!(rms_full > 0.0);
    ctrl.set_polite_duck_db(0);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Owned);

    // 3. Transient focus loss (HFP call) -> pauses + releases owned focus, then auto-resumes!
    ctrl.on_transient_focus_lost();
    assert_eq!(ctrl.state(), PlaybackState::Paused);
    assert_eq!(ctrl.focus_state(), MediaFocusState::YieldedTransient);
    assert!(!ctrl.sink().is_open());
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false,
        }]
    );

    ctrl.on_transient_focus_regained().unwrap();
    assert_eq!(ctrl.state(), PlaybackState::Playing);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Owned);
    assert!(ctrl.sink().is_open());
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: true,
        }]
    );

    // 4. Yield to CarPlay / Android Auto -> closes sink, zeros RMS, NEVER emits ReleaseFocus!
    ctrl.yield_to_projection();
    assert_eq!(ctrl.state(), PlaybackState::Paused);
    assert_eq!(ctrl.focus_state(), MediaFocusState::YieldedToProjection);
    assert!(!ctrl.sink().is_open());
    assert_eq!(ctrl.snapshot().rms_level, None);
    assert!(
        ctrl.drain_hal_commands().is_empty(),
        "must NOT kill CarPlay/AA focus!"
    );
    // Calling stop() while yielded must ALSO not emit ReleaseFocus!
    ctrl.stop();
    assert!(ctrl.drain_hal_commands().is_empty());

    // 5. Multi-port hot-unmount: play Port B track, unplug Port A -> Port B stays uninterrupted!
    ctrl.select_track(2, true).expect("play Port B track");
    assert_eq!(ctrl.drain_hal_commands().len(), 1); // RequestFocus
    ctrl.on_mount_unmounted(&usb_a);
    assert_eq!(ctrl.library().len(), 1);
    assert_eq!(ctrl.state(), PlaybackState::Playing);
    assert_eq!(ctrl.current_track_index(), Some(0));
    assert!(ctrl.drain_hal_commands().is_empty());

    // Now unplug Port B (active track!) -> immediately stops, closes sink, releases focus!
    ctrl.on_mount_unmounted(&usb_b);
    assert!(ctrl.library().is_empty());
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert!(!ctrl.sink().is_open());
    assert_eq!(ctrl.snapshot().rms_level, None);
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false,
        }]
    );
}

#[test]
fn test_transport_smart_prev_repeat_shuffle_eof_and_sink_fault_recovery() {
    let factory = StaticTestFactory {
        duration_ms: 5_000,
        amplitude: 0.5,
    };
    let mut ctrl = PlaybackController::new(MockAudioSink::default(), factory, RmsConfig::default());

    let tracks: Vec<TrackMetadata> = (1..=4)
        .map(|i| TrackMetadata {
            path: PathBuf::from(format!("/mnt/usb/0{i}.wav")),
            file_name: format!("0{i}.wav"),
            format: AudioFormat::Wav,
            title: format!("Song {i}"),
            artist: "Artist".into(),
            album: "Roadtrip".into(),
            track_number: Some(i),
            year: Some(2026),
            sample_rate_hz: 48_000,
            channels: 2,
            bits_per_sample: 16,
            bitrate_kbps: Some(1536),
            duration_ms: 5_000,
            format_badge: "16-BIT · WAV".into(),
        })
        .collect();
    ctrl.load_tracks(tracks);

    // Smart Prev: > 3,000 ms restarts current track instead of jumping back
    ctrl.select_track(1, true).unwrap();
    assert_eq!(ctrl.seek_ms(4_200).unwrap(), 4_200);
    assert_eq!(ctrl.prev_track().unwrap(), Some(1));
    assert_eq!(ctrl.snapshot().position_ms, 0);
    // Pressing Prev again at 0 ms jumps back to Track 0
    assert_eq!(ctrl.prev_track().unwrap(), Some(0));

    // Extreme signed seek_relative_ms(i64::MIN) must never overflow or panic
    assert_eq!(ctrl.seek_relative_ms(i64::MIN).unwrap(), 0);
    assert_eq!(ctrl.seek_relative_ms(2_500).unwrap(), 2_500);

    // Deterministic shuffle anchored on active track
    ctrl.select_track(2, false).unwrap();
    ctrl.set_shuffle(true, 42);
    assert_eq!(ctrl.current_track_index(), Some(2));
    let mut order_a = vec![ctrl.current_track_index().unwrap()];
    while let Some(next_i) = ctrl.next_track().unwrap() {
        order_a.push(next_i);
    }
    assert_eq!(order_a.len(), 4);

    // Same seed produces identical sequence
    ctrl.select_track(2, false).unwrap();
    ctrl.set_shuffle(true, 42);
    let mut order_b = vec![ctrl.current_track_index().unwrap()];
    while let Some(next_i) = ctrl.next_track().unwrap() {
        order_b.push(next_i);
    }
    assert_eq!(order_a, order_b);

    // RepeatMode::One loops EOF on the same track; RepeatMode::Off stops at end & releases focus
    ctrl.set_shuffle(false, 0);
    ctrl.set_repeat(RepeatMode::One);
    ctrl.select_track(3, true).unwrap();
    ctrl.drain_hal_commands();
    ctrl.seek_ms(5_000).unwrap();
    let eof_one = ctrl.pump_chunk().unwrap();
    assert_eq!(
        eof_one,
        PumpOutcome::TrackEnded {
            advanced_to: Some(3)
        }
    );
    assert_eq!(ctrl.state(), PlaybackState::Playing);

    ctrl.set_repeat(RepeatMode::Off);
    ctrl.seek_ms(5_000).unwrap();
    let eof_off = ctrl.pump_chunk().unwrap();
    assert_eq!(eof_off, PumpOutcome::TrackEnded { advanced_to: None });
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false,
        }]
    );

    // Sink open failure must NOT leak audio focus
    ctrl.sink_mut()
        .inject_next_open_error(io::ErrorKind::PermissionDenied);
    assert!(matches!(ctrl.play(), Err(MediaError::Sink(_))));
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Idle);
    assert!(ctrl.drain_hal_commands().is_empty());

    // Sink write error mid-playback cleanly stops, releases focus, and recovers on next play()
    ctrl.play().unwrap();
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: true,
        }]
    );
    ctrl.sink_mut()
        .inject_next_write_error(io::ErrorKind::BrokenPipe);
    assert!(matches!(ctrl.pump_chunk(), Err(MediaError::Sink(_))));
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Idle);
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false,
        }]
    );

    // Clean recovery after transient ALSA fault
    ctrl.play().unwrap();
    assert!(matches!(
        ctrl.pump_chunk().unwrap(),
        PumpOutcome::Rendered { .. }
    ));

    // P0-1 regression: seek_ms() and >3s smart prev_track() keep sink open and keep rendering;
    // flush errors propagate fail-closed and release focus without leaking!
    assert_eq!(ctrl.seek_ms(4_100).unwrap(), 4_100);
    assert!(ctrl.sink().is_open());
    assert!(matches!(
        ctrl.pump_chunk().unwrap(),
        PumpOutcome::Rendered { .. }
    ));
    assert_eq!(ctrl.prev_track().unwrap(), Some(3)); // restarted >3s track cleanly
    assert!(ctrl.sink().is_open());
    assert!(matches!(
        ctrl.pump_chunk().unwrap(),
        PumpOutcome::Rendered { .. }
    ));

    ctrl.drain_hal_commands();
    ctrl.sink_mut()
        .inject_next_flush_error(io::ErrorKind::BrokenPipe);
    assert!(matches!(ctrl.seek_ms(1_000), Err(MediaError::Sink(_))));
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Idle);
    assert_eq!(
        ctrl.drain_hal_commands(),
        vec![HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false,
        }]
    );
}

#[test]
fn test_audit_regressions_p0_2_armv7_overflow_p0_3_shadow_mounts_p1_3_p2_1_p2_2() {
    // 1) P0-2: 32-bit ARMv7 usize wraparound vectors in FLAC VORBIS_COMMENT & WAV LIST/INFO
    // FLAC with vendor_len = u32::MAX - 6 (0xFFFF_FFF9): 4 + vendor_len = 0xFFFF_FFFD on 32-bit!
    let mut flac_wrap = Vec::from(&b"fLaC"[..]);
    let mut vc_bad = Vec::new();
    vc_bad.extend_from_slice(&(u32::MAX - 6).to_le_bytes()); // vendor_len
    vc_bad.extend_from_slice(&[0u8; 16]);
    flac_wrap.push(0x84); // is_last | VORBIS_COMMENT
    flac_wrap.extend_from_slice(&[0, 0, vc_bad.len() as u8]);
    flac_wrap.extend_from_slice(&vc_bad);
    let mut cur = Cursor::new(flac_wrap.as_slice());
    let flac_meta = parse_metadata_from_reader(
        &mut cur,
        Path::new("/mnt/usb/wrap.flac"),
        flac_wrap.len() as u64,
    )
    .expect("32-bit wraparound vendor_len must not panic");
    assert_eq!(flac_meta.title, "wrap");

    // WAV LIST/INFO with subchunk len = u32::MAX - 15 (0xFFFF_FFF0): 8 + len = 0xFFFF_FFF8 on 32-bit!
    let mut info_bad = Vec::from(&b"INFO"[..]);
    info_bad.extend_from_slice(b"INAM");
    info_bad.extend_from_slice(&(u32::MAX - 15).to_le_bytes());
    info_bad.extend_from_slice(b"SafeTitle\0");
    let mut wav_wrap = Vec::new();
    wav_wrap.extend_from_slice(b"RIFF");
    wav_wrap.extend_from_slice(&((4 + 8 + info_bad.len()) as u32).to_le_bytes());
    wav_wrap.extend_from_slice(b"WAVE");
    wav_wrap.extend_from_slice(b"LIST");
    wav_wrap.extend_from_slice(&(info_bad.len() as u32).to_le_bytes());
    wav_wrap.extend_from_slice(&info_bad);
    let mut cur_w = Cursor::new(wav_wrap.as_slice());
    let wav_meta = parse_metadata_from_reader(
        &mut cur_w,
        Path::new("/mnt/usb/wrap.wav"),
        wav_wrap.len() as u64,
    )
    .expect("32-bit wraparound LIST/INFO subchunk must not panic");
    assert_eq!(wav_meta.title, "SafeTitle");

    // 2) P0-3: Over-mount shadowing (/dev/mmcblk0p1 over /dev/sda1 on /mnt/usb0) MUST evict!
    let mut watcher = UsbMountWatcher::new(ScannerConfig::mazda_default());
    let d1 = watcher.reconcile_proc_mounts("/dev/sda1 /mnt/usb0 vfat ro 0 0\n");
    assert_eq!(d1.active.len(), 1);
    assert_eq!(d1.mounted.len(), 1);

    // Internal eMMC over-mounts the exact same mount_point /mnt/usb0 later in /proc/mounts
    let shadowed = "\
/dev/sda1 /mnt/usb0 vfat ro 0 0
/dev/mmcblk0p1 /mnt/usb0 ext4 rw 0 0
";
    let d2 = watcher.reconcile_proc_mounts(shadowed);
    assert!(d2.active.is_empty(), "shadowed /mnt/usb0 MUST be evicted");
    assert_eq!(d2.unmounted.len(), 1);
    assert_eq!(d2.unmounted[0].device, "/dev/sda1");

    // Strict /proc/mounts line limit must fail closed (never silently drop trailing shadow mounts)
    let mut many_lines = String::new();
    for i in 0..300 {
        many_lines.push_str(&format!("tmpfs /tmp/m{i} tmpfs rw 0 0\n"));
    }
    let trunc_err = watcher
        .reconcile_proc_mounts_strict(&many_lines)
        .unwrap_err();
    assert_eq!(trunc_err.kind(), io::ErrorKind::InvalidData);

    // 3) P1-3: AlsaConfig timing guarantees buffer_time_us >= 2 * period_time_us
    let cfg_timing = AlsaConfig {
        device: "hw:0,0".into(),
        period_time_us: 200_000,
        buffer_time_us: 20_000,
    };
    let (p_us, b_us) = cfg_timing.effective_timing_us();
    assert_eq!(p_us, 200_000);
    assert_eq!(b_us, 400_000);
    // Closed AlsaPipeSink::flush() is a clean no-op
    let mut closed_sink = AlsaPipeSink::new(cfg_timing).unwrap();
    assert!(!closed_sink.is_open());
    closed_sink.flush().unwrap();
    assert!(!closed_sink.is_open());

    // 4) P2-1: WAVE_FORMAT_EXTENSIBLE with bogus custom GUID tail MUST be rejected
    let mut bad_ext = build_wav_custom(0xFFFE, 48_000, 1, 24, Some(1), &[0, 0, 0]);
    // Corrupt one byte of the 14-byte KSDATAFORMAT_SUBTYPE GUID tail (starts at 12+8+26 = 46)
    bad_ext[48] ^= 0xFF;
    let ext_err = WavPcmSource::new(Cursor::new(bad_ext.as_slice()), bad_ext.len() as u64)
        .err()
        .expect("non-KSDATAFORMAT custom GUID must be rejected");
    assert_eq!(ext_err.kind(), io::ErrorKind::InvalidData);

    // 5) P2-2: ID3v2.4 frame-level unsynchronisation (0xFF 0x00 -> 0xFF) preserves UTF-16LE BOM
    let mut unsync_body = vec![1u8, 0xFF, 0x00, 0xFE]; // UTF-16LE BOM with unsync 0x00 after 0xFF
    for u in "Zoom".encode_utf16() {
        unsync_body.extend_from_slice(&u.to_le_bytes());
    }
    let mut frame = Vec::new();
    frame.extend_from_slice(b"TIT2");
    frame.extend_from_slice(&encode_synchsafe(unsync_body.len() as u32));
    frame.extend_from_slice(&[0x00, 0x02]); // ID3v2.4 frame-level unsynchronisation flag
    frame.extend_from_slice(&unsync_body);

    let mut mp3_unsync = Vec::new();
    mp3_unsync.extend_from_slice(b"ID3");
    mp3_unsync.extend_from_slice(&[4, 0, 0]);
    mp3_unsync.extend_from_slice(&encode_synchsafe(frame.len() as u32));
    mp3_unsync.extend_from_slice(&frame);
    mp3_unsync.extend_from_slice(&build_mpeg1_l3_frame_44k_128k_with_xing(None));

    let mut cur_u = Cursor::new(mp3_unsync.as_slice());
    let mu = parse_metadata_from_reader(
        &mut cur_u,
        Path::new("/mnt/usb/unsync.mp3"),
        mp3_unsync.len() as u64,
    )
    .expect("ID3v2.4 unsynchronised UTF-16 frame must decode cleanly");
    assert_eq!(mu.title, "Zoom");
}

#[test]
fn test_playback_controller_fail_loud_sink_pause_and_close_errors() {
    let mut ctrl = PlaybackController::new(
        MockAudioSink::default(),
        StaticTestFactory {
            duration_ms: 10_000,
            amplitude: 0.5,
        },
        RmsConfig::default(),
    );
    let track = TrackMetadata {
        path: PathBuf::from("/mnt/usb/01_track.wav"),
        file_name: "01_track.wav".into(),
        format: AudioFormat::Wav,
        title: "Track One".into(),
        artist: "Artist".into(),
        album: "Album".into(),
        track_number: Some(1),
        year: Some(2025),
        duration_ms: 10_000,
        sample_rate_hz: 48_000,
        channels: 2,
        bits_per_sample: 16,
        bitrate_kbps: Some(1536),
        format_badge: "16-BIT · WAV".into(),
    };
    ctrl.upsert_mount_tracks(PathBuf::from("/mnt/usb"), vec![track]);
    assert_eq!(ctrl.sink_error_count(), 0);
    assert_eq!(ctrl.last_sink_error(), None);

    // 1. Injected sink `pause()` error is tracked fail-loudly while still pausing & releasing focus.
    ctrl.play().expect("start playback");
    let _ = ctrl.drain_hal_commands();
    ctrl.sink_mut()
        .inject_next_pause_error(io::ErrorKind::BrokenPipe);
    ctrl.pause();
    assert_eq!(ctrl.state(), PlaybackState::Paused);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Idle);
    assert_eq!(ctrl.sink_error_count(), 1);
    assert!(
        ctrl.last_sink_error()
            .is_some_and(|m| m.contains("pause (pause)"))
    );
    let cmds = ctrl.drain_hal_commands();
    assert!(cmds.iter().any(|c| matches!(
        c,
        HalCommand::SetAudioFocus {
            stream: AudioStream::Media,
            active: false
        }
    )));

    // 2. Injected sink `pause()` error during transient focus loss tracks error & preserves resume.
    ctrl.clear_last_sink_error();
    assert_eq!(ctrl.last_sink_error(), None);
    ctrl.play().expect("resume playback");
    ctrl.sink_mut()
        .inject_next_pause_error(io::ErrorKind::Interrupted);
    ctrl.on_transient_focus_lost();
    assert_eq!(ctrl.state(), PlaybackState::Paused);
    assert_eq!(ctrl.focus_state(), MediaFocusState::YieldedTransient);
    assert_eq!(ctrl.sink_error_count(), 2);
    assert!(
        ctrl.last_sink_error()
            .is_some_and(|m| m.contains("on_transient_focus_lost"))
    );

    // 3. Injected sink `close()` error during `yield_to_projection` tracks error & yields cleanly.
    ctrl.on_transient_focus_regained().expect("regain");
    let _ = ctrl.drain_hal_commands();
    ctrl.sink_mut()
        .inject_next_close_error(io::ErrorKind::Other);
    ctrl.yield_to_projection();
    assert_eq!(ctrl.state(), PlaybackState::Paused);
    assert_eq!(ctrl.focus_state(), MediaFocusState::YieldedToProjection);
    assert_eq!(ctrl.sink_error_count(), 3);
    assert!(
        ctrl.last_sink_error()
            .is_some_and(|m| m.contains("yield_to_projection"))
    );
    assert!(
        ctrl.drain_hal_commands().is_empty(),
        "yield_to_projection must never emit ReleaseFocus even on sink close error"
    );

    // 4. Injected sink `close()` error during `stop()` tracks error & stops cleanly.
    ctrl.play().expect("play before stop");
    ctrl.sink_mut()
        .inject_next_close_error(io::ErrorKind::PermissionDenied);
    ctrl.stop();
    assert_eq!(ctrl.state(), PlaybackState::Stopped);
    assert_eq!(ctrl.focus_state(), MediaFocusState::Idle);
    assert_eq!(ctrl.sink_error_count(), 4);
    assert!(
        ctrl.last_sink_error()
            .is_some_and(|m| m.contains("abort_playback"))
    );
}
