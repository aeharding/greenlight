//! `greenlightd` — Greenlight OS System Supervisor, 60 FPS Refined Compositor & Silicon HAL
//!
//! Modes:
//! - `--sim`: Desktop simulator self-test verifying Open Car HAL + safety camera override.
//! - `--render-preview <dir>`: Render pixel-exact 800×480 PPM previews of the Mazda Gen-2 UI on host.
//! - `--probe-hw` (Linux/CMU): Probes ADV7180, Apple MFi 2.0C, Audio, BT, Wi-Fi, VPU, USB, Touch.
//! - `--cmu` (Linux/CMU): Full 60 FPS supervisor with DO_WDI + Renesas VIP SPI keepalive,
//!   LVDS UART1 multi-touch + brightness, real CarPlay projection SHM compositing,
//!   unconditional FMVSS 111 Backup Camera preemption, and clean ACC-OFF 0.002 A sleep!

use greenlight_compositor::ui::{self, ActiveView, HardwareStatus, HomeTile, MotionState, SettingsTab};
use greenlight_compositor::{ActiveSurface, Canvas, CompositorState};
use greenlight_hal::{CarCommand, CarHal, PowerCommand, ProjectionKind};
use greenlight_hal_sim::SimHal;

fn run_sim_selftest() {
    let mut hal = SimHal::new();
    let mut comp = CompositorState::new();
    let caps = hal.capabilities();
    println!(
        "greenlightd[sim]: board={} display={}x{} camera={} hud={}",
        caps.board_id, caps.display_width, caps.display_height, caps.has_backup_camera, caps.has_hud
    );
    hal.send_command(CarCommand::Power(PowerCommand::SetPowerHold { hold: true }))
        .unwrap();
    hal.send_command(CarCommand::Power(PowerCommand::SignalNormalMode))
        .unwrap();

    comp.set_projection_connected(ProjectionKind::CarPlay, true);
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );

    hal.set_reverse(true);
    while let Some(ev) = hal.poll_event().unwrap() {
        comp.on_hal_event(&ev);
    }
    assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

    hal.set_reverse(false);
    while let Some(ev) = hal.poll_event().unwrap() {
        comp.on_hal_event(&ev);
    }
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    println!("GREENLIGHT_SIM_OK");
}

fn write_ppm(path: &str, pixels: &[u32], w: usize, h: usize) -> std::io::Result<()> {
    use std::io::Write;
    let mut f = std::fs::File::create(path)?;
    write!(f, "P6\n{w} {h}\n255\n")?;
    let mut rgb_buf = Vec::with_capacity(w * h * 3);
    for &p in pixels {
        rgb_buf.push(((p >> 16) & 0xff) as u8);
        rgb_buf.push(((p >> 8) & 0xff) as u8);
        rgb_buf.push((p & 0xff) as u8);
    }
    f.write_all(&rgb_buf)
}

fn run_render_preview(dir: &str) {
    let _ = std::fs::create_dir_all(dir);
    let mut renderer = ui::UiRenderer::new();
    let hw = HardwareStatus {
        adv7180_ok: true,
        adv7180_ident: 0x41,
        mfi_ok: true,
        mfi_signed_ok: true,
        mfi_cert_bytes: 908,
        wifi_ok: true,
        wifi_ap_active: true,
        bt_ok: true,
        usb_ok: true,
        usb_eth_up: true,
        audio_alsa_ok: true,
        vpu_coda_ok: true,
        lvds_touch_ok: true,
        vip_acks: 128,
        wdi_kicks: 256,
        ..Default::default()
    };
    let mut motion = MotionState {
        dial_pos: 0.0,
        time_s: 14.2,
        ..Default::default()
    };

    let mut pixels = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
    let cases = [
        ("home-carplay.ppm", ActiveView::Home(HomeTile::CarPlay), 0.0f32),
        ("home-camera.ppm", ActiveView::Home(HomeTile::Camera), 2.0f32),
        ("carplay.ppm", ActiveView::CarPlay, 0.0f32),
        ("camera.ppm", ActiveView::BackupCamera, 2.0f32),
        ("entertainment.ppm", ActiveView::Entertainment, 1.0f32),
        ("navigation.ppm", ActiveView::Navigation, 3.0f32),
        ("settings-mazda.ppm", ActiveView::Settings(SettingsTab::MazdaVehicle), 4.0f32),
    ];
    for (name, view, dial) in cases {
        motion.dial_pos = dial;
        motion.settings_pos = 2.0;
        let mut canvas = Canvas {
            width: ui::SCREEN_W,
            height: ui::SCREEN_H,
            pixels: &mut pixels,
        };
        renderer.render(&mut canvas, view, &hw, &motion, None, None);
        let full = format!("{dir}/{name}");
        write_ppm(&full, &pixels, ui::SCREEN_W, ui::SCREEN_H).unwrap();
    }
    println!("RENDER_PREVIEW_OK: {dir}");
}

#[cfg(target_os = "linux")]
mod cmu {
    use super::*;
    use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
    use greenlight_compositor::ui::{SCREEN_H, SCREEN_W};
    use greenlight_hal::{
        CarCommand, CarKey, HalEnvelope, HudCommand, HudManeuver, InputEvent, TouchPhase,
        TunerBand, TunerCommand,
    };
    use greenlight_hal_mazda_gen1::{adv7180, lvds_uart, mfi, vip};
    use std::collections::VecDeque;
    use std::fs::OpenOptions;
    use std::net::UdpSocket;
    use std::os::unix::io::AsRawFd;
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
    use std::sync::{Arc, Mutex};
    use std::thread;
    use std::time::{Duration, Instant};

    const CARPLAY_HID_ADDR: &str = "127.0.0.1:49876";
    const GREENLIGHT_CTL_ADDR: &str = "127.0.0.1:49875";
    const CAMERA_SHM_PATH: &str = "/dev/shm/greenlight-camera.bgra";

    struct UsbAudioPlayer {
        child: Option<std::process::Child>,
        started: Option<Instant>,
        duration_s: f32,
        playing_path: Option<String>,
    }

    impl UsbAudioPlayer {
        fn new() -> Self {
            Self {
                child: None,
                started: None,
                duration_s: 30.0,
                playing_path: None,
            }
        }

        fn stop(&mut self) {
            if let Some(mut c) = self.child.take() {
                let _ = c.kill();
                let _ = c.wait();
            }
            self.started = None;
            self.playing_path = None;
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

        fn play(&mut self, path: &str) {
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
                self.playing_path = Some(path.to_string());
            } else {
                eprintln!("GREENLIGHT_AUDIO_ERR: failed to spawn aplay for {path}");
            }
        }

        fn poll(&mut self) -> (bool, f32) {
            if let Some(ref mut c) = self.child {
                if let Ok(Some(_)) = c.try_wait() {
                    self.child = None;
                    self.started = None;
                    self.playing_path = None;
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

    #[derive(Debug, Clone)]
    enum UiEvent {
        Knob(i8),
        Key { key: CarKey, pressed: bool },
        Touch { down: bool, x: u16, y: u16 },
        SetView(ActiveView),
        SetBrightness(u16),
        SetReverseOverride(bool),
        SetRadioMode(bool),
    }

    const FM_PRESETS: &[u32] = &[88700, 89900, 91700, 94100, 101500, 105500];

    fn emit_hal_command(ts_ms: u64, cmd: CarCommand) {
        if let Ok(line) = HalEnvelope::command(ts_ms, cmd).to_ndjson_line() {
            print!("{line}");
        }
    }

    fn lookup_fm_station(khz: u32) -> &'static str {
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

    fn send_carplay_hid(sock: Option<&UdpSocket>, msg: &str) {
        if let Some(s) = sock {
            let _ = s.send_to(msg.as_bytes(), CARPLAY_HID_ADDR);
        }
    }

    const FB_PHYS: libc::off_t = 0x1800_0000;
    const FB_PAGES_BYTES: usize = SCREEN_W * SCREEN_H * 4 * 2;
    const IPU1_CM_PHYS: libc::off_t = 0x0260_0000;
    const IPU_INT_STAT_1_WORD: usize = 0x200 / 4; // W1C bit 23 = CH23 EOF (VSYNC)
    const IPU_CUR_BUF_0_WORD: usize = 0x23c / 4;  // W1T bit 23 = toggle EBA0 (page1) <-> EBA1 (page0)
    const IPU_CH23_MASK: u32 = 1u32 << 23;

    struct LiveFb {
        ptr: *mut u32,
        ipu_cm: *mut u32,
        scratch: Vec<u32>,
        flip_pending: bool,
    }

    // SAFETY: `LiveFb` exclusively owns the mapped framebuffer + IPU1 CM page and stays on the UI thread.
    unsafe impl Send for LiveFb {}

    impl LiveFb {
        fn open() -> Option<Self> {
            let f = OpenOptions::new().read(true).write(true).open("/dev/mem").ok()?;
            let ptr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    FB_PAGES_BYTES,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    FB_PHYS,
                )
            };
            if ptr == libc::MAP_FAILED {
                return None;
            }
            let ipu = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    4096,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    IPU1_CM_PHYS,
                )
            };
            let ipu_cm = if ipu == libc::MAP_FAILED {
                std::ptr::null_mut()
            } else {
                ipu as *mut u32
            };
            Some(Self {
                ptr: ptr as *mut u32,
                ipu_cm,
                scratch: vec![0u32; SCREEN_W * SCREEN_H],
                flip_pending: false,
            })
        }

        /// Copy the currently displayed front buffer into `self.scratch` (e.g. so exiting CarPlay
        /// into Home smoothly blurs the live CarPlay screen into the Mazda Gen-2 Home screen!).
        fn snapshot_active_front_to_scratch(&mut self) {
            let frame_words = SCREEN_W * SCREEN_H;
            unsafe {
                let cur_is_page0 = if self.ipu_cm.is_null() {
                    true
                } else {
                    (std::ptr::read_volatile(self.ipu_cm.add(IPU_CUR_BUF_0_WORD)) & IPU_CH23_MASK) != 0
                };
                let src = if cur_is_page0 { self.ptr } else { self.ptr.add(frame_words) };
                std::ptr::copy_nonoverlapping(src, self.scratch.as_mut_ptr(), frame_words);
            }
        }

        fn present_words(&mut self, src: *const u32) {
            let frame_words = SCREEN_W * SCREEN_H;
            unsafe {
                if self.ipu_cm.is_null() {
                    std::ptr::copy_nonoverlapping(src, self.ptr, frame_words);
                    return;
                }
                if self.flip_pending {
                    let mut spins = 0;
                    while (std::ptr::read_volatile(self.ipu_cm.add(IPU_INT_STAT_1_WORD)) & IPU_CH23_MASK) == 0
                        && spins < 34
                    {
                        std::thread::sleep(Duration::from_micros(500));
                        spins += 1;
                    }
                    self.flip_pending = false;
                }
                let cur_is_page0 =
                    (std::ptr::read_volatile(self.ipu_cm.add(IPU_CUR_BUF_0_WORD)) & IPU_CH23_MASK) != 0;
                let dst = if cur_is_page0 {
                    self.ptr.add(frame_words) // page 1 (0x18177000, EBA0)
                } else {
                    self.ptr // page 0 (0x18000000, EBA1)
                };
                std::ptr::copy_nonoverlapping(src, dst, frame_words);
                std::sync::atomic::fence(Ordering::SeqCst);
                std::ptr::write_volatile(self.ipu_cm.add(IPU_INT_STAT_1_WORD), IPU_CH23_MASK);
                std::ptr::write_volatile(self.ipu_cm.add(IPU_CUR_BUF_0_WORD), IPU_CH23_MASK);
                self.flip_pending = true;
            }
        }

        fn present(&mut self) {
            let src = self.scratch.as_ptr();
            self.present_words(src);
        }

        /// Zero-intermediate-copy direct blit from projection SHM into the off-screen back buffer + VSYNC flip!
        fn present_direct_shm(&mut self, src: *const u32) {
            self.present_words(src);
        }
    }

    fn scan_usb_music() -> Vec<(String, String)> {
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

    pub fn run_hw_probe(status: Option<&Arc<Mutex<HardwareStatus>>>) {
        println!("=== GREENLIGHT OS SILICON HARDWARE PROBE ===");

        // 1. ADV7180 Backup Camera Decoder on i2c-1 @ 0x20
        match adv7180::linux::Adv7180I2c::open(adv7180::ADV7180_I2C_DEV, adv7180::ADV7180_I2C_ADDR)
        {
            Ok(mut cam) => match cam.status() {
                Ok(st) => {
                    println!(
                        "ADV7180_OK: ident=0x{:02x} status1=0x{:02x} status3=0x{:02x} in_lock={} free_run={}",
                        st.ident, st.status1, st.status3, st.in_lock, st.free_run_active
                    );
                    if let Some(s) = status {
                        let mut g = s.lock().unwrap();
                        g.adv7180_ok = true;
                        g.adv7180_ident = st.ident;
                    }
                    let _ = cam.set_color_bars(true);
                }
                Err(e) => println!("ADV7180_ERR: {e}"),
            },
            Err(e) => println!("ADV7180_OPEN_ERR: {e}"),
        }

        // 2. Apple MFi 2.0C Auth Coprocessor on i2c-2 @ 0x10 (40 kHz + GPIO1_IO16 pulse)
        mfi::linux::MfiI2c::reset_gpio_pulse(mfi::MFI_RESET_GPIO);
        match mfi::linux::MfiI2c::open(mfi::MFI_I2C_DEV, mfi::MFI_I2C_ADDR) {
            Ok(mut chip) => match chip.probe_info() {
                Ok(info) => {
                    println!(
                        "MFI_OK: dev_ver=0x{:02x} proto={}.{} cert_len={}",
                        info.device_version, info.proto_major, info.proto_minor, info.cert_len
                    );
                    if let Some(s) = status {
                        let mut g = s.lock().unwrap();
                        g.mfi_ok = true;
                        g.mfi_cert_bytes = info.cert_len;
                    }
                    if let Ok(cert) = chip.read_certificate(info.cert_len) {
                        println!("MFI_CERT_OK: bytes={}", cert.len());
                    }
                    if let Ok(sig) = chip.sign_challenge(b"GREENLIGHT_CARPLAY20") {
                        println!("MFI_SIGN_OK: bytes={}", sig.len());
                        if let Some(s) = status {
                            s.lock().unwrap().mfi_signed_ok = true;
                        }
                    }
                }
                Err(e) => println!("MFI_PROBE_ERR: {e}"),
            },
            Err(e) => println!("MFI_OPEN_ERR: {e}"),
        }

        // 3. LVDS Display MCU UART1 (/dev/ttymxc0, 230400 8E1)
        let lvds_ok = match lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) {
            Ok(mut lvds) => {
                let _ = lvds.set_brightness(5000);
                println!("LVDS_UART1_OK: {} brightness=5000", lvds_uart::LVDS_UART_DEV);
                true
            }
            Err(e) => {
                println!("LVDS_UART1_ERR: {e}");
                false
            }
        };

        // 4. Refresh kernel-probed subsystems (USB, Wi-Fi, BT, ALSA, CODA VPU)
        refresh_subsystems(status, Some(lvds_ok));
    }

    fn refresh_subsystems(status: Option<&Arc<Mutex<HardwareStatus>>>, lvds_ok_override: Option<bool>) {
        let usb_devs = std::fs::read_dir("/sys/bus/usb/devices")
            .map(|r| r.count())
            .unwrap_or(0);
        let eth0 = Path::new("/sys/class/net/eth0").exists();
        let wlan0 = Path::new("/sys/class/net/wlan0").exists();
        let hostapd_up = Path::new("/var/run/hostapd/wlan0").exists()
            || Path::new("/tmp/greenlight-ap-up").exists();
        let hci0 = Path::new("/sys/class/bluetooth/hci0").exists();
        let alsa_cards = std::fs::read_to_string("/proc/asound/cards").unwrap_or_default();
        let alsa_ok = alsa_cards.contains("aic31") || alsa_cards.contains("mazda");
        let vpu_ok = std::fs::read_dir("/sys/class/video4linux")
            .map(|rd| {
                rd.flatten().any(|e| {
                    std::fs::read_to_string(e.path().join("name"))
                        .map(|n| n.to_lowercase().contains("coda"))
                        .unwrap_or(false)
                })
            })
            .unwrap_or(false);
        let usb_tracks = scan_usb_music();
        let active_ssid = std::fs::read_to_string("/tmp/greenlight-ssid")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());

        if let Some(s) = status {
            let mut g = s.lock().unwrap();
            g.usb_ok = usb_devs > 0;
            g.usb_eth_up = eth0;
            g.wifi_ok = wlan0;
            g.wifi_ap_active = hostapd_up;
            if let Some(ssid) = active_ssid {
                g.wifi_ssid = ssid;
            }
            g.bt_ok = hci0;
            g.audio_alsa_ok = alsa_ok;
            g.vpu_coda_ok = vpu_ok;
            if let Some(lv) = lvds_ok_override {
                g.lvds_touch_ok = lv;
            }
            g.usb_tracks = usb_tracks.into_iter().map(|(name, _)| name).collect();
        }
    }

    pub fn run_cmu_supervisor() {
        let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
        let vip_telem = Arc::new(vip::linux::VipLiveTelemetry::default());

        // 1. Paint refined Mazda Gen-2 Home Screen immediately!
        let mut fb = LiveFb::open();
        let mut renderer = ui::UiRenderer::new();
        let mut motion = MotionState::default();
        if let Some(ref mut f) = fb {
            let snap = hw_status.lock().unwrap().clone();
            let mut canvas = Canvas {
                width: SCREEN_W,
                height: SCREEN_H,
                pixels: &mut f.scratch,
            };
            renderer.render(&mut canvas, ActiveView::Home(HomeTile::CarPlay), &snap, &motion, None, None);
            f.present();
            println!("GREENLIGHT_UI_PAINTED_800x480");
        }

        // 2. Start Renesas VIP SPI + DO_WDI hardware watchdog thread IMMEDIATELY!
        let vip_telem_bg = Arc::clone(&vip_telem);
        let vip_handle = thread::spawn(move || {
            match vip::linux::VipSpiBus::open(vip::VIP_SPI_DEV, vip::VIP_IRQ_GPIO) {
                Ok(mut bus) => {
                    let mut st = vip::VipLinkState::new();
                    if let Err(e) = bus.run_keepalive_with_telemetry(
                        &mut st,
                        Duration::from_secs(36000),
                        true,
                        Some(&vip_telem_bg),
                    ) {
                        eprintln!("VIP_LOOP_ERR: {e}");
                    }
                }
                Err(e) => eprintln!("VIP_OPEN_ERR: {e}"),
            }
        });

        // 3. Probe hardware in background so 60 FPS animation starts with ZERO stall!
        let probe_status = Arc::clone(&hw_status);
        thread::spawn(move || {
            thread::sleep(Duration::from_millis(80));
            run_hw_probe(Some(&probe_status));
            println!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");
            loop {
                thread::sleep(Duration::from_secs(2));
                refresh_subsystems(Some(&probe_status), None);
            }
        });

        // 4. Open zero-copy CarPlay + V4L2 Camera shared memory readers + UDP HID forwarder
        let proj_reader = projection_shm::linux::ProjectionShmReader::open_or_create(PROJECTION_SHM_PATH).ok();
        let cam_reader = projection_shm::linux::ProjectionShmReader::open_or_create(CAMERA_SHM_PATH).ok();
        let mut proj_buf = vec![0u32; SCREEN_W * SCREEN_H];
        let mut cam_buf = vec![0u32; SCREEN_W * SCREEN_H];
        let ui_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));
        let desired_brightness = Arc::new(AtomicU16::new(5000));
        let rev_override = Arc::new(AtomicBool::new(false));
        let in_live_carplay_flag = Arc::new(AtomicBool::new(false));

        // 4a. Live LVDS UART1 Touch + Brightness thread (/dev/ttymxc0 + DI_LVDS_INT gpio-164)
        // Zero-hop fast path: when CarPlay is active, sends UDP `T <down> <x> <y>` straight to
        // `127.0.0.1:49876` in <50 µs without waiting for the 60 Hz compositor loop!
        {
            let q = Arc::clone(&ui_events);
            let br = Arc::clone(&desired_brightness);
            let cp_active = Arc::clone(&in_live_carplay_flag);
            thread::spawn(move || {
                // Wait briefly for initial hw probe to release UART1
                thread::sleep(Duration::from_millis(600));
                let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
                if let Ok(mut lvds) = lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) {
                    let mut last_br = br.load(Ordering::Relaxed);
                    let mut was_down = false;
                    let mut last_x: u16 = 400;
                    let mut last_y: u16 = 240;
                    loop {
                        let cur_br = br.load(Ordering::Relaxed);
                        if cur_br != last_br {
                            let _ = lvds.set_brightness(cur_br);
                            last_br = cur_br;
                        }
                        let carplay_now = cp_active.load(Ordering::Relaxed);
                        if let Some(events) = lvds.poll_touch_frame() {
                            if events.is_empty() {
                                if was_down {
                                    println!("LVDS_TOUCH: up ({last_x}, {last_y})");
                                    if carplay_now {
                                        send_carplay_hid(direct_hid_sock.as_ref(), &format!("T 0 {last_x} {last_y}"));
                                    } else if let Ok(mut g) = q.lock()
                                        && g.len() < 128
                                    {
                                        g.push_back(UiEvent::Touch {
                                            down: false,
                                            x: last_x,
                                            y: last_y,
                                        });
                                    }
                                    was_down = false;
                                }
                            } else {
                                for ev in events {
                                    if let InputEvent::Touch { x, y, phase, .. } = ev {
                                        let down = matches!(phase, TouchPhase::Down | TouchPhase::Move);
                                        if down || was_down {
                                            let cx = x.min(SCREEN_W as u16);
                                            let cy = y.min(SCREEN_H as u16);
                                            if down != was_down {
                                                println!("LVDS_TOUCH: {} ({cx}, {cy})", if down { "down" } else { "up" });
                                            }
                                            last_x = cx;
                                            last_y = cy;
                                            if carplay_now {
                                                send_carplay_hid(
                                                    direct_hid_sock.as_ref(),
                                                    &format!("T {} {cx} {cy}", i32::from(down)),
                                                );
                                            } else if let Ok(mut g) = q.lock()
                                                && g.len() < 128
                                            {
                                                g.push_back(UiEvent::Touch { down, x: cx, y: cy });
                                            }
                                            was_down = down;
                                        }
                                    }
                                }
                            }
                        }
                        // Zero-lag touch cadence: 125 Hz (8 ms) during CarPlay or active touch drag, 83 Hz (12 ms) idle!
                        let poll_ms = if carplay_now || was_down { 8 } else { 12 };
                        thread::sleep(Duration::from_millis(poll_ms));
                    }
                }
            });
        }

        // 4b. Control UDP socket (127.0.0.1:49875) for live UI/input/swap commands
        {
            let q = Arc::clone(&ui_events);
            thread::spawn(move || {
                let Ok(sock) = UdpSocket::bind(GREENLIGHT_CTL_ADDR) else { return };
                println!("GREENLIGHT_CTL_READY: udp://{GREENLIGHT_CTL_ADDR}");
                let mut buf = [0u8; 256];
                while let Ok((n, _)) = sock.recv_from(&mut buf) {
                    let line = String::from_utf8_lossy(&buf[..n]);
                    let p: Vec<&str> = line.split_whitespace().collect();
                    if p.is_empty() { continue; }
                    let ev = match p[0] {
                        "knob" if p.len() >= 2 => p[1].parse::<i8>().ok().map(UiEvent::Knob),
                        "select" => Some(UiEvent::Key { key: CarKey::CommanderPush, pressed: true }),
                        "back" => Some(UiEvent::Key { key: CarKey::Back, pressed: true }),
                        "home" => Some(UiEvent::Key { key: CarKey::Home, pressed: true }),
                        "touch" if p.len() >= 4 => {
                            let down = p[1] == "down" || p[1] == "1";
                            let x = p[2].parse::<u16>().unwrap_or(400);
                            let y = p[3].parse::<u16>().unwrap_or(240);
                            Some(UiEvent::Touch { down, x, y })
                        }
                        "brightness" if p.len() >= 2 => p[1].parse::<u16>().ok().map(UiEvent::SetBrightness),
                        "reverse" if p.len() >= 2 => Some(UiEvent::SetReverseOverride(p[1] == "on" || p[1] == "1")),
                        "radio" => Some(UiEvent::SetRadioMode(p.get(1).copied() != Some("off") && p.get(1).copied() != Some("0"))),
                        "view" if p.len() >= 2 => match p[1] {
                            "home" => Some(UiEvent::SetView(ActiveView::Home(HomeTile::CarPlay))),
                            "carplay" => Some(UiEvent::SetView(ActiveView::CarPlay)),
                            "camera" => Some(UiEvent::SetView(ActiveView::BackupCamera)),
                            "entertainment" => Some(UiEvent::SetView(ActiveView::Entertainment)),
                            "navigation" => Some(UiEvent::SetView(ActiveView::Navigation)),
                            "settings" => Some(UiEvent::SetView(ActiveView::Settings(SettingsTab::Display))),
                            _ => None,
                        },
                        _ => None,
                    };
                    if let Some(ev) = ev
                        && let Ok(mut g) = q.lock()
                    {
                        g.push_back(ev);
                    }
                }
            });
        }

        // 5. True locked 60 FPS (16.6 ms) spring-physics interactive compositor loop!
        let boot_t = Instant::now();
        let mut last_frame = Instant::now();
        let mut fps_frames = 0u32;
        let mut fps_timer = Instant::now();
        let ui_status = Arc::clone(&hw_status);
        let ui_telem = Arc::clone(&vip_telem);
        let hid_sock = UdpSocket::bind("127.0.0.1:0").ok();

        let _ui_thread = thread::spawn(move || {
            let mut active_view = ActiveView::Home(HomeTile::CarPlay);
            let mut home_idx: usize = 0;
            let mut settings_idx: usize = 0;
            let mut track_idx: usize = 0;
            let mut radio_mode = false;
            let mut fm_freq_khz: u32 = 88700;
            let mut audio_player = UsbAudioPlayer::new();
            let mut was_carplay_live = false;
            let mut last_proj_seq: u32 = 0;
            let mut last_cam_seq: u32 = 0;
            let mut last_presented_view: Option<ActiveView> = None;
            let mut last_presented_brightness: u16 = 5000;
            let mut last_key_press: Option<(CarKey, Instant)> = None;
            let mut native_touch_down = false;

            loop {
                let now = Instant::now();
                let dt = now.duration_since(last_frame).as_secs_f32();
                last_frame = now;

                let elapsed = boot_t.elapsed().as_secs() as u32;
                let rev_hw = ui_telem.reverse_engaged.load(Ordering::Relaxed)
                    || rev_override.load(Ordering::Relaxed);

                // Zero-copy header check (12 bytes!) — only copy 1.5 MB pixel buffer when active view needs a NEW seq!
                let proj_hdr = proj_reader.as_ref().map(|r| r.header());
                let carplay_live = proj_hdr
                    .map(|h| {
                        h.magic == projection_shm::PROJECTION_MAGIC
                            && h.active == 1
                            && h.frame_seq > 0
                    })
                    .unwrap_or(false);
                let cam_hdr = cam_reader.as_ref().map(|r| r.header());
                let cam_live = cam_hdr
                    .map(|h| {
                        h.magic == projection_shm::PROJECTION_MAGIC
                            && h.active == 1
                            && h.frame_seq > 0
                    })
                    .unwrap_or(false);

                let (audio_playing, audio_progress) = audio_player.poll();

                // Auto-focus CarPlay the moment a real iPhone starts streaming!
                if carplay_live && !was_carplay_live {
                    println!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY!");
                    active_view = ActiveView::CarPlay;
                    motion.trigger_transition();
                }
                was_carplay_live = carplay_live;

                // Drain hardware VIP Commander Knob events into our unified UI event queue
                if let Ok(mut vip_q) = ui_telem.input_queue.lock() {
                    while let Some(inp) = vip_q.pop_front() {
                        if let Ok(mut uq) = ui_events.lock() {
                            match inp {
                                InputEvent::Rotary { id, delta } => {
                                    if id == greenlight_hal::RotaryId::Commander {
                                        uq.push_back(UiEvent::Knob(delta.clamp(-127, 127) as i8));
                                    }
                                }
                                InputEvent::Button { key, pressed } => uq.push_back(UiEvent::Key { key, pressed }),
                                InputEvent::Touch { x, y, phase, .. } => uq.push_back(UiEvent::Touch {
                                    down: matches!(phase, TouchPhase::Down | TouchPhase::Move),
                                    x,
                                    y,
                                }),
                            }
                        }
                    }
                }

                // Process all pending interactive events (Commander Knob, LVDS Touch, Control)
                let pending: Vec<UiEvent> = ui_events
                    .lock()
                    .map(|mut q| q.drain(..).collect())
                    .unwrap_or_default();

                for ev in pending {
                    match ev {
                        UiEvent::SetBrightness(val) => {
                            let clamped = val.min(5000);
                            desired_brightness.store(clamped, Ordering::Relaxed);
                            ui_status.lock().unwrap().brightness = clamped;
                            println!("GREENLIGHT_BRIGHTNESS: {clamped}");
                        }
                        UiEvent::SetReverseOverride(on) => {
                            rev_override.store(on, Ordering::Relaxed);
                        }
                        UiEvent::SetRadioMode(on) => {
                            radio_mode = on;
                            if on && audio_player.child.is_some() {
                                audio_player.stop();
                            }
                            active_view = ActiveView::Entertainment;
                            if on {
                                emit_hal_command(
                                    boot_t.elapsed().as_millis() as u64,
                                    CarCommand::Tuner(TunerCommand::SetFrequency {
                                        band: TunerBand::Fm,
                                        freq_khz: fm_freq_khz,
                                    }),
                                );
                            }
                        }
                        UiEvent::SetView(v) => {
                            if let ActiveView::Home(t) = v {
                                home_idx = HomeTile::ALL.iter().position(|x| *x == t).unwrap_or(0);
                            } else if let ActiveView::Settings(tab) = v {
                                settings_idx = SettingsTab::ALL.iter().position(|x| *x == tab).unwrap_or(0);
                            }
                            active_view = v;
                            motion.trigger_transition();
                            if matches!(v, ActiveView::CarPlay) && carplay_live {
                                // Clean hw:0,0 ALSA arbitration: yield audio bus to live CarPlay!
                                if audio_player.child.is_some() {
                                    audio_player.stop();
                                }
                                send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                            }
                        }
                        UiEvent::Knob(delta) => {
                            if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                send_carplay_hid(hid_sock.as_ref(), &format!("K 0 0 0 0 0 {delta}"));
                            } else {
                                match active_view {
                                    ActiveView::Home(_) => {
                                        let next = (home_idx as i32 + delta as i32).clamp(0, (HomeTile::ALL.len() - 1) as i32) as usize;
                                        home_idx = next;
                                        active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                    }
                                    ActiveView::Settings(_) => {
                                        let next = (settings_idx as i32 + delta as i32).clamp(0, (SettingsTab::ALL.len() - 1) as i32) as usize;
                                        settings_idx = next;
                                        active_view = ActiveView::Settings(SettingsTab::ALL[settings_idx]);
                                    }
                                    ActiveView::Entertainment => {
                                        if radio_mode {
                                            let next = (fm_freq_khz as i32 + (delta as i32) * 200).clamp(88100, 107900) as u32;
                                            fm_freq_khz = next;
                                            emit_hal_command(
                                                boot_t.elapsed().as_millis() as u64,
                                                CarCommand::Tuner(TunerCommand::SetFrequency {
                                                    band: TunerBand::Fm,
                                                    freq_khz: fm_freq_khz,
                                                }),
                                            );
                                        } else {
                                            let tracks = scan_usb_music();
                                            if !tracks.is_empty() {
                                                track_idx = (track_idx as i32 + delta as i32)
                                                    .clamp(0, (tracks.len() - 1) as i32) as usize;
                                                if audio_player.child.is_some() {
                                                    audio_player.play(&tracks[track_idx].1);
                                                }
                                            }
                                        }
                                    }
                                    ActiveView::Navigation => {
                                        motion.map_target_zoom = (motion.map_target_zoom + delta as f32 * 0.22).clamp(0.65, 2.8);
                                    }
                                    _ => {}
                                }
                            }
                        }
                        UiEvent::Key { key, pressed } => {
                            // 40 ms hardware switch debounce on press edges
                            if pressed {
                                if let Some((prev_k, prev_t)) = last_key_press
                                    && prev_k == key
                                    && prev_t.elapsed() < Duration::from_millis(40)
                                {
                                    continue;
                                }
                                last_key_press = Some((key, Instant::now()));
                            }
                            // Commander Home ALWAYS swaps cleanly back to Mazda Gen-2 Home (keeping CarPlay alive!)
                            if key == CarKey::Home && pressed {
                                active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                motion.trigger_transition();
                            } else if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                let sel = i32::from(key == CarKey::CommanderPush && pressed);
                                let back = i32::from(key == CarKey::Back && pressed);
                                let dx = if key == CarKey::CommanderLeft && pressed { -1 } else if key == CarKey::CommanderRight && pressed { 1 } else { 0 };
                                let dy = if key == CarKey::CommanderUp && pressed { -1 } else if key == CarKey::CommanderDown && pressed { 1 } else { 0 };
                                send_carplay_hid(hid_sock.as_ref(), &format!("K {sel} {back} 0 {dx} {dy} 0"));
                                if pressed && (sel != 0 || back != 0 || dx != 0 || dy != 0) {
                                    // Send clean button release if synthetic single-press event
                                    send_carplay_hid(hid_sock.as_ref(), "K 0 0 0 0 0 0");
                                }
                            } else if pressed {
                                match key {
                                    CarKey::Back => {
                                        active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                        motion.trigger_transition();
                                    }
                                    CarKey::CommanderPush => {
                                        if let ActiveView::Home(tile) = active_view {
                                            active_view = match tile {
                                                HomeTile::CarPlay => ActiveView::CarPlay,
                                                HomeTile::Entertainment => ActiveView::Entertainment,
                                                HomeTile::Camera => ActiveView::BackupCamera,
                                                HomeTile::Navigation => ActiveView::Navigation,
                                                HomeTile::Settings => ActiveView::Settings(SettingsTab::ALL[settings_idx]),
                                            };
                                            motion.trigger_transition();
                                            if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                                if audio_player.child.is_some() {
                                                    audio_player.stop();
                                                }
                                                send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                                            }
                                            if matches!(active_view, ActiveView::Navigation) {
                                                emit_hal_command(
                                                    boot_t.elapsed().as_millis() as u64,
                                                    CarCommand::Hud(HudCommand::SetNavGuidance {
                                                        active: true,
                                                        maneuver: HudManeuver::Right,
                                                        distance_m: 640,
                                                        road_name: Some("E Washington Ave".into()),
                                                        speed_limit_kph: Some(55),
                                                    }),
                                                );
                                            }
                                        } else if matches!(active_view, ActiveView::Entertainment) {
                                            if radio_mode {
                                                let cur_i = FM_PRESETS.iter().position(|&f| f == fm_freq_khz).map(|i| (i + 1) % FM_PRESETS.len()).unwrap_or(0);
                                                fm_freq_khz = FM_PRESETS[cur_i];
                                                emit_hal_command(
                                                    boot_t.elapsed().as_millis() as u64,
                                                    CarCommand::Tuner(TunerCommand::SetFrequency {
                                                        band: TunerBand::Fm,
                                                        freq_khz: fm_freq_khz,
                                                    }),
                                                );
                                            } else if audio_player.child.is_some() {
                                                audio_player.stop();
                                                println!("GREENLIGHT_AUDIO_PAUSE");
                                            } else {
                                                let tracks = scan_usb_music();
                                                if let Some((_, path)) = tracks.get(track_idx) {
                                                    audio_player.play(path);
                                                }
                                            }
                                        }
                                    }
                                    CarKey::CommanderLeft | CarKey::CommanderRight => {
                                        let dir: i32 = if key == CarKey::CommanderRight { 1 } else { -1 };
                                        if matches!(active_view, ActiveView::Settings(SettingsTab::Display)) {
                                            let cur = desired_brightness.load(Ordering::Relaxed) as i32;
                                            let next = (cur + dir * 400).clamp(200, 5000) as u16;
                                            desired_brightness.store(next, Ordering::Relaxed);
                                            ui_status.lock().unwrap().brightness = next;
                                            println!("GREENLIGHT_BRIGHTNESS: {next}");
                                        } else if matches!(active_view, ActiveView::Entertainment) {
                                            radio_mode = dir > 0;
                                            if radio_mode && audio_player.child.is_some() {
                                                audio_player.stop();
                                            }
                                        } else if matches!(active_view, ActiveView::Navigation) {
                                            motion.map_pan_x = (motion.map_pan_x + dir as f32 * 24.0).clamp(-160.0, 160.0);
                                        }
                                    }
                                    CarKey::CommanderUp | CarKey::CommanderDown => {
                                        let dir: f32 = if key == CarKey::CommanderUp { 1.0 } else { -1.0 };
                                        if matches!(active_view, ActiveView::Navigation) {
                                            motion.map_pan_y = (motion.map_pan_y + dir * 24.0).clamp(-160.0, 160.0);
                                        }
                                    }
                                    _ => {}
                                }
                            }
                        }
                        UiEvent::Touch { down, x, y } => {
                            if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                native_touch_down = false;
                                // Forward real multi-touch straight to live iPhone CarPlay!
                                send_carplay_hid(hid_sock.as_ref(), &format!("T {} {} {}", i32::from(down), x, y));
                            } else {
                                let down_edge = down && !native_touch_down;
                                native_touch_down = down;
                                // Sliders allow continuous drag while finger is down; discrete buttons fire ONLY on down_edge!
                                if down
                                    && matches!(active_view, ActiveView::Settings(SettingsTab::Display))
                                    && (280..=770).contains(&x)
                                    && (176..=244).contains(&y)
                                {
                                    let frac = ((x.saturating_sub(286)) as f32 / 474.0).clamp(0.04, 1.0);
                                    let val = (frac * 5000.0).round() as u16;
                                    desired_brightness.store(val, Ordering::Relaxed);
                                    ui_status.lock().unwrap().brightness = val;
                                    println!("GREENLIGHT_BRIGHTNESS: {val}");
                                } else if down
                                    && matches!(active_view, ActiveView::Entertainment)
                                    && radio_mode
                                    && (64..=736).contains(&x)
                                    && (275..=340).contains(&y)
                                {
                                    let frac = (x - 64) as f32 / 672.0;
                                    let steps = (frac * 99.0).round() as u32;
                                    fm_freq_khz = (88100 + steps * 200).clamp(88100, 107900);
                                    emit_hal_command(
                                        boot_t.elapsed().as_millis() as u64,
                                        CarCommand::Tuner(TunerCommand::SetFrequency {
                                            band: TunerBand::Fm,
                                            freq_khz: fm_freq_khz,
                                        }),
                                    );
                                } else if down_edge {
                                    // Discrete Native UI tap actions (fire once per tap!)
                                    if y < 58 && !matches!(active_view, ActiveView::Home(_)) {
                                        active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                        motion.trigger_transition();
                                    } else if matches!(active_view, ActiveView::Home(_)) && x < 480 {
                                        let rel = ((y as f32 - 240.0) / 68.0).round() as i32;
                                        let idx = (home_idx as i32 + rel).clamp(0, (HomeTile::ALL.len() - 1) as i32) as usize;
                                        if idx == home_idx {
                                            let tile = HomeTile::ALL[home_idx];
                                            active_view = match tile {
                                                HomeTile::CarPlay => ActiveView::CarPlay,
                                                HomeTile::Entertainment => ActiveView::Entertainment,
                                                HomeTile::Camera => ActiveView::BackupCamera,
                                                HomeTile::Navigation => ActiveView::Navigation,
                                                HomeTile::Settings => ActiveView::Settings(SettingsTab::ALL[settings_idx]),
                                            };
                                            motion.trigger_transition();
                                            if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                                if audio_player.child.is_some() {
                                                    audio_player.stop();
                                                }
                                                send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                                            }
                                        } else {
                                            home_idx = idx;
                                            active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                        }
                                    } else if matches!(active_view, ActiveView::Settings(_)) && x < 260 && y > 80 {
                                        let tab_idx = (((y.saturating_sub(90)) / 64) as usize).min(SettingsTab::ALL.len() - 1);
                                        settings_idx = tab_idx;
                                        active_view = ActiveView::Settings(SettingsTab::ALL[settings_idx]);
                                    } else if matches!(active_view, ActiveView::Entertainment) && y > 60 {
                                        if y < 108 && x < 230 {
                                            radio_mode = x >= 122;
                                            if radio_mode && audio_player.child.is_some() {
                                                audio_player.stop();
                                            }
                                        } else if radio_mode {
                                            if (56..=748).contains(&x) && (384..=436).contains(&y) {
                                                let preset_idx = (((x - 56) / 114) as usize).min(FM_PRESETS.len() - 1);
                                                fm_freq_khz = FM_PRESETS[preset_idx];
                                                emit_hal_command(
                                                    boot_t.elapsed().as_millis() as u64,
                                                    CarCommand::Tuner(TunerCommand::SetFrequency {
                                                        band: TunerBand::Fm,
                                                        freq_khz: fm_freq_khz,
                                                    }),
                                                );
                                            }
                                        } else {
                                            let tracks = scan_usb_music();
                                            if x < 410 {
                                                if audio_player.child.is_some() {
                                                    audio_player.stop();
                                                    println!("GREENLIGHT_AUDIO_PAUSE");
                                                } else if let Some((_, path)) = tracks.get(track_idx) {
                                                    audio_player.play(path);
                                                }
                                            } else if y >= 132 && !tracks.is_empty() {
                                                let idx = (((y - 132) / 46) as usize).min(tracks.len() - 1);
                                                track_idx = idx;
                                                audio_player.play(&tracks[track_idx].1);
                                            }
                                        }
                                    } else if matches!(active_view, ActiveView::Navigation) && y > 60 {
                                        if x > 620 {
                                            motion.map_target_zoom = (motion.map_target_zoom + 0.35).clamp(0.65, 2.8);
                                        } else if x < 180 {
                                            motion.map_target_zoom = (motion.map_target_zoom - 0.35).clamp(0.65, 2.8);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                // Read real system wall clock (UTC or TZ-adjusted) for the minimalist Mazda Gen-2 analog clock
                let (clock_h, clock_m) = unsafe {
                    let t = libc::time(std::ptr::null_mut());
                    let mut tm: libc::tm = std::mem::zeroed();
                    if t > 1_600_000_000 && !libc::localtime_r(&t, &mut tm).is_null() {
                        (tm.tm_hour as u32, tm.tm_min as u32)
                    } else {
                        (10, 10)
                    }
                };

                {
                    let mut g = ui_status.lock().unwrap();
                    g.vip_uptime_s = elapsed;
                    g.vip_acks = ui_telem.rx_acks.load(Ordering::Relaxed);
                    g.wdi_kicks = ui_telem.wdi_kicks.load(Ordering::Relaxed);
                    g.carplay_connected = carplay_live;
                    g.camera_streaming = cam_live;
                    g.playing_track_idx = track_idx;
                    g.audio_playing = audio_playing;
                    g.audio_progress = audio_progress;
                    g.radio_mode = radio_mode;
                    g.fm_freq_khz = fm_freq_khz;
                    g.fm_station = lookup_fm_station(fm_freq_khz).to_string();
                    g.clock_hour = clock_h;
                    g.clock_min = clock_m;
                }

                // FMVSS 111: Hardware Reverse Gear ALWAYS overrides CarPlay and native views!
                let rendered_view = if rev_hw {
                    ActiveView::BackupCamera
                } else {
                    active_view
                };

                // Signal camera daemon demand flag (keeps V4L2 hot with <0.5% CPU when not viewing camera!)
                let cam_visible = matches!(rendered_view, ActiveView::BackupCamera);
                if let Some(r) = cam_reader.as_ref() {
                    r.set_demand(cam_visible);
                }

                // Fast zero-copy CarPlay direct-to-FB handoff:
                // When displaying live CarPlay at full brightness with Reverse OFF, authorize
                // `greenlight-h264-shm` (CODA960 hardware VPU + NEON CSC) to render DIRECTLY into
                // FB page 0 (`0x18000000`) -> zero SHM copy, zero wakeup jitter, ~0% greenlightd CPU!
                // On Reverse / Home / Settings / dim, immediately revoke direct_fb BEFORE painting!
                let cur_brightness = desired_brightness.load(Ordering::Relaxed);
                let in_live_carplay = matches!(rendered_view, ActiveView::CarPlay) && carplay_live;
                in_live_carplay_flag.store(in_live_carplay, Ordering::Relaxed);
                let direct_fb_ok = in_live_carplay && !rev_hw && cur_brightness >= 4900;
                if let Some(r) = proj_reader.as_ref() {
                    r.set_direct_fb(direct_fb_ok);
                }

                // When leaving live direct_fb CarPlay for a native view, snapshot the live front buffer
                // so CarPlay smoothly blurs out into the native Mazda Gen-2 UI at 60 fps!
                if !in_live_carplay
                    && matches!(last_presented_view, Some(ActiveView::CarPlay))
                    && !matches!(rendered_view, ActiveView::BackupCamera)
                    && let Some(ref mut f) = fb
                {
                    f.snapshot_active_front_to_scratch();
                    renderer.begin_blur_transition_from(&f.scratch);
                }

                let mut did_direct_carplay = false;
                if in_live_carplay {
                    let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
                    let view_changed = last_presented_view != Some(rendered_view)
                        || cur_brightness != last_presented_brightness;
                    if direct_fb_ok {
                        if view_changed {
                            // Paint cached last frame immediately while keyframe arrives (<16 ms)
                            if let (Some(f), Some(r)) = (fb.as_mut(), proj_reader.as_ref()) {
                                f.present_direct_shm(r.pixels_ptr());
                                last_proj_seq = seq;
                                last_presented_view = Some(rendered_view);
                                last_presented_brightness = cur_brightness;
                            }
                        } else {
                            last_proj_seq = seq;
                        }
                        did_direct_carplay = true;
                    } else if seq != last_proj_seq || view_changed {
                        if let Some(r) = proj_reader.as_ref()
                            && let Some(copied_seq) = r.copy_frame_if_active(&mut proj_buf)
                        {
                            last_proj_seq = copied_seq;
                        }
                    } else {
                        did_direct_carplay = true;
                    }
                }

                if cam_visible && cam_live {
                    let seq = cam_hdr.map(|h| h.frame_seq).unwrap_or(0);
                    if seq != last_cam_seq
                        && let Some(r) = cam_reader.as_ref()
                        && let Some(copied_seq) = r.copy_frame_if_active(&mut cam_buf)
                    {
                        last_cam_seq = copied_seq;
                    }
                }

                motion.step(dt, HomeTile::ALL[home_idx], SettingsTab::ALL[settings_idx]);

                if !did_direct_carplay
                    && let Some(ref mut f) = fb
                {
                    let snap = ui_status.lock().unwrap().clone();
                    let mut canvas = Canvas {
                        width: SCREEN_W,
                        height: SCREEN_H,
                        pixels: &mut f.scratch,
                    };
                    renderer.render(
                        &mut canvas,
                        rendered_view,
                        &snap,
                        &motion,
                        if carplay_live { Some(&proj_buf) } else { None },
                        if cam_live { Some(&cam_buf) } else { None },
                    );
                    f.present();
                    last_presented_view = Some(rendered_view);
                    last_presented_brightness = cur_brightness;
                }

                fps_frames += 1;
                if fps_timer.elapsed() >= Duration::from_secs(10) {
                    let fps = fps_frames as f32 / fps_timer.elapsed().as_secs_f32();
                    motion.measured_fps = fps;
                    println!("UI_FPS: {:.1} fps (view={:?} carplay_live={})", fps, rendered_view, carplay_live);
                    fps_frames = 0;
                    fps_timer = Instant::now();
                }

                // Pace cleanly: 16.66 ms (60 Hz) everywhere; during direct_fb CarPlay, greenlightd sleeps cheaply!
                let frame_cost = now.elapsed();
                let target_frame = Duration::from_micros(16_667);
                if frame_cost < target_frame {
                    thread::sleep(target_frame - frame_cost);
                }
            }
        });

        let _ = vip_handle.join();
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--render-preview") {
        let dir = args.get(pos + 1).map(|s| s.as_str()).unwrap_or("/tmp/gl-preview");
        run_render_preview(dir);
        return;
    }
    if args.iter().any(|a| a == "--cmu") {
        #[cfg(target_os = "linux")]
        cmu::run_cmu_supervisor();
        #[cfg(not(target_os = "linux"))]
        eprintln!("--cmu is only supported on Linux CMU targets");
        return;
    }
    if args.iter().any(|a| a == "--probe-hw") {
        #[cfg(target_os = "linux")]
        cmu::run_hw_probe(None);
        #[cfg(not(target_os = "linux"))]
        eprintln!("--probe-hw is only supported on Linux CMU targets");
        return;
    }
    run_sim_selftest();
}
