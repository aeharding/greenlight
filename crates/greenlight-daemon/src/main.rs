//! `greenlightd` — Greenlight OS System Supervisor, 60 FPS DRM/KMS Compositor & Silicon HAL
//!
//! Modes:
//! - `--sim`: Desktop simulator self-test verifying Open Car HAL + safety camera override.
//! - `--render-preview <dir>`: Render pixel-exact 800×480 PPM previews of the Mazda Gen-2 UI on host.
//! - `--probe-hw` (Linux/CMU): Probes ADV7180, Apple MFi 2.0C, Audio, BT, Wi-Fi, VPU, USB, Touch.
//! - `--cmu` (Linux/CMU): Full 60 FPS DRM/KMS supervisor with DO_WDI + Renesas VIP SPI keepalive,
//!   zero-flood LVDS UART1 multi-touch + brightness, zero-copy CODA960 DMABUF YUV420 CarPlay
//!   hardware overlay, and unconditional FMVSS 111 Backup Camera preemption.

#[macro_use]
mod log_ts;
mod health;
mod kodo_host;
mod maps;
mod media;
mod multitouch;
mod pairing;
mod persistence;
mod postdrive;
mod prewake;
mod reverse_gpio;
mod subsystems;
mod vehicle_hal;
#[cfg(target_os = "linux")]
mod display;
#[cfg(target_os = "linux")]
mod input;
#[cfg(target_os = "linux")]
mod probe;
#[cfg(target_os = "linux")]
mod supervisor;
#[cfg(target_os = "linux")]
mod video_ipc;
#[cfg(target_os = "linux")]
mod vip_loop;

use greenlight_compositor::ui::{self, ActiveView, HardwareStatus, HomeTile, SettingsTab};
use greenlight_compositor::Canvas;
#[cfg(not(target_arch = "arm"))]
use greenlight_compositor::{ActiveSurface, CompositorState};
#[cfg(not(target_arch = "arm"))]
use greenlight_hal::{CarCommand, CarHal, PowerCommand, ProjectionKind};
#[cfg(not(target_arch = "arm"))]
use greenlight_hal_sim::SimHal;

#[cfg(not(target_arch = "arm"))]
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
    let mut pixels = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
    let cases = [
        ("home-carplay.ppm", ActiveView::Home(HomeTile::CarPlay)),
        ("home-camera.ppm", ActiveView::Home(HomeTile::Camera)),
        ("carplay.ppm", ActiveView::CarPlay),
        ("camera.ppm", ActiveView::BackupCamera),
        ("entertainment.ppm", ActiveView::Entertainment),
        ("navigation.ppm", ActiveView::Navigation),
        ("settings-mazda.ppm", ActiveView::Settings(SettingsTab::MazdaVehicle)),
    ];
    for (name, view) in cases {
        let mut canvas = Canvas {
            width: ui::SCREEN_W,
            height: ui::SCREEN_H,
            pixels: &mut pixels,
        };
        renderer.render(&mut canvas, view, &hw, 60.0, None, None);
        let full = format!("{dir}/{name}");
        write_ppm(&full, &pixels, ui::SCREEN_W, ui::SCREEN_H).unwrap();
    }
    println!("RENDER_PREVIEW_OK: {dir}");
}

fn main() {
    std::panic::set_hook(Box::new(|info| {
        let msg = info.to_string();
        gl_warn!("GREENLIGHTD_PANIC: {msg}");
        let em = greenlight_recorder::FlightEmitter::new("daemon");
        em.emit(greenlight_recorder::FlightEvent::Crash {
            proc_name: "greenlightd".into(),
            detail: msg,
        });
    }));
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--render-preview") {
        let dir = args.get(pos + 1).map(|s| s.as_str()).unwrap_or("/tmp/gl-preview");
        run_render_preview(dir);
        return;
    }
    if args.iter().any(|a| a == "--cmu") {
        #[cfg(target_os = "linux")]
        supervisor::run_cmu_supervisor();
        #[cfg(not(target_os = "linux"))]
        eprintln!("--cmu is only supported on Linux CMU targets");
        return;
    }
    if args.iter().any(|a| a == "--probe-hw") {
        #[cfg(target_os = "linux")]
        probe::run_hw_probe(None, None);
        #[cfg(not(target_os = "linux"))]
        eprintln!("--probe-hw is only supported on Linux CMU targets");
        return;
    }
    #[cfg(not(target_arch = "arm"))]
    run_sim_selftest();
    #[cfg(target_arch = "arm")]
    {
        eprintln!("greenlightd: --sim is only supported on host/desktop builds; pass --cmu or --probe-hw");
        std::process::exit(2);
    }
}
