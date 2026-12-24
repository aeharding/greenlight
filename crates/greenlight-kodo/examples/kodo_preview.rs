//! Headless Real-GPU Offscreen Preview & Visual Verification Harness for Kodo Obsidian v1.3.
//!
//! Creates a real macOS Apple Silicon CGL OpenGL 2.1 offscreen context (zero external crates!),
//! compiles every Kodo GLSL ES 1.00 shader, renders 11 canonical v1.3 screens & transitions
//! at native 800x480 into PNG files, and reports per-frame draw calls, vertex counts, and GPU ms.
//!
//! Usage:
//!   cargo run --release -p greenlight-kodo --example kodo_preview -- /path/to/out_dir

#[cfg(target_os = "macos")]
mod macos_preview {
    use core::ffi::{c_char, c_int, c_void};
    use std::fs::{self, File};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    use greenlight_kodo::msdf::MsdfAtlas;
    use greenlight_kodo::renderer::gl::*;
    use greenlight_kodo::renderer::{KodoRenderer, fill_demo_carplay_rgba, fill_demo_reverse_rgba};
    use greenlight_kodo::state::{
        AudioSource, AudioStream, CAT_DISPLAY, ConfirmKind, HOME_STOP_MAPS, HOME_STOP_SETTINGS,
        HOME_STOP_VEHICLE, HardKey, HudManeuver, KodoEngine, KodoInput, MapGuidanceUiState,
        PairedDeviceUi, Screen, StackStr, TouchEventKind, UsbDriveState, VehicleTab,
    };
    use greenlight_kodo::{SCREEN_H, SCREEN_W};
    use greenlight_maps::{
        ViewportFrame, build_madison_isthmus_store, cull_into_viewport,
        madison_isthmus_sample_route,
    };

    mod cgl_host {
        use super::*;

        type CGLPixelFormatObj = *mut c_void;
        type CGLContextObj = *mut c_void;
        type CGLError = c_int;

        const KCGL_PFA_ACCELERATED: c_int = 73;
        const KCGL_PFA_NO_RECOVERY: c_int = 72;
        const KCGL_PFA_COLOR_SIZE: c_int = 8;
        const KCGL_PFA_ALPHA_SIZE: c_int = 11;
        const KCGL_PFA_OPENGL_PROFILE: c_int = 99;
        const KCGL_OGLP_VERSION_LEGACY: c_int = 0x1000;

        pub struct OffscreenMacGl {
            lib: *mut c_void,
            ctx: CGLContextObj,
        }

        impl OffscreenMacGl {
            pub fn new() -> Result<Self, String> {
                let lib = unsafe {
                    libc::dlopen(
                        c"/System/Library/Frameworks/OpenGL.framework/OpenGL".as_ptr(),
                        libc::RTLD_LAZY,
                    )
                };
                if lib.is_null() {
                    return Err("dlopen(OpenGL.framework) failed".into());
                }

                let choose: unsafe extern "C" fn(
                    *const c_int,
                    *mut CGLPixelFormatObj,
                    *mut c_int,
                ) -> CGLError = unsafe {
                    let sym = libc::dlsym(lib, c"CGLChoosePixelFormat".as_ptr());
                    if sym.is_null() {
                        return Err("Missing CGLChoosePixelFormat".into());
                    }
                    core::mem::transmute(sym)
                };
                let destroy_pf: unsafe extern "C" fn(CGLPixelFormatObj) -> CGLError = unsafe {
                    core::mem::transmute(libc::dlsym(lib, c"CGLDestroyPixelFormat".as_ptr()))
                };
                let create_ctx: unsafe extern "C" fn(
                    CGLPixelFormatObj,
                    CGLContextObj,
                    *mut CGLContextObj,
                ) -> CGLError =
                    unsafe { core::mem::transmute(libc::dlsym(lib, c"CGLCreateContext".as_ptr())) };
                let set_cur: unsafe extern "C" fn(CGLContextObj) -> CGLError = unsafe {
                    core::mem::transmute(libc::dlsym(lib, c"CGLSetCurrentContext".as_ptr()))
                };

                // Try hardware-accelerated Legacy 2.1 first (matches GLSL ES 1.00 / 1.20 directly!),
                // then fall back to generic profile if headless VM has no HW accel.
                let attrs_hw: [c_int; 9] = [
                    KCGL_PFA_OPENGL_PROFILE,
                    KCGL_OGLP_VERSION_LEGACY,
                    KCGL_PFA_COLOR_SIZE,
                    24,
                    KCGL_PFA_ALPHA_SIZE,
                    8,
                    KCGL_PFA_ACCELERATED,
                    KCGL_PFA_NO_RECOVERY,
                    0,
                ];
                let attrs_any: [c_int; 7] = [
                    KCGL_PFA_OPENGL_PROFILE,
                    KCGL_OGLP_VERSION_LEGACY,
                    KCGL_PFA_COLOR_SIZE,
                    24,
                    KCGL_PFA_ALPHA_SIZE,
                    8,
                    0,
                ];

                let mut pf: CGLPixelFormatObj = core::ptr::null_mut();
                let mut npix: c_int = 0;
                let mut err = unsafe { choose(attrs_hw.as_ptr(), &mut pf, &mut npix) };
                if err != 0 || pf.is_null() {
                    err = unsafe { choose(attrs_any.as_ptr(), &mut pf, &mut npix) };
                }
                if err != 0 || pf.is_null() {
                    return Err(format!("CGLChoosePixelFormat failed: err={err}"));
                }

                let mut ctx: CGLContextObj = core::ptr::null_mut();
                let err = unsafe { create_ctx(pf, core::ptr::null_mut(), &mut ctx) };
                unsafe { destroy_pf(pf) };
                if err != 0 || ctx.is_null() {
                    return Err(format!("CGLCreateContext failed: err={err}"));
                }
                let err = unsafe { set_cur(ctx) };
                if err != 0 {
                    return Err(format!("CGLSetCurrentContext failed: err={err}"));
                }

                Ok(Self { lib, ctx })
            }

            pub fn proc_addr(&self, name: &str) -> *const c_void {
                let mut buf = [0u8; 96];
                let n = name.len().min(95);
                buf[..n].copy_from_slice(&name.as_bytes()[..n]);
                unsafe { libc::dlsym(self.lib, buf.as_ptr() as *const c_char) }
            }
        }

        impl Drop for OffscreenMacGl {
            fn drop(&mut self) {
                unsafe {
                    let set_cur: unsafe extern "C" fn(CGLContextObj) -> CGLError =
                        core::mem::transmute(libc::dlsym(
                            self.lib,
                            c"CGLSetCurrentContext".as_ptr(),
                        ));
                    let destroy_ctx: unsafe extern "C" fn(CGLContextObj) -> CGLError =
                        core::mem::transmute(libc::dlsym(self.lib, c"CGLDestroyContext".as_ptr()));
                    set_cur(core::ptr::null_mut());
                    destroy_ctx(self.ctx);
                    libc::dlclose(self.lib);
                }
            }
        }
    }

    fn step_settled(engine: &mut KodoEngine, frames: usize, t: &mut f64) {
        let dt = 1.0f32 / 60.0;
        for _ in 0..frames {
            *t += dt as f64;
            engine.step(dt, *t);
        }
    }

    fn capture_fbo_png(gl: &Gl, fbo: GLuint, path: &PathBuf) -> Result<(), String> {
        let w = SCREEN_W as usize;
        let h = SCREEN_H as usize;
        let mut raw = vec![0u8; w * h * 4];
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.finish)();
            (gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
            (gl.read_pixels)(
                0,
                0,
                SCREEN_W as GLsizei,
                SCREEN_H as GLsizei,
                GL_RGBA,
                GL_UNSIGNED_BYTE,
                raw.as_mut_ptr() as *mut c_void,
            );
        }
        // Flip Y from OpenGL bottom-up to top-down PNG
        let mut flipped = vec![0u8; w * h * 4];
        for y in 0..h {
            let src = (h - 1 - y) * w * 4;
            let dst = y * w * 4;
            flipped[dst..dst + w * 4].copy_from_slice(&raw[src..src + w * 4]);
        }
        write_png_rgba(path, SCREEN_W, SCREEN_H, &flipped)
    }

    /// Zero-dependency valid PNG writer (uncompressed zlib stored blocks — fast & lossless!).
    fn write_png_rgba(path: &PathBuf, width: u32, height: u32, rgba: &[u8]) -> Result<(), String> {
        let mut out = Vec::with_capacity(rgba.len() + 4096);
        out.extend_from_slice(b"\x89PNG\r\n\x1a\n");

        let mut ihdr = Vec::with_capacity(13);
        ihdr.extend_from_slice(&width.to_be_bytes());
        ihdr.extend_from_slice(&height.to_be_bytes());
        ihdr.extend_from_slice(&[8, 6, 0, 0, 0]); // 8-bit RGBA
        push_png_chunk(&mut out, b"IHDR", &ihdr);

        let row_bytes = (width as usize) * 4;
        let mut raw_scanlines = Vec::with_capacity((row_bytes + 1) * (height as usize));
        for y in 0..(height as usize) {
            raw_scanlines.push(0u8); // Filter type 0 (None)
            let row = &rgba[y * row_bytes..(y + 1) * row_bytes];
            raw_scanlines.extend_from_slice(row);
        }

        // Wrap raw scanlines in zlib stored blocks (CMF=0x78, FLG=0x01)
        let mut zlib = Vec::with_capacity(raw_scanlines.len() + 64);
        zlib.push(0x78);
        zlib.push(0x01);
        let mut pos = 0usize;
        while pos < raw_scanlines.len() {
            let chunk_len = (raw_scanlines.len() - pos).min(65535);
            let is_final = if pos + chunk_len >= raw_scanlines.len() {
                1u8
            } else {
                0u8
            };
            zlib.push(is_final);
            let len16 = chunk_len as u16;
            zlib.extend_from_slice(&len16.to_le_bytes());
            zlib.extend_from_slice(&(!len16).to_le_bytes());
            zlib.extend_from_slice(&raw_scanlines[pos..pos + chunk_len]);
            pos += chunk_len;
        }
        let adler = adler32(&raw_scanlines);
        zlib.extend_from_slice(&adler.to_be_bytes());

        push_png_chunk(&mut out, b"IDAT", &zlib);
        push_png_chunk(&mut out, b"IEND", &[]);

        let mut f = File::create(path).map_err(|e| format!("create {}: {e}", path.display()))?;
        f.write_all(&out)
            .map_err(|e| format!("write {}: {e}", path.display()))
    }

    fn push_png_chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        out.extend_from_slice(tag);
        out.extend_from_slice(data);
        let crc = crc32(tag, data);
        out.extend_from_slice(&crc.to_be_bytes());
    }

    fn adler32(data: &[u8]) -> u32 {
        const MOD: u32 = 65521;
        let (mut a, mut b) = (1u32, 0u32);
        for &byte in data {
            a = (a + byte as u32) % MOD;
            b = (b + a) % MOD;
        }
        (b << 16) | a
    }

    fn crc32(tag: &[u8; 4], data: &[u8]) -> u32 {
        let mut crc = 0xffff_ffffu32;
        for &b in tag.iter().chain(data.iter()) {
            crc ^= b as u32;
            for _ in 0..8 {
                crc = if (crc & 1) != 0 {
                    (crc >> 1) ^ 0xedb8_8320
                } else {
                    crc >> 1
                };
            }
        }
        !crc
    }

    pub fn run() -> Result<(), String> {
        let args: Vec<String> = std::env::args().collect();
        let wave29_only = args.get(1).map(String::as_str) == Some("--wave29");
        let wave30_only = args.get(1).map(String::as_str) == Some("--wave30");
        let wave32_only = args.get(1).map(String::as_str) == Some("--wave32");
        let wave32b_only = args.get(1).map(String::as_str) == Some("--wave32b");
        let warnings_only = args.get(1).map(String::as_str) == Some("--warnings");
        let out_dir = if wave29_only || wave30_only || wave32_only || wave32b_only || warnings_only
        {
            args.get(2).map(PathBuf::from).unwrap_or_else(|| {
                PathBuf::from(if warnings_only {
                    "/tmp/warnings-ui-gpu-snaps"
                } else if wave32b_only {
                    "/tmp/kodo-preview-wave32b"
                } else if wave32_only {
                    "/tmp/kodo-preview-wave32"
                } else if wave30_only {
                    "/tmp/kodo-preview-wave30"
                } else {
                    "/tmp/kodo-preview-wave29"
                })
            })
        } else {
            args.get(1)
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("/tmp/kodo-preview"))
        };
        fs::create_dir_all(&out_dir).map_err(|e| format!("mkdir {}: {e}", out_dir.display()))?;

        let host = cgl_host::OffscreenMacGl::new()?;
        let gl = Gl::load_with(|name| host.proc_addr(name))?;
        println!(
            "GL Context: {} | Renderer: {} | is_gles={}",
            gl.version_string(),
            gl.renderer_string(),
            gl.is_gles
        );

        // Create 800x480 offscreen target FBO
        let mut target_fbo: GLuint = 0;
        let mut target_tex: GLuint = 0;
        unsafe {
            (gl.gen_textures)(1, &mut target_tex);
            (gl.bind_texture)(GL_TEXTURE_2D, target_tex);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            (gl.tex_image_2d)(
                GL_TEXTURE_2D,
                0,
                GL_RGBA as GLint,
                SCREEN_W as GLsizei,
                SCREEN_H as GLsizei,
                0,
                GL_RGBA,
                GL_UNSIGNED_BYTE,
                core::ptr::null(),
            );
            (gl.gen_framebuffers)(1, &mut target_fbo);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
            (gl.framebuffer_texture_2d)(
                GL_FRAMEBUFFER,
                GL_COLOR_ATTACHMENT0,
                GL_TEXTURE_2D,
                target_tex,
                0,
            );
            let st = (gl.check_framebuffer_status)(GL_FRAMEBUFFER);
            if st != GL_FRAMEBUFFER_COMPLETE {
                return Err(format!("Offscreen 800x480 FBO incomplete: 0x{st:x}"));
            }
        }

        let atlas = MsdfAtlas::builtin();
        println!(
            "MSDF Atlas: {}x{} ({} glyphs, px_range={})",
            atlas.width,
            atlas.height,
            atlas.glyphs.len(),
            atlas.px_range
        );

        let mut renderer = KodoRenderer::new(gl, atlas)?;
        // Explicitly opt in to synthetic demo CarPlay & Reverse backdrops for this offline preview harness
        // (live KodoRenderer::new() initializes both textures to pure opaque black per FMVSS 111!).
        renderer.seed_demo_textures(false);
        let mut engine = KodoEngine::new();
        engine.handle_input(
            KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alex's iPhone")),
            0.0,
        );
        engine.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", true, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        engine.set_system_telemetry(
            "GL_DATA · Persistent",
            "v1.0.0 · i.MX6Q",
            "Online · 0x00e0",
            "Connected · 60 FPS",
        );
        engine.set_live_rds(
            91_500,
            Some("WERN-FM"),
            Some("PUBLIC"),
            Some("Morning Edition · Wisconsin Public Radio"),
            true,
        );
        let mut t = 0.0f64;

        // Warm up wake breath to full awake
        step_settled(&mut engine, 90, &mut t);

        let shot = |name: &str, eng: &KodoEngine, ren: &mut KodoRenderer| -> Result<(), String> {
            let t0 = Instant::now();
            ren.render_frame(eng, target_fbo);
            unsafe { (ren.gl().finish)() };
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let st = ren.last_stats();
            let path = out_dir.join(format!("{name}.png"));
            capture_fbo_png(ren.gl(), target_fbo, &path)?;
            println!(
                "  [{name:28}] {ms:5.2} ms | draws={:2} | rib_v={:5} | txt_v={:4} | grows={} | kawase={}",
                st.draw_calls, st.ribbon_verts, st.text_verts, st.vbo_grow_count, st.kawase_ran
            );
            Ok(())
        };

        let render_wave29_suite = |ren: &mut KodoRenderer,
                                   prefix_mode: bool|
         -> Result<(), String> {
            use greenlight_kodo::state::{
                AUDIO_EQ_UI_ORDER, AudioEqDescriptor, CapabilitySupport, HalHello,
                KodoVehicleState, SettingCategoryId, VehicleSettingDescriptor, VehicleSettingKey,
                VehicleSettingValue, audio_eq_bounds, vehicle_setting_default_i32,
            };
            use mzd_protocol::{
                EEM_VALID_CLUSTER_AVG, EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_BARS,
                EEM_VALID_IELOOP_FLOW, EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN,
                EEM_VALID_ISTOP_READINESS, EEM_VALID_ISTOP_STATE, EEM_VALID_PULSES,
                EEM_VALID_REGEN_EQUIP, EEM_VALID_UNITS, EnergyEconomyEvent, GuestStorageBacking,
                GuestStorageInfo, ISTOP_FLAG_DENY_AC, ISTOP_FLAG_PT_READY, IgnitionState,
                MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE, MAINT_VALID_OIL_DTR_PCT,
                MAINT_VALID_OIL_DTR_WARN, MAINT_VALID_OIL_LEVEL_MONITOR,
                MAINT_VALID_OIL_LEVEL_SENS_WARN, MaintenanceEvent, VehicleGear, VehicleRegion,
            };

            let w29_name =
                |short: &'static str, full: &'static str| if prefix_mode { full } else { short };
            let mut wt = 10.0f64;

            let base_eco = EnergyEconomyEvent {
                valid_mask: EEM_VALID_CLUSTER_AVG
                    | EEM_VALID_PULSES
                    | EEM_VALID_UNITS
                    | EEM_VALID_REGEN_EQUIP
                    | EEM_VALID_FUEL_EQUIP
                    | EEM_VALID_IELOOP_FLOW
                    | EEM_VALID_IELOOP_BARS
                    | EEM_VALID_IELOOP_TOTALS
                    | EEM_VALID_IELOOP_WARN
                    | EEM_VALID_ISTOP_STATE
                    | EEM_VALID_ISTOP_READINESS,
                odo_pulse_total: 100_000,
                fuel_pulse_total: 10_000,
                cluster_avg_fuel_raw: 749, // 7.49 L/100km = 31.4 MPG
                dist_unit_cfg: 2,          // miles / MPG
                fuel_unit_cfg: 1, // 0x0134 b11 US Mazda3 default (ignored when dist=2 Miles)
                regen_type: 2,    // i-ELOOP equipped
                fuel_type: 10,    // i-stop equipped
                cap_soc_level: 5,
                energy_flow_state: 2,
                cap_to_elec_active: 1,
                regen_bar_lvl: 0,
                cap_charge_bar_lvl: 5,
                regen_power_iel_raw: 0,
                elec_load_iel_raw: 380,
                cap_soc_pct_warn: 83,
                istop_flags: ISTOP_FLAG_PT_READY | ISTOP_FLAG_DENY_AC,
                siss_status: 1,
                ..EnergyEconomyEvent::default()
            };

            let base_maint = MaintenanceEvent {
                valid_mask: MAINT_VALID_OIL_DTR_PCT
                    | MAINT_VALID_OIL_DTR_ACTIVE
                    | MAINT_VALID_OIL_DTR_WARN
                    | MAINT_VALID_OIL_LEVEL_MONITOR
                    | MAINT_VALID_OIL_LEVEL_SENS_WARN
                    | MAINT_VALID_MAINT_WRENCH,
                oil_deterioration_pct: 74,
                oil_deterioration_active: 1,
                oil_deterioration_warn: 0,
                oil_level_monitor: 4, // 3..=6 => "Level OK"
                oil_level_sens_warn: 0,
                maint_wrench_active: 0,
                ..MaintenanceEvent::default()
            };

            let make_w29_engine = |wt_ref: &mut f64| -> KodoEngine {
                let mut e = KodoEngine::new_live();
                e.handle_input(
                    KodoInput::ClockSync {
                        hour_24: 10,
                        minute: 14,
                        date_label: StackStr::from_str_trunc("SAT · DEC 19"),
                        clock_valid: true,
                        outside_temp_f: Some(64),
                    },
                    *wt_ref,
                );
                e.handle_input(
                    KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alexander's iPhone")),
                    *wt_ref,
                );
                e.set_paired_devices(&[PairedDeviceUi::new("Alexander's iPhone", true, false)]);
                e.handle_input(KodoInput::CarPlayConnected(true), *wt_ref);
                e.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), *wt_ref);
                e.handle_input(
                    KodoInput::VehicleMotionUpdated {
                        speed_kph_x10: 0,
                        gear: VehicleGear::Park,
                        parking_brake: true,
                    },
                    *wt_ref,
                );
                e.handle_input(KodoInput::EnergyEconomyUpdated(base_eco), *wt_ref);
                e.handle_input(KodoInput::MaintenanceUpdated(base_maint), *wt_ref);
                e
            };

            // 01. Home Stop 3 ("Vehicle") with live subtitle + 5-bead liquid mercury indicator
            let mut h_veh = make_w29_engine(&mut wt);
            h_veh.handle_input(KodoInput::GoScreen(Screen::Home), wt);
            while h_veh.frame().home_idx < HOME_STOP_VEHICLE {
                h_veh.handle_input(KodoInput::CommanderRotate(1), wt);
                step_settled(&mut h_veh, 12, &mut wt);
            }
            step_settled(&mut h_veh, 60, &mut wt);
            shot(
                w29_name("01-home-vehicle-stop", "102-w29-home-vehicle-stop"),
                &h_veh,
                ren,
            )?;

            // 02. Screen::Vehicle -> i-ELOOP tab (Active Coasting Regeneration: sky-cyan flow!)
            let mut v_regen = make_w29_engine(&mut wt);
            let eco_regen = EnergyEconomyEvent {
                cap_soc_level: 4,
                cap_charge_bar_lvl: 4,
                cap_soc_pct_warn: 72,
                energy_flow_state: 1,
                cap_to_elec_active: 0,
                regen_bar_lvl: 4,
                regen_power_iel_raw: 1800, // +1.8 kW regen
                elec_load_iel_raw: 360,    // 360 W cabin draw
                ..base_eco
            };
            v_regen.handle_input(KodoInput::EnergyEconomyUpdated(eco_regen), wt);
            v_regen.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 676, // 42.0 mph
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            v_regen.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            // Step enough frames so wheels rotate, road ticks animate, and regen_wh_accum > 0
            step_settled(&mut v_regen, 120, &mut wt);
            shot(
                w29_name("02-vehicle-ieloop-regen", "103-w29-vehicle-ieloop-regen"),
                &v_regen,
                ren,
            )?;

            // 03. Screen::Vehicle -> i-ELOOP tab (Capacitor Discharging to Cabin 12V: emerald flow!)
            let mut v_dis = make_w29_engine(&mut wt);
            // Brief prior coasting regen accumulates realistic Drive Regen before cruising discharge
            v_dis.handle_input(KodoInput::EnergyEconomyUpdated(eco_regen), wt);
            v_dis.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 966, // 60.0 mph
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            v_dis.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut v_dis, 120, &mut wt);
            let eco_dis = EnergyEconomyEvent {
                cap_soc_level: 5,
                cap_charge_bar_lvl: 5,
                cap_soc_pct_warn: 88,
                energy_flow_state: 2,
                cap_to_elec_active: 1,
                regen_bar_lvl: 0,
                regen_power_iel_raw: 0,
                elec_load_iel_raw: 380, // 380 W cabin draw
                ..base_eco
            };
            v_dis.handle_input(KodoInput::EnergyEconomyUpdated(eco_dis), wt);
            step_settled(&mut v_dis, 90, &mut wt);
            shot(
                w29_name(
                    "03-vehicle-ieloop-discharge",
                    "104-w29-vehicle-ieloop-discharge",
                ),
                &v_dis,
                ren,
            )?;

            // 04. Screen::Vehicle -> Economy tab (Cluster Avg 31.4 MPG, Drive 34.8 MPG · 12.4 mi, i-stop 3-icon)
            let mut v_eco = make_w29_engine(&mut wt);
            // Advance unwrapped pulses by 99,779 odo pulses (19.956 km = 12.40 mi) & 6,748 fuel pulses (1.350 L -> 34.8 MPG)
            let eco_drive = EnergyEconomyEvent {
                odo_pulse_total: base_eco.odo_pulse_total + 99_779,
                fuel_pulse_total: base_eco.fuel_pulse_total + 6_748,
                ..base_eco
            };
            v_eco.handle_input(KodoInput::EnergyEconomyUpdated(eco_drive), wt);
            v_eco.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut v_eco, 30, &mut wt);
            v_eco.handle_input(KodoInput::CommanderRotate(1), wt); // Tabs -> Economy
            step_settled(&mut v_eco, 60, &mut wt);
            assert_eq!(v_eco.frame().vehicle_tab, VehicleTab::Economy);
            shot(
                w29_name("04-vehicle-economy", "105-w29-vehicle-economy"),
                &v_eco,
                ren,
            )?;

            // 05. Screen::Vehicle -> Maintenance tab (74% Oil Life arc, Level OK, All Clear, 4 confirm-gated resets)
            let mut v_maint = make_w29_engine(&mut wt);
            v_maint.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut v_maint, 25, &mut wt);
            v_maint.handle_input(KodoInput::CommanderRotate(2), wt); // Tabs -> Maintenance
            step_settled(&mut v_maint, 35, &mut wt);
            v_maint.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter Actions (focus row 0)
            step_settled(&mut v_maint, 50, &mut wt);
            assert_eq!(v_maint.frame().vehicle_tab, VehicleTab::Maintenance);
            shot(
                w29_name("05-vehicle-maintenance", "106-w29-vehicle-maintenance"),
                &v_maint,
                ren,
            )?;

            // 06. Screen::Settings -> Vehicle tab (Alexander's 25 real Mazda3 s GT settings parity!)
            let mazda3_keys: [VehicleSettingKey; 25] = [
                VehicleSettingKey::HudActive,
                VehicleSettingKey::HudHeight,
                VehicleSettingKey::HudBrightness,
                VehicleSettingKey::HudAutoBrightness,
                VehicleSettingKey::HudCalibration,
                VehicleSettingKey::HudTilt,
                VehicleSettingKey::DoorLockMode,
                VehicleSettingKey::WalkAwayLock,
                VehicleSettingKey::AutoRelockTimeSec,
                VehicleSettingKey::KeylessUnlockMode,
                VehicleSettingKey::KeylessBeepVolume,
                VehicleSettingKey::AutoHeadlightSensitivity,
                VehicleSettingKey::HeadlightOffTimerSec,
                VehicleSettingKey::HeadlightOnWarningVol,
                VehicleSettingKey::HighBeamControl,
                VehicleSettingKey::DrlEnabled,
                VehicleSettingKey::InteriorLightTimeoutSec,
                VehicleSettingKey::InteriorLightDoorOpenMin,
                VehicleSettingKey::RainSensingWipers,
                VehicleSettingKey::ThreeBlinkTurnSignal,
                VehicleSettingKey::TurnSignalVolume,
                VehicleSettingKey::BsmEnabled,
                VehicleSettingKey::BsmVolume,
                VehicleSettingKey::FuelTripASync,
                VehicleSettingKey::DistanceUnitMiles,
            ];
            let hello_w29 = HalHello {
                board_id: "mazda-gen1-imx6q".into(),
                display: [800, 480],
                has_backup_camera: true,
                has_carplay: true,
                has_tuner: true,
                has_hud: true,
                hud_support: CapabilitySupport::Verified,
                hud_live_tx_enabled: true,
                bose_amp: true,
                max_volume: 63,
                region: VehicleRegion::NorthAmerica,
                boot1_bytes: 0,
                verified_eq_mask: 0x7f,
                verified_bcm_mask: mazda3_keys.iter().fold(0u32, |acc, &k| acc | k.mask_bit()),
                audio_eq: AUDIO_EQ_UI_ORDER
                    .iter()
                    .map(|&p| {
                        let (min, max) = audio_eq_bounds(p);
                        AudioEqDescriptor {
                            param: p,
                            support: CapabilitySupport::Verified,
                            min,
                            max,
                            default: 0,
                            live_tx: true,
                        }
                    })
                    .collect(),
                vehicle_settings: mazda3_keys
                    .iter()
                    .map(|&k| VehicleSettingDescriptor {
                        key_id: k,
                        key: k.as_str().to_string(),
                        support: CapabilitySupport::Verified,
                        value_kind: u8::from(!k.is_bool()),
                        live_tx: true,
                    })
                    .collect(),
                guest_storage: GuestStorageInfo {
                    path: "/var/lib/mzd/guest/greenlight".into(),
                    backing: GuestStorageBacking::Memory,
                    quota_bytes: 0,
                },
            };
            let st_w29 = KodoVehicleState::from_hal_hello(
                &hello_w29,
                75,
                |_| 0,
                |k| match k {
                    VehicleSettingKey::HudActive => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::HudHeight => VehicleSettingValue::Int(4),
                    VehicleSettingKey::HudBrightness => VehicleSettingValue::Int(6),
                    VehicleSettingKey::HudAutoBrightness => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::HudCalibration => VehicleSettingValue::Int(0),
                    VehicleSettingKey::HudTilt => VehicleSettingValue::Int(0),
                    VehicleSettingKey::DoorLockMode => VehicleSettingValue::Int(2),
                    VehicleSettingKey::WalkAwayLock => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::AutoRelockTimeSec => VehicleSettingValue::Int(60),
                    VehicleSettingKey::KeylessUnlockMode => VehicleSettingValue::Int(1),
                    VehicleSettingKey::KeylessBeepVolume => VehicleSettingValue::Int(2),
                    VehicleSettingKey::AutoHeadlightSensitivity => VehicleSettingValue::Int(3),
                    VehicleSettingKey::HeadlightOffTimerSec => VehicleSettingValue::Int(30),
                    VehicleSettingKey::HeadlightOnWarningVol => VehicleSettingValue::Int(1),
                    VehicleSettingKey::HighBeamControl => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::DrlEnabled => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::InteriorLightTimeoutSec => VehicleSettingValue::Int(15),
                    VehicleSettingKey::InteriorLightDoorOpenMin => VehicleSettingValue::Int(10),
                    VehicleSettingKey::RainSensingWipers => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::ThreeBlinkTurnSignal => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::TurnSignalVolume => VehicleSettingValue::Int(1),
                    VehicleSettingKey::BsmEnabled => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::BsmVolume => VehicleSettingValue::Int(2),
                    VehicleSettingKey::FuelTripASync => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::DistanceUnitMiles => VehicleSettingValue::Bool(true),
                    _ if k.is_bool() => {
                        VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
                    }
                    _ => VehicleSettingValue::Int(vehicle_setting_default_i32(k)),
                },
            );
            let mut s_veh = make_w29_engine(&mut wt);
            s_veh.handle_input(KodoInput::VehicleCapabilitiesUpdated(st_w29), wt);
            s_veh.handle_input(KodoInput::GoScreen(Screen::Settings), wt);
            step_settled(&mut s_veh, 30, &mut wt);
            s_veh.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
                wt,
            );
            s_veh.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter Vehicle Pane
            // Scroll down into Doors & Lighting so Door Lock Mode, Walk Away Lock, Auto Relock, Keyless are prominently visible!
            for _ in 0..7 {
                s_veh.handle_input(KodoInput::CommanderRotate(1), wt);
            }
            step_settled(&mut s_veh, 55, &mut wt);
            shot(
                w29_name(
                    "06-settings-vehicle-parity",
                    "107-w29-settings-vehicle-parity",
                ),
                &s_veh,
                ren,
            )?;

            // 07. Screen::Vehicle -> Maintenance tab (Ignition OFF / ACC-only inhibited state:
            //     verifies >= 40 px clean gap between row titles & concise "IG-ON" badges + bottom hint!)
            let mut v_maint_off = make_w29_engine(&mut wt);
            v_maint_off.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Off), wt);
            v_maint_off.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut v_maint_off, 25, &mut wt);
            v_maint_off.handle_input(KodoInput::CommanderRotate(2), wt); // Tabs -> Maintenance
            step_settled(&mut v_maint_off, 55, &mut wt);
            assert_eq!(v_maint_off.frame().vehicle_tab, VehicleTab::Maintenance);
            shot(
                w29_name(
                    "07-vehicle-maintenance-inhibited",
                    "108-w29-vehicle-maintenance-inhibited",
                ),
                &v_maint_off,
                ren,
            )?;

            Ok(())
        };

        if wave29_only {
            render_wave29_suite(&mut renderer, false)?;
            return Ok(());
        }

        if wave30_only {
            use greenlight_kodo::state::{
                KodoMaintenanceSchedules, MaintenanceScheduleSlot, PowertrainTelemetry,
                RecentDriveEntry,
            };
            use mzd_protocol::{
                DCDC_FLAG_CTL_START, DCDC_FLAG_DIR_CNNCT_RLY, EEM_VALID_CLUSTER_AVG,
                EEM_VALID_DCDC, EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
                EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_PULSES,
                EEM_VALID_REGEN_EQUIP, EEM_VALID_UNITS, EnergyEconomyEvent, IgnitionState,
                MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE, MAINT_VALID_OIL_DTR_PCT,
                MAINT_VALID_OIL_DTR_WARN, MAINT_VALID_OIL_LEVEL_MONITOR,
                MAINT_VALID_OIL_LEVEL_SENS_WARN, MAINT_VALID_OLS_VARIANT, MaintenanceEvent,
                VehicleGear,
            };

            let mut wt = 20.0f64;
            let base_eco = EnergyEconomyEvent {
                valid_mask: EEM_VALID_CLUSTER_AVG
                    | EEM_VALID_PULSES
                    | EEM_VALID_UNITS
                    | EEM_VALID_REGEN_EQUIP
                    | EEM_VALID_FUEL_EQUIP
                    | EEM_VALID_IELOOP_FLOW
                    | EEM_VALID_IELOOP_BARS
                    | EEM_VALID_IELOOP_TOTALS
                    | EEM_VALID_IELOOP_WARN
                    | EEM_VALID_DCDC,
                odo_pulse_total: 100_000,
                fuel_pulse_total: 10_000,
                cluster_avg_fuel_raw: 676, // 34.8 MPG
                dist_unit_cfg: 2,          // miles
                fuel_unit_cfg: 1,          // 0x0134 b11 US Mazda3 default (dist=2 Miles -> MPG)
                regen_type: 2,             // i-ELOOP equipped
                fuel_type: 2,              // US Skyactiv-G (no i-stop — trim-honest hidden!)
                cap_soc_level: 5,
                cap_charge_bar_lvl: 5,
                cap_soc_pct_warn: 78, // (78 - 36)/58 = 72.4% usable
                energy_flow_state: 1,
                cap_to_elec_active: 0,
                regen_bar_lvl: 5,
                regen_power_iel_raw: 1800, // +1.8 kW
                elec_load_iel_raw: 360,    // 360 W
                dcdc_flags: DCDC_FLAG_CTL_START,
                dcdc_out_u_rq: 158, // 13.92 V
                dcdc_soc_chrg_over_u_rq: 31,
                regen_ctl_stat: 2,
                ..EnergyEconomyEvent::default()
            };
            let base_maint = MaintenanceEvent {
                valid_mask: MAINT_VALID_OIL_DTR_PCT
                    | MAINT_VALID_OIL_DTR_ACTIVE
                    | MAINT_VALID_OIL_DTR_WARN
                    | MAINT_VALID_OIL_LEVEL_MONITOR
                    | MAINT_VALID_OIL_LEVEL_SENS_WARN
                    | MAINT_VALID_OLS_VARIANT
                    | MAINT_VALID_MAINT_WRENCH,
                oil_deterioration_pct: 70,
                oil_deterioration_active: 1,
                oil_deterioration_warn: 0,
                oil_level_monitor: 4,
                oil_level_sens_warn: 0,
                ols_variant: 0, // US SkyActiv-G 2.5L (no OLS)
                maint_wrench_active: 0,
                ..MaintenanceEvent::default()
            };
            let base_pt = PowertrainTelemetry {
                coolant_temp_c: Some(88),
                engine_rpm: Some(1_850),
                odometer_km: Some(98_420),
                fuel_level_raw: Some(124), // 31.0 L -> ~285 mi range at 34.8 MPG
                accel_pedal_raw: Some(0),
                can_battery_mv: Some(13_900),
                ..PowertrainTelemetry::default()
            };

            let make_w30_engine = |wt_ref: &mut f64| -> KodoEngine {
                let mut e = KodoEngine::new_live();
                e.handle_input(
                    KodoInput::ClockSync {
                        hour_24: 10,
                        minute: 14,
                        date_label: StackStr::from_str_trunc("SAT · DEC 19"),
                        clock_valid: true,
                        outside_temp_f: Some(64),
                    },
                    *wt_ref,
                );
                e.handle_input(
                    KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alexander's iPhone")),
                    *wt_ref,
                );
                e.set_paired_devices(&[PairedDeviceUi::new("Alexander's iPhone", true, false)]);
                e.handle_input(KodoInput::CarPlayConnected(true), *wt_ref);
                e.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), *wt_ref);
                e.handle_input(KodoInput::UtcDayUpdated(Some(20_808)), *wt_ref);
                e.handle_input(KodoInput::BatteryVoltageUpdated(Some(13_920)), *wt_ref);
                e.handle_input(KodoInput::PowertrainUpdated(base_pt), *wt_ref);
                e.handle_input(KodoInput::EnergyEconomyUpdated(base_eco), *wt_ref);
                e.handle_input(KodoInput::MaintenanceUpdated(base_maint), *wt_ref);
                e
            };

            // 01. i-ELOOP — Regenerating (+1.8 kW, 72%, 360 W, 24.8 Wh, 42 mph)
            let mut e1 = make_w30_engine(&mut wt);
            e1.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 676, // 42.0 mph
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            e1.vehicle_telemetry_mut().regen_wh_accum = 24.8;
            e1.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e1, 90, &mut wt);
            shot("01-ieloop-regen", &e1, &mut renderer)?;

            // 02. i-ELOOP — Capacitor Supply (22.9 V no tilde, 84%, 340 W, 19.4 Wh, emerald Cap->Cabin)
            let mut e2 = make_w30_engine(&mut wt);
            let eco_cap = EnergyEconomyEvent {
                cap_soc_pct_warn: 85, // (85-36)/58 = 84.5% -> 22.98 V
                cap_charge_bar_lvl: 5,
                energy_flow_state: 2,
                cap_to_elec_active: 1,
                regen_bar_lvl: 0,
                regen_power_iel_raw: 0,
                elec_load_iel_raw: 340,
                dcdc_flags: DCDC_FLAG_CTL_START, // bypass open -> CapacitorSupply
                regen_ctl_stat: 1,
                ..base_eco
            };
            e2.handle_input(KodoInput::EnergyEconomyUpdated(eco_cap), wt);
            e2.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 563, // 35 mph
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            e2.vehicle_telemetry_mut().regen_wh_accum = 19.4;
            e2.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e2, 90, &mut wt);
            shot("02-ieloop-capacitor", &e2, &mut renderer)?;

            // 03. i-ELOOP — Direct 12V Normal (13.9 V, 0%, 312 W, 8.2 Wh, silver overhead bypass)
            let mut e3 = make_w30_engine(&mut wt);
            let eco_d12 = EnergyEconomyEvent {
                cap_soc_pct_warn: 36, // 0% usable
                cap_charge_bar_lvl: 0,
                energy_flow_state: 0,
                cap_to_elec_active: 0,
                regen_bar_lvl: 0,
                regen_power_iel_raw: 0,
                elec_load_iel_raw: 312,
                dcdc_flags: DCDC_FLAG_CTL_START | DCDC_FLAG_DIR_CNNCT_RLY, // bypass closed -> Direct12V(Normal)
                regen_ctl_stat: 1,
                ..base_eco
            };
            e3.handle_input(KodoInput::EnergyEconomyUpdated(eco_d12), wt);
            e3.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 724, // 45 mph
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            e3.vehicle_telemetry_mut().regen_wh_accum = 8.2;
            e3.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e3, 90, &mut wt);
            shot("03-ieloop-direct12v", &e3, &mut renderer)?;

            // 04. i-ELOOP — Cold Standby (DC-DC Standby + coolant 4°C -> frosted 6-arm snowflake)
            let mut e4 = make_w30_engine(&mut wt);
            let eco_cold = EnergyEconomyEvent {
                cap_soc_pct_warn: 36,
                cap_charge_bar_lvl: 0,
                energy_flow_state: 0,
                cap_to_elec_active: 0,
                regen_bar_lvl: 0,
                regen_power_iel_raw: 0,
                elec_load_iel_raw: 280,
                dcdc_flags: 0, // CTL_START=0 -> DcDcStandby
                dcdc_out_u_rq: 163,
                regen_ctl_stat: 0,
                ..base_eco
            };
            e4.handle_input(KodoInput::BatteryVoltageUpdated(Some(14_120)), wt);
            e4.handle_input(
                KodoInput::PowertrainUpdated(PowertrainTelemetry {
                    coolant_temp_c: Some(4),
                    engine_rpm: Some(1_250),
                    odometer_km: Some(98_420),
                    ..base_pt
                }),
                wt,
            );
            e4.handle_input(KodoInput::EnergyEconomyUpdated(eco_cold), wt);
            e4.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 0,
                    gear: VehicleGear::Park,
                    parking_brake: true,
                },
                wt,
            );
            e4.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e4, 90, &mut wt);
            shot("04-ieloop-cold-standby", &e4, &mut renderer)?;

            // 05. Economy — 15-min Skyline (34.8 MPG, Range 284 mi · Trip A 36.2, DFCO ∞, harvest crests)
            let mut e5 = make_w30_engine(&mut wt);
            e5.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 740, // 46 mph coasting -> DFCO
                    gear: VehicleGear::Drive,
                    parking_brake: false,
                },
                wt,
            );
            // Advance drive trip pulses cleanly to 34.8 MPG over 12.4 mi (19.956 km)
            let eco_trip = EnergyEconomyEvent {
                odo_pulse_total: base_eco.odo_pulse_total + 99_779,
                fuel_pulse_total: base_eco.fuel_pulse_total + 6_748,
                ..base_eco
            };
            e5.handle_input(KodoInput::EnergyEconomyUpdated(eco_trip), wt);
            // Step >= 0.45 s coasting with real 0x0107 zero-fuel distance pulses (+100 odo = 20 m <= 250 guard, +0 fuel)
            e5.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            e5.handle_input(KodoInput::CommanderRotate(1), wt); // Tabs -> Economy
            let eco_dfco = EnergyEconomyEvent {
                odo_pulse_total: eco_trip.odo_pulse_total + 100,
                fuel_pulse_total: eco_trip.fuel_pulse_total,
                ..eco_trip
            };
            e5.handle_input(KodoInput::EnergyEconomyUpdated(eco_dfco), wt);
            step_settled(&mut e5, 40, &mut wt);
            e5.vehicle_telemetry_mut().skyline.seed_mpg_samples(
                &[
                    26.4, 29.8, 34.2, 38.6, 31.5, 28.0, 35.4, 44.2, 39.8, 33.2, 30.4, 37.6, 42.0,
                    36.2, 38.4,
                ],
                &[
                    false, false, true, true, false, false, true, true, false, false, false, true,
                    true, false, true,
                ],
            );
            step_settled(&mut e5, 2, &mut wt); // Sync seeded skyline into frame()!
            assert_eq!(e5.frame().vehicle_tab, VehicleTab::Economy);
            shot("05-economy-skyline", &e5, &mut renderer)?;

            // 06. Economy — Recent Drives (5 prior drives + emerald Now pillar)
            let mut e6 = make_w30_engine(&mut wt);
            e6.handle_input(
                KodoInput::RecentDrivesLoaded {
                    entries: [
                        RecentDriveEntry {
                            l_per_100km: 7.94, // 29.6 MPG
                            dist_km: 14.8,
                            utc_day: 20_803,
                        },
                        RecentDriveEntry {
                            l_per_100km: 6.60, // 35.6 MPG
                            dist_km: 29.4,
                            utc_day: 20_804,
                        },
                        RecentDriveEntry {
                            l_per_100km: 7.16, // 32.8 MPG
                            dist_km: 18.5,
                            utc_day: 20_805,
                        },
                        RecentDriveEntry {
                            l_per_100km: 6.01, // 39.1 MPG
                            dist_km: 41.2,
                            utc_day: 20_806,
                        },
                        RecentDriveEntry {
                            l_per_100km: 7.50, // 31.4 MPG
                            dist_km: 12.2,
                            utc_day: 20_807,
                        },
                        RecentDriveEntry::default(),
                    ],
                    len: 5,
                },
                wt,
            );
            let eco_trip6 = EnergyEconomyEvent {
                odo_pulse_total: base_eco.odo_pulse_total + 99_779,
                fuel_pulse_total: base_eco.fuel_pulse_total + 6_748,
                ..base_eco
            };
            e6.handle_input(KodoInput::EnergyEconomyUpdated(eco_trip6), wt);
            e6.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e6, 15, &mut wt);
            e6.handle_input(KodoInput::CommanderRotate(1), wt); // Tabs -> Economy
            e6.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter Economy Actions (idx 0 = chart toggle)
            e6.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Toggle -> RecentDrives!
            step_settled(&mut e6, 65, &mut wt);
            shot("06-economy-recent-drives", &e6, &mut renderer)?;

            // Shared Maintenance schedules matching v3.0: Oil 70% Flexible, Tire 3,420 mi left, Scheduled Off
            let scheds = KodoMaintenanceSchedules {
                oil_flexible: true,
                oil: MaintenanceScheduleSlot {
                    enabled: true,
                    interval_km: 12_070, // 7,500 mi
                    interval_months: 6,
                    last_reset_odo_km: Some(96_000),
                    last_reset_utc_day: Some(20_740),
                },
                tires: MaintenanceScheduleSlot {
                    enabled: true,
                    interval_km: 12_070, // 7,500 mi
                    interval_months: 0,
                    // remaining_km = 5,504 km = 3,420 mi!
                    last_reset_odo_km: Some(98_420 - (12_070 - 5_504)),
                    last_reset_utc_day: Some(20_650),
                },
                scheduled: MaintenanceScheduleSlot {
                    enabled: false,
                    interval_km: 24_140,
                    interval_months: 12,
                    last_reset_odo_km: Some(90_000),
                    last_reset_utc_day: Some(20_600),
                },
            };

            // 07. Maintenance — Concept C Summary (Mazda3 chassis sculpture + 3 silk-bar rows + 10 ticks)
            let mut e7 = make_w30_engine(&mut wt);
            e7.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 0,
                    gear: VehicleGear::Park,
                    parking_brake: true,
                },
                wt,
            );
            e7.handle_input(KodoInput::MaintenanceSchedulesLoaded(scheds), wt);
            e7.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e7, 15, &mut wt);
            e7.handle_input(KodoInput::CommanderRotate(2), wt); // Tabs -> Maintenance
            e7.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Focus row 0 (Oil Change)
            step_settled(&mut e7, 65, &mut wt);
            assert_eq!(e7.frame().vehicle_tab, VehicleTab::Maintenance);
            shot("07-maintenance-chassis", &e7, &mut renderer)?;

            // 08. Maintenance — Concept C Inline Drill-Down (‹ Oil Change in Fixed mode w/ sliders + Reset, live chassis!)
            let mut e8 = make_w30_engine(&mut wt);
            let mut scheds_fixed = scheds;
            scheds_fixed.oil_flexible = false;
            scheds_fixed.oil.last_reset_odo_km = Some(98_420 - 3_620); // ~70% remaining
            e8.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 0,
                    gear: VehicleGear::Park,
                    parking_brake: true,
                },
                wt,
            );
            e8.handle_input(KodoInput::MaintenanceSchedulesLoaded(scheds_fixed), wt);
            e8.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e8, 15, &mut wt);
            e8.handle_input(KodoInput::CommanderRotate(2), wt); // Tabs -> Maintenance
            e8.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Focus Oil Change row
            e8.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter inline drill-down!
            e8.handle_input(KodoInput::CommanderRotate(2), wt); // Focus Distance slider row!
            step_settled(&mut e8, 65, &mut wt);
            assert!(e8.frame().vehicle_maint_editing);
            shot("08-maintenance-drilldown", &e8, &mut renderer)?;

            return Ok(());
        }

        if wave32_only {
            use greenlight_kodo::state::{
                KodoMaintenanceSchedules, MaintenanceScheduleSlot, MaintenanceServiceId, NavRoute,
                PowertrainTelemetry,
            };
            use mzd_protocol::{
                EEM_VALID_CLUSTER_AVG, EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_BARS,
                EEM_VALID_IELOOP_FLOW, EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN,
                EEM_VALID_PULSES, EEM_VALID_REGEN_EQUIP, EEM_VALID_UNITS, EnergyEconomyEvent,
                IgnitionState, MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE,
                MAINT_VALID_OIL_DTR_PCT, MAINT_VALID_OIL_LEVEL_MONITOR, MAINT_VALID_OLS_VARIANT,
                MaintenanceEvent, VehicleGear,
            };

            let mut wt = 1.0f64;
            let mut e = KodoEngine::new_live();
            e.handle_input(KodoInput::WakeSleep { awake: true }, wt);
            e.handle_input(KodoInput::CarPlayConnected(true), wt);
            e.handle_input(
                KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alexander's iPhone")),
                wt,
            );
            e.handle_input(
                KodoInput::ClockSync {
                    hour_24: 10,
                    minute: 42,
                    date_label: StackStr::from_str_trunc("MON · DEC 21"),
                    clock_valid: true,
                    outside_temp_f: Some(68),
                },
                wt,
            );
            e.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), wt);
            e.handle_input(
                KodoInput::VehicleMotionUpdated {
                    speed_kph_x10: 0,
                    gear: VehicleGear::Park,
                    parking_brake: true,
                },
                wt,
            );
            e.handle_input(KodoInput::UtcDayUpdated(Some(20_808)), wt);
            e.handle_input(
                KodoInput::PowertrainUpdated(PowertrainTelemetry {
                    coolant_temp_c: Some(88),
                    engine_rpm: Some(720),
                    odometer_km: Some(98_420),
                    fuel_level_raw: Some(124),
                    ..PowertrainTelemetry::default()
                }),
                wt,
            );
            e.handle_input(
                KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
                    valid_mask: EEM_VALID_CLUSTER_AVG
                        | EEM_VALID_PULSES
                        | EEM_VALID_UNITS
                        | EEM_VALID_REGEN_EQUIP
                        | EEM_VALID_FUEL_EQUIP
                        | EEM_VALID_IELOOP_FLOW
                        | EEM_VALID_IELOOP_TOTALS
                        | EEM_VALID_IELOOP_WARN
                        | EEM_VALID_IELOOP_BARS,
                    cluster_avg_fuel_raw: 749,
                    dist_unit_cfg: 2,
                    regen_type: 2,
                    fuel_type: 10,
                    ..EnergyEconomyEvent::default()
                }),
                wt,
            );
            e.handle_input(
                KodoInput::MaintenanceUpdated(MaintenanceEvent {
                    valid_mask: MAINT_VALID_OIL_DTR_PCT
                        | MAINT_VALID_OIL_DTR_ACTIVE
                        | MAINT_VALID_OIL_LEVEL_MONITOR
                        | MAINT_VALID_MAINT_WRENCH
                        | MAINT_VALID_OLS_VARIANT,
                    oil_deterioration_pct: 70,
                    oil_deterioration_active: 1,
                    oil_level_monitor: 4,
                    maint_wrench_active: 0,
                    ols_variant: 2,
                    ..MaintenanceEvent::default()
                }),
                wt,
            );
            e.handle_input(
                KodoInput::MaintenanceSchedulesLoaded(KodoMaintenanceSchedules {
                    oil_flexible: false,
                    oil: MaintenanceScheduleSlot {
                        enabled: true,
                        interval_km: 12_070,
                        interval_months: 6,
                        last_reset_odo_km: Some(98_420 - 3_620),
                        last_reset_utc_day: Some(20_740),
                    },
                    tires: MaintenanceScheduleSlot {
                        enabled: true,
                        interval_km: 12_070,
                        interval_months: 0,
                        last_reset_odo_km: Some(98_420 - (12_070 - 5_504)),
                        last_reset_utc_day: Some(20_650),
                    },
                    scheduled: MaintenanceScheduleSlot {
                        enabled: false,
                        interval_km: 24_140,
                        interval_months: 12,
                        last_reset_odo_km: Some(90_000),
                        last_reset_utc_day: Some(20_600),
                    },
                }),
                wt,
            );
            e.handle_input(KodoInput::GoScreen(Screen::Vehicle), wt);
            step_settled(&mut e, 15, &mut wt);
            e.handle_input(KodoInput::CommanderRotate(2), wt); // Tabs -> Maintenance
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Focus Oil Change
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter Detail!
            e.handle_input(KodoInput::CommanderRotate(2), wt); // Focus Distance slider
            step_settled(&mut e, 65, &mut wt);
            assert!(e.frame().vehicle_maint_editing);
            assert_eq!(
                e.nav_route(),
                NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
            );
            shot("01-maint-detail-single-back", &e, &mut renderer)?;
            return Ok(());
        }

        if warnings_only {
            use greenlight_kodo::state::{
                ConfirmKind, KodoMaintenanceSchedules, MaintenanceScheduleSlot, NavRoute, WarningId,
            };
            use mzd_protocol::{
                BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent, EEM_VALID_CLUSTER_AVG,
                EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
                EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_PULSES,
                EEM_VALID_REGEN_EQUIP, EEM_VALID_UNITS, EnergyEconomyEvent, IgnitionState,
                MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE, MAINT_VALID_OIL_DTR_PCT,
                MAINT_VALID_OIL_LEVEL_MONITOR, MAINT_VALID_OLS_VARIANT, MaintenanceEvent,
                PowertrainTelemetry, VehicleGear, VehicleWarningsEvent, WARN_OIL_PRESSURE,
                WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
            };

            let make_base_vehicle = |wt: &mut f64| -> KodoEngine {
                let mut e = KodoEngine::new_live();
                e.handle_input(
                    KodoInput::ClockSync {
                        hour_24: 10,
                        minute: 42,
                        date_label: StackStr::from_str_trunc("WED · DEC 23"),
                        clock_valid: true,
                        outside_temp_f: Some(68),
                    },
                    *wt,
                );
                e.handle_input(KodoInput::CarPlayConnected(true), *wt);
                e.handle_input(KodoInput::CarPlayVideoReady(true), *wt);
                e.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), *wt);
                e.handle_input(
                    KodoInput::VehicleMotionUpdated {
                        speed_kph_x10: 0,
                        gear: VehicleGear::Park,
                        parking_brake: true,
                    },
                    *wt,
                );
                e.handle_input(KodoInput::UtcDayUpdated(Some(20_800)), *wt);
                e.handle_input(
                    KodoInput::PowertrainUpdated(PowertrainTelemetry {
                        odometer_km: Some(98_420),
                        fuel_level_raw: Some(124),
                        ..PowertrainTelemetry::default()
                    }),
                    *wt,
                );
                e.handle_input(
                    KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
                        valid_mask: EEM_VALID_CLUSTER_AVG
                            | EEM_VALID_PULSES
                            | EEM_VALID_UNITS
                            | EEM_VALID_REGEN_EQUIP
                            | EEM_VALID_FUEL_EQUIP
                            | EEM_VALID_IELOOP_FLOW
                            | EEM_VALID_IELOOP_TOTALS
                            | EEM_VALID_IELOOP_WARN
                            | EEM_VALID_IELOOP_BARS,
                        cluster_avg_fuel_raw: 715,
                        dist_unit_cfg: 2,
                        regen_type: 2,
                        fuel_type: 10,
                        ..EnergyEconomyEvent::default()
                    }),
                    *wt,
                );
                e.handle_input(
                    KodoInput::MaintenanceUpdated(MaintenanceEvent {
                        valid_mask: MAINT_VALID_OIL_DTR_PCT
                            | MAINT_VALID_OIL_DTR_ACTIVE
                            | MAINT_VALID_OIL_LEVEL_MONITOR
                            | MAINT_VALID_MAINT_WRENCH
                            | MAINT_VALID_OLS_VARIANT,
                        oil_deterioration_pct: 70,
                        oil_deterioration_active: 1,
                        oil_level_monitor: 4,
                        maint_wrench_active: 0,
                        ols_variant: 0,
                        ..MaintenanceEvent::default()
                    }),
                    *wt,
                );
                e.handle_input(
                    KodoInput::MaintenanceSchedulesLoaded(KodoMaintenanceSchedules {
                        oil_flexible: false,
                        oil: MaintenanceScheduleSlot {
                            enabled: true,
                            interval_km: 12_070,
                            interval_months: 6,
                            last_reset_odo_km: Some(98_420 - 3_620),
                            last_reset_utc_day: Some(20_740),
                        },
                        tires: MaintenanceScheduleSlot {
                            enabled: true,
                            interval_km: 12_070,
                            interval_months: 0,
                            last_reset_odo_km: Some(98_420 - (12_070 - 5_504)),
                            last_reset_utc_day: Some(20_650),
                        },
                        scheduled: MaintenanceScheduleSlot {
                            enabled: true,
                            interval_km: 24_140,
                            interval_months: 12,
                            last_reset_odo_km: Some(98_420 - (24_140 - 15_932)),
                            last_reset_utc_day: Some(20_620),
                        },
                    }),
                    *wt,
                );
                e.handle_input(KodoInput::GoScreen(Screen::Vehicle), *wt);
                step_settled(&mut e, 10, wt);
                e.handle_input(KodoInput::CommanderRotate(2), *wt); // Tabs -> Maintenance
                step_settled(&mut e, 30, wt);
                e
            };

            let inject_3_warnings = |e: &mut KodoEngine, wt: f64| {
                e.handle_input(
                    KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                        valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
                        warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
                        ..Default::default()
                    }),
                    wt,
                );
                e.handle_input(
                    KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
                        valid_mask: BODY_VALID_LIGHTS_WIPERS,
                        washer_fluid_level: 1,
                        ..Default::default()
                    }),
                    wt + 0.01,
                );
            };

            let mut wt = 10.0f64;

            // 1. `01_maint_3_active.png`: Maintenance 4-row Concept C with 3 active warnings & row 3 focused
            let mut e1 = make_base_vehicle(&mut wt);
            inject_3_warnings(&mut e1, wt);
            e1.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // dismiss Critical modal via OK
            assert_eq!(e1.frame().confirm_active, None);
            e1.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Tabs -> Actions
            e1.handle_input(KodoInput::CommanderRotate(3), wt); // Row 3 = Warnings
            step_settled(&mut e1, 60, &mut wt);
            shot("01_maint_3_active", &e1, &mut renderer)?;

            // 2. `02_maint_clear.png`: Maintenance 4-row Concept C clear (0 warnings, row 3 calm slate)
            let mut e2 = make_base_vehicle(&mut wt);
            e2.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Tabs -> Actions
            e2.handle_input(KodoInput::CommanderRotate(3), wt); // Row 3 = Warnings (Clear)
            step_settled(&mut e2, 60, &mut wt);
            shot("02_maint_clear", &e2, &mut renderer)?;

            // 3. `03_list_3_active.png`: Proposal B full-width Warnings List (3 active warnings)
            let mut e3 = e1.clone();
            e3.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // open Warnings List
            assert_eq!(e3.nav_route(), NavRoute::VehicleWarningsList);
            step_settled(&mut e3, 45, &mut wt);
            shot("03_list_3_active", &e3, &mut renderer)?;

            // 4. `04_list_empty.png`: Proposal B Warnings List serene emerald empty state
            let mut e4 = e2.clone();
            e4.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // open empty Warnings List
            assert_eq!(e4.nav_route(), NavRoute::VehicleWarningsList);
            step_settled(&mut e4, 45, &mut wt);
            shot("04_list_empty", &e4, &mut renderer)?;

            // 5. `05_detail_oil_pressure.png`: Proposal B Warning Detail (`1 / 3`, Oil Pressure)
            let mut e5 = e3.clone();
            e5.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // open Detail(OilPressure)
            assert_eq!(
                e5.nav_route(),
                NavRoute::VehicleWarningDetail(WarningId::OilPressure)
            );
            step_settled(&mut e5, 45, &mut wt);
            shot("05_detail_oil_pressure", &e5, &mut renderer)?;

            // 6. `06_critical_modal.png`: Native Pass-3 Kawase-blurred Critical Modal over live CarPlay Maps
            let mut dark_cp_rgba = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
            for y in 0..SCREEN_H {
                for x in 0..SCREEN_W {
                    let fx = x as f32;
                    let fy = y as f32;
                    // Dark CarPlay Maps canvas (#0D1522)
                    let mut r = 13u8;
                    let mut g = 21u8;
                    let mut b = 34u8;
                    // Subtle water bay upper-right
                    if fx > 620.0 + (fy * 0.02).sin() * 18.0 && fy < 240.0 {
                        r = 17;
                        g = 34;
                        b = 56;
                    }
                    // Dark arterial road grid
                    if ((x + 18) % 88 < 6) || ((y + 12) % 76 < 5) {
                        r = 30;
                        g = 44;
                        b = 66;
                    }
                    // Luminous Apple Maps blue route spine
                    let route_x = 300.0 + (480.0 - fy) * 0.45 + (fy * 0.012).sin() * 24.0;
                    if (fx - route_x).abs() < 6.5 {
                        r = 56;
                        g = 189;
                        b = 248;
                    }
                    // Top-left guidance card
                    if (102..378).contains(&x) && (18..102).contains(&y) {
                        r = 22;
                        g = 30;
                        b = 42;
                    }
                    // Right-side Now Playing card
                    if (524..780).contains(&x) && (240..458).contains(&y) {
                        r = 26;
                        g = 32;
                        b = 44;
                    }
                    // Left CarPlay sidebar dock
                    if x < 84 {
                        r = 18;
                        g = 22;
                        b = 30;
                    }
                    let off = ((y * SCREEN_W + x) * 4) as usize;
                    dark_cp_rgba[off] = r;
                    dark_cp_rgba[off + 1] = g;
                    dark_cp_rgba[off + 2] = b;
                    dark_cp_rgba[off + 3] = 255;
                }
            }
            renderer.upload_carplay_rgba(&dark_cp_rgba);
            let mut e6 = make_base_vehicle(&mut wt);
            e6.handle_input(KodoInput::GoScreen(Screen::CarPlay), wt);
            for _ in 0..35 {
                wt += 1.0 / 60.0;
                e6.step(1.0 / 60.0, wt);
                renderer.render_frame(&e6, target_fbo);
            }
            inject_3_warnings(&mut e6, wt);
            assert_eq!(
                e6.frame().confirm_active,
                Some(ConfirmKind::CriticalWarning {
                    id: WarningId::OilPressure
                })
            );
            for _ in 0..45 {
                wt += 1.0 / 60.0;
                e6.step(1.0 / 60.0, wt);
                renderer.render_frame(&e6, target_fbo);
            }
            shot("06_critical_modal", &e6, &mut renderer)?;
            return Ok(());
        }

        if wave32b_only {
            use greenlight_kodo::state::{
                AUDIO_EQ_UI_ORDER, CapabilitySupport, HalHello, KodoVehicleState, NavRoute,
                SettingCategoryId, VEHICLE_BCM_UI_ORDER, VehicleSettingDescriptor,
                VehicleSettingKey, VehicleSettingValue, VehicleSettingsGroup, audio_eq_bounds,
                vehicle_setting_default_i32,
            };
            use mzd_protocol::{
                AudioEqDescriptor, GuestStorageBacking, GuestStorageInfo, IgnitionState,
                VehicleGear, VehicleRegion,
            };

            let mut wt = 10.0f64;
            let hello_w32b = HalHello {
                board_id: "mazda-gen1-imx6q".into(),
                display: [800, 480],
                has_backup_camera: true,
                has_carplay: true,
                has_tuner: true,
                has_hud: true,
                hud_support: CapabilitySupport::Verified,
                hud_live_tx_enabled: true,
                bose_amp: true,
                max_volume: 63,
                region: VehicleRegion::NorthAmerica,
                boot1_bytes: 0,
                verified_eq_mask: 0x7f,
                verified_bcm_mask: VEHICLE_BCM_UI_ORDER
                    .iter()
                    .fold(0u32, |acc, &k| acc | k.mask_bit()),
                audio_eq: AUDIO_EQ_UI_ORDER
                    .iter()
                    .map(|&p| {
                        let (min, max) = audio_eq_bounds(p);
                        AudioEqDescriptor {
                            param: p,
                            support: CapabilitySupport::Verified,
                            min,
                            max,
                            default: 0,
                            live_tx: true,
                        }
                    })
                    .collect(),
                vehicle_settings: VEHICLE_BCM_UI_ORDER
                    .iter()
                    .map(|&k| VehicleSettingDescriptor {
                        key_id: k,
                        key: k.as_str().to_string(),
                        support: CapabilitySupport::Verified,
                        value_kind: u8::from(!k.is_bool()),
                        live_tx: true,
                    })
                    .collect(),
                guest_storage: GuestStorageInfo {
                    path: "/var/lib/mzd/guest/greenlight".into(),
                    backing: GuestStorageBacking::Memory,
                    quota_bytes: 0,
                },
            };
            let st_w32b = KodoVehicleState::from_hal_hello(
                &hello_w32b,
                75,
                |_| 0,
                |k| match k {
                    VehicleSettingKey::HudActive => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::HudHeight => VehicleSettingValue::Int(4),
                    VehicleSettingKey::HudBrightness => VehicleSettingValue::Int(6),
                    VehicleSettingKey::HudAutoBrightness => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::HudCalibration => VehicleSettingValue::Int(0),
                    VehicleSettingKey::HudTilt => VehicleSettingValue::Int(0),
                    VehicleSettingKey::BsmEnabled => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::BsmVolume => VehicleSettingValue::Int(2),
                    VehicleSettingKey::LdwsAlertSound => VehicleSettingValue::Int(1),
                    VehicleSettingKey::LdwsVolume => VehicleSettingValue::Int(2),
                    VehicleSettingKey::WalkAwayLock => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::DoorLockMode => VehicleSettingValue::Int(2),
                    VehicleSettingKey::AutoRelockTimeSec => VehicleSettingValue::Int(60),
                    VehicleSettingKey::KeylessUnlockMode => VehicleSettingValue::Int(1),
                    VehicleSettingKey::KeylessBeepVolume => VehicleSettingValue::Int(2),
                    VehicleSettingKey::AutoHeadlightSensitivity => VehicleSettingValue::Int(3),
                    VehicleSettingKey::HeadlightOffTimerSec => VehicleSettingValue::Int(30),
                    VehicleSettingKey::HighBeamControl => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::AfsEnabled => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::DrlEnabled => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::ComingHomeLightSec => VehicleSettingValue::Int(30),
                    VehicleSettingKey::LeavingHomeLight => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::HeadlightOnWarningVol => VehicleSettingValue::Int(1),
                    VehicleSettingKey::InteriorLightTimeoutSec => VehicleSettingValue::Int(15),
                    VehicleSettingKey::InteriorLightDoorOpenMin => VehicleSettingValue::Int(10),
                    VehicleSettingKey::ThreeBlinkTurnSignal => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::TurnSignalVolume => VehicleSettingValue::Int(1),
                    VehicleSettingKey::RainSensingWipers => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::DistanceUnitMiles => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::TempUnitFahrenheit => VehicleSettingValue::Bool(true),
                    VehicleSettingKey::FuelTripASync => VehicleSettingValue::Bool(true),
                    _ if k.is_bool() => {
                        VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
                    }
                    _ => VehicleSettingValue::Int(vehicle_setting_default_i32(k)),
                },
            );

            let make_w32b_engine = |wt_ref: &mut f64| -> KodoEngine {
                let mut e = KodoEngine::new_live();
                e.handle_input(KodoInput::WakeSleep { awake: true }, *wt_ref);
                e.handle_input(
                    KodoInput::ClockSync {
                        hour_24: 10,
                        minute: 42,
                        date_label: StackStr::from_str_trunc("MON · DEC 21"),
                        clock_valid: true,
                        outside_temp_f: Some(68),
                    },
                    *wt_ref,
                );
                e.handle_input(
                    KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alexander's iPhone")),
                    *wt_ref,
                );
                e.set_paired_devices(&[PairedDeviceUi::new("Alexander's iPhone", true, false)]);
                e.handle_input(KodoInput::CarPlayConnected(true), *wt_ref);
                e.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), *wt_ref);
                e.handle_input(
                    KodoInput::VehicleMotionUpdated {
                        speed_kph_x10: 0,
                        gear: VehicleGear::Park,
                        parking_brake: true,
                    },
                    *wt_ref,
                );
                e.handle_input(KodoInput::VehicleCapabilitiesUpdated(st_w32b), *wt_ref);
                e.handle_input(KodoInput::GoScreen(Screen::Settings), *wt_ref);
                step_settled(&mut e, 25, wt_ref);
                e
            };

            // 01. Settings -> Vehicle root (all 5 OEM groups fit cleanly with zero scroll)
            let mut e1 = make_w32b_engine(&mut wt);
            e1.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
                wt,
            );
            e1.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter Pane (row 0)
            e1.handle_input(KodoInput::CommanderRotate(2), wt); // Highlight Door Locks
            step_settled(&mut e1, 55, &mut wt);
            assert_eq!(
                e1.nav_route(),
                NavRoute::Settings(SettingCategoryId::Vehicle)
            );
            assert_eq!(e1.active_settings_rows().len(), 5);
            shot("01-settings-vehicle-groups", &e1, &mut renderer)?;

            // 02. Settings -> Vehicle -> Door Locks sub-page (single flush-left `< Door Locks`, 5 rows zero scroll)
            let mut e2 = make_w32b_engine(&mut wt);
            e2.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
                wt,
            );
            e2.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt);
            e2.handle_input(
                KodoInput::CommanderRotate(VehicleSettingsGroup::DoorLocks.index() as i8),
                wt,
            );
            e2.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Open Door Locks!
            e2.handle_input(KodoInput::CommanderRotate(1), wt); // Highlight Door Lock Mode
            step_settled(&mut e2, 55, &mut wt);
            assert_eq!(
                e2.nav_route(),
                NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
            );
            assert_eq!(e2.active_settings_rows().len(), 5);
            shot("02-settings-group-locks", &e2, &mut renderer)?;

            // 03. Settings -> Vehicle -> Lighting sub-page (single flush-left `< Lighting`, 10 rows + scroll filament)
            let mut e3 = make_w32b_engine(&mut wt);
            e3.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
                wt,
            );
            e3.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt);
            e3.handle_input(
                KodoInput::CommanderRotate(VehicleSettingsGroup::Lighting.index() as i8),
                wt,
            );
            e3.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Open Lighting!
            e3.handle_input(KodoInput::CommanderRotate(2), wt); // Highlight High Beam Control
            step_settled(&mut e3, 55, &mut wt);
            assert_eq!(
                e3.nav_route(),
                NavRoute::SettingsGroup(VehicleSettingsGroup::Lighting.as_u8())
            );
            assert_eq!(e3.active_settings_rows().len(), 10);
            shot("03-settings-group-lighting", &e3, &mut renderer)?;

            // 04. Settings -> System tab (3 regional units cleanly at top above Amplifier / Storage)
            let mut e4 = make_w32b_engine(&mut wt);
            e4.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::System),
                wt,
            );
            e4.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), wt); // Enter System Pane
            step_settled(&mut e4, 55, &mut wt);
            assert_eq!(
                e4.nav_route(),
                NavRoute::Settings(SettingCategoryId::System)
            );
            shot("04-settings-system-units", &e4, &mut renderer)?;

            return Ok(());
        }

        let shot_map = |name: &str,
                        eng: &KodoEngine,
                        ren: &mut KodoRenderer,
                        vf: Option<&ViewportFrame>|
         -> Result<(), String> {
            let t0 = Instant::now();
            ren.render_frame_with_map(eng, target_fbo, vf);
            unsafe { (ren.gl().finish)() };
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let st = ren.last_stats();
            let path = out_dir.join(format!("{name}.png"));
            capture_fbo_png(ren.gl(), target_fbo, &path)?;
            println!(
                "  [{name:28}] {ms:5.2} ms | draws={:2} | rib_v={:5} | txt_v={:4} | grows={} | kawase={}",
                st.draw_calls, st.ribbon_verts, st.text_verts, st.vbo_grow_count, st.kawase_ran
            );
            Ok(())
        };

        // 1. Home Stop 0: CarPlay blurred smoked glass
        shot("01-home-carplay", &engine, &mut renderer)?;

        // 2. Mid-drag 1:1 morph (CarPlay -> FM Radio, live finger drag!)
        engine.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: 520.0,
                y: 240.0,
            },
            t,
        );
        step_settled(&mut engine, 1, &mut t);
        engine.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Move,
                x: 380.0,
                y: 240.0,
            },
            t,
        );
        step_settled(&mut engine, 2, &mut t);
        shot("02-home-mid-drag-morph", &engine, &mut renderer)?;
        engine.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: 380.0,
                y: 240.0,
            },
            t,
        );

        // 3. Home Stop 1: FM Radio (explicitly target Stop 1 regardless of release inertia)
        step_settled(&mut engine, 25, &mut t);
        engine.handle_input(KodoInput::GoScreen(Screen::Home), t);
        while engine.frame().home_idx < 1 {
            engine.handle_input(KodoInput::CommanderRotate(1), t);
        }
        while engine.frame().home_idx > 1 {
            engine.handle_input(KodoInput::CommanderRotate(-1), t);
        }
        step_settled(&mut engine, 55, &mut t);
        assert_eq!(
            engine.frame().home_idx,
            1,
            "Shot 03 must be on Home Stop 1 (FM Radio)"
        );
        shot("03-home-fm", &engine, &mut renderer)?;

        // 4. Home Stop 3: Settings
        while engine.frame().home_idx < HOME_STOP_SETTINGS {
            engine.handle_input(KodoInput::CommanderRotate(1), t);
        }
        step_settled(&mut engine, 50, &mut t);
        shot("04-home-settings", &engine, &mut renderer)?;

        // 5. Settings Horizon Ridge (Z=2, Honest 4-Category N=4 Ridge x=130,310,490,670 -> Display)
        engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
        engine.handle_input(KodoInput::CommanderRotate(1), t); // Audio -> Display (cat 1)
        assert_eq!(engine.frame().set_cat_idx, CAT_DISPLAY);
        step_settled(&mut engine, 50, &mut t);
        shot("05-settings-ridge", &engine, &mut renderer)?;

        // 6. Settings Valley Upright + Inline 3-Strand Living Silk Slider (Display -> Night Trim)
        engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // enter Display pane (row 0 = Illumination)
        step_settled(&mut engine, 20, &mut t);
        engine.handle_input(KodoInput::CommanderRotate(1), t); // row 1 = Night Trim slider
        step_settled(&mut engine, 20, &mut t);
        engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // expand Night Trim inline silk
        engine.handle_input(KodoInput::CommanderRotate(1), t); // +1 trim
        step_settled(&mut engine, 40, &mut t);
        shot("06-settings-inline-slider", &engine, &mut renderer)?;

        // 7. FM Radio (91.5 KUSC · 7-strand woven silk + 6 starlight preset nodes)
        engine.handle_input(KodoInput::GoScreen(Screen::Fm), t);
        engine.handle_input(KodoInput::SetAudioSource(AudioSource::Fm), t);
        step_settled(&mut engine, 55, &mut t);
        shot("07-fm-radio", &engine, &mut renderer)?;

        // 8. USB Lossless Audio (Tycho · Awake · 24-BIT FLAC)
        engine.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), t);
        step_settled(&mut engine, 55, &mut t);
        shot("08-usb-audio", &engine, &mut renderer)?;

        // 9. CarPlay Primary (Z=0) + Progressive 112px Vertical Blur Volume Overlay (Nav stream)
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
        step_settled(&mut engine, 55, &mut t);
        engine.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Nav,
                latched_stream: AudioStream::Nav,
                level: 30,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            t,
        );
        step_settled(&mut engine, 20, &mut t);
        shot("09-carplay-volume-nav", &engine, &mut renderer)?;

        // Let volume overlay auto-dismiss (2.0s timer) before Reverse & Daylight shots
        step_settled(&mut engine, 160, &mut t);

        // 10. Instant 0ms FMVSS 111 Reverse Camera Cut with Dynamic Curved Silk Guides
        engine.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
        engine.handle_input(KodoInput::SteeringAngleDeg(-14.0), t);
        step_settled(&mut engine, 1, &mut t); // literally 1 frame — proves 0ms cut!
        shot("10-reverse-camera-0ms", &engine, &mut renderer)?;
        engine.handle_input(KodoInput::ReverseChanged { engaged: false }, t);

        // 11. Daylight Mode (VIP 0x00e0 glare contrast boost) on Home Stop 0
        let mut day_cp = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        fill_demo_carplay_rgba(&mut day_cp, true);
        renderer.upload_carplay_rgba(&day_cp);
        let mut day_rev = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        fill_demo_reverse_rgba(&mut day_rev, true);
        renderer.upload_reverse_rgba(&day_rev);
        engine.handle_input(KodoInput::GoScreen(Screen::Home), t);
        while engine.frame().home_idx > 0 {
            engine.handle_input(KodoInput::CommanderRotate(-1), t);
        }
        engine.handle_input(KodoInput::IlluminationChanged { day_mode: true }, t);
        step_settled(&mut engine, 65, &mut t);
        shot("11-daylight-home", &engine, &mut renderer)?;

        // 12. Settings (Z=2) with Active Phone Call Advisory Timer centered at (400, 34)
        let mut night_cp = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        fill_demo_carplay_rgba(&mut night_cp, false);
        renderer.upload_carplay_rgba(&night_cp);
        engine.handle_input(KodoInput::IlluminationChanged { day_mode: false }, t);
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), t);
        engine.handle_input(KodoInput::ActiveAudioStreamChanged(AudioStream::Phone), t);
        // Advance call timer to 02:05 (2500 steps * 0.05s = 125s) while springs settle
        for _ in 0..2500 {
            t += 0.05;
            engine.step(0.05, t);
        }
        shot("12-settings-mid-call-timer", &engine, &mut renderer)?;
        engine.handle_input(KodoInput::ActiveAudioStreamChanged(AudioStream::Music), t);
        engine.handle_input(KodoInput::GoScreen(Screen::Home), t);
        step_settled(&mut engine, 50, &mut t);

        // =========================================================================
        // NEW v1.0 #28 & #29 PREVIEW SHOTS (13..20)
        // =========================================================================
        let mut live_eng = KodoEngine::new_live();
        let mut lt = 0.0f64;
        step_settled(&mut live_eng, 90, &mut lt);

        // 13. Cold First-Boot Home Stop 0: "No iPhone Paired" / "Push to Pair" (no hardcoded clock/date!)
        shot("13-home-no-iphone-paired", &live_eng, &mut renderer)?;

        // Give live_eng a real synced wall clock for the remaining Z=2 Standby & Overlay shots
        live_eng.handle_input(
            KodoInput::ClockSync {
                hour_24: 9,
                minute: 41,
                date_label: StackStr::from_str_trunc("SAT · DEC 5"),
                clock_valid: true,
                outside_temp_f: None,
            },
            lt,
        );

        // 14. CarPlay Standby Mode 1: 120 s Timed BT Discoverability (1:48 remaining whisper)
        live_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), lt);
        live_eng.set_pairing_state(true, 108.0, false, "Mazda Greenlight");
        step_settled(&mut live_eng, 55, &mut lt);
        live_eng.set_pairing_state(true, 108.0, false, "Mazda Greenlight");
        shot("14-carplay-pairing-120s", &live_eng, &mut renderer)?;

        // 15. Reusable Zero-Box Focus Confirmation Overlay: 6-Digit SSP "482  910" (default Pair!)
        live_eng.handle_input(
            KodoInput::SspConfirmRequest {
                device_name: StackStr::from_str_trunc("Sarah's iPhone"),
                passkey: 482_910,
            },
            lt,
        );
        step_settled(&mut live_eng, 35, &mut lt);
        shot("15-ssp-confirm-overlay", &live_eng, &mut renderer)?;
        live_eng.handle_input(KodoInput::SspConfirmCleared, lt);
        step_settled(&mut live_eng, 25, &mut lt);

        // 16. CarPlay Standby Mode 2: 1+ Paired Devices List + "Pair New iPhone ›"
        live_eng.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", false, true),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        live_eng.handle_input(KodoInput::GoScreen(Screen::Home), lt);
        step_settled(&mut live_eng, 20, &mut lt);
        live_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), lt);
        step_settled(&mut live_eng, 55, &mut lt);
        shot("16-carplay-standby-devices", &live_eng, &mut renderer)?;

        // 17. CarPlay Standby Mode 3: Calm Amber Hardware / MFi Fault + "Retry CarPlay"
        live_eng.handle_input(
            KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("Wi-Fi / MFi Auth Fault"))),
            lt,
        );
        step_settled(&mut live_eng, 35, &mut lt);
        shot("17-carplay-fault", &live_eng, &mut renderer)?;
        live_eng.handle_input(KodoInput::CarPlayFault(None), lt);

        // 18. Reusable Zero-Box Focus Confirmation Overlay: "Reboot to Stock Mazda?" (default Cancel!)
        live_eng.handle_input(KodoInput::GoScreen(Screen::Settings), lt);
        for _ in 0..3 {
            live_eng.handle_input(KodoInput::CommanderRotate(1), lt);
        }
        step_settled(&mut live_eng, 35, &mut lt);
        live_eng.open_confirm(ConfirmKind::RebootToStock);
        step_settled(&mut live_eng, 35, &mut lt);
        shot("18-reboot-confirm-overlay", &live_eng, &mut renderer)?;
        live_eng.cancel_confirm();
        step_settled(&mut live_eng, 20, &mut lt);

        // 19. USB Audio Empty / Unplugged State ("No USB Drive Connected" + 0.14 sapphire silk)
        live_eng.set_usb_tracks(UsbDriveState::Unplugged, &[]);
        live_eng.handle_input(KodoInput::GoScreen(Screen::Fm), lt);
        live_eng.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), lt);
        step_settled(&mut live_eng, 55, &mut lt);
        shot("19-usb-empty-state", &live_eng, &mut renderer)?;

        // 20. FMVSS 111 Degraded Reverse No-Signal State (pure black, ZERO guides, quiet "R" only)
        let black_rev = [0u8, 0, 0, 255].repeat((SCREEN_W * SCREEN_H) as usize);
        renderer.upload_reverse_rgba(&black_rev);
        live_eng.handle_input(KodoInput::CameraSignalChanged(false), lt);
        live_eng.handle_input(KodoInput::ReverseChanged { engaged: true }, lt);
        step_settled(&mut live_eng, 1, &mut lt);
        shot("20-reverse-no-signal", &live_eng, &mut renderer)?;
        live_eng.handle_input(KodoInput::ReverseChanged { engaged: false }, lt);

        // =========================================================================
        // Issue #24: Native Offline Vector Maps Kodo Obsidian Visual Suite (21..26)
        // =========================================================================
        let mut map_store = build_madison_isthmus_store(1).map_err(|e| e.to_string())?;
        let _ = map_store.preload_zoom(15);
        let _ = map_store.preload_zoom(14);
        let sample_route = madison_isthmus_sample_route();
        let mut map_vf = ViewportFrame::with_default_capacities();
        let pack_center = map_store.pack_center().expect("Madison pack center");

        // 24. Honest Empty State (No .glmap pack installed — pure obsidian + 0.14 cobalt-silver silk)
        let mut maps_eng = KodoEngine::new_live();
        let mut mt = 0.0f64;
        maps_eng.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 6"),
                clock_valid: true,
                outside_temp_f: Some(42),
            },
            mt,
        );
        step_settled(&mut maps_eng, 90, &mut mt);
        maps_eng.handle_input(KodoInput::KeyPress(HardKey::Nav), mt);
        step_settled(&mut maps_eng, 55, &mut mt);
        shot_map("24-maps-no-pack-empty", &maps_eng, &mut renderer, None)?;

        // 25. Pack Installed, No GPS Fix Yet (Overview z=12 on pack bounds center, cursor hidden, "Searching for GPS…")
        maps_eng.handle_input(
            KodoInput::MapPackChanged {
                loaded: true,
                region: StackStr::from_str_trunc(map_store.region_name()),
                center_lat: pack_center.lat_deg,
                center_lon: pack_center.lon_deg,
            },
            mt,
        );
        step_settled(&mut maps_eng, 45, &mut mt);
        if let Some((cam, _)) = maps_eng.map_viewport_camera() {
            cull_into_viewport(&mut map_store, &cam, None, &mut map_vf)
                .map_err(|e| e.to_string())?;
        }
        shot_map(
            "25-maps-no-gps-overview",
            &maps_eng,
            &mut renderer,
            Some(&map_vf),
        )?;

        // 21. Night Mode Active Vector Map + Brushed Cobalt Route + Zero-Box TBT Banner + Vehicle Chevron
        maps_eng.handle_input(
            KodoInput::MapGpsFix {
                lat_deg: 43.0716,
                lon_deg: -89.3792,
                heading_deg: 36.0,
                speed_mps: 13.4,
            },
            mt,
        );
        maps_eng.handle_input(
            KodoInput::MapGuidanceUpdated {
                state: MapGuidanceUiState::Navigating,
                maneuver: HudManeuver::Left,
                distance_to_maneuver_m: 150,
                remaining_distance_m: 1_920,
                eta_seconds: 210,
                road_name: StackStr::from_str_trunc("E Washington Ave"),
                destination_name: StackStr::from_str_trunc("Wisconsin State Capitol"),
            },
            mt,
        );
        maps_eng.handle_input(KodoInput::MapSetZoom(14.6), mt);
        step_settled(&mut maps_eng, 65, &mut mt);
        if let Some((cam, _)) = maps_eng.map_viewport_camera() {
            cull_into_viewport(
                &mut map_store,
                &cam,
                Some(&sample_route.polyline),
                &mut map_vf,
            )
            .map_err(|e| e.to_string())?;
        }
        shot_map("21-maps-night-tbt", &maps_eng, &mut renderer, Some(&map_vf))?;

        // 21b. Zoomed-in z=16 NorthUp at z=15 tile-corner seam (proves ZERO starburst/wedge after Sutherland-Hodgman clip!)
        maps_eng.handle_input(
            KodoInput::MapSetOrientation(greenlight_kodo::state::MapOrientation::NorthUp),
            mt,
        );
        maps_eng.handle_input(KodoInput::MapSetZoom(16.0), mt);
        maps_eng.handle_input(
            KodoInput::MapGpsFix {
                lat_deg: 43.0766,
                lon_deg: -89.3735,
                heading_deg: 180.0,
                speed_mps: 0.0,
            },
            mt,
        );
        maps_eng.handle_input(
            KodoInput::MapGuidanceUpdated {
                state: MapGuidanceUiState::OffRoute,
                maneuver: greenlight_kodo::state::HudManeuver::OffRoute,
                distance_to_maneuver_m: 0,
                remaining_distance_m: 1_900,
                eta_seconds: 240,
                road_name: StackStr::new(),
                destination_name: StackStr::from_str_trunc("Wisconsin State Capitol"),
            },
            mt,
        );
        step_settled(&mut maps_eng, 65, &mut mt);
        if let Some((cam, _)) = maps_eng.map_viewport_camera() {
            cull_into_viewport(
                &mut map_store,
                &cam,
                Some(&sample_route.polyline),
                &mut map_vf,
            )
            .map_err(|e| e.to_string())?;
        }
        shot_map(
            "21b-maps-northup-z16-offroute",
            &maps_eng,
            &mut renderer,
            Some(&map_vf),
        )?;

        // Restore z=14.6 HeadingUp Navigating for shots 22, 23, 26
        maps_eng.handle_input(
            KodoInput::MapSetOrientation(greenlight_kodo::state::MapOrientation::HeadingUp),
            mt,
        );
        maps_eng.handle_input(KodoInput::MapSetZoom(14.6), mt);
        maps_eng.handle_input(
            KodoInput::MapGpsFix {
                lat_deg: 43.0718,
                lon_deg: -89.3792,
                heading_deg: 34.0,
                speed_mps: 11.2,
            },
            mt,
        );
        maps_eng.handle_input(
            KodoInput::MapGuidanceUpdated {
                state: MapGuidanceUiState::Navigating,
                maneuver: greenlight_kodo::state::HudManeuver::Left,
                distance_to_maneuver_m: 150,
                remaining_distance_m: 1_900,
                eta_seconds: 240,
                road_name: StackStr::from_str_trunc("E Washington Ave"),
                destination_name: StackStr::from_str_trunc("Wisconsin State Capitol"),
            },
            mt,
        );
        step_settled(&mut maps_eng, 65, &mut mt);

        // 22. Day Mode Active Vector Map (#0E131B smoked slate, high-contrast arterials & labels)
        maps_eng.handle_input(KodoInput::IlluminationChanged { day_mode: true }, mt);
        step_settled(&mut maps_eng, 65, &mut mt);
        if let Some((cam, _)) = maps_eng.map_viewport_camera() {
            cull_into_viewport(
                &mut map_store,
                &cam,
                Some(&sample_route.polyline),
                &mut map_vf,
            )
            .map_err(|e| e.to_string())?;
        }
        shot_map("22-maps-day-tbt", &maps_eng, &mut renderer, Some(&map_vf))?;
        maps_eng.handle_input(KodoInput::IlluminationChanged { day_mode: false }, mt);
        step_settled(&mut maps_eng, 65, &mut mt);

        // 23. Off-Center Panned Night Map (center crosshair reticle + bottom-center "Recenter")
        maps_eng.handle_input(KodoInput::KeyPress(HardKey::Right), mt);
        maps_eng.handle_input(KodoInput::KeyPress(HardKey::Up), mt + 0.02);
        step_settled(&mut maps_eng, 45, &mut mt);
        if let Some((cam, _)) = maps_eng.map_viewport_camera() {
            cull_into_viewport(
                &mut map_store,
                &cam,
                Some(&sample_route.polyline),
                &mut map_vf,
            )
            .map_err(|e| e.to_string())?;
        }
        shot_map(
            "23-maps-panned-recenter",
            &maps_eng,
            &mut renderer,
            Some(&map_vf),
        )?;

        // 26. Home Horizon Stop 2 (4-stop Home with sculpted Compass/Chevron focal glyph + 4-bead mercury!)
        maps_eng.handle_input(KodoInput::MapRecenter, mt);
        maps_eng.handle_input(KodoInput::KeyPress(HardKey::Home), mt + 0.02);
        assert_eq!(maps_eng.frame().home_idx, HOME_STOP_MAPS);
        step_settled(&mut maps_eng, 65, &mut mt);
        shot("26-home-maps-stop", &maps_eng, &mut renderer)?;

        // =========================================================================
        // #31 Track 3: Capability-Gated OEM Settings (Default 4-Tab, Bose EQ, Full 5-Tab)
        // =========================================================================
        use greenlight_kodo::state::{
            AUDIO_EQ_UI_ORDER, AudioEqDescriptor, AudioEqParam, CapabilitySupport, HalHello,
            KodoVehicleState, SettingCategoryId, VEHICLE_BCM_UI_ORDER, VehicleSettingDescriptor,
            VehicleSettingKey, VehicleSettingValue, audio_eq_bounds, vehicle_setting_default_i32,
        };
        use mzd_protocol::{GuestStorageBacking, GuestStorageInfo, VehicleRegion};

        let eq_desc = |param: AudioEqParam, support: CapabilitySupport, live_tx: bool| {
            let (min, max) = audio_eq_bounds(param);
            AudioEqDescriptor {
                param,
                support,
                min,
                max,
                default: 0,
                live_tx,
            }
        };
        let bcm_desc = |key: VehicleSettingKey, support: CapabilitySupport, live_tx: bool| {
            VehicleSettingDescriptor {
                key_id: key,
                key: key.as_str().to_string(),
                support,
                value_kind: u8::from(!key.is_bool()),
                live_tx,
            }
        };
        let bcm_default = |key: VehicleSettingKey| {
            if key.is_bool() {
                VehicleSettingValue::Bool(vehicle_setting_default_i32(key) != 0)
            } else {
                VehicleSettingValue::Int(vehicle_setting_default_i32(key))
            }
        };

        let make_oem_eng = |veh_state: KodoVehicleState, now_t: &mut f64| -> KodoEngine {
            let mut e = KodoEngine::new_live();
            e.handle_input(KodoInput::CarPlayConnected(true), *now_t);
            e.handle_input(
                KodoInput::ClockSync {
                    hour_24: 10,
                    minute: 14,
                    date_label: StackStr::from_str_trunc("SUN · DEC 6"),
                    clock_valid: true,
                    outside_temp_f: Some(42),
                },
                *now_t,
            );
            e.set_system_telemetry(
                "GL_DATA · Persistent",
                "v1.0.0 · i.MX6Q",
                "VIP SPI · Online",
                "Connected · 60 FPS",
            );
            e.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_state), *now_t);
            e.handle_input(KodoInput::GoScreen(Screen::Settings), *now_t);
            step_settled(&mut e, 55, now_t);
            e
        };

        // 27. Default Fail-Closed Boot (0 verified OEM controls -> 100% honest 4-tab Audio!)
        let mut ot = 60.0f64;
        let oem_default = make_oem_eng(KodoVehicleState::default(), &mut ot);
        shot(
            "27-settings-default-4tab-honest",
            &oem_default,
            &mut renderer,
        )?;

        // 28. Bose External Amp + Verified VBS_AM EQ (4 tabs, bipolar center-out sliders + Center neutral tick!)
        let hello_bose = HalHello {
            board_id: "mazda-gen1-imx6q".into(),
            display: [800, 480],
            has_backup_camera: true,
            has_carplay: true,
            has_tuner: true,
            has_hud: false,
            hud_support: CapabilitySupport::Unsupported,
            hud_live_tx_enabled: false,
            bose_amp: true,
            max_volume: 63,
            region: VehicleRegion::NorthAmerica,
            boot1_bytes: 0,
            verified_eq_mask: 0x7f,
            verified_bcm_mask: 0,
            audio_eq: AUDIO_EQ_UI_ORDER
                .iter()
                .map(|&p| eq_desc(p, CapabilitySupport::Verified, true))
                .collect(),
            vehicle_settings: Vec::new(),
            guest_storage: GuestStorageInfo {
                path: "/var/lib/mzd/guest/greenlight".into(),
                backing: GuestStorageBacking::Memory,
                quota_bytes: 0,
            },
        };
        let st_bose = KodoVehicleState::from_hal_hello(
            &hello_bose,
            60,
            |p| match p {
                AudioEqParam::Bass => 3,
                AudioEqParam::Treble => 1,
                AudioEqParam::Fade => 2,
                AudioEqParam::Balance => 0,
                AudioEqParam::Centerpoint => 1,
                AudioEqParam::Audiopilot => 0,
                AudioEqParam::SpeedVolume => 4,
            },
            bcm_default,
        );
        let mut oem_bose = make_oem_eng(st_bose, &mut ot);
        oem_bose.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ot); // Enter Audio Pane (row 0 = Bass +3)
        step_settled(&mut oem_bose, 40, &mut ot);
        shot("28-settings-bose-eq-verified", &oem_bose, &mut renderer)?;

        // 29. Bipolar Inline 3-Strand Living Silk Slider on Bass +3 (center-out glow + 2x14px neutral tick!)
        oem_bose.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ot); // Expand Bass slider
        step_settled(&mut oem_bose, 45, &mut ot);
        shot("29-settings-bose-eq-inline-silk", &oem_bose, &mut renderer)?;

        // 30. Scrolled Bose Audio tab (Centerpoint On, AudioPilot Off, Speed Volume 4, Nav Ducking)
        oem_bose.handle_input(KodoInput::KeyPress(HardKey::Back), ot); // Exit Adjust -> Pane
        for _ in 0..5 {
            oem_bose.handle_input(KodoInput::CommanderRotate(1), ot);
        }
        step_settled(&mut oem_bose, 45, &mut ot);
        shot(
            "30-settings-bose-eq-scrolled-toggles",
            &oem_bose,
            &mut renderer,
        )?;

        // 33. System tab with Bose VBS_AM verified -> classy read-only "Amplifier: Bose External" info row!
        oem_bose.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::System),
            ot,
        );
        oem_bose.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ot);
        for _ in 0..3 {
            oem_bose.handle_input(KodoInput::CommanderRotate(1), ot);
        }
        step_settled(&mut oem_bose, 45, &mut ot);
        shot(
            "33-settings-system-bose-amplifier",
            &oem_bose,
            &mut renderer,
        )?;

        // 31. Full Verified 5-Tab Layout (Audio · Vehicle · Display · CarPlay · System @ 156px pitch!)
        let hello_full = HalHello {
            has_hud: true,
            hud_support: CapabilitySupport::Verified,
            hud_live_tx_enabled: true,
            vehicle_settings: VEHICLE_BCM_UI_ORDER
                .iter()
                .filter(|&&k| k != VehicleSettingKey::HudBrightness) // Exercise 0..=100% ADD HUD Brightness row!
                .map(|&k| bcm_desc(k, CapabilitySupport::Verified, true))
                .collect(),
            ..hello_bose
        };
        let st_full = KodoVehicleState::from_hal_hello(
            &hello_full,
            75,
            |p| match p {
                AudioEqParam::Bass => 3,
                AudioEqParam::Treble => 1,
                AudioEqParam::Fade => 2,
                AudioEqParam::Balance => 0,
                AudioEqParam::Centerpoint => 1,
                AudioEqParam::SpeedVolume => 4,
                _ => 0,
            },
            |k| match k {
                VehicleSettingKey::HudHeight => VehicleSettingValue::Int(4),
                VehicleSettingKey::HudTilt => VehicleSettingValue::Int(0),
                VehicleSettingKey::WalkAwayLock => VehicleSettingValue::Bool(true),
                VehicleSettingKey::ThreeBlinkTurnSignal => VehicleSettingValue::Bool(true),
                VehicleSettingKey::RainSensingWipers => VehicleSettingValue::Bool(true),
                VehicleSettingKey::AutoHeadlightSensitivity => VehicleSettingValue::Int(3),
                VehicleSettingKey::DoorLockMode => VehicleSettingValue::Int(2),
                VehicleSettingKey::AutoRelockTimeSec => VehicleSettingValue::Int(60),
                VehicleSettingKey::InteriorLightTimeoutSec => VehicleSettingValue::Int(15),
                _ => bcm_default(k),
            },
        );
        let mut oem_full = make_oem_eng(st_full, &mut ot);
        oem_full.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
            ot,
        );
        oem_full.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ot); // Enter Vehicle Pane
        step_settled(&mut oem_full, 45, &mut ot);
        shot("31-settings-5tab-vehicle-hud-bcm", &oem_full, &mut renderer)?;

        // 32. Scrolled 5-Tab Vehicle BCM cycles (Rain Wipers, Headlight Sens., Door Lock Mode, Auto Relock)
        for _ in 0..6 {
            oem_full.handle_input(KodoInput::CommanderRotate(1), ot);
        }
        step_settled(&mut oem_full, 45, &mut ot);
        shot(
            "32-settings-5tab-vehicle-bcm-cycles",
            &oem_full,
            &mut renderer,
        )?;

        // =========================================================================
        // #43 Milestone #2: Zero-Flash Cold Boot & First-IDR CarPlay Attach Previews
        // =========================================================================
        let mut cb_eng = KodoEngine::new_live();
        cb_eng.set_paired_devices(&[PairedDeviceUi::new("iPhone 17", false, true)]);
        cb_eng.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 6"),
                clock_valid: true,
                outside_temp_f: Some(58),
            },
            0.0,
        );
        cb_eng.arm_cold_boot_reveal();
        let mut ct = 0.0f64;
        step_settled(&mut cb_eng, 1, &mut ct);
        // 34. Frame-0 pure #000000 zero-shader obsidian scanout (0 draw calls!)
        shot("34-cold-boot-frame0-black", &cb_eng, &mut renderer)?;
        assert_eq!(
            renderer.last_stats().draw_calls,
            0,
            "Frame 0 must issue 0 GL draws"
        );

        // 35. Cold-boot First Breath mid-reveal (~130 ms into ~300 ms bloom)
        cb_eng.begin_cold_boot_reveal();
        step_settled(&mut cb_eng, 8, &mut ct);
        shot("35-cold-boot-wake-spark-mid-reveal", &cb_eng, &mut renderer)?;

        // 36. Stage 1 Pre-IDR CarPlay Connecting on Home Stop 0 (breathing mint whisper + carrier arcs, cp_bg_vis=0)
        step_settled(&mut cb_eng, 45, &mut ct);
        shot("36-home-carplay-connecting-pre-idr", &cb_eng, &mut renderer)?;

        // 37. Stage 2 First-IDR CarPlay Rack-Focus (~100 ms into ~250 ms smoked glass materialization)
        renderer.seed_demo_textures(false);
        cb_eng.handle_input(KodoInput::CarPlayConnected(true), ct);
        step_settled(&mut cb_eng, 6, &mut ct);
        shot("37-carplay-first-idr-rack-focus", &cb_eng, &mut renderer)?;

        // =========================================================================
        // #55 Phase 2B Track 4: Dual-Boot, 2.0 s Hold-to-Uninstall & Zero-SD UX
        // =========================================================================
        use greenlight_kodo::state::{
            ConfirmKind as P2bConfirmKind, InterlockBlockReason, LifecycleOpKind, LifecycleOpState,
            StorageMode, SystemLifecycleUiState, UsbKeyKind, VerifiedUsbKeyUi,
        };

        let make_p2b_eng = |now_t: &mut f64| -> KodoEngine {
            let mut e = KodoEngine::new_live();
            e.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
            e.handle_input(
                KodoInput::ClockSync {
                    hour_24: 10,
                    minute: 14,
                    date_label: StackStr::from_str_trunc("SUN · DEC 6"),
                    clock_valid: true,
                    outside_temp_f: Some(46),
                },
                *now_t,
            );
            e.set_system_telemetry(
                "Internal · Persistent",
                "v2.0.0 · i.MX6Q",
                "VIP SPI · Online",
                "Standby · MFi Ready",
            );
            step_settled(&mut e, 45, now_t);
            e
        };

        let mut pt = 120.0f64;

        // 38. First-Boot Removable-USB Quiet Bottom Notice on Zero-SD Home
        let mut p2b = make_p2b_eng(&mut pt);
        let first_boot_state = SystemLifecycleUiState {
            storage_mode: StorageMode::InternalPersistent,
            sd_card_present: false,
            direct_ibc_installed: true,
            live_usb_try: false,
            first_boot_usb_notice: true,
            vehicle_parked: true,
            speed_kph_x10: 0,
            interlock_block: None,
            usb_key: None,
            op_state: LifecycleOpState::Idle,
        };
        p2b.handle_input(KodoInput::SystemLifecycleUpdated(first_boot_state), pt);
        step_settled(&mut p2b, 20, &mut pt);
        shot("38-p2b-first-boot-usb-notice", &p2b, &mut renderer)?;

        // 39. Optional-SD Maps Empty State (!sd_card_present: "Insert SD Card for Offline Maps")
        p2b.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                first_boot_usb_notice: false,
                ..first_boot_state
            }),
            pt,
        );
        p2b.handle_input(KodoInput::GoScreen(Screen::Maps), pt);
        step_settled(&mut p2b, 55, &mut pt);
        shot_map("39-p2b-maps-optional-sd-empty", &p2b, &mut renderer, None)?;

        // 40. Settings -> System on Zero-SD Direct-IBC (Parked, showing Uninstall + Internal · Persistent!)
        let direct_usb_parked = SystemLifecycleUiState {
            storage_mode: StorageMode::InternalPersistent,
            sd_card_present: false,
            direct_ibc_installed: true,
            live_usb_try: false,
            first_boot_usb_notice: false,
            vehicle_parked: true,
            speed_kph_x10: 0,
            interlock_block: None,
            usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Update, "v2.1", false)),
            op_state: LifecycleOpState::Idle,
        };
        p2b.handle_input(KodoInput::GoScreen(Screen::Settings), pt);
        p2b.handle_input(KodoInput::SystemLifecycleUpdated(direct_usb_parked), pt);
        p2b.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::System),
            pt,
        );
        p2b.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), pt); // Rail -> Pane row 0
        for _ in 0..4 {
            p2b.handle_input(KodoInput::CommanderRotate(1), pt); // Focus row 4: Uninstall Greenlight (shows rows 2..5 incl. Storage!)
        }
        step_settled(&mut p2b, 45, &mut pt);
        shot("40-p2b-system-direct-ibc-parked", &p2b, &mut renderer)?;

        // 41. Settings -> System Moving ("Park Required" @ 0.46 alpha on Uninstall + 3s bottom notice!)
        p2b.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                vehicle_parked: false,
                speed_kph_x10: 450,
                ..direct_usb_parked
            }),
            pt,
        );
        p2b.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), pt); // Triggers "Shift to Park to Restore Factory"
        step_settled(&mut p2b, 30, &mut pt);
        shot("41-p2b-system-moving-park-required", &p2b, &mut renderer)?;

        // Restore Parked for Confirm & Hold shots
        p2b.handle_input(KodoInput::SystemLifecycleUpdated(direct_usb_parked), pt);
        p2b.set_status_notice(None);

        // 42. One-Shot Reboot to Stock Mazda Confirm Overlay (default LEFT Cancel)
        p2b.open_confirm(P2bConfirmKind::RebootToStock);
        step_settled(&mut p2b, 35, &mut pt);
        shot("42-p2b-confirm-reboot-stock", &p2b, &mut renderer)?;

        // 43. Single-Screen USB Bundle Popup (Cancel [default] · Try · Install -> direct mzd-boot handoff)
        p2b.open_confirm(P2bConfirmKind::UsbOsBundlePrompt {
            bundle: greenlight_kodo::state::UsbOsBundleUi::new(
                "Greenlight",
                "2.1.0",
                "preview-usb-bundle",
                true,
            ),
        });
        step_settled(&mut p2b, 35, &mut pt);
        shot("43-p2b-usb-bundle-prompt", &p2b, &mut renderer)?;

        // 44. Restore Factory Step 3: Pure-Obsidian (#000000) "Restoring Factory Mazda…" Progress Screen
        p2b.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                op_state: LifecycleOpState::InProgress {
                    op: LifecycleOpKind::Uninstall,
                    progress_pct: None,
                },
                ..direct_usb_parked
            }),
            pt,
        );
        step_settled(&mut p2b, 20, &mut pt);
        shot("45-p2b-uninstall-step3-progress", &p2b, &mut renderer)?;

        // 46. Parked Verified Ed25519 USB Key Auto-Prompt on Home ([Not Now] · Update)
        let mut usb_eng = make_p2b_eng(&mut pt);
        usb_eng.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                storage_mode: StorageMode::InternalPersistent,
                sd_card_present: false,
                direct_ibc_installed: true,
                vehicle_parked: true,
                usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Update, "v2.1", true)),
                op_state: LifecycleOpState::Idle,
                ..SystemLifecycleUiState::default()
            }),
            pt,
        );
        step_settled(&mut usb_eng, 35, &mut pt);
        shot("46-p2b-usb-key-prompt-parked", &usb_eng, &mut renderer)?;

        // 47. Step 3 Fail-Closed Cancel Screen ("Uninstall Canceled" / "Greenlight Unchanged" / [Done])
        p2b.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                op_state: LifecycleOpState::Failed {
                    op: LifecycleOpKind::Uninstall,
                    reason: Some(InterlockBlockReason::VehicleMoving),
                    detail: StackStr::new(),
                },
                ..direct_usb_parked
            }),
            pt,
        );
        step_settled(&mut p2b, 20, &mut pt);
        shot("47-p2b-uninstall-step3-failed", &p2b, &mut renderer)?;

        // 48. Settings -> System Top Rows with Verified Ed25519 USB Key ("Update Greenlight · v2.1 · USB ›")
        p2b.handle_input(KodoInput::SystemLifecycleUpdated(direct_usb_parked), pt);
        for _ in 0..3 {
            p2b.handle_input(KodoInput::CommanderRotate(-1), pt); // Focus row 1: Update Greenlight
        }
        step_settled(&mut p2b, 45, &mut pt);
        shot("48-p2b-system-usb-update-row", &p2b, &mut renderer)?;

        // 49..54: Drive #8 Zero-CRUD Spatial Down-Bump Home Collapse & Spatial Device Horizon!
        let mut bt_t = 100.0f64;
        let mut bt_eng = KodoEngine::new_live();
        bt_eng.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            bt_t,
        );
        renderer.reset_carplay_to_black();
        step_settled(&mut bt_eng, 40, &mut bt_t);
        // 49. Home Stop 0 with 0 phones paired ("Pair Phone" sapphire-ice #7DD3FC, NO downward chevron!)
        shot("49-spatial-home-0-phones", &bt_eng, &mut renderer)?;

        // 50. Home Stop 0 with 1 phone paired (clean collapse — NO downward chevron!)
        bt_eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", true, false)]);
        bt_eng.handle_input(KodoInput::CarPlayConnected(true), bt_t);
        bt_eng.handle_input(KodoInput::GoScreen(Screen::Home), bt_t);
        renderer.seed_demo_textures(false);
        step_settled(&mut bt_eng, 55, &mut bt_t);
        shot("50-spatial-home-1-phone-collapse", &bt_eng, &mut renderer)?;

        // 51. Home Stop 0 with 2+ phones paired (whisper-subtle animated downward chevron ⌄ below Connected!)
        bt_eng.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", true, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        step_settled(&mut bt_eng, 20, &mut bt_t);
        shot("51-spatial-home-2-phones-chevron", &bt_eng, &mut renderer)?;

        // 52. Spatial Device Horizon via Mazda Down-Bump — Connected phone hero ("⌃ CarPlay" breadcrumb, NO top-left `<`!)
        bt_eng.handle_input(KodoInput::KeyPress(HardKey::Down), bt_t);
        step_settled(&mut bt_eng, 55, &mut bt_t);
        shot(
            "52-spatial-device-horizon-connected",
            &bt_eng,
            &mut renderer,
        )?;

        // 53. Spatial Device Horizon rotated to idle phone ("Sarah's iPhone" · "CarPlay")
        bt_eng.handle_input(KodoInput::CommanderRotate(1), bt_t);
        step_settled(&mut bt_eng, 50, &mut bt_t);
        shot(
            "53-spatial-device-horizon-idle-phone",
            &bt_eng,
            &mut renderer,
        )?;

        // 54. Spatial Device Horizon rotated to "Pair Phone" stop (#7DD3FC Bluetooth rune · "Wireless CarPlay")
        bt_eng.handle_input(KodoInput::CommanderRotate(1), bt_t);
        step_settled(&mut bt_eng, 50, &mut bt_t);
        shot(
            "54-spatial-device-horizon-pair-stop",
            &bt_eng,
            &mut renderer,
        )?;

        // =========================================================================
        // 55..66: Drive #7 Polish Bundle (Home Live Blur, #60a/b/c, Reverse Veil/Fade, #58 Exhale)
        // =========================================================================
        let mut d7_t = 200.0f64;
        let mut d7 = KodoEngine::new_live();
        d7.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            d7_t,
        );
        d7.handle_input(KodoInput::CarPlayConnected(true), d7_t);
        d7.handle_input(KodoInput::GoScreen(Screen::Home), d7_t);
        renderer.seed_demo_textures(false);
        step_settled(&mut d7, 60, &mut d7_t);
        // 55. Lush Home blurred CarPlay (Night, vib=0.78, smokedMist=0.22)
        shot("55-drive7-home-blur-night", &d7, &mut renderer)?;

        // 56. Lush Home blurred CarPlay (Day, vib=0.68)
        renderer.seed_demo_textures(true);
        d7.handle_input(KodoInput::IlluminationChanged { day_mode: true }, d7_t);
        step_settled(&mut d7, 60, &mut d7_t);
        shot("56-drive7-home-blur-day", &d7, &mut renderer)?;

        // 57. Retained Home CarPlay blur across transient DMABUF detach (Night)
        renderer.seed_demo_textures(false);
        d7.handle_input(KodoInput::IlluminationChanged { day_mode: false }, d7_t);
        step_settled(&mut d7, 60, &mut d7_t);
        renderer.snapshot_carplay_blur_before_detach(d7.frame().day_w);
        renderer.set_external_carplay_texture(None);
        shot("57-drive7-home-blur-retained", &d7, &mut renderer)?;

        // 58. #60a StandbyMode::Pairing active Bluetooth rune emblem (#7DD3FC + side arcs)
        let mut d7_pair = KodoEngine::new_live();
        d7_pair.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            d7_t,
        );
        step_settled(&mut d7_pair, 20, &mut d7_t);
        d7_pair.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), d7_t); // -> StandbyMode::Pairing
        step_settled(&mut d7_pair, 60, &mut d7_t);
        shot("58-drive7-standby-bt-pairing-rune", &d7_pair, &mut renderer)?;

        // 59. #60a StandbyMode::Pairing paused titanium Bluetooth rune
        d7_pair.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
        step_settled(&mut d7_pair, 20, &mut d7_t);
        shot("59-drive7-standby-bt-paused", &d7_pair, &mut renderer)?;

        // 60. #60b Maps optional-SD empty state (Night: living cobalt mist + weaving perspective roads)
        renderer.reset_carplay_to_black();
        let mut d7_maps = KodoEngine::new_live();
        d7_maps.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            d7_t,
        );
        d7_maps.handle_input(KodoInput::GoScreen(Screen::Maps), d7_t);
        step_settled(&mut d7_maps, 65, &mut d7_t);
        shot_map(
            "60-drive7-maps-empty-roads-night",
            &d7_maps,
            &mut renderer,
            None,
        )?;

        // 61. #60b Maps optional-SD empty state (Day)
        d7_maps.handle_input(KodoInput::IlluminationChanged { day_mode: true }, d7_t);
        step_settled(&mut d7_maps, 65, &mut d7_t);
        shot_map(
            "61-drive7-maps-empty-roads-day",
            &d7_maps,
            &mut renderer,
            None,
        )?;

        // 62..64. Reverse entry 140 ms dimming veil -> 160 ms fade-in -> 220 ms exit crossfade
        renderer.seed_demo_textures(false);
        d7.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: false,
                warming_up: true,
            },
            d7_t,
        );
        d7.handle_input(KodoInput::ReverseChanged { engaged: true }, d7_t);
        step_settled(&mut d7, 5, &mut d7_t); // ~83 ms into 140 ms entry veil
        shot("62-drive7-reverse-entry-veil", &d7, &mut renderer)?;

        // 63. Reverse LiveVideo mid fade-in (~50 ms into 160 ms)
        d7.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: true,
                warming_up: false,
            },
            d7_t,
        );
        step_settled(&mut d7, 3, &mut d7_t);
        shot("63-drive7-reverse-fadein-50ms", &d7, &mut renderer)?;

        // Settle Reverse then exit -> 64. Mid 220 ms exit crossfade (~83 ms into 220 ms)
        step_settled(&mut d7, 15, &mut d7_t);
        d7.handle_input(KodoInput::ReverseChanged { engaged: false }, d7_t);
        step_settled(&mut d7, 5, &mut d7_t);
        shot("64-drive7-reverse-exit-crossfade", &d7, &mut renderer)?;

        // 65..66. #58 ACC-OFF Horizon Exhale (t=83 ms collapsing horizon + t=166 ms starlight ember)
        step_settled(&mut d7, 20, &mut d7_t);
        d7.handle_input(KodoInput::WakeSleep { awake: false }, d7_t);
        step_settled(&mut d7, 5, &mut d7_t); // ~83 ms into 220 ms exhale
        shot("65-drive7-acc-off-exhale-83ms", &d7, &mut renderer)?;
        step_settled(&mut d7, 5, &mut d7_t); // ~166 ms into 220 ms exhale (pinpoint starlight ember!)
        shot("66-drive7-acc-off-exhale-166ms", &d7, &mut renderer)?;

        // =========================================================================
        // 67..73: Drive #8 In-Place Pairing Bloom, Settings -> Phones & Single-Pass Transitions
        // =========================================================================
        let mut d8_t = 300.0f64;
        let mut d8 = KodoEngine::new_live();
        d8.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            d8_t,
        );
        d8.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", true, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        renderer.reset_carplay_to_black();
        step_settled(&mut d8, 25, &mut d8_t);
        // 67. Bloomed In-Place Pairing View on the exact same Curved Horizon!
        d8.handle_input(KodoInput::KeyPress(HardKey::Down), d8_t); // -> Spatial Device Horizon
        d8.handle_input(KodoInput::CommanderRotate(2), d8_t); // -> "Pair Phone" stop
        d8.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), d8_t); // Bloom In-Place Pairing!
        step_settled(&mut d8, 55, &mut d8_t);
        shot("67-spatial-inplace-pairing-bloom", &d8, &mut renderer)?;

        // 68. Settings -> Phones resting clean rows ("Phones" tab, sapphire-ice "Pair New Phone ›", co-mingled phones!)
        d8.handle_input(KodoInput::KeyPress(HardKey::Home), d8_t);
        d8.handle_input(KodoInput::CarPlayConnected(true), d8_t);
        d8.set_system_telemetry(
            "Live USB · Persistent",
            "v1.0.0 · i.MX6Q",
            "Online",
            "Connected · 60 FPS",
        );
        d8.handle_input(KodoInput::GoScreen(Screen::Settings), d8_t);
        d8.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
            d8_t,
        );
        d8.handle_input(KodoInput::KeyPress(HardKey::Down), d8_t); // Rail -> Pane row 0 ("Pair New Phone")
        d8.handle_input(KodoInput::CommanderRotate(1), d8_t); // focus "Alex's iPhone"
        step_settled(&mut d8, 45, &mut d8_t);
        shot("68-settings-phones-clean-rows", &d8, &mut renderer)?;

        // 69. CarPlay -> Reverse 200 ms single-pass optical crossfade (mid-crossfade at ~67 ms!)
        renderer.seed_demo_textures(false);
        d8.handle_input(KodoInput::KeyPress(HardKey::Back), d8_t);
        d8.handle_input(KodoInput::CarPlayConnected(true), d8_t);
        d8.handle_input(KodoInput::CarPlayVideoReady(true), d8_t);
        d8.handle_input(KodoInput::GoScreen(Screen::CarPlay), d8_t);
        step_settled(&mut d8, 30, &mut d8_t);
        renderer.render_frame(&d8, target_fbo);
        d8.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: false,
                warming_up: true,
            },
            d8_t,
        );
        d8.handle_input(KodoInput::ReverseChanged { engaged: true }, d8_t);
        step_settled(&mut d8, 10, &mut d8_t);
        // Lock CVBS -> frame 0 snapshots CarPlay blur -> capture mid-crossfade (~50 ms)!
        d8.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: true,
                warming_up: false,
            },
            d8_t,
        );
        for _ in 0..3 {
            d8_t += 1.0 / 60.0;
            d8.step(1.0 / 60.0, d8_t);
            renderer.render_frame(&d8, target_fbo);
        }
        shot(
            "69-drive8-reverse-entry-singlepass-50ms",
            &d8,
            &mut renderer,
        )?;

        // 70. Reverse Exit Phase 2 HoldingCarPlay: serene 1.06x blurred Reverse + 0.14 smoke!
        step_settled(&mut d8, 16, &mut d8_t);
        renderer.render_frame(&d8, target_fbo);
        d8.handle_input(KodoInput::CarPlayVideoReady(false), d8_t);
        d8.handle_input(KodoInput::ReverseChanged { engaged: false }, d8_t);
        for _ in 0..12 {
            d8_t += 1.0 / 60.0;
            d8.step(1.0 / 60.0, d8_t);
            renderer.render_frame(&d8, target_fbo);
        }
        shot("70-drive8-reverse-exit-blur-hold", &d8, &mut renderer)?;

        // 71. Reverse Exit Phase 3 UnblurringCarPlay: mid rack-focus blurred Reverse -> crisp CarPlay!
        d8.handle_input(KodoInput::CarPlayVideoReady(true), d8_t);
        for _ in 0..5 {
            d8_t += 1.0 / 60.0;
            d8.step(1.0 / 60.0, d8_t);
            renderer.render_frame(&d8, target_fbo);
        }
        shot("71-drive8-reverse-exit-unblur-carplay", &d8, &mut renderer)?;

        // 72. Home -> CarPlay mid-exhale + serene 1.18x blurred CarPlay hold awaiting fresh IDR!
        step_settled(&mut d8, 16, &mut d8_t);
        d8.handle_input(KodoInput::GoScreen(Screen::Home), d8_t);
        step_settled(&mut d8, 35, &mut d8_t);
        renderer.render_frame(&d8, target_fbo);
        renderer.snapshot_carplay_blur_before_detach(d8.frame().day_w);
        renderer.set_external_carplay_texture(None);
        d8.handle_input(KodoInput::CarPlayVideoReady(false), d8_t);
        d8.handle_input(KodoInput::GoScreen(Screen::CarPlay), d8_t);
        for _ in 0..5 {
            d8_t += 1.0 / 60.0;
            d8.step(1.0 / 60.0, d8_t);
            renderer.render_frame(&d8, target_fbo);
        }
        shot("72-drive8-home-to-carplay-exhale-83ms", &d8, &mut renderer)?;
        for _ in 0..10 {
            d8_t += 1.0 / 60.0;
            d8.step(1.0 / 60.0, d8_t);
            renderer.render_frame(&d8, target_fbo);
        }
        shot("73-drive8-home-to-carplay-blur-hold", &d8, &mut renderer)?;

        // =========================================================================
        // 74..83: Drive #8 Concept #7 Sculpted Right Crescent Volume HUD (Auto Pearl <-> Night!)
        // =========================================================================
        // Realistic bright white Apple Maps Daylight CarPlay stress-test texture (right-edge Y ~= 236)
        let mut day_maps_rgba = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        for y in 0..SCREEN_H {
            for x in 0..SCREEN_W {
                let fx = x as f32;
                let fy = y as f32;
                // Warm daylight map land base (#F3F1EA)
                let mut r = 243u8;
                let mut g = 241u8;
                let mut b = 234u8;
                // Subtle city block street grid
                if (x % 46 < 3) || (y % 42 < 3) {
                    r = 255;
                    g = 255;
                    b = 255;
                }
                // Coastal blue bay on upper-right (tests frosted pearl glass tinting!)
                let bay_edge = 600.0 + (fy * 0.015).sin() * 28.0 + (fy - 220.0) * 0.18;
                if fx > bay_edge && fy < 210.0 {
                    r = 182;
                    g = 216;
                    b = 242;
                }
                // Green urban park patch on lower-right
                let dx_p = (fx - 690.0) / 86.0;
                let dy_p = (fy - 340.0) / 68.0;
                if dx_p * dx_p + dy_p * dy_p < 1.0 {
                    r = 205;
                    g = 232;
                    b = 197;
                }
                // Golden arterial highway curving right through x=580..760
                let hwy_x = 650.0 + (fy - 240.0) * 0.28 + (fy * 0.014).sin() * 22.0;
                let d_hwy = (fx - hwy_x).abs();
                if d_hwy < 7.5 {
                    r = 250;
                    g = 204;
                    b = 78;
                } else if d_hwy < 10.0 {
                    r = 214;
                    g = 158;
                    b = 46;
                }
                // Active CarPlay navigation route (saturated blue) along center
                let rt_x = 390.0 + (fy - 240.0) * 0.14;
                if (fx - rt_x).abs() < 6.0 {
                    r = 37;
                    g = 132;
                    b = 246;
                }
                // Left CarPlay sidebar dock (#E5E7EB)
                if x < 64 {
                    r = 229;
                    g = 231;
                    b = 235;
                }
                let off = ((y * SCREEN_W + x) * 4) as usize;
                day_maps_rgba[off] = r;
                day_maps_rgba[off + 1] = g;
                day_maps_rgba[off + 2] = b;
                day_maps_rgba[off + 3] = 255;
            }
        }

        let mut v_t = 400.0f64;
        let mut vol_eng = KodoEngine::new_live();
        vol_eng.handle_input(KodoInput::CarPlayConnected(true), v_t);
        vol_eng.handle_input(KodoInput::CarPlayVideoReady(true), v_t);
        vol_eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), v_t);
        step_settled(&mut vol_eng, 35, &mut v_t);

        // 74. Concept #7 Daylight Pearl — Music Active (100% flat architectural #0F172A, ZERO shadow/halo/text!)
        renderer.upload_carplay_rgba(&day_maps_rgba);
        vol_eng.handle_input(KodoInput::RightEdgeLuma(Some(236)), v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 32,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 20, &mut v_t); // settled Shown (0.33s > 280ms Ignition)
        shot("74-drive8-vol-pearl-music", &vol_eng, &mut renderer)?;

        // 75. Concept #7 Daylight Pearl — Quiescent Neutral Slate Mute (flat architectural #64748B, ZERO red!)
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 32,
                music_muted: true,
                show_overlay: true,
                is_user_mute: true,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 28, &mut v_t);
        shot("75-drive8-vol-pearl-muted", &vol_eng, &mut renderer)?;

        // 76. Concept #7 Daylight Pearl — Nav Active (flat architectural #0369A1 nav arrow & satin crescent!)
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 32,
                music_muted: false,
                show_overlay: false,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 160, &mut v_t); // let retract cleanly to Hidden so Nav latches cleanly
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Nav,
                latched_stream: AudioStream::Nav,
                level: 29,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 22, &mut v_t);
        shot("76-drive8-vol-pearl-nav", &vol_eng, &mut renderer)?;

        // 77. Concept #7 Daylight Pearl — Call Active (flat architectural #047857 minimalist handset!)
        step_settled(&mut vol_eng, 160, &mut v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Phone,
                latched_stream: AudioStream::Phone,
                level: 25,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 22, &mut v_t);
        shot("77-drive8-vol-pearl-call", &vol_eng, &mut renderer)?;

        // 78. Concept #7 Night Smoked — Music Active (luminous 16px halo + 8px blade + 2px white filament + jewel ember!)
        step_settled(&mut vol_eng, 160, &mut v_t);
        renderer.seed_demo_textures(false);
        vol_eng.handle_input(KodoInput::RightEdgeLuma(Some(28)), v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 34,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 22, &mut v_t);
        shot("78-drive8-vol-night-music", &vol_eng, &mut renderer)?;

        // 79. Concept #7 Night Smoked — Nav Active (#7DD3FC sky luminous blade + arrow!)
        step_settled(&mut vol_eng, 160, &mut v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Nav,
                latched_stream: AudioStream::Nav,
                level: 30,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 22, &mut v_t);
        shot("79-drive8-vol-night-nav", &vol_eng, &mut renderer)?;

        // 80. Concept #7 Night Smoked — Call Active (#6EE7B7 mint luminous blade + handset!)
        step_settled(&mut vol_eng, 160, &mut v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Phone,
                latched_stream: AudioStream::Phone,
                level: 26,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 22, &mut v_t);
        shot("80-drive8-vol-night-call", &vol_eng, &mut renderer)?;

        // 81. Concept #7 Night Smoked — Quiescent Brushed Titanium Mute (#94A3B8, ZERO red!)
        step_settled(&mut vol_eng, 160, &mut v_t);
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 34,
                music_muted: true,
                show_overlay: true,
                is_user_mute: true,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 28, &mut v_t);
        shot("81-drive8-vol-night-muted", &vol_eng, &mut renderer)?;

        // 82. Concept #7 Mid-Ignition (~48% into 280 ms Kodo Crescent Ignition: crescent unfurling from ember!)
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 34,
                music_muted: false,
                show_overlay: false,
                is_user_mute: false,
            },
            v_t,
        );
        step_settled(&mut vol_eng, 160, &mut v_t); // Hidden
        vol_eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 35,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            v_t,
        ); // triggers Entering(0.0)
        step_settled(&mut vol_eng, 8, &mut v_t); // 8/60s = 133ms (~47.6% into 280ms Ignition!)
        shot("82-drive8-vol-night-mid-ignition", &vol_eng, &mut renderer)?;

        // 83. Concept #7 Mid-Eclipse-Retract (~47% into 320 ms Retract: symmetrical bow folding into ember!)
        step_settled(&mut vol_eng, 10, &mut v_t); // finish Ignition -> Shown
        step_settled(&mut vol_eng, 108, &mut v_t); // finish 1.80s hold -> Exiting(0.0)
        step_settled(&mut vol_eng, 9, &mut v_t); // 9/60s = 150ms (~46.9% into 320ms Retract!)
        shot("83-drive8-vol-night-mid-retract", &vol_eng, &mut renderer)?;

        // 84. Concept #7 Late Eclipse-Retract (~69% into 320 ms: pinpoint starlight ember dissolving!)
        step_settled(&mut vol_eng, 4, &mut v_t); // 13/60s = 217ms (~67.7% into 320ms Retract!)
        shot("84-drive8-vol-night-late-retract", &vol_eng, &mut renderer)?;

        // 85..87: Drive #8 Settings -> Phones Inline Expansion & Spatial Device Horizon Connecting State!
        let mut sp_t = 500.0f64;
        let mut sp = KodoEngine::new_live();
        sp.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            sp_t,
        );
        sp.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", true, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        sp.handle_input(KodoInput::CarPlayConnected(true), sp_t);
        sp.set_system_telemetry(
            "Live USB · Persistent",
            "v1.0.0 · i.MX6Q",
            "Online",
            "Connected · 60 FPS",
        );
        renderer.reset_carplay_to_black();
        sp.handle_input(KodoInput::GoScreen(Screen::Settings), sp_t);
        sp.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
            sp_t,
        );
        sp.handle_input(KodoInput::KeyPress(HardKey::Down), sp_t); // Rail -> Pane row 0 ("Pair New Phone")
        sp.handle_input(KodoInput::CommanderRotate(1), sp_t); // row 1 ("Alex's iPhone")
        sp.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), sp_t); // Expand inline!
        step_settled(&mut sp, 45, &mut sp_t);
        // 85. Settings -> Phones Inline Expanded — Left ("Disconnect") focused w/ emerald aura & beam!
        shot("85-settings-phones-inline-disconnect", &sp, &mut renderer)?;

        // 86. Settings -> Phones Inline Expanded — Right (instant 1-push "Forget") focused in warm amber #FDE68A!
        sp.handle_input(KodoInput::CommanderRotate(1), sp_t);
        step_settled(&mut sp, 35, &mut sp_t);
        shot("86-settings-phones-inline-forget-amber", &sp, &mut renderer)?;

        // 87. Spatial Device Horizon mid-connect ("Connecting…" + "Cancel" + animated arcs + flowing emerald bead!)
        let mut sp_conn = KodoEngine::new_live();
        sp_conn.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            sp_t,
        );
        sp_conn.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", false, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        step_settled(&mut sp_conn, 25, &mut sp_t);
        sp_conn.handle_input(KodoInput::KeyPress(HardKey::Down), sp_t); // Home Stop 0 -> Spatial Device Horizon
        sp_conn.handle_input(KodoInput::CommanderRotate(1), sp_t); // -> Sarah's Pixel 9
        sp_conn.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), sp_t); // 1-step connect!
        step_settled(&mut sp_conn, 42, &mut sp_t);
        shot(
            "87-spatial-device-horizon-connecting",
            &sp_conn,
            &mut renderer,
        )?;

        // 88..89: Volume HUD v2 Macro Right Crescent at realistic cruising volume (~22% linear -> ~36% tapered, 2 waves!)
        let mut cv_t = 600.0f64;
        let mut cvol = KodoEngine::new_live();
        cvol.handle_input(KodoInput::CarPlayConnected(true), cv_t);
        cvol.handle_input(KodoInput::CarPlayVideoReady(true), cv_t);
        cvol.handle_input(KodoInput::GoScreen(Screen::CarPlay), cv_t);
        step_settled(&mut cvol, 35, &mut cv_t);
        renderer.upload_carplay_rgba(&day_maps_rgba);
        cvol.handle_input(KodoInput::RightEdgeLuma(Some(236)), cv_t);
        cvol.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 9,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            cv_t,
        );
        step_settled(&mut cvol, 22, &mut cv_t);
        shot("88-vol-v2-pearl-cruising-22pct", &cvol, &mut renderer)?;

        step_settled(&mut cvol, 160, &mut cv_t);
        renderer.seed_demo_textures(false);
        cvol.handle_input(KodoInput::RightEdgeLuma(Some(28)), cv_t);
        cvol.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 9,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            cv_t,
        );
        step_settled(&mut cvol, 22, &mut cv_t);
        shot("89-vol-v2-night-cruising-22pct", &cvol, &mut renderer)?;

        // 90. Home Stop 0 + Volume HUD v2 (proves lightweight zero-VOL_VEIL curved obsidian cushion over flanking "FM Radio"!)
        step_settled(&mut cvol, 160, &mut cv_t);
        cvol.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            cv_t,
        );
        cvol.set_paired_devices(&[
            PairedDeviceUi::new("Alex's iPhone", true, false),
            PairedDeviceUi::new("Sarah's iPhone", false, false),
        ]);
        cvol.handle_input(KodoInput::GoScreen(Screen::Home), cv_t);
        step_settled(&mut cvol, 45, &mut cv_t);
        cvol.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 10,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            cv_t,
        );
        step_settled(&mut cvol, 22, &mut cv_t);
        shot("90-home-with-vol-v2-night", &cvol, &mut renderer)?;

        // =========================================================================
        // 91..95: B3 Spatial-Split Pure-Kodo USB Popup & Confirm Overlays
        // =========================================================================
        let mut b3_t = 700.0f64;
        let b3_bundle = greenlight_kodo::state::UsbOsBundleUi::new(
            "Greenlight",
            "2.1.0",
            "preview-b3-bundle",
            true,
        );

        // 91. B3 USB Popup over bright Light CarPlay Maps (real 4-pass Kawase blur + radial scrim + unclipped Luminous Beam!)
        let mut b3_cp = KodoEngine::new_live();
        b3_cp.handle_input(KodoInput::IlluminationChanged { day_mode: true }, b3_t);
        b3_cp.handle_input(KodoInput::CarPlayConnected(true), b3_t);
        b3_cp.handle_input(KodoInput::CarPlayVideoReady(true), b3_t);
        b3_cp.handle_input(KodoInput::GoScreen(Screen::CarPlay), b3_t);
        step_settled(&mut b3_cp, 40, &mut b3_t);
        renderer.upload_carplay_rgba(&day_maps_rgba);
        renderer.render_frame(&b3_cp, target_fbo);
        b3_cp.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle: b3_bundle });
        for _ in 0..40 {
            b3_t += 1.0 / 60.0;
            b3_cp.step(1.0 / 60.0, b3_t);
            renderer.render_frame(&b3_cp, target_fbo);
        }
        shot("91-b3-usb-modal-carplay-day", &b3_cp, &mut renderer)?;

        // 92. B3 USB Popup over Dark Home (no active CarPlay bokeh -> deep obsidian atmosphere + unclipped beam!)
        let mut b3_home = KodoEngine::new_live();
        b3_home.handle_input(
            KodoInput::ClockSync {
                hour_24: 10,
                minute: 14,
                date_label: StackStr::from_str_trunc("SUN · DEC 7"),
                clock_valid: true,
                outside_temp_f: Some(46),
            },
            b3_t,
        );
        renderer.reset_carplay_to_black();
        step_settled(&mut b3_home, 40, &mut b3_t);
        b3_home.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle: b3_bundle });
        step_settled(&mut b3_home, 40, &mut b3_t);
        shot("92-b3-usb-modal-home", &b3_home, &mut renderer)?;

        // 93. B3 USB Popup (Try focused) over FM Radio atmosphere
        let mut b3_fm = KodoEngine::new_live();
        b3_fm.handle_input(KodoInput::GoScreen(Screen::Fm), b3_t);
        step_settled(&mut b3_fm, 40, &mut b3_t);
        b3_fm.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle: b3_bundle });
        b3_fm.handle_input(KodoInput::CommanderRotate(1), b3_t); // focus "Try"
        step_settled(&mut b3_fm, 40, &mut b3_t);
        shot("93-b3-usb-modal-fm-try", &b3_fm, &mut renderer)?;

        // 94. B3 Destructive Confirm ("Clear Pairings?" -> "Clear All" focused -> calm crimson unclipped aura + beam!)
        b3_cp.cancel_confirm();
        step_settled(&mut b3_cp, 30, &mut b3_t);
        renderer.upload_carplay_rgba(&day_maps_rgba);
        renderer.render_frame(&b3_cp, target_fbo);
        b3_cp.open_confirm(ConfirmKind::ClearPairings);
        b3_cp.handle_input(KodoInput::CommanderRotate(1), b3_t); // focus destructive "Clear All"
        for _ in 0..40 {
            b3_t += 1.0 / 60.0;
            b3_cp.step(1.0 / 60.0, b3_t);
            renderer.render_frame(&b3_cp, target_fbo);
        }
        shot("94-b3-confirm-clear-pairings-danger", &b3_cp, &mut renderer)?;

        // 95. B3 6-Digit SSP Pairing Confirm ("482 910" / "Pair · Alex's iPhone" / Cancel · Pair [focused]) over Light CarPlay
        b3_cp.cancel_confirm();
        step_settled(&mut b3_cp, 30, &mut b3_t);
        renderer.upload_carplay_rgba(&day_maps_rgba);
        renderer.render_frame(&b3_cp, target_fbo);
        b3_cp.handle_input(
            KodoInput::SspConfirmRequest {
                passkey: 482_910,
                device_name: StackStr::from_str_trunc("Alex's iPhone"),
            },
            b3_t,
        );
        for _ in 0..40 {
            b3_t += 1.0 / 60.0;
            b3_cp.step(1.0 / 60.0, b3_t);
            renderer.render_frame(&b3_cp, target_fbo);
        }
        shot("95-b3-ssp-confirm-carplay-day", &b3_cp, &mut renderer)?;

        // 96. B3 Return to Mazda Connect Confirm ("Mazda Connect?" / "Restarts into Mazda Connect" / Cancel · Restart)
        let mut b3_try = KodoEngine::new_live();
        b3_try.set_live_usb_try(true);
        step_settled(&mut b3_try, 25, &mut b3_t);
        b3_try.open_confirm(ConfirmKind::RebootToStock);
        b3_try.handle_input(KodoInput::CommanderRotate(1), b3_t); // focus "Restart"
        step_settled(&mut b3_try, 40, &mut b3_t);
        shot("96-b3-confirm-return-mazda-connect", &b3_try, &mut renderer)?;

        // ------------------------------------------------------------------
        // Wave 22B: Sculpted Low-Profile Mazda Crest Boot Veil (`Obsidian Ghost`)
        // ------------------------------------------------------------------
        let mut bv_t = 800.0f64;
        let mut bv = KodoEngine::new_live();
        bv.handle_input(
            KodoInput::ClockSync {
                hour_24: 9,
                minute: 41,
                date_label: StackStr::from_str_trunc("SAT · DEC 19"),
                clock_valid: true,
                outside_temp_f: Some(68),
            },
            bv_t,
        );
        bv.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(
            bv.try_arm_boot_veil(),
            "Boot Veil must arm with paired phone"
        );

        // 97. Boot Veil at t = 0.30 s (left rim catching light + bottom-right Alexander’s iPhone + spinner)
        for _ in 0..18 {
            bv_t += 1.0 / 60.0;
            bv.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv, target_fbo);
        }
        shot("97-boot-veil-t03", &bv, &mut renderer)?;

        // 98. Boot Veil at t = 2.00 s (gull-wing V catching light!)
        for _ in 0..102 {
            bv_t += 1.0 / 60.0;
            bv.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv, target_fbo);
        }
        shot("98-boot-veil-t20", &bv, &mut renderer)?;

        // 99. Volume HUD rendered directly over Boot Veil without disarming auto-launch
        let mut bv_vol = KodoEngine::new_live();
        bv_vol.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(bv_vol.try_arm_boot_veil());
        for _ in 0..120 {
            bv_t += 1.0 / 60.0;
            bv_vol.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_vol, target_fbo);
        }
        bv_vol.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: AudioStream::Music,
                latched_stream: AudioStream::Music,
                level: 28,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            bv_t,
        );
        for _ in 0..24 {
            bv_t += 1.0 / 60.0;
            bv_vol.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_vol, target_fbo);
        }
        shot("99-boot-veil-volume", &bv_vol, &mut renderer)?;

        // 100. Boot Veil -> CarPlay mid-transition (~70 ms: crest receding & dissolving over 1.12->1.00 CarPlay)
        let mut bv_cp = KodoEngine::new_live();
        bv_cp.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(bv_cp.try_arm_boot_veil());
        for _ in 0..120 {
            bv_t += 1.0 / 60.0;
            bv_cp.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_cp, target_fbo);
        }
        renderer.upload_carplay_rgba(&day_maps_rgba);
        bv_cp.handle_input(KodoInput::CarPlayConnected(true), bv_t);
        bv_cp.handle_input(KodoInput::CarPlayVideoReady(true), bv_t);
        for _ in 0..3 {
            bv_t += 1.0 / 60.0;
            bv_cp.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_cp, target_fbo);
        }
        shot("100-boot-veil-to-carplay", &bv_cp, &mut renderer)?;

        // 101. Boot Veil -> Home mid-bloom (~70 ms: crest receding & dissolving as Home blooms behind)
        let mut bv_home = KodoEngine::new_live();
        bv_home.handle_input(
            KodoInput::ClockSync {
                hour_24: 9,
                minute: 41,
                date_label: StackStr::from_str_trunc("SAT · DEC 19"),
                clock_valid: true,
                outside_temp_f: Some(68),
            },
            bv_t,
        );
        bv_home.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(bv_home.try_arm_boot_veil());
        renderer.reset_carplay_to_black();
        for _ in 0..120 {
            bv_t += 1.0 / 60.0;
            bv_home.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_home, target_fbo);
        }
        bv_home.handle_input(KodoInput::CommanderRotate(1), bv_t);
        for _ in 0..3 {
            bv_t += 1.0 / 60.0;
            bv_home.step(1.0 / 60.0, bv_t);
            renderer.render_frame(&bv_home, target_fbo);
        }
        shot("101-boot-veil-to-home", &bv_home, &mut renderer)?;

        // 102..107. Wave 29 Vehicle App + Settings -> Vehicle Parity Previews
        render_wave29_suite(&mut renderer, true)?;

        // Benchmark 120 frames of Home + Kawase + Ribbons + MSDF for frame-time report
        let b0 = Instant::now();
        for _ in 0..120 {
            t += 1.0 / 60.0;
            engine.step(1.0 / 60.0, t);
            renderer.render_frame(&engine, target_fbo);
        }
        unsafe { (renderer.gl().finish)() };
        let avg_ms = (b0.elapsed().as_secs_f64() * 1000.0) / 120.0;
        println!(
            "120-frame average (macOS real GPU): {avg_ms:.3} ms/frame ({:.1} FPS equiv)",
            1000.0 / avg_ms.max(0.001)
        );

        Ok(())
    }
} // mod macos_preview

#[cfg(target_os = "macos")]
fn main() -> Result<(), String> {
    macos_preview::run()
}

#[cfg(not(target_os = "macos"))]
fn main() {
    eprintln!(
        "kodo_preview currently uses macOS CGL offscreen host; use DRM/GBM/EGL on Linux ARMv7."
    );
}
