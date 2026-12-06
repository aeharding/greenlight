//! End-to-End Deterministic Driving Scenario, Soak & Safety-Gate Harness (Issue #17)
//!
//! Exercises the real cross-crate Greenlight OS stack in closed loop without bench hardware:
//!   `MazdaGen1Hal` (Audio/DSP + Day/Night 2-stage LVDS Backlight + SmartHardKeys + FM/RDS + VIP)
//!     ↔ `greenlight-kodo` (`KodoEngine` + zero-alloc `hal_bridge`)
//!     ↔ `greenlight-compositor` (`CompositorState` surface arbiter)
//!     ↔ `greenlight-recorder` (`.glrec` CRC32 flight log + `.glvid` H.264 ring snapshot/replay)
//!
//! Also regression-tests `scripts/check-safety-invariants.sh` against both the live repository
//! and synthetic Zero-Brick / GLSL / DRM / Licensing violation fixtures.

use greenlight_compositor::{ActiveSurface, CompositorState};
use greenlight_hal::{
    AudioCommand, AudioStream, AutoScreenOffTimeout, CameraCommand, CameraEvent, CarCommand,
    CarEvent, CarHal, CarKey, DisplayCommand, Gear, InputEvent, PowerCommand, PowerEvent,
    ProjectionKind, ReverseSource, RotaryId, ShutdownReason, TouchPhase, VehicleEvent,
    WakeReason,
};
use greenlight_hal_mazda_gen1::audio::{
    DEFAULT_CALL_DUCK_DB, DEFAULT_NAV_DUCK_DB, MIN_PROMPT_VOLUME_FLOOR,
};
use greenlight_hal_mazda_gen1::backlight::{
    BacklightConfig, DEFAULT_DAY_BRIGHTNESS, DEFAULT_NIGHT_BRIGHTNESS, REVERSE_MIN_BRIGHTNESS,
    WakeOutcome, WakeTrigger,
};
use greenlight_hal_mazda_gen1::vip::{
    MSG_CAM_PWR_EN, MSG_MAP_NORMAL_MODE, MSG_MAP_POWERDOWN_READY, MSG_POWER_HOLD,
};
use greenlight_hal_mazda_gen1::MazdaGen1Hal;
use greenlight_hal_sim::{DrivingScript, SimClock, SimHal};
use greenlight_kodo::hal_bridge::{hal_event_to_kodo_input, kodo_action_to_hal_commands};
use greenlight_kodo::state::{KodoAction, KodoEngine, KodoFrameState, KodoInput, Screen};
use greenlight_recorder::{
    FlightEvent, FlightRecord, GlrecWriter, H264_ENTRY_MAGIC, H264_FLAG_HAS_SPS, H264_FLAG_IDR,
    H264_RING_HEADER_BYTES, H264_RING_MAGIC, read_glrec, read_glvid, write_h264_ring_snapshot,
};
use std::io::Cursor;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Closed-loop deterministic vehicle simulation rig integrating HAL, Kodo UI,
/// Compositor arbitration, and CRC32 `.glrec` flight recording.
struct VehicleRig {
    clock: SimClock,
    hal: MazdaGen1Hal,
    kodo: KodoEngine,
    compositor: CompositorState,
    recorder: GlrecWriter<Vec<u8>>,
    powerdown_rejections: usize,
    wake_blips_consumed: usize,
    actions_observed: Vec<KodoAction>,
    frame_seq: u32,
}

impl VehicleRig {
    fn new() -> Self {
        let mut hal = MazdaGen1Hal::new();
        hal.audio.init(0).expect("init mock TLV320 codec");
        Self {
            clock: SimClock::new_60hz(),
            hal,
            kodo: KodoEngine::new(),
            compositor: CompositorState::new(),
            recorder: GlrecWriter::new(Vec::new()),
            powerdown_rejections: 0,
            wake_blips_consumed: 0,
            actions_observed: Vec::new(),
            frame_seq: 0,
        }
    }

    fn log_record(&mut self, src: &str, ev: FlightEvent) {
        let rec = FlightRecord {
            ts_us: self.clock.now_us(),
            src: src.into(),
            ev,
        };
        self.recorder
            .push_record(&rec)
            .expect("push flight record into glrec");
    }

    /// Cold-boot power hold + normal mode handshake.
    fn cold_boot(&mut self) {
        self.hal
            .send_command(CarCommand::Power(PowerCommand::SetPowerHold { hold: true }))
            .expect("assert VIP power hold");
        self.hal
            .send_command(CarCommand::Power(PowerCommand::SignalNormalMode))
            .expect("signal VIP normal mode");
        self.log_record(
            "sim-rig",
            FlightEvent::Mark {
                reason: "cold_boot_ready".into(),
                manual: false,
            },
        );
    }

    /// Inject one Layer-1 hardware/vehicle `CarEvent` through the full closed-loop stack.
    fn inject_event(&mut self, event: CarEvent) {
        let now_ms = self.clock.now_ms();
        let now_s = self.clock.now_s();

        // 1. Update hardware-owned Mazda HAL subsystems first (FMVSS 111 Reverse, Day/Night, Wake).
        let mut consumed_for_wake = false;
        match &event {
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                let _ = self.hal.hardkeys.on_reverse_gpio(*engaged);
                self.hal
                    .backlight
                    .set_reverse_engaged(*engaged, now_ms)
                    .expect("backlight reverse update");
                let _ = self
                    .hal
                    .send_command(CarCommand::Camera(CameraCommand::SetCameraPower {
                        enabled: *engaged,
                    }));
                self.log_record(
                    "vip-hal",
                    FlightEvent::Mark {
                        reason: if *engaged {
                            "reverse_engaged".into()
                        } else {
                            "reverse_disengaged".into()
                        },
                        manual: false,
                    },
                );
            }
            CarEvent::Vehicle(ev @ VehicleEvent::IlluminationChanged { .. }) => {
                let _ = self
                    .hal
                    .backlight
                    .on_vehicle_event(ev, now_ms)
                    .expect("backlight illumination update");
            }
            CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                ..
            })
            | CarEvent::Input(InputEvent::Button { pressed: true, .. }) => {
                if self
                    .hal
                    .backlight
                    .trigger_wake(WakeTrigger::Commander, now_ms)
                    .expect("commander wake")
                    == WakeOutcome::ConsumedForWake
                {
                    consumed_for_wake = true;
                    self.wake_blips_consumed += 1;
                }
            }
            CarEvent::Input(InputEvent::Touch {
                slot: 0,
                phase: TouchPhase::Down,
                x,
                y,
            }) => {
                self.log_record(
                    "lvds-touch",
                    FlightEvent::TouchRaw {
                        slot: 0,
                        phase: 0,
                        x: *x,
                        y: *y,
                        poll_us: 1400,
                    },
                );
                if self
                    .hal
                    .backlight
                    .trigger_wake(WakeTrigger::Touch, now_ms)
                    .expect("touch wake")
                    == WakeOutcome::ConsumedForWake
                {
                    consumed_for_wake = true;
                    self.wake_blips_consumed += 1;
                }
            }
            CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Volume,
                ..
            }) => {
                let _ = self
                    .hal
                    .backlight
                    .trigger_wake(WakeTrigger::AudioControl, now_ms)
                    .expect("audio wake");
            }
            _ => {}
        }

        // 2. Always keep compositor safety arbiter synchronized.
        self.compositor.on_hal_event(&event);

        // 3. Forward non-consumed events into Kodo UI engine via zero-alloc `hal_bridge`.
        if !consumed_for_wake && let Some(ki) = hal_event_to_kodo_input(&event) {
            self.kodo.handle_input(ki, now_s);
        }

        // 4. Drain outbound Kodo actions back into MazdaGen1Hal.
        self.drain_kodo_actions();
    }

    fn drain_kodo_actions(&mut self) {
        let actions: Vec<KodoAction> = self.kodo.drain_actions().collect();
        for act in actions {
            self.actions_observed.push(act);
            for cmd in kodo_action_to_hal_commands(act) {
                match self.hal.send_command(cmd.clone()) {
                    Ok(()) => {}
                    Err(_)
                        if matches!(
                            cmd,
                            CarCommand::Power(PowerCommand::SignalPowerdownReady)
                                | CarCommand::Power(PowerCommand::SetPowerHold { hold: false })
                        ) =>
                    {
                        // Expected FMVSS 111 inhibition if powerdown attempted during Reverse!
                        self.powerdown_rejections += 1;
                    }
                    Err(e) => panic!("unexpected HAL command error for {cmd:?}: {e}"),
                }
            }
        }
    }

    /// Advance one deterministic 60 Hz frame, enforcing hard real-time & FMVSS 111 invariants.
    fn step_frame(&mut self, record_drm_flip: bool) {
        self.clock.advance();
        let now_ms = self.clock.now_ms();
        let now_s = self.clock.now_s();
        let dt_s = self.clock.dt_s();

        self.hal.tick(now_ms).expect("hal tick");

        // Drain any feedback events emitted by HAL commands back into compositor/kodo (skipping
        // IlluminationChanged echo so we don't spin a feedback loop with Kodo's SetDayMode action).
        while let Some(ev) = self.hal.poll_event().expect("poll hal") {
            self.compositor.on_hal_event(&ev);
        }

        let frame = self.kodo.step(dt_s, now_s).clone();
        self.drain_kodo_actions();
        self.frame_seq = self.frame_seq.wrapping_add(1);

        if record_drm_flip {
            self.log_record(
                "kodo-drm",
                FlightEvent::DrmFlip {
                    seq: self.frame_seq,
                    plane: if self.hal.is_reverse_active() { 1 } else { 0 },
                    fb: self.frame_seq % 2,
                    flip_us: 4200,
                    gap_us: 16_667,
                    view: format!("{:?}", frame.screen),
                    live: true,
                    dmabuf: false,
                },
            );
        }

        self.assert_frame_invariants(&frame);
    }

    fn advance_ms(&mut self, duration_ms: u64, record_every_n: u32) {
        let frames = ((duration_ms * 60) / 1000).max(1);
        for i in 0..frames {
            let log = record_every_n > 0 && (i as u32).is_multiple_of(record_every_n);
            self.step_frame(log);
        }
    }

    fn run_script(&mut self, script: &mut DrivingScript, total_ms: u64, record_every_n: u32) {
        let end_ms = self.clock.now_ms() + total_ms;
        let mut step_idx = 0u32;
        while self.clock.now_ms() < end_ms {
            let due = script.drain_due(self.clock.now_ms());
            for ev in due {
                self.inject_event(ev);
            }
            let log = record_every_n > 0 && step_idx.is_multiple_of(record_every_n);
            self.step_frame(log);
            step_idx = step_idx.wrapping_add(1);
        }
    }

    fn assert_frame_invariants(&self, f: &KodoFrameState) {
        // 1. Strict finiteness across all shader uniforms / 3D poses (never emit NaN/Inf to GC2000!)
        let floats = [
            f.time_s,
            f.wake,
            f.wake_text,
            f.cp_w,
            f.rev_w,
            f.day_w,
            f.steer_deg,
            f.cam_z,
            f.cam_vel,
            f.home_scroll,
            f.home_scroll_vel,
            f.vol_alpha,
            f.vol_norm,
            f.fm_needle_x,
            f.dot_pos[0],
            f.dot_pos[1],
            f.pose_home.pos[0],
            f.pose_home.pos[1],
            f.pose_home.pos[2],
            f.pose_home.rot[0],
            f.pose_home.rot[1],
            f.pose_home.rot[2],
        ];
        for (i, v) in floats.iter().enumerate() {
            assert!(
                v.is_finite(),
                "non-finite float at index {i} on frame {}: {v}",
                self.clock.frame()
            );
        }

        // 2. FMVSS 111 Unconditional Reverse invariants on every single active Reverse frame!
        if self.hal.is_reverse_active() {
            assert_eq!(f.screen, Screen::Reverse, "Kodo must be in Reverse screen");
            assert_eq!(f.rev_w, 1.0, "FMVSS 111 rev_w must cut to 1.0 in 0 ms");
            assert_eq!(
                self.compositor.active_surface(),
                ActiveSurface::BackupCamera,
                "Compositor must unconditionally lock onto BackupCamera"
            );
            let bl = self.hal.backlight.state();
            assert!(
                bl.hardware_level >= REVERSE_MIN_BRIGHTNESS,
                "FMVSS 111 backlight must remain >= {REVERSE_MIN_BRIGHTNESS} during Reverse, got {}",
                bl.hardware_level
            );
            assert_eq!(bl.scrim_alpha, 0, "Reverse must never render black scrim");
            assert!(!bl.screen_off, "Display must never turn off during Reverse");
        }

        // 3. Shared-DAC Audio invariant: foreground Call/Nav/Voice NEVER attenuated on master stage!
        let active_stream = self.hal.audio.active_stream();
        if active_stream != AudioStream::Media {
            assert_eq!(
                self.hal.audio.hardware().last_master_duck_db,
                0,
                "shared master DAC must never attenuate foreground {:?}",
                active_stream
            );
        }
    }
}

#[test]
fn e2e_cold_boot_commander_fm_tune_and_polite_audio_ducking() {
    let mut rig = VehicleRig::new();
    rig.cold_boot();

    // Verify VIP power-hold & normal-mode handoff frames on cold boot
    assert_eq!(rig.hal.pop_vip_tx().unwrap().msg_id, MSG_POWER_HOLD);
    assert_eq!(rig.hal.pop_vip_tx().unwrap().msg_id, MSG_MAP_NORMAL_MODE);

    // Let signature Ignition Wake breath spring settle (800 ms)
    rig.advance_ms(800, 10);
    assert_eq!(rig.kodo.frame().screen, Screen::Home);
    assert!(rig.kodo.frame().wake > 0.9);

    // Press Music hard key -> enters FM/USB screen, then rotate Commander to pick another preset
    rig.inject_event(CarEvent::Input(InputEvent::Button {
        key: CarKey::Music,
        pressed: true,
    }));
    rig.advance_ms(100, 0);
    assert_eq!(rig.kodo.frame().screen, Screen::Fm);

    let initial_freq = rig.kodo.frame().tuned_freq;
    rig.inject_event(CarEvent::Input(InputEvent::Rotary {
        id: RotaryId::Commander,
        delta: 1,
    }));
    rig.advance_ms(100, 0);
    assert_ne!(rig.kodo.frame().tuned_freq, initial_freq);
    // Provisional VIP radio TX must remain safely gated OFF by default (AGENTS.md §4)!
    assert!(!rig.hal.is_vip_radio_tx_enabled());
    assert!(rig.hal.pop_vip_tx().is_none());

    // Polite Audio Ducking + Minimum Prompt Floor + Music-Only Mute:
    // 1. Mute Music, then start a Navigation prompt -> Nav prompt MUST be audible & duck Music -12 dB!
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::SetMute { muted: true }))
        .unwrap();
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::RequestFocus {
            stream: AudioStream::Navigation,
        }))
        .unwrap();
    assert_eq!(rig.hal.audio.active_stream(), AudioStream::Navigation);
    assert_eq!(rig.hal.audio.duck_attenuation_db(), DEFAULT_NAV_DUCK_DB);
    assert_eq!(rig.hal.audio.hardware().last_master_duck_db, 0);

    // Attempting to dial Navigation volume to 0 must clamp at MIN_PROMPT_VOLUME_FLOOR (4)!
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::SetVolume { level: 0 }))
        .unwrap();
    assert_eq!(
        rig.hal.audio.stream_volume(AudioStream::Navigation),
        MIN_PROMPT_VOLUME_FLOOR
    );

    // Escalate to Telephony Call -> overrides Nav with -36 dB background duck & 0 dB master duck!
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::RequestFocus {
            stream: AudioStream::Telephony,
        }))
        .unwrap();
    assert_eq!(rig.hal.audio.active_stream(), AudioStream::Telephony);
    assert_eq!(
        rig.hal.audio.duck_attenuation_db(),
        DEFAULT_CALL_DUCK_DB
    );
    assert_eq!(rig.hal.audio.hardware().last_master_duck_db, 0);
    rig.step_frame(true);

    // Release Call + Nav -> cleanly restores Media focus without losing Music mute state
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::ReleaseFocus {
            stream: AudioStream::Telephony,
        }))
        .unwrap();
    rig.hal
        .send_command(CarCommand::Audio(AudioCommand::ReleaseFocus {
            stream: AudioStream::Navigation,
        }))
        .unwrap();
    assert_eq!(rig.hal.audio.active_stream(), AudioStream::Media);
    assert_eq!(rig.hal.audio.duck_attenuation_db(), 0);
}

#[test]
fn e2e_night_auto_dim_two_stage_ramp_wake_blip_consumption_and_glrec_replay() {
    let mut rig = VehicleRig::new();
    rig.cold_boot();
    rig.hal
        .backlight
        .set_config(
            BacklightConfig {
                auto_screen_off: AutoScreenOffTimeout::Sec30,
                ..BacklightConfig::default()
            },
            0,
        )
        .unwrap();

    // Start in Daylight (5000) -> switch headlights ON (Night Mode) via CAN illumination event
    assert_eq!(rig.hal.backlight.state().hardware_level, DEFAULT_DAY_BRIGHTNESS);
    rig.inject_event(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
        night_mode: true,
        dimmer_level: 25,
    }));
    // Smooth 350 ms theme ramp from 5000 -> 1200
    rig.advance_ms(400, 10);
    let night_bl = rig.hal.backlight.state();
    assert!(night_bl.night_mode);
    assert_eq!(night_bl.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
    assert!(!rig.kodo.frame().effective_day_mode);

    // Wait 30 s inactivity + 900 ms 2-stage hardware+scrim fade-out -> true LED screen-off!
    rig.advance_ms(31_000, 60);
    let off_bl = rig.hal.backlight.state();
    assert!(off_bl.screen_off, "display must fade cleanly to screen-off at night");
    assert_eq!(off_bl.hardware_level, 0);
    assert_eq!(off_bl.scrim_alpha, 255);

    // Press Music hard key while screen is off -> MUST wake display (<30 ms) AND consume the
    // first blip so Kodo stays on Home instead of accidentally jumping to FM!
    assert_eq!(rig.kodo.frame().screen, Screen::Home);
    rig.inject_event(CarEvent::Input(InputEvent::Button {
        key: CarKey::Music,
        pressed: true,
    }));
    assert_eq!(rig.wake_blips_consumed, 1);
    assert_eq!(
        rig.kodo.frame().screen,
        Screen::Home,
        "first wake blip must be consumed without triggering unintended UI navigation"
    );
    // Complete <30 ms wake ramp
    rig.advance_ms(50, 1);
    let awake_bl = rig.hal.backlight.state();
    assert!(!awake_bl.screen_off);
    assert_eq!(awake_bl.scrim_alpha, 0);
    assert_eq!(awake_bl.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
    assert_eq!(awake_bl.last_wake, Some(WakeReason::CommanderInput));

    // Second Music press while awake navigates cleanly to FM!
    rig.inject_event(CarEvent::Input(InputEvent::Button {
        key: CarKey::Music,
        pressed: true,
    }));
    rig.advance_ms(50, 0);
    assert_eq!(rig.kodo.frame().screen, Screen::Fm);

    // Flush & replay `.glrec` flight log -> verify exact chronological timestamps & zero corruption
    let glrec_bytes = rig.recorder.into_inner().expect("flush glrec");
    let (records, dropped) = read_glrec(Cursor::new(&glrec_bytes));
    assert_eq!(dropped, 0);
    assert!(records.len() >= 25);
    assert!(records.windows(2).all(|w| w[1].ts_us >= w[0].ts_us));
}

#[test]
fn e2e_fmvss111_0ms_reverse_preemption_from_screen_off_and_acc_off_race() {
    let mut rig = VehicleRig::new();
    rig.cold_boot();
    // Drain boot VIP frames
    while rig.hal.pop_vip_tx().is_some() {}

    // Configure CarPlay active on Compositor, then dim display all the way to night ScreenOff!
    rig.compositor
        .set_projection_connected(ProjectionKind::CarPlay, true);
    assert_eq!(
        rig.compositor.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    rig.hal
        .backlight
        .set_config(
            BacklightConfig {
                auto_screen_off: AutoScreenOffTimeout::Sec30,
                ..BacklightConfig::default()
            },
            0,
        )
        .unwrap();
    rig.inject_event(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
        night_mode: true,
        dimmer_level: 10,
    }));
    rig.advance_ms(31_000, 0);
    assert!(rig.hal.backlight.state().screen_off);
    assert_eq!(rig.hal.backlight.state().hardware_level, 0);

    // Feed live CAN steering angle (-18.5 deg)
    rig.inject_event(CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged {
        deg_x10: -185,
    }));

    // ENGAGE HARDWARE REVERSE (GPIO43) FROM SCREEN-OFF -> 0 ms instant cut!
    rig.inject_event(CarEvent::Camera(CameraEvent::ReverseChanged {
        engaged: true,
        source: ReverseSource::Gpio,
    }));
    // Verify BEFORE even advancing a single physics tick (true 0 ms cut!)
    assert_eq!(rig.kodo.frame().screen, Screen::Reverse);
    assert_eq!(rig.kodo.frame().rev_w, 1.0);
    assert_eq!(rig.compositor.active_surface(), ActiveSurface::BackupCamera);
    assert!(!rig.hal.backlight.state().screen_off);
    assert_eq!(rig.hal.backlight.state().scrim_alpha, 0);
    assert!(rig.hal.backlight.state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
    // VIP camera power MUST have been commanded ON
    assert_eq!(rig.hal.pop_vip_tx().unwrap().msg_id, MSG_CAM_PWR_EN);

    // 1. User / UI tries to blank brightness to 0 during Reverse -> clamped to REVERSE_MIN_BRIGHTNESS!
    rig.hal
        .send_command(CarCommand::Display(DisplayCommand::SetBrightness {
            level: 0,
        }))
        .unwrap();
    assert_eq!(
        rig.hal.backlight.state().hardware_level,
        REVERSE_MIN_BRIGHTNESS
    );

    // 2. Commander knob rotation during Reverse MUST NOT overwrite CAN steering-angle trajectory!
    rig.advance_ms(600, 0);
    let steer_before = rig.kodo.frame().steer_deg;
    assert!(
        (steer_before - (-18.5)).abs() < 0.2,
        "expected CAN steering trajectory near -18.5 deg, got {steer_before}"
    );
    rig.inject_event(CarEvent::Input(InputEvent::Rotary {
        id: RotaryId::Commander,
        delta: 12,
    }));
    rig.advance_ms(100, 0);
    assert!(
        (rig.kodo.frame().steer_deg - (-18.5)).abs() < 0.2,
        "Commander rotation must never perturb Reverse steering trajectory!"
    );

    // 3. Remote / CarPlay / GoScreen(Home) MUST NOT cancel hardware Reverse!
    rig.kodo.handle_input(KodoInput::GoScreen(Screen::Home), rig.clock.now_s());
    rig.step_frame(true);
    assert_eq!(rig.kodo.frame().screen, Screen::Reverse);
    assert_eq!(rig.kodo.frame().rev_w, 1.0);

    // 4. ACC-OFF arrives while hardware Reverse is STILL engaged -> powerdown MUST be inhibited!
    rig.inject_event(CarEvent::Power(PowerEvent::AccChanged { on: false }));
    rig.inject_event(CarEvent::Power(PowerEvent::ShutdownRequested {
        reason: ShutdownReason::AccOff,
        deadline_ms: 3000,
    }));
    rig.advance_ms(1200, 10);
    assert_eq!(rig.kodo.frame().screen, Screen::Reverse);
    assert!(
        rig.hal
            .send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
            .is_err(),
        "FMVSS 111 must block SignalPowerdownReady during Reverse"
    );
    assert!(rig.hal.pop_vip_tx().is_none());

    // 5. Disengage Reverse -> CarPlay restores on compositor & deferred ACC-OFF sleep resumes automatically!
    rig.inject_event(CarEvent::Camera(CameraEvent::ReverseChanged {
        engaged: false,
        source: ReverseSource::Gpio,
    }));
    assert_eq!(
        rig.compositor.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    rig.advance_ms(1800, 10);

    // Confirm Kodo emitted RequestDeepSleep -> MazdaGen1Hal queued exact 3-frame VIP shutdown sequence
    assert!(rig.actions_observed.contains(&KodoAction::RequestDeepSleep));
    let mut vip_ids = Vec::new();
    while let Some(m) = rig.hal.pop_vip_tx() {
        vip_ids.push(m.msg_id);
    }
    assert!(vip_ids.contains(&MSG_CAM_PWR_EN));
    assert!(vip_ids.contains(&MSG_MAP_NORMAL_MODE));
    assert!(vip_ids.contains(&MSG_MAP_POWERDOWN_READY));
    assert!(vip_ids.contains(&MSG_POWER_HOLD));
}

#[test]
fn e2e_acc_off_deep_sleep_vip_sequence_power_cut_glrec_and_h264_ring_replay() {
    // 1. Verify SimHal + Recorder survive an abrupt power cut (truncated trailing .glrec block)
    let mut sim = SimHal::new();
    sim.send_command(CarCommand::Power(PowerCommand::SetPowerHold { hold: true }))
        .unwrap();
    sim.send_command(CarCommand::Power(PowerCommand::SignalNormalMode))
        .unwrap();

    let mut writer = GlrecWriter::new(Vec::new());
    for i in 0..40u64 {
        writer
            .push_record(&FlightRecord {
                ts_us: i * 16_667,
                src: "sim-drive".into(),
                ev: FlightEvent::DrmFlip {
                    seq: i as u32,
                    plane: 0,
                    fb: (i % 2) as u32,
                    flip_us: 3900,
                    gap_us: 16_667,
                    view: "Home".into(),
                    live: true,
                    dmabuf: false,
                },
            })
            .unwrap();
        if i == 19 {
            // Force a durable CRC32 block boundary mid-drive
            writer.flush_block().unwrap();
        }
    }
    let mut raw = writer.into_inner().unwrap();
    // Simulate sudden battery disconnect chopping the final 17 bytes of the last CRC32 block
    raw.truncate(raw.len() - 17);

    let (recovered, dropped_blocks) = read_glrec(Cursor::new(&raw));
    assert_eq!(recovered.len(), 20, "first durable CRC32 block must recover 100% intact");
    assert_eq!(dropped_blocks, 1, "truncated tail block must be dropped cleanly");

    // 2. Build a synthetic lock-free H.264 shared ring (simulating 45 s of 10 fps CarPlay/AA
    // video with periodic 5 s IDRs) and verify bounded 20-30 s incident `.glvid` snapshot & replay!
    let ring_size = 512 * 1024usize;
    let mut shm = vec![0u8; H264_RING_HEADER_BYTES + ring_size];
    let sps_pps = [0x00u8, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1E, 0x00, 0x00, 0x00, 0x01, 0x68, 0xCE];
    shm[0..4].copy_from_slice(&H264_RING_MAGIC.to_le_bytes());
    shm[4..8].copy_from_slice(&1u32.to_le_bytes());
    shm[8..12].copy_from_slice(&(ring_size as u32).to_le_bytes());
    shm[32..36].copy_from_slice(&800u32.to_le_bytes());
    shm[36..40].copy_from_slice(&480u32.to_le_bytes());
    shm[40..44].copy_from_slice(&(sps_pps.len() as u32).to_le_bytes());
    shm[48..48 + sps_pps.len()].copy_from_slice(&sps_pps);

    let mut pos = 0usize;
    let total_frames = 450u32; // 45 s @ 10 fps
    for seq in 1..=total_frames {
        let is_idr = (seq - 1) % 50 == 0;
        let payload: &[u8] = if is_idr {
            &[0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0xAA, 0xBB]
        } else {
            &[0x00, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x11, 0x22]
        };
        let mono_us = u64::from(seq) * 100_000;
        let flags = if is_idr {
            H264_FLAG_IDR | H264_FLAG_HAS_SPS
        } else {
            0
        };
        let off = H264_RING_HEADER_BYTES + pos;
        shm[off..off + 4].copy_from_slice(&H264_ENTRY_MAGIC.to_le_bytes());
        shm[off + 4..off + 8].copy_from_slice(&(payload.len() as u32).to_le_bytes());
        shm[off + 8..off + 16].copy_from_slice(&mono_us.to_le_bytes());
        shm[off + 16..off + 20].copy_from_slice(&seq.to_le_bytes());
        shm[off + 20..off + 24].copy_from_slice(&flags.to_le_bytes());
        shm[off + 24..off + 24 + payload.len()].copy_from_slice(payload);
        pos += (24 + payload.len() + 7) & !7;
    }
    shm[12..16].copy_from_slice(&(pos as u32).to_le_bytes());
    shm[16..24].copy_from_slice(&(pos as u64).to_le_bytes());
    shm[24..32].copy_from_slice(&u64::from(total_frames).to_le_bytes());

    let mut glvid_out = Vec::new();
    let (written_frames, written_bytes) = write_h264_ring_snapshot(&shm, &mut glvid_out)
        .unwrap()
        .expect("expected bounded glvid snapshot");
    assert!(written_bytes > 0);

    let clip = read_glvid(Cursor::new(&glvid_out)).expect("read_glvid replay");
    assert_eq!(clip.width, 800);
    assert_eq!(clip.height, 480);
    assert_eq!(clip.sps_pps, sps_pps);
    assert_eq!(clip.frames.len(), written_frames);
    // Must start on an IDR keyframe and stay bounded between 20 s and 30 s!
    assert_ne!(clip.frames[0].flags & H264_FLAG_IDR, 0);
    let span_us = clip.frames.last().unwrap().mono_us - clip.frames[0].mono_us;
    assert!(
        (20_000_000..=30_000_000).contains(&span_us),
        "incident video clip span must be bounded to 20..=30s, got {} ms",
        span_us / 1000
    );
}

#[test]
fn e2e_10min_60hz_deterministic_driving_soak_and_bit_exact_reproducibility() {
    fn build_drive_script() -> DrivingScript {
        let mut s = DrivingScript::new();
        // 10-minute deterministic drive (600,000 ms) with tunnel night dims, Commander spins,
        // touch swipes, steering sweeps, multiple Reverse parking maneuvers, and final ACC-OFF.
        for minute in 0..10u64 {
            let base = minute * 60_000;
            // Alternate Day <-> Night (tunnel entry/exit)
            s.push(
                base + 2_000,
                CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                    night_mode: minute % 2 == 1,
                    dimmer_level: if minute % 2 == 1 { 20 } else { 100 },
                }),
            );
            // Commander rotary browsing + selection
            s.push(
                base + 5_000,
                CarEvent::Input(InputEvent::Rotary {
                    id: RotaryId::Commander,
                    delta: if minute % 2 == 0 { 2 } else { -1 },
                }),
            );
            s.push(
                base + 7_000,
                CarEvent::Input(InputEvent::Button {
                    key: CarKey::Music,
                    pressed: true,
                }),
            );
            s.push(
                base + 12_000,
                CarEvent::Input(InputEvent::Touch {
                    slot: 0,
                    x: 240,
                    y: 260,
                    phase: TouchPhase::Down,
                }),
            );
            s.push(
                base + 12_050,
                CarEvent::Input(InputEvent::Touch {
                    slot: 0,
                    x: 420,
                    y: 260,
                    phase: TouchPhase::Move,
                }),
            );
            s.push(
                base + 12_100,
                CarEvent::Input(InputEvent::Touch {
                    slot: 0,
                    x: 460,
                    y: 260,
                    phase: TouchPhase::Up,
                }),
            );
            // Reverse parking maneuver at 30 s into every odd minute
            if minute % 2 == 1 {
                s.push(
                    base + 29_500,
                    CarEvent::Vehicle(VehicleEvent::GearChanged { gear: Gear::Reverse }),
                );
                s.push(
                    base + 30_000,
                    CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: true,
                        source: ReverseSource::Gpio,
                    }),
                );
                s.push(
                    base + 31_000,
                    CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged {
                        deg_x10: -210 + (minute as i16) * 20,
                    }),
                );
                s.push(
                    base + 34_000,
                    CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: false,
                        source: ReverseSource::Gpio,
                    }),
                );
                s.push(
                    base + 34_100,
                    CarEvent::Vehicle(VehicleEvent::GearChanged { gear: Gear::Drive }),
                );
            }
            // Return Home via hard key
            s.push(
                base + 45_000,
                CarEvent::Input(InputEvent::Button {
                    key: CarKey::Home,
                    pressed: true,
                }),
            );
        }
        // Final ACC-OFF at 596 s
        s.push(596_000, CarEvent::Power(PowerEvent::AccChanged { on: false }));
        s.finalize()
    }

    fn execute_drive() -> (KodoFrameState, u16, u64, usize) {
        let mut rig = VehicleRig::new();
        rig.cold_boot();
        let mut script = build_drive_script();
        // 36,000 frames @ 60 Hz = 10 simulated minutes!
        rig.run_script(&mut script, 600_000, 600);
        assert!(script.is_finished());
        let final_frame = rig.kodo.frame().clone();
        let final_bl = rig.hal.backlight.state().hardware_level;
        let frames = rig.clock.frame();
        let actions_n = rig.actions_observed.len();
        (final_frame, final_bl, frames, actions_n)
    }

    let (f1, bl1, frames1, act1) = execute_drive();
    let (f2, bl2, frames2, act2) = execute_drive();

    assert!(frames1 >= 35_900, "expected ~36,000 60 Hz soak frames, got {frames1}");
    assert_eq!(frames1, frames2);
    assert_eq!(bl1, bl2);
    assert_eq!(act1, act2);
    assert_eq!(f1.screen, f2.screen);
    assert_eq!(f1.wake.to_bits(), f2.wake.to_bits());
    assert_eq!(f1.day_w.to_bits(), f2.day_w.to_bits());
    assert_eq!(f1.home_scroll.to_bits(), f2.home_scroll.to_bits());
    assert_eq!(f1.steer_deg.to_bits(), f2.steer_deg.to_bits());
    assert!(!f1.awake, "drive must conclude cleanly in ACC-OFF sleep");
}

#[test]
fn static_safety_gate_passes_repo_and_catches_every_forbidden_mutation() {
    struct TempFixtureDir(PathBuf);
    impl TempFixtureDir {
        fn path(&self) -> &Path {
            &self.0
        }
    }
    impl Drop for TempFixtureDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    const CLEAN_KFRAG: &str = "\
# CONFIG_IMX_THERMAL is not set\n\
# CONFIG_MTD is not set\n\
# CONFIG_MTD_BLOCK is not set\n\
# CONFIG_MTD_SPI_NOR is not set\n\
# CONFIG_MTD_RAW_NAND is not set\n\
# CONFIG_MTD_NAND_GPMI_NAND is not set\n\
# CONFIG_SPI_FSL_QUADSPI is not set\n\
# CONFIG_DRM_MSM is not set\n\
# CONFIG_RTC_NVMEM is not set\n\
# CONFIG_NVMEM is not set\n\
# CONFIG_NVMEM_IMX_OCOTP is not set\n\
# CONFIG_NVMEM_IMX_IIM is not set\n\
# CONFIG_NVMEM_SNVS_LPGPR is not set\n";

    const CLEAN_DTS: &str = "\
&ecspi1 { status = \"disabled\"; };\n\
&gpmi { status = \"disabled\"; };\n\
&usdhc3 { status = \"disabled\"; };\n\
&ocotp { status = \"disabled\"; };\n\
&gpu_vg { status = \"disabled\"; };\n";

    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let script = repo_root.join("scripts/check-safety-invariants.sh");
    assert!(script.is_file(), "missing {}", script.display());

    // 1. Live repository MUST pass cleanly in strict mode (zero warnings, zero failures)!
    let live = Command::new("bash")
        .arg(&script)
        .arg("--strict")
        .arg("--root")
        .arg(&repo_root)
        .output()
        .expect("run check-safety-invariants.sh on repo");
    assert!(
        live.status.success(),
        "safety gate failed on clean repo:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&live.stdout),
        String::from_utf8_lossy(&live.stderr)
    );

    // Helper: create a minimal clean synthetic repo fixture (RAII-cleaned on Drop).
    fn make_clean_fixture(tag: &str) -> TempFixtureDir {
        let dir = std::env::temp_dir().join(format!(
            "gl-safety-gate-test-{}-{}",
            std::process::id(),
            tag
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("board/mazda-gen1")).unwrap();
        std::fs::create_dir_all(dir.join("crates/greenlight-demo/src")).unwrap();
        std::fs::create_dir_all(dir.join("crates/greenlight-hal-sim/src")).unwrap();

        std::fs::write(
            dir.join("Cargo.toml"),
            "[workspace]\nmembers = [\"crates/greenlight-demo\", \"crates/greenlight-hal-sim\"]\n",
        )
        .unwrap();
        std::fs::write(
            dir.join("crates/greenlight-demo/Cargo.toml"),
            "[package]\nname = \"greenlight-demo\"\nversion = \"0.1.0\"\n[dependencies]\n",
        )
        .unwrap();
        std::fs::write(
            dir.join("crates/greenlight-hal-sim/Cargo.toml"),
            "[package]\nname = \"greenlight-hal-sim\"\nversion = \"0.1.0\"\n[dependencies]\n",
        )
        .unwrap();
        std::fs::write(dir.join("crates/greenlight-hal-sim/src/lib.rs"), "pub fn ok() {}\n")
            .unwrap();
        std::fs::write(dir.join("board/mazda-gen1/imx6q-mazda-cmu.dts"), CLEAN_DTS).unwrap();
        std::fs::write(dir.join("board/mazda-gen1/kernel.fragment"), CLEAN_KFRAG).unwrap();
        std::fs::write(
            dir.join("crates/greenlight-demo/src/shaders.rs"),
            "pub const OK_FRAG: &str = r#\"\n\
             precision mediump float;\n\
             varying vec2 vUv;\n\
             void main() {\n\
                 float a = 1.0 - smoothstep(0.1, 0.9, vUv.x);\n\
                 gl_FragColor = vec4(a, a * a, 0.0, 1.0);\n\
             }\n\
             \"#;\n",
        )
        .unwrap();
        TempFixtureDir(dir)
    }

    fn run_gate(script: &Path, root: &Path) -> (bool, String, String) {
        let out = Command::new("bash")
            .arg(script)
            .arg("--strict")
            .arg("--root")
            .arg(root)
            .output()
            .expect("run gate on fixture");
        (
            out.status.success(),
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
        )
    }

    // Baseline fixture MUST pass
    {
        let base = make_clean_fixture("baseline");
        let (ok, stdout, stderr) = run_gate(&script, base.path());
        assert!(ok, "clean fixture failed unexpectedly:\nstdout:\n{stdout}\nstderr:\n{stderr}");
    }

    // P0-1a: DTS `/delete-property/ status;` bypass MUST FAIL on stderr
    {
        let fx = make_clean_fixture("dts-delete-status");
        std::fs::write(
            fx.path().join("board/mazda-gen1/imx6q-mazda-cmu.dts"),
            format!("{CLEAN_DTS}&ecspi1 {{ /delete-property/ status; }};\n"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("ecspi1"),
            "expected /delete-property/ status fail on stderr:\n{err}"
        );
    }

    // P0-1b: DTS multiline `&ecspi1\n{\n status = "okay";\n};` bypass MUST FAIL on stderr
    {
        let fx = make_clean_fixture("dts-multiline");
        std::fs::write(
            fx.path().join("board/mazda-gen1/imx6q-mazda-cmu.dts"),
            format!("{CLEAN_DTS}&ecspi1\n{{\n  status = \"okay\";\n}};\n"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("ecspi1"),
            "expected multiline &ecspi1 fail on stderr:\n{err}"
        );
    }

    // P0-1c: DTS child-node status spoofing (`&ecspi1 { flash@0 { status = "disabled"; }; };`) MUST FAIL
    {
        let fx = make_clean_fixture("dts-child-spoof");
        std::fs::write(
            fx.path().join("board/mazda-gen1/imx6q-mazda-cmu.dts"),
            "&ecspi1 { flash@0 { status = \"disabled\"; }; };\n\
             &gpmi { status = \"disabled\"; };\n\
             &usdhc3 { status = \"disabled\"; };\n\
             &ocotp { status = \"disabled\"; };\n\
             &gpu_vg { status = \"disabled\"; };\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("ecspi1"),
            "expected child-node spoof fail on stderr:\n{err}"
        );
    }

    // P0-1d: DTS unit-address override (`ecspi@2008000`) MUST FAIL on stderr
    {
        let fx = make_clean_fixture("dts-unit-addr");
        std::fs::write(
            fx.path().join("board/mazda-gen1/imx6q-mazda-cmu.dts"),
            format!("{CLEAN_DTS}ecspi@2008000 {{ status = \"okay\"; }};\n"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("unit-address"),
            "expected unit-address override fail on stderr:\n{err}"
        );
    }

    // P0-2: Enabling transitive NVMEM (`CONFIG_DRM_MSM=y`, `CONFIG_SPI_FSL_QUADSPI=y`, `CONFIG_RTC_NVMEM=y`) MUST FAIL
    {
        let fx = make_clean_fixture("kfrag-transitive");
        std::fs::write(
            fx.path().join("board/mazda-gen1/kernel.fragment"),
            format!("{CLEAN_KFRAG}CONFIG_DRM_MSM=y\nCONFIG_SPI_FSL_QUADSPI=y\nCONFIG_RTC_NVMEM=y\n"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("CONFIG_DRM_MSM=y")
                && err.contains("CONFIG_SPI_FSL_QUADSPI=y")
                && err.contains("CONFIG_RTC_NVMEM=y"),
            "expected transitive NVMEM/QuadSPI Kconfig fails on stderr:\n{err}"
        );
    }

    // P0-3: Fail-CLOSED when `crates/` is missing (must exit non-zero, never warn/PASS!)
    {
        let fx = make_clean_fixture("missing-crates");
        std::fs::remove_dir_all(fx.path().join("crates")).unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("crates"),
            "expected fail-closed missing crates/ error on stderr:\n{err}"
        );
    }

    // P0-4a: GLSL multi-hash `r##"..."##` + `.9`/`.1` smoothstep + missing external sampler pragma
    //        placed AFTER a `#[cfg(test)] mod tests { ... }` block MUST ALL FAIL on stderr!
    {
        let fx = make_clean_fixture("glsl-multihash-after-test");
        std::fs::write(
            fx.path().join("crates/greenlight-demo/src/shaders.rs"),
            "#[cfg(test)]\nmod tests {\n    fn ignored() { let _ = \"fwidth(\"; }\n}\n\
             pub const BAD_FRAG: &str = r##\"\n\
             uniform samplerExternalOES uCam;\n\
             void main() {\n\
                 float w = fwidth(0.5);\n\
                 float p = pow(-1.0, 2.0);\n\
                 float s = smoothstep(.9, .1, w);\n\
                 gl_FragColor = vec4(p, s, 0.0, 1.0);\n\
             }\n\
             \"##;\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("samplerExternalOES")
                && err.contains("fwidth")
                && err.contains("pow()")
                && err.contains("inverted smoothstep"),
            "expected GLSL multi-hash + post-test failure on stderr:\n{err}"
        );
    }

    // P0-4b: Hardcoded `/dev/dri/card0` AND `/dev/mem` placed AFTER a `#[cfg(test)]` block MUST FAIL!
    {
        let fx = make_clean_fixture("dri-and-devmem-after-test");
        std::fs::write(
            fx.path().join("crates/greenlight-demo/src/lib.rs"),
            "#[cfg(test)] fn helper() { let _ = \"{\"; }\n\
             pub fn open_gpu() -> (&'static str, &'static str) { (\"/dev/dri/card0\", \"/dev/mem\") }\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("/dev/dri/card0") && err.contains("/dev/mem"),
            "expected /dev/dri/card0 + /dev/mem failure after #[cfg(test)] on stderr:\n{err}"
        );
    }

    // P0-5a: Table-header `[dependencies.greenlight-hal-mazda-gen1]` in `greenlight-hal-sim` MUST FAIL!
    {
        let fx = make_clean_fixture("hal-sim-table-dep");
        std::fs::write(
            fx.path().join("crates/greenlight-hal-sim/Cargo.toml"),
            "[package]\nname = \"greenlight-hal-sim\"\nversion = \"0.1.0\"\n\
             [dependencies.greenlight-hal-mazda-gen1]\npath = \"../greenlight-hal-mazda-gen1\"\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("[FAIL]") && err.contains("greenlight-hal-mazda-gen1"),
            "expected table-header HAL boundary fail on greenlight-hal-sim:\n{err}"
        );
    }

    // P0-5b: Per-crate `catplay-eval` dependency + proprietary firmware blob MUST BOTH FAIL on stderr!
    {
        let fx = make_clean_fixture("crate-catplay-and-blob");
        std::fs::write(
            fx.path().join("crates/greenlight-demo/Cargo.toml"),
            "[package]\nname = \"greenlight-demo\"\nversion = \"0.1.0\"\n\
             [dependencies]\ncatplay-eval = \"0.1\"\n",
        )
        .unwrap();
        std::fs::write(fx.path().join("vpu_fw_imx6q.bin"), b"proprietary").unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("catplay-eval") && err.contains("vpu_fw_imx6q.bin"),
            "expected per-crate catplay-eval + firmware blob fails on stderr:\n{err}"
        );
    }

    // Issue #35 [7/7]: Public-repo privacy guard MUST catch personal macOS paths, private
    //                  local lab hostnames, and hardcoded lab subnet IPs!
    {
        let fx = make_clean_fixture("privacy-guard-leaks");
        std::fs::create_dir_all(fx.path().join("docs")).unwrap();
        let personal_path = concat!("HOME=/", "Users", "/alice/project\n");
        let private_host = concat!("url = http://mini.", "home", ".arpa:8787/\n");
        let lab_ip = concat!("CMU_IP=", "10", ".94", ".70.12\n");
        std::fs::write(
            fx.path().join("docs/leak.md"),
            format!("{personal_path}{private_host}{lab_ip}"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("personal macOS home path")
                && err.contains("private local lab hostname")
                && err.contains("hardcoded private lab subnet IP")
                && err.contains("docs/leak.md"),
            "expected all 3 [7/7] public-repo privacy guard violations on stderr:\n{err}"
        );
    }

    // Issue #44 [8/11]: Target BusyBox POSIX sh -n & GNU-flag lint MUST catch bashisms & GNU ps/date/grep flags
    // (including quoted `date "+%s%N"` per P2-1)!
    {
        let fx = make_clean_fixture("busybox-gnu-flags");
        std::fs::create_dir_all(fx.path().join("board/mazda-gen1/init")).unwrap();
        std::fs::write(
            fx.path().join("board/mazda-gen1/init/init"),
            "#!/bin/sh\n\
             ps aux | grep -P 'foo'\n\
             TS=$(date \"+%s%N\")\n\
             if [[ \"$TS\" != \"\" ]]; then echo ok; fi\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("BusyBox-incompatible GNU ps")
                && err.contains("BusyBox-incompatible GNU grep -P")
                && err.contains("BusyBox-incompatible GNU date %N")
                && err.contains("Bashism [[ ... ]]"),
            "expected [8/11] BusyBox/GNU-flag violations (incl. quoted date %N) on stderr:\n{err}"
        );
    }

    // Issue #44 [9/11]: GL_* / GREENLIGHT_* producer<->consumer gate MUST catch unexported child vars & typos!
    {
        let fx = make_clean_fixture("env-contract-leaks");
        std::fs::create_dir_all(fx.path().join("board/mazda-gen1/init")).unwrap();
        std::fs::write(
            fx.path().join("board/mazda-gen1/init/init"),
            "#!/bin/sh\n\
             GL_HOMEKIT=/var/lib/greenlight/carplay/homekit.json\n\
             export GL_TYPO_ORPHAN=1\n\
             export GL_BSSID=02:11:22:33:44:55\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("Unexported child env contract 'GL_HOMEKIT'")
                && err.contains("Orphaned/unknown exported env 'GL_TYPO_ORPHAN'")
                && !err.contains("GL_BSSID"),
            "expected [9/11] unexported GL_HOMEKIT + orphan GL_TYPO_ORPHAN on stderr:\n{err}"
        );
    }

    // Issue #44 [10/11]: No double-compressed zImage + initramfs check (kernel.fragment + --zimage binary!)
    {
        let fx = make_clean_fixture("double-compressed-kfrag");
        std::fs::write(
            fx.path().join("board/mazda-gen1/kernel.fragment"),
            format!("{CLEAN_KFRAG}CONFIG_INITRAMFS_COMPRESSION_GZIP=y\n"),
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("Double-compressed initramfs config enabled"),
            "expected [10/11] kernel.fragment double-compression fail on stderr:\n{err}"
        );
    }
    {
        let fx = make_clean_fixture("zimage-binary-check");
        let good_zimg = fx.path().join("zImage-single");
        let bad_zimg = fx.path().join("zImage-double");
        let py = Command::new("python3")
            .args([
                "-B",
                "-c",
                "import gzip, sys\n\
                 raw_cpio = b'070701' + b'0'*104 + b'TRAILER!!!\\0' + b'\\0'*64\n\
                 img_good = b'ARM_KERNEL_STUB' * 8 + raw_cpio\n\
                 img_bad = b'ARM_KERNEL_STUB' * 8 + gzip.compress(raw_cpio)\n\
                 open(sys.argv[1], 'wb').write(b'ZIMG_HDR' + gzip.compress(img_good))\n\
                 open(sys.argv[2], 'wb').write(b'ZIMG_HDR' + gzip.compress(img_bad))\n",
            ])
            .arg(&good_zimg)
            .arg(&bad_zimg)
            .status()
            .expect("generate synthetic zImage fixtures");
        assert!(py.success());

        let good_out = Command::new("bash")
            .arg(&script)
            .arg("--strict")
            .arg("--root")
            .arg(fx.path())
            .arg("--zimage")
            .arg(&good_zimg)
            .output()
            .expect("run gate on single-compressed zImage");
        assert!(
            good_out.status.success(),
            "single-compressed zImage should pass:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&good_out.stdout),
            String::from_utf8_lossy(&good_out.stderr)
        );

        let bad_out = Command::new("bash")
            .arg(&script)
            .arg("--strict")
            .arg("--root")
            .arg(fx.path())
            .arg("--zimage")
            .arg(&bad_zimg)
            .output()
            .expect("run gate on double-compressed zImage");
        let bad_err = String::from_utf8_lossy(&bad_out.stderr);
        assert!(
            !bad_out.status.success() && bad_err.contains("DOUBLE_COMPRESSED"),
            "double-compressed zImage MUST FAIL:\nstderr:\n{bad_err}"
        );

        // P1-1: Legacy LZ4 (CONFIG_KERNEL_LZ4=y) zImage single-stage PASS vs nested LZ4/gzip FAIL!
        let lz4_good = fx.path().join("zImage-lz4-single");
        let lz4_bad_lz4 = fx.path().join("zImage-lz4-nested-lz4");
        let lz4_bad_gz = fx.path().join("zImage-lz4-nested-gz");
        let py_lz4 = Command::new("python3")
            .args([
                "-B",
                "-c",
                r#"
import gzip, struct, sys
def lz4_encode_literals(data):
    out = bytearray()
    n = len(data)
    if n < 15:
        out.append(n << 4)
    else:
        out.append(15 << 4)
        rem = n - 15
        while rem >= 255:
            out.append(255)
            rem -= 255
        out.append(rem)
    out.extend(data)
    return bytes(out)
def lz4_legacy_frame(data):
    blk = lz4_encode_literals(data)
    return b"\x02\x21\x4c\x18" + struct.pack("<I", len(blk)) + blk
# Include a fake literal-pool magic + 4-byte Linux size_append trailer to mimic real ARM zImage!
stub = b"ARM_STUB" + b"\x02\x21\x4c\x18\xff\xff\xff\xe5" + b"STUB_END"
raw_cpio = b"070701" + b"0" * 104 + b"TRAILER!!!\0" + b"\0" * 64
img_good = b"ARM_KERNEL_LZ4" * 8 + raw_cpio
img_bad_lz4 = b"ARM_KERNEL_LZ4" * 8 + lz4_legacy_frame(raw_cpio)
img_bad_gz = b"ARM_KERNEL_LZ4" * 8 + gzip.compress(raw_cpio)
open(sys.argv[1], "wb").write(stub + lz4_legacy_frame(img_good) + struct.pack("<I", len(img_good)))
open(sys.argv[2], "wb").write(stub + lz4_legacy_frame(img_bad_lz4) + struct.pack("<I", len(img_bad_lz4)))
open(sys.argv[3], "wb").write(stub + lz4_legacy_frame(img_bad_gz) + struct.pack("<I", len(img_bad_gz)))
"#,
            ])
            .arg(&lz4_good)
            .arg(&lz4_bad_lz4)
            .arg(&lz4_bad_gz)
            .status()
            .expect("generate synthetic LZ4 zImage fixtures");
        assert!(py_lz4.success());

        let lz4_good_out = Command::new("bash")
            .arg(&script)
            .arg("--strict")
            .arg("--root")
            .arg(fx.path())
            .arg("--zimage")
            .arg(&lz4_good)
            .output()
            .expect("run gate on single-compressed LZ4 zImage");
        let lz4_good_stdout = String::from_utf8_lossy(&lz4_good_out.stdout);
        assert!(
            lz4_good_out.status.success()
                && lz4_good_stdout.contains("piggy=lz4")
                && lz4_good_stdout.contains("raw_cpio=True"),
            "single-compressed LZ4 zImage should pass:\nstdout:\n{lz4_good_stdout}\nstderr:\n{}",
            String::from_utf8_lossy(&lz4_good_out.stderr)
        );

        for (label, path) in [("lz4-in-lz4", &lz4_bad_lz4), ("gz-in-lz4", &lz4_bad_gz)] {
            let out = Command::new("bash")
                .arg(&script)
                .arg("--strict")
                .arg("--root")
                .arg(fx.path())
                .arg("--zimage")
                .arg(path)
                .output()
                .expect("run gate on double-compressed LZ4 zImage");
            let err = String::from_utf8_lossy(&out.stderr);
            assert!(
                !out.status.success() && err.contains("DOUBLE_COMPRESSED"),
                "double-compressed {label} zImage MUST FAIL:\nstderr:\n{err}"
            );
        }
    }

    // Issue #44 [11/11]: Unreaped Command::spawn() guard MUST catch unreaped & single/multiline discarded children!
    {
        let fx = make_clean_fixture("unreaped-command-spawn");
        std::fs::write(
            fx.path().join("crates/greenlight-demo/src/lib.rs"),
            "use std::process::Command;\n\
             pub fn leak_zombie() { let _c = Command::new(\"sleep\").arg(\"1\").spawn(); }\n",
        )
        .unwrap();
        let (ok, _out, err) = run_gate(&script, fx.path());
        assert!(
            !ok && err.contains("Unreaped Command::spawn()"),
            "expected [11/11] unreaped Command::spawn() failure on stderr:\n{err}"
        );

        std::fs::write(
            fx.path().join("crates/greenlight-demo/src/lib.rs"),
            "use std::process::Command;\n\
             pub fn discard_child_multiline() {\n\
                 let _ = Command::new(\"btmgmt\")\n\
                     .args([\"power\", \"on\"])\n\
                     .spawn();\n\
             }\n\
             pub fn fake_wait(mut c: std::process::Child) { let _ = c.wait(); }\n",
        )
        .unwrap();
        let (ok2, _out2, err2) = run_gate(&script, fx.path());
        assert!(
            !ok2 && err2.contains("Discarded Command::spawn() Child handle"),
            "expected [11/11] multiline discarded Child failure on stderr:\n{err2}"
        );
    }
}
