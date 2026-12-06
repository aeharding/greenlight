//! Mazda Gen-1 Audio/DSP & Polite Ducking Router (`TLV320AIC310x` / Bose ALSA)
//!
//! Hardware-verified audio path on Mazda Connect Gen-1 CMU (`74.00.324A NA`):
//! - Codec: TI `TLV320AIC310x` on `i2c-0 @ 0x18` ↔ `imx-ssi.0` (`mazda-aic310x`, ALSA card 0)
//! - Verified ALSA mixer controls:
//!   - `"PCM"` (`0..=127`, `mute`/`unmute`)
//!   - `"Left DAC Mux"` = `"DAC_L1"`, `"Right DAC Mux"` = `"DAC_R1"`
//!   - `"Left Line Mixer DACL1"` = `"on"`, `"Right Line Mixer DACR1"` = `"on"`
//!   - `"Line DAC"` (`0..=118`, Bose headroom-capped to `114`), `"Line"` (`0..=127`)
//!
//! Routing policy (GitHub Issue #9):
//! - **Opportunistic stream latching (`Call > Voice > Nav/Chime > Music`)**: volume adjustments
//!   automatically target the highest-priority active stream and remain latched for a sticky
//!   window (`2500 ms` default) after a prompt ends.
//! - **Minimum prompt floor (`4`)**: Navigation, Voice (Siri), and Telephony volumes can never
//!   be dialed below `4` so safety/turn prompts and phone calls are never accidentally silenced.
//! - **Polite ducking**: Navigation/Chime (`-12 dB`), Voice/Siri (`-18 dB`), and Telephony
//!   (`-36 dB`) smoothly duck background Music and automatically restore when released.
//! - **Music-only Mute**: Pressing Mute mutes `Media` only and NEVER silences Navigation,
//!   Voice/Siri, or Telephony prompts.

use greenlight_hal::{
    AudioCommand, AudioEvent, AudioRoutingState, AudioStream, CarEvent, HalError,
};

/// Default ALSA sound card index (`mazda-aic310x` on `i2c-0 @ 0x18`).
pub const ALSA_CARD_INDEX: u32 = 0;
/// Mazda OEM user-facing volume scale (`0..=63`).
pub const VOLUME_MAX: u8 = 63;
/// Minimum allowed volume step for Navigation, Voice, and Telephony streams.
pub const MIN_PROMPT_VOLUME_FLOOR: u8 = 4;
/// Default opportunistic sticky-latch duration after a prompt/call ends (ms).
pub const DEFAULT_STICKY_WINDOW_MS: u64 = 2_500;
/// Default polite ducking attenuations (dB) while higher-priority streams are active.
pub const DEFAULT_NAV_DUCK_DB: u8 = 12;
pub const DEFAULT_VOICE_DUCK_DB: u8 = 18;
pub const DEFAULT_CALL_DUCK_DB: u8 = 36;

/// Mazda Gen-1 output stage amplifier profile.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum AmplifierProfile {
    /// Non-Bose 4/6-speaker direct line output (`Line DAC` up to 118).
    #[default]
    StandardLine,
    /// Bose Centerpoint external DSP amp (`Line DAC` capped at 114 for input headroom).
    BoseExternalAmp,
}

impl AmplifierProfile {
    pub const fn max_line_dac(self) -> u8 {
        match self {
            Self::StandardLine => 118,
            Self::BoseExternalAmp => 114,
        }
    }
}

/// Map Mazda `0..=63` volume step onto `TLV320AIC310x` `"PCM"` register (`0..=127`).
pub const fn volume_step_to_tlv320_pcm(step: u8) -> u8 {
    let clamped = if step > VOLUME_MAX { VOLUME_MAX } else { step };
    if clamped == 0 {
        0
    } else {
        ((clamped as u32 * 127 + 31) / VOLUME_MAX as u32) as u8
    }
}

/// Map Mazda `0..=63` volume step onto `TLV320AIC310x` `"Line DAC"` register (`0..=max_line_dac`).
pub const fn volume_step_to_line_dac(step: u8, profile: AmplifierProfile) -> u8 {
    let clamped = if step > VOLUME_MAX { VOLUME_MAX } else { step };
    if clamped == 0 {
        0
    } else {
        let max_dac = profile.max_line_dac() as u32;
        ((clamped as u32 * max_dac + 31) / VOLUME_MAX as u32) as u8
    }
}

/// Apply `attenuation_db` onto a `TLV320AIC310x` `"PCM"` gain (`0.5 dB/step`), floored safely.
pub const fn apply_pcm_duck_db(pcm_level: u8, attenuation_db: u8) -> u8 {
    let steps = attenuation_db.saturating_mul(2);
    pcm_level.saturating_sub(steps)
}

/// Exact `amixer` argument vectors for initializing Mazda Gen-1 `TLV320AIC310x` DAC/Line routing.
pub fn build_amixer_init_commands(card: u32, profile: AmplifierProfile) -> Vec<Vec<String>> {
    let c = card.to_string();
    let line_dac = profile.max_line_dac().to_string();
    vec![
        vec!["-c".into(), c.clone(), "sset".into(), "Left DAC Mux".into(), "DAC_L1".into()],
        vec!["-c".into(), c.clone(), "sset".into(), "Right DAC Mux".into(), "DAC_R1".into()],
        vec!["-c".into(), c.clone(), "sset".into(), "Left Line Mixer DACL1".into(), "on".into()],
        vec!["-c".into(), c.clone(), "sset".into(), "Right Line Mixer DACR1".into(), "on".into()],
        vec!["-c".into(), c.clone(), "sset".into(), "Line DAC".into(), line_dac, "unmute".into()],
        vec!["-c".into(), c.clone(), "sset".into(), "Line".into(), "127".into(), "unmute".into()],
        vec!["-c".into(), c, "sset".into(), "PCM".into(), "127".into(), "unmute".into()],
    ]
}

/// Build the `amixer` invocation setting master PCM volume + duck attenuation + mute state.
pub fn build_amixer_pcm_command(
    card: u32,
    step: u8,
    duck_db: u8,
    muted: bool,
) -> Vec<String> {
    let base_pcm = volume_step_to_tlv320_pcm(step);
    let effective_pcm = apply_pcm_duck_db(base_pcm, duck_db);
    let mute_str = if muted { "mute" } else { "unmute" };
    vec![
        "-c".into(),
        card.to_string(),
        "sset".into(),
        "PCM".into(),
        effective_pcm.to_string(),
        mute_str.into(),
    ]
}

/// Hardware-abstracted ALSA / codec mixer trait (real Linux `amixer` or deterministic mock).
pub trait AudioHardware: Send {
    /// Configure `TLV320AIC310x` DAC muxes and line outputs once at boot.
    fn init_codec_routing(&mut self) -> Result<(), HalError>;
    /// Apply master output volume (`step` in `0..=max_step`) and polite duck attenuation (`dB`).
    fn set_output_gain(
        &mut self,
        step: u8,
        max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError>;
    /// Mute or unmute hardware output stage.
    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError>;
    /// Enable/disable hands-free microphone bias power (mirrors VIP `MSG_MIC_PWR_EN 0x004a`).
    fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError>;
}

/// Real Linux `amixer` backend for Mazda Gen-1 `TLV320AIC310x` (`mazda-aic310x`).
#[cfg(target_os = "linux")]
pub struct AlsaTlv320Backend {
    card: u32,
    profile: AmplifierProfile,
    amixer_bin: String,
    last_step: u8,
    last_duck_db: u8,
    last_muted: bool,
}

#[cfg(target_os = "linux")]
impl AlsaTlv320Backend {
    pub fn new(card: u32, profile: AmplifierProfile) -> Self {
        Self {
            card,
            profile,
            amixer_bin: "/usr/bin/amixer".into(),
            last_step: 24,
            last_duck_db: 0,
            last_muted: false,
        }
    }

    pub fn with_amixer_path(mut self, path: impl Into<String>) -> Self {
        self.amixer_bin = path.into();
        self
    }

    fn run_amixer(&self, args: &[String]) -> Result<(), HalError> {
        let status = std::process::Command::new(&self.amixer_bin)
            .args(args)
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .map_err(|e| HalError(format!("amixer exec failed: {e}")))?;
        if status.success() {
            Ok(())
        } else {
            Err(HalError(format!(
                "amixer {:?} exited with status {status}",
                args
            )))
        }
    }
}

#[cfg(target_os = "linux")]
impl AudioHardware for AlsaTlv320Backend {
    fn init_codec_routing(&mut self) -> Result<(), HalError> {
        for args in build_amixer_init_commands(self.card, self.profile) {
            self.run_amixer(&args)?;
        }
        Ok(())
    }

    fn set_output_gain(
        &mut self,
        step: u8,
        _max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError> {
        self.last_step = step;
        self.last_duck_db = duck_attenuation_db;
        let line_dac = volume_step_to_line_dac(step, self.profile);
        let line_args = vec![
            "-c".into(),
            self.card.to_string(),
            "sset".into(),
            "Line DAC".into(),
            line_dac.to_string(),
            if self.last_muted { "mute" } else { "unmute" }.into(),
        ];
        self.run_amixer(&line_args)?;
        let pcm_args =
            build_amixer_pcm_command(self.card, step, duck_attenuation_db, self.last_muted);
        self.run_amixer(&pcm_args)
    }

    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
        self.last_muted = muted;
        let pcm_args =
            build_amixer_pcm_command(self.card, self.last_step, self.last_duck_db, muted);
        self.run_amixer(&pcm_args)
    }

    fn set_mic_power(&mut self, _enabled: bool) -> Result<(), HalError> {
        // Mic bias power is controlled via Renesas VIP `MSG_MIC_PWR_EN` (0x004a);
        // ALSA capture mute/bias can be mirrored here if desired.
        Ok(())
    }
}

/// Deterministic mock hardware backend for unit tests & desktop simulator.
#[derive(Debug, Default, Clone)]
pub struct MockAudioHardware {
    pub init_calls: u32,
    pub gain_history: Vec<(u8, u8)>,
    pub mute_history: Vec<bool>,
    pub mic_history: Vec<bool>,
    pub last_step: Option<u8>,
    pub last_duck_db: u8,
    pub last_muted: bool,
    pub last_mic: bool,
}

impl MockAudioHardware {
    pub fn new() -> Self {
        Self::default()
    }
}

impl AudioHardware for MockAudioHardware {
    fn init_codec_routing(&mut self) -> Result<(), HalError> {
        self.init_calls += 1;
        Ok(())
    }

    fn set_output_gain(
        &mut self,
        step: u8,
        _max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError> {
        self.last_step = Some(step);
        self.last_duck_db = duck_attenuation_db;
        self.gain_history.push((step, duck_attenuation_db));
        Ok(())
    }

    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
        self.last_muted = muted;
        self.mute_history.push(muted);
        Ok(())
    }

    fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
        self.last_mic = enabled;
        self.mic_history.push(enabled);
        Ok(())
    }
}

/// Configuration knobs for `AudioDspRouter`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioRouterConfig {
    pub max_volume: u8,
    pub prompt_floor: u8,
    pub sticky_window_ms: u64,
    pub nav_duck_db: u8,
    pub voice_duck_db: u8,
    pub call_duck_db: u8,
}

impl Default for AudioRouterConfig {
    fn default() -> Self {
        Self {
            max_volume: VOLUME_MAX,
            prompt_floor: MIN_PROMPT_VOLUME_FLOOR,
            sticky_window_ms: DEFAULT_STICKY_WINDOW_MS,
            nav_duck_db: DEFAULT_NAV_DUCK_DB,
            voice_duck_db: DEFAULT_VOICE_DUCK_DB,
            call_duck_db: DEFAULT_CALL_DUCK_DB,
        }
    }
}

/// Stateful Audio/DSP & Polite Ducking Router implementing:
/// - Opportunistic stream latching (`Call > Voice > Nav/Chime > Music`) with sticky window
/// - Minimum volume floor (`4`) for Navigation / Voice / Telephony
/// - Polite ducking of Music during prompts and automatic restore
/// - Music-only Mute (never mutes Nav, Voice/Siri, or Telephony)
pub struct AudioDspRouter<H: AudioHardware> {
    hw: H,
    cfg: AudioRouterConfig,
    music_volume: u8,
    nav_volume: u8,
    phone_volume: u8,
    music_muted: bool,
    mic_enabled: bool,
    media_active: bool,
    nav_active: bool,
    chime_active: bool,
    voice_active: bool,
    call_active: bool,
    sticky_latch: Option<(AudioStream, u64)>,
    hw_synced_gain: Option<(u8, u8)>,
    hw_synced_mute: Option<bool>,
}

impl<H: AudioHardware> AudioDspRouter<H> {
    pub fn new(hw: H) -> Self {
        Self::with_config(hw, AudioRouterConfig::default())
    }

    pub fn with_config(hw: H, cfg: AudioRouterConfig) -> Self {
        Self {
            hw,
            cfg,
            music_volume: 24.min(cfg.max_volume),
            nav_volume: 28.clamp(cfg.prompt_floor, cfg.max_volume),
            phone_volume: 32.clamp(cfg.prompt_floor, cfg.max_volume),
            music_muted: false,
            mic_enabled: true,
            media_active: true,
            nav_active: false,
            chime_active: false,
            voice_active: false,
            call_active: false,
            sticky_latch: None,
            hw_synced_gain: None,
            hw_synced_mute: None,
        }
    }

    pub fn hardware(&self) -> &H {
        &self.hw
    }

    pub fn hardware_mut(&mut self) -> &mut H {
        &mut self.hw
    }

    /// Initialize codec routing and sync initial gain/mute to hardware.
    pub fn init(&mut self, now_ms: u64) -> Result<(), HalError> {
        self.hw.init_codec_routing()?;
        self.hw.set_mic_power(self.mic_enabled)?;
        self.sync_hardware(now_ms)
    }

    /// Highest-priority currently active audio stream (`Call > Voice > Nav/Chime > Music`).
    pub fn active_stream(&self) -> AudioStream {
        if self.call_active {
            AudioStream::Telephony
        } else if self.voice_active {
            AudioStream::Voice
        } else if self.nav_active {
            AudioStream::Navigation
        } else if self.chime_active {
            AudioStream::Chime
        } else {
            AudioStream::Media
        }
    }

    /// Which stream volume adjustments currently target (active prompt/call or sticky latch).
    pub fn latched_stream(&self, now_ms: u64) -> AudioStream {
        let active = self.active_stream();
        if active.is_prompt_or_call() {
            return active;
        }
        if let Some((stream, until_ms)) = self.sticky_latch
            && now_ms < until_ms
        {
            return stream;
        }
        AudioStream::Media
    }

    /// Polite duck attenuation currently applied to background Music (dB).
    pub fn duck_attenuation_db(&self) -> u8 {
        if self.call_active {
            self.cfg.call_duck_db
        } else if self.voice_active {
            self.cfg.voice_duck_db
        } else if self.nav_active || self.chime_active {
            self.cfg.nav_duck_db
        } else {
            0
        }
    }

    /// Volume level stored for a given stream category.
    pub fn stream_volume(&self, stream: AudioStream) -> u8 {
        match stream {
            AudioStream::Media => self.music_volume,
            AudioStream::Navigation | AudioStream::Chime => self.nav_volume,
            AudioStream::Voice | AudioStream::Telephony => self.phone_volume,
        }
    }

    /// Snapshot of current routing, ducking, latch, and per-stream volume state.
    pub fn state(&self, now_ms: u64) -> AudioRoutingState {
        let active_stream = self.active_stream();
        let latched_stream = self.latched_stream(now_ms);
        let duck_db = self.duck_attenuation_db();
        AudioRoutingState {
            active_stream,
            latched_stream,
            music_volume: self.music_volume,
            nav_volume: self.nav_volume,
            phone_volume: self.phone_volume,
            max_volume: self.cfg.max_volume,
            music_muted: self.music_muted,
            ducked: duck_db > 0 && self.media_active,
            duck_attenuation_db: duck_db,
            effective_volume: self.stream_volume(active_stream),
            mic_enabled: self.mic_enabled,
        }
    }

    /// Advance sticky-latch expiry and ensure hardware reflects current state.
    pub fn tick(&mut self, now_ms: u64) -> Result<(), HalError> {
        if let Some((_, until_ms)) = self.sticky_latch
            && now_ms >= until_ms
        {
            self.sticky_latch = None;
        }
        self.sync_hardware(now_ms)
    }

    /// Request audio focus for `stream`, activating polite ducking and unmuting prompts/calls.
    pub fn request_focus(
        &mut self,
        stream: AudioStream,
        now_ms: u64,
    ) -> Result<AudioRoutingState, HalError> {
        match stream {
            AudioStream::Media => self.media_active = true,
            AudioStream::Navigation => self.nav_active = true,
            AudioStream::Chime => self.chime_active = true,
            AudioStream::Voice => self.voice_active = true,
            AudioStream::Telephony => self.call_active = true,
        }
        if stream.is_prompt_or_call() {
            // Clear stale lower-priority latch when a prompt/call takes focus.
            self.sticky_latch = Some((stream, now_ms.saturating_add(self.cfg.sticky_window_ms)));
        }
        self.sync_hardware(now_ms)?;
        Ok(self.state(now_ms))
    }

    /// Release audio focus for `stream`, entering sticky latch if no higher prompt remains.
    pub fn release_focus(
        &mut self,
        stream: AudioStream,
        now_ms: u64,
    ) -> Result<AudioRoutingState, HalError> {
        match stream {
            AudioStream::Media => self.media_active = false,
            AudioStream::Navigation => self.nav_active = false,
            AudioStream::Chime => self.chime_active = false,
            AudioStream::Voice => self.voice_active = false,
            AudioStream::Telephony => self.call_active = false,
        }
        if stream.is_prompt_or_call() && !self.active_stream().is_prompt_or_call() {
            self.sticky_latch = Some((stream, now_ms.saturating_add(self.cfg.sticky_window_ms)));
        }
        self.sync_hardware(now_ms)?;
        Ok(self.state(now_ms))
    }

    /// Adjust the opportunistically latched stream's volume by signed rotary/SWC delta.
    pub fn adjust_volume(&mut self, delta: i32, now_ms: u64) -> Result<CarEvent, HalError> {
        let target = self.latched_stream(now_ms);
        let cur = self.stream_volume(target) as i32;
        let next = cur.saturating_add(delta).clamp(0, self.cfg.max_volume as i32) as u8;
        self.set_stream_volume(target, next, now_ms)
    }

    /// Set volume on the opportunistically latched stream.
    pub fn set_volume(&mut self, level: u8, now_ms: u64) -> Result<CarEvent, HalError> {
        let target = self.latched_stream(now_ms);
        self.set_stream_volume(target, level, now_ms)
    }

    /// Set volume on a specific stream (enforcing `MIN_PROMPT_VOLUME_FLOOR` on Nav/Voice/Call).
    pub fn set_stream_volume(
        &mut self,
        stream: AudioStream,
        level: u8,
        now_ms: u64,
    ) -> Result<CarEvent, HalError> {
        let clamped = if stream.is_prompt_or_call() {
            level.clamp(self.cfg.prompt_floor, self.cfg.max_volume)
        } else {
            level.min(self.cfg.max_volume)
        };

        match stream {
            AudioStream::Media => {
                self.music_volume = clamped;
                // Turning Music volume up cleanly unmutes Music (automotive ergonomics).
                if clamped > 0 && self.music_muted {
                    self.music_muted = false;
                }
            }
            AudioStream::Navigation | AudioStream::Chime => {
                self.nav_volume = clamped;
                self.sticky_latch = Some((stream, now_ms.saturating_add(self.cfg.sticky_window_ms)));
            }
            AudioStream::Voice | AudioStream::Telephony => {
                self.phone_volume = clamped;
                self.sticky_latch = Some((stream, now_ms.saturating_add(self.cfg.sticky_window_ms)));
            }
        }

        self.sync_hardware(now_ms)?;
        let reported_muted = stream.allows_user_mute() && self.music_muted;
        Ok(CarEvent::Audio(AudioEvent::VolumeChanged {
            level: clamped,
            max: self.cfg.max_volume,
            muted: reported_muted,
        }))
    }

    /// Music-only Mute: mutes `Media` only and NEVER silences Navigation, Voice, or Telephony.
    pub fn set_music_mute(&mut self, muted: bool, now_ms: u64) -> Result<CarEvent, HalError> {
        self.music_muted = muted;
        self.sync_hardware(now_ms)?;
        let target = self.latched_stream(now_ms);
        let reported_muted = target.allows_user_mute() && self.music_muted;
        Ok(CarEvent::Audio(AudioEvent::VolumeChanged {
            level: self.stream_volume(target),
            max: self.cfg.max_volume,
            muted: reported_muted,
        }))
    }

    pub fn toggle_music_mute(&mut self, now_ms: u64) -> Result<CarEvent, HalError> {
        self.set_music_mute(!self.music_muted, now_ms)
    }

    pub fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
        self.mic_enabled = enabled;
        self.hw.set_mic_power(enabled)
    }

    /// Process a standardized Open Car HAL `AudioCommand`.
    pub fn handle_command(
        &mut self,
        cmd: AudioCommand,
        now_ms: u64,
    ) -> Result<Option<CarEvent>, HalError> {
        match cmd {
            AudioCommand::RequestFocus { stream } => {
                let st = self.request_focus(stream, now_ms)?;
                Ok(Some(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: st.effective_volume,
                    max: st.max_volume,
                    muted: !st.active_stream.is_prompt_or_call() && st.music_muted,
                })))
            }
            AudioCommand::ReleaseFocus { stream } => {
                let st = self.release_focus(stream, now_ms)?;
                Ok(Some(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: st.effective_volume,
                    max: st.max_volume,
                    muted: !st.active_stream.is_prompt_or_call() && st.music_muted,
                })))
            }
            AudioCommand::SetVolume { level } => Ok(Some(self.set_volume(level, now_ms)?)),
            AudioCommand::SetMute { muted } => Ok(Some(self.set_music_mute(muted, now_ms)?)),
            AudioCommand::SetMicPower { enabled } => {
                self.set_mic_power(enabled)?;
                Ok(None)
            }
        }
    }

    fn sync_hardware(&mut self, _now_ms: u64) -> Result<(), HalError> {
        let active = self.active_stream();
        let hw_step = self.stream_volume(active);
        let duck_db = self.duck_attenuation_db();
        // Music-only mute: hardware output stays unmuted while any Nav/Voice/Call prompt is active!
        let hw_muted = self.music_muted && !active.is_prompt_or_call();

        if self.hw_synced_gain != Some((hw_step, duck_db)) {
            self.hw
                .set_output_gain(hw_step, self.cfg.max_volume, duck_db)?;
            self.hw_synced_gain = Some((hw_step, duck_db));
        }
        if self.hw_synced_mute != Some(hw_muted) {
            self.hw.set_output_mute(hw_muted)?;
            self.hw_synced_mute = Some(hw_muted);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tlv320_pcm_and_bose_line_dac_scaling_and_amixer_commands() {
        assert_eq!(volume_step_to_tlv320_pcm(0), 0);
        assert_eq!(volume_step_to_tlv320_pcm(63), 127);
        assert_eq!(volume_step_to_tlv320_pcm(99), 127);
        assert_eq!(volume_step_to_line_dac(63, AmplifierProfile::StandardLine), 118);
        assert_eq!(volume_step_to_line_dac(63, AmplifierProfile::BoseExternalAmp), 114);
        assert_eq!(apply_pcm_duck_db(100, 12), 76);
        assert_eq!(apply_pcm_duck_db(10, 36), 0);

        let init_cmds = build_amixer_init_commands(0, AmplifierProfile::BoseExternalAmp);
        assert_eq!(init_cmds.len(), 7);
        assert!(init_cmds.iter().any(|c| c.contains(&"DAC_L1".to_string())));
        assert!(init_cmds.iter().any(|c| c.contains(&"114".to_string())));

        let pcm_cmd = build_amixer_pcm_command(0, 63, 12, false);
        assert_eq!(pcm_cmd, vec!["-c", "0", "sset", "PCM", "103", "unmute"]);
    }

    #[test]
    fn opportunistic_latch_priority_and_sticky_window() {
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();
        assert_eq!(router.active_stream(), AudioStream::Media);

        // Nav starts -> ducks Music by 12 dB and latches volume knob to Nav.
        let st = router.request_focus(AudioStream::Navigation, 1000).unwrap();
        assert_eq!(st.active_stream, AudioStream::Navigation);
        assert!(st.ducked);
        assert_eq!(st.duck_attenuation_db, DEFAULT_NAV_DUCK_DB);
        assert_eq!(router.hardware().last_duck_db, DEFAULT_NAV_DUCK_DB);

        // Call interrupts Nav -> priority Call > Nav!
        let st_call = router.request_focus(AudioStream::Telephony, 1200).unwrap();
        assert_eq!(st_call.active_stream, AudioStream::Telephony);
        assert_eq!(st_call.duck_attenuation_db, DEFAULT_CALL_DUCK_DB);

        // Turning volume knob during Call adjusts phone_volume, not music or nav.
        router.adjust_volume(4, 1300).unwrap();
        assert_eq!(router.stream_volume(AudioStream::Telephony), 36);
        assert_eq!(router.stream_volume(AudioStream::Navigation), 28);
        assert_eq!(router.stream_volume(AudioStream::Media), 24);

        // Call ends while Nav is still active -> drops smoothly to Nav priority.
        let st_nav = router.release_focus(AudioStream::Telephony, 2000).unwrap();
        assert_eq!(st_nav.active_stream, AudioStream::Navigation);
        assert_eq!(st_nav.duck_attenuation_db, DEFAULT_NAV_DUCK_DB);

        // Nav ends -> ducking restores to 0 dB, but Nav stays latched for 2500 ms.
        let st_end = router.release_focus(AudioStream::Navigation, 3000).unwrap();
        assert_eq!(st_end.active_stream, AudioStream::Media);
        assert_eq!(st_end.duck_attenuation_db, 0);
        assert_eq!(st_end.latched_stream, AudioStream::Navigation);

        // Knob turn within sticky window adjusts Nav volume and refreshes sticky deadline.
        router.adjust_volume(2, 4500).unwrap();
        assert_eq!(router.stream_volume(AudioStream::Navigation), 30);
        assert_eq!(router.stream_volume(AudioStream::Media), 24);
        // Hardware stays on Music volume (24) while Nav is no longer speaking.
        assert_eq!(router.hardware().last_step, Some(24));

        // After sticky window expires (4500 + 2500 = 7000), knob targets Music again.
        router.tick(7000).unwrap();
        assert_eq!(router.latched_stream(7000), AudioStream::Media);
        router.adjust_volume(-2, 7100).unwrap();
        assert_eq!(router.stream_volume(AudioStream::Media), 22);
    }

    #[test]
    fn prompt_minimum_floor_and_music_only_mute() {
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();

        // Mute Music -> hardware muted.
        let ev = router.set_music_mute(true, 100).unwrap();
        assert_eq!(
            ev,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: true
            })
        );
        assert!(router.hardware().last_muted);

        // Nav prompt arrives while Music is muted -> hardware MUST unmute for prompt!
        router.request_focus(AudioStream::Navigation, 200).unwrap();
        assert!(!router.hardware().last_muted);

        // Trying to mute during Nav never mutes Nav output, and dialing down stops at floor 4!
        let ev_mute = router.set_music_mute(true, 250).unwrap();
        assert_eq!(
            ev_mute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 28,
                max: 63,
                muted: false
            })
        );
        assert!(!router.hardware().last_muted);

        router.set_volume(0, 300).unwrap();
        assert_eq!(
            router.stream_volume(AudioStream::Navigation),
            MIN_PROMPT_VOLUME_FLOOR
        );
        assert_eq!(router.hardware().last_step, Some(MIN_PROMPT_VOLUME_FLOOR));

        // Phone call also obeys minimum floor 4.
        router.request_focus(AudioStream::Telephony, 400).unwrap();
        router.set_volume(1, 450).unwrap();
        assert_eq!(
            router.stream_volume(AudioStream::Telephony),
            MIN_PROMPT_VOLUME_FLOOR
        );

        // Release both prompts -> Music returns cleanly to muted state!
        router.release_focus(AudioStream::Telephony, 500).unwrap();
        router.release_focus(AudioStream::Navigation, 550).unwrap();
        assert!(router.hardware().last_muted);
        assert_eq!(router.hardware().last_duck_db, 0);
    }

    #[test]
    fn handles_hal_audio_commands() {
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();

        let ev = router
            .handle_command(AudioCommand::RequestFocus { stream: AudioStream::Voice }, 100)
            .unwrap();
        assert!(ev.is_some());
        assert_eq!(router.hardware().last_duck_db, DEFAULT_VOICE_DUCK_DB);

        let ev_mic = router
            .handle_command(AudioCommand::SetMicPower { enabled: false }, 110)
            .unwrap();
        assert!(ev_mic.is_none());
        assert!(!router.hardware().last_mic);
    }
}
