//! Mazda Gen-1 Audio/DSP & Polite Ducking Router (`TLV320AIC310x` / Bose ALSA)
//!
//! Hardware-verified audio path on Mazda Connect Gen-1 CMU (`74.00.324A NA`):
//! - Codec: TI `TLV320AIC310x` on `i2c-0 @ 0x18` ↔ `imx-ssi.0` (`mazda-aic310x`, ALSA card 0)
//! - Verified ALSA mixer controls:
//!   - `"PCM"` (`0..=127`, `pvolume`-only, `0.0 dB` at `127` matching Stock regs `0x2b`/`0x2c = 0x00`)
//!   - `"Left DAC Mux"` = `"DAC_L1"`, `"Right DAC Mux"` = `"DAC_R1"`
//!   - `"Left Line Mixer DACL1"` = `"on"`, `"Right Line Mixer DACR1"` = `"on"`
//!   - `"Line DAC"` (`0..=118`, `0.0 dB` at `118`, Bose headroom-capped to `114`, Stock regs `0x52`/`0x5c = 0x80`)
//!   - `"Line"` (`0..=9` = `0..+9 dB` + `pswitch`, Stock `74.00.324A` regs `0x56`/`0x5d = 0x4b` = `+4 dB` unmuted)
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

/// Stock Mazda `74.00.324A` `TLV320AIC310x` `LEFT_LOP/M` & `RIGHT_LOP/M` analog output level
/// (regs `0x56` & `0x5d` = `0x4b`: bits `7:4 = 4` = `+4 dB` on the `0..=9` dB scale, unmuted & powered).
pub const TLV320_STOCK_LINE_OUT_LEVEL_DB: u8 = 4;

/// Build the `amixer` stdin script (`amixer -D hw:<card> -s`) for one-shot codec routing init.
///
/// Note: TLV320AIC310x `'PCM'` is a `pvolume`-only control (no playback mute `pswitch`), so
/// `'PCM' 127` omits `unmute` (avoiding `amixer` exit-1 warnings). `'Line'` (`LEFT_LOP/M` &
/// `RIGHT_LOP/M`, ALSA range `0..=9` = `0..+9 dB`) is set to Stock Mazda's hardware-verified
/// `+4 dB` (`TLV320_STOCK_LINE_OUT_LEVEL_DB`, regs `0x56`/`0x5d = 0x4b`) rather than clamping
/// to `+9 dB` (`127`), preventing analog input clipping on external Bose/TAU amplifiers.
pub fn build_amixer_init_script(profile: AmplifierProfile) -> String {
    let line_dac = profile.max_line_dac();
    format!(
        "sset 'Left DAC Mux' 'DAC_L1'\n\
         sset 'Right DAC Mux' 'DAC_R1'\n\
         sset 'Left Line Mixer DACL1' on\n\
         sset 'Right Line Mixer DACR1' on\n\
         sset 'Line DAC' {line_dac} unmute\n\
         sset 'Line' {TLV320_STOCK_LINE_OUT_LEVEL_DB} unmute\n\
         sset 'PCM' 127\n"
    )
}

/// Build the `amixer` command setting master `"PCM"` volume WITHOUT touching the mute switch
/// or `"Line DAC"` (keeps `"Line DAC"` fixed at `profile.max_line_dac()` to avoid series
/// double-attenuation and avoids muting `"Line DAC"` during prompt preemption).
///
/// Uses `-D hw:<card>` instead of `-c <card>` so `amixer` talks directly to the kernel ALSA
/// control device and NEVER fails when `/usr/share/alsa/ctl/default.conf` is absent in initramfs.
pub fn build_amixer_master_pcm_gain_command(card: u32, step: u8) -> Vec<String> {
    let pcm = volume_step_to_tlv320_pcm(step);
    vec![
        "-D".into(),
        format!("hw:{card}"),
        "sset".into(),
        "PCM".into(),
        pcm.to_string(),
    ]
}

/// Build the `amixer` command toggling the analog `'Line'` playback mute switch (`pswitch`)
/// via `-D hw:<card>` (bypasses `/usr/share/alsa/ctl/default.conf` and avoids erroring on
/// TLV320AIC310x's `pvolume`-only `'PCM'` control while keeping `'Line DAC'` headroom untouched).
pub fn build_amixer_master_pcm_mute_command(card: u32, muted: bool) -> Vec<String> {
    vec![
        "-D".into(),
        format!("hw:{card}"),
        "sset".into(),
        "Line".into(),
        if muted { "mute" } else { "unmute" }.into(),
    ]
}

/// Hardware-abstracted ALSA / codec mixer trait (real Linux `amixer` or deterministic mock).
pub trait AudioHardware: Send {
    /// Configure `TLV320AIC310x` DAC muxes and fixed `"Line DAC"` headroom once at boot.
    fn init_codec_routing(&mut self) -> Result<(), HalError>;
    /// Apply master output volume (`step` in `0..=max_step`) for the active foreground stream.
    ///
    /// Note: `duck_attenuation_db` MUST NOT be subtracted from a shared single-DAC master stage
    /// carrying foreground Call/Nav/Voice audio; background Music ducking is dispatched via
    /// [`Self::set_background_music_duck_db`].
    fn set_output_gain(
        &mut self,
        step: u8,
        max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError>;
    /// Apply polite ducking attenuation (`dB`) to the background Music mix / software mixer
    /// (never attenuates foreground Navigation, Voice, or Telephony streams).
    fn set_background_music_duck_db(&mut self, _duck_db: u8) -> Result<(), HalError> {
        Ok(())
    }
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
    fn run_amixer_stdin(&self, script: &str) -> Result<(), HalError> {
        use std::io::Write;
        let hw_dev = format!("hw:{}", self.card);
        let mut child = std::process::Command::new(&self.amixer_bin)
            .args(["-D", &hw_dev, "-s"])
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .spawn()
            .map_err(|e| HalError(format!("amixer -s spawn failed: {e}")))?;
        if let Some(mut stdin) = child.stdin.take() {
            stdin
                .write_all(script.as_bytes())
                .map_err(|e| HalError(format!("amixer -s stdin write failed: {e}")))?;
        }
        let status = child
            .wait()
            .map_err(|e| HalError(format!("amixer -s wait failed: {e}")))?;
        if status.success() {
            Ok(())
        } else {
            Err(HalError(format!("amixer -s exited with status {status}")))
        }
    }
}

#[cfg(target_os = "linux")]
impl AudioHardware for AlsaTlv320Backend {
    fn init_codec_routing(&mut self) -> Result<(), HalError> {
        // One-shot `amixer -D hw:<card> -s` batch configures DAC muxes, keeps `"Line DAC"`
        // fixed at `profile.max_line_dac()` (118 Standard / 114 Bose) unmuted, and avoids
        // spawning 7 separate subprocesses during boot or needing `/usr/share/alsa/ctl/default.conf`.
        let script = build_amixer_init_script(self.profile);
        self.run_amixer_stdin(&script)
    }

    fn set_output_gain(
        &mut self,
        step: u8,
        _max_step: u8,
        _duck_attenuation_db: u8,
    ) -> Result<(), HalError> {
        self.last_step = step;
        // Scale ONLY `"PCM"` (`0..=127`). `"Line DAC"` remains fixed at `profile.max_line_dac()`
        // and unmuted (zero series double-attenuation and zero `"Line DAC"` mute lock).
        // Foreground prompts/calls are NEVER attenuated by `duck_attenuation_db` on the shared DAC!
        let pcm_args = build_amixer_master_pcm_gain_command(self.card, step);
        self.run_amixer(&pcm_args)
    }

    fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
        // Background Music polite ducking is applied in the software mixer / CarPlay PCM mix
        // (`AudioRoutingState::duck_attenuation_db`) rather than on the shared master TLV320 DAC.
        self.last_duck_db = duck_db;
        Ok(())
    }

    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
        self.last_muted = muted;
        let pcm_args = build_amixer_master_pcm_mute_command(self.card, muted);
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
    pub bg_duck_history: Vec<u8>,
    pub mute_history: Vec<bool>,
    pub mic_history: Vec<bool>,
    pub last_step: Option<u8>,
    /// Master hardware stage duck dB (must remain 0 for foreground Call/Nav/Voice!).
    pub last_master_duck_db: u8,
    /// Background Music mix duck dB (12 dB Nav, 18 dB Voice, 36 dB Call, 0 dB Media).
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
        self.last_master_duck_db = duck_attenuation_db;
        self.gain_history.push((step, duck_attenuation_db));
        Ok(())
    }

    fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
        self.last_duck_db = duck_db;
        self.bg_duck_history.push(duck_db);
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
    stealth_muted: bool,
    unity_line_out: bool,
    sticky_latch: Option<(AudioStream, u64)>,
    hw_synced_step: Option<u8>,
    hw_synced_bg_duck_db: Option<u8>,
    hw_synced_mute: Option<bool>,
}

impl<H: AudioHardware> AudioDspRouter<H> {
    pub fn new(hw: H) -> Self {
        Self::with_config(hw, AudioRouterConfig::default())
    }

    pub fn with_config(hw: H, mut cfg: AudioRouterConfig) -> Self {
        // Normalize prompt_floor <= max_volume so clamping can never panic.
        cfg.prompt_floor = cfg.prompt_floor.min(cfg.max_volume);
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
            stealth_muted: false,
            unity_line_out: false,
            sticky_latch: None,
            hw_synced_step: None,
            hw_synced_bg_duck_db: None,
            hw_synced_mute: None,
        }
    }

    pub fn hardware(&self) -> &H {
        &self.hw
    }

    pub fn hardware_mut(&mut self) -> &mut H {
        &mut self.hw
    }

    /// Initialize codec routing and keep TLV320 `'PCM'` at unity (`max_volume` -> `127/127`,
    /// `0.00 dB`) so CMU line-out feeding Mazda's external TAU/Bose amplifier is never attenuated
    /// down to `-39.5 dB` (`48/127`) at startup while still honoring stealth mute (Issue #3 P1-1).
    pub fn init(&mut self, _now_ms: u64) -> Result<(), HalError> {
        self.hw.init_codec_routing()?;
        self.hw.set_mic_power(self.mic_enabled)?;
        let bg_duck_db = self.duck_attenuation_db();
        self.hw.set_background_music_duck_db(bg_duck_db)?;
        self.hw_synced_bg_duck_db = Some(bg_duck_db);

        let hw_muted = self.stealth_muted || self.music_muted;
        let unity_step = self.cfg.max_volume;
        if hw_muted {
            self.hw.set_output_mute(true)?;
            self.hw_synced_mute = Some(true);
            self.hw.set_output_gain(unity_step, unity_step, 0)?;
            self.hw_synced_step = Some(unity_step);
        } else {
            self.hw.set_output_gain(unity_step, unity_step, 0)?;
            self.hw_synced_step = Some(unity_step);
            self.hw.set_output_mute(false)?;
            self.hw_synced_mute = Some(false);
        }
        Ok(())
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

    /// True if `stream` currently holds active audio focus on this router.
    pub const fn has_focus(&self, stream: AudioStream) -> bool {
        match stream {
            AudioStream::Media => self.media_active,
            AudioStream::Navigation => self.nav_active,
            AudioStream::Chime => self.chime_active,
            AudioStream::Voice => self.voice_active,
            AudioStream::Telephony => self.call_active,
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

    /// Configured Navigation/Chime polite duck attenuation (dB).
    pub fn nav_duck_db(&self) -> u8 {
        self.cfg.nav_duck_db
    }

    /// Update Navigation/Chime polite duck attenuation (`0..=36` dB) and immediately
    /// synchronize hardware/mixer ducking if a Navigation prompt is currently active (#29).
    pub fn set_nav_duck_db(&mut self, duck_db: u8, now_ms: u64) -> Result<(), HalError> {
        self.cfg.nav_duck_db = duck_db.min(36);
        self.sync_hardware(now_ms)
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

    /// Clear any transient sticky volume latch (e.g. immediately after silent boot hydration
    /// so persisted `nav_volume`/`voice_volume` loads never masquerade as active call/nav focus).
    pub fn clear_sticky_latch(&mut self) {
        self.sticky_latch = None;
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
        if stream.is_prompt_or_call() && stream.priority() >= self.active_stream().priority() {
            // Only latch when this stream is at least as high priority as the active stream
            // (prevents e.g. Navigation arriving mid-Call from overwriting Telephony's latch).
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
                let increased = clamped > self.music_volume;
                self.music_volume = clamped;
                // Turning Music volume UP cleanly unmutes Music; turning volume DOWN while
                // muted preserves mute (automotive ergonomics, matching Kodo).
                if increased && self.music_muted {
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
            stream,
        }))
    }

    /// Music-only Mute: mutes `Media` only and NEVER silences Navigation, Voice, or Telephony.
    ///
    /// Preserves [`Self::latched_stream`] untouched so subsequent Vol+/- adjustments continue
    /// targeting any active or sticky-latched Nav/Voice/Call stream, while emitting `Media`'s
    /// actual mute state and volume (matching Stock Mazda `0x01aa` entertainment mute feedback).
    pub fn set_music_mute(&mut self, muted: bool, now_ms: u64) -> Result<CarEvent, HalError> {
        self.music_muted = muted;
        self.sync_hardware(now_ms)?;
        Ok(CarEvent::Audio(AudioEvent::VolumeChanged {
            level: self.stream_volume(AudioStream::Media),
            max: self.cfg.max_volume,
            muted: self.music_muted,
            stream: AudioStream::Media,
        }))
    }

    pub fn toggle_music_mute(&mut self, now_ms: u64) -> Result<CarEvent, HalError> {
        self.set_music_mute(!self.music_muted, now_ms)
    }

    /// Arm stealth audio mute BEFORE [`Self::init`] runs so initial codec bring-up writes
    /// `set_output_mute(true)` directly with zero transient unmute→mute pop (Issue #3 P1-1).
    pub fn set_initial_stealth_mute(&mut self, muted: bool) {
        self.stealth_muted = muted;
    }

    /// System-wide stealth audio mute for Issue #3 `HeadlessPreWake` / `ColdSleep` / `PoweringDown`.
    ///
    /// Unconditionally forces hardware DAC mute across **all** streams (including Navigation,
    /// Chime, Voice, and Telephony prompts) without altering the user's persisted `music_muted`
    /// preference. Clearing stealth mute on `ACC ON` restores gain first, then unmutes cleanly.
    /// Lock hardware DAC `'PCM'` gain at unity (`max_volume` -> `127/127`, `0.00 dB`) when an
    /// external vehicle amplifier (Mazda Gen-1 TAU / Bose) owns speaker volume control.
    /// Mute (`Line` pswitch) and background Music polite ducking continue to operate normally.
    pub fn set_unity_line_out(&mut self, enabled: bool) {
        self.unity_line_out = enabled;
    }

    pub fn set_stealth_mute(&mut self, muted: bool, now_ms: u64) -> Result<(), HalError> {
        if self.stealth_muted == muted && self.hw_synced_mute.is_some() {
            return Ok(());
        }
        self.stealth_muted = muted;
        self.sync_hardware(now_ms)
    }

    pub fn is_stealth_muted(&self) -> bool {
        self.stealth_muted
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
                    stream: st.active_stream,
                })))
            }
            AudioCommand::ReleaseFocus { stream } => {
                let st = self.release_focus(stream, now_ms)?;
                Ok(Some(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: st.effective_volume,
                    max: st.max_volume,
                    muted: !st.active_stream.is_prompt_or_call() && st.music_muted,
                    stream: st.active_stream,
                })))
            }
            AudioCommand::SetVolume { level } => Ok(Some(self.set_volume(level, now_ms)?)),
            AudioCommand::SetMute { muted } => Ok(Some(self.set_music_mute(muted, now_ms)?)),
            AudioCommand::SetMicPower { enabled } => {
                self.set_mic_power(enabled)?;
                Ok(None)
            }
            AudioCommand::SetEqParam { .. } => Err(HalError(
                "AudioCommand::SetEqParam must be routed through MazdaBoseEqController / MazdaGen1Hal"
                    .into(),
            )),
        }
    }

    fn sync_hardware(&mut self, _now_ms: u64) -> Result<(), HalError> {
        let active = self.active_stream();
        let hw_step = if self.unity_line_out {
            self.cfg.max_volume
        } else {
            self.stream_volume(active)
        };
        let bg_duck_db = self.duck_attenuation_db();
        // System stealth mute (Issue #3 HeadlessPreWake) unconditionally silences ALL streams;
        // otherwise Music-only mute keeps Nav/Voice/Call prompts audible!
        let hw_muted = self.stealth_muted || (self.music_muted && !active.is_prompt_or_call());

        // Update background Music polite ducking separately from the shared master DAC gain so
        // foreground Call/Nav/Voice streams are NEVER attenuated by `bg_duck_db` (P0-1)!
        if self.hw_synced_bg_duck_db != Some(bg_duck_db) {
            self.hw.set_background_music_duck_db(bg_duck_db)?;
            self.hw_synced_bg_duck_db = Some(bg_duck_db);
        }

        // Ordering prevents audible blips and mute/gain races:
        // - When muting: mute FIRST, then update gain.
        // - When unmuting: update gain FIRST (so prompt level is set), then unmute!
        if hw_muted {
            if self.hw_synced_mute != Some(true) {
                self.hw.set_output_mute(true)?;
                self.hw_synced_mute = Some(true);
            }
            if self.hw_synced_step != Some(hw_step) {
                self.hw.set_output_gain(hw_step, self.cfg.max_volume, 0)?;
                self.hw_synced_step = Some(hw_step);
            }
        } else {
            if self.hw_synced_step != Some(hw_step) {
                self.hw.set_output_gain(hw_step, self.cfg.max_volume, 0)?;
                self.hw_synced_step = Some(hw_step);
            }
            if self.hw_synced_mute != Some(false) {
                self.hw.set_output_mute(false)?;
                self.hw_synced_mute = Some(false);
            }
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
        assert_eq!(AmplifierProfile::StandardLine.max_line_dac(), 118);
        assert_eq!(AmplifierProfile::BoseExternalAmp.max_line_dac(), 114);

        let std_script = build_amixer_init_script(AmplifierProfile::StandardLine);
        assert!(std_script.contains("DAC_L1"));
        assert!(std_script.contains("sset 'Line DAC' 118 unmute"));
        let bose_script = build_amixer_init_script(AmplifierProfile::BoseExternalAmp);
        assert!(bose_script.contains("sset 'Line DAC' 114 unmute"));

        assert_eq!(
            build_amixer_master_pcm_gain_command(0, 63),
            vec!["-D", "hw:0", "sset", "PCM", "127"]
        );
        assert_eq!(
            build_amixer_master_pcm_mute_command(0, true),
            vec!["-D", "hw:0", "sset", "Line", "mute"]
        );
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
                muted: true,
                stream: AudioStream::Media,
            })
        );
        assert!(router.hardware().last_muted);

        // Nav prompt arrives while Music is muted -> hardware MUST unmute for prompt!
        router.request_focus(AudioStream::Navigation, 200).unwrap();
        assert!(!router.hardware().last_muted);

        // Muting or unmuting Music during Nav reports Media's actual mute state & level
        // (matching Stock Mazda 0x01aa), never mutes Nav hardware output, and preserves the
        // Nav volume latch so subsequent volume turns still adjust Nav (stopping at floor 4)!
        let ev_unmute = router.set_music_mute(false, 240).unwrap();
        assert_eq!(
            ev_unmute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: false,
                stream: AudioStream::Media,
            })
        );
        assert!(!router.hardware().last_muted);
        assert_eq!(router.latched_stream(240), AudioStream::Navigation);

        let ev_mute = router.set_music_mute(true, 250).unwrap();
        assert_eq!(
            ev_mute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: true,
                stream: AudioStream::Media,
            })
        );
        assert!(!router.hardware().last_muted);
        assert_eq!(router.latched_stream(250), AudioStream::Navigation);

        router.set_volume(0, 300).unwrap();
        assert_eq!(
            router.stream_volume(AudioStream::Navigation),
            MIN_PROMPT_VOLUME_FLOOR
        );
        assert_eq!(router.hardware().last_step, Some(MIN_PROMPT_VOLUME_FLOOR));

        // Phone call also obeys minimum floor 4, and Music mute toggles during a Call still
        // emit Media mute state without breaking Telephony's active volume latch!
        router.request_focus(AudioStream::Telephony, 400).unwrap();
        let ev_call_unmute = router.set_music_mute(false, 410).unwrap();
        assert_eq!(
            ev_call_unmute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: false,
                stream: AudioStream::Media,
            })
        );
        assert!(!router.hardware().last_muted);
        assert_eq!(router.latched_stream(410), AudioStream::Telephony);

        let ev_call_mute = router.set_music_mute(true, 420).unwrap();
        assert_eq!(
            ev_call_mute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: true,
                stream: AudioStream::Media,
            })
        );
        assert!(!router.hardware().last_muted);
        assert_eq!(router.latched_stream(420), AudioStream::Telephony);

        router.set_volume(1, 450).unwrap();
        assert_eq!(
            router.stream_volume(AudioStream::Telephony),
            MIN_PROMPT_VOLUME_FLOOR
        );

        // Release both prompts -> Music returns cleanly to muted state while Navigation (last
        // prompt released) stays sticky-latched; unmuting Music during sticky latch reports Media,
        // toggles hardware mute immediately, AND leaves Navigation sticky-latched for Vol+/-!
        router.release_focus(AudioStream::Telephony, 500).unwrap();
        router.release_focus(AudioStream::Navigation, 550).unwrap();
        assert!(router.hardware().last_muted);
        assert_eq!(router.hardware().last_duck_db, 0);
        assert_eq!(router.latched_stream(550), AudioStream::Navigation);

        let ev_sticky_unmute = router.set_music_mute(false, 600).unwrap();
        assert_eq!(
            ev_sticky_unmute,
            CarEvent::Audio(AudioEvent::VolumeChanged {
                level: 24,
                max: 63,
                muted: false,
                stream: AudioStream::Media,
            })
        );
        assert!(!router.hardware().last_muted);
        assert_eq!(router.latched_stream(600), AudioStream::Navigation);
        router.adjust_volume(3, 610).unwrap();
        assert_eq!(
            router.stream_volume(AudioStream::Navigation),
            MIN_PROMPT_VOLUME_FLOOR + 3
        );
        assert_eq!(router.stream_volume(AudioStream::Media), 24);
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

    #[test]
    fn p0_1_foreground_call_and_nav_never_silenced_by_ducking_and_line_dac_stays_fixed() {
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();

        // Mute Music first, then receive a Phone Call -> must unmute cleanly & keep master duck=0!
        router.set_music_mute(true, 100).unwrap();
        assert!(router.hardware().last_muted);

        let st_call = router.request_focus(AudioStream::Telephony, 200).unwrap();
        assert_eq!(st_call.active_stream, AudioStream::Telephony);
        assert_eq!(st_call.duck_attenuation_db, DEFAULT_CALL_DUCK_DB);
        assert!(!router.hardware().last_muted);
        // CRITICAL P0-1a: shared master DAC receives duck_db=0 while background duck gets 36 dB!
        assert_eq!(router.hardware().last_master_duck_db, 0);
        assert_eq!(router.hardware().last_duck_db, DEFAULT_CALL_DUCK_DB);
        assert_eq!(router.hardware().last_step, Some(32));

        // Master PCM command at phone default (32) and Nav floor (4) stays audible (never 0!).
        let call_pcm = build_amixer_master_pcm_gain_command(0, 32);
        assert_eq!(call_pcm, vec!["-D", "hw:0", "sset", "PCM", "65"]);
        let floor_pcm = build_amixer_master_pcm_gain_command(0, MIN_PROMPT_VOLUME_FLOOR);
        assert_eq!(floor_pcm, vec!["-D", "hw:0", "sset", "PCM", "8"]);
        assert_eq!(
            build_amixer_master_pcm_mute_command(0, false),
            vec!["-D", "hw:0", "sset", "Line", "unmute"]
        );

        // Init script fixes Line DAC once at Bose 114 unmuted and PCM at unity 127 (pvolume-only).
        let script = build_amixer_init_script(AmplifierProfile::BoseExternalAmp);
        assert!(script.contains("sset 'Line DAC' 114 unmute"));
        assert!(script.contains("sset 'PCM' 127\n"));
    }

    #[test]
    fn p1_6_and_p2_1_prompt_floor_clamp_higher_latch_preserved_and_vol_down_stays_muted() {
        // P1-6: prompt_floor > max_volume must not panic!
        let bad_cfg = AudioRouterConfig {
            max_volume: 10,
            prompt_floor: 20,
            ..Default::default()
        };
        let mut r_clamped = AudioDspRouter::with_config(MockAudioHardware::new(), bad_cfg);
        assert_eq!(r_clamped.stream_volume(AudioStream::Navigation), 10);
        assert_eq!(r_clamped.stream_volume(AudioStream::Telephony), 10);
        r_clamped.set_volume(0, 100).unwrap();

        // P1-6: Navigation arriving during an active Call must NOT overwrite Telephony's latch!
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();
        router.request_focus(AudioStream::Telephony, 1_000).unwrap();
        router.request_focus(AudioStream::Navigation, 1_100).unwrap();
        assert_eq!(router.active_stream(), AudioStream::Telephony);
        assert_eq!(router.latched_stream(1_100), AudioStream::Telephony);
        router.release_focus(AudioStream::Navigation, 1_200).unwrap();
        router.release_focus(AudioStream::Telephony, 1_300).unwrap();
        assert_eq!(router.latched_stream(1_400), AudioStream::Telephony);

        // P2-1: Dialing Music volume DOWN while muted stays muted; dialing UP unmutes!
        router.tick(5_000).unwrap(); // sticky latch expires -> Media
        router.set_music_mute(true, 5_100).unwrap();
        assert!(router.state(5_100).music_muted);
        router.adjust_volume(-2, 5_200).unwrap();
        assert!(router.state(5_200).music_muted);
        assert_eq!(router.stream_volume(AudioStream::Media), 22);
        router.adjust_volume(1, 5_300).unwrap();
        assert!(!router.state(5_300).music_muted);
        assert_eq!(router.stream_volume(AudioStream::Media), 23);
    }

    #[test]
    fn stealth_mute_silences_all_streams_and_preserves_user_mute_on_acc_reveal() {
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();
        assert!(!router.hardware().last_muted);

        // Engage stealth mute during HeadlessPreWake
        router.set_stealth_mute(true, 100).unwrap();
        assert!(router.is_stealth_muted());
        assert!(router.hardware().last_muted);

        // Even high-priority Navigation, Voice, and Telephony MUST remain hardware-muted!
        router.request_focus(AudioStream::Navigation, 200).unwrap();
        assert!(router.hardware().last_muted);
        router.request_focus(AudioStream::Telephony, 300).unwrap();
        assert!(router.hardware().last_muted);
        // User's persisted music_muted flag was NOT clobbered!
        assert!(!router.state(300).music_muted);

        // Clearing stealth mute on ACC ON restores unmuted output cleanly!
        router.release_focus(AudioStream::Telephony, 400).unwrap();
        router.release_focus(AudioStream::Navigation, 450).unwrap();
        router.set_stealth_mute(false, 500).unwrap();
        assert!(!router.is_stealth_muted());
        assert!(!router.hardware().last_muted);

        // And if user HAD muted Music before ACC OFF, stealth mute release preserves user mute!
        router.set_music_mute(true, 600).unwrap();
        router.set_stealth_mute(true, 700).unwrap();
        router.set_stealth_mute(false, 800).unwrap();
        assert!(router.state(800).music_muted);
        assert!(router.hardware().last_muted);
    }

    #[test]
    fn drive3_tlv320_init_script_omits_invalid_pcm_unmute_uses_line_mute_and_keeps_unity_pcm() {
        // TLV320AIC310x `PCM` is pvolume-only (no pswitch), so `sset 'PCM' 127 unmute` exits 1!
        // `Line` (`LEFT_LOP/M` & `RIGHT_LOP/M`, regs 0x56/0x5d) has range 0..=9 (0..+9 dB) and
        // Stock 74.00.324A silicon uses 0x4b (+4 dB, unmuted) — NEVER clamp to 127 (+9 dB)!
        let bose_script = build_amixer_init_script(AmplifierProfile::BoseExternalAmp);
        assert!(bose_script.contains("sset 'PCM' 127\n"));
        assert!(!bose_script.contains("sset 'PCM' 127 unmute"));
        assert!(bose_script.contains("sset 'Line DAC' 114 unmute"));
        assert!(bose_script.contains("sset 'Line' 4 unmute"));
        assert!(!bose_script.contains("sset 'Line' 127"));

        // Mute/unmute must target `'Line'` (which has a real pswitch), NEVER pvolume-only `'PCM'`!
        assert_eq!(
            build_amixer_master_pcm_mute_command(0, true),
            vec!["-D", "hw:0", "sset", "Line", "mute"]
        );
        assert_eq!(
            build_amixer_master_pcm_mute_command(0, false),
            vec!["-D", "hw:0", "sset", "Line", "unmute"]
        );

        // `AudioDspRouter::init()` must keep TLV320 PCM at unity 127/127 (0.00 dB, step=63)
        // rather than dropping it to 48/127 (-39.5 dB) before external Bose/TAU volume control!
        let mut router = AudioDspRouter::new(MockAudioHardware::new());
        router.init(0).unwrap();
        assert_eq!(router.hardware().last_step, Some(VOLUME_MAX));
        assert_eq!(
            volume_step_to_tlv320_pcm(router.hardware().last_step.unwrap()),
            127
        );
        assert!(!router.hardware().last_muted);

        // Regression: no-op set_stealth_mute(false) right after init() must NOT drop PCM to 48!
        router.set_stealth_mute(false, 2).unwrap();
        assert_eq!(router.hardware().last_step, Some(VOLUME_MAX));

        // Mazda Gen-1 external TAU/Bose unity line-out mode keeps PCM at 127 (0.00 dB) across
        // stealth mute toggles & CarPlay nav/call focus changes while still honoring Line mute!
        let mut cmu_router = AudioDspRouter::new(MockAudioHardware::new());
        cmu_router.set_unity_line_out(true);
        cmu_router.init(0).unwrap();
        cmu_router.set_stealth_mute(true, 10).unwrap();
        assert!(cmu_router.hardware().last_muted);
        assert_eq!(cmu_router.hardware().last_step, Some(VOLUME_MAX));
        cmu_router.set_stealth_mute(false, 20).unwrap();
        assert!(!cmu_router.hardware().last_muted);
        assert_eq!(cmu_router.hardware().last_step, Some(VOLUME_MAX));
        cmu_router.request_focus(AudioStream::Navigation, 30).unwrap();
        assert_eq!(cmu_router.hardware().last_step, Some(VOLUME_MAX));
        assert_eq!(cmu_router.hardware().last_duck_db, DEFAULT_NAV_DUCK_DB);
        cmu_router.release_focus(AudioStream::Navigation, 40).unwrap();
        assert_eq!(cmu_router.hardware().last_step, Some(VOLUME_MAX));
    }
}
