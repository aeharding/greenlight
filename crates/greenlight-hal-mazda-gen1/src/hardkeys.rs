//! Mazda Gen-1 Smart Hard-Key, Commander Ergonomics & Reverse GPIO43 Priority Decoder
//!
//! Implements GitHub Issues #2 and #9:
//! - Deterministic short-press vs. `600 ms` long-press state machine for `Home` and
//!   `Favorites ★`, plus `1500 ms` long-hold incident bookmarking (`Favorites` / `SwcMute`).
//! - User-selectable mapping modes (`CommanderMappingMode`: `StockMazda`, `FavoritesToggle`,
//!   `ShortGreenlight`) matching stock Mazda muscle memory.
//! - Apple CarPlay Modes resource-ownership routing (`mainAudio`, `turnByTurn`, `speech`,
//!   `phoneCall`) so `NAV`, `MUSIC`, `BACK`, `Siri/Phone`, and SWC buttons always route
//!   to the active owner.
//! - **FMVSS 111 Reverse Priority:** Direct SoC `GPIO43` (`GPIO2_IO11` / `DI_VIP_SHIFTR`)
//!   unconditionally preempts UI navigation keys and cancels pending button hold timers.

#[cfg(target_os = "linux")]
use crate::vip::HW_REVERSE_GPIO;
use greenlight_hal::{
    CameraEvent, CarEvent, CarKey, CommanderMappingMode, HalError, InputEvent, ResourceOwner,
    ReverseSource, RotaryId,
};

/// Default long-press threshold for Commander `Home` dual-action ergonomics (GitHub Issue #2).
pub const DEFAULT_LONG_PRESS_MS: u64 = 600;
/// Hold threshold for pinning an in-car flight-recorder incident bookmark (`Favorites`/`SwcMute`).
pub const DEFAULT_BOOKMARK_HOLD_MS: u64 = 1_500;
/// Same-key hardware press debounce window (bench-verified 40 ms eliminates button-up bounce).
pub const DEFAULT_BUTTON_DEBOUNCE_MS: u64 = 40;
/// Opposite-direction mechanical rotary quadrature bounce guard (ms).
/// Same-direction fast-spin detents are NEVER throttled; only an isolated reverse-sign single tick
/// arriving within `< 8 ms` of the prior detent is suppressed as contact bounce.
pub const DEFAULT_ROTARY_BOUNCE_GUARD_MS: u64 = 8;
/// Maximum unit detent steps emitted from a single batched VIP rotary frame (Issue #12).
/// Aligned with `vip::VIP_MAX_ROTARY_STEPS_PER_FRAME` (`16`) so fast spins never clip steps.
pub const MAX_ROTARY_BURST_STEPS: usize = 16;
/// Apple CarPlay HID Consumer Page (`0x0C`) usage IDs.
pub const HID_CONSUMER_AC_HOME: u16 = 0x0223;
pub const HID_CONSUMER_AC_BACK: u16 = 0x0224;

/// Split a batched VIP rotary delta (`data=[02]`/`[03]`) into sequential unit `±1` detents
/// (capped at [`MAX_ROTARY_BURST_STEPS`]) so CarPlay/native UI highlights every item sequentially.
pub fn split_rotary_detents(delta: i32) -> impl Iterator<Item = i32> {
    let step = delta.signum();
    let count = (delta.unsigned_abs() as usize).min(MAX_ROTARY_BURST_STEPS);
    core::iter::repeat_n(step, if step == 0 { 0 } else { count })
}

/// Current active projection, resource ownership, and safety context for smart key routing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HardKeyContext {
    pub in_carplay: bool,
    pub carplay_connected: bool,
    pub main_audio_owner: ResourceOwner,
    pub turn_by_turn_owner: ResourceOwner,
    pub phone_call_active: bool,
    pub siri_active: bool,
}

/// High-level semantic actions emitted by `SmartHardKeyDecoder`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardKeyAction {
    /// Send Apple CarPlay HID Consumer `AC Home` (`0x0C / 0x0223`: toggle App Grid <-> Dashboard).
    CarPlayHidHome,
    /// Send Apple CarPlay HID Consumer `AC Back` (`0x0C / 0x0224`).
    CarPlayHidBack,
    /// Focus CarPlay Maps (`requestUI` navigation).
    CarPlayRequestUiMaps,
    /// Focus CarPlay Now Playing (`requestUI` media).
    CarPlayRequestUiNowPlaying,
    /// Enter CarPlay projection screen (when connected).
    EnterCarPlay,
    /// Smoothly exit CarPlay projection back to Greenlight Native Home.
    ExitCarPlayToHome,
    /// Single-press instant toggle between CarPlay and Greenlight Home (`Favorites ★`).
    ToggleCarPlayNative,
    /// Navigate to Greenlight Native Home.
    GoNativeHome,
    /// Navigate to Greenlight Native Navigation (OSM).
    GoNativeNav,
    /// Navigate to Greenlight Native Entertainment (FM / USB).
    GoNativeMusic,
    /// Open Greenlight Native Favorites / Presets view.
    OpenNativeFavorites,
    /// Pop native Settings focus or return to Home.
    NativeBack,
    /// Invoke Siri (when CarPlay is connected) or native voice assistant.
    ActivateVoiceAssistant { carplay_siri: bool },
    /// Answer incoming/active phone call.
    PhoneAnswer,
    /// Hang up / reject phone call.
    PhoneHangup,
    /// Signed volume adjustment (`+1` / `-1` or rotary steps).
    VolumeStep(i32),
    /// Music-only Mute toggle (never mutes Nav/Phone prompts).
    ToggleMusicMute,
    /// Next audio track / FM preset.
    TrackNext,
    /// Previous audio track / FM preset.
    TrackPrev,
    /// Forward raw Commander D-pad / push button edge.
    CommanderKey { key: CarKey, pressed: bool },
    /// Forward Commander rotary detent delta.
    CommanderRotate(i32),
    /// Pin a manual flight-recorder incident bookmark (`>= 1500 ms` hold).
    BookmarkIncident { source: CarKey },
    /// Unconditional FMVSS 111 Reverse preemption cut (`GPIO43` takes priority over VehicleBus).
    ReversePreempt {
        engaged: bool,
        source: ReverseSource,
    },
}

/// Testable hardware abstraction for Mazda's direct SoC Reverse sense (`GPIO43` / `DI_VIP_SHIFTR`).
pub trait ReverseGpioSource: Send {
    fn read_reverse_engaged(&mut self) -> Result<bool, HalError>;
}

/// Deterministic mock for `GPIO43` (`DI_VIP_SHIFTR`) in unit tests and simulator.
#[derive(Debug, Default, Clone)]
pub struct MockReverseGpio {
    pub engaged: bool,
}

impl ReverseGpioSource for MockReverseGpio {
    fn read_reverse_engaged(&mut self) -> Result<bool, HalError> {
        Ok(self.engaged)
    }
}

/// Parse raw bytes read from `/sys/class/gpio/gpio<N>/value`, failing closed on empty or
/// non-`'0'`/`'1'` data so an I/O glitch can never silently masquerade as "not in Reverse" (P1-1).
pub fn parse_sysfs_gpio_level(raw: &[u8]) -> Result<bool, HalError> {
    match raw.first().copied() {
        Some(b'1') => Ok(true),
        Some(b'0') => Ok(false),
        _ => Err(HalError(format!(
            "invalid sysfs gpio value bytes ({} bytes): {:?}",
            raw.len(),
            raw
        ))),
    }
}

/// Real Linux sysfs reader for Mazda Gen-1 `GPIO43` (`GPIO2_IO11` / `DI_VIP_SHIFTR`).
///
/// Holds an open file descriptor to `/sys/class/gpio/gpio<N>/value` so polling uses
/// `seek(0) + read` on a stack buffer with zero heap allocations and zero open/close churn.
///
/// **Verified Polarity (5-Way Double-Inversion Proof):**
/// - Raw hardware pin in live stock `/tmp/dbg/gpio` at idle (not in Reverse): `gpio-43 in lo` (`0`).
/// - Stock 3.0.35 sysfs `/sys/devices/virtual/gpio/Reverse/value` at idle: `'1'` (inverted by
///   kernel `active_low = 1`).
/// - All three stock Reverse consumers independently invert back:
///   `/jci/lvds/lvds_service::lvds_reverse_thread @ 0x137f0..0x1382c`,
///   `/jci/system/svcjciblmsystem.so::system_hsrm_ReverseGearPoller @ 0xf8590..0xf8750`, and
///   `/usr/bin/v4lcapture::CV4LPortPinListener::process @ 0x1feec` (`eor r0, r0, #1`) all treat
///   `'0'` as Reverse ON and `'1'` as Reverse OFF.
/// - Therefore, on raw Mainline Linux 7 `/sys/class/gpio/gpio43/value` (`active_low = 0`), the
///   double inversion cancels and **`GPIO43` is active-HIGH (`1` = Reverse ON, `0` = Normal)**.
#[cfg(target_os = "linux")]
pub struct LinuxReverseGpio {
    gpio: u32,
    active_high: bool,
    value_file: std::fs::File,
}

#[cfg(target_os = "linux")]
impl LinuxReverseGpio {
    /// Open `HW_REVERSE_GPIO` (`GPIO43`) with verified raw Mainline Linux polarity (`active_high = true`).
    pub fn open_default() -> Result<Self, HalError> {
        Self::open(HW_REVERSE_GPIO, true)
    }

    pub fn open(gpio: u32, active_high: bool) -> Result<Self, HalError> {
        use std::io::ErrorKind;
        use std::path::Path;

        let value_path = format!("/sys/class/gpio/gpio{gpio}/value");
        if !Path::new(&value_path).exists()
            && let Err(e) = std::fs::write("/sys/class/gpio/export", format!("{gpio}\n"))
            && e.kind() != ErrorKind::ResourceBusy
            && !Path::new(&value_path).exists()
        {
            return Err(HalError(format!("export reverse gpio {gpio}: {e}")));
        }
        let dir_path = format!("/sys/class/gpio/gpio{gpio}/direction");
        std::fs::write(&dir_path, "in\n")
            .map_err(|e| HalError(format!("set reverse gpio {gpio} direction=in: {e}")))?;
        // Explicitly enforce active_low=0 so raw active-HIGH polarity is guaranteed even if a
        // prior script/service left the sysfs pin inverted (FMVSS 111 / P1-1).
        let active_low_path = format!("/sys/class/gpio/gpio{gpio}/active_low");
        std::fs::write(&active_low_path, "0\n")
            .map_err(|e| HalError(format!("set reverse gpio {gpio} active_low=0: {e}")))?;
        let value_file = std::fs::File::open(&value_path)
            .map_err(|e| HalError(format!("open reverse gpio {gpio} value: {e}")))?;
        Ok(Self {
            gpio,
            active_high,
            value_file,
        })
    }
}

#[cfg(target_os = "linux")]
impl ReverseGpioSource for LinuxReverseGpio {
    fn read_reverse_engaged(&mut self) -> Result<bool, HalError> {
        use std::io::{Read, Seek, SeekFrom};
        self.value_file
            .seek(SeekFrom::Start(0))
            .map_err(|e| HalError(format!("seek reverse gpio {}: {e}", self.gpio)))?;
        let mut buf = [0u8; 4];
        let n = self
            .value_file
            .read(&mut buf)
            .map_err(|e| HalError(format!("read reverse gpio {}: {e}", self.gpio)))?;
        let high = parse_sysfs_gpio_level(&buf[..n])?;
        Ok(if self.active_high { high } else { !high })
    }
}

#[derive(Debug, Clone, Copy)]
struct PendingHold {
    pressed_at_ms: u64,
    long_fired: bool,
    bookmark_fired: bool,
}

/// Deterministic Commander, SWC & Reverse GPIO43 Hard-Key Decoder.
#[derive(Debug, Clone)]
pub struct SmartHardKeyDecoder {
    mapping_mode: CommanderMappingMode,
    long_press_ms: u64,
    bookmark_hold_ms: u64,
    button_debounce_ms: u64,
    rotary_bounce_guard_ms: u64,
    ctx: HardKeyContext,
    reverse_gpio_engaged: bool,
    reverse_bus_engaged: bool,
    // Independent per-key hold slots prevent overlapping Home/Favorites/SwcMute presses from
    // clobbering each other and preserve SwcMute across Reverse ticks (P0-6).
    home_hold: Option<PendingHold>,
    favorites_hold: Option<PendingHold>,
    mute_hold: Option<PendingHold>,
    held_commander_keys: Vec<CarKey>,
    last_button_press: Option<(CarKey, u64)>,
    last_rotary_tick: Option<(i32, u64)>,
}

impl Default for SmartHardKeyDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl SmartHardKeyDecoder {
    pub fn new() -> Self {
        Self::with_mode(CommanderMappingMode::StockMazda)
    }

    pub fn with_mode(mapping_mode: CommanderMappingMode) -> Self {
        Self {
            mapping_mode,
            long_press_ms: DEFAULT_LONG_PRESS_MS,
            bookmark_hold_ms: DEFAULT_BOOKMARK_HOLD_MS,
            button_debounce_ms: DEFAULT_BUTTON_DEBOUNCE_MS,
            rotary_bounce_guard_ms: DEFAULT_ROTARY_BOUNCE_GUARD_MS,
            ctx: HardKeyContext::default(),
            reverse_gpio_engaged: false,
            reverse_bus_engaged: false,
            home_hold: None,
            favorites_hold: None,
            mute_hold: None,
            held_commander_keys: Vec::with_capacity(6),
            last_button_press: None,
            last_rotary_tick: None,
        }
    }

    pub fn mapping_mode(&self) -> CommanderMappingMode {
        self.mapping_mode
    }

    pub fn set_mapping_mode(&mut self, mode: CommanderMappingMode) {
        self.mapping_mode = mode;
    }

    pub fn context(&self) -> HardKeyContext {
        self.ctx
    }

    pub fn set_context(&mut self, ctx: HardKeyContext) {
        self.ctx = ctx;
    }

    /// Update routing context and release any held Commander keys if `in_carplay` or
    /// `carplay_connected` changed (prevents stuck D-pad/Push across view transitions, Issue #12).
    pub fn set_context_and_drain_held(&mut self, ctx: HardKeyContext) -> Vec<HardKeyAction> {
        let view_changed = self.ctx.in_carplay != ctx.in_carplay
            || self.ctx.carplay_connected != ctx.carplay_connected;
        self.ctx = ctx;
        if view_changed {
            self.home_hold = None;
            self.favorites_hold = None;
            self.release_all_held_commander_keys()
        } else {
            Vec::new()
        }
    }

    /// Currently held Commander D-pad / Push keys tracked by this decoder.
    pub fn held_commander_keys(&self) -> &[CarKey] {
        &self.held_commander_keys
    }

    /// Synthesize clean `pressed: false` actions for every held Commander key (call on Reverse
    /// preemption, CarPlay disconnect, or view switch so HID state never sticks).
    pub fn release_all_held_commander_keys(&mut self) -> Vec<HardKeyAction> {
        self.held_commander_keys
            .drain(..)
            .map(|key| HardKeyAction::CommanderKey {
                key,
                pressed: false,
            })
            .collect()
    }

    pub fn is_reverse_active(&self) -> bool {
        self.reverse_gpio_engaged || self.reverse_bus_engaged
    }

    /// Hardware Reverse `GPIO43` (`DI_VIP_SHIFTR`) edge — highest FMVSS 111 priority!
    ///
    /// Cancels UI navigation button hold timers (`Home`/`Favorites`) when Reverse engages while
    /// preserving `SwcMute` holds and leaving `held_commander_keys` intact for explicit drain via
    /// [`Self::release_all_held_commander_keys`] (or use [`Self::on_reverse_gpio_actions`] to emit
    /// synthesized releases and `ReversePreempt` atomically, P1-1).
    pub fn on_reverse_gpio(&mut self, engaged: bool) -> Option<HardKeyAction> {
        let was_active = self.is_reverse_active();
        let changed = self.reverse_gpio_engaged != engaged;
        self.reverse_gpio_engaged = engaged;
        if engaged {
            self.home_hold = None;
            self.favorites_hold = None;
        }
        let now_active = self.is_reverse_active();
        if changed && (engaged || was_active != now_active) {
            Some(HardKeyAction::ReversePreempt {
                engaged: now_active,
                source: ReverseSource::Gpio,
            })
        } else {
            None
        }
    }

    /// Atomic GPIO43 Reverse transition helper: when Reverse engages, emits synthesized
    /// `pressed: false` releases for all currently held Commander keys BEFORE `ReversePreempt`
    /// so CarPlay HID state can never stick (P1-1).
    pub fn on_reverse_gpio_actions(&mut self, engaged: bool) -> Vec<HardKeyAction> {
        let mut actions = if engaged {
            self.release_all_held_commander_keys()
        } else {
            Vec::new()
        };
        if let Some(preempt) = self.on_reverse_gpio(engaged) {
            actions.push(preempt);
        }
        actions
    }

    /// Vehicle-bus Reverse update (`MSG_GPIO_STATUS` / `MSG_REVERSE_LAMP`).
    /// Never overrides an active hardware `GPIO43` assertion.
    pub fn on_reverse_bus(&mut self, engaged: bool) -> Option<HardKeyAction> {
        let was_active = self.is_reverse_active();
        self.reverse_bus_engaged = engaged;
        if engaged {
            self.home_hold = None;
            self.favorites_hold = None;
        }
        let now_active = self.is_reverse_active();
        if was_active != now_active {
            Some(HardKeyAction::ReversePreempt {
                engaged: now_active,
                source: ReverseSource::VehicleBus,
            })
        } else {
            None
        }
    }

    /// Atomic VehicleBus Reverse transition helper emitting held Commander releases before preempt.
    pub fn on_reverse_bus_actions(&mut self, engaged: bool) -> Vec<HardKeyAction> {
        let mut actions = if engaged {
            self.release_all_held_commander_keys()
        } else {
            Vec::new()
        };
        if let Some(preempt) = self.on_reverse_bus(engaged) {
            actions.push(preempt);
        }
        actions
    }

    /// Poll a `ReverseGpioSource` (`GPIO43`) and emit an instant-cut `CarEvent` + `HardKeyAction`
    /// whenever the pin changes.
    pub fn poll_reverse_gpio<G: ReverseGpioSource>(
        &mut self,
        gpio: &mut G,
    ) -> Result<Option<(CarEvent, HardKeyAction)>, HalError> {
        let engaged = gpio.read_reverse_engaged()?;
        if let Some(action) = self.on_reverse_gpio(engaged) {
            let ev = CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: self.is_reverse_active(),
                source: ReverseSource::Gpio,
            });
            return Ok(Some((ev, action)));
        }
        Ok(None)
    }

    /// Advance hold timers (`600 ms` long-press Home, `1500 ms` incident bookmark).
    /// Fires actions immediately once a hold crosses threshold without waiting for release.
    pub fn tick(&mut self, now_ms: u64) -> Vec<HardKeyAction> {
        let mut actions = Vec::new();
        if self.is_reverse_active() {
            // Clear UI-switching holds during Reverse, but preserve `mute_hold` so releasing
            // `SwcMute` still toggles Music mute cleanly (P0-6)!
            self.home_hold = None;
            self.favorites_hold = None;
            return actions;
        }

        if let Some(mut hold) = self.home_hold {
            if !hold.long_fired && now_ms.saturating_sub(hold.pressed_at_ms) >= self.long_press_ms {
                hold.long_fired = true;
                actions.push(self.resolve_home_long());
            }
            self.home_hold = Some(hold);
        }
        if let Some(mut hold) = self.favorites_hold {
            if !hold.bookmark_fired
                && now_ms.saturating_sub(hold.pressed_at_ms) >= self.bookmark_hold_ms
            {
                hold.bookmark_fired = true;
                actions.push(HardKeyAction::BookmarkIncident {
                    source: CarKey::Favorites,
                });
            }
            self.favorites_hold = Some(hold);
        }
        if let Some(mut hold) = self.mute_hold {
            if !hold.bookmark_fired
                && now_ms.saturating_sub(hold.pressed_at_ms) >= self.bookmark_hold_ms
            {
                hold.bookmark_fired = true;
                actions.push(HardKeyAction::BookmarkIncident {
                    source: CarKey::SwcMute,
                });
            }
            self.mute_hold = Some(hold);
        }
        actions
    }

    /// Process a standardized HAL `InputEvent` at deterministic monotonic `now_ms`.
    pub fn on_input(&mut self, event: &InputEvent, now_ms: u64) -> Vec<HardKeyAction> {
        let mut actions = Vec::new();
        match *event {
            InputEvent::Rotary {
                id: RotaryId::Volume,
                delta,
            } => {
                if delta != 0 {
                    actions.push(HardKeyAction::VolumeStep(delta));
                }
            }
            InputEvent::Rotary {
                id: RotaryId::Commander,
                delta,
            } => {
                if !self.is_reverse_active() && delta != 0 {
                    let dir = delta.signum();
                    // Suppress impossible single-tick opposite-direction quadrature contact bounce
                    // within `< rotary_bounce_guard_ms` (8 ms); NEVER throttle same-direction spins!
                    let is_quadrature_bounce = delta.abs() == 1
                        && self.last_rotary_tick.is_some_and(|(prev_dir, prev_ms)| {
                            prev_dir == -dir
                                && now_ms.saturating_sub(prev_ms) < self.rotary_bounce_guard_ms
                        });
                    if !is_quadrature_bounce {
                        self.last_rotary_tick = Some((dir, now_ms));
                        for unit in split_rotary_detents(delta) {
                            actions.push(HardKeyAction::CommanderRotate(unit));
                        }
                    }
                }
            }
            InputEvent::Button { key, pressed } => {
                self.handle_button(key, pressed, now_ms, &mut actions);
            }
            InputEvent::Touch { .. } => {}
        }
        actions
    }

    fn handle_button(
        &mut self,
        key: CarKey,
        pressed: bool,
        now_ms: u64,
        out: &mut Vec<HardKeyAction>,
    ) {
        // Safety-always keys permitted even while Reverse camera is active:
        match key {
            CarKey::SwcVolumeUp => {
                if pressed {
                    out.push(HardKeyAction::VolumeStep(1));
                }
                return;
            }
            CarKey::SwcVolumeDown => {
                if pressed {
                    out.push(HardKeyAction::VolumeStep(-1));
                }
                return;
            }
            CarKey::SwcCallHangup => {
                if pressed {
                    out.push(HardKeyAction::PhoneHangup);
                }
                return;
            }
            CarKey::SwcMute => {
                self.handle_mute_button(pressed, now_ms, out);
                return;
            }
            _ => {}
        }

        // FMVSS 111: While Reverse is engaged, suppress all screen-switching / UI nav presses!
        // Still allow releasing any already-held Commander key so HID state never sticks (P1-1).
        if self.is_reverse_active() {
            if !pressed
                && let Some(pos) = self.held_commander_keys.iter().position(|&k| k == key)
            {
                self.held_commander_keys.remove(pos);
                out.push(HardKeyAction::CommanderKey {
                    key,
                    pressed: false,
                });
            }
            return;
        }

        match key {
            CarKey::Home => {
                if pressed {
                    self.home_hold = Some(PendingHold {
                        pressed_at_ms: now_ms,
                        long_fired: false,
                        bookmark_fired: false,
                    });
                } else if let Some(hold) = self.home_hold.take()
                    && !hold.long_fired
                {
                    let elapsed = now_ms.saturating_sub(hold.pressed_at_ms);
                    if elapsed >= self.long_press_ms {
                        out.push(self.resolve_home_long());
                    } else {
                        out.push(self.resolve_home_short());
                    }
                }
            }
            CarKey::Favorites => {
                if pressed {
                    self.favorites_hold = Some(PendingHold {
                        pressed_at_ms: now_ms,
                        long_fired: false,
                        bookmark_fired: false,
                    });
                } else if let Some(hold) = self.favorites_hold.take()
                    && !hold.bookmark_fired
                {
                    let elapsed = now_ms.saturating_sub(hold.pressed_at_ms);
                    if elapsed >= self.bookmark_hold_ms {
                        out.push(HardKeyAction::BookmarkIncident {
                            source: CarKey::Favorites,
                        });
                    } else {
                        out.push(self.resolve_favorites_short());
                    }
                }
            }
            CarKey::Nav => {
                if pressed {
                    out.push(self.resolve_nav_press());
                }
            }
            CarKey::Music => {
                if pressed {
                    out.push(self.resolve_music_press());
                }
            }
            CarKey::Back => {
                if pressed {
                    if self.ctx.in_carplay {
                        out.push(HardKeyAction::CarPlayHidBack);
                    } else {
                        out.push(HardKeyAction::NativeBack);
                    }
                }
            }
            CarKey::SwcVoice => {
                if pressed {
                    out.push(HardKeyAction::ActivateVoiceAssistant {
                        carplay_siri: self.ctx.carplay_connected,
                    });
                }
            }
            CarKey::SwcCallAnswer => {
                if pressed {
                    out.push(HardKeyAction::PhoneAnswer);
                }
            }
            CarKey::SwcTrackNext => {
                if pressed {
                    out.push(HardKeyAction::TrackNext);
                }
            }
            CarKey::SwcTrackPrev => {
                if pressed {
                    out.push(HardKeyAction::TrackPrev);
                }
            }
            CarKey::CommanderPush
            | CarKey::CommanderUp
            | CarKey::CommanderDown
            | CarKey::CommanderLeft
            | CarKey::CommanderRight => {
                if pressed {
                    // 40 ms same-key hardware debounce prevents mechanical button-up bounce
                    if let Some((prev_k, prev_ms)) = self.last_button_press
                        && prev_k == key
                        && now_ms.saturating_sub(prev_ms) < self.button_debounce_ms
                    {
                        return;
                    }
                    self.last_button_press = Some((key, now_ms));
                    if !self.held_commander_keys.contains(&key) {
                        self.held_commander_keys.push(key);
                        out.push(HardKeyAction::CommanderKey { key, pressed: true });
                    }
                } else if let Some(pos) = self.held_commander_keys.iter().position(|&k| k == key) {
                    self.held_commander_keys.remove(pos);
                    out.push(HardKeyAction::CommanderKey {
                        key,
                        pressed: false,
                    });
                }
            }
            CarKey::SwcVolumeUp
            | CarKey::SwcVolumeDown
            | CarKey::SwcMute
            | CarKey::SwcCallHangup => {}
        }
    }

    fn handle_mute_button(&mut self, pressed: bool, now_ms: u64, out: &mut Vec<HardKeyAction>) {
        if pressed {
            self.mute_hold = Some(PendingHold {
                pressed_at_ms: now_ms,
                long_fired: false,
                bookmark_fired: false,
            });
        } else if let Some(hold) = self.mute_hold.take()
            && !hold.bookmark_fired
        {
            let elapsed = now_ms.saturating_sub(hold.pressed_at_ms);
            if elapsed >= self.bookmark_hold_ms && !self.is_reverse_active() {
                out.push(HardKeyAction::BookmarkIncident {
                    source: CarKey::SwcMute,
                });
            } else {
                out.push(HardKeyAction::ToggleMusicMute);
            }
        }
    }

    fn resolve_home_short(&self) -> HardKeyAction {
        if self.ctx.in_carplay {
            match self.mapping_mode {
                CommanderMappingMode::StockMazda | CommanderMappingMode::FavoritesToggle => {
                    HardKeyAction::CarPlayHidHome
                }
                CommanderMappingMode::ShortGreenlight => HardKeyAction::ExitCarPlayToHome,
            }
        } else {
            HardKeyAction::GoNativeHome
        }
    }

    fn resolve_home_long(&self) -> HardKeyAction {
        if self.ctx.in_carplay {
            match self.mapping_mode {
                CommanderMappingMode::StockMazda | CommanderMappingMode::FavoritesToggle => {
                    HardKeyAction::ExitCarPlayToHome
                }
                CommanderMappingMode::ShortGreenlight => HardKeyAction::CarPlayHidHome,
            }
        } else if self.ctx.carplay_connected {
            HardKeyAction::EnterCarPlay
        } else {
            HardKeyAction::GoNativeHome
        }
    }

    fn resolve_favorites_short(&self) -> HardKeyAction {
        match self.mapping_mode {
            CommanderMappingMode::StockMazda | CommanderMappingMode::FavoritesToggle => {
                if self.ctx.carplay_connected || self.ctx.in_carplay {
                    HardKeyAction::ToggleCarPlayNative
                } else {
                    HardKeyAction::OpenNativeFavorites
                }
            }
            CommanderMappingMode::ShortGreenlight => HardKeyAction::OpenNativeFavorites,
        }
    }

    fn resolve_music_press(&self) -> HardKeyAction {
        if self.ctx.in_carplay {
            match self.ctx.main_audio_owner {
                ResourceOwner::Native => HardKeyAction::GoNativeMusic,
                ResourceOwner::CarPlay => HardKeyAction::CarPlayRequestUiNowPlaying,
            }
        } else if self.ctx.main_audio_owner == ResourceOwner::CarPlay && self.ctx.carplay_connected
        {
            HardKeyAction::CarPlayRequestUiNowPlaying
        } else {
            HardKeyAction::GoNativeMusic
        }
    }

    fn resolve_nav_press(&self) -> HardKeyAction {
        if self.ctx.in_carplay {
            match self.ctx.turn_by_turn_owner {
                ResourceOwner::Native => HardKeyAction::GoNativeNav,
                ResourceOwner::CarPlay => HardKeyAction::CarPlayRequestUiMaps,
            }
        } else if self.ctx.turn_by_turn_owner == ResourceOwner::CarPlay
            && self.ctx.carplay_connected
        {
            HardKeyAction::CarPlayRequestUiMaps
        } else {
            HardKeyAction::GoNativeNav
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn press(key: CarKey) -> InputEvent {
        InputEvent::Button { key, pressed: true }
    }
    fn release(key: CarKey) -> InputEvent {
        InputEvent::Button {
            key,
            pressed: false,
        }
    }

    #[test]
    fn stock_mazda_home_short_vs_600ms_long_and_favorites_toggle() {
        let mut dec = SmartHardKeyDecoder::with_mode(CommanderMappingMode::StockMazda);
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            ..Default::default()
        });

        // Short Home (<600 ms) inside CarPlay -> CarPlay HID AC Home (0x0223)
        assert!(dec.on_input(&press(CarKey::Home), 1000).is_empty());
        assert_eq!(
            dec.on_input(&release(CarKey::Home), 1250),
            vec![HardKeyAction::CarPlayHidHome]
        );

        // Long Home (>=600 ms) fires cleanly on tick without waiting for release!
        assert!(dec.on_input(&press(CarKey::Home), 2000).is_empty());
        assert!(dec.tick(2599).is_empty());
        assert_eq!(dec.tick(2600), vec![HardKeyAction::ExitCarPlayToHome]);
        // Subsequent release must NOT emit duplicate short press!
        assert!(dec.on_input(&release(CarKey::Home), 2750).is_empty());

        // Outside CarPlay, Long Home enters CarPlay when connected
        dec.set_context(HardKeyContext {
            in_carplay: false,
            carplay_connected: true,
            ..Default::default()
        });
        dec.on_input(&press(CarKey::Home), 3000);
        assert_eq!(dec.tick(3600), vec![HardKeyAction::EnterCarPlay]);
        assert!(dec.on_input(&release(CarKey::Home), 3700).is_empty());

        // Favorites short press -> 1-press instant CarPlay <-> Native toggle
        dec.on_input(&press(CarKey::Favorites), 4000);
        assert_eq!(
            dec.on_input(&release(CarKey::Favorites), 4150),
            vec![HardKeyAction::ToggleCarPlayNative]
        );

        // Favorites 1500 ms long hold -> flight recorder incident bookmark
        dec.on_input(&press(CarKey::Favorites), 5000);
        assert_eq!(
            dec.tick(6500),
            vec![HardKeyAction::BookmarkIncident {
                source: CarKey::Favorites
            }]
        );
        assert!(dec.on_input(&release(CarKey::Favorites), 6600).is_empty());
    }

    #[test]
    fn short_greenlight_mapping_mode_swaps_home_short_and_long() {
        let mut dec = SmartHardKeyDecoder::with_mode(CommanderMappingMode::ShortGreenlight);
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            ..Default::default()
        });

        dec.on_input(&press(CarKey::Home), 100);
        assert_eq!(
            dec.on_input(&release(CarKey::Home), 250),
            vec![HardKeyAction::ExitCarPlayToHome]
        );

        dec.on_input(&press(CarKey::Home), 1000);
        assert_eq!(dec.tick(1600), vec![HardKeyAction::CarPlayHidHome]);
    }

    #[test]
    fn nav_music_back_and_swc_voice_phone_follow_resource_ownership() {
        let mut dec = SmartHardKeyDecoder::new();
        // Viewing CarPlay Maps while listening to Native FM radio!
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            main_audio_owner: ResourceOwner::Native,
            turn_by_turn_owner: ResourceOwner::CarPlay,
            ..Default::default()
        });

        assert_eq!(
            dec.on_input(&press(CarKey::Music), 100),
            vec![HardKeyAction::GoNativeMusic]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::Nav), 110),
            vec![HardKeyAction::CarPlayRequestUiMaps]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::Back), 120),
            vec![HardKeyAction::CarPlayHidBack]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::SwcVoice), 130),
            vec![HardKeyAction::ActivateVoiceAssistant { carplay_siri: true }]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::SwcCallAnswer), 140),
            vec![HardKeyAction::PhoneAnswer]
        );

        // Outside CarPlay while CarPlay owns Music & Nav -> jump straight into CarPlay apps!
        dec.set_context(HardKeyContext {
            in_carplay: false,
            carplay_connected: true,
            main_audio_owner: ResourceOwner::CarPlay,
            turn_by_turn_owner: ResourceOwner::CarPlay,
            ..Default::default()
        });
        assert_eq!(
            dec.on_input(&press(CarKey::Music), 200),
            vec![HardKeyAction::CarPlayRequestUiNowPlaying]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::Nav), 210),
            vec![HardKeyAction::CarPlayRequestUiMaps]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::Back), 220),
            vec![HardKeyAction::NativeBack]
        );
    }

    #[test]
    fn fmvss111_reverse_gpio43_preempts_navigation_and_overrides_bus() {
        let mut dec = SmartHardKeyDecoder::new();
        let mut gpio = MockReverseGpio { engaged: false };

        // Start holding Home just before shifting into Reverse
        dec.on_input(&press(CarKey::Home), 1000);

        // GPIO43 asserts -> immediate ReversePreempt + cancels pending Home hold!
        gpio.engaged = true;
        let (ev, act) = dec.poll_reverse_gpio(&mut gpio).unwrap().unwrap();
        assert_eq!(
            ev,
            CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio
            })
        );
        assert_eq!(
            act,
            HardKeyAction::ReversePreempt {
                engaged: true,
                source: ReverseSource::Gpio
            }
        );

        // Pending Home hold and UI nav keys must be completely suppressed during Reverse
        assert!(dec.tick(2000).is_empty());
        assert!(dec.on_input(&release(CarKey::Home), 2100).is_empty());
        assert!(dec.on_input(&press(CarKey::Nav), 2200).is_empty());
        assert!(dec.on_input(&press(CarKey::Music), 2250).is_empty());

        // Safety-permitted audio/hangup controls still work while reversing!
        assert_eq!(
            dec.on_input(&press(CarKey::SwcVolumeDown), 2300),
            vec![HardKeyAction::VolumeStep(-1)]
        );
        assert_eq!(
            dec.on_input(&press(CarKey::SwcCallHangup), 2350),
            vec![HardKeyAction::PhoneHangup]
        );

        // Slower VehicleBus reporting Reverse=false MUST NOT drop Reverse while GPIO43 is HIGH!
        assert!(dec.on_reverse_bus(false).is_none());
        assert!(dec.is_reverse_active());

        // GPIO43 clears -> Reverse exits cleanly
        gpio.engaged = false;
        let (_, exit_act) = dec.poll_reverse_gpio(&mut gpio).unwrap().unwrap();
        assert_eq!(
            exit_act,
            HardKeyAction::ReversePreempt {
                engaged: false,
                source: ReverseSource::Gpio
            }
        );
        assert!(!dec.is_reverse_active());
    }

    #[test]
    fn fast_rotary_burst_splits_without_drops_and_filters_quadrature_bounce() {
        let mut dec = SmartHardKeyDecoder::new();
        let rot = |delta: i32| InputEvent::Rotary {
            id: RotaryId::Commander,
            delta,
        };

        // Fast same-direction rotation burst (1 ms apart, batched +3 then +2) -> 5 unit +1 steps, ZERO drops!
        assert_eq!(
            dec.on_input(&rot(3), 1000),
            vec![
                HardKeyAction::CommanderRotate(1),
                HardKeyAction::CommanderRotate(1),
                HardKeyAction::CommanderRotate(1),
            ]
        );
        assert_eq!(
            dec.on_input(&rot(2), 1001),
            vec![
                HardKeyAction::CommanderRotate(1),
                HardKeyAction::CommanderRotate(1),
            ]
        );

        // Single opposite-direction contact bounce 3 ms later (<8 ms guard) -> filtered cleanly!
        assert!(dec.on_input(&rot(-1), 1004).is_empty());

        // Intentional reverse turn 40 ms later -> passes through cleanly!
        assert_eq!(
            dec.on_input(&rot(-1), 1041),
            vec![HardKeyAction::CommanderRotate(-1)]
        );
    }

    #[test]
    fn commander_key_debounce_spurious_release_and_view_switch_drain() {
        let mut dec = SmartHardKeyDecoder::new();
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            ..Default::default()
        });

        // Stray release before press emits nothing
        assert!(dec.on_input(&release(CarKey::CommanderRight), 100).is_empty());

        // Press -> release -> mechanical bounce 15 ms after initial press (<40 ms) is debounced!
        assert_eq!(
            dec.on_input(&press(CarKey::CommanderRight), 200),
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderRight,
                pressed: true
            }]
        );
        assert_eq!(
            dec.on_input(&release(CarKey::CommanderRight), 210),
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderRight,
                pressed: false
            }]
        );
        assert!(dec.on_input(&press(CarKey::CommanderRight), 220).is_empty());

        // Legitimate press after 40 ms passes through and is cleanly drained when leaving CarPlay!
        assert_eq!(
            dec.on_input(&press(CarKey::CommanderPush), 300),
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderPush,
                pressed: true
            }]
        );
        assert_eq!(dec.held_commander_keys(), &[CarKey::CommanderPush]);

        let drained = dec.set_context_and_drain_held(HardKeyContext {
            in_carplay: false,
            carplay_connected: true,
            ..Default::default()
        });
        assert_eq!(
            drained,
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderPush,
                pressed: false
            }]
        );
        assert!(dec.held_commander_keys().is_empty());
    }

    #[test]
    fn p0_6_swc_mute_survives_reverse_ticks_and_concurrent_holds_never_clobber() {
        let mut dec = SmartHardKeyDecoder::new();
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            ..Default::default()
        });

        // 1. Concurrent Home + Favorites press/release must NOT clobber each other!
        assert!(dec.on_input(&press(CarKey::Home), 1_000).is_empty());
        assert!(dec.on_input(&press(CarKey::Favorites), 1_050).is_empty());
        assert_eq!(
            dec.on_input(&release(CarKey::Favorites), 1_150),
            vec![HardKeyAction::ToggleCarPlayNative]
        );
        // Home hold MUST still be intact and fire CarPlayHidHome on release!
        assert_eq!(
            dec.on_input(&release(CarKey::Home), 1_200),
            vec![HardKeyAction::CarPlayHidHome]
        );

        // 2. Pressing SwcMute during Reverse across multiple 60 Hz ticks MUST still emit ToggleMusicMute!
        let _ = dec.on_reverse_gpio(true);
        assert!(dec.on_input(&press(CarKey::SwcMute), 2_000).is_empty());
        assert!(dec.tick(2_016).is_empty());
        assert!(dec.tick(2_032).is_empty());
        assert!(dec.tick(4_000).is_empty()); // Must NOT fire BookmarkIncident in Reverse!
        assert_eq!(
            dec.on_input(&release(CarKey::SwcMute), 4_050),
            vec![HardKeyAction::ToggleMusicMute]
        );
    }

    #[test]
    fn p1_1_reverse_entry_releases_held_commander_keys_without_sticking() {
        let mut dec = SmartHardKeyDecoder::new();
        dec.set_context(HardKeyContext {
            in_carplay: true,
            carplay_connected: true,
            ..Default::default()
        });

        // Path A: Atomic on_reverse_gpio_actions() emits synthesized release BEFORE ReversePreempt!
        dec.on_input(&press(CarKey::CommanderPush), 100);
        assert_eq!(dec.held_commander_keys(), &[CarKey::CommanderPush]);
        let acts = dec.on_reverse_gpio_actions(true);
        assert_eq!(
            acts,
            vec![
                HardKeyAction::CommanderKey {
                    key: CarKey::CommanderPush,
                    pressed: false,
                },
                HardKeyAction::ReversePreempt {
                    engaged: true,
                    source: ReverseSource::Gpio,
                },
            ]
        );
        assert!(dec.held_commander_keys().is_empty());
        let _ = dec.on_reverse_gpio(false);

        // Path B: Legacy on_reverse_gpio(true) + release_all_held_commander_keys() also drains cleanly!
        dec.on_input(&press(CarKey::CommanderUp), 300);
        assert!(dec.on_reverse_gpio(true).is_some());
        assert_eq!(
            dec.release_all_held_commander_keys(),
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderUp,
                pressed: false,
            }]
        );
        let _ = dec.on_reverse_gpio(false);

        // Path C: Even if caller didn't drain, physical release during Reverse still clears key!
        dec.on_input(&press(CarKey::CommanderLeft), 500);
        let _ = dec.on_reverse_gpio(true);
        assert_eq!(
            dec.on_input(&release(CarKey::CommanderLeft), 550),
            vec![HardKeyAction::CommanderKey {
                key: CarKey::CommanderLeft,
                pressed: false,
            }]
        );
    }

    #[test]
    fn p1_1_parse_sysfs_gpio_level_fails_closed_on_empty_or_corrupt_reads() {
        assert!(parse_sysfs_gpio_level(b"1\n").unwrap());
        assert!(!parse_sysfs_gpio_level(b"0\n").unwrap());
        assert!(parse_sysfs_gpio_level(b"1").unwrap());
        assert!(!parse_sysfs_gpio_level(b"0").unwrap());
        assert!(parse_sysfs_gpio_level(b"").is_err());
        assert!(parse_sysfs_gpio_level(b"\n").is_err());
        assert!(parse_sysfs_gpio_level(b"x\n").is_err());
        assert!(parse_sysfs_gpio_level(b" 1\n").is_err());
    }
}
