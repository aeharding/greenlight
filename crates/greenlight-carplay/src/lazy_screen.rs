// SPDX-License-Identifier: GPL-3.0-or-later
//! Configurable Lazy `Take Screen` Idle Timeout & Post-IDR Reveal Gate (`aeharding/greenlight#61`).
//!
//! Pure, deterministic, zero-allocation state machine governing:
//! 1. **Disabled default (`GREENLIGHT_LAZY_TAKE_SCREEN_SECS = 0`):** preserves legacy immediate
//!    `ChangeModes { screen: Take(Accessory) }` on host-initiated away switches (while Mazda OEM
//!    Return icon taps stay hot via `cprxd`'s `CPRX_OEM_RETURN_TAKE_SCREEN=0` policy).
//! 2. **Lazy `Take Screen` (`1..=3600` seconds):** keeps Screen TCP hot for short host-initiated
//!    native visits (`< N s`: Settings/FM/Home/Maps/Vehicle) so returning to CarPlay stays instant
//!    (`< 16 ms`), and emits `ChangeModes { screen: Take(Accessory) }` only once the driver remains
//!    continuously away from CarPlay (while awake and NEVER during Reverse) for at least the
//!    configured idle threshold, allowing iOS to pause H.264 screen encoding.
//! 3. **Post-IDR Reveal Gating:** when returning to CarPlay after `Take(Accessory)`, emits
//!    `Take(Controller)` + `RequestKeyframe` and holds the reveal smoothly until the first fresh
//!    decoded CarPlay video frame arrives (`frame_gen > baseline_frame_gen`), bounded by a
//!    fail-safe timeout (`1_500 ms` default) so delayed/dropped IDRs can never permanently wedge
//!    CarPlay entry. FMVSS 111 Reverse always preempts immediately (`0 ms`).

/// Environment variable configuring the lazy `Take Screen` idle threshold in seconds (`0` = off).
pub const LAZY_TAKE_SCREEN_ENV_VAR: &str = "GREENLIGHT_LAZY_TAKE_SCREEN_SECS";

/// Maximum valid lazy `Take Screen` idle timeout (`3600 s` = 1 hour).
pub const MAX_LAZY_TAKE_SCREEN_SECS: u64 = 3_600;

/// Default fail-safe upper bound (`ms`) for post-IDR reveal gating after reclaiming CarPlay screen
/// from `Take(Accessory)` so a delayed or dropped IDR can never permanently wedge entry.
pub const DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS: u64 = 1_500;

/// Parse `GREENLIGHT_LAZY_TAKE_SCREEN_SECS` strictly (`0` disabled, `1..=3600` enabled).
///
/// Empty/unset values resolve to `Ok(0)`. Any negative, non-numeric, or out-of-range (`> 3600`)
/// value returns `Err(...)` so callers can emit a fail-loud warning before falling back to `0`.
pub fn parse_lazy_take_screen_secs(raw: Option<&str>) -> Result<u64, String> {
    let Some(s) = raw.map(str::trim).filter(|s| !s.is_empty()) else {
        return Ok(0);
    };
    let parsed: u64 = s
        .parse()
        .map_err(|_| format!("expected integer in 0..={MAX_LAZY_TAKE_SCREEN_SECS}, got '{s}'"))?;
    if parsed > MAX_LAZY_TAKE_SCREEN_SECS {
        return Err(format!(
            "value {parsed} exceeds maximum {MAX_LAZY_TAKE_SCREEN_SECS} seconds"
        ));
    }
    Ok(parsed)
}

/// Configuration for [`LazyTakeScreenMachine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LazyTakeScreenConfig {
    /// Continuous away-from-CarPlay threshold in seconds (`0` = disabled, `1..=3600` = enabled).
    pub idle_timeout_secs: u64,
    /// Fail-safe upper bound (`ms`) while waiting for the first fresh decoded CarPlay frame after
    /// reclaiming screen ownership from `Take(Accessory)`.
    pub post_idr_reveal_timeout_ms: u64,
}

impl Default for LazyTakeScreenConfig {
    fn default() -> Self {
        Self {
            idle_timeout_secs: 0,
            post_idr_reveal_timeout_ms: DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS,
        }
    }
}

impl LazyTakeScreenConfig {
    pub const fn disabled() -> Self {
        Self {
            idle_timeout_secs: 0,
            post_idr_reveal_timeout_ms: DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS,
        }
    }

    pub const fn with_idle_secs(idle_timeout_secs: u64) -> Self {
        let clamped = if idle_timeout_secs > MAX_LAZY_TAKE_SCREEN_SECS {
            MAX_LAZY_TAKE_SCREEN_SECS
        } else {
            idle_timeout_secs
        };
        Self {
            idle_timeout_secs: clamped,
            post_idr_reveal_timeout_ms: DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS,
        }
    }

    #[inline]
    pub const fn is_enabled(&self) -> bool {
        self.idle_timeout_secs > 0
    }
}

/// Current phase of [`LazyTakeScreenMachine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LazyTakeScreenPhase {
    /// Idle timer inactive (in CarPlay, disconnected, or lazy `Take Screen` disabled).
    Hot,
    /// Driver is away from CarPlay on a native screen while Screen TCP remains hot; counting
    /// continuous idle time since `since_ms`.
    AwayCounting { since_ms: u64 },
    /// Idle threshold elapsed and `ChangeModes { screen: Take(Accessory) }` has been emitted so
    /// iOS can pause H.264 screen encoding.
    ScreenTakenByAccessory,
    /// Returning to CarPlay after `ScreenTakenByAccessory`: `Take(Controller)` + `RequestKeyframe`
    /// have been emitted and the reveal transition is held until `frame_gen > baseline_frame_gen`
    /// or `deadline_ms` elapses.
    AwaitingPostIdrReveal {
        started_ms: u64,
        deadline_ms: u64,
        baseline_frame_gen: u64,
    },
}

/// Action returned by [`LazyTakeScreenMachine::tick`].
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LazyTakeTickAction {
    None,
    EmitTakeAccessory { idle_ms: u64, threshold_secs: u64 },
    RevealFailSafeTimeout { waited_ms: u64 },
}

/// Action returned by [`LazyTakeScreenMachine::on_reclaim_carplay`].
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LazyReclaimAction {
    /// Screen TCP stayed hot — transition to CarPlay immediately (`< 16 ms`).
    ImmediateHot,
    /// Screen was taken by Accessory — hold CarPlay reveal until a fresh decoded frame arrives
    /// (`frame_gen > baseline_frame_gen`) or `timeout_ms` elapses.
    WaitForFreshIdr {
        baseline_frame_gen: u64,
        timeout_ms: u64,
    },
}

/// Action returned by [`LazyTakeScreenMachine::on_fresh_video_frame`].
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PostIdrFrameAction {
    None,
    RevealFreshFrame { waited_ms: u64, frame_gen: u64 },
}

/// Pure, zero-allocation state machine for lazy `Take Screen` and post-IDR reveal gating.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LazyTakeScreenMachine {
    cfg: LazyTakeScreenConfig,
    phase: LazyTakeScreenPhase,
}

impl LazyTakeScreenMachine {
    pub const fn new(cfg: LazyTakeScreenConfig) -> Self {
        Self {
            cfg,
            phase: LazyTakeScreenPhase::Hot,
        }
    }

    #[inline]
    pub const fn config(&self) -> LazyTakeScreenConfig {
        self.cfg
    }

    #[inline]
    pub const fn is_enabled(&self) -> bool {
        self.cfg.is_enabled()
    }

    #[inline]
    pub const fn phase(&self) -> LazyTakeScreenPhase {
        self.phase
    }

    #[inline]
    pub const fn is_screen_taken_by_accessory(&self) -> bool {
        matches!(self.phase, LazyTakeScreenPhase::ScreenTakenByAccessory)
    }

    #[inline]
    pub const fn is_awaiting_post_idr_reveal(&self) -> bool {
        matches!(
            self.phase,
            LazyTakeScreenPhase::AwaitingPostIdrReveal { .. }
        )
    }

    /// Reset all lazy-take & post-IDR reveal state on CarPlay disconnect, reconnect, reclaim, or
    /// IPC drop.
    pub fn reset(&mut self) {
        self.phase = LazyTakeScreenPhase::Hot;
    }

    /// Record that iOS already holds permanent `Entity::Accessory` screen ownership while on a
    /// native screen (for example, when a transient `BorrowedByController` Phone Call / Siri
    /// Unborrows back to native UI while `screen_permanent_owner == Entity::Accessory`).
    pub fn mark_screen_taken_by_accessory(&mut self) {
        if self.cfg.is_enabled() {
            self.phase = LazyTakeScreenPhase::ScreenTakenByAccessory;
        } else {
            self.phase = LazyTakeScreenPhase::Hot;
        }
    }

    /// FMVSS 111 Reverse preemption (`0 ms`):
    /// - Never counts Reverse time toward the lazy `Take Screen` idle threshold.
    /// - Immediately clears any in-flight post-IDR reveal gate (never delays Reverse!).
    /// - Preserves `ScreenTakenByAccessory` if iOS had already released screen ownership before
    ///   Reverse engaged.
    pub fn on_reverse_engaged(&mut self) {
        match self.phase {
            LazyTakeScreenPhase::AwayCounting { .. }
            | LazyTakeScreenPhase::AwaitingPostIdrReveal { .. } => {
                self.phase = LazyTakeScreenPhase::Hot;
            }
            LazyTakeScreenPhase::Hot | LazyTakeScreenPhase::ScreenTakenByAccessory => {}
        }
    }

    /// Display sleep / Door-Open Stealth Pre-Wake dark transition: stops idle counting and cancels
    /// any pending post-IDR reveal without disturbing already-taken Accessory ownership.
    pub fn on_sleep_or_dark(&mut self) {
        self.on_reverse_engaged();
    }

    /// Record that the driver moved to (or remains on) a non-CarPlay native screen while CarPlay
    /// is connected and awake.
    pub fn note_away_from_carplay(&mut self, now_ms: u64) {
        if !self.cfg.is_enabled() {
            self.phase = LazyTakeScreenPhase::Hot;
            return;
        }
        match self.phase {
            LazyTakeScreenPhase::Hot => {
                self.phase = LazyTakeScreenPhase::AwayCounting { since_ms: now_ms };
            }
            LazyTakeScreenPhase::AwayCounting { .. }
            | LazyTakeScreenPhase::ScreenTakenByAccessory => {}
            LazyTakeScreenPhase::AwaitingPostIdrReveal { .. } => {
                // Cancelling an in-flight post-IDR reclaim before any fresh frame arrived:
                // no fresh IDR replaced the stale pre-take surface, so stay in
                // `ScreenTakenByAccessory` (never downgrade to `AwayCounting`!) so stale-frame
                // reveal protection cannot be bypassed on a subsequent re-entry.
                self.phase = LazyTakeScreenPhase::ScreenTakenByAccessory;
            }
        }
    }

    /// Driver is returning to CarPlay:
    /// - If `ScreenTakenByAccessory`, arms post-IDR reveal gating anchored strictly after
    ///   `current_frame_gen` so stale pre-take frames cannot prematurely release the gate.
    /// - If Screen TCP stayed hot (`Hot` or `AwayCounting`), resets to `Hot` and returns
    ///   [`LazyReclaimAction::ImmediateHot`].
    pub fn on_reclaim_carplay(&mut self, now_ms: u64, current_frame_gen: u64) -> LazyReclaimAction {
        match self.phase {
            LazyTakeScreenPhase::ScreenTakenByAccessory => {
                let timeout_ms = self.cfg.post_idr_reveal_timeout_ms;
                self.phase = LazyTakeScreenPhase::AwaitingPostIdrReveal {
                    started_ms: now_ms,
                    deadline_ms: now_ms.saturating_add(timeout_ms),
                    baseline_frame_gen: current_frame_gen,
                };
                LazyReclaimAction::WaitForFreshIdr {
                    baseline_frame_gen: current_frame_gen,
                    timeout_ms,
                }
            }
            LazyTakeScreenPhase::AwaitingPostIdrReveal {
                baseline_frame_gen, ..
            } => LazyReclaimAction::WaitForFreshIdr {
                baseline_frame_gen,
                timeout_ms: self.cfg.post_idr_reveal_timeout_ms,
            },
            LazyTakeScreenPhase::Hot | LazyTakeScreenPhase::AwayCounting { .. } => {
                self.phase = LazyTakeScreenPhase::Hot;
                LazyReclaimAction::ImmediateHot
            }
        }
    }

    /// Observe arrival of a newly decoded CarPlay video frame (`frame_gen` strictly monotonic).
    /// Releases the post-IDR reveal gate strictly when `frame_gen > baseline_frame_gen`.
    pub fn on_fresh_video_frame(&mut self, frame_gen: u64, now_ms: u64) -> PostIdrFrameAction {
        if let LazyTakeScreenPhase::AwaitingPostIdrReveal {
            started_ms,
            baseline_frame_gen,
            ..
        } = self.phase
            && frame_gen > baseline_frame_gen
        {
            self.phase = LazyTakeScreenPhase::Hot;
            return PostIdrFrameAction::RevealFreshFrame {
                waited_ms: now_ms.saturating_sub(started_ms),
                frame_gen,
            };
        }
        PostIdrFrameAction::None
    }

    /// Advance idle & post-IDR fail-safe timers on each 60 Hz supervisor tick.
    pub fn tick(
        &mut self,
        now_ms: u64,
        carplay_connected: bool,
        on_native_away_screen: bool,
        awake: bool,
        reverse_active: bool,
    ) -> LazyTakeTickAction {
        if !carplay_connected {
            self.phase = LazyTakeScreenPhase::Hot;
            return LazyTakeTickAction::None;
        }
        if reverse_active {
            self.on_reverse_engaged();
            return LazyTakeTickAction::None;
        }
        match self.phase {
            LazyTakeScreenPhase::AwaitingPostIdrReveal {
                started_ms,
                deadline_ms,
                ..
            } => {
                if !awake {
                    self.phase = LazyTakeScreenPhase::Hot;
                    return LazyTakeTickAction::None;
                }
                if now_ms >= deadline_ms {
                    self.phase = LazyTakeScreenPhase::Hot;
                    return LazyTakeTickAction::RevealFailSafeTimeout {
                        waited_ms: now_ms.saturating_sub(started_ms),
                    };
                }
                LazyTakeTickAction::None
            }
            LazyTakeScreenPhase::AwayCounting { since_ms } => {
                if !self.cfg.is_enabled() || !awake || !on_native_away_screen {
                    self.phase = LazyTakeScreenPhase::Hot;
                    return LazyTakeTickAction::None;
                }
                let idle_ms = now_ms.saturating_sub(since_ms);
                let threshold_ms = self.cfg.idle_timeout_secs.saturating_mul(1_000);
                if idle_ms >= threshold_ms {
                    self.phase = LazyTakeScreenPhase::ScreenTakenByAccessory;
                    return LazyTakeTickAction::EmitTakeAccessory {
                        idle_ms,
                        threshold_secs: self.cfg.idle_timeout_secs,
                    };
                }
                LazyTakeTickAction::None
            }
            LazyTakeScreenPhase::Hot => {
                if self.cfg.is_enabled() && awake && on_native_away_screen {
                    self.phase = LazyTakeScreenPhase::AwayCounting { since_ms: now_ms };
                }
                LazyTakeTickAction::None
            }
            LazyTakeScreenPhase::ScreenTakenByAccessory => LazyTakeTickAction::None,
        }
    }
}
