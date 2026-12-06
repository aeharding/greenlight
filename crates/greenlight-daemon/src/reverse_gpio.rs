//! Dual-Source Hardware Reverse Arbitration (`GPIO43` `DI_VIP_SHIFTR` + Renesas VIP SPI).
//!
//! Implements GitHub Issue #30 (closing the #9 carry-over hardware safety seam):
//! - Combines Mazda Gen-1's direct SoC `GPIO43` (`LinuxReverseGpio`) with Renesas VIP SPI
//!   `CameraEvent::ReverseChanged` via lock-free single-byte FMVSS 111 OR-redundancy
//!   (`BIT_GPIO | BIT_VIP` packed in one `AtomicU8`), guaranteeing tear-free reads across
//!   `GPIO43 <-> VIP` handoffs and ARMv7 linearizable RMW edge detection.
//! - Polls `GPIO43` synchronously at `T=0` before the first DRM/KMS modeset so early-boot
//!   Reverse is active on frame 0, then polls every `5 ms` with zero heap allocations.
//! - Handles transient sysfs read glitches fail-closed (holding last known state for up to
//!   `MAX_CONSECUTIVE_GPIO_ERRORS - 1` ticks before degrading gracefully to VIP-only backup).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_hal_mazda_gen1::hardkeys::ReverseGpioSource;
use std::sync::atomic::{AtomicU64, AtomicU8, Ordering};

/// Polling cadence for direct SoC `GPIO43` Reverse sensing (5 ms = sub-frame latency).
pub const REVERSE_GPIO_POLL_MS: u64 = 5;
/// Consecutive sysfs read errors before marking `GPIO43` unhealthy and degrading to VIP backup.
pub const MAX_CONSECUTIVE_GPIO_ERRORS: u32 = 5;

const BIT_GPIO: u8 = 1 << 0;
const BIT_VIP: u8 = 1 << 1;
const BIT_OVERRIDE: u8 = 1 << 2;
const BIT_HEALTHY: u8 = 1 << 3;
const MASK_HW_REVERSE: u8 = BIT_GPIO | BIT_VIP;
const MASK_EFFECTIVE_REVERSE: u8 = BIT_GPIO | BIT_VIP | BIT_OVERRIDE;

/// Outcome of one synchronous `GPIO43` poll step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpioPollStep {
    pub read_ok: bool,
    pub gpio_engaged: bool,
    pub hw_reverse_changed: bool,
    pub effective_hw_reverse: bool,
    pub gpio_healthy: bool,
}

/// Thread-safe, tear-free dual-source hardware Reverse state shared across the `GPIO43` poller,
/// Renesas VIP SPI watchdog/power loop, and 60 fps DRM/KMS compositor thread.
///
/// All boolean state flags (`BIT_GPIO`, `BIT_VIP`, `BIT_OVERRIDE`, `BIT_HEALTHY`) live in a
/// single `AtomicU8` updated with `Ordering::AcqRel` RMW operations so `is_hardware_reverse()`
/// and `is_effective_reverse()` are single tear-free `Acquire` loads with zero ARMv7
/// Store-Release/Load-Acquire edge loss.
#[derive(Debug, Default)]
pub struct DualSourceReverse {
    bits: AtomicU8,
    gpio_edges: AtomicU64,
    gpio_errors: AtomicU64,
}

impl DualSourceReverse {
    pub fn new() -> Self {
        Self::default()
    }

    /// True if EITHER hardware Reverse source (`GPIO43` OR VIP SPI) is currently engaged.
    /// Single tear-free `Acquire` load; used by FMVSS 111 `Safe_Shutdown` inhibit and CarPlay HID.
    #[inline]
    pub fn is_hardware_reverse(&self) -> bool {
        (self.bits.load(Ordering::Acquire) & MASK_HW_REVERSE) != 0
    }

    /// True if hardware Reverse OR an explicit bench/UDP `glctl reverse 1` override is active.
    #[inline]
    pub fn is_effective_reverse(&self) -> bool {
        (self.bits.load(Ordering::Acquire) & MASK_EFFECTIVE_REVERSE) != 0
    }

    #[cfg(test)]
    #[inline]
    pub fn gpio_engaged(&self) -> bool {
        (self.bits.load(Ordering::Acquire) & BIT_GPIO) != 0
    }

    #[inline]
    pub fn vip_engaged(&self) -> bool {
        (self.bits.load(Ordering::Acquire) & BIT_VIP) != 0
    }

    #[cfg(test)]
    #[inline]
    pub fn is_gpio_healthy(&self) -> bool {
        (self.bits.load(Ordering::Acquire) & BIT_HEALTHY) != 0
    }

    #[inline]
    pub fn gpio_edges(&self) -> u64 {
        self.gpio_edges.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn gpio_errors(&self) -> u64 {
        self.gpio_errors.load(Ordering::Relaxed)
    }

    /// Record a VIP SPI `CameraEvent::ReverseChanged` transition atomically.
    /// Returns the updated combined hardware Reverse state (`gpio || vip`).
    pub fn update_vip(&self, engaged: bool) -> bool {
        let prev = if engaged {
            self.bits.fetch_or(BIT_VIP, Ordering::AcqRel)
        } else {
            self.bits.fetch_and(!BIT_VIP, Ordering::AcqRel)
        };
        let next = if engaged {
            prev | BIT_VIP
        } else {
            prev & !BIT_VIP
        };
        (next & MASK_HW_REVERSE) != 0
    }

    /// Record a bench/UDP test override (`glctl reverse 1|0`) atomically.
    /// Returns the updated effective Reverse state (`gpio || vip || override`).
    pub fn set_override(&self, engaged: bool) -> bool {
        let prev = if engaged {
            self.bits.fetch_or(BIT_OVERRIDE, Ordering::AcqRel)
        } else {
            self.bits.fetch_and(!BIT_OVERRIDE, Ordering::AcqRel)
        };
        let next = if engaged {
            prev | BIT_OVERRIDE
        } else {
            prev & !BIT_OVERRIDE
        };
        (next & MASK_EFFECTIVE_REVERSE) != 0
    }

    /// Execute one zero-allocation poll of `GPIO43` with fail-closed transient error hysteresis.
    ///
    /// Performs the atomic `BIT_GPIO | BIT_HEALTHY` transition AFTER `gpio.read_reverse_engaged()`
    /// returns so concurrent VIP transitions during the sysfs read can never mask edges.
    pub fn poll_gpio_once<G: ReverseGpioSource>(
        &self,
        gpio: &mut G,
        consecutive_errors: &mut u32,
    ) -> GpioPollStep {
        match gpio.read_reverse_engaged() {
            Ok(level) => {
                *consecutive_errors = 0;
                // Explicit CAS loop avoids `AtomicU8::fetch_update` (deprecated in Rust 1.100)
                // while staying portable across older ARMv7 cross-compilers.
                let mut prev = self.bits.load(Ordering::Acquire);
                let next = loop {
                    let candidate = if level {
                        (prev | BIT_HEALTHY) | BIT_GPIO
                    } else {
                        (prev | BIT_HEALTHY) & !BIT_GPIO
                    };
                    match self.bits.compare_exchange_weak(
                        prev,
                        candidate,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    ) {
                        Ok(_) => break candidate,
                        Err(actual) => prev = actual,
                    }
                };
                if ((prev & BIT_GPIO) != 0) != level {
                    self.gpio_edges.fetch_add(1, Ordering::Relaxed);
                }
                let prev_hw = (prev & MASK_HW_REVERSE) != 0;
                let next_hw = (next & MASK_HW_REVERSE) != 0;
                GpioPollStep {
                    read_ok: true,
                    gpio_engaged: level,
                    hw_reverse_changed: prev_hw != next_hw,
                    effective_hw_reverse: next_hw,
                    gpio_healthy: true,
                }
            }
            Err(_) => {
                *consecutive_errors = consecutive_errors.saturating_add(1);
                self.gpio_errors.fetch_add(1, Ordering::Relaxed);
                if *consecutive_errors >= MAX_CONSECUTIVE_GPIO_ERRORS {
                    // Persistent GPIO failure: mark unhealthy and release stuck GPIO latch atomically
                    // so VIP SPI continues cleanly as the redundant backup source.
                    let prev = self
                        .bits
                        .fetch_and(!(BIT_HEALTHY | BIT_GPIO), Ordering::AcqRel);
                    let next = prev & !(BIT_HEALTHY | BIT_GPIO);
                    let prev_hw = (prev & MASK_HW_REVERSE) != 0;
                    let next_hw = (next & MASK_HW_REVERSE) != 0;
                    GpioPollStep {
                        read_ok: false,
                        gpio_engaged: false,
                        hw_reverse_changed: prev_hw != next_hw,
                        effective_hw_reverse: next_hw,
                        gpio_healthy: false,
                    }
                } else {
                    let cur = self.bits.load(Ordering::Acquire);
                    GpioPollStep {
                        read_ok: false,
                        gpio_engaged: (cur & BIT_GPIO) != 0,
                        hw_reverse_changed: false,
                        effective_hw_reverse: (cur & MASK_HW_REVERSE) != 0,
                        gpio_healthy: (cur & BIT_HEALTHY) != 0,
                    }
                }
            }
        }
    }
}

/// Resolve `GPIO43` polarity (default `active_high = true` per 5-way stock double-inversion proof
/// and live Linux 7.3.7 HIL verification; explicit `GREENLIGHT_REVERSE_GPIO_ACTIVE_LOW=1` bench
/// override supported if ever needed).
pub fn reverse_gpio_active_high_from_env() -> bool {
    match std::env::var("GREENLIGHT_REVERSE_GPIO_ACTIVE_LOW") {
        Ok(v) => {
            let t = v.trim();
            !(t == "1" || t.eq_ignore_ascii_case("true") || t.eq_ignore_ascii_case("yes"))
        }
        Err(_) => true,
    }
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::{reverse_gpio_active_high_from_env, DualSourceReverse, REVERSE_GPIO_POLL_MS};
    use greenlight_hal_mazda_gen1::hardkeys::LinuxReverseGpio;
    use greenlight_hal_mazda_gen1::vip;
    use std::sync::Arc;
    use std::thread;
    use std::time::Duration;

    /// Open `GPIO43` (`DI_VIP_SHIFTR`), sample its initial state synchronously (for frame-0
    /// FMVSS 111 preemption), and spawn a dedicated 5 ms zero-allocation polling thread.
    ///
    /// `on_hw_reverse_edge(engaged)` runs immediately on any rising or falling edge of combined
    /// hardware Reverse so held CarPlay Commander HID keys can be cleared in `< 5 ms` on entry.
    pub fn init_and_spawn_reverse_gpio<F>(
        rev: Arc<DualSourceReverse>,
        on_hw_reverse_edge: F,
    ) -> Option<thread::JoinHandle<()>>
    where
        F: Fn(bool) + Send + 'static,
    {
        let active_high = reverse_gpio_active_high_from_env();
        let mut gpio = match LinuxReverseGpio::open(vip::HW_REVERSE_GPIO, active_high) {
            Ok(g) => g,
            Err(err) => {
                eprintln!(
                    "REVERSE_GPIO_UNAVAILABLE: gpio={} active_high={} err={} (falling back to VIP SPI Reverse)",
                    vip::HW_REVERSE_GPIO,
                    active_high,
                    err
                );
                return None;
            }
        };

        let mut errs = 0u32;
        let init_step = rev.poll_gpio_once(&mut gpio, &mut errs);
        println!(
            "REVERSE_GPIO_READY: gpio={} active_high={} initial_engaged={} healthy={}",
            vip::HW_REVERSE_GPIO,
            active_high,
            init_step.gpio_engaged,
            init_step.gpio_healthy
        );
        if init_step.effective_hw_reverse {
            on_hw_reverse_edge(true);
        }

        let handle = thread::spawn(move || {
            let mut consecutive_errs = errs;
            let mut last_gpio_logged = init_step.gpio_engaged;
            let mut fault_logged = false;
            loop {
                thread::sleep(Duration::from_millis(REVERSE_GPIO_POLL_MS));
                let step = rev.poll_gpio_once(&mut gpio, &mut consecutive_errs);
                if step.read_ok {
                    if fault_logged {
                        println!(
                            "REVERSE_GPIO_RECOVERED: gpio={} engaged={}",
                            vip::HW_REVERSE_GPIO,
                            step.gpio_engaged
                        );
                        fault_logged = false;
                    }
                    if step.gpio_engaged != last_gpio_logged {
                        last_gpio_logged = step.gpio_engaged;
                        println!(
                            "REVERSE_GPIO_EDGE: gpio={} engaged={} vip={} effective_hw={} edges={}",
                            vip::HW_REVERSE_GPIO,
                            step.gpio_engaged,
                            rev.vip_engaged(),
                            step.effective_hw_reverse,
                            rev.gpio_edges()
                        );
                    }
                    if step.hw_reverse_changed {
                        on_hw_reverse_edge(step.effective_hw_reverse);
                    }
                } else {
                    if step.hw_reverse_changed {
                        on_hw_reverse_edge(step.effective_hw_reverse);
                    }
                    if consecutive_errs >= super::MAX_CONSECUTIVE_GPIO_ERRORS && !fault_logged {
                        fault_logged = true;
                        eprintln!(
                            "REVERSE_GPIO_FAULT: gpio={} errors={} (degraded to VIP SPI Reverse backup)",
                            vip::HW_REVERSE_GPIO,
                            rev.gpio_errors()
                        );
                    }
                }
            }
        });
        Some(handle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::HalError;
    use greenlight_hal_mazda_gen1::hardkeys::MockReverseGpio;
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;
    use std::thread;

    struct FaultingGpio {
        fail: bool,
        engaged: bool,
    }

    impl ReverseGpioSource for FaultingGpio {
        fn read_reverse_engaged(&mut self) -> Result<bool, HalError> {
            if self.fail {
                Err(HalError("simulated sysfs EIO".into()))
            } else {
                Ok(self.engaged)
            }
        }
    }

    /// Simulates a concurrent VIP drop happening *inside* `gpio.read_reverse_engaged()` while
    /// GPIO43 rises `false -> true`, proving `poll_gpio_once` derives `prev_hw` post-syscall.
    struct MidSyscallVipDropGpio<'a> {
        rev: &'a DualSourceReverse,
        engaged: bool,
    }

    impl ReverseGpioSource for MidSyscallVipDropGpio<'_> {
        fn read_reverse_engaged(&mut self) -> Result<bool, HalError> {
            // VIP drops while sysfs read is in flight
            self.rev.update_vip(false);
            Ok(self.engaged)
        }
    }

    #[test]
    fn dual_source_or_redundancy_prevents_flicker_between_gpio43_and_vip() {
        let rev = DualSourceReverse::new();
        let mut gpio = MockReverseGpio { engaged: false };
        let mut errs = 0;

        let s0 = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(s0.read_ok && s0.gpio_healthy && !s0.effective_hw_reverse);
        assert!(!rev.is_hardware_reverse());

        // GPIO43 asserts Reverse FIRST (sub-ms before VIP SPI delivers CAN frame)
        gpio.engaged = true;
        let s1 = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(s1.hw_reverse_changed && s1.effective_hw_reverse);
        assert_eq!(rev.gpio_edges(), 1);

        // Stale VIP SPI frame saying `false` MUST NOT cancel active GPIO43 Reverse!
        assert!(rev.update_vip(false));
        assert!(rev.is_hardware_reverse());

        // VIP catches up to `true`, then GPIO43 releases slightly before VIP -> stays engaged!
        assert!(rev.update_vip(true));
        assert!(rev.vip_engaged());
        gpio.engaged = false;
        let s2 = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(!s2.hw_reverse_changed);
        assert!(s2.effective_hw_reverse, "VIP still engaged -> no flicker");

        // Only when BOTH hardware sources clear does hardware Reverse disengage!
        assert!(!rev.update_vip(false));
        assert!(!rev.vip_engaged());
        assert!(!rev.is_hardware_reverse());
    }

    #[test]
    fn post_syscall_rmw_never_masks_gpio_rise_when_vip_drops_mid_read() {
        let rev = DualSourceReverse::new();
        assert!(rev.update_vip(true));
        assert!(!rev.gpio_engaged());

        // During `read_reverse_engaged`, VIP drops to false and GPIO reads true.
        // Because the atomic RMW occurs AFTER the syscall, `prev_hw` is `false` and `next_hw`
        // is `true`, so `hw_reverse_changed` MUST be `true` (never masked by pre-syscall state).
        let mut gpio = MidSyscallVipDropGpio {
            rev: &rev,
            engaged: true,
        };
        let mut errs = 0;
        let step = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(step.read_ok);
        assert!(step.gpio_engaged);
        assert!(step.effective_hw_reverse);
        assert!(step.hw_reverse_changed);
    }

    #[test]
    fn single_atomic_bitmask_prevents_torn_false_reads_during_handoff() {
        let rev = Arc::new(DualSourceReverse::new());
        // Start with VIP engaged so hardware Reverse stays continuously true across every handoff
        assert!(rev.update_vip(true));

        let done = Arc::new(AtomicBool::new(false));
        let rev_reader = Arc::clone(&rev);
        let done_reader = Arc::clone(&done);
        let reader = thread::spawn(move || {
            let mut reads = 0u64;
            while !done_reader.load(Ordering::Acquire) {
                assert!(
                    rev_reader.is_hardware_reverse(),
                    "torn false read observed during continuous overlapping VIP<->GPIO handoff!"
                );
                reads += 1;
            }
            reads
        });

        let mut gpio = MockReverseGpio { engaged: false };
        let mut errs = 0u32;
        for _ in 0..2_000 {
            // Overlapping handoff: GPIO rises BEFORE VIP drops, then VIP rises BEFORE GPIO drops
            gpio.engaged = true;
            rev.poll_gpio_once(&mut gpio, &mut errs);
            rev.update_vip(false);

            rev.update_vip(true);
            gpio.engaged = false;
            rev.poll_gpio_once(&mut gpio, &mut errs);
        }
        done.store(true, Ordering::Release);
        let _ = reader.join().expect("reader thread panicked on torn read");
        assert!(rev.is_hardware_reverse());
    }

    #[test]
    fn transient_gpio_glitches_hold_reverse_then_degrade_cleanly_to_vip_backup() {
        let rev = DualSourceReverse::new();
        let mut gpio = FaultingGpio {
            fail: false,
            engaged: true,
        };
        let mut errs = 0;

        let s0 = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(s0.effective_hw_reverse && s0.gpio_healthy);

        // 4 transient sysfs glitches MUST NOT drop Reverse mid-backup (fail-closed!)
        gpio.fail = true;
        for _ in 0..(MAX_CONSECUTIVE_GPIO_ERRORS - 1) {
            let s = rev.poll_gpio_once(&mut gpio, &mut errs);
            assert!(!s.read_ok);
            assert!(
                s.effective_hw_reverse,
                "transient glitch must not flicker Reverse off"
            );
            assert!(s.gpio_healthy);
            assert!(!s.hw_reverse_changed);
        }

        // 5th consecutive error degrades gracefully to VIP backup (and keeps Reverse if VIP=true)
        rev.update_vip(true);
        let s_fault = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(!s_fault.gpio_healthy);
        assert!(!rev.is_gpio_healthy());
        assert_eq!(rev.gpio_errors(), u64::from(MAX_CONSECUTIVE_GPIO_ERRORS));
        assert!(s_fault.effective_hw_reverse, "VIP backup preserves Reverse");

        // Once VIP clears, stuck dead GPIO no longer locks screen permanently
        assert!(!rev.update_vip(false));
        assert!(!rev.is_hardware_reverse());

        // Recovery when GPIO43 reads cleanly again
        gpio.fail = false;
        gpio.engaged = false;
        let s_rec = rev.poll_gpio_once(&mut gpio, &mut errs);
        assert!(s_rec.read_ok && s_rec.gpio_healthy && rev.is_gpio_healthy());
        assert_eq!(errs, 0);
    }

    #[test]
    fn test_override_is_separate_from_hardware_reverse() {
        let rev = DualSourceReverse::new();
        assert!(rev.set_override(true));
        assert!(rev.is_effective_reverse());
        assert!(
            !rev.is_hardware_reverse(),
            "UDP override must not spoof hardware GPIO/VIP source"
        );
        assert!(!rev.set_override(false));
        assert!(!rev.is_effective_reverse());
    }
}
