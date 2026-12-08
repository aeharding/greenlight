//! Platform GLES2 / DRM+GBM+EGL backend abstraction.
//!
//! Zero-copy Vivante GC2000 DMABUF EGL import lives canonically in `mzd-dmabuf-egl`.

use core::ffi::c_void;

/// FourCC code `'XR24'` (`DRM_FORMAT_XRGB8888` / `GBM_FORMAT_XRGB8888`).
pub const DRM_FORMAT_XRGB8888: u32 = 0x3432_5258;
/// FourCC code `'AR24'` (`DRM_FORMAT_ARGB8888` / `GBM_FORMAT_ARGB8888`).
pub const DRM_FORMAT_ARGB8888: u32 = 0x3432_5241;

/// VSYNC miss threshold in microseconds (Mazda 7" LVDS runs at 60.011 Hz = 16,664 us nominal).
pub const VSYNC_MISS_THRESHOLD_US: u64 = 17_500;

#[derive(Debug, Clone, Copy, Default)]
pub struct SwapTelemetry {
    pub frame_delta_us: u64,
    pub missed_vsync: bool,
    pub gpu_wait_us: u64,
}

/// Candidate probe result for `/dev/dri/card0..=card7` KMS selection (Issue #16).
///
/// On real Mazda i.MX6Q hardware with Vivante GC2000 enabled, `etnaviv` probes first and
/// claims `/dev/dri/card0` (0 connectors) while `imx-drm` binds ~125 ms later on `/dev/dri/card1`.
/// Always scan `card0..=card7`, skip render-only nodes (`!has_kms`), and prefer connected LVDS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DrmCardProbe {
    pub card_index: usize,
    pub has_kms: bool,
    pub is_lvds: bool,
}

/// Select the best KMS `/dev/dri/cardN` index from probed cards (prefer connected LVDS,
/// else first connected KMS card; never select a 0-connector render node like `etnaviv`).
pub fn select_kms_card(probes: &[DrmCardProbe]) -> Option<usize> {
    probes
        .iter()
        .find(|p| p.has_kms && p.is_lvds)
        .or_else(|| probes.iter().find(|p| p.has_kms))
        .map(|p| p.card_index)
}

/// Pure-Rust scanout BO ownership state machine for `drmModePageFlip` VSYNC flips.
///
/// Enforces the double-buffer safety invariant:
/// - `front_bo` (currently scanning out) is NEVER released when a page flip times out.
/// - `pending_bo` (submitted to `drmModePageFlip`) is promoted to `front_bo` and the old
///   `front_bo` is returned for `gbm_surface_release_buffer` ONLY when the kernel page-flip
///   completion handler actually fires.
#[derive(Debug, Clone, Copy)]
pub struct PageFlipTracker<B: Copy> {
    front_bo: Option<B>,
    pending_bo: Option<B>,
}

impl<B: Copy> Default for PageFlipTracker<B> {
    fn default() -> Self {
        Self::new()
    }
}

impl<B: Copy> PageFlipTracker<B> {
    pub const fn new() -> Self {
        Self {
            front_bo: None,
            pending_bo: None,
        }
    }

    pub const fn has_pending_flip(&self) -> bool {
        self.pending_bo.is_some()
    }

    /// Record the initial `drmModeSetCrtc` scanout buffer.
    pub fn on_initial_modeset(&mut self, bo: B) -> Option<B> {
        self.front_bo.replace(bo)
    }

    /// Record a BO submitted to `drmModePageFlip` (prior `front_bo` stays alive until VSYNC!).
    pub fn on_flip_submitted(&mut self, next_bo: B) {
        debug_assert!(self.pending_bo.is_none(), "overlapping page flip submitted");
        self.pending_bo = Some(next_bo);
    }

    /// Called ONLY after `drmHandleEvent` / `page_flip_handler` confirms VSYNC latch.
    /// Promotes `pending_bo` to `front_bo` and returns the superseded `front_bo` to release.
    pub fn on_flip_completed(&mut self) -> Option<B> {
        if let Some(next_bo) = self.pending_bo.take() {
            self.front_bo.replace(next_bo)
        } else {
            None
        }
    }

    /// Recovery path when `drmModePageFlip` fails immediately and `drmModeSetCrtc` takes over.
    /// Returns any superseded `front_bo` to release.
    pub fn on_set_crtc_recovery(&mut self, next_bo: B) -> Option<B> {
        self.front_bo.replace(next_bo)
    }

    /// Take both BOs during surface teardown so each locked GBM BO is released cleanly.
    pub fn take_all(&mut self) -> (Option<B>, Option<B>) {
        (self.front_bo.take(), self.pending_bo.take())
    }
}

pub trait GlSurface {
    fn width(&self) -> u32;
    fn height(&self) -> u32;
    fn get_proc_address(&self, name: &str) -> *const c_void;
    fn make_current(&mut self) -> Result<(), String>;
    fn swap_buffers(&mut self) -> Result<SwapTelemetry, String>;
}

/// Build a `SwapTelemetry` sample from exact frame delta and GPU/VSYNC wait durations.
///
/// Flags `missed_vsync` strictly when `frame_delta_us > VSYNC_MISS_THRESHOLD_US` (17,500 us).
#[inline]
pub fn compute_swap_telemetry(frame_delta_us: u64, gpu_wait_us: u64) -> SwapTelemetry {
    SwapTelemetry {
        frame_delta_us,
        missed_vsync: frame_delta_us > VSYNC_MISS_THRESHOLD_US,
        gpu_wait_us,
    }
}

#[cfg(all(target_os = "linux", feature = "drm-egl"))]
pub mod drm_egl;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swap_telemetry_flags_missed_vsync_above_17500_us() {
        let ok_nominal = compute_swap_telemetry(16_664, 4_200);
        assert_eq!(ok_nominal.frame_delta_us, 16_664);
        assert_eq!(ok_nominal.gpu_wait_us, 4_200);
        assert!(!ok_nominal.missed_vsync);

        let ok_boundary = compute_swap_telemetry(17_500, 5_000);
        assert!(!ok_boundary.missed_vsync);

        let missed = compute_swap_telemetry(17_501, 12_100);
        assert!(missed.missed_vsync);
        assert_eq!(missed.frame_delta_us, 17_501);
        assert_eq!(missed.gpu_wait_us, 12_100);
    }

    struct MockSurface {
        swaps: u32,
    }

    impl GlSurface for MockSurface {
        fn width(&self) -> u32 {
            800
        }
        fn height(&self) -> u32 {
            480
        }
        fn get_proc_address(&self, _name: &str) -> *const c_void {
            core::ptr::null()
        }
        fn make_current(&mut self) -> Result<(), String> {
            Ok(())
        }
        fn swap_buffers(&mut self) -> Result<SwapTelemetry, String> {
            self.swaps += 1;
            Ok(compute_swap_telemetry(16_664, 3_500))
        }
    }

    #[test]
    fn select_kms_card_skips_etnaviv_card0_and_prefers_imx_drm_lvds() {
        // Real Mazda GC2000 boot: etnaviv claims card0 (no connectors), imx-drm claims card1 (LVDS)
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe {
                    card_index: 0,
                    has_kms: false,
                    is_lvds: false
                },
                DrmCardProbe {
                    card_index: 1,
                    has_kms: true,
                    is_lvds: true
                },
            ]),
            Some(1)
        );
        // Prefer LVDS card over non-LVDS KMS card even if non-LVDS comes earlier
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe {
                    card_index: 0,
                    has_kms: true,
                    is_lvds: false
                },
                DrmCardProbe {
                    card_index: 2,
                    has_kms: true,
                    is_lvds: true
                },
            ]),
            Some(2)
        );
        // Fallback to non-LVDS KMS card when no LVDS connector exists
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe {
                    card_index: 0,
                    has_kms: false,
                    is_lvds: false
                },
                DrmCardProbe {
                    card_index: 1,
                    has_kms: true,
                    is_lvds: false
                },
            ]),
            Some(1)
        );
        // Render-only etnaviv card0 alone -> None (triggers retry while waiting for imx-drm)
        assert_eq!(
            select_kms_card(&[DrmCardProbe {
                card_index: 0,
                has_kms: false,
                is_lvds: false
            }]),
            None
        );
    }

    #[test]
    fn page_flip_tracker_preserves_front_bo_on_timeout_until_completion() {
        let mut tracker = PageFlipTracker::<u32>::new();
        assert!(!tracker.has_pending_flip());

        // Frame 0: initial SetCrtc
        assert_eq!(tracker.on_initial_modeset(101), None);
        assert!(!tracker.has_pending_flip());

        // Frame 1: submit flip to BO 102; simulate poll timeout -> NO BO released yet!
        tracker.on_flip_submitted(102);
        assert!(tracker.has_pending_flip());

        // Delayed VSYNC completion arrives later -> promotes 102 and releases ONLY old front 101
        assert_eq!(tracker.on_flip_completed(), Some(101));
        assert!(!tracker.has_pending_flip());

        // Frame 2: normal flip to BO 103 completes -> releases 102
        tracker.on_flip_submitted(103);
        assert_eq!(tracker.on_flip_completed(), Some(102));

        // Teardown with a pending flip still in flight returns both locked BOs cleanly
        tracker.on_flip_submitted(104);
        assert_eq!(tracker.take_all(), (Some(103), Some(104)));
        assert!(!tracker.has_pending_flip());
    }

    #[test]
    fn gl_surface_trait_contract_preserved() {
        let mut s = MockSurface { swaps: 0 };
        assert_eq!(s.width(), 800);
        assert_eq!(s.height(), 480);
        assert!(s.get_proc_address("glClear").is_null());
        s.make_current().unwrap();
        let t = s.swap_buffers().unwrap();
        assert!(!t.missed_vsync);
        assert_eq!(s.swaps, 1);
    }
}
