//! Non-blocking runtime hardware adapters: atomic LVDS backlight sink, coalescing async ALSA
//! worker, and Linux-only ALSA + UART5 RS-485 `jciTds` RDS adapters.

use greenlight_hal::HalError;
use greenlight_hal_mazda_gen1::audio::AudioHardware;
use greenlight_hal_mazda_gen1::backlight::BacklightSink;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Condvar, Mutex};

/// Zero-blocking [`BacklightSink`] writing directly into the shared `Arc<AtomicU16>`
/// consumed by the phase-locked 100 Hz LVDS UART1 (`/dev/ttymxc0`) thread!
pub struct AtomicBacklightSink {
    target: Arc<AtomicU16>,
    dark_override: Arc<AtomicBool>,
}

impl AtomicBacklightSink {
    pub fn new(target: Arc<AtomicU16>) -> Self {
        Self {
            target,
            dark_override: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn with_dark_override(mut self, dark_override: Arc<AtomicBool>) -> Self {
        self.dark_override = dark_override;
        self
    }
}

impl BacklightSink for AtomicBacklightSink {
    fn apply_brightness(&mut self, level: u16) -> Result<(), HalError> {
        let eff = if self.dark_override.load(Ordering::Acquire) {
            0
        } else {
            level.min(5000)
        };
        self.target.store(eff, Ordering::Release);
        Ok(())
    }
}

/// Latest-state coalescing mailbox shared between the 60 Hz compositor thread and the background
/// ALSA worker thread (P0-1). Producers overwrite the target desired state in O(1) without ever
/// blocking or silently dropping final mute/duck/gain/mic transitions under rapid rotary bursts.
#[derive(Default)]
struct PendingAlsaState {
    init_pending: bool,
    mic_power: Option<bool>,
    mute: Option<bool>,
    gain: Option<(u8, u8, u8)>,
    bg_duck_db: Option<u8>,
    shutdown: bool,
}

impl PendingAlsaState {
    fn has_work(&self) -> bool {
        self.init_pending
            || self.mic_power.is_some()
            || self.mute.is_some()
            || self.gain.is_some()
            || self.bg_duck_db.is_some()
    }

    fn take_batch(&mut self) -> Self {
        Self {
            init_pending: std::mem::take(&mut self.init_pending),
            mic_power: self.mic_power.take(),
            mute: self.mute.take(),
            gain: self.gain.take(),
            bg_duck_db: self.bg_duck_db.take(),
            shutdown: false,
        }
    }
}

/// Non-blocking [`AudioHardware`] wrapper offloading slow codec calls (`amixer`) onto a single
/// worker thread backed by a latest-state coalescing `Mutex + Condvar` mailbox (P0-1).
pub struct CoalescingAudioHardware<B: AudioHardware + Send + 'static> {
    mailbox: Arc<(Mutex<PendingAlsaState>, Condvar)>,
    #[cfg(test)]
    worker: Option<std::thread::JoinHandle<B>>,
    #[cfg(not(test))]
    _backend: std::marker::PhantomData<B>,
}

impl<B: AudioHardware + Send + 'static> CoalescingAudioHardware<B> {
    pub fn spawn(mut backend: B) -> Self {
        let mailbox = Arc::new((Mutex::new(PendingAlsaState::default()), Condvar::new()));
        let worker_box = Arc::clone(&mailbox);
        let handle = std::thread::spawn(move || {
            let (lock, cvar) = &*worker_box;
            loop {
                let batch = {
                    let mut guard = match lock.lock() {
                        Ok(g) => g,
                        Err(poisoned) => poisoned.into_inner(),
                    };
                    while !guard.has_work() && !guard.shutdown {
                        guard = match cvar.wait(guard) {
                            Ok(g) => g,
                            Err(poisoned) => poisoned.into_inner(),
                        };
                    }
                    if !guard.has_work() && guard.shutdown {
                        break;
                    }
                    guard.take_batch()
                };

                // Apply in deterministic order so final codec state always converges cleanly:
                // init -> mic -> mute -> gain -> bg_duck
                if batch.init_pending
                    && let Err(e) = backend.init_codec_routing()
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(enabled) = batch.mic_power
                    && let Err(e) = backend.set_mic_power(enabled)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(muted) = batch.mute
                    && let Err(e) = backend.set_output_mute(muted)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some((step, max_step, duck_db)) = batch.gain
                    && let Err(e) = backend.set_output_gain(step, max_step, duck_db)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(duck_db) = batch.bg_duck_db
                    && let Err(e) = backend.set_background_music_duck_db(duck_db)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
            }
            backend
        });
        Self {
            mailbox,
            #[cfg(test)]
            worker: Some(handle),
            #[cfg(not(test))]
            _backend: {
                let _ = handle;
                std::marker::PhantomData
            },
        }
    }

    fn update<F: FnOnce(&mut PendingAlsaState)>(&self, f: F) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut guard) = lock.lock() {
            f(&mut guard);
            cvar.notify_one();
        }
    }

    #[cfg(test)]
    pub fn shutdown_and_join(mut self) -> B {
        self.update(|s| s.shutdown = true);
        self.worker
            .take()
            .expect("worker present")
            .join()
            .expect("worker thread clean exit")
    }
}

impl<B: AudioHardware + Send + 'static> Drop for CoalescingAudioHardware<B> {
    fn drop(&mut self) {
        self.update(|s| s.shutdown = true);
    }
}

impl<B: AudioHardware + Send + 'static> AudioHardware for CoalescingAudioHardware<B> {
    fn init_codec_routing(&mut self) -> Result<(), HalError> {
        self.update(|s| s.init_pending = true);
        Ok(())
    }

    fn set_output_gain(
        &mut self,
        step: u8,
        max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError> {
        self.update(|s| s.gain = Some((step, max_step, duck_attenuation_db)));
        Ok(())
    }

    fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
        self.update(|s| s.bg_duck_db = Some(duck_db));
        Ok(())
    }

    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
        self.update(|s| s.mute = Some(muted));
        Ok(())
    }

    fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
        self.update(|s| s.mic_power = Some(enabled));
        Ok(())
    }
}

#[cfg(target_os = "linux")]
pub mod linux_adapters {
    pub use super::super::unix_ipc::ContinuityIpcBridge;
    use super::CoalescingAudioHardware;
    use greenlight_hal::HalError;
    use greenlight_hal_mazda_gen1::audio::{AlsaTlv320Backend, AmplifierProfile, AudioHardware};
    use greenlight_hal_mazda_gen1::tuner::RS485_UART_DEV;
    use greenlight_hal_mazda_gen1::tuner::linux::Rs485TdsPort;
    use std::sync::mpsc;
    use std::thread;

    /// Non-blocking [`AudioHardware`] wrapper offloading `amixer` subprocesses onto a single
    /// background worker thread backed by a latest-state coalescing mailbox (P0-1).
    pub struct AsyncAlsaAudioHardware(CoalescingAudioHardware<AlsaTlv320Backend>);

    impl AsyncAlsaAudioHardware {
        pub fn spawn(card: u32, profile: AmplifierProfile) -> Self {
            Self(CoalescingAudioHardware::spawn(AlsaTlv320Backend::new(
                card, profile,
            )))
        }
    }

    impl AudioHardware for AsyncAlsaAudioHardware {
        fn init_codec_routing(&mut self) -> Result<(), HalError> {
            self.0.init_codec_routing()
        }

        fn set_output_gain(
            &mut self,
            step: u8,
            max_step: u8,
            duck_attenuation_db: u8,
        ) -> Result<(), HalError> {
            self.0.set_output_gain(step, max_step, duck_attenuation_db)
        }

        fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
            self.0.set_background_music_duck_db(duck_db)
        }

        fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
            self.0.set_output_mute(muted)
        }

        fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
            self.0.set_mic_power(enabled)
        }
    }

    /// Spawn a background non-blocking reader for Mazda UART5 RS-485 `jciTds` (`/dev/ttymxc4`,
    /// verified `500_000` bps 8N1 via [`Rs485TdsPort::open_default`] with `DO_RS485_BUF_EN`
    /// `gpio-102` forced LOW for receive-only mode), forwarding raw RDS byte chunks over a
    /// bounded channel to the compositor thread. Fails silently if `/dev/ttymxc4` is unavailable.
    pub fn spawn_uart5_rds_reader() -> mpsc::Receiver<Vec<u8>> {
        let (tx, rx) = mpsc::sync_channel::<Vec<u8>>(32);
        thread::spawn(move || {
            let Ok(port) = Rs485TdsPort::open_default() else {
                return;
            };
            println!(
                "GREENLIGHT_UART5_RDS_READY: {RS485_UART_DEV} {} 8N1",
                port.baud()
            );
            run_uart5_rds_reader_loop(port, tx);
        });
        rx
    }

    pub(crate) fn run_uart5_rds_reader_loop(
        mut port: Rs485TdsPort,
        tx: mpsc::SyncSender<Vec<u8>>,
    ) {
        let mut buf = [0u8; 256];
        loop {
            match port.wait_readable(500) {
                Ok(false) => continue,
                Ok(true) => match port.read_available(&mut buf) {
                    Ok(0) => continue,
                    Ok(n) => {
                        if let Err(mpsc::TrySendError::Disconnected(_)) =
                            tx.try_send(buf[..n].to_vec())
                        {
                            break;
                        }
                    }
                    Err(e) => {
                        eprintln!("GREENLIGHT_UART5_RDS_STOP: {e}");
                        break;
                    }
                },
                Err(e) => {
                    eprintln!("GREENLIGHT_UART5_RDS_STOP: {e}");
                    break;
                }
            }
        }
    }
}
