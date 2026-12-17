// SPDX-License-Identifier: GPL-3.0-or-later
//! Real-time `< 1 ms`-jitter CarPlay touch, Commander rotary & pure-HID button forwarder (`gl-input-rt`).
//!
//! Decouples `/run/mzd/input.sock -> /run/cprxd/hid.sock` live CarPlay touch, Commander rotary,
//! and pure CarPlay Commander buttons (`CommanderPush`, `Back`, `CommanderLeft/Right/Up/Down`)
//! from the 60 Hz `drmModePageFlip` compositor loop so:
//! - 100 Hz LVDS touch samples arrive at `cprxd` with true real-time spacing (`~10 ms`, never
//!   60 Hz frame bursts that trip `cprxd`'s `< 2 ms` overwrite guard and flatten fling velocity),
//!   while batching same-`ts_ms` contacts into atomic `"MT"` datagrams for 2-finger pinch/zoom.
//! - Commander rotary clicks (`InputKind::Rotary`, `RotaryId::Commander`) and the 6 pure CarPlay
//!   HID buttons (`CarPlayHidState::is_carplay_key`) forward straight to `/run/cprxd/hid.sock` in
//!   `< 1 ms` (never waiting up to 16.67 ms for VSync!), sharing one authoritative lock-serialized
//!   `CarPlayHidState` (preserving held chords, `35 ms` bounce debounce, and clean release).
//!
//! Safety & race-freedom invariants:
//! - Non-HID/mode-arbitrated buttons (`Home`, `Nav`, `Music`, `Favorites`, SWC, etc.) ALWAYS flow
//!   to `ui_queue` for `ButtonRouter` long-press / mode arbitration on the compositor thread.
//! - `InputKind::Touch`, `RotaryId::Commander`, and `CarPlayHidState::is_carplay_key` buttons are
//!   forwarded directly to `/run/cprxd/hid.sock` strictly while `in_live_carplay == true` (verified
//!   inside the single `rt` barrier lock, which also serializes `set_live_carplay(false)` touch
//!   lift + `"K 0 0 0 0 0 0"` button release so no in-flight packet can ever overtake teardown on
//!   CarPlay exit, Reverse, Sleep, or modal overlay).
//! - Non-CarPlay events wake the compositor loop in `< 1 ms` via a non-blocking `O_CLOEXEC`
//!   self-pipe; shutdown wakes `gl-input-rt` immediately via a dedicated stop pipe and joins
//!   cleanly in `Drop`.

use crate::carplay_hid::{CarPlayHidReport, CarPlayHidSender, CarPlayHidState, CarPlayKeyResult};
use crate::log_ts::mono_now_ms;
use crate::multitouch::{MultiTouchRouter, TouchTimestampClock, same_ts_touch_batch_len};
use mzd_protocol::{
    CarKey, INPUT_FLAG_STEALTH_DARK, INPUT_FLAG_WAKE_CONSUMED, INPUT_SOCK_FILE, InputClient,
    InputKind, InputPhase, MzdInputEvent, RotaryId,
};
use std::collections::VecDeque;
use std::io;
use std::os::unix::io::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const RECONNECT_POLL_MS: i32 = 150;
const CONNECT_ERR_LOG_INTERVAL: Duration = Duration::from_secs(5);
const MAX_UI_QUEUE_LEN: usize = 256;
const MAX_DRAIN_PER_WAKE: usize = 64;

fn should_skip_l1_input(flags: u8) -> bool {
    (flags & (INPUT_FLAG_WAKE_CONSUMED | INPUT_FLAG_STEALTH_DARK)) != 0
}

fn create_nonblocking_cloexec_pipe() -> io::Result<(OwnedFd, OwnedFd)> {
    let mut fds = [-1 as libc::c_int; 2];
    if unsafe { libc::pipe(fds.as_mut_ptr()) } != 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: `pipe()` succeeded and returned two freshly owned file descriptors.
    let rd = unsafe { OwnedFd::from_raw_fd(fds[0]) };
    let wr = unsafe { OwnedFd::from_raw_fd(fds[1]) };
    for fd in [rd.as_raw_fd(), wr.as_raw_fd()] {
        if unsafe { libc::fcntl(fd, libc::F_SETFD, libc::FD_CLOEXEC) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
        if flags < 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) } != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok((rd, wr))
}

fn signal_pipe(fd: RawFd) {
    let byte: [u8; 1] = [1];
    loop {
        let rc = unsafe { libc::write(fd, byte.as_ptr() as *const libc::c_void, 1) };
        if rc >= 0 {
            return;
        }
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            continue;
        }
        // EAGAIN / EWOULDBLOCK simply means the pipe already has a pending wakeup byte.
        return;
    }
}

fn drain_pipe(fd: RawFd) {
    let mut buf = [0u8; 64];
    loop {
        let rc = unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        if rc > 0 {
            if (rc as usize) < buf.len() {
                return;
            }
            continue;
        }
        if rc == 0 {
            return;
        }
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            continue;
        }
        return;
    }
}

struct CarPlayRtState {
    router: MultiTouchRouter,
    clock: TouchTimestampClock,
    hid: CarPlayHidState,
}

impl CarPlayRtState {
    fn new(initial_live_carplay: bool) -> Self {
        let mut hid = CarPlayHidState::default();
        let _ = hid.set_live(initial_live_carplay);
        Self {
            router: MultiTouchRouter::new(),
            clock: TouchTimestampClock::new(),
            hid,
        }
    }
}

struct SharedState {
    in_live_carplay: AtomicBool,
    stop: AtomicBool,
    hid_sender: Arc<CarPlayHidSender>,
    rt: Mutex<CarPlayRtState>,
    ui_queue: Mutex<VecDeque<MzdInputEvent>>,
    ui_dropped: AtomicU64,
    rt_forwarded_batches: AtomicU64,
    rt_forwarded_rotary: AtomicU64,
    rt_forwarded_buttons: AtomicU64,
}

impl SharedState {
    fn push_ui_events(&self, events: &[MzdInputEvent], wake_wr: RawFd) {
        if events.is_empty() {
            return;
        }
        let mut q = self.ui_queue.lock().unwrap_or_else(|e| e.into_inner());
        for &ev in events {
            if q.len() >= MAX_UI_QUEUE_LEN {
                // Prefer evicting an older Touch::Move rather than losing a Button or Touch edge.
                if let Some(pos) = q.iter().position(|e| {
                    e.kind == InputKind::Touch as u8 && e.phase == InputPhase::Move as u8
                }) {
                    let _ = q.remove(pos);
                } else {
                    let _ = q.pop_front();
                }
                let n = self.ui_dropped.fetch_add(1, Ordering::Relaxed) + 1;
                if n == 1 || n.is_multiple_of(64) {
                    crate::gl_warn!("GL_RT_INPUT_QUEUE_OVERFLOW: dropped_total={n}");
                }
            }
            q.push_back(ev);
        }
        drop(q);
        signal_pipe(wake_wr);
    }

    fn send_hid_report(&self, rep: CarPlayHidReport) {
        let mut wire_buf = [0u8; 32];
        let wire = rep.format_wire_buf(&mut wire_buf);
        self.hid_sender.send(wire);
    }

    fn release_active_carplay_inputs(&self, clear_hid_live: bool) -> Option<CarPlayHidReport> {
        let mut st = self.rt.lock().unwrap_or_else(|e| e.into_inner());
        if st.router.any_down() {
            if let Some(lift_pkt) = st.router.release_all_for_carplay() {
                self.hid_sender.send(&lift_pkt);
            }
        } else {
            st.router.reset();
        }
        let rel = if clear_hid_live {
            st.hid.set_live(false)
        } else if st.hid.any_held() {
            let r = st.hid.set_live(false);
            let _ = st
                .hid
                .set_live(self.in_live_carplay.load(Ordering::Acquire));
            r
        } else {
            None
        };
        if let Some(rep) = rel {
            self.send_hid_report(rep);
        }
        rel
    }

    fn handle_touch_batch_or_queue(&self, batch: &[MzdInputEvent], wake_wr: RawFd) {
        let mut st = self.rt.lock().unwrap_or_else(|e| e.into_inner());
        if self.in_live_carplay.load(Ordering::Acquire) {
            let ev_us = st.clock.resolve_us(batch[0].ts_ms, mono_now_ms());
            let mt = st.router.process_touch_batch(batch, ev_us, true, false);
            if let Some(ref pre) = mt.pre_up_hid {
                self.hid_sender.send(pre);
            }
            if let Some(ref pkt) = mt.primary_hid {
                self.hid_sender.send(pkt);
            }
            self.rt_forwarded_batches.fetch_add(1, Ordering::Relaxed);
            return;
        }
        drop(st);
        self.push_ui_events(batch, wake_wr);
    }

    fn handle_commander_rotary_or_queue(&self, ev: MzdInputEvent, wake_wr: RawFd) {
        let delta = i32::from(ev.x.clamp(-127, 127));
        if delta == 0 {
            return;
        }
        // Acquire `rt` barrier lock to serialize strictly against `set_live_carplay(false)` and
        // preserve authoritative held-button chords with zero atomic-mirror races.
        let st = self.rt.lock().unwrap_or_else(|e| e.into_inner());
        if self.in_live_carplay.load(Ordering::Acquire) {
            if let Some((rep, count)) = st.hid.handle_rotary(delta) {
                let mut wire_buf = [0u8; 32];
                let wire = rep.format_wire_buf(&mut wire_buf);
                for _ in 0..count {
                    self.hid_sender.send(wire);
                }
                self.rt_forwarded_rotary
                    .fetch_add(count as u64, Ordering::Relaxed);
            }
            return;
        }
        drop(st);
        self.push_ui_events(&[ev], wake_wr);
    }

    fn handle_carplay_button_or_queue(&self, ev: MzdInputEvent, key: CarKey, wake_wr: RawFd) {
        let mut st = self.rt.lock().unwrap_or_else(|e| e.into_inner());
        if self.in_live_carplay.load(Ordering::Acquire) {
            let pressed = ev.phase == InputPhase::Down as u8;
            if let CarPlayKeyResult::Send(rep) = st.hid.handle_key(key, pressed, Instant::now()) {
                self.send_hid_report(rep);
                self.rt_forwarded_buttons.fetch_add(1, Ordering::Relaxed);
            }
            return;
        }
        drop(st);
        self.push_ui_events(&[ev], wake_wr);
    }
}

/// Dedicated real-time `/run/mzd/input.sock` pump decoupling live CarPlay touch forwarding from
/// the 60 Hz DRM/KMS compositor loop.
pub struct RealtimeInputBridge {
    shared: Arc<SharedState>,
    wake_rd: OwnedFd,
    stop_wr: OwnedFd,
    worker: Option<JoinHandle<()>>,
}

impl RealtimeInputBridge {
    /// Spawn the `gl-input-rt` worker thread taking ownership of any already-connected `InputClient`.
    ///
    /// On failure (e.g. pipe/thread creation error), returns the error together with the original
    /// `Option<InputClient>` so the caller can fail loudly and fall back cleanly to 60 Hz draining.
    pub fn spawn(
        run_dir: PathBuf,
        initial_client: Option<InputClient>,
        hid_sender: Arc<CarPlayHidSender>,
        initial_live_carplay: bool,
    ) -> Result<Self, (io::Error, Option<InputClient>)> {
        let (wake_rd, wake_wr) = match create_nonblocking_cloexec_pipe() {
            Ok(p) => p,
            Err(e) => return Err((e, initial_client)),
        };
        let (stop_rd, stop_wr) = match create_nonblocking_cloexec_pipe() {
            Ok(p) => p,
            Err(e) => return Err((e, initial_client)),
        };

        let shared = Arc::new(SharedState {
            in_live_carplay: AtomicBool::new(initial_live_carplay),
            stop: AtomicBool::new(false),
            hid_sender,
            rt: Mutex::new(CarPlayRtState::new(initial_live_carplay)),
            ui_queue: Mutex::new(VecDeque::with_capacity(64)),
            ui_dropped: AtomicU64::new(0),
            rt_forwarded_batches: AtomicU64::new(0),
            rt_forwarded_rotary: AtomicU64::new(0),
            rt_forwarded_buttons: AtomicU64::new(0),
        });

        let worker_shared = Arc::clone(&shared);
        let sock_path = run_dir.join(INPUT_SOCK_FILE);
        // Wrap `initial_client` in a shared Option only for thread spawn so we can recover it if
        // `Builder::spawn` fails without losing the already-connected socket.
        let client_slot = Arc::new(Mutex::new(initial_client));
        let worker_client = Arc::clone(&client_slot);

        match thread::Builder::new()
            .name("gl-input-rt".into())
            .spawn(move || {
                let init_client = worker_client
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .take();
                run_rt_input_loop(sock_path, init_client, worker_shared, wake_wr, stop_rd);
            }) {
            Ok(handle) => Ok(Self {
                shared,
                wake_rd,
                stop_wr,
                worker: Some(handle),
            }),
            Err(e) => {
                let recovered = client_slot
                    .lock()
                    .unwrap_or_else(|err| err.into_inner())
                    .take();
                Err((e, recovered))
            }
        }
    }

    /// Raw FD that becomes readable (`POLLIN`) whenever non-CarPlay UI events enter `ui_queue`.
    pub fn wake_raw_fd(&self) -> RawFd {
        self.wake_rd.as_raw_fd()
    }

    /// Synchronize live CarPlay focus state atomically across touch, rotary, and pure-HID keys.
    ///
    /// - On `live == true`: marks `st.hid.set_live(true)` strictly BEFORE publishing
    ///   `in_live_carplay = true` with `Release` ordering so `gl-input-rt` can never observe
    ///   `in_live_carplay == true && !hid.live`.
    /// - On `live == false`: publishes `in_live_carplay = false` with `Release` ordering FIRST,
    ///   then acquires the `rt` barrier lock and emits any clean touch lift (`"T 0 ..."` /
    ///   `"MT <n> ... 0 ..."`) and `"K 0 0 0 0 0 0"` button release so zero in-flight `gl-input-rt`
    ///   packets can overtake teardown. Returns `Some(ALL_RELEASED)` iff a button release was sent.
    pub fn set_live_carplay(&self, live: bool) -> Option<CarPlayHidReport> {
        if live {
            let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
            let _ = st.hid.set_live(true);
            self.shared.in_live_carplay.store(true, Ordering::Release);
            None
        } else {
            let prev = self.shared.in_live_carplay.swap(false, Ordering::AcqRel);
            if prev {
                self.shared.release_active_carplay_inputs(true)
            } else {
                // Defensive cleanup if a contact or button was somehow left down while `!live`.
                let st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
                let needs_cleanup = st.router.any_down() || st.hid.any_held();
                drop(st);
                if needs_cleanup {
                    self.shared.release_active_carplay_inputs(true)
                } else {
                    let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
                    let _ = st.hid.set_live(false);
                    None
                }
            }
        }
    }

    /// Forward a pure CarPlay Commander key (`CommanderPush`/`Back`/D-pad) through the shared
    /// `CarPlayHidState` (used for local UDP `glctl` and any pre-focus queued `ui_queue` key).
    pub fn forward_carplay_key(
        &self,
        key: CarKey,
        pressed: bool,
        now: Instant,
    ) -> Option<CarPlayHidReport> {
        let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        if !self.shared.in_live_carplay.load(Ordering::Acquire) {
            return None;
        }
        if let CarPlayKeyResult::Send(rep) = st.hid.handle_key(key, pressed, now) {
            self.shared.send_hid_report(rep);
            Some(rep)
        } else {
            None
        }
    }

    /// Forward a CarPlay Commander rotary detent through the shared `CarPlayHidState` (used for
    /// local UDP `glctl knob` and any pre-focus queued `ui_queue` rotary event).
    pub fn forward_carplay_rotary(&self, delta: i32) -> Option<(CarPlayHidReport, usize)> {
        let st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        if !self.shared.in_live_carplay.load(Ordering::Acquire) {
            return None;
        }
        let (rep, count) = st.hid.handle_rotary(delta)?;
        let mut wire_buf = [0u8; 32];
        let wire = rep.format_wire_buf(&mut wire_buf);
        for _ in 0..count {
            self.shared.hid_sender.send(wire);
        }
        Some((rep, count))
    }

    /// Update the CarPlay AC Home bit (emitted by `ButtonRouter` short-press Home pulse) inside
    /// the shared `CarPlayHidState` so concurrent rotary/D-pad packets preserve held chords.
    pub fn set_carplay_home(&self, pressed: bool) -> Option<CarPlayHidReport> {
        let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        let rep = st.hid.set_home(pressed)?;
        self.shared.send_hid_report(rep);
        Some(rep)
    }

    /// Update the CarPlay AC Back bit (emitted by `ButtonRouter`) inside the shared `CarPlayHidState`.
    pub fn set_carplay_back(&self, pressed: bool) -> Option<CarPlayHidReport> {
        let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        let rep = st.hid.set_back(pressed)?;
        self.shared.send_hid_report(rep);
        Some(rep)
    }

    /// Drain all queued non-CarPlay UI events (Buttons, Rotary, native Touch) into `out`.
    ///
    /// Drains the self-pipe strictly BEFORE locking `ui_queue` so no concurrent wakeup byte from
    /// `gl-input-rt` can ever be lost.
    pub fn drain_for_ui(&self, out: &mut Vec<MzdInputEvent>) {
        out.clear();
        drain_pipe(self.wake_rd.as_raw_fd());
        let mut q = self
            .shared
            .ui_queue
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        while let Some(ev) = q.pop_front() {
            out.push(ev);
        }
    }

    /// Route a CarPlay touch batch through the shared `MultiTouchRouter` (e.g. if a touch queued
    /// right before CarPlay focus arrived on the main thread after `in_live_carplay` became true).
    pub fn forward_carplay_touch_batch(&self, batch: &[MzdInputEvent], fallback_now_ms: u64) {
        if batch.is_empty() {
            return;
        }
        let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        if !self.shared.in_live_carplay.load(Ordering::Acquire) {
            return;
        }
        let ev_us = st.clock.resolve_us(batch[0].ts_ms, fallback_now_ms);
        let mt = st.router.process_touch_batch(batch, ev_us, true, false);
        if let Some(ref pre) = mt.pre_up_hid {
            self.shared.hid_sender.send(pre);
        }
        if let Some(ref pkt) = mt.primary_hid {
            self.shared.hid_sender.send(pkt);
        }
    }

    /// Route a single-slot CarPlay touch (e.g. from local UDP `glctl touch`) through the exact
    /// same `MultiTouchRouter` so `set_live_carplay(false)` releases it cleanly too.
    pub fn forward_carplay_single_slot(
        &self,
        slot: u8,
        down: bool,
        x: u16,
        y: u16,
        fallback_now_ms: u64,
    ) {
        let mut st = self.shared.rt.lock().unwrap_or_else(|e| e.into_inner());
        if !self.shared.in_live_carplay.load(Ordering::Acquire) {
            return;
        }
        let ev_us = st.clock.resolve_us(0, fallback_now_ms);
        let mt = st
            .router
            .process_single_slot(slot, down, x, y, ev_us, true, false);
        if let Some(ref pre) = mt.pre_up_hid {
            self.shared.hid_sender.send(pre);
        }
        if let Some(ref pkt) = mt.primary_hid {
            self.shared.hid_sender.send(pkt);
        }
    }

    #[allow(dead_code)]
    pub fn rt_forwarded_batches(&self) -> u64 {
        self.shared.rt_forwarded_batches.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn rt_forwarded_rotary(&self) -> u64 {
        self.shared.rt_forwarded_rotary.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn rt_forwarded_buttons(&self) -> u64 {
        self.shared.rt_forwarded_buttons.load(Ordering::Relaxed)
    }
}

impl Drop for RealtimeInputBridge {
    fn drop(&mut self) {
        self.shared.in_live_carplay.store(false, Ordering::Release);
        self.shared.stop.store(true, Ordering::Release);
        signal_pipe(self.stop_wr.as_raw_fd());
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
        // Release any active CarPlay touch contacts and held buttons strictly after the worker
        // thread exits so a clean SIGTERM / shutdown mid-input never leaves stuck HID in `cprxd`.
        let _ = self.shared.release_active_carplay_inputs(true);
    }
}

fn run_rt_input_loop(
    sock_path: PathBuf,
    mut client: Option<InputClient>,
    shared: Arc<SharedState>,
    wake_wr: OwnedFd,
    stop_rd: OwnedFd,
) {
    let mut raw_batch: Vec<MzdInputEvent> = Vec::with_capacity(MAX_DRAIN_PER_WAKE);
    let wake_wr_fd = wake_wr.as_raw_fd();
    let stop_rd_fd = stop_rd.as_raw_fd();
    let mut last_connect_err_log: Option<Instant> = None;
    let mut suppressed_connect_errs: u64 = 0;

    while !shared.stop.load(Ordering::Acquire) {
        if client.is_none() {
            match InputClient::connect(&sock_path) {
                Ok(c) => {
                    if last_connect_err_log.is_some() {
                        crate::gl_log!(
                            "GL_RT_INPUT_RECONNECTED: path={} suppressed_errs={suppressed_connect_errs}",
                            sock_path.display()
                        );
                        last_connect_err_log = None;
                        suppressed_connect_errs = 0;
                    }
                    client = Some(c);
                }
                Err(e) => {
                    if !shared.stop.load(Ordering::Acquire) {
                        let now = Instant::now();
                        if last_connect_err_log.is_none_or(|prev| {
                            now.saturating_duration_since(prev) >= CONNECT_ERR_LOG_INTERVAL
                        }) {
                            crate::gl_warn!(
                                "GL_RT_INPUT_CONNECT_ERR: path={} err={e} suppressed={suppressed_connect_errs}",
                                sock_path.display()
                            );
                            last_connect_err_log = Some(now);
                            suppressed_connect_errs = 0;
                        } else {
                            suppressed_connect_errs = suppressed_connect_errs.saturating_add(1);
                        }
                    }
                    let mut pfd = [libc::pollfd {
                        fd: stop_rd_fd,
                        events: libc::POLLIN,
                        revents: 0,
                    }];
                    let _ = unsafe { libc::poll(pfd.as_mut_ptr(), 1, RECONNECT_POLL_MS) };
                    continue;
                }
            }
        }

        let Some(ref mut inp) = client else {
            continue;
        };

        // Drain any already-buffered packets first, then block in `poll()` until the next event
        // or shutdown signal (0% idle CPU, < 1 ms wake on LVDS touch arrival).
        raw_batch.clear();
        let mut disconnected = false;
        for _ in 0..MAX_DRAIN_PER_WAKE {
            match inp.try_recv() {
                Ok(Some(ev)) => raw_batch.push(ev),
                Ok(None) => break,
                Err(e) => {
                    if !shared.stop.load(Ordering::Acquire) {
                        crate::gl_warn!(
                            "GL_RT_INPUT_RECV_ERR: path={} err={e} (reconnecting)",
                            sock_path.display()
                        );
                    }
                    disconnected = true;
                    break;
                }
            }
        }

        if !raw_batch.is_empty() {
            dispatch_rt_batch(&raw_batch, &shared, wake_wr_fd);
            if !disconnected {
                // Immediately check if more packets arrived while dispatching before sleeping.
                continue;
            }
        }

        if disconnected {
            client = None;
            if shared.in_live_carplay.load(Ordering::Acquire) {
                let _ = shared.release_active_carplay_inputs(false);
            }
            continue;
        }

        let mut pfds = [
            libc::pollfd {
                fd: inp.raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: stop_rd_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, -1) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() != io::ErrorKind::Interrupted {
                thread::sleep(Duration::from_millis(5));
            }
            continue;
        }
        if (pfds[1].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            drain_pipe(stop_rd_fd);
            break;
        }
    }
}

fn dispatch_rt_batch(raw_batch: &[MzdInputEvent], shared: &SharedState, wake_wr_fd: RawFd) {
    let mut idx = 0;
    while idx < raw_batch.len() {
        let n = same_ts_touch_batch_len(&raw_batch[idx..]);
        let slice = &raw_batch[idx..idx + n];
        idx += n;

        if should_skip_l1_input(slice[0].flags) {
            continue;
        }
        if slice[0].kind == InputKind::Touch as u8 {
            shared.handle_touch_batch_or_queue(slice, wake_wr_fd);
        } else if slice[0].kind == InputKind::Rotary as u8
            && slice[0].code == RotaryId::Commander as u8
        {
            shared.handle_commander_rotary_or_queue(slice[0], wake_wr_fd);
        } else if slice[0].kind == InputKind::Button as u8
            && let Ok(key) = CarKey::try_from(slice[0].code)
            && CarPlayHidState::is_carplay_key(key)
        {
            shared.handle_carplay_button_or_queue(slice[0], key, wake_wr_fd);
        } else {
            shared.push_ui_events(slice, wake_wr_fd);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mzd_protocol::{CarKey, InputServer};
    use std::os::unix::net::UnixDatagram;
    use std::time::{Instant, SystemTime, UNIX_EPOCH};

    fn unique_tmp_dir(tag: &str) -> PathBuf {
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = PathBuf::from(format!("/tmp/gl-rt-inp-{tag}-{}-{ns}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn recv_hid_packets(sock: &UnixDatagram, expected: usize, timeout: Duration) -> Vec<String> {
        let deadline = Instant::now() + timeout;
        let mut out = Vec::new();
        let mut buf = [0u8; 256];
        while out.len() < expected && Instant::now() < deadline {
            match sock.recv(&mut buf) {
                Ok(n) => out.push(String::from_utf8_lossy(&buf[..n]).into_owned()),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(_) => break,
            }
        }
        out
    }

    fn wait_for_client(server: &mut InputServer, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            server.accept_ready();
            if server.client_count() > 0 {
                return;
            }
            thread::sleep(Duration::from_millis(2));
        }
        panic!("InputServer never accepted RealtimeInputBridge client");
    }

    #[test]
    fn rt_bridge_forwards_carplay_fling_and_2finger_pinch_while_main_thread_blocked_and_releases_on_exit()
     {
        let dir = unique_tmp_dir("carplay");
        let input_sock_path = dir.join(INPUT_SOCK_FILE);
        let hid_sock_path = dir.join("hid.sock");

        let mut server = InputServer::bind(&input_sock_path).expect("bind InputServer");
        let hid_rx = UnixDatagram::bind(&hid_sock_path).expect("bind mock hid.sock");
        hid_rx.set_nonblocking(true).unwrap();

        let hid_sender = Arc::new(CarPlayHidSender::open_at(hid_sock_path.clone()));
        let client = InputClient::connect(&input_sock_path).expect("connect InputClient");
        let bridge = RealtimeInputBridge::spawn(dir.clone(), Some(client), hid_sender, true)
            .unwrap_or_else(|(e, _)| panic!("spawn RealtimeInputBridge failed: {e}"));
        wait_for_client(&mut server, Duration::from_secs(1));

        // 1. Main thread DOES NOT CALL drain_for_ui() (simulating a blocked DRM VSync wait!):
        //    send a 100 Hz single-finger fling at 10 ms spacing and verify sub-25ms direct
        //    forwarding with every move preserved!
        let t0 = Instant::now();
        server.broadcast(&MzdInputEvent::touch(
            1_000,
            0,
            InputPhase::Down,
            200,
            240,
            1,
        ));
        server.broadcast(&MzdInputEvent::touch(
            1_010,
            0,
            InputPhase::Move,
            250,
            240,
            2,
        ));
        server.broadcast(&MzdInputEvent::touch(
            1_020,
            0,
            InputPhase::Move,
            310,
            240,
            3,
        ));
        server.broadcast(&MzdInputEvent::touch(1_030, 0, InputPhase::Up, 360, 240, 4));

        // Down(200) + Move(250) + Move(310) + PreUp(360) + Up(360) = 5 packets
        let fling_pkts = recv_hid_packets(&hid_rx, 5, Duration::from_millis(250));
        let fling_elapsed = t0.elapsed();
        assert_eq!(
            fling_pkts,
            vec![
                "T 1 200 240",
                "T 1 250 240",
                "T 1 310 240",
                "T 1 360 240",
                "T 0 360 240",
            ],
            "100 Hz fling must forward directly off VSync with zero dropped moves"
        );
        assert!(
            fling_elapsed < Duration::from_millis(100),
            "rt fling forwarding took {fling_elapsed:?}"
        );

        // 2. Simultaneous 2-finger pinch sharing ts_ms must emit atomic MT 2 packets with zero
        //    dropped slot 1 (even if socket delivery splits or coalesces the two contacts)!
        server.broadcast(&MzdInputEvent::touch(
            2_000,
            0,
            InputPhase::Down,
            300,
            240,
            5,
        ));
        server.broadcast(&MzdInputEvent::touch(
            2_000,
            1,
            InputPhase::Down,
            500,
            240,
            6,
        ));
        thread::sleep(Duration::from_millis(2));
        server.broadcast(&MzdInputEvent::touch(
            2_010,
            0,
            InputPhase::Move,
            240,
            240,
            7,
        ));
        server.broadcast(&MzdInputEvent::touch(
            2_010,
            1,
            InputPhase::Move,
            560,
            240,
            8,
        ));

        let deadline = Instant::now() + Duration::from_millis(250);
        let mut pinch_pkts = Vec::new();
        let mut buf = [0u8; 256];
        while Instant::now() < deadline {
            match hid_rx.recv(&mut buf) {
                Ok(n) => {
                    let pkt = String::from_utf8_lossy(&buf[..n]).into_owned();
                    let done = pkt == "MT 2 0 1 240 240 1 1 560 240";
                    pinch_pkts.push(pkt);
                    if done {
                        break;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(_) => break,
            }
        }
        assert!(
            pinch_pkts
                .iter()
                .any(|p| p == "MT 2 0 1 240 240 1 1 560 240"),
            "expected final 2-finger spread MT 2 packet, got {pinch_pkts:?}"
        );

        // 3. Leaving live CarPlay mid-touch must atomically release both contacts (`MT 2 ... 0 ...`)!
        bridge.set_live_carplay(false);
        let lift_pkts = recv_hid_packets(&hid_rx, 1, Duration::from_millis(250));
        assert_eq!(
            lift_pkts,
            vec!["MT 2 0 0 240 240 1 0 560 240"],
            "set_live_carplay(false) must emit clean multi-touch release immediately"
        );

        // 4. While !live_carplay, both Buttons AND Touch must route to ui_queue and wake wake_raw_fd!
        let mut ui_out = Vec::new();
        bridge.drain_for_ui(&mut ui_out);
        assert!(
            ui_out.is_empty(),
            "CarPlay touches must not leak into ui_queue"
        );

        server.broadcast(&MzdInputEvent::button(3_000, CarKey::Home, true, 9));
        server.broadcast(&MzdInputEvent::touch(
            3_005,
            0,
            InputPhase::Down,
            400,
            200,
            10,
        ));

        let mut pfd = [libc::pollfd {
            fd: bridge.wake_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        }];
        let rc = unsafe { libc::poll(pfd.as_mut_ptr(), 1, 250) };
        assert!(
            rc > 0,
            "wake_raw_fd must become POLLIN when UI events arrive"
        );

        // Allow both events to enqueue.
        let deadline = Instant::now() + Duration::from_millis(250);
        let mut collected = Vec::new();
        while collected.len() < 2 && Instant::now() < deadline {
            bridge.drain_for_ui(&mut ui_out);
            collected.append(&mut ui_out);
            if collected.len() < 2 {
                thread::sleep(Duration::from_millis(2));
            }
        }
        assert_eq!(collected.len(), 2);
        assert_eq!(collected[0].kind, InputKind::Button as u8);
        assert_eq!(collected[0].code, CarKey::Home as u8);
        assert_eq!(collected[1].kind, InputKind::Touch as u8);
        assert_eq!(collected[1].x, 400);

        // Zero stray HID packets while !live_carplay.
        assert!(recv_hid_packets(&hid_rx, 1, Duration::from_millis(20)).is_empty());

        // 5. Drop mid-touch (simulating SIGTERM during active CarPlay touch) joins cleanly in
        //    < 100 ms AND releases the active CarPlay contact (`T 0 ...`)!
        bridge.set_live_carplay(true);
        server.broadcast(&MzdInputEvent::touch(
            4_000,
            0,
            InputPhase::Down,
            350,
            260,
            11,
        ));
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["T 1 350 260"]
        );

        let drop_t0 = Instant::now();
        drop(bridge);
        assert!(
            drop_t0.elapsed() < Duration::from_millis(100),
            "Drop took {:?}",
            drop_t0.elapsed()
        );
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["T 0 350 260"],
            "Drop mid-touch must release active CarPlay contacts cleanly"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave14_rt_bridge_forwards_carplay_commander_rotary_off_vsync_with_held_buttons() {
        let dir = unique_tmp_dir("rotary");
        let input_sock_path = dir.join(INPUT_SOCK_FILE);
        let hid_sock_path = dir.join("hid.sock");

        let mut server = InputServer::bind(&input_sock_path).expect("bind InputServer");
        let hid_rx = UnixDatagram::bind(&hid_sock_path).expect("bind mock hid.sock");
        hid_rx.set_nonblocking(true).unwrap();

        let hid_sender = Arc::new(CarPlayHidSender::open_at(hid_sock_path.clone()));
        let client = InputClient::connect(&input_sock_path).expect("connect InputClient");
        let bridge = RealtimeInputBridge::spawn(dir.clone(), Some(client), hid_sender, true)
            .unwrap_or_else(|(e, _)| panic!("spawn RealtimeInputBridge failed: {e}"));
        wait_for_client(&mut server, Duration::from_secs(1));

        // 1. Main thread DOES NOT call `drain_for_ui()` (simulating blocked DRM VSync wait):
        //    Commander rotary detents (+1, -2) forward straight to hid.sock in < 25 ms!
        let t0 = Instant::now();
        server.broadcast(&MzdInputEvent::rotary(1_000, RotaryId::Commander, 1, 1));
        server.broadcast(&MzdInputEvent::rotary(1_010, RotaryId::Commander, -2, 2));
        let pkts = recv_hid_packets(&hid_rx, 3, Duration::from_millis(250));
        assert!(
            t0.elapsed() < Duration::from_millis(100),
            "rt rotary forwarding took {:?}",
            t0.elapsed()
        );
        assert_eq!(
            pkts,
            vec!["K 0 0 0 0 0 1", "K 0 0 0 0 0 -1", "K 0 0 0 0 0 -1"]
        );
        assert_eq!(bridge.rt_forwarded_rotary(), 3);

        // Held Commander button in shared CarPlayHidState is preserved across real-time rotary clicks!
        server.broadcast(&MzdInputEvent::button(
            1_015,
            CarKey::CommanderPush,
            true,
            3,
        ));
        server.broadcast(&MzdInputEvent::rotary(1_020, RotaryId::Commander, 1, 4));
        assert_eq!(
            recv_hid_packets(&hid_rx, 2, Duration::from_millis(250)),
            vec!["K 1 0 0 0 0 0", "K 1 0 0 0 0 1"]
        );

        // Zero CarPlay rotary or pure-HID button events leak into ui_queue!
        let mut ui_out = Vec::new();
        bridge.drain_for_ui(&mut ui_out);
        assert!(ui_out.is_empty());

        // 2. While `!in_live_carplay`, set_live_carplay(false) releases held CommanderPush cleanly
        //    and subsequent Commander rotary routes to `ui_queue` and wakes `wake_raw_fd`!
        assert_eq!(
            bridge.set_live_carplay(false),
            Some(CarPlayHidReport::ALL_RELEASED)
        );
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["K 0 0 0 0 0 0"]
        );
        server.broadcast(&MzdInputEvent::rotary(2_000, RotaryId::Commander, 1, 5));
        let deadline = Instant::now() + Duration::from_millis(250);
        while ui_out.is_empty() && Instant::now() < deadline {
            bridge.drain_for_ui(&mut ui_out);
            if ui_out.is_empty() {
                thread::sleep(Duration::from_millis(2));
            }
        }
        assert_eq!(ui_out.len(), 1);
        assert_eq!(ui_out[0].kind, InputKind::Rotary as u8);
        assert_eq!(ui_out[0].code, RotaryId::Commander as u8);
        assert_eq!(ui_out[0].x, 1);
        assert!(recv_hid_packets(&hid_rx, 1, Duration::from_millis(20)).is_empty());

        drop(bridge);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave16b_rt_bridge_forwards_6_carplay_buttons_off_vsync_keeps_mode_keys_on_ui_and_releases_on_exit()
     {
        let dir = unique_tmp_dir("buttons");
        let input_sock_path = dir.join(INPUT_SOCK_FILE);
        let hid_sock_path = dir.join("hid.sock");

        let mut server = InputServer::bind(&input_sock_path).expect("bind InputServer");
        let hid_rx = UnixDatagram::bind(&hid_sock_path).expect("bind mock hid.sock");
        hid_rx.set_nonblocking(true).unwrap();

        let hid_sender = Arc::new(CarPlayHidSender::open_at(hid_sock_path.clone()));
        let client = InputClient::connect(&input_sock_path).expect("connect InputClient");
        let bridge = RealtimeInputBridge::spawn(dir.clone(), Some(client), hid_sender, true)
            .unwrap_or_else(|(e, _)| panic!("spawn RealtimeInputBridge failed: {e}"));
        wait_for_client(&mut server, Duration::from_secs(1));

        // 1. All 6 pure CarPlay HID keys forward directly off VSync without draining ui_queue.
        let t0 = Instant::now();
        let seq_cases = [
            (CarKey::CommanderPush, "K 1 0 0 0 0 0"),
            (CarKey::Back, "K 0 1 0 0 0 0"),
            (CarKey::CommanderLeft, "K 0 0 0 -127 0 0"),
            (CarKey::CommanderRight, "K 0 0 0 127 0 0"),
            (CarKey::CommanderUp, "K 0 0 0 0 -127 0"),
            (CarKey::CommanderDown, "K 0 0 0 0 127 0"),
        ];
        let mut seq = 1u32;
        for (key, expected_down) in seq_cases {
            server.broadcast(&MzdInputEvent::button(1_000 + seq, key, true, seq));
            seq += 1;
            server.broadcast(&MzdInputEvent::button(1_000 + seq, key, false, seq));
            seq += 1;
            let pkts = recv_hid_packets(&hid_rx, 2, Duration::from_millis(250));
            assert_eq!(
                pkts,
                vec![expected_down, "K 0 0 0 0 0 0"],
                "key {key:?} must forward Down + Up directly off VSync"
            );
        }
        assert!(
            t0.elapsed() < Duration::from_millis(200),
            "6-button off-VSync roundtrip took {:?}",
            t0.elapsed()
        );
        assert_eq!(bridge.rt_forwarded_buttons(), 12);

        // 2. Rapid duplicate press of the SAME key within 35 ms is debounced (zero double-tap).
        server.broadcast(&MzdInputEvent::button(
            2_000,
            CarKey::CommanderPush,
            true,
            seq,
        ));
        seq += 1;
        server.broadcast(&MzdInputEvent::button(
            2_002,
            CarKey::CommanderPush,
            false,
            seq,
        ));
        seq += 1;
        server.broadcast(&MzdInputEvent::button(
            2_005,
            CarKey::CommanderPush,
            true,
            seq,
        ));
        seq += 1;
        assert_eq!(
            recv_hid_packets(&hid_rx, 2, Duration::from_millis(250)),
            vec!["K 1 0 0 0 0 0", "K 0 0 0 0 0 0"]
        );
        assert!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(25)).is_empty(),
            "duplicate press inside 35 ms debounce window must be dropped"
        );

        // 3. Mode-arbitrated keys (Home/Nav/Music/Favorites) ALWAYS stay on ui_queue for ButtonRouter!
        let mut ui_out = Vec::new();
        bridge.drain_for_ui(&mut ui_out);
        assert!(
            ui_out.is_empty(),
            "pure CarPlay HID keys must not leak to ui_queue"
        );

        for key in [CarKey::Home, CarKey::Nav, CarKey::Music, CarKey::Favorites] {
            server.broadcast(&MzdInputEvent::button(3_000 + seq, key, true, seq));
            seq += 1;
        }
        let deadline = Instant::now() + Duration::from_millis(250);
        let mut collected = Vec::new();
        while collected.len() < 4 && Instant::now() < deadline {
            bridge.drain_for_ui(&mut ui_out);
            collected.append(&mut ui_out);
            if collected.len() < 4 {
                thread::sleep(Duration::from_millis(2));
            }
        }
        let codes: Vec<u8> = collected.iter().map(|e| e.code).collect();
        assert_eq!(
            codes,
            vec![
                CarKey::Home as u8,
                CarKey::Nav as u8,
                CarKey::Music as u8,
                CarKey::Favorites as u8,
            ]
        );
        assert!(recv_hid_packets(&hid_rx, 1, Duration::from_millis(20)).is_empty());

        // 4. Reverse / CarPlay exit mid-hold releases held button cleanly (`K 0 0 0 0 0 0`), and
        //    subsequent key release while `!in_live_carplay` routes to ui_queue with zero stuck HID.
        thread::sleep(Duration::from_millis(40)); // past 35 ms debounce for Back
        server.broadcast(&MzdInputEvent::button(4_000, CarKey::Back, true, seq));
        seq += 1;
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["K 0 1 0 0 0 0"]
        );
        // Simulate ButtonRouter AC Home pulse concurrent with held Back -> preserves both bits!
        assert!(bridge.set_carplay_home(true).is_some());
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["K 0 1 1 0 0 0"]
        );
        assert_eq!(
            bridge.set_live_carplay(false),
            Some(CarPlayHidReport::ALL_RELEASED)
        );
        assert_eq!(
            recv_hid_packets(&hid_rx, 1, Duration::from_millis(250)),
            vec!["K 0 0 0 0 0 0"]
        );

        // Key-up after exit routes to ui_queue, zero stray HID.
        server.broadcast(&MzdInputEvent::button(4_050, CarKey::Back, false, seq));
        seq += 1;
        let deadline = Instant::now() + Duration::from_millis(250);
        collected.clear();
        while collected.is_empty() && Instant::now() < deadline {
            bridge.drain_for_ui(&mut ui_out);
            collected.append(&mut ui_out);
            if collected.is_empty() {
                thread::sleep(Duration::from_millis(2));
            }
        }
        assert_eq!(collected.len(), 1);
        assert_eq!(collected[0].code, CarKey::Back as u8);
        assert_eq!(collected[0].phase, InputPhase::Up as u8);
        assert!(recv_hid_packets(&hid_rx, 1, Duration::from_millis(20)).is_empty());

        // 5. Re-entering CarPlay while a native key was pressed before entry -> key-up inside
        //    CarPlay produces NoChange (zero spurious release packet!).
        assert_eq!(bridge.set_live_carplay(true), None);
        server.broadcast(&MzdInputEvent::button(
            5_000,
            CarKey::CommanderPush,
            false,
            seq,
        ));
        assert!(recv_hid_packets(&hid_rx, 1, Duration::from_millis(30)).is_empty());

        drop(bridge);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
