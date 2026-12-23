// SPDX-License-Identifier: GPL-3.0-or-later
//! Real bound Unix `SOCK_DGRAM` (`hid.sock`) boundary integration tests (`aeharding/mzd-kit#33` Pillar 3).
//!
//! Exercises the real `/run/mzd/input.sock` -> `RealtimeInputBridge` / `CarPlayHidState` /
//! `MultiTouchRouter` -> `CarPlayHidSender` -> real bound `UnixDatagram` (`hid.sock`) path with
//! zero mocks on the socket boundary:
//! 1. Touch fling hardware `evdev` timestamp preservation (`inp.ts_ms` untouched by 60 Hz frame clock).
//! 2. Multi-touch 2-finger pinch (`MT`) datagrams.
//! 3. Commander knob `K` reports (rotary detents + held button chords + release).
//! 4. Mid-touch & mid-button exit release (`set_live_carplay(false)` emits clean lift + `K 0 0 0 0 0 0`).
//! 5. Rate-limited fail-loud error accounting on missing/disconnected peer + zero-loss recovery.

use greenlight_daemon::carplay_hid::{CarPlayHidReport, CarPlayHidSender, CarPlayHidState};
use greenlight_daemon::realtime_input::RealtimeInputBridge;
use mzd_protocol::{CarKey, INPUT_SOCK_FILE, InputClient, InputPhase, InputServer, MzdInputEvent};
use std::fs;
use std::os::unix::net::UnixDatagram;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("glh-{tag}-{}-{seq}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn recv_dgrams(rx: &UnixDatagram, min_count: usize, timeout: Duration) -> Vec<String> {
    let mut out = Vec::new();
    let deadline = Instant::now() + timeout;
    let mut buf = [0u8; 256];
    let _ = rx.set_read_timeout(Some(Duration::from_millis(20)));
    while Instant::now() < deadline {
        match rx.recv(&mut buf) {
            Ok(n) => {
                out.push(String::from_utf8_lossy(&buf[..n]).into_owned());
                if out.len() >= min_count {
                    // Drain any immediately queued companion datagrams (e.g. `pre_up_hid` + `T 0`).
                    let _ = rx.set_read_timeout(Some(Duration::from_millis(15)));
                    while let Ok(m) = rx.recv(&mut buf) {
                        out.push(String::from_utf8_lossy(&buf[..m]).into_owned());
                    }
                    break;
                }
            }
            Err(_) => {
                if out.len() >= min_count {
                    break;
                }
            }
        }
    }
    out
}

fn spawn_rt_input_fixture(
    tag: &str,
    initial_live_carplay: bool,
) -> (
    TempDirGuard,
    InputServer,
    UnixDatagram,
    Arc<CarPlayHidSender>,
    RealtimeInputBridge,
) {
    let tmp = TempDirGuard::new(tag);
    let mzd_dir = tmp.path().join("mzd");
    let cprx_dir = tmp.path().join("cprxd");
    fs::create_dir_all(&mzd_dir).unwrap();
    fs::create_dir_all(&cprx_dir).unwrap();

    let inp_sock = mzd_dir.join(INPUT_SOCK_FILE);
    let mut inp_srv = InputServer::bind(&inp_sock).expect("bind input.sock");
    let inp_cli = InputClient::connect(&inp_sock).expect("connect input.sock");
    assert!(
        inp_srv.accept_ready() >= 1,
        "input server must accept client connection"
    );

    let hid_sock = cprx_dir.join("hid.sock");
    let hid_rx = UnixDatagram::bind(&hid_sock).expect("bind hid.sock");
    let hid_sender = Arc::new(CarPlayHidSender::open_at(hid_sock));

    let bridge = RealtimeInputBridge::spawn(
        mzd_dir,
        Some(inp_cli),
        Arc::clone(&hid_sender),
        initial_live_carplay,
    )
    .unwrap_or_else(|(e, _)| panic!("spawn RealtimeInputBridge: {e}"));

    (tmp, inp_srv, hid_rx, hid_sender, bridge)
}

#[test]
fn hid_sock_touch_fling_preserves_evdev_timestamps_over_real_unix_dgram() {
    let (_tmp, mut inp_srv, hid_rx, hid_sender, _bridge) = spawn_rt_input_fixture("fl", true);

    // Emit a fast single-burst 100 Hz swipe (10 ms hardware evdev timestamps inside a single
    // ~1 ms wall-clock burst!). If timestamps were overwritten by a 60 Hz frame clock, velocity
    // would collapse or synthesize a bogus `dt = 0`; preserving `inp.ts_ms` yields crisp `T 1`
    // move progression followed by clean `T 0` lift over the real bound `hid.sock`.
    let events = [
        MzdInputEvent::touch(1_000, 0, InputPhase::Down, 120, 240, 1),
        MzdInputEvent::touch(1_010, 0, InputPhase::Move, 220, 240, 2),
        MzdInputEvent::touch(1_020, 0, InputPhase::Move, 340, 240, 3),
        MzdInputEvent::touch(1_030, 0, InputPhase::Up, 460, 240, 4),
    ];
    for ev in events {
        inp_srv.broadcast(&ev);
    }

    let pkts = recv_dgrams(&hid_rx, 4, Duration::from_secs(2));
    assert!(
        pkts.len() >= 4,
        "expected >= 4 touch fling HID datagrams over real hid.sock, got: {pkts:?}"
    );
    assert_eq!(pkts[0], "T 1 120 240");
    assert!(
        pkts.iter().any(|p| p == "T 1 220 240"),
        "missing intermediate move 1 in {pkts:?}"
    );
    assert!(
        pkts.iter().any(|p| p == "T 1 340 240"),
        "missing intermediate move 2 in {pkts:?}"
    );
    // Final packet must be the clean lift at the fling endpoint (with optional pre_up_hid T 1
    // right before T 0 when touch velocity warrants pre-up smoothing).
    assert_eq!(
        pkts.last().map(String::as_str),
        Some("T 0 460 240"),
        "fling must end with clean T 0 lift at final coordinates, got: {pkts:?}"
    );
    assert_eq!(hid_sender.send_err_count(), 0);
}

#[test]
fn hid_sock_multitouch_pinch_emits_real_mt_dgrams() {
    let (_tmp, mut inp_srv, hid_rx, hid_sender, _bridge) = spawn_rt_input_fixture("mt", true);

    // Two-finger pinch-out gesture: slot 0 + slot 1 down -> move outward -> lift both.
    let seq = [
        MzdInputEvent::touch(2_000, 0, InputPhase::Down, 300, 240, 10),
        MzdInputEvent::touch(2_000, 1, InputPhase::Down, 500, 240, 11),
        MzdInputEvent::touch(2_016, 0, InputPhase::Move, 220, 240, 12),
        MzdInputEvent::touch(2_016, 1, InputPhase::Move, 580, 240, 13),
        MzdInputEvent::touch(2_032, 0, InputPhase::Up, 220, 240, 14),
        MzdInputEvent::touch(2_032, 1, InputPhase::Up, 580, 240, 15),
    ];
    for ev in seq {
        inp_srv.broadcast(&ev);
    }

    let pkts = recv_dgrams(&hid_rx, 3, Duration::from_secs(2));
    assert!(
        pkts.iter().any(|p| p.starts_with("MT 2 ")
            && p.contains("0 1 220 240")
            && p.contains("1 1 580 240")),
        "expected 2-finger pinch MT datagram with both active slots, got: {pkts:?}"
    );
    assert!(
        pkts.last()
            .is_some_and(|p| p.starts_with("T 0 ") || (p.starts_with("MT ") && p.contains(" 0 "))),
        "expected clean final lift datagram after both fingers lift, got: {pkts:?}"
    );
    assert_eq!(hid_sender.send_err_count(), 0);
}

#[test]
fn hid_sock_commander_knob_chords_and_rotary_detents_over_real_unix_dgram() {
    let (_tmp, _inp_srv, hid_rx, hid_sender, bridge) = spawn_rt_input_fixture("kb", true);

    let now = Instant::now();
    // Press CommanderPush + CommanderLeft chord, spin rotary +2, then release both keys.
    let rep_sel = bridge
        .forward_carplay_key(CarKey::CommanderPush, true, now)
        .expect("CommanderPush down must emit K report");
    assert_eq!(rep_sel.format_wire(), "K 1 0 0 0 0 0");

    let rep_left = bridge
        .forward_carplay_key(CarKey::CommanderLeft, true, now + Duration::from_millis(50))
        .expect("CommanderLeft down must preserve sel chord");
    assert_eq!(rep_left.format_wire(), "K 1 0 0 -127 0 0");

    let (rep_rot, cnt) = bridge
        .forward_carplay_rotary(2)
        .expect("rotary +2 while live must emit 2 K detents");
    assert_eq!(cnt, 2);
    assert_eq!(rep_rot.format_wire(), "K 1 0 0 -127 0 1");

    let _ = bridge.forward_carplay_key(
        CarKey::CommanderLeft,
        false,
        now + Duration::from_millis(100),
    );
    let _ = bridge.forward_carplay_key(
        CarKey::CommanderPush,
        false,
        now + Duration::from_millis(120),
    );

    let pkts = recv_dgrams(&hid_rx, 6, Duration::from_secs(2));
    assert_eq!(
        pkts,
        vec![
            "K 1 0 0 0 0 0",
            "K 1 0 0 -127 0 0",
            "K 1 0 0 -127 0 1",
            "K 1 0 0 -127 0 1",
            "K 1 0 0 0 0 0",
            "K 0 0 0 0 0 0",
        ]
    );
    assert_eq!(hid_sender.send_err_count(), 0);
}

#[test]
fn hid_sock_mid_touch_and_mid_key_exit_emits_clean_lift_and_release() {
    let (_tmp, mut inp_srv, hid_rx, hid_sender, bridge) = spawn_rt_input_fixture("ex", true);

    // Hold a touch contact AND a CommanderPush key while CarPlay is live.
    inp_srv.broadcast(&MzdInputEvent::touch(
        3_000,
        0,
        InputPhase::Down,
        400,
        240,
        20,
    ));
    let down_pkts = recv_dgrams(&hid_rx, 1, Duration::from_secs(2));
    assert_eq!(down_pkts, vec!["T 1 400 240"]);

    let key_rep = bridge
        .forward_carplay_key(CarKey::CommanderPush, true, Instant::now())
        .expect("CommanderPush down");
    assert_eq!(key_rep.format_wire(), "K 1 0 0 0 0 0");
    let key_pkts = recv_dgrams(&hid_rx, 1, Duration::from_secs(2));
    assert_eq!(key_pkts, vec!["K 1 0 0 0 0 0"]);

    // Abrupt CarPlay exit (e.g. FMVSS 111 Reverse preemption or Home switch): MUST emit clean
    // touch lift (`T 0 400 240`) AND `K 0 0 0 0 0 0` over real `hid.sock` so iOS never sticks!
    let released_knob = bridge.set_live_carplay(false);
    assert_eq!(released_knob, Some(CarPlayHidReport::ALL_RELEASED));

    let exit_pkts = recv_dgrams(&hid_rx, 2, Duration::from_secs(2));
    assert!(
        exit_pkts.iter().any(|p| p == "T 0 400 240"),
        "mid-touch CarPlay exit must emit clean T 0 lift over hid.sock, got: {exit_pkts:?}"
    );
    assert!(
        exit_pkts.iter().any(|p| p == "K 0 0 0 0 0 0"),
        "mid-button CarPlay exit must emit clean K 0 0 0 0 0 0 release over hid.sock, got: {exit_pkts:?}"
    );
    assert_eq!(hid_sender.send_err_count(), 0);
}

#[test]
fn hid_sock_missing_and_disconnected_peer_rate_limits_fail_loud_and_recovers() {
    let tmp = TempDirGuard::new("err");
    let sock_path = tmp.path().join("hid.sock");

    // 1. Missing socket: 20 rapid sends fail loudly (count=20) while rate-limiting logs (19 suppressed).
    let sender = CarPlayHidSender::open_at(sock_path.clone());
    for _ in 0..20 {
        assert!(!sender.send("K 0 0 0 0 0 1"));
    }
    assert_eq!(sender.send_err_count(), 20);
    assert_eq!(sender.suppressed_err_count(), 19);

    // 2. Peer binds -> immediate recovery with zero new errors!
    let rx1 = UnixDatagram::bind(&sock_path).expect("bind hid.sock");
    let mut state = CarPlayHidState::default();
    let _ = state.set_live(true);
    let rep = state.current_report(1);
    assert!(sender.send(&rep.format_wire()));
    let got = recv_dgrams(&rx1, 1, Duration::from_secs(1));
    assert_eq!(got, vec!["K 0 0 0 0 0 1"]);
    assert_eq!(sender.send_err_count(), 20);

    // 3. Peer disconnects/unlinks mid-session -> subsequent sends fail loudly and increment error count.
    drop(rx1);
    let _ = fs::remove_file(&sock_path);
    for _ in 0..5 {
        assert!(!sender.send("T 1 320 200"));
    }
    assert_eq!(sender.send_err_count(), 25);

    // 4. Peer re-binds (cprxd restart) -> automatic symlink-safe reconnect delivers immediately!
    let rx2 = UnixDatagram::bind(&sock_path).expect("re-bind hid.sock");
    thread::sleep(Duration::from_millis(5));
    assert!(sender.send("T 1 320 200"));
    let got2 = recv_dgrams(&rx2, 1, Duration::from_secs(1));
    assert_eq!(got2, vec!["T 1 320 200"]);
    assert_eq!(sender.send_err_count(), 25);
}
