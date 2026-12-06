//! Race-Free Active Bluetooth Page & Auto-Reconnect Scheduler (Issue #3).
//!
//! Actively pages the last-paired iPhone MAC address the millisecond `hci0` becomes ready,
//! eliminating the 1.5-3.5 s passive BT inquiry/reconnect delay on Wireless CarPlay startup.
//!
//! ## Race-Free Guarantees
//! - **Single in-flight page:** Never issues a second concurrent `connect` while one is active.
//! - **`br-connection-busy` / `InProgress` yield:** When BlueZ reports contention (usually
//!   because the iPhone is simultaneously initiating an inbound ACL connection), yields for
//!   `busy_retry_delay_ms` without thrashing HCI or burning permanent failure retries.
//! - **Immediate inbound / Wi-Fi yield:** If the iPhone connects inbound over BT ACL or
//!   establishes CarPlay Wi-Fi/TCP while paging or backing off, cancels pending retries
//!   immediately and transitions to a clean terminal connected state.
//! - **Permanent-failure stop:** Stops immediately on `AuthOrPairFailed` (e.g., user tapped
//!   "Forget This Car" on iPhone) instead of retry-storming.

use serde::{Deserialize, Serialize};
use std::fmt;

/// Validated canonical Bluetooth MAC address (`AA:BB:CC:DD:EE:FF`).
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct MacAddr([u8; 6]);

impl MacAddr {
    /// Parse a colon- or hyphen-separated MAC address string (case-insensitive).
    pub fn parse(input: &str) -> Result<Self, String> {
        let trimmed = input.trim();
        // P2-2: fast length & ASCII pre-check before splitting/allocating.
        if trimmed.len() != 17 || !trimmed.is_ascii() {
            return Err(format!("invalid Bluetooth MAC address: '{trimmed}'"));
        }
        let sep = if trimmed.as_bytes()[2] == b':' {
            ':'
        } else if trimmed.as_bytes()[2] == b'-' {
            '-'
        } else {
            return Err(format!("invalid Bluetooth MAC address: '{trimmed}'"));
        };
        let parts: Vec<&str> = trimmed.split(sep).collect();
        if parts.len() != 6 {
            return Err(format!("invalid Bluetooth MAC address: '{trimmed}'"));
        }
        let mut bytes = [0u8; 6];
        for (i, part) in parts.iter().enumerate() {
            if part.len() != 2 {
                return Err(format!("invalid MAC octet '{part}' in '{trimmed}'"));
            }
            bytes[i] = u8::from_str_radix(part, 16)
                .map_err(|_| format!("non-hex MAC octet '{part}' in '{trimmed}'"))?;
        }
        if bytes == [0; 6] || bytes == [0xFF; 6] {
            return Err(format!(
                "degenerate Bluetooth MAC address rejected: '{trimmed}'"
            ));
        }
        Ok(Self(bytes))
    }

    pub fn octets(&self) -> [u8; 6] {
        self.0
    }

    /// Format as BlueZ D-Bus object path suffix (`dev_AA_BB_CC_DD_EE_FF`).
    pub fn bluez_dbus_object(&self) -> String {
        format!(
            "/org/bluez/hci0/dev_{:02X}_{:02X}_{:02X}_{:02X}_{:02X}_{:02X}",
            self.0[0], self.0[1], self.0[2], self.0[3], self.0[4], self.0[5]
        )
    }
}

impl fmt::Display for MacAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            self.0[0], self.0[1], self.0[2], self.0[3], self.0[4], self.0[5]
        )
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BtPageConfig {
    /// Stepped backoff delays (ms) before each page attempt (index 0 = first attempt delay).
    pub backoff_schedule_ms: Vec<u64>,
    /// Delay (ms) to yield when BlueZ returns `br-connection-busy` or `InProgress`.
    pub busy_retry_delay_ms: u64,
    /// Maximum number of consecutive `BusyOrInProgress` yields before counting as an attempt.
    pub max_busy_yields: u32,
    /// Watchdog timeout (ms) for a hung in-flight page attempt.
    pub in_flight_timeout_ms: u64,
    /// Whether to disable Wi-Fi/BT 2.4 GHz coex starvation guard during active paging.
    pub enable_bt_coex_priority: bool,
}

impl Default for BtPageConfig {
    fn default() -> Self {
        Self {
            backoff_schedule_ms: vec![0, 650, 1_300, 2_200, 3_200],
            busy_retry_delay_ms: 900,
            max_busy_yields: 4,
            in_flight_timeout_ms: 4_500,
            enable_bt_coex_priority: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum BtPageOutcome {
    /// Outbound BT ACL / CarPlay iAP2 profile connected successfully.
    Succeeded,
    /// BlueZ reported `br-connection-busy` or `org.bluez.Error.InProgress`.
    BusyOrInProgress,
    /// HCI Page Timeout (phone out of range, BT off, or momentarily missed page scan).
    PageTimeout,
    /// Target device not paired or adapter unavailable.
    DeviceNotAvailable,
    /// Pairing/authentication failed (user forgot device on iPhone).
    AuthOrPairFailed,
    /// Transient transport/D-Bus error.
    TransportError(String),
}

impl BtPageOutcome {
    /// Classify raw BlueZ / `bluetoothctl` / D-Bus stderr output into a structured outcome.
    pub fn from_bluez_output(success: bool, output: &str) -> Self {
        let low = output.to_ascii_lowercase();
        if success || low.contains("connection successful") || low.contains("already connected") {
            return Self::Succeeded;
        }
        if low.contains("br-connection-busy")
            || low.contains("inprogress")
            || low.contains("in progress")
            || low.contains("operation already in progress")
        {
            return Self::BusyOrInProgress;
        }
        if low.contains("page-timeout")
            || low.contains("page timeout")
            || low.contains("host is down")
            || low.contains("br-connection-create-socket")
            || low.contains("timed out")
        {
            return Self::PageTimeout;
        }
        if low.contains("authenticationfailed")
            || low.contains("authentication failed")
            || low.contains("br-connection-key-missing")
            || low.contains("key missing")
            || low.contains("pairing")
        {
            return Self::AuthOrPairFailed;
        }
        if low.contains("not available")
            || low.contains("not found")
            || low.contains("unknownobject")
            || low.contains("no default controller")
        {
            return Self::DeviceNotAvailable;
        }
        Self::TransportError(output.trim().to_string())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum BtPageState {
    Idle,
    WaitingForHci,
    Paging {
        attempt: usize,
        started_ms: u64,
    },
    Backoff {
        next_attempt: usize,
        retry_at_ms: u64,
        busy_yields: u32,
    },
    ConnectedOutbound,
    ConnectedInbound,
    YieldedToCarPlayWifi,
    Exhausted {
        attempts: usize,
        reason: String,
    },
    Stopped,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum BtPageEvent {
    /// Activate paging toward `target` (typically last-paired iPhone).
    Start { target: MacAddr },
    /// `hci0` adapter came online and is powered up.
    HciReady,
    /// `hci0` adapter went down or reset.
    HciDown,
    /// Result of the currently in-flight outbound page attempt.
    PageResult(BtPageOutcome),
    /// iPhone initiated an inbound BT ACL connection (race winner!).
    InboundAclConnected { mac: MacAddr },
    /// CarPlay Wi-Fi / TCP control channel is already connected — BT paging no longer needed.
    CarPlayWifiConnected,
    /// Stop paging (e.g., pre-wake timeout or shutdown).
    Stop,
    /// Monotonic clock tick.
    Tick,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum BtPageAction {
    /// Configure 2.4 GHz Wi-Fi/BT coexistence priority while paging.
    SetBtCoexPriority { enabled: bool },
    /// Execute a single non-overlapping outbound BlueZ connect/page to `target`.
    IssuePage { target: MacAddr, attempt: usize },
    /// Cancel an in-flight outbound page (e.g., watchdog timeout or shutdown).
    CancelPage { target: MacAddr },
}

/// Deterministic, race-free active Bluetooth page scheduler.
#[derive(Debug, Clone)]
pub struct BtPageScheduler {
    config: BtPageConfig,
    state: BtPageState,
    target: Option<MacAddr>,
    hci_ready: bool,
    attempts_issued: usize,
    busy_yields: u32,
    coex_boost_active: bool,
}

impl BtPageScheduler {
    pub fn new(config: BtPageConfig) -> Self {
        Self {
            config,
            state: BtPageState::Idle,
            target: None,
            hci_ready: false,
            attempts_issued: 0,
            busy_yields: 0,
            coex_boost_active: false,
        }
    }

    pub fn state(&self) -> &BtPageState {
        &self.state
    }

    pub fn target(&self) -> Option<&MacAddr> {
        self.target.as_ref()
    }

    pub fn attempts_issued(&self) -> usize {
        self.attempts_issued
    }

    pub fn is_connected_or_yielded(&self) -> bool {
        matches!(
            self.state,
            BtPageState::ConnectedOutbound
                | BtPageState::ConnectedInbound
                | BtPageState::YieldedToCarPlayWifi
        )
    }

    pub fn handle_event(&mut self, now_ms: u64, event: BtPageEvent) -> Vec<BtPageAction> {
        let mut actions = Vec::new();
        match event {
            BtPageEvent::Start { target } => {
                // P2-2: If already connected inbound/outbound/Wi-Fi to this target, do not reset!
                if self.is_connected_or_yielded() && self.target.as_ref() == Some(&target) {
                    return actions;
                }
                self.target = Some(target);
                self.attempts_issued = 0;
                self.busy_yields = 0;
                if self.hci_ready {
                    self.schedule_or_issue(now_ms, 0, &mut actions);
                } else {
                    self.state = BtPageState::WaitingForHci;
                }
            }
            BtPageEvent::HciReady => {
                self.hci_ready = true;
                if matches!(self.state, BtPageState::WaitingForHci) && self.target.is_some() {
                    self.schedule_or_issue(now_ms, self.attempts_issued, &mut actions);
                }
            }
            BtPageEvent::HciDown => {
                self.hci_ready = false;
                if let BtPageState::Paging { .. } = self.state {
                    if let Some(target) = self.target.clone() {
                        actions.push(BtPageAction::CancelPage { target });
                    }
                    self.state = BtPageState::WaitingForHci;
                } else if matches!(self.state, BtPageState::Backoff { .. }) {
                    self.state = BtPageState::WaitingForHci;
                }
                self.disable_coex_if_active(&mut actions);
            }
            BtPageEvent::InboundAclConnected { mac } => {
                let matches_target = self.target.as_ref().map(|t| t == &mac).unwrap_or(true);
                if matches_target {
                    if matches!(self.state, BtPageState::Paging { .. }) {
                        actions.push(BtPageAction::CancelPage { target: mac });
                    }
                    self.state = BtPageState::ConnectedInbound;
                    self.disable_coex_if_active(&mut actions);
                }
            }
            BtPageEvent::CarPlayWifiConnected => {
                if let BtPageState::Paging { .. } = self.state
                    && let Some(target) = self.target.clone()
                {
                    actions.push(BtPageAction::CancelPage { target });
                }
                self.state = BtPageState::YieldedToCarPlayWifi;
                self.disable_coex_if_active(&mut actions);
            }
            BtPageEvent::Stop => {
                if let BtPageState::Paging { .. } = self.state
                    && let Some(target) = self.target.clone()
                {
                    actions.push(BtPageAction::CancelPage { target });
                }
                self.state = BtPageState::Stopped;
                self.disable_coex_if_active(&mut actions);
            }
            BtPageEvent::PageResult(outcome) => {
                if !matches!(self.state, BtPageState::Paging { .. }) {
                    // Late result after inbound ACL / Wi-Fi / Stop already won the race -> ignore!
                    return actions;
                }
                self.handle_page_result(now_ms, outcome, &mut actions);
            }
            BtPageEvent::Tick => {
                self.handle_tick(now_ms, &mut actions);
            }
        }
        actions
    }

    fn enable_coex_if_configured(&mut self, actions: &mut Vec<BtPageAction>) {
        if self.config.enable_bt_coex_priority && !self.coex_boost_active {
            self.coex_boost_active = true;
            actions.push(BtPageAction::SetBtCoexPriority { enabled: true });
        }
    }

    fn disable_coex_if_active(&mut self, actions: &mut Vec<BtPageAction>) {
        if self.coex_boost_active {
            self.coex_boost_active = false;
            actions.push(BtPageAction::SetBtCoexPriority { enabled: false });
        }
    }

    fn schedule_or_issue(
        &mut self,
        now_ms: u64,
        attempt_idx: usize,
        actions: &mut Vec<BtPageAction>,
    ) {
        let Some(&delay_ms) = self.config.backoff_schedule_ms.get(attempt_idx) else {
            self.state = BtPageState::Exhausted {
                attempts: self.attempts_issued,
                reason: "retry schedule exhausted".to_string(),
            };
            self.disable_coex_if_active(actions);
            return;
        };

        if delay_ms == 0 {
            self.issue_now(now_ms, attempt_idx, actions);
        } else {
            self.state = BtPageState::Backoff {
                next_attempt: attempt_idx,
                retry_at_ms: now_ms.saturating_add(delay_ms),
                busy_yields: self.busy_yields,
            };
        }
    }

    fn issue_now(&mut self, now_ms: u64, attempt_idx: usize, actions: &mut Vec<BtPageAction>) {
        let Some(target) = self.target.clone() else {
            return;
        };
        self.enable_coex_if_configured(actions);
        self.attempts_issued = attempt_idx + 1;
        self.state = BtPageState::Paging {
            attempt: self.attempts_issued,
            started_ms: now_ms,
        };
        actions.push(BtPageAction::IssuePage {
            target,
            attempt: self.attempts_issued,
        });
    }

    fn handle_page_result(
        &mut self,
        now_ms: u64,
        outcome: BtPageOutcome,
        actions: &mut Vec<BtPageAction>,
    ) {
        match outcome {
            BtPageOutcome::Succeeded => {
                self.state = BtPageState::ConnectedOutbound;
                self.disable_coex_if_active(actions);
            }
            BtPageOutcome::BusyOrInProgress => {
                // P2-2: check before saturating_add so max_busy_yields == u32::MAX stays safe.
                if self.busy_yields < self.config.max_busy_yields {
                    self.busy_yields += 1;
                    // Yield cleanly without advancing the main failure attempt counter!
                    let retry_idx = self.attempts_issued.saturating_sub(1);
                    self.state = BtPageState::Backoff {
                        next_attempt: retry_idx,
                        retry_at_ms: now_ms.saturating_add(self.config.busy_retry_delay_ms),
                        busy_yields: self.busy_yields,
                    };
                } else {
                    self.busy_yields = 0;
                    self.schedule_or_issue(now_ms, self.attempts_issued, actions);
                }
            }
            BtPageOutcome::AuthOrPairFailed => {
                self.state = BtPageState::Exhausted {
                    attempts: self.attempts_issued,
                    reason: "authentication or pairing rejected by phone".to_string(),
                };
                self.disable_coex_if_active(actions);
            }
            BtPageOutcome::DeviceNotAvailable => {
                self.state = BtPageState::Exhausted {
                    attempts: self.attempts_issued,
                    reason: "target device not paired or adapter missing".to_string(),
                };
                self.disable_coex_if_active(actions);
            }
            BtPageOutcome::PageTimeout | BtPageOutcome::TransportError(_) => {
                self.busy_yields = 0;
                self.schedule_or_issue(now_ms, self.attempts_issued, actions);
            }
        }
    }

    fn handle_tick(&mut self, now_ms: u64, actions: &mut Vec<BtPageAction>) {
        match self.state {
            BtPageState::Paging { started_ms, .. } => {
                if now_ms.saturating_sub(started_ms) >= self.config.in_flight_timeout_ms {
                    if let Some(target) = self.target.clone() {
                        actions.push(BtPageAction::CancelPage { target });
                    }
                    self.busy_yields = 0;
                    self.schedule_or_issue(now_ms, self.attempts_issued, actions);
                }
            }
            BtPageState::Backoff {
                next_attempt,
                retry_at_ms,
                ..
            } if now_ms >= retry_at_ms && self.hci_ready => {
                self.issue_now(now_ms, next_attempt, actions);
            }
            _ => {}
        }
    }
}

/// Abstract Bluetooth paging transport for production BlueZ / D-Bus or deterministic mocks.
pub trait BtPageTransport {
    fn is_hci_ready(&self) -> bool;
    fn page_device(&mut self, mac: &MacAddr) -> BtPageOutcome;
    fn cancel_page(&mut self, mac: &MacAddr);
}

/// Command-line builder for Linux BlueZ D-Bus / `bluetoothctl` active paging without external
/// D-Bus crate dependencies.
pub struct BluezCommandBuilder;

impl BluezCommandBuilder {
    /// Non-interactive `dbus-send` command to trigger `org.bluez.Device1.Connect` on `hci0`.
    pub fn dbus_connect_args(mac: &MacAddr) -> Vec<String> {
        vec![
            "--system".to_string(),
            "--print-reply".to_string(),
            "--reply-timeout=4000".to_string(),
            "--dest=org.bluez".to_string(),
            mac.bluez_dbus_object(),
            "org.bluez.Device1.Connect".to_string(),
        ]
    }

    /// Non-interactive `bluetoothctl connect <MAC>` fallback arguments.
    pub fn bluetoothctl_connect_args(mac: &MacAddr) -> Vec<String> {
        vec!["connect".to_string(), mac.to_string()]
    }

    /// `btmgmt` command to put `hci0` into connectable + fast page-scan mode at boot.
    pub fn btmgmt_fast_connect_args() -> Vec<Vec<String>> {
        vec![
            vec!["--index".into(), "0".into(), "power".into(), "on".into()],
            vec![
                "--index".into(),
                "0".into(),
                "connectable".into(),
                "on".into(),
            ],
            vec!["--index".into(), "0".into(), "fast-conn".into(), "on".into()],
        ]
    }
}

/// Deterministic mock transport for unit and integration testing.
#[derive(Debug, Default)]
pub struct MockBtPageTransport {
    pub hci_ready: bool,
    pub scripted_outcomes: Vec<BtPageOutcome>,
    pub issued_pages: Vec<MacAddr>,
    pub cancelled_pages: Vec<MacAddr>,
}

impl BtPageTransport for MockBtPageTransport {
    fn is_hci_ready(&self) -> bool {
        self.hci_ready
    }

    fn page_device(&mut self, mac: &MacAddr) -> BtPageOutcome {
        self.issued_pages.push(mac.clone());
        if !self.scripted_outcomes.is_empty() {
            self.scripted_outcomes.remove(0)
        } else {
            BtPageOutcome::PageTimeout
        }
    }

    fn cancel_page(&mut self, mac: &MacAddr) {
        self.cancelled_pages.push(mac.clone());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_iphone() -> MacAddr {
        MacAddr::parse("a4:83:e7:11:22:33").unwrap()
    }

    #[test]
    fn mac_addr_validation_and_bluez_path() {
        let mac = MacAddr::parse("a4:83:e7:01:ab:ff").unwrap();
        assert_eq!(mac.to_string(), "A4:83:E7:01:AB:FF");
        assert_eq!(
            mac.bluez_dbus_object(),
            "/org/bluez/hci0/dev_A4_83_E7_01_AB_FF"
        );
        assert!(MacAddr::parse("00:00:00:00:00:00").is_err());
        assert!(MacAddr::parse("FF:FF:FF:FF:FF:FF").is_err());
        assert!(MacAddr::parse("not-a-mac").is_err());
    }

    #[test]
    fn bluez_error_classification_detects_busy_race() {
        assert_eq!(
            BtPageOutcome::from_bluez_output(
                false,
                "Failed to connect: org.bluez.Error.Failed br-connection-busy"
            ),
            BtPageOutcome::BusyOrInProgress
        );
        assert_eq!(
            BtPageOutcome::from_bluez_output(
                false,
                "Error org.bluez.Error.InProgress: Operation already in progress"
            ),
            BtPageOutcome::BusyOrInProgress
        );
        assert_eq!(
            BtPageOutcome::from_bluez_output(
                false,
                "Failed to connect: org.bluez.Error.Failed br-connection-page-timeout"
            ),
            BtPageOutcome::PageTimeout
        );
        assert_eq!(
            BtPageOutcome::from_bluez_output(
                false,
                "Failed to connect: org.bluez.Error.AuthenticationFailed"
            ),
            BtPageOutcome::AuthOrPairFailed
        );
        assert_eq!(
            BtPageOutcome::from_bluez_output(true, "Connection successful"),
            BtPageOutcome::Succeeded
        );
    }

    #[test]
    fn immediate_page_on_hci_ready_and_race_free_busy_yield_to_inbound() {
        let mac = sample_iphone();
        let mut sched = BtPageScheduler::new(BtPageConfig::default());

        // Start before hci0 is up -> waits cleanly.
        assert!(
            sched
                .handle_event(100, BtPageEvent::Start { target: mac.clone() })
                .is_empty()
        );
        assert_eq!(sched.state(), &BtPageState::WaitingForHci);

        // hci0 comes up at t=300ms -> pages IMMEDIATELY (0 ms delay)!
        let acts = sched.handle_event(300, BtPageEvent::HciReady);
        assert!(acts.contains(&BtPageAction::SetBtCoexPriority { enabled: true }));
        assert!(acts.contains(&BtPageAction::IssuePage {
            target: mac.clone(),
            attempt: 1,
        }));
        assert_eq!(
            sched.state(),
            &BtPageState::Paging {
                attempt: 1,
                started_ms: 300
            }
        );

        // BlueZ reports `br-connection-busy` because iPhone is connecting inbound!
        let busy_acts =
            sched.handle_event(420, BtPageEvent::PageResult(BtPageOutcome::BusyOrInProgress));
        assert!(busy_acts.is_empty());
        assert_eq!(
            sched.state(),
            &BtPageState::Backoff {
                next_attempt: 0,
                retry_at_ms: 420 + 900,
                busy_yields: 1,
            }
        );

        // Before retry fires, iPhone wins the race with an inbound ACL connect!
        let win_acts = sched.handle_event(700, BtPageEvent::InboundAclConnected { mac });
        assert_eq!(sched.state(), &BtPageState::ConnectedInbound);
        assert!(win_acts.contains(&BtPageAction::SetBtCoexPriority { enabled: false }));
        assert!(sched.is_connected_or_yielded());

        // Subsequent ticks NEVER issue another page!
        assert!(sched.handle_event(5_000, BtPageEvent::Tick).is_empty());
        assert_eq!(sched.attempts_issued(), 1);
    }

    #[test]
    fn auth_failure_stops_immediately_without_retry_storm() {
        let mac = sample_iphone();
        let mut sched = BtPageScheduler::new(BtPageConfig::default());
        sched.handle_event(0, BtPageEvent::HciReady);
        sched.handle_event(10, BtPageEvent::Start { target: mac });

        let acts = sched.handle_event(
            200,
            BtPageEvent::PageResult(BtPageOutcome::AuthOrPairFailed),
        );
        assert!(matches!(
            sched.state(),
            BtPageState::Exhausted { attempts: 1, .. }
        ));
        assert!(acts.contains(&BtPageAction::SetBtCoexPriority { enabled: false }));
        assert!(sched.handle_event(10_000, BtPageEvent::Tick).is_empty());
    }

    #[test]
    fn hung_page_watchdog_cancels_and_advances_backoff() {
        let mac = sample_iphone();
        let mut sched = BtPageScheduler::new(BtPageConfig::default());
        sched.handle_event(0, BtPageEvent::HciReady);
        sched.handle_event(100, BtPageEvent::Start { target: mac.clone() });

        // At t=4600ms (4500ms timeout), watchdog cancels hung attempt 1 and schedules attempt 2.
        let acts = sched.handle_event(4_600, BtPageEvent::Tick);
        assert!(acts.contains(&BtPageAction::CancelPage {
            target: mac.clone()
        }));
        assert!(matches!(
            sched.state(),
            BtPageState::Backoff {
                next_attempt: 1,
                retry_at_ms: 5_250,
                ..
            }
        ));

        // At t=5250ms, attempt 2 fires.
        let retry_acts = sched.handle_event(5_250, BtPageEvent::Tick);
        assert!(retry_acts.contains(&BtPageAction::IssuePage {
            target: mac,
            attempt: 2,
        }));
    }

    #[test]
    fn wifi_connect_cancels_in_flight_page_and_hci_bounce_recovers() {
        let mac = sample_iphone();
        let mut sched = BtPageScheduler::new(BtPageConfig::default());
        sched.handle_event(0, BtPageEvent::HciReady);
        sched.handle_event(10, BtPageEvent::Start { target: mac.clone() });

        // HCI resets mid-page -> cancels page cleanly and waits for HCI to return.
        let down_acts = sched.handle_event(100, BtPageEvent::HciDown);
        assert!(down_acts.contains(&BtPageAction::CancelPage {
            target: mac.clone()
        }));
        assert_eq!(sched.state(), &BtPageState::WaitingForHci);

        // HCI returns -> schedules next attempt, then CarPlay Wi-Fi connects directly!
        sched.handle_event(200, BtPageEvent::HciReady);
        sched.handle_event(900, BtPageEvent::Tick);
        assert!(matches!(sched.state(), BtPageState::Paging { .. }));

        let wifi_acts = sched.handle_event(950, BtPageEvent::CarPlayWifiConnected);
        assert!(wifi_acts.contains(&BtPageAction::CancelPage {
            target: mac.clone()
        }));
        assert!(wifi_acts.contains(&BtPageAction::SetBtCoexPriority { enabled: false }));
        assert_eq!(sched.state(), &BtPageState::YieldedToCarPlayWifi);

        // Late BlueZ callback after Wi-Fi won is safely ignored!
        assert!(
            sched
                .handle_event(1_100, BtPageEvent::PageResult(BtPageOutcome::PageTimeout))
                .is_empty()
        );
        assert_eq!(sched.state(), &BtPageState::YieldedToCarPlayWifi);

        // Verify command builder & mock transport.
        let dbus_args = BluezCommandBuilder::dbus_connect_args(&mac);
        assert!(dbus_args.iter().any(|a| a.contains("dev_A4_83_E7_11_22_33")));
        let mut mock = MockBtPageTransport {
            hci_ready: true,
            scripted_outcomes: vec![BtPageOutcome::BusyOrInProgress, BtPageOutcome::Succeeded],
            ..Default::default()
        };
        assert!(mock.is_hci_ready());
        assert_eq!(mock.page_device(&mac), BtPageOutcome::BusyOrInProgress);
        assert_eq!(mock.page_device(&mac), BtPageOutcome::Succeeded);
        assert_eq!(mock.issued_pages.len(), 2);
    }

    #[test]
    fn repeated_busy_yields_eventually_exhaust_without_infinite_loop() {
        let mac = sample_iphone();
        let cfg = BtPageConfig {
            backoff_schedule_ms: vec![0, 500],
            busy_retry_delay_ms: 200,
            max_busy_yields: 2,
            ..Default::default()
        };
        let mut sched = BtPageScheduler::new(cfg);
        sched.handle_event(0, BtPageEvent::HciReady);
        sched.handle_event(10, BtPageEvent::Start { target: mac });

        let mut t = 100;
        for _ in 0..10 {
            if matches!(sched.state(), BtPageState::Paging { .. }) {
                sched.handle_event(t, BtPageEvent::PageResult(BtPageOutcome::BusyOrInProgress));
            }
            t += 1_000;
            sched.handle_event(t, BtPageEvent::Tick);
        }
        assert!(matches!(sched.state(), BtPageState::Exhausted { .. }));
    }
}
