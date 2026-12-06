//! Greenlight OS Wireless CarPlay Fast-Connect Orchestration (`greenlight-fastconnect`).
//!
//! Coordinates every stage required to cut Wireless CarPlay connect latency from ~13.5 s
//! down to ~4-6 s warm (and 0-2 s perceived with Mazda BCM door-unlock headless pre-wake):
//!
//! 1. [`prewake::PreWakeController`]: BCM CAN door-unlock headless pre-wake with backlight
//!    strictly forced to `0`, bounded 12V battery timeout + low-voltage abort, and FMVSS 111
//!    unconditional 0 ms Reverse override.
//! 2. [`bt_pager::BtPageScheduler`]: Race-free active Bluetooth paging toward the last-paired
//!    iPhone the millisecond `hci0` comes up, cleanly yielding on `br-connection-busy` or
//!    inbound ACL / CarPlay Wi-Fi connection.
//! 3. [`mdns_ready::MdnsReadinessGate`]: Immediate IPv6 link-local (`fe80::`) `_carplay-ctrl._tcp`
//!    readiness from `/proc/net/if_inet6` (with DAD tentative guard & AP sysctl recommendations,
//!    zero wait for IPv4 DHCP).
//! 4. [`profiler::BootProfiler`]: Monotonic boot-stage latency waterfall & Issue #3 budget gate.

pub mod bt_pager;
pub mod mdns_ready;
pub mod prewake;
pub mod profiler;

use bt_pager::{BtPageAction, BtPageConfig, BtPageEvent, BtPageOutcome, BtPageScheduler, MacAddr};
use greenlight_hal::CarEvent;
use mdns_ready::{Ipv6LinkLocal, MdnsAnnouncementSpec, MdnsReadinessGate, MdnsReadinessState};
use prewake::{PreWakeAction, PreWakeConfig, PreWakeController, PreWakeEvent, PreWakeState};
use profiler::{BootProfileReport, BootProfiler, BootStage, LatencyBudget};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FastConnectConfig {
    pub prewake: PreWakeConfig,
    pub bt_page: BtPageConfig,
    pub wifi_iface: String,
    pub carplay_ctrl_port: u16,
    pub last_paired_iphone: Option<MacAddr>,
}

impl Default for FastConnectConfig {
    fn default() -> Self {
        Self {
            prewake: PreWakeConfig::default(),
            bt_page: BtPageConfig::default(),
            wifi_iface: "wlan0".to_string(),
            carplay_ctrl_port: 7000,
            last_paired_iphone: None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FastConnectEvent {
    /// BCM CAN door-unlock wake received prior to ACC/IGN ON.
    DoorUnlockWake { battery_mv: Option<u16> },
    /// Open Car HAL event (ACC, IGN, Reverse GPIO/CAN, SafeShutdown).
    Hal(CarEvent),
    /// Vehicle 12V battery voltage sample (mV).
    BatteryVoltageMv(u16),
    /// `greenlight-vpu --daemon` finished CODA960 `SEQ_INIT` + DMABUF pre-warm.
    VpuPrewarmReady,
    /// `hostapd` AP reached `AP-ENABLED`.
    HostapdReady,
    /// Updated `wlan0` IPv6 link-local state from `/proc/net/if_inet6`.
    Wlan0LinkLocal(Option<Ipv6LinkLocal>),
    /// Advisory IPv4 DHCP server readiness (never blocks mDNS launch).
    Ipv4DhcpReady(bool),
    /// `hci0` Bluetooth adapter came up or went down.
    HciReady(bool),
    /// Result from the active outbound Bluetooth page attempt.
    BtPageResult(BtPageOutcome),
    /// iPhone established an inbound Bluetooth ACL connection.
    BtInboundAclConnected(MacAddr),
    /// iPhone associated to the CarPlay SoftAP (`AP-STA-CONNECTED`).
    WifiStaAssociated,
    /// CarPlay RTSP `SETUP` arrived.
    RtspSetupReceived,
    /// `greenlight-vpu` presented the first decoded CarPlay IDR frame to DRM.
    FirstIdrOnGlass,
    /// Monotonic clock tick.
    Tick,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum OrchestratorAction {
    PreWake(PreWakeAction),
    Bt(BtPageAction),
    /// Apply AP-mode IPv6 sysctls (`accept_dad=0`, `dad_transmits=0`) on `wlan0` before `hostapd`.
    ConfigureApIpv6Sysctls {
        iface: String,
    },
    /// Publish `_carplay-ctrl._tcp` immediately on `fe80::` (do not wait for IPv4 DHCP!).
    PublishIpv6Mdns(MdnsAnnouncementSpec),
    /// Emit a canonical `BOOT_STAGE` telemetry line for `greenlight-boot-prof`.
    LogBootStage {
        stage: BootStage,
        ts_us: u64,
        detail: Option<String>,
    },
}

/// Unified, deterministic fast-connect orchestrator tying pre-wake, BT paging, IPv6 mDNS,
/// VPU pre-warm, and boot-stage profiling together with zero hidden threads or globals.
#[derive(Debug, Clone)]
pub struct FastConnectOrchestrator {
    config: FastConnectConfig,
    prewake: PreWakeController,
    bt_pager: BtPageScheduler,
    mdns_gate: MdnsReadinessGate,
    profiler: BootProfiler,
    vpu_prewarm_ready: bool,
    sysctls_emitted: bool,
}

impl FastConnectOrchestrator {
    pub fn new(config: FastConnectConfig) -> Self {
        let prewake = PreWakeController::new(config.prewake);
        let bt_pager = BtPageScheduler::new(config.bt_page.clone());
        let mdns_gate = MdnsReadinessGate::new(config.wifi_iface.clone(), config.carplay_ctrl_port);
        Self {
            config,
            prewake,
            bt_pager,
            mdns_gate,
            profiler: BootProfiler::new(),
            vpu_prewarm_ready: false,
            sysctls_emitted: false,
        }
    }

    pub fn set_last_paired_iphone(&mut self, mac: Option<MacAddr>) {
        self.config.last_paired_iphone = mac;
    }

    pub fn prewake(&self) -> &PreWakeController {
        &self.prewake
    }

    pub fn bt_pager(&self) -> &BtPageScheduler {
        &self.bt_pager
    }

    pub fn mdns_gate(&self) -> &MdnsReadinessGate {
        &self.mdns_gate
    }

    pub fn profiler(&self) -> &BootProfiler {
        &self.profiler
    }

    pub fn is_vpu_prewarm_ready(&self) -> bool {
        self.vpu_prewarm_ready
    }

    pub fn profile_report(&self, budget: LatencyBudget) -> BootProfileReport {
        self.profiler.build_report(budget)
    }

    fn record_stage(
        &mut self,
        now_ms: u64,
        stage: BootStage,
        detail: Option<String>,
        out: &mut Vec<OrchestratorAction>,
    ) {
        let ts_us = now_ms.saturating_mul(1_000);
        self.profiler.record_us(stage, ts_us, detail.clone());
        out.push(OrchestratorAction::LogBootStage {
            stage,
            ts_us,
            detail,
        });
    }

    /// Process a single event at monotonic millisecond timestamp `now_ms`.
    pub fn step(&mut self, now_ms: u64, event: FastConnectEvent) -> Vec<OrchestratorAction> {
        let mut out = Vec::new();
        match event {
            FastConnectEvent::DoorUnlockWake { battery_mv } => {
                self.record_stage(now_ms, BootStage::DoorUnlockWake, None, &mut out);
                let pw_acts = self
                    .prewake
                    .handle_event(now_ms, PreWakeEvent::CanDoorUnlockWake { battery_mv });
                self.dispatch_prewake_actions(now_ms, pw_acts, &mut out);
            }
            FastConnectEvent::Hal(car_ev) => {
                if matches!(
                    car_ev,
                    CarEvent::Power(greenlight_hal::PowerEvent::DoorUnlockWake)
                ) {
                    self.record_stage(now_ms, BootStage::DoorUnlockWake, None, &mut out);
                }
                let was_acc_or_ign = self.prewake.is_acc_or_ign_on();
                let pw_acts = self
                    .prewake
                    .handle_event(now_ms, PreWakeEvent::Hal(car_ev));
                if !was_acc_or_ign && self.prewake.is_acc_or_ign_on() {
                    self.record_stage(now_ms, BootStage::AccOnReveal, None, &mut out);
                }
                self.dispatch_prewake_actions(now_ms, pw_acts, &mut out);
            }
            FastConnectEvent::BatteryVoltageMv(mv) => {
                let pw_acts = self
                    .prewake
                    .handle_event(now_ms, PreWakeEvent::BatteryVoltageMv(mv));
                self.dispatch_prewake_actions(now_ms, pw_acts, &mut out);
            }
            FastConnectEvent::VpuPrewarmReady => {
                self.vpu_prewarm_ready = true;
                self.record_stage(now_ms, BootStage::VpuPrewarmReady, None, &mut out);
            }
            FastConnectEvent::HostapdReady => {
                self.mdns_gate.set_hostapd_up(true);
                self.record_stage(now_ms, BootStage::HostapdReady, None, &mut out);
                self.maybe_publish_mdns(now_ms, &mut out);
            }
            FastConnectEvent::Wlan0LinkLocal(ll) => {
                let detail = ll.as_ref().map(Ipv6LinkLocal::scoped_literal);
                let bind_ready = ll
                    .as_ref()
                    .map(Ipv6LinkLocal::is_bind_ready)
                    .unwrap_or(false);
                self.mdns_gate.update_link_local(ll);
                if bind_ready {
                    self.record_stage(now_ms, BootStage::Wlan0Fe80Ready, detail, &mut out);
                }
                self.maybe_publish_mdns(now_ms, &mut out);
            }
            FastConnectEvent::Ipv4DhcpReady(ready) => {
                self.mdns_gate.set_ipv4_dhcp_ready(ready);
            }
            FastConnectEvent::HciReady(ready) => {
                if ready {
                    self.record_stage(now_ms, BootStage::Hci0Ready, None, &mut out);
                    let bt_acts = self.bt_pager.handle_event(now_ms, BtPageEvent::HciReady);
                    self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
                } else {
                    let bt_acts = self.bt_pager.handle_event(now_ms, BtPageEvent::HciDown);
                    self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
                }
            }
            FastConnectEvent::BtPageResult(outcome) => {
                if outcome == BtPageOutcome::Succeeded {
                    self.record_stage(
                        now_ms,
                        BootStage::BtAclConnected,
                        Some("outbound".into()),
                        &mut out,
                    );
                }
                let bt_acts = self
                    .bt_pager
                    .handle_event(now_ms, BtPageEvent::PageResult(outcome));
                self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
            }
            FastConnectEvent::BtInboundAclConnected(mac) => {
                self.record_stage(
                    now_ms,
                    BootStage::BtAclConnected,
                    Some("inbound".into()),
                    &mut out,
                );
                let bt_acts = self
                    .bt_pager
                    .handle_event(now_ms, BtPageEvent::InboundAclConnected { mac });
                self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
            }
            FastConnectEvent::WifiStaAssociated => {
                self.record_stage(now_ms, BootStage::WifiAssociated, None, &mut out);
                let bt_acts = self
                    .bt_pager
                    .handle_event(now_ms, BtPageEvent::CarPlayWifiConnected);
                self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
            }
            FastConnectEvent::RtspSetupReceived => {
                self.record_stage(now_ms, BootStage::RtspSetup, None, &mut out);
            }
            FastConnectEvent::FirstIdrOnGlass => {
                self.record_stage(now_ms, BootStage::FirstIdrOnGlass, None, &mut out);
                let pw_acts = self.prewake.handle_event(
                    now_ms,
                    PreWakeEvent::CarPlayStreamReady {
                        first_frame_ready: true,
                    },
                );
                self.dispatch_prewake_actions(now_ms, pw_acts, &mut out);
            }
            FastConnectEvent::Tick => {
                let pw_acts = self.prewake.handle_event(now_ms, PreWakeEvent::Tick);
                self.dispatch_prewake_actions(now_ms, pw_acts, &mut out);
                let bt_acts = self.bt_pager.handle_event(now_ms, BtPageEvent::Tick);
                self.dispatch_bt_actions(now_ms, bt_acts, &mut out);
            }
        }
        out
    }

    fn dispatch_prewake_actions(
        &mut self,
        now_ms: u64,
        pw_acts: Vec<PreWakeAction>,
        out: &mut Vec<OrchestratorAction>,
    ) {
        for act in pw_acts {
            match &act {
                PreWakeAction::StartVpuPrewarm => {
                    self.record_stage(now_ms, BootStage::VpuPrewarmStart, None, out);
                }
                PreWakeAction::StartRadioStack => {
                    if !self.sysctls_emitted {
                        self.sysctls_emitted = true;
                        out.push(OrchestratorAction::ConfigureApIpv6Sysctls {
                            iface: self.config.wifi_iface.clone(),
                        });
                    }
                }
                PreWakeAction::EnableBtAutoPage => {
                    if let Some(mac) = self.config.last_paired_iphone.clone() {
                        let bt_acts = self
                            .bt_pager
                            .handle_event(now_ms, BtPageEvent::Start { target: mac });
                        self.dispatch_bt_actions(now_ms, bt_acts, out);
                    }
                }
                PreWakeAction::StopPreWakeServices => {
                    let bt_acts = self.bt_pager.handle_event(now_ms, BtPageEvent::Stop);
                    self.dispatch_bt_actions(now_ms, bt_acts, out);
                    self.mdns_gate.reset();
                    self.sysctls_emitted = false;
                }
                _ => {}
            }
            out.push(OrchestratorAction::PreWake(act));
        }
    }

    fn dispatch_bt_actions(
        &mut self,
        now_ms: u64,
        bt_acts: Vec<BtPageAction>,
        out: &mut Vec<OrchestratorAction>,
    ) {
        for act in bt_acts {
            if let BtPageAction::IssuePage { attempt, .. } = &act {
                self.record_stage(
                    now_ms,
                    BootStage::BtPageSent,
                    Some(format!("attempt={attempt}")),
                    out,
                );
            }
            out.push(OrchestratorAction::Bt(act));
        }
    }

    fn maybe_publish_mdns(&mut self, now_ms: u64, out: &mut Vec<OrchestratorAction>) {
        // P2-3: Never publish mDNS from ColdSleep, PreWakeTimedOut, or PoweringDown!
        if matches!(
            self.prewake.state(),
            PreWakeState::ColdSleep
                | PreWakeState::PreWakeTimedOut { .. }
                | PreWakeState::PoweringDown { .. }
        ) {
            return;
        }
        if let MdnsReadinessState::ReadyToAnnounce(spec) = self.mdns_gate.state() {
            let detail = format!("{}@{}", spec.service_type, spec.bind_addr.scoped_literal());
            self.mdns_gate.mark_announced(now_ms);
            self.record_stage(now_ms, BootStage::MdnsAnnounced, Some(detail), out);
            out.push(OrchestratorAction::PublishIpv6Mdns(spec));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::{CameraEvent, PowerCommand, PowerEvent, ReverseSource};
    use mdns_ready::parse_proc_if_inet6;
    use prewake::BacklightReason;

    fn sample_cfg() -> FastConnectConfig {
        FastConnectConfig {
            last_paired_iphone: Some(MacAddr::parse("A4:83:E7:11:22:33").unwrap()),
            ..Default::default()
        }
    }

    const READY_INET6: &str = "fe80000000000000021122fffe334455 03 40 20 80    wlan0\n";

    #[test]
    fn end_to_end_door_unlock_prewake_achieves_zero_ms_perceived_connect() {
        let mut orch = FastConnectOrchestrator::new(sample_cfg());

        // t=0ms: Driver unlocks car door from pocket; BCM wakes CMU headless!
        let a0 = orch.step(
            0,
            FastConnectEvent::DoorUnlockWake {
                battery_mv: Some(12_450),
            },
        );
        assert_eq!(orch.prewake().current_backlight(), 0);
        assert!(a0.contains(&OrchestratorAction::ConfigureApIpv6Sysctls {
            iface: "wlan0".into()
        }));
        assert!(a0.contains(&OrchestratorAction::PreWake(
            PreWakeAction::StartVpuPrewarm
        )));

        // t=450ms: CODA960 pre-warm finishes at boot while driver is walking to door!
        orch.step(450, FastConnectEvent::VpuPrewarmReady);
        assert!(orch.is_vpu_prewarm_ready());

        // t=900ms: hostapd AP-ENABLED + wlan0 fe80:: ready (NO IPv4 DHCP yet!) -> instant mDNS!
        orch.step(900, FastConnectEvent::HostapdReady);
        let a_mdns = orch.step(
            930,
            FastConnectEvent::Wlan0LinkLocal(parse_proc_if_inet6(READY_INET6, "wlan0")),
        );
        assert!(!orch.mdns_gate().is_ipv4_dhcp_ready());
        assert!(a_mdns
            .iter()
            .any(|a| matches!(a, OrchestratorAction::PublishIpv6Mdns(_))));

        // t=1000ms: hci0 ready -> immediate active BT page!
        let a_bt = orch.step(1_000, FastConnectEvent::HciReady(true));
        assert!(a_bt.iter().any(|a| matches!(
            a,
            OrchestratorAction::Bt(BtPageAction::IssuePage { attempt: 1, .. })
        )));

        // t=1900ms: Outbound BT page succeeds -> iPhone associates to AP at t=3300ms
        orch.step(1_900, FastConnectEvent::BtPageResult(BtPageOutcome::Succeeded));
        orch.step(3_300, FastConnectEvent::WifiStaAssociated);
        orch.step(4_200, FastConnectEvent::RtspSetupReceived);
        orch.step(4_215, FastConnectEvent::FirstIdrOnGlass);

        // Still headless — LCD backlight MUST still be 0!
        assert_eq!(orch.prewake().current_backlight(), 0);
        assert!(orch.prewake().is_carplay_ready());

        // t=6000ms: Driver sits down and presses Start (ACC ON) -> instant reveal, CarPlay live!
        let a_acc = orch.step(
            6_000,
            FastConnectEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
        );
        assert!(a_acc.contains(&OrchestratorAction::PreWake(PreWakeAction::SetBacklight {
            brightness: 3800,
            ramp_ms: 250,
            reason: BacklightReason::AccReveal,
        })));

        let report = orch.profile_report(LatencyBudget::default());
        assert!(report.all_budgets_passed);
        assert_eq!(report.perceived_acc_to_glass_ms, Some(0.0));
        assert_eq!(report.warm_connect_total_ms, Some(3_315.0));
        assert_eq!(report.mdns_after_hostapd_ms, Some(30.0));
    }

    #[test]
    fn walk_away_stops_bt_paging_and_releases_power_hold() {
        let mut orch = FastConnectOrchestrator::new(sample_cfg());
        orch.step(
            1_000,
            FastConnectEvent::DoorUnlockWake {
                battery_mv: Some(12_300),
            },
        );
        orch.step(1_200, FastConnectEvent::HciReady(true));

        // 45 seconds elapse with no ACC ON -> battery-safe timeout!
        let acts = orch.step(46_000, FastConnectEvent::Tick);
        assert!(matches!(
            orch.prewake().state(),
            PreWakeState::PreWakeTimedOut { .. }
        ));
        assert!(acts.contains(&OrchestratorAction::PreWake(
            PreWakeAction::StopPreWakeServices
        )));
        assert!(acts.contains(&OrchestratorAction::PreWake(PreWakeAction::HalPower(
            PowerCommand::SetPowerHold { hold: false }
        ))));
        assert!(acts.iter().any(|a| matches!(
            a,
            OrchestratorAction::Bt(BtPageAction::CancelPage { .. })
        )));
    }

    #[test]
    fn reverse_during_prewake_wakes_screen_in_0ms() {
        let mut orch = FastConnectOrchestrator::new(sample_cfg());
        orch.step(
            500,
            FastConnectEvent::DoorUnlockWake {
                battery_mv: Some(12_200),
            },
        );
        assert_eq!(orch.prewake().current_backlight(), 0);

        let rev = orch.step(
            900,
            FastConnectEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(orch.prewake().state(), PreWakeState::ReverseOverride);
        assert!(orch.prewake().current_backlight() >= prewake::MIN_REVERSE_BRIGHTNESS);
        assert!(rev.contains(&OrchestratorAction::PreWake(
            PreWakeAction::EnterReverseCameraImmediate
        )));
    }
}
