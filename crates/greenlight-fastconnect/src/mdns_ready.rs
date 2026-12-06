//! Immediate IPv6 Link-Local (`fe80::`) mDNS `_carplay-ctrl._tcp` Readiness Gate (Issue #3).
//!
//! Apple Wireless CarPlay discovers and connects to `_carplay-ctrl._tcp.local.` natively over
//! IPv6 link-local (`fe80::/64`) without waiting for an IPv4 DHCP lease from `dnsmasq`.
//!
//! This module:
//! 1. Parses Linux `/proc/net/if_inet6` directly (zero subprocesses, <0.1 ms) to detect a
//!    non-tentative (`!(flags & IFA_F_TENTATIVE)`) `fe80::` link-local address on `wlan0`.
//! 2. Exposes the AP-mode IPv6 DAD sysctls (`accept_dad=0`, `dad_transmits=0`) that eliminate
//!    Linux's default 1,000 ms Duplicate Address Detection stall on `wlan0` link-up.
//! 3. Fires `_carplay-ctrl._tcp` mDNS announcement readiness the millisecond `hostapd` AP is up
//!    and `wlan0` holds a ready `fe80::` address — NEVER blocking on IPv4 DHCP!

use serde::{Deserialize, Serialize};
use std::fmt;
use std::net::Ipv6Addr;

/// Linux `/proc/net/if_inet6` scope value for IPv6 link-local (`fe80::/64`).
pub const IPV6_ADDR_LINKLOCAL_SCOPE: u8 = 0x20;
/// Linux `IFA_F_TENTATIVE` flag bit in `/proc/net/if_inet6` (address still waiting on DAD).
pub const IFA_F_TENTATIVE: u8 = 0x40;
/// Linux `IFA_F_DADFAILED` flag bit in `/proc/net/if_inet6`.
pub const IFA_F_DADFAILED: u8 = 0x08;

/// Recommended Linux sysctls for the CarPlay AP interface (`wlan0`) to eliminate the 1,000 ms
/// IPv6 Duplicate Address Detection wait on a point-to-point AP interface where the CMU owns
/// its locally-administered MAC.
///
/// Validates `iface` (`1..=15` ASCII `[A-Za-z0-9_-]`) to prevent sysctl key injection (P2-1).
pub fn recommended_ap_ipv6_sysctls(iface: &str) -> Vec<(String, &'static str)> {
    if iface.is_empty()
        || iface.len() > 15
        || !iface
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
    {
        return Vec::new();
    }
    vec![
        (format!("net.ipv6.conf.{iface}.disable_ipv6"), "0"),
        (format!("net.ipv6.conf.{iface}.accept_dad"), "0"),
        (format!("net.ipv6.conf.{iface}.dad_transmits"), "0"),
        (format!("net.ipv6.conf.{iface}.autoconf"), "0"),
    ]
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ipv6LinkLocal {
    pub iface: String,
    pub ifindex: u32,
    pub addr: Ipv6Addr,
    pub flags: u8,
}

impl Ipv6LinkLocal {
    /// True if IPv6 DAD has completed (or was skipped via `accept_dad=0`) and `bind()` will
    /// succeed immediately without `EADDRNOTAVAIL`.
    pub fn is_bind_ready(&self) -> bool {
        (self.flags & (IFA_F_TENTATIVE | IFA_F_DADFAILED)) == 0
    }

    /// Format as RFC 4007 scoped link-local literal (`fe80::...%wlan0`).
    pub fn scoped_literal(&self) -> String {
        format!("{}%{}", self.addr, self.iface)
    }
}

impl fmt::Display for Ipv6LinkLocal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}%{}", self.addr, self.iface)
    }
}

/// Parse Linux `/proc/net/if_inet6` contents and return the link-local (`fe80::`) address for
/// `iface` (if present).
///
/// Format per line: `<32-hex-ipv6> <ifindex-hex> <prefixlen-hex> <scope-hex> <flags-hex> <ifname>`
pub fn parse_proc_if_inet6(content: &str, iface: &str) -> Option<Ipv6LinkLocal> {
    let mut tentative_fallback: Option<Ipv6LinkLocal> = None;

    for line in content.lines() {
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() < 6 || cols[5] != iface {
            continue;
        }
        let Ok(scope) = u8::from_str_radix(cols[3], 16) else {
            continue;
        };
        if scope != IPV6_ADDR_LINKLOCAL_SCOPE {
            continue;
        }
        let hex = cols[0];
        // P0-5: verify ASCII before byte-index slicing so multi-byte UTF-8 can never panic!
        if hex.len() != 32 || !hex.is_ascii() {
            continue;
        }
        let mut octets = [0u8; 16];
        let mut valid = true;
        for (i, slot) in octets.iter_mut().enumerate() {
            match u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16) {
                Ok(b) => *slot = b,
                Err(_) => {
                    valid = false;
                    break;
                }
            }
        }
        if !valid {
            continue;
        }
        let addr = Ipv6Addr::from(octets);
        // Must actually be in fe80::/10.
        if (octets[0] != 0xfe) || ((octets[1] & 0xc0) != 0x80) {
            continue;
        }
        let ifindex = u32::from_str_radix(cols[1], 16).unwrap_or(0);
        let flags = u8::from_str_radix(cols[4], 16).unwrap_or(0);
        let entry = Ipv6LinkLocal {
            iface: iface.to_string(),
            ifindex,
            addr,
            flags,
        };
        if entry.is_bind_ready() {
            return Some(entry);
        }
        tentative_fallback = Some(entry);
    }

    tentative_fallback
}

/// Maximum bytes read from `/proc/net/if_inet6` (AGENTS.md §4 bounded read cap).
pub const MAX_PROC_IF_INET6_BYTES: u64 = 64 * 1024;

/// Read `/proc/net/if_inet6` from the running Linux kernel with a hard 64 KiB read cap
/// (returns `None` on non-Linux hosts).
pub fn read_system_link_local(iface: &str) -> Option<Ipv6LinkLocal> {
    use std::io::Read;
    let file = std::fs::File::open("/proc/net/if_inet6").ok()?;
    let mut content = String::new();
    file.take(MAX_PROC_IF_INET6_BYTES)
        .read_to_string(&mut content)
        .ok()?;
    parse_proc_if_inet6(&content, iface)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MdnsAnnouncementSpec {
    pub iface: String,
    pub bind_addr: Ipv6LinkLocal,
    pub service_type: String,
    pub port: u16,
    pub wait_for_ipv4_dhcp: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum MdnsReadinessState {
    /// Waiting for `hostapd` AP up and/or non-tentative `wlan0` `fe80::` address.
    Waiting {
        hostapd_up: bool,
        fe80_present: bool,
        fe80_tentative: bool,
    },
    /// Ready to advertise `_carplay-ctrl._tcp` immediately over IPv6 `fe80::`!
    ReadyToAnnounce(MdnsAnnouncementSpec),
    /// `_carplay-ctrl._tcp` has been announced over IPv6 `fe80::`.
    Announced {
        announced_ms: u64,
        spec: MdnsAnnouncementSpec,
    },
}

/// Tracks `hostapd` + `wlan0` IPv6 link-local readiness and immediately unlocks mDNS
/// `_carplay-ctrl._tcp` advertisement without ever blocking on IPv4 DHCP.
#[derive(Debug, Clone)]
pub struct MdnsReadinessGate {
    iface: String,
    carplay_port: u16,
    hostapd_up: bool,
    link_local: Option<Ipv6LinkLocal>,
    ipv4_dhcp_ready: bool,
    announced_ms: Option<u64>,
}

impl MdnsReadinessGate {
    pub fn new(iface: impl Into<String>, carplay_port: u16) -> Self {
        Self {
            iface: iface.into(),
            carplay_port,
            hostapd_up: false,
            link_local: None,
            ipv4_dhcp_ready: false,
            announced_ms: None,
        }
    }

    pub fn iface(&self) -> &str {
        &self.iface
    }

    pub fn is_ipv4_dhcp_ready(&self) -> bool {
        self.ipv4_dhcp_ready
    }

    pub fn set_hostapd_up(&mut self, up: bool) {
        self.hostapd_up = up;
        if !up {
            self.announced_ms = None;
        }
    }

    /// Update the observed IPv6 link-local address (e.g., from `/proc/net/if_inet6`).
    pub fn update_link_local(&mut self, addr: Option<Ipv6LinkLocal>) {
        if addr.as_ref().map(|a| a.addr) != self.link_local.as_ref().map(|a| a.addr) {
            self.announced_ms = None;
        }
        self.link_local = addr;
    }

    /// Advisory IPv4 DHCP status — intentionally NEVER blocks mDNS `_carplay-ctrl._tcp` launch!
    pub fn set_ipv4_dhcp_ready(&mut self, ready: bool) {
        self.ipv4_dhcp_ready = ready;
    }

    /// Mark `_carplay-ctrl._tcp` mDNS announcement as published at `now_ms`.
    pub fn mark_announced(&mut self, now_ms: u64) {
        if self.can_announce_now() {
            self.announced_ms = Some(now_ms);
        }
    }

    /// Reset gate state (e.g., on pre-wake teardown or AP restart).
    pub fn reset(&mut self) {
        self.hostapd_up = false;
        self.link_local = None;
        self.ipv4_dhcp_ready = false;
        self.announced_ms = None;
    }

    pub fn can_announce_now(&self) -> bool {
        self.hostapd_up
            && self
                .link_local
                .as_ref()
                .map(Ipv6LinkLocal::is_bind_ready)
                .unwrap_or(false)
    }

    pub fn state(&self) -> MdnsReadinessState {
        let Some(ll) = self.link_local.as_ref() else {
            return MdnsReadinessState::Waiting {
                hostapd_up: self.hostapd_up,
                fe80_present: false,
                fe80_tentative: false,
            };
        };
        if !self.hostapd_up || !ll.is_bind_ready() {
            return MdnsReadinessState::Waiting {
                hostapd_up: self.hostapd_up,
                fe80_present: true,
                fe80_tentative: !ll.is_bind_ready(),
            };
        }
        let spec = MdnsAnnouncementSpec {
            iface: self.iface.clone(),
            bind_addr: ll.clone(),
            service_type: "_carplay-ctrl._tcp".to_string(),
            port: self.carplay_port,
            wait_for_ipv4_dhcp: false,
        };
        if let Some(announced_ms) = self.announced_ms {
            MdnsReadinessState::Announced { announced_ms, spec }
        } else {
            MdnsReadinessState::ReadyToAnnounce(spec)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_IF_INET6_READY: &str = "\
00000000000000000000000000000001 01 80 10 80       lo
fe80000000000000021122fffe334455 03 40 20 80    wlan0
";

    const SAMPLE_IF_INET6_TENTATIVE: &str = "\
fe80000000000000021122fffe334455 03 40 20 c0    wlan0
";

    #[test]
    fn parses_ready_and_tentative_fe80_from_proc_if_inet6() {
        let ready = parse_proc_if_inet6(SAMPLE_IF_INET6_READY, "wlan0").unwrap();
        assert_eq!(ready.ifindex, 3);
        assert_eq!(ready.scoped_literal(), "fe80::211:22ff:fe33:4455%wlan0");
        assert!(ready.is_bind_ready());

        let tentative = parse_proc_if_inet6(SAMPLE_IF_INET6_TENTATIVE, "wlan0").unwrap();
        assert!(!tentative.is_bind_ready());
        assert_eq!(tentative.flags & IFA_F_TENTATIVE, IFA_F_TENTATIVE);
    }

    #[test]
    fn gate_fires_immediately_on_fe80_without_waiting_for_ipv4_dhcp() {
        let mut gate = MdnsReadinessGate::new("wlan0", 7000);
        gate.set_hostapd_up(true);

        // Tentative DAD address MUST wait (avoids bind EADDRNOTAVAIL race!).
        gate.update_link_local(parse_proc_if_inet6(SAMPLE_IF_INET6_TENTATIVE, "wlan0"));
        assert_eq!(
            gate.state(),
            MdnsReadinessState::Waiting {
                hostapd_up: true,
                fe80_present: true,
                fe80_tentative: true,
            }
        );
        assert!(!gate.can_announce_now());

        // Once DAD clears (or instant with accept_dad=0), mDNS fires with IPv4 DHCP still false!
        gate.update_link_local(parse_proc_if_inet6(SAMPLE_IF_INET6_READY, "wlan0"));
        assert!(!gate.is_ipv4_dhcp_ready());
        assert!(gate.can_announce_now());
        match gate.state() {
            MdnsReadinessState::ReadyToAnnounce(spec) => {
                assert_eq!(spec.service_type, "_carplay-ctrl._tcp");
                assert_eq!(spec.port, 7000);
                assert!(!spec.wait_for_ipv4_dhcp);
                assert_eq!(
                    spec.bind_addr.scoped_literal(),
                    "fe80::211:22ff:fe33:4455%wlan0"
                );
            }
            other => panic!("expected ReadyToAnnounce, got {other:?}"),
        }

        gate.mark_announced(1_450);
        assert!(matches!(
            gate.state(),
            MdnsReadinessState::Announced {
                announced_ms: 1_450,
                ..
            }
        ));
    }

    #[test]
    fn recommended_sysctls_disable_ap_dad_stall() {
        let sysctls = recommended_ap_ipv6_sysctls("wlan0");
        assert!(
            sysctls
                .iter()
                .any(|(k, v)| k == "net.ipv6.conf.wlan0.accept_dad" && *v == "0")
        );
        assert!(
            sysctls
                .iter()
                .any(|(k, v)| k == "net.ipv6.conf.wlan0.dad_transmits" && *v == "0")
        );
        // P2-1: invalid / injected iface names rejected cleanly.
        assert!(recommended_ap_ipv6_sysctls("../all").is_empty());
        assert!(recommended_ap_ipv6_sysctls("wlan0;reboot").is_empty());
    }

    #[test]
    fn p0_5_and_p2_1_multibyte_utf8_and_malformed_lines_never_panic_or_abort_scan() {
        // 32-byte non-ASCII UTF-8 token (16 x 2-byte 'é') + malformed scope line BEFORE valid wlan0!
        let hostile = "\
badhex 01 80 ZZZ 80 wlan0
éééééééééééééééé 03 40 20 80 wlan0
fe80000000000000021122fffe334455 03 40 20 80 wlan0
";
        let parsed = parse_proc_if_inet6(hostile, "wlan0").unwrap();
        assert_eq!(parsed.scoped_literal(), "fe80::211:22ff:fe33:4455%wlan0");
    }
}
