//! Apple `00:A0:40` Wireless CarPlay 802.11 Beacon / Probe-Response Vendor Information Element.
//!
//! iOS `wifid` requires the AP's Beacon and Association Response frames to carry the
//! `0xDD` vendor-specific IE under OUI `00:A0:40` subtype `0x00` with Wireless CarPlay
//! device capability flags (`0x0022`) and the accessory's Bluetooth + Wi-Fi MAC addresses.
//! Without this IE, iOS `wifid` classifies the scanned BSSID as a standard infrastructure
//! network (`type=0`) and refuses to match it against the CarPlay profile (`type=1`).

pub const APPLE_CARPLAY_OUI: [u8; 3] = [0x00, 0xA0, 0x40];
pub const CARPLAY_IE_SUBTYPE: u8 = 0x00;
pub const CARPLAY_WIRELESS_FLAGS: [u8; 2] = [0x00, 0x22];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CarPlayVendorIeConfig {
    pub name: String,
    pub manufacturer: String,
    pub model: String,
    pub oui: [u8; 3],
    pub bt_mac: [u8; 6],
    pub wifi_mac: [u8; 6],
}

impl CarPlayVendorIeConfig {
    /// Build a clean Greenlight-branded CarPlay Vendor IE config from runtime MAC addresses.
    pub fn greenlight(bt_mac: [u8; 6], wifi_mac: [u8; 6]) -> Self {
        Self {
            name: "Greenlight".into(),
            manufacturer: "Greenlight".into(),
            model: "Greenlight".into(),
            oui: [wifi_mac[0], wifi_mac[1], wifi_mac[2]],
            bt_mac,
            wifi_mac,
        }
    }

    /// Encode the complete 802.11 Vendor-Specific IE (`0xDD <len> <payload>`).
    pub fn encode(&self) -> Vec<u8> {
        let mut payload = Vec::with_capacity(68);
        payload.extend_from_slice(&APPLE_CARPLAY_OUI);
        payload.push(CARPLAY_IE_SUBTYPE);

        push_tlv(&mut payload, 0x00, &CARPLAY_WIRELESS_FLAGS);
        push_cstr_tlv(&mut payload, 0x01, &self.name);
        push_cstr_tlv(&mut payload, 0x02, &self.manufacturer);
        push_cstr_tlv(&mut payload, 0x03, &self.model);
        push_tlv(&mut payload, 0x04, &self.oui);
        push_tlv(&mut payload, 0x06, &self.bt_mac);
        push_tlv(&mut payload, 0x07, &self.wifi_mac);

        let mut ie = Vec::with_capacity(2 + payload.len());
        ie.push(0xDD);
        ie.push(payload.len() as u8);
        ie.extend_from_slice(&payload);
        ie
    }

    /// Format as lowercase hex suitable for `hostapd.conf` `vendor_elements=` / `assocresp_elements=`.
    pub fn to_hostapd_hex(&self) -> String {
        let bytes = self.encode();
        let mut s = String::with_capacity(bytes.len() * 2);
        for b in bytes {
            use std::fmt::Write;
            let _ = write!(&mut s, "{b:02x}");
        }
        s
    }
}

fn push_tlv(out: &mut Vec<u8>, tag: u8, val: &[u8]) {
    out.push(tag);
    out.push(val.len() as u8);
    out.extend_from_slice(val);
}

fn push_cstr_tlv(out: &mut Vec<u8>, tag: u8, text: &str) {
    let mut buf = text.as_bytes().to_vec();
    buf.push(0);
    push_tlv(out, tag, &buf);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_valid_80211_vendor_ie_with_bt_and_wifi_macs() {
        let cfg = CarPlayVendorIeConfig::greenlight(
            [0x02, 0x11, 0x22, 0x33, 0x44, 0x55],
            [0x02, 0x11, 0x22, 0x33, 0x44, 0x56],
        );
        let raw = cfg.encode();
        assert_eq!(raw[0], 0xDD);
        assert_eq!(raw[1] as usize, raw.len() - 2);
        assert_eq!(&raw[2..6], &[0x00, 0xA0, 0x40, 0x00]);
        assert_eq!(&raw[6..10], &[0x00, 0x02, 0x00, 0x22]);
        let hex = cfg.to_hostapd_hex();
        assert!(hex.starts_with("dd4400a0400000020022"));
        assert!(hex.ends_with("06060211223344550706021122334456"));
    }
}
