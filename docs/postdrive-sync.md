# Post-Drive Bounded VIP Power-Hold, Home Wi-Fi STA Sync & Signed OTA (`greenlight-sync`, Issue #4)

## 1. Architecture & Battery Safety Invariants

Greenlight OS uses the Mazda Connect Gen-1 Renesas VIP MCU's power-hold capability (`MSG_POWER_HOLD 0x0043='1'`, `MSG_MAP_POWERDOWN_READY 0x0051='0'`) to perform brief, dark-screen Home Wi-Fi sync after parking — **without ever risking 12 V starter battery drain**:

1. **Hard Wall-Clock Ceilings (`PostDrivePolicy`):**
   - Default calibrated hold: **90 s** (inside Mazda's stock 60–120 s normal save window).
   - Hard absolute cap: **180 s** (enforced even if misconfigured).
   - Conservative uncalibrated cap: **45 s** whenever ATOD battery voltage scaling is not yet DPS-150 calibrated.
2. **ATOD Battery Voltage Guard (`0x0081` / `0x0083`):**
   - Sustained low-voltage cutoff: **`11.9 V` (`11_900 mV`)** across 2 consecutive samples → abort sync, tear down Wi-Fi STA, yield to `0.002 A` deep sleep.
   - Critical single-sample emergency cutoff: **`11.5 V` (`11_500 mV`)** → immediate yield.
   - Stale ATOD guard: when calibrated, if ATOD telemetry stops arriving for **`15 s`** → yield cleanly rather than running blind.
3. **Instant Yield on `MSG_SAFE_SHUTDOWN (0x00e1)`:** Immediately aborts sync, drops Wi-Fi STA, sets backlight `0`, and sends `SignalPowerdownReady` + `SetPowerHold(false)` → `0.001–0.002 A` deep sleep.
4. **FMVSS 111 Reverse Inhibit:** While hardware Reverse is engaged, ACC-OFF darkening and sleep/powerdown are unconditionally inhibited.
5. **0.41 s USB/SD Power-Cut Sequencing:** On `AccChanged { on: false }`, the state machine immediately sets backlight to `0` and emits `QuiesceRemovableStorage { deadline_ms: 250 }` so `greenlight-persist` flushes dirty state and remounts SD/USB read-only **before** switched ACC pin `1K` drops USB/SD power at **`0.41 s`**.

---

## 2. WL1285Q Sequential AP → STA Switch & Firewall

Internal TI WL1285Q (`usdhc2`, B+-powered) transitions sequentially from CarPlay AP to Home Wi-Fi STA with **zero firmware reload** (`wl128x-fw-5-sr.bin` / `wl128x-fw-5-mr.bin`):

1. Stop `hostapd` & `udhcpd`; flush `192.168.100.1/24` on `wlan0`.
2. `ip link set wlan0 down` → `iw dev wlan0 set type managed` → `ip link set wlan0 up`.
3. **Mandatory fail-closed security gate (BEFORE `wpa_supplicant`):**
   - Drop IPv6 RAs & disable IPv6 on `wlan0` (`/proc/sys/net/ipv6/conf/wlan0/accept_ra=0`, `disable_ipv6=1`).
   - Install strict inbound `GREENLIGHT_STA_IN` `iptables` DROP chain allowing **only** `ESTABLISHED,RELATED` + DHCPv4 UDP port 68 (blocking `telnet:2323` and all unsolicited LAN ingress).
   - If firewall installation fails, `WifiStaController` aborts immediately without ever associating.
4. Write `0600` hardened `wpa_supplicant.conf` (`key_mgmt=WPA-PSK`, `proto=RSN`, `pairwise=CCMP`, `group=CCMP`; rejects control chars/quotes/backslashes), associate, and acquire DHCPv4 lease via `udhcpc`.
5. On completion, error, low voltage, `MSG_SAFE_SHUTDOWN`, or ACC ON: unconditionally stop `udhcpc`/`wpa_supplicant`, delete temporary `wpa_supplicant.conf`, clear firewall rules, and power down `wlan0` (or restore CarPlay AP on ACC ON).

---

## 3. Signed OTA Manifest, 0.41 s Storage Reality & A/B Handoff Contract

### Pure-Rust Ed25519 + SHA-256 Verification
- Zero external crypto dependencies (`crates/greenlight-sync/src/crypto.rs`): RFC 8032 Ed25519 (strict canonical $S < L$ and $y < 2^{255}-19$) + FIPS 180-4 SHA-256/SHA-512.
- Every `SignedOtaEnvelope` is verified against `TrustedKeyring` (`greenlight-ota-v1\n` domain separation), monotonic anti-rollback `version_code`, expiration timestamp, target board `"mazda-gen1-imx6q"`, `https://`-only URLs, safe relative paths, and a `64 MiB` RAM staging budget.

### Handling the 0.41 s ACC-OFF SD/USB Power Drop
Because external USB/SD loses power `0.41 s` after ACC OFF while internal NOR/NAND/eMMC stays disabled (zero-brick policy):

1. **During Post-Drive ACC-OFF STA Sync (SD unpowered):**
   - Upload RAM-buffered Flight Recorder incident summaries / telemetry (requires zero SD writes).
   - Fetch & verify the Ed25519-signed OTA manifest and stage verified assets into RAM (`/dev/shm/greenlight-ota-stage`, `<= 64 MiB`).
   - If the driver returns (`ACC ON`) before VIP sleep, the RAM-staged release can commit immediately once `/dev/sda` re-enumerates; otherwise availability is reported for the next driveway ACC-ON update window.
2. **Driveway ACC-ON / B+-Powered SD Commit (`commit_staged_release_to_cmuboot`):**
   - Selects the **inactive A/B slot** (`SlotA` `/dev/sda2` ↔ `SlotB` `/dev/sda3`, staging into `CMUBOOT/boot-a/` or `boot-b/`).
   - Re-verifies SHA-256 of all 4 boot payloads (`kexec_module`, `kernel`, `dtb`, `initramfs`), fsyncs each file, and atomically writes `cmu-boot.toml` (`schema = 1`, `max_unsettled_boots = 2`, `defer_on_reverse = true`, `escape_hatch = "hold-back"`).
   - On next boot, `greenlight-boot` verifies all 4 hashes, decrements the attempt counter before kexec, and requires Greenlight OS to run `greenlight-boot settle` once healthy — preserving zero-brick rollback safety.

---

## 4. Bench Measurement Checklist for CMU Controller (`t54`)

Execute on the live DPS-150 bench CMU (`10.94.70.12`) before enabling calibrated post-drive hold in production:

### Test 1 — Renesas VIP Hard-Cut Failsafe Ceiling
- [ ] Boot Greenlight OS with `MSG_POWER_HOLD=1`, `MSG_MAP_POWERDOWN_READY=0`, `DO_WDI` + `0x0030` heartbeats active, and LVDS backlight set to `0`.
- [ ] Drop ACC relay OFF at `t = 0.00 s` and record timestamps for:
  1. VIP `0x0041`/`0x0044` ACC-OFF RX frame (`t_acc_off`)
  2. USB hub / SD `/dev/sda` disconnect in `dmesg` (verify `~0.41 s`)
  3. Arrival of `MSG_SAFE_SHUTDOWN (0x00e1)` (if sent prior to hard cut)
  4. DPS-150 current drop to `0.001–0.002 A` (`t_hard_cut`)
- [ ] Verify `DEFAULT_CALIBRATED_HOLD_MS` (`90 s`) sits comfortably below `t_hard_cut - 10 s` (adjust policy if VIP cuts earlier, e.g., `60 s`).

### Test 2 — ATOD `0x0081` / `0x0083` Battery Voltage Calibration Sweep (DPS-150)
- [ ] Log raw 20-byte VIP SPI RX frames for MsgIDs `0x0081` and `0x0083` while stepping DPS-150 supply voltage across:
  - `14.2 V` (`14_200 mV`)
  - `13.2 V` (`13_200 mV`)
  - `12.6 V` (`12_600 mV`)
  - `12.2 V` (`12_200 mV`)
  - `11.9 V` (`11_900 mV`)
  - `11.5 V` (`11_500 mV`) *(do not drop below `11.0 V`)*
- [ ] Identify exact `(msg_id, byte_offset, U8/U16 endianness)` carrying battery voltage.
- [ ] Run `greenlight-sync atod-calibrate --raw-low <R_11.5V> --mv-low 11500 --raw-high <R_14.2V> --mv-high 14200 --check-raw <R_12.6V>` and confirm residual error is `< ±50 mV` across all intermediate points.

### Test 3 — WL1285Q AP → STA Sequential Switch & Firewall Verification
- [ ] Confirm `wpa_supplicant`, `udhcpc`, `iptables`, and `/etc/ssl/certs/ca-certificates.crt` are staged in overlay.
- [ ] Run sequential switch (`stop hostapd/udhcpd` → `iw dev wlan0 set type managed` → `accept_ra=0`, `disable_ipv6=1`, `GREENLIGHT_STA_IN` DROP → `wpa_supplicant` → `udhcpc`) and confirm:
  - Zero `wlcore` firmware reload or kernel warnings in `dmesg`
  - Valid DHCPv4 lease & outbound HTTPS fetch succeeds
  - Unsolicited inbound TCP probe to CMU `wlan0` IP port `2323` from another LAN host is **dropped**

### Test 4 — Instant Yield to `0.002 A` Deep Sleep
- [ ] During active STA sync, step DPS-150 down to `11.5 V` (or inject `MSG_SAFE_SHUTDOWN`) and confirm Wi-Fi teardown + `MAP_Powerdown_Ready=1` + `Power Hold=0` reaches `0.001–0.002 A` within `< 2 s`.
