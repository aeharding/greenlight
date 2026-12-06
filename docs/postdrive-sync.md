# Post-Drive Bounded VIP Power-Hold, Home Wi-Fi STA Sync & Signed OTA (`greenlight-sync`, Issue #4)

## 1. Architecture & Battery Safety Invariants

Greenlight OS uses the Mazda Connect Gen-1 Renesas VIP MCU's power-hold capability (`MSG_POWER_HOLD 0x0043='1'`, `MSG_MAP_POWERDOWN_READY 0x0051='0'`) to perform brief, dark-screen Home Wi-Fi sync after parking — **without ever risking 12 V starter battery drain**:

1. **Hard Wall-Clock Ceilings (`PostDrivePolicy::sanitized` & Mazda Gen-1 Empirical Margin):**
   - **Layer-2 generic policy (`crates/greenlight-sync::power_hold`):** Default calibrated hold `90 s`, hard absolute overall ACC-OFF ceiling `180 s` (`ABSOLUTE_MAX_HOLD_MS`), conservative uncalibrated cap `45 s` (`UNCALIBRATED_MAX_HOLD_MS`).
   - **Mazda Gen-1 daemon clamp (`crates/greenlight-daemon::postdrive`):** Real-silicon measurement proved the Renesas VIP MCU hard-cuts power at **`T + 63.82 s`** (exact **`60.0 s`** post-`0x0041 [02, 00]`, zero `0x00e1` warning). `greenlightd` therefore clamps Mazda Gen-1 holds to **`<= 50 s`** (`MAZDA_GEN1_MAX_HOLD_MS`), defaulting to **`45 s` calibrated** (`MAZDA_GEN1_DEFAULT_CALIBRATED_HOLD_MS`) and **`35 s` uncalibrated fail-closed** (`MAZDA_GEN1_UNCALIBRATED_MAX_HOLD_MS`) so Wi-Fi STA teardown + zeroized PSK wipe + `0x0051` + `0x0043='0'` always complete with `>= 10 s` safety margin before VIP hard-cut (and `#3` Pre-Wake enforces the matching `<= 50 s` timeout / `53 s` VIP defense-in-depth ceiling).
   - Clamped phase bounds: `storage_quiesce_wait_ms <= 1_000 ms`, `teardown_timeout_ms <= 5_000 ms`, `atod_stale_timeout_ms` clamped to `1_000..=30_000 ms` (never disabled), `low_voltage_debounce` clamped to `1..=5`.
2. **2-Layer Car HAL ATOD Battery Voltage Guard (`0x0081` / `0x0083` → `PowerEvent::BatteryVoltageMv`):**
   - **Layer 1 (`crates/greenlight-hal-mazda-gen1::vip`):** Owns all Mazda Gen-1 Renesas VIP SPI ATOD MsgID (`0x0081`/`0x0083`) capture, `AtodCalibration::from_two_points()` (`U8` / `U16` LE/BE), and plausible-bounds validation (`0..=20_000 mV`, rejecting zero scale/denominator and pegged `0xFFFF` ADC faults fail-closed). `VipLinkState::set_atod_calibration(...)` defaults to `None` (uncalibrated, emitting zero voltage events) and emits vehicle-agnostic `CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv })` only when calibrated and plausible.
   - **Layer 2 (`crates/greenlight-sync::power_hold`):** Strictly vehicle-agnostic (`BatteryTelemetryMode::{Uncalibrated, Calibrated}` — zero Mazda VIP MsgID constants or SPI parsing). Consumes `greenlight-hal` events natively via `PowerHoldEvent::from_hal_event(&CarEvent)` and `PostDriveController::on_hal_event(now_ms, &CarEvent)` while also rejecting implausible `> 20_000 mV` readings fail-closed as defense in depth.
   - Sustained low-voltage cutoff: **`< 11.9 V` (`11_900 mV`)** across 2 consecutive samples with **`150 mV` recovery hysteresis** (voltage must recover to `>= low + 150 mV` to reset the streak, preventing ADC noise or Wi-Fi TX current ripple from defeating the cutoff) → abort sync, tear down Wi-Fi STA, yield to `0.002 A` deep sleep.
   - Critical single-sample emergency cutoff: **`<= 11.5 V` (`11_500 mV`)** enforced across **all active post-drive states** (`QuiescingStorage`, `HoldingForSync`, and `TearingDown`) → immediate yield.
   - Stale ATOD guard: when calibrated (`BatteryTelemetryMode::Calibrated`), if valid `BatteryVoltageMv` telemetry stops arriving for `atod_stale_timeout_ms` (default **`15 s`**, never disabled) → yield cleanly rather than running blind.
3. **Instant Yield on `MSG_SAFE_SHUTDOWN (0x00e1)`:** Immediately aborts sync, drops Wi-Fi STA, sets backlight `0`, and sends `SignalPowerdownReady` + `SetPowerHold(false)` → `0.001–0.002 A` deep sleep.
4. **FMVSS 111 Reverse Inhibit & Backlight/Recovery Continuity:**
   - While hardware Reverse is engaged, ACC-OFF darkening and sleep/powerdown are unconditionally inhibited.
   - `PostDriveController` explicitly tracks `display_darkened`, `wifi_ap_displaced`, and `storage_quiesced`. Whenever `ReverseChanged { engaged: true }` or `AccChanged { on: true }` occurs while `display_darkened`, LVDS backlight brightness is **immediately restored** (`DisplayCommand::SetBrightness { level: restore_brightness }`, clamped `1_200..=5_000`, default `5_000`) so the Reverse camera/screen is never left black.
   - On `AccChanged { on: true }`, `RestoreCarPlayAp` and `ResumeRemovableStorage` are always emitted whenever displaced/quiesced — including across `HoldingForSync -> Reverse -> ACC_ON` and `Sleeping -> ACC_ON`.
5. **0.41 s USB/SD Power-Cut Sequencing:** On `AccChanged { on: false }`, the state machine immediately sets backlight to `0` and emits `QuiesceRemovableStorage { deadline_ms: 250 }` so `greenlight-persist` flushes dirty state and remounts SD/USB read-only **before** switched ACC pin `1K` drops USB/SD power at **`0.41 s`**.

---

## 2. WL1285Q Sequential AP → STA Switch, Firewall & PSK Hygiene

Internal TI WL1285Q (`usdhc2`, B+-powered) transitions sequentially from CarPlay AP to Home Wi-Fi STA with **zero firmware reload** (`wl128x-fw-5-sr.bin` / `wl128x-fw-5-mr.bin`):

1. Stop `hostapd` & `udhcpd`; flush `192.168.100.1/24` on `wlan0`.
2. Bring `wlan0` **DOWN** and switch to `managed` mode (`ip link set wlan0 down` → `iw dev wlan0 set type managed`), keeping the link **DOWN**.
3. **Mandatory fail-closed security gate (BEFORE `ip link set wlan0 up` and `wpa_supplicant`):**
   - Drop IPv6 RAs & disable IPv6 on `wlan0` (`/proc/sys/net/ipv6/conf/wlan0/accept_ra=0`, `disable_ipv6=1`).
   - Install strict `iptables` containment chains on `wlan0`:
     - `GREENLIGHT_STA_IN` (`INPUT -i wlan0`): allow only `ESTABLISHED,RELATED` + DHCPv4 replies (`udp --sport 67 --dport 68`), `DROP` all unsolicited LAN ingress (including `telnet:2323`).
     - `GREENLIGHT_STA_OUT` (`OUTPUT -o wlan0`): allow only `ESTABLISHED,RELATED` + DHCPv4 (`udp --sport 68 --dport 67`) + DNS (`udp/tcp --dport 53`) + HTTPS (`tcp --dport 443`), `DROP` rest.
     - `GREENLIGHT_STA_FWD` (`FORWARD -i/-o wlan0`): unconditionally `DROP` all forwarding/bridging.
   - Partial firewall failures always trigger cleanup (`clear_sta_firewall` loops `iptables -D` until absent); `wlan0` is never brought UP if firewall installation fails.
   - **Kernel Netfilter Support (`board/mazda-gen1/kernel.fragment`):** Enabled `CONFIG_NETFILTER=y`, `CONFIG_NETFILTER_ADVANCED=y`, `CONFIG_NF_CONNTRACK=y`, `CONFIG_NETFILTER_XTABLES=y`, `CONFIG_NETFILTER_XTABLES_LEGACY=y`, `CONFIG_IP_NF_IPTABLES=y`, `CONFIG_IP_NF_IPTABLES_LEGACY=y`, `CONFIG_IP_NF_FILTER=y`, `CONFIG_NETFILTER_XT_MATCH_CONNTRACK=y`, `CONFIG_NETFILTER_XT_MATCH_STATE=y`, `CONFIG_NF_TABLES=y`, `CONFIG_NF_TABLES_IPV4=y`, `CONFIG_NFT_COMPAT=y`, and `CONFIG_NFT_CT=y` so both `iptables-legacy` and `iptables-nft` work cleanly on Linux 7.x while keeping all 13 zero-brick Kconfig locks disabled.
   - **Opt-In Daemon Integration & RAM-Staged Overlay (`crates/greenlight-daemon/src/postdrive.rs`, `crates/greenlight-daemon/src/vip_loop.rs`, `scripts/build-cmu-image.sh`, `board/mazda-gen1/init/lib-runtime.sh`):** Strictly disabled by default for v1.0 offline daily-driver boots (zero extra VIP TX frames and zero calibration file I/O when opt-in flags are OFF). Opt in on the CMU via `greenlightd --cmu --enable-postdrive-sync` (or `GREENLIGHT_ENABLE_POSTDRIVE_SYNC=1`, which auto-defaults to RAM-staged `/etc/greenlight/atod-calibration.json` from `board/mazda-gen1/atod-calibration.json` and active `0x0080 [0x03]` VIP ATOD battery polling every `2 s`, overridable via `--atod-calibration <JSON>` / `--vip-atod-poll <0x0080|0x0082[:HEX]|off>` / `--vip-atod-poll-ms <500..=30000>`, plus owner-only `0600`/`0400` `--postdrive-profile <JSON>` hydrated lazily while `Driving` once USB SD `GL_DATA` mounts at `/mnt/data`). Under `./scripts/build-cmu-image.sh --with-postdrive-sta` (`GREENLIGHT_STAGE_POSTDRIVE_STA=1`), the build computes the exact transitive `DT_NEEDED` closure for `wpa_supplicant`, `iw`, `iptables` (+ `xtables` plugins), `udhcpc` + `/usr/share/udhcpc/default.script`, `curl`, `hostapd`, `greenlight-sync`, `greenlight-mazda-atod`, `libnss_files.so.2`, `libnss_dns.so.2`, and `/etc/ssl/certs/ca-certificates.crt`, emits `/etc/greenlight/postdrive-sta.manifest`, and enables `hosts: files dns` in `/etc/nsswitch.conf`. At boot, `link_sysroot_overlay` materializes every manifest entry into RAM root (`tmpfs`) **before** symlinking `/mnt/sys`, so the empirical Mazda Gen-1 ACC-OFF USB/SD rail drop never causes demand-paged `SIGBUS` (`Bus error`). All Wi-Fi STA/OTA work executes asynchronously on a dedicated `gl-postdrive-worker` thread with `<= 100 ms` cooperative cancellation (`wait_sta_associated`, `udhcpc`, `curl`) so `run_daemon_vip_loop` never stalls `DO_WDI`, `ACC ON` CarPlay AP recovery, or `0 ms` FMVSS 111 Reverse (`>= 1_500` backlight restore floor).
4. Bring `wlan0` **UP** (`ip link set wlan0 up`).
5. Write hardened WPA2-AES (`key_mgmt=WPA-PSK`, `proto=RSN`, `pairwise=CCMP`, `group=CCMP`, no unused `ctrl_interface`, printable ASCII `0x20..=0x7e` PSK) into `/run/greenlight/sta-wpa.conf` (inside a `0700` non-symlink directory, opened via `O_CREAT | O_EXCL | O_NOFOLLOW` + `fchmod(0600)`), zeroizing the rendered config in RAM immediately after write (`HomeWifiProfile::psk` is redacted in `Debug` and zeroized on `Drop`). Start `wpa_supplicant` (`-P /run/greenlight/sta-wpa-wlan0.pid`) and `udhcpc` (`-p /run/greenlight/sta-udhcpc-wlan0.pid`).
6. On completion, error, low voltage, `MSG_SAFE_SHUTDOWN`, ACC ON, or controller `Drop`: stop strictly the PID-scoped STA daemons (`SIGTERM` → wait → `SIGKILL`, never blanket `killall udhcpc`), overwrite `/run/greenlight/sta-wpa.conf` with zeros + `fsync` before unlinking, bring `wlan0` DOWN, clear firewall rules, and restore `net.ipv6.conf.<iface>.disable_ipv6=0` + `iw dev wlan0 set type __ap` on AP return so Wireless CarPlay IPv6 link-local (`fe80::`) Bonjour/mDNS continues working.

---

## 3. Signed OTA Manifest, 0.41 s Storage Reality & A/B Handoff Contract

### Pure-Rust Ed25519 + SHA-256 Verification
- Zero external crypto dependencies (`crates/greenlight-sync/src/crypto.rs`): RFC 8032 Ed25519 (strict canonical $S < L$, $y < 2^{255}-19$, **rejects all small-order 8-torsion public keys `A` and signature points `R`** including `00..00` and `0100..00`) + FIPS 180-4 SHA-256/SHA-512.
- Every `SignedOtaEnvelope` is bounded to `<= 256 KiB` before verification, verified against `TrustedKeyring` (`greenlight-ota-v1\n` domain separation), monotonic anti-rollback `version_code`, validity window (`expires_epoch_s >= issued_epoch_s > 0`), fail-closed clock check (`now_epoch_s > 0`, unless `allow_unverified_clock` is explicitly opted in), target board `"mazda-gen1-imx6q"`, control-character-free `release_id`/`board`/`cmdline`, valid `https://` URLs with host, unique safe relative paths & unique boot payload kinds/basenames, and a `64 MiB` RAM staging budget.
- CLI signing (`greenlight-sync pubkey` / `sign-manifest`) loads Ed25519 seeds strictly from `--seed-file` (checked `0600`/`0400` + `O_NOFOLLOW` + bounded read) or `--seed-stdin`, scrubs seeds from RAM on drop, and writes `--out` atomically.
- **Production Linux HTTPS Transport (`CurlOtaTransport` in `crates/greenlight-sync/src/ota.rs`):** Enforces `-q` (disables `~/.curlrc`), scrubs proxy & TLS/CA override env vars (`HTTP_PROXY`/`HTTPS_PROXY`/`CURL_CA_BUNDLE`/`SSL_CERT_FILE`/`SSLKEYLOGFILE`), validates `https://` URLs and a non-symlink regular-file CA bundle (`O_NOFOLLOW`), enforces TLS 1.2+ (`--tlsv1.2`), `--cacert <ca_bundle_path>`, `--proto =https --proto-redir =https`, `--globoff`, `--max-filesize <max_bytes>`, bounded timeouts/redirects, optional validated `--interface <iface>`, and `--` immediately before `<url>`, while streaming in 64 KiB chunks with live Rust byte-cap enforcement (killing and reaping `curl` immediately on chunked overflow or writer error, and draining stderr concurrently with a 4 KiB cap).

### Handling the 0.41 s ACC-OFF SD/USB Power Drop
Because external USB/SD loses power `0.41 s` after ACC OFF while internal NOR/NAND/eMMC stays disabled (zero-brick policy):

1. **During Post-Drive ACC-OFF STA Sync (SD unpowered):**
   - Upload RAM-buffered Flight Recorder incident summaries / telemetry (requires zero SD writes).
   - Fetch & verify the Ed25519-signed OTA manifest and stream-download verified assets in 64 KiB chunks into RAM (`/dev/shm/greenlight-ota-stage`, `0700` dir, `O_NOFOLLOW | O_EXCL | 0600` files, `<= 64 MiB`, RAII drop-guard cleanup on any error).
   - If the driver returns (`ACC ON`) before VIP sleep, the RAM-staged release can commit immediately once `/dev/sda` re-enumerates; otherwise availability is reported for the next driveway ACC-ON update window.
2. **Driveway ACC-ON / B+-Powered SD Commit (`commit_staged_release_to_cmuboot`):**
   - Selects the **inactive A/B slot** (`SlotA` `/dev/sda2` ↔ `SlotB` `/dev/sda3`, staging into `CMUBOOT/boot-a/` or `boot-b/`), rejects conflicting `root=` overrides in `manifest.cmdline`, and fsyncs `CMUBOOT` after creating the slot directory.
   - Stream-copies and re-verifies SHA-256 of all 4 boot payloads (`kexec_module`, `kernel`, `dtb`, `initramfs`) in 64 KiB chunks via unique `.tmp.<pid>.<seq>` files + `fsync` + atomic `rename` + `fsync_dir` (`O_NOFOLLOW | O_DIRECTORY`), keeping peak heap overhead at ~64 KiB. Non-boot assets (`FmStationDb`, `OsmTiles`) remain staged in RAM for `greenlight-persist` (`p4`) and are not written to `CMUBOOT`.
   - Atomically writes `cmu-boot.toml` (`schema = 1`, `max_unsettled_boots = 2`, `defer_on_reverse = true`, `escape_hatch = "hold-back"`) with control-char rejection & full TOML escaping, then removes stale `cmu-boot.state` + `fsync_dir` so `greenlight-boot` grants the new slot a clean fresh attempt budget.
   - On next boot, `greenlight-boot` verifies all 4 hashes, decrements the attempt counter before kexec, and requires Greenlight OS to run `greenlight-boot settle` once healthy — preserving zero-brick rollback safety.

---

## 4. Bench Measurement Checklist

Execute on the live DPS-150 bench CMU (`<CMU_IP>`) before enabling calibrated post-drive hold in production:

### Test 1 — Renesas VIP Hard-Cut Failsafe Ceiling *(Verified on Real Mazda3 Gen-1 Silicon!)*
- [x] Booted Greenlight OS with `MSG_POWER_HOLD=1` (`0x0043 [0x31]`), `MSG_MAP_POWERDOWN_READY=0`, `DO_WDI` + `0x0030` heartbeats active, and RAM-locked (`mlockall`) VIP SPI probe.
- [x] Dropped ACC relay OFF at `t = 0.000 s` (fixed `12.02 V`) and measured exact silicon timeline:
  1. `T + 0.130 s`: `EXT4-fs` / USB-SD rail drop (`0.13–0.49 s` window)
  2. `T + 0.238 s`: `DI_ACC_SENSE` (`gpio106`) `0 -> 1`
  3. `T + 1.032 s`: VIP `0x0044 [02, 00]` power-mode transition
  4. `T + 3.716 s`: VIP `0x0041 [02, 00]` standby notification
  5. `T + 18–20 s`: secondary rail drop (`0.52 A -> 0.336 A`) while i.MX6Q + VIP SPI + ATOD remain 100% live
  6. **`T + 63.82 s`: VIP hard-cut (exact `60.0 s` post-`0x0041`, zero `0x00e1` warning)** → `0.002 A` deep sleep at `64.58 s`.
- [x] Tightened Mazda Gen-1 daemon hold ceiling to **`<= 50 s`** (`45 s` calibrated / `35 s` uncalibrated, plus `<= 50 s` / `53 s` VIP ceiling in `#3` Pre-Wake) so clean teardown + PSK scrub + `0x0051` + `0x0043='0'` always complete with `>= 10 s` safety margin before VIP hard-cut.

### Test 2 — ATOD `0x0080 [0x03]` → `0x0081` Battery Voltage Calibration Sweep *(Verified 5/5 PASS on Real Silicon!)*
- [x] Disassembled stock `libjcitaplgatodl.so` and verified across ADC channels `0..15` (`12.02 V` vs `13.20 V`):
  - **Host TX request:** `msg_id = 0x0080`, `len = 1`, `payload = [0x03]` (ADC channel 3; responds live throughout ACC-OFF hold; `0x0082` returns empty `0x0083 len=0`).
  - **VIP RX response:** `msg_id = 0x0081`, `len = 2`, `byte_offset = 0`, `width = U16 LittleEndian` (10-bit ADC count).
- [x] Swept bench PSU across 7 points (`14.20 V → 763`, `13.20 V → 708`, `12.60 V → 675`, `12.20 V → 654`, `12.02 V → 646`, `11.90 V → 638`, `11.50 V → 616`), yielding **`18.367 mV/LSB + 186 mV`** (`numerator_mv = 18367`, `denominator = 1000`, `offset_mv = 186`, all 5 intermediate residuals inside `±31 mV < ±50 mV`).
- [x] Committed verified `board/mazda-gen1/atod-calibration.json`, staged into initramfs RAM `/etc/greenlight/atod-calibration.json`, and auto-defaulted opt-in `--enable-postdrive-sync` / `--enable-prewake` to poll `0x0080 [0x03]` every `2 s` (keeping zero extra VIP TX when both opt-in flags are OFF).

### Test 3 — WL1285Q AP → STA Sequential Switch & Firewall Verification
- [ ] Confirm kernel includes `CONFIG_NETFILTER=y`, `CONFIG_IP_NF_IPTABLES=y`, `CONFIG_NF_CONNTRACK=y` and overlay includes `wpa_supplicant`, `udhcpc`, `iptables`, and `/etc/ssl/certs/ca-certificates.crt`.
- [ ] Run sequential switch (`stop hostapd/udhcpd` → `ip link set wlan0 down` → `iw dev wlan0 set type managed` → `accept_ra=0`, `disable_ipv6=1`, `GREENLIGHT_STA_IN`/`OUT`/`FWD` → `ip link set wlan0 up` → `wpa_supplicant -P` → `udhcpc -p`) and confirm:
  - Zero `wlcore` firmware reload or kernel warnings in `dmesg`
  - Valid DHCPv4 lease & outbound HTTPS (TCP 443) fetch succeeds while non-allowlisted outbound ports (e.g., TCP 80/2323) are dropped
  - Unsolicited inbound TCP probe to CMU `wlan0` IP port `2323` from another LAN host is **dropped**
  - Returning to AP mode restores `disable_ipv6=0` and Wireless CarPlay IPv6 `fe80::` Bonjour/mDNS works immediately

### Test 4 — Instant Yield to `0.002 A` Deep Sleep
- [ ] During active STA sync, step DPS-150 down to `11.5 V` (or inject `MSG_SAFE_SHUTDOWN`) and confirm PID-scoped Wi-Fi teardown (without killing USB Ethernet `udhcpc`) + zeroized PSK removal + `MAP_Powerdown_Ready=1` + `Power Hold=0` reaches `0.001–0.002 A` within `< 2 s`.
