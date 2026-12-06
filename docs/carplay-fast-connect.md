# Wireless CarPlay Fast-Connect Architecture & Bench Profiler (Issue #3)

This document describes the architecture, safety invariants, and bench profiling workflow implemented for **Issue #3** to cut Wireless CarPlay time-to-glass from ~13.5 s down to **~4–6 s warm** and **0–2 s perceived** via Mazda BCM door-unlock headless pre-wake.

## 1. Latency Budget Breakdown

| Stage | Cold Baseline | Fast-Connect Warm | Door-Unlock Pre-Wake (Perceived after ACC ON) | Mechanism |
|---|---:|---:|---:|---|
| Boot / kernel / `greenlightd` | ~2.5 s | ~1.5 s | **0.0 s** (hidden) | Concurrent radio + DRM + VPU bring-up |
| `hostapd` + `wlan0` IPv6 DAD / DHCP | ~2.5 s | ~0.9 s | **0.0 s** (hidden) | `accept_dad=0`, `dad_transmits=0`, immediate `fe80::` mDNS (no IPv4 DHCP wait) |
| Passive BT discovery / iPhone reconnect | ~3.5 s | ~0.9 s | **0.0 s** (hidden) | `btmgmt fast-conn on` + race-free active BT page at `hci0` ready |
| iPhone Wi-Fi assoc + EAPOL + RTSP SETUP | ~4.4 s | ~2.1 s | **0–1.5 s** | `fe80::` `_carplay-ctrl._tcp` live before STA associates |
| `greenlight-vpu` spawn + CODA960 `SEQ_INIT` + 8x CMA/DMABUF | ~0.55 s | **~0.01 s** | **~0.01 s** | Persistent `greenlight-vpu --daemon` pre-warmed at boot |
| **Total** | **~13.5 s** | **~4.0–5.5 s** | **0.0–2.0 s** | Meets Issue #3 targets (`<= 6.0 s` warm, `<= 2.0 s` perceived) |

---

## 2. Pre-Warmed CODA960 VPU Daemon (`tools/greenlight-vpu/`)

### Why Cold VPU Init Cost 400–600 ms
When `catplay` spawns `greenlight-vpu` on RTSP `SETUP`, cold initialization previously paid:
1. Process `fork`/`exec` + dynamic linking (`libopenh264.so.7`, `libstdc++`).
2. Scanning `/dev/video0..23` for CODA960 H.264/YUV420.
3. First `VIDIOC_STREAMON(OUTPUT)` → `CODA_COMMAND_SEQ_INIT` + internal DPB CMA allocation.
4. `VIDIOC_REQBUFS(CAPTURE, 8)` (8 × 576 KiB = 4.6 MiB CMA) + `mmap` × 8 + `VIDIOC_EXPBUF` × 8.

### Boot Pre-Warm + Transparent `<1 ms` Relay
- **Boot daemon:** Start `greenlight-vpu --daemon` concurrently with `greenlightd` at boot/pre-wake.
  - Injects an embedded 161-byte 800×480 **H.264 High Profile (`profile_idc=100`, CABAC, 8×8 transform) Level 3.1** Annex-B SPS+PPS+studio-black IDR (`tools/greenlight-vpu/prewarm_h264.h`, `max_num_ref_frames=4`, `max_num_reorder_frames=0`, `frame_cropping_flag=0`, padded with `filler_nal` `> 512 B` for immediate DMA fetch — matching live Apple CarPlay VideoToolbox streams; queues 2 dummy frames when `disable_reorder=0` so pre-warm never stalls 250 ms).
  - Completes `CODA_COMMAND_SEQ_INIT`, DPB allocation, 8× `CAPTURE` CMA allocation, `VIDIOC_EXPBUF` × 8, and `VIDIOC_STREAMON(CAPTURE)` during boot.
  - Subscribes to `V4L2_EVENT_SOURCE_CHANGE` (`POLLPRI` + `VIDIOC_DQEVENT`), monitors `V4L2_BUF_FLAG_ERROR`, and compares incoming SPS bytes against `active_sps`: matching High Profile CarPlay streams hit the zero-`SEQ_INIT` fast path, while any SPS/profile/geometry change cleanly reconfigures CODA960 while preserving cached SPS/PPS.
  - Tags synthetic frames with sentinel `PREWARM_TAG_SEQ = 0x7FFFFFFE` and advances `session_min_seq` per client so neither synthetic frames nor stale previous-session captures can ever present on screen.
  - Listens on owner-only (`0600`) `/run/greenlight/vpu-stream.sock` (`lstat(S_ISSOCK)` + live-daemon guard before unlink; `O_NOFOLLOW | O_CLOEXEC` on SHM/ring; `pending_hdr <= 64 KiB`; oversized `> 512 KiB` frames dropped safely without disabling CODA960).
- **Backward-compatible `supervisor.rs` handoff:**
  - By default (`--daemon` without `--eager-drm-register`), `greenlight-vpu` holds `CMD_REGISTER_BUFFERS` until the first real CarPlay VCL frame arrives (sending the already-exported `cap_dmabuf[0..cap_count]` fds in `<1 ms`), so unmodified `supervisor.rs` (which sets `dmabuf_stream_live = true` on `VideoEvent::Registered`) never spuriously switches to CarPlay view at boot.
  - Only pass `--eager-drm-register` after `supervisor.rs` gates `dmabuf_stream_live` on first `VideoEvent::Present` rather than `VideoEvent::Registered`.
- **Zero-change `catplay` compatibility:**
  - When `catplay` spawns `greenlight-vpu` in legacy stdin-pipe mode, `main()` probes `/run/greenlight/vpu-stream.sock` before opening SHM/VPU/OpenH264. If the daemon is live, it attaches as a lightweight `<1 ms` non-blocking byte relay; if absent (or `--standalone` is passed), it falls back cleanly to the original standalone decoder.
- **Warm reconnect reuse & live-scanout safety:**
  - On stream client disconnect (`EOF`), `greenlight-vpu --daemon` closes `ipc.fd` (delivering `CMD_STOP` + `EOF` so `greenlightd` unconditionally disables the overlay and stale Session 1 `CMD_RELEASE` messages are discarded by the kernel), waits ~2 VSYNCs (`40 ms`) while draining in-flight CODA960 captures so `cap_in_display` buffers are never overwritten on live scanout, and keeps CODA960 + all 8 exported DMABUF fds warm for the next session.

---

## 3. Headless Door-Unlock Pre-Wake (`crates/greenlight-fastconnect/src/prewake.rs`)

```mermaid
stateDiagram-v2
    [*] --> ColdSleep
    ColdSleep --> HeadlessPreWake: CAN door unlock (battery >= 11.8V)
    HeadlessPreWake --> Revealing: ACC/IGN ON (smooth ramp)
    Revealing --> Awake: Ramp complete
    HeadlessPreWake --> PreWakeTimedOut: Deadline (default 45s, hard cap <= 90s)
    HeadlessPreWake --> PoweringDown: Battery < 11.8V or SafeShutdown
    ColdSleep --> ReverseOverride: Reverse GPIO/CAN (0ms FMVSS 111)
    HeadlessPreWake --> ReverseOverride: Reverse GPIO/CAN (0ms FMVSS 111)
    PoweringDown --> ReverseOverride: Reverse GPIO/CAN (0ms FMVSS 111)
    ReverseOverride --> Awake: Reverse OFF & ACC/IGN ON
    ReverseOverride --> HeadlessPreWake: Reverse OFF & pre-wake active
    ReverseOverride --> PoweringDown: Reverse OFF & shutdown/timeout pending
```

### Hard Automotive Safety Invariants
1. **Strictly Opt-In & Fail-Closed (`greenlightd --cmu`):**
   - Disabled by default (`--enable-prewake` / `GREENLIGHT_ENABLE_PREWAKE=1` required) so v1.0 daily-driver behavior stays 100% unchanged until live in-car BCM door-unlock CAN capture and DPS-150 ATOD calibration are verified.
   - Layer-1 `greenlight-hal-mazda-gen1` requires explicit, validated JSON configs (no `Default`, symlink-rejected, `<= 64 KiB`):
     - `--atod-calibration <PATH>` (`GREENLIGHT_ATOD_CALIBRATION`): DPS-150 bench-verified `AtodCalibration` (from `greenlight-mazda-atod calibrate`) translating VIP `0x0081`/`0x0083` raw ADC counts to `PowerEvent::BatteryVoltageMv`. Without a valid calibration, `PreWakeCoordinator` drops uncalibrated voltage readings and fails closed on every door-unlock trigger.
     - `--prewake-door-rule <PATH>` (`GREENLIGHT_PREWAKE_DOOR_RULE`): in-car verified `DoorUnlockRule` (`msg_id`, `byte_offset`, `mask`, `expected`; rejects all reserved VIP control/power/ATOD/Reverse/input/radio MsgIDs) emitting `PowerEvent::DoorUnlockWake`.
   - Optional bench/HIL UDP triggers (`prewake-door-unlock`, `prewake-batt <mv>`, `prewake-acc on|off`) require BOTH `--enable-prewake` AND explicit `--prewake-bench-ctl` (`GREENLIGHT_PREWAKE_BENCH_CTL=1`) and remain disabled in production.
2. **Stealth Pre-Wake (Backlight `0` + System Audio Mute):**
   - In `HeadlessPreWake` (and `ColdSleep` when booted with `DI_ACC_SENSE` GPIO106 HIGH / `--prewake-start-standby`), LVDS hardware backlight is strictly clamped to `0` (`DayNightBacklightController::set_stealth_dark(true)`), Kodo black scrim is `255` (`1.0`), and system-wide audio mute (`AudioDspRouter::set_stealth_mute(true)`) silences **all** streams (Media, Navigation, Chime, Voice, Telephony) without clobbering the user's persisted `music_muted` preference.
   - Repeated door-unlock/ajar CAN frames are idempotent and **never** extend the 12V battery timeout deadline. On `ACC ON`, backlight reveals smoothly over `--prewake-reveal-ramp-ms` (default `250 ms`) and audio unmutes cleanly.
3. **FMVSS 111 `0 ms` Reverse Override:**
   - Engaging Reverse from *any* state (`ColdSleep`, `HeadlessPreWake`, `PreWakeTimedOut`, `PoweringDown`) immediately commands `SetBacklight { brightness >= 2500, ramp_ms: 0 }` (without overwriting the user's persisted Day/Night brightness), `EnterReverseCameraImmediate`, and `SetPowerHold { hold: true }`, and defers all timeouts/shutdowns until Reverse disengages.
   - Any active `Thermal` or `LowVoltage` shutdown is preserved across Reverse and resumes immediately on Reverse exit.
4. **12V Battery Fail-Safe Protection + VIP `95 s` Defense-in-Depth Ceiling:**
   - Pre-wake fails **closed** if calibrated battery telemetry is missing (`None`), stale (`> 10 s` at entry OR mid-pre-wake), or implausible (outside `6_000..=16_500 mV`, rejecting CAN SNA `0xFFFF` and `u32` overflow). Cached alternator voltage is cleared on `AccOff`.
   - `--prewake-min-battery-mv` is hard-floored at `>= 11_500 mV` (default `11_800 mV`), with `1.5 s` transient debounce for door-lock solenoid dips and `+400 mV` hysteresis on re-entry.
   - Unattended pre-wake is bounded per attempt (`--prewake-timeout-ms`, clamped `5_000..=90_000`, default `45_000`), cumulatively per ignition-off cycle (`<= 90 s` total, max 2 attempts with `30 s` cooldown), AND by an independent `95 s` VIP-thread ceiling (`VIP_PREWAKE_HARD_CEILING`) while ACC is OFF and Reverse is disengaged — protecting the 12V battery even if the UI thread ever stalls.

```bash
# Opt-in CMU launch once in-car BCM DoorUnlockRule & DPS-150 AtodCalibration are verified:
greenlightd --cmu \
  --enable-prewake \
  --atod-calibration /mnt/data/atod-calibration.json \
  --prewake-door-rule /mnt/data/bcm-door-unlock.json \
  --prewake-timeout-ms 45000 \
  --prewake-min-battery-mv 11800
```

---

## 4. Race-Free Active BT Paging & Immediate IPv6 `fe80::` mDNS

### Active Bluetooth Paging (`bt_pager.rs`)
- Issues an immediate outbound page (`0 ms` delay) toward the last-paired iPhone MAC the moment `hci0` comes online, with stepped backoff `[0, 650, 1300, 2200, 3200]` ms.
- Enforces single in-flight page discipline with a 4,500 ms hung-call watchdog (`CancelPage`).
- Classifies BlueZ `br-connection-busy` / `org.bluez.Error.InProgress` into `BusyOrInProgress` and yields (`900 ms`) so an inbound iPhone ACL connection wins cleanly instead of thrashing HCI.
- Immediately cancels pending retries on `InboundAclConnected` or `CarPlayWifiConnected`, and stops immediately on `AuthOrPairFailed` (no retry storm if user tapped "Forget This Car").

### Immediate IPv6 Link-Local `fe80::` mDNS (`mdns_ready.rs`)
- Apply AP-mode sysctls on `wlan0` **before** bringing up `hostapd` to eliminate Linux's default 1,000 ms IPv6 DAD stall:
  ```sh
  sysctl -w net.ipv6.conf.wlan0.disable_ipv6=0 \
            net.ipv6.conf.wlan0.accept_dad=0 \
            net.ipv6.conf.wlan0.dad_transmits=0 \
            net.ipv6.conf.wlan0.autoconf=0
  ```
- `parse_proc_if_inet6()` reads `/proc/net/if_inet6` directly in `<0.1 ms`, verifies `scope == 0x20` (`fe80::`) and `!(flags & 0x40)` (not `IFA_F_TENTATIVE`), and unlocks `_carplay-ctrl._tcp` mDNS announcement immediately on `hostapd` `AP-ENABLED` without waiting for `dnsmasq` IPv4 DHCP.

---

## 5. Bench Profiling Workflow (`greenlight-boot-prof`)

`greenlight-boot-prof` (built in `crates/greenlight-fastconnect` for both macOS host and ARMv7 CMU) streams mixed `BOOT_STAGE`, plain-text NDJSON (e.g., from `greenlight-replay` — note raw `.glrec` files use binary `GLR1` CRC32 framing), kernel `dmesg`, and `greenlight-vpu`/`hostapd` logs under strict memory caps (`64 KiB/line`, `32 MiB/input`) into a stage-by-stage latency waterfall and Issue #3 budget check (`--strict` requires at least one evaluated budget gate).

### Stamping Shell Init Stages on the Bench CMU
```sh
# Emit exact CLOCK_MONOTONIC microsecond milestones (aligned with dmesg & greenlight-vpu):
greenlight-boot-prof --emit-stage hostapd_ready --detail wlan0 >> /tmp/boot-stages.log
greenlight-boot-prof --emit-stage mdns_announced --detail _carplay-ctrl._tcp >> /tmp/boot-stages.log
greenlight-boot-prof --emit-stage acc_on_reveal --detail relay >> /tmp/boot-stages.log
```

### Analyzing a Live Bench Boot Capture
```sh
# Human-readable waterfall + Issue #3 PASS/FAIL budget gates:
greenlight-boot-prof /tmp/dmesg.log /tmp/vpu.log /tmp/hostapd.log /tmp/boot-stages.log

# Machine-readable JSON with strict exit code (0 = PASS, 1 = FAIL) for CI / bench-e2e:
greenlight-boot-prof --json --strict \
  --warm-budget-ms 6000 \
  --perceived-budget-ms 2000 \
  --vpu-budget-ms 40 \
  /tmp/dmesg.log /tmp/vpu.log /tmp/hostapd.log /tmp/boot-stages.log
```
