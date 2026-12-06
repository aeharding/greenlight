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
  - Injects an embedded 1,185-byte 800×480 Constrained Baseline Level 3.1 H.264 Annex-B SPS+PPS+studio-black IDR (`tools/greenlight-vpu/prewarm_h264.h`, `max_num_ref_frames=4`, `max_num_reorder_frames=0`, `frame_cropping_flag=0`).
  - Completes `CODA_COMMAND_SEQ_INIT`, DPB allocation, 8× `CAPTURE` CMA allocation, `VIDIOC_EXPBUF` × 8, and `VIDIOC_STREAMON(CAPTURE)` during boot.
  - Tags the synthetic buffer with sentinel `PREWARM_TAG_SEQ = 0x7FFFFFFE`; `drain_captures()` detects the sentinel and immediately re-queues the buffer to CODA960 **without sending `CMD_PRESENT` or touching SHM** (zero black flash on screen).
  - Listens on `/run/greenlight/vpu-stream.sock` (`AF_UNIX`, `SOCK_STREAM`, 1 MiB socket buffer) at ~0% CPU until a CarPlay stream arrives.
- **Backward-compatible `supervisor.rs` handoff:**
  - By default (`--daemon` without `--eager-drm-register`), `greenlight-vpu` holds `CMD_REGISTER_BUFFERS` until the first real CarPlay VCL frame arrives (sending the already-exported `cap_dmabuf[0..cap_count]` fds in `<1 ms`), so unmodified `supervisor.rs` (which sets `dmabuf_stream_live = true` on `VideoEvent::Registered`) never spuriously switches to CarPlay view at boot.
  - Once `supervisor.rs` activates `dmabuf_stream_live` on first `VideoEvent::Present`, pass `--eager-drm-register` to also pre-import DRM PRIME + `ADDFB2` at boot.
- **Zero-change `catplay` compatibility:**
  - When `catplay` spawns `greenlight-vpu` in legacy stdin-pipe mode, `main()` probes `/run/greenlight/vpu-stream.sock` before opening SHM/VPU/OpenH264. If the daemon is live, it attaches as a lightweight `<1 ms` non-blocking byte relay; if absent (or `--standalone` is passed), it falls back cleanly to the original standalone decoder.
- **Warm reconnect reuse:**
  - On stream client disconnect (`EOF`), `greenlight-vpu --daemon` drains late in-flight frames silently (`allow_present = false`), sends `CMD_STOP` to hide the overlay, re-queues all 8 capture buffers to CODA960, and keeps CODA960 + all 8 exported DMABUF fds warm for the next session.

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
1. **Stealth Pre-Wake:** In `HeadlessPreWake`, backlight brightness is strictly forced to `0` regardless of CarPlay stream readiness. Repeated door-unlock/ajar CAN frames are idempotent and **never** extend the 12V battery timeout deadline.
2. **FMVSS 111 0 ms Reverse Override:** Engaging Reverse from *any* state (`ColdSleep`, `HeadlessPreWake`, `PreWakeTimedOut`, `PoweringDown`) immediately commands `SetBacklight { brightness >= 2500, ramp_ms: 0 }`, `EnterReverseCameraImmediate`, and `SetPowerHold { hold: true }`, and defers all timeouts/shutdowns until Reverse disengages.
3. **12V Battery Protection:** Pre-wake duration is hard-clamped to `[5 s, 90 s]` (default `45 s`), and any battery reading `< 11,800 mV` refuses or immediately aborts headless pre-wake and emits `StopPreWakeServices` + `SetPowerHold(false)` + `SignalPowerdownReady`.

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

`greenlight-boot-prof` (built in `crates/greenlight-fastconnect` for both macOS host and ARMv7 CMU) parses mixed `BOOT_STAGE`, `.glrec` NDJSON, kernel `dmesg`, and `greenlight-vpu`/`hostapd` logs into a stage-by-stage latency waterfall and Issue #3 budget check.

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
