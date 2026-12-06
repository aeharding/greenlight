# Greenlight OS v1.0 Daily-Driver Ship-Gate & Offline Acceptance Checklist (Issue `#30`)

This runbook closes the final hardware safety seam (direct `GPIO43` `DI_VIP_SHIFTR` Reverse redundancy) and defines the exact automated + live-silicon acceptance gates required to ship **Greenlight OS v1.0 Daily Driver** completely unplugged from bench Ethernet (`eth0`).

---

## 1. Automated Pre-Flight Ship Gate (`--mode sim`)

Before scheduling a live unplugged bench/vehicle run, EVERY commit must pass:

```bash
./scripts/v1-offline-acceptance.sh --mode sim
```

This executes:
1. `./scripts/check-safety-invariants.sh --strict` — Zero-Brick DTS & Kconfig locks, GLSL ES 1.00 / GC2000 hygiene, zero `/dev/dri/card0`, strict 2-layer HAL boundary, and clean-room licensing.
2. `cargo test -p greenlight-daemon reverse_gpio` — Dual-source `GPIO43` + Renesas VIP SPI FMVSS 111 OR-redundancy, anti-flicker, transient sysfs glitch hold + graceful VIP backup degradation, and test-override isolation.
3. `cargo test -p greenlight-hal-sim --test v1_daily_driver_gate` — End-to-end cross-crate verification of all 7 v1.0 Daily-Driver gates (3-boot `greenlight-boot` settle cycle + early-boot Reverse defer, `GPIO43` active-HIGH preemption from CarPlay & Night Screen-Off, 2-ignition persistence with `<= 250 ms` ACC-OFF `GL_DATA` quiesce, and live USB RMS -> CarPlay yield).

---

## 2. Live `GPIO43` (`DI_VIP_SHIFTR`) Dual-Source Polarity & Wiring Verification

`greenlight-daemon` wires `greenlight_hal_mazda_gen1::hardkeys::LinuxReverseGpio` (`GPIO43`, `active_low=0`, verified active-HIGH `1 = Reverse ON`, `0 = Normal`) via `DualSourceReverse`:

- **Synchronous `T=0` Boot Sample:** Read synchronously before the first DRM/KMS modeset so frame 0 renders Backup Camera immediately if the car starts in Reverse.
- **5 ms Zero-Alloc Poll Thread:** Polls `/sys/class/gpio/gpio43/value` via `seek(0) + read` every `5 ms`, logging `REVERSE_GPIO_READY` at boot and `REVERSE_GPIO_EDGE` on every transition, and clearing held CarPlay HID keys in `< 5 ms` on Reverse entry.
- **Dual-Source OR Redundancy:** Effective hardware Reverse is `gpio_engaged || vip_engaged`. A stale VIP `false` frame can never cancel active `GPIO43` Reverse, and transient `GPIO43` glitches (`< 5` consecutive errors) hold state fail-closed before degrading cleanly to VIP SPI backup.

### Live CMU Polarity Check (Before Unplugging `eth0`)
Live bench HIL verified on a live Mazda Gen-1 bench CMU (Mainline Linux `7.3.7-greenlight`, via CMU Controller):
- `gpiochip1 = 20a0000.gpio` (`base=32`, `GPIO2_IO11` = global `gpio43` / `/dev/gpiochip1` line 11)
- `/sys/class/gpio/gpio43`: `direction=in`, `active_low=0`, `value=0` (idle LOW with no `+12V` reverse signal — confirms `active_high=true` with zero false-positive Reverse preemption at boot)

Run via CMU Controller:
```bash
./scripts/v1-offline-acceptance.sh --mode bench --cmu-ip "$CMU_IP"
```
Verify:
- `gpio43/active_low == 0`
- Idle (Park/Drive): `gpio43/value == 0`
- Reverse engaged: `gpio43/value == 1`, `/tmp/greenlightd.log` logs `REVERSE_GPIO_EDGE: gpio=43 engaged=true vip=... effective_hw=true`, screen switches unconditionally at `0 ms` with full-width `800×480` ADV7180 scaling (`#19`) and backlight `>= 1200` (`REVERSE_MIN_BRIGHTNESS`, `#1`).

*(Emergency bench override only if hardware polarity ever differs on a non-standard harness: `GREENLIGHT_REVERSE_GPIO_ACTIVE_LOW=1`.)*

---

## 3. Unplugged No-`eth0` Live CMU Daily-Driver Acceptance Checklist

Disconnect the bench Ethernet cable (`eth0` unplugged) and verify all 7 gates on live Mazda Gen-1 silicon:

- [ ] **Gate 1 — Offline SD Cold Boot & 3× Settle (`#25`):** Cold boot from packed 4-partition SD card with `eth0` disconnected -> Kodo Obsidian GLES2 at `60.0 fps` + `greenlight-boot settle` resets `cmu-boot.state` to `settled` across **3 consecutive boots**.
- [ ] **Gate 2 — Native First-Time iPhone Pairing (`#28`, `#2`, `#21`, `#22`, `#23`):** Pair iPhone via Kodo UI (zero telnet/SSH) -> Wireless CarPlay live with audio, Touch, Commander Knob, Home short/long-press, Favorites toggle, and Mazda OEM return icon.
- [ ] **Gate 3 — Night Drive & Auto Screen-Off (`#1`):** Assert headlights (`VIP 0x00e0`) -> CarPlay `SetNightMode` + Kodo night palette + Auto Screen-Off ramps smoothly to LED `0` + Commander/Touch wake restores `< 30 ms` with first wake blip swallowed.
- [ ] **Gate 4 — FMVSS 111 Unconditional Reverse (`#30`, `#19`, `#1`):** Verify `0 ms` full-width `800×480` camera + backlight `>= 1200` (`REVERSE_MIN_BRIGHTNESS`) at:
  - (a) early boot (`greenlight-boot` defers to stock without burning an attempt),
  - (b) mid-CarPlay (`GPIO43` edge releases held HID keys in `< 5 ms`), and
  - (c) dark Night Auto Screen-Off (`LED 0 -> >= 1200`).
- [ ] **Gate 5 — Clean ACC-OFF & Deep Sleep (`#27`):** Cut ACC -> `greenlight-persist` worker-thread `GL_DATA` quiesce completes `<= 250 ms` (well before Mazda's `410 ms` pin-1K cut) -> DPS-150 reaches `0.001–0.002 A` deep sleep.
- [ ] **Gate 6 — Next-Ignition Warm Auto-Reconnect & Persistence (`#26`, `#14`):** Re-apply ACC -> same iPhone auto-reconnects in `~4–6 s` warm AND all user settings, FM presets, and pairings persisted cleanly across power cycle.
- [ ] **Gate 7 — Clean Stock Recovery (`#29`):** Both **Reboot to Stock Mazda** and **Pull-SD-to-Stock** restore 100% unmodified factory Mazda Connect (zero internal flash touches).

### Post-Drive Artifact Scorecard
After copying `greenlightd.log`, `cmu-boot.state`, `settings.glp`, and `carplay_pairings.glp` off the SD card:
```bash
./scripts/v1-offline-acceptance.sh --mode offline-verify /path/to/drive-capture
```
