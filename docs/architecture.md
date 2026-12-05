# Greenlight OS Architecture

## 1. Philosophy: Isolate OEM Quirks Once, Standardize Everything Above

Automotive infotainment hacking usually stalls because every feature ends up tangled with proprietary OEM daemons, fragile binary patches, and ancient kernels. Greenlight OS draws a **hard architectural boundary**:

- **Layer 1 (`greenlight-hal-<board>`):** The *only* crate that understands SoC registers, I2C chips, or OEM MCU protocols (like Mazda's Renesas VIP SPI bus). Written once per vehicle platform, strictly audited, zero UI logic.
- **Layer 2 (Everything Else):** 100% hardware-agnostic Rust talking strictly to `greenlight-hal` v1 plus standard Linux subsystems (DRM/KMS, V4L2 M2M, ALSA/PipeWire, nl80211/BlueZ). Every Layer 2 crate compiles and runs on macOS/Linux desktops using `greenlight-hal-sim`.

---

## 2. Boot & Zero-Brick Safety Model

### Cold Boot Budget (Target: < 4.0 s to UI, < 2.0 s to Rearview Camera)

On Mazda Gen-1 (`74.00.324A NA`), the factory boot flow starts in a signed/locked IBC bootloader (`1.68.21`) which loads Mazda's 3.0.35 kernel from `ecspi1` NOR / NAND. Rather than flashing the bootloader or rootfs (which risks bricking the CMU), Greenlight OS boots into RAM via a freestanding ARMv7 soft-kexec trampoline (`oc_kexec.ko`):

1. **Current proven cold boot (late hook at `boot-select`):** `8.86 s` from `0.002 A` deep sleep (`0.15 s` inside Linux 7.3.7).
2. **Optimized cold boot (early hook):** Jumping right after minimal carrier init (`~1.5 s`, or directly from early initramfs/LVDS bringup) targets **< 3.5 s** total cold boot to live GPU UI.
3. **Zero-Brick Hardware Partitioning in Linux 7 DTB:**
   - `ecspi1` (`0x02008000`, `mx25l6405d` 8 MiB NOR boot flash): **`status = "disabled"`** — physically unreachable from Greenlight OS.
   - `gpmi` (`0x00112000`, stock NAND rootfs): **`status = "disabled"`** — stock Mazda Connect remains 100% untouched on flash.
   - `usdhc3` (`0x02198000`, internal `MMC04G` eMMC): **`status = "disabled"`** (or strictly read-only if ever needed) — all Greenlight persistent state lives on the removable SD card (`usb2` `0424:4040` card reader).
   - `ocotp` (eFuses): **`status = "disabled"`** — zero risk of blowing fuses.

Pulling the SD card guarantees a 100% stock factory Mazda Connect boot on the next power cycle.

---

## 3. Safety-Critical Backup Camera Architecture (FMVSS 111)

Federal Motor Vehicle Safety Standard **FMVSS 111** (49 CFR § 571.111) requires the rear visibility image to appear within **2.0 seconds** of shifting into Reverse.

Greenlight OS treats the backup camera as a **first-class safety supervisor**, never as an application window:

```
  [CVBS Rear Camera]
         │ Analog NTSC/PAL
         ▼
  [ADV7180 @ i2c-1:0x20]  ──►  [i.MX6 IPU CSI0]  ──►  [V4L2 DMA-BUF]
                                                             │
  [Reverse Trigger: SoC GPIO + VIP SPI]                      ▼
         │                                     ┌──────────────────────────┐
         └──────────────►  Camera Supervisor ──┤ DRM/KMS Top Hardware     │
                           (Isolated Process)  │ Overlay Plane (zpos=max) │
                                               └──────────────────────────┘
```

1. **Zero UI Dependency:** The camera supervisor owns a dedicated i.MX6 IPU hardware overlay plane (`DRM_PLANE_TYPE_OVERLAY`) positioned above the compositor's primary plane.
2. **Instant Activation:** On `CameraEvent::ReverseEngaged(true)` (detected from both the direct SoC `Reverse` GPIO for sub-millisecond latency *and* confirmed via VIP SPI), the supervisor immediately enables camera power (`DO_CAM_PWR_EN`), streams `ADV7180 -> CSI -> V4L2`, and commits the DMA-BUF frame directly to the top DRM plane.
3. **Boot-Time Race Protection:** If Reverse is already engaged before the kexec handoff completes, the carrier defers kexec until Reverse disengages *or* Linux 7 assumes ownership within `< 1.5 s` without blanking the LVDS scanout clock (`PLL5_VIDEO`).
4. **Overlay Safety:** Optional dynamic parking guidelines (driven by steering angle from `car.vehicle`) render on a separate alpha-blended plane that degrades gracefully if unavailable — raw camera video always displays unconditionally.

---

## 4. Zero-Webview Graphics & Hardware Video Pipeline

i.MX6Dual/Quad has first-class upstream mainline Linux 7 multimedia drivers:

| Hardware Block | Mainline Linux 7 Driver | Greenlight OS Role |
|---|---|---|
| IPUv3 + LDB LVDS (`800×480 @ 60 Hz`) | `imx-drm` + `imx-ldb` | Multi-plane atomic KMS scanout (Primary UI + Video Overlay + Backup Camera) |
| Vivante GC2000 3D / GC320 2D GPU | `etnaviv` (Mesa GLES2) | Pure-Rust 60 fps native UI & compositor (zero webviews!) |
| Chips&Media CODA960 VPU | `coda` (V4L2 M2M) | Zero-copy hardware H.264 decoding for CarPlay & Android Auto (60 fps at <10% CPU!) |
| Analog CVBS Decoder | `adv7180` + `imx6-csi` | Rearview backup camera capture |
| TI TLV320AIC310x Codec | `snd-soc-tlv320aic3x` + `fsl-ssi` | 48 kHz I2S media/nav/voice playback & mic capture |
| TI WL1285Q Combo | `wl12xx` (`usdhc2`) + `hci_ll` | 5 GHz Wi-Fi AP (for Wireless CarPlay/AA) + Bluetooth LE/BR/EDR |
| Apple MFi 2.0C Coprocessor | Direct `/dev/i2c-2 @ 0x10` + `GPIO1_IO16` | Native hardware Apple authentication for Wireless & Wired CarPlay |

### < 50 ms CarPlay ↔ Android Auto Switching
Both projection engines implement the same Rust trait:

```rust
pub trait ProjectionProvider: Send {
    fn kind(&self) -> ProjectionKind; // CarPlay | AndroidAuto
    fn start(&mut self, ctx: ProjectionContext) -> Result<()>;
    fn focus(&mut self, active: bool) -> Result<()>;
    fn send_input(&mut self, event: InputEvent) -> Result<()>;
    fn stop(&mut self) -> Result<()>;
}
```

- When switching between Wireless CarPlay and Wireless Android Auto, `greenlight-compositor` keeps both network sessions warm, swaps the active DRM plane + audio focus atomically in **< 50 ms**, and routes touch/commander events to the newly active provider.

---

## 5. Power Management & Battery Protection (`0.002 A` Mandate)

Leaving an automotive head unit drawing 0.5–0.8 A when parked will kill a car battery overnight. Greenlight OS enforces a strict power state machine coordinated with the external Renesas VIP MCU:

1. **Boot (`PowerState::Booting`):** Assert VIP keepalive (`Power Hold = 1`, `MAP_Normal_Mode = 1`, respond to every `VIP_HBMON` heartbeat request).
2. **Running (`PowerState::Active`):** Monitor both SoC `ACC_Sense` GPIO and VIP `Safe_Shutdown` / ignition messages.
3. **ACC Off (`PowerState::Suspending`):** Immediately stop projection sessions, quiesce Wi-Fi/BT, flush SD-card logs (`sync`), unmount writable partitions cleanly RO, signal `MAP_Powerdown_Ready = 1` + release `Power Hold = 0` to the VIP MCU, and halt cleanly so VIP cuts i.MX6 rails down to **`0.002 A` (`0.025 W`)** deep sleep.

---

## 6. Wireless CarPlay Strategy

Greenlight OS targets **native Wireless CarPlay** as a first-class MVP feature without requiring an external dongle or proprietary OEM binaries:

- **Hardware Auth:** Uses the Mazda CMU's genuine factory-installed **Apple MFi 2.0C coprocessor** directly on `/dev/i2c-2` (`0x10`, reset `GPIO1_IO16`).
- **Protocol Stack (Evaluation):** Evaluating [`catplay-labs/catplay`](https://github.com/catplay-labs/catplay) (pure-Rust CarPlay/AirPlay/HAP/MFi/iAP2 stack) behind our pluggable `ProjectionProvider` trait (licensing with upstream will be clarified before any public release; no unlicensed third-party code is vendored into this repository).
- **Audio & Calls:** CarPlay media/nav/Siri/telephony streams route into our Rust audio router over `tlv320aic310x` (`imx-ssi.0`) + VIP amp focus commands; no standalone legacy Bluetooth-only media mode is maintained.
