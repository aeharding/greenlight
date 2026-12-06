# Early-Boot (`< 4 s`) Hook Architecture & Honest v70/v74 Plug-and-Play Research (Issue #32 Track B)

This document captures the evidence-backed engineering spike for **Issue #32 Track B**:
1. Evaluating a pre-`autostart` early-boot carrier hook (`~+1.7 s` post-LVDS target, `< 4 s` cold boot) while preserving FMVSS 111 Reverse deferral, zero-brick `/tmp/mnt/data_persist` quiesce, escape hatches, and **100% side-by-side compatibility with Open Connect**.
2. Establishing the **honest technical floor** for plug-and-play installation on bone-stock Mazda Connect Gen-1 **v70 / v74** firmware without guesswork or hidden exploits.

> **Evidence Discipline:** Every timing and firmware fact below distinguishes strictly between **empirically verified on `74.00.324A NA`** versus **UNVERIFIED (requires live bench capture via `scripts/early-boot/bench-probe-early-boot.sh`)**.

---

## Part 1 — Stock Mazda Connect Linux 3.0.35 Boot Timeline & `< 4 s` Early-Boot Hook

### 1.1 Verified Stock Boot Timeline (`74.00.324A NA`, Cold 30 s ACC Boots)

| Kernel / SM Uptime | Stock Milestone | Status | Notes |
|---|---|---|---|
| `0.000 s` | U-Boot → Linux `3.0.35` SMP (`usbcore.authorized_default=0`) | **Verified (`74.00.324A` Probe #1)** | Stock cmdline enforces `usbcore.authorized_default=0`; USB devices stay unauthorized until explicitly authorized by userspace. |
| `0.791 – 1.227 s` | `imx-ipuv3.0/.1`, `mxc_sdc_fb.0` (LDB LVDS @ `1.046 s`), `lvds_cdrv`, `LVDS TouchScreen` | **Verified (`74.00.324A` Probe #1)** | **LVDS framebuffer is live at `1.05 s`** — directly validates the `< 4 s` pre-`autostart` splash window (`~1.7 s` + `~1.8–2.1 s` Linux 7 boot ≈ `3.5–3.8 s`). |
| `1.228 – 1.328 s` | `ehci_hcd` (`fsl-ehci.0` bus 1 + `fsl-ehci.1` bus 2) & built-in `sd_mod` | **Verified (`74.00.324A` Probe #1)** | **Both EHCI host controllers and `sd_mod` are built-in** (NOT loadable modules!). Internal `usb 1-1` enumerates at **`1.598 s`**. |
| `~1.7 s` *(target)* | Proposed early-boot hook window (post-LVDS, pre-`autostart`) | **Target (`< 4 s` total cold boot)** | PID 1 init-chain entry & `0424:2640` hub VBUS power enable are targeted by Probe #2 (`/etc/inittab` & `/etc/init.d/rcS` were confirmed absent on `74.00.324A`). |
| `5.676 – 5.954 s` | `cmu_io_ioctl` opens `gpio:42` (VIP IRQ); `GpioChip` warns `Failed to find a pin named: Reverse` | **Verified (`74.00.324A` Probe #1)** | Confirms `greenlight-boot`'s temporary `gpio43` export/read/unexport fallback is essential before stock `Reverse` sysfs node exists (later verified `Reverse/value=1 active_low=1`). |
| `6.38 – 6.56 s` | `/usr/bin/autostart` (`echo $MESSAGE_NORMALMODE`) | **Verified** | Open Connect `startup-hook.sh` enters here (`5.66–6.51 s` on software reboot). |
| `7.99 – 8.16 s` | `/usr/bin/autostart` → `get_board_type.sh` → `sm` launch | **Verified** | Open Connect `startup-join.sh` joins here (`0.00 s` wait) and launches Service Manager (`sm`). |
| `8.15 – 8.58 s` | `sm` starts `stage_1` (`/jci/scripts/stage_1.sh`), `lvds_service`, `jciVideoctrl`, `vim_app` | **Verified** | Stock `stage_1.sh` is an empty shell script with zero dependencies and exit permitted; current Track A carrier hook (`scripts/carrier-hook/`) runs here (`~8.4 s`). |
| `8.65 – 9.72 s` | `sm` starts `settings` | **Verified** | Depends on `stage_1`. |
| **`9.74 – 11.38 s`** | **`sm` starts `usb_drivers` (`usb-storage.ko` registered @ `10.686 s`, `i2c_session` @ `11.180 s`), `devices`, `jciBUCPSA`** | **Verified (`74.00.324A` Probe #1 — CRITICAL)** | `/jci/scripts/usb_drivers.sh` runs `insmod /lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko` (zero module dependencies in `lsmod`). **Stock `jciUSBMGR`'s transitive SM dependency closure is `{usb_drivers, settings, stage_1}`.** See §1.2! |
| `11.35 – 12.75 s` | `sm` starts `jciUSBMGR` | **Verified** | Manages USB flash drives and center-console SD reader (`0424:4040`, `/tmp/mnt/sd_nav`). |
| `12.73 – 14.06 s` | `sm` starts `Opera` HMI | **Verified** | Stock Mazda Connect UI rendering begins. |
| **`16.178 – 17.986 s`** | **`usb 2-1` (`0424:2640` SMSC hub) connects @ `16.178 s` → `2-1.1` (`0424:4040` SD reader) @ `16.953 s` → `/dev/sda1` ready @ `17.986 s`** | **Verified (`74.00.324A` Probe #1 — CRITICAL)** | Once the `0424:2640` hub powers on, `/dev/sda1` is ready in just **`1.81 s`** (`16.18 s → 17.99 s`). Probe #2 hunts the exact GPIO/regulator/VIP VBUS enable + `usb2` authorization path to reclaim `~13 s`. |

### 1.2 Critical Discovery: `usb-storage.ko`, `authorized_default=0` & `0424:2640` Hub VBUS Gating

The center-console SD card slot sits behind Microchip USB hub `0424:2640` + SD reader `0424:4040` on `fsl-ehci.1` (`usb2`) and enumerates as `/dev/sd[a-d]1`. Live `74.00.324A` Probe #1 confirmed three concrete silicon constraints:

1. **Built-in vs Loadable Drivers:** `ehci_hcd` (both buses ready at `1.33 s`) and `sd_mod` are **built-in**, while `usb-storage.ko` is a **loadable module** (`/lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko`, zero dependencies) loaded by `/jci/scripts/usb_drivers.sh` at `10.69 s`.
2. **Delayed `0424:2640` Hub Bring-Up (`16.18 s`):** Stock cmdline sets `usbcore.authorized_default=0`, and while internal `usb 1-1` enumerates at `1.60 s`, the center-console hub `usb 2-1` (`0424:2640`) does not physically connect until **`16.18 s`** (reaching `/dev/sda1` just `1.81 s` later at `17.99 s`). Unlocking true `< 4 s` kexec requires early `insmod usb-storage.ko`, `usb2` authorization, **and** identifying the exact GPIO/regulator/VIP VBUS enable for `0424:2640` (captured by Probe #2 below).
3. **Stock `stage_1.sh` Ordering (`~8.4 s`):** Because `usb_drivers` transitively depends on `stage_1`, synchronously polling `/dev/sd[a-d]1` inside `stage_1.sh` blocks `settings` and `usb_drivers` during the wait window unless hub VBUS + `usb-storage.ko` are already up.

**How Track B's Prototype (`scripts/early-boot/greenlight-early-hook.sh`) Handles This Cleanly:**
- Uses a bounded wait (`GL_EARLY_WAIT_MS`, default `1200 ms`) so pulling the SD card never noticeably stalls stock boot.
- If zero removable `/dev/sd[a-d]*` block devices exist by timeout, records `deferred_no_usb` in `/tmp/.greenlight-boot-state` and exits `0` immediately — allowing stock `usb_drivers` to bring up USB cleanly and letting a secondary post-USB hook (or `stage_1.sh` if USB is built-in) proceed without burning a boot attempt.
- If a `CMUBOOT` SD card IS present and `greenlight-boot` runs (and exits `10..15`), records `ran` in `/tmp/.greenlight-boot-state` so any secondary hook immediately skips without double-invoking `greenlight-boot` or burning a second attempt!

### 1.3 Safety Interlock Analysis at `t ~ +1.7 s`

| Invariant | Behavior at `t ~ +1.7 s` (Pre-`autostart` / Pre-`vim_app`) | Verification Status |
|---|---|---|
| **FMVSS 111 Reverse (`GPIO43`)** | `greenlight-boot` (`crates/greenlight-boot/src/platform.rs`) probes `/sys/class/gpio/Reverse/value`, then `/sys/class/gpio/gpio43/value`, and falls back to temporary `/sys/class/gpio/export` (`43`) → active-HIGH polarity check (`0 = Park`, `1 = Reverse`) → **unconditional `unexport` (`43`)** so stock `cmu_io`/`vim_app` never hits `-EBUSY`. Fails closed (`exit 13`) if unreadable. Checked **3×** before kexec. | Code verified; live `+1.7 s` `-EBUSY` check on stock `3.0.35` **UNVERIFIED** (in §1.5 bench probe). |
| **Zero-Brick `/tmp/mnt/data_persist` Quiesce** | `LinuxPlatform::quiesce_storage()` parses `/proc/mounts`: if `/tmp/mnt/data_persist` is **`NotMounted` or `MountedReadOnly`** at `+1.7 s`, it returns `Ok(())` cleanly as a no-op; if already `MountedReadWrite`, it flushes `sync()`, remounts RO before kexec, and restores RW via `restore_storage()` on any late Reverse abort or failed `SYS_init_module`. | **Verified** in `crates/greenlight-boot/src/platform.rs:635-729`. |
| **Renesas VIP `DO_WDI` Watchdog** | Kexecing `~6.8 s` earlier than `stage_1.sh` gives Linux 7 **more** headroom against initial power-on VIP boot timeout (or equal headroom if a stock kernel thread pets `DO_WDI` continuously until `SYS_init_module`). | Exact stock `0..5 s` `DO_WDI` petter & timeout **UNVERIFIED** (in §1.5 bench probe). |
| **LVDS / IPUv3 `0x18000000` Handoff** | `docs/boot-spec.md` expects live IPUv3 + LDB LVDS `800×480×32` scanout at `0x18000000` for flicker-free splash. | **Verified (`74.00.324A` Probe #1):** `imx-ipuv3.0/.1` (`0.79–0.81 s`) and `mxc_sdc_fb.0` LDB (`1.046 s`) are live before `+1.7 s`. |
| **Escape Hatches (`hold-back` vs Pull-SD / `skip-once`)** | **Honest limitation:** Physical Commander Back arrives over Renesas VIP SPI before `vim_app` spawns uinput (`8.45–8.58 s`, `devices` at `10.94–11.06 s`), so `/dev/input/event*` cannot read Commander Back at `+1.7 s`. Real pre-`vim_app` escape hatches are: **(1) Pull-SD-to-Stock** (unconditional eject), **(2) `greenlight-boot skip-once`** (`exit 14`, one-shot Reboot to Stock from inside Greenlight OS, zero attempts burned), and **(3) `/tmp/greenlight-escape-hatch`**. | **Verified** (`crates/greenlight-boot/src/engine.rs:250-261`, `platform.rs:557-633`). |

### 1.4 Mandatory Invariant: 100% Side-by-Side Compatibility with Open Connect

Open Connect strictly pins both stock and composed files by SHA-256 + 10-field `stat` on every boot, update, and uninstall. **Any hook that modifies an Open Connect–pinned file will break Open Connect.**

**Hard Do-Not-Touch Blocklist (enforced fail-closed by `scripts/early-boot/install-early-hook.sh`):**
- `/usr/bin/autostart` *(CRITICAL — Open Connect splices `startup-hook.sh` & `startup-join.sh` here and pins its SHA-256!)*
- `/usr/bin/open-connect-boot-select`
- `/usr/bin/runlogin`
- `/etc/ssh/sshd_config`
- `/jci/version.ini`
- `/jci/sm/sm.conf`, `/jci/sm/sm_WCP.conf`
- `/jci/scripts/get_board_type.sh`, `/jci/scripts/start_wifi.sh`, `/jci/scripts/jci-fw.sh`
- All `/jci/vui/plugins/*` and `/tmp/open-connect/*` runtime paths

**Guaranteed Co-Residency Rules:**
1. **Shared SD Contract (`docs/boot-spec.md`):** One single `CMUBOOT` SD card boots identically under first-party Greenlight hooks or Open Connect (`cmu-boot.toml` v1, `/greenlight-boot`, exit codes `10..15`, `settle`, `skip-once`, `/tmp/greenlight-escape-hatch`).
2. **Disjoint Hook Placement:** Pre-`autostart` early hooks target only unpinned sysinit scripts (e.g. `/etc/init.d/rcS`, verified on live hardware before deployment) and NEVER touch `/usr/bin/autostart`.
3. **Isolated Install & Uninstall:** `install-early-hook.sh` detects Open Connect presence read-only, rejects every protected file above, and installs only an isolated `# BEGIN GREENLIGHT EARLY BOOT HOOK` block + `/jci/scripts/greenlight-early-hook.sh`. `uninstall-early-hook.sh` removes only Greenlight's isolated hook/script, leaving Open Connect and Stock Mazda 100% untouched.
4. **Clean Fallthrough to Open Connect:** Whenever the early hook skips boot (SD pulled, Reverse `13`, `skip-once`/`hold-back` `14`, exhausted `12`, or `deferred_no_usb`), it guarantees:
   - `/` remains `/dev/ffx01p1` `relfs ro,noatime`
   - `/tmp/mnt/data_persist` remains RW (untouched if unmounted, or restored RW by `greenlight-boot`)
   - Zero leftover mounts under `/tmp/mnt/cmuboot` or `/tmp/open-connect`
   - Zero leftover temp files in `/tmp` (except the volatile `/tmp/.greenlight-boot-state` double-invocation guard)

### 1.5 Zero-Write Live Bench Verification Runbook (Probe #2)

Probe #1 on stock `74.00.324A` confirmed that `/etc/inittab` and `/etc/init.d/rcS` do not exist, LVDS (`1.05 s`) and EHCI (`1.33 s`) are built-in, `usb-storage.ko` loads at `10.69 s`, and `0424:2640` hub bring-up is gated until `16.18 s`. Run upgraded Probe #2 (`scripts/early-boot/bench-probe-early-boot.sh`, zero flash writes, ELF-binary filtered) once on a stock `74.00.324A` bench CMU to capture the final two `< 4 s` unknowns:

```sh
sh /tmp/bench-probe-early-boot.sh > /tmp/gl-early-boot-probe2.txt
```

It records (with **zero flash writes**):
1. **PID 1 Init Chain:** `/proc/1/cmdline` (NUL-sanitized), `/proc/1/comm`, `/proc/1/exe`, `/sbin/init`, `/etc/rc*`, and read-only key lines from `/usr/bin/autostart` and `/jci/sm/sm.conf` (identifying the exact unpinned pre-`autostart` entry point without touching Open Connect–pinned files).
2. **`0424:2640` Hub VBUS Power & Authorization Hunt:** `/sys/bus/usb/devices/*` (`authorized`, `authorized_default`, `power/control`), exported `/sys/class/gpio/*` + `/sys/kernel/debug/gpio`, `/sys/class/regulator/regulator.*`, text-only USB/udev scripts, and running `sm`/`jciUSBMGR`/`udev` process args.
3. **Block Devices, `dmesg` & FMVSS 111 GPIO43:** `/dev/sd*`, expanded USB/VBUS/regulator/GPIO `dmesg` timestamps, and read-only Reverse GPIO43 check.

---

## Part 2 — Honest Plug-and-Play Install Research on Bone-Stock `v70` / `v74`

### 2.1 Verified Stock Lockdown Matrix Across Firmware Generations

| Firmware Era | Native Factory USB/SD Autorun? | Verified Security Controls | Honest Initial Access Floor |
|---|---|---|---|
| **Pre-`59.00.502`** | Yes (legacy USB autorun) | Legacy unsecured USB script execution | True plug-and-play FAT32 USB bootstrapper (zero serial, zero exploit). |
| **`59.00.502` – `59.00.545`** | Removed | USB autorun removed; ID7 recovery only if pre-installed before upgrade | Pre-installed ID7/SSH/AIO if present, else one-time 3-wire 3.3 V TTL serial. |
| **Bone-stock `70.00.xxx`** | **No** | Rootfs `ro,noatime`; USB autorun removed; SD slot (`/tmp/mnt/sd_nav`) has no auto-exec; v74 `jci-autoupdate` filename bug is **UNVERIFIED** on v70 in our bench records. | **One-time 3-wire 3.3 V TTL UART serial** (or existing SSH / AIO / Open Connect). |
| **Bone-stock `74.00.324A NA`** | **No** | **Verified:** Rootfs `ro,noatime`; `sshd` (`:36000`) pubkey-only (`/config-mfg/authorized_keys`, blocked on `wlan0`); update manifest runs `passwdupdate` + `neutralizeid7`; legacy `user`/`jci` serial login returns `Login incorrect`; TSB `09-018/22` blocks downgrade; SD slot has no auto-exec. | **No non-exploit plug-and-play OEM path exists.** See §2.2 for honest classification of the two real-world routes. |

### 2.2 Honest Classification of Real-World Bone-Stock `74.00.324A` Routes

1. **Does a safe, zero-brick, *non-exploit* plug-and-play install (USB/SD + 1 restart, zero serial) exist on bone-stock `v70` / `v74`?**
   - **No.** Neither stock `v70` nor stock `74.00.324A` provides any intended OEM USB or SD auto-execution API. All official `.up` firmware updates undergo OEM update verification, rootfs is read-only `relfs`, SSH only accepts Mazda's factory key, and the SD slot (`/tmp/mnt/sd_nav`) never executes scripts or binaries.

2. **Why does Open Connect install over USB on bone-stock `74.00.324A` without serial?**
   - Empirically verified on bone-stock `74.00.324A NA`: Mazda's stock `jci-autoupdate` USB scanner evaluates an unquoted `.up` filename inside a root shell prior to package verification (originally documented in Kenatia's MIT-licensed `mazda-cmu150-wcp-mod`). Placing a 0-byte `jci-autoupdate` file plus a crafted 0-byte `.up` filename on a **FAT32 USB flash drive** (inserted after Mazda Connect's home screen finishes loading — it does **not** trigger from the SD card slot) executes a shell script on the USB drive as UID 0 with zero serial wires.
   - **Honest limitations of this mechanism:**
     - It is an **OEM update-scanner shell-injection bug**, not an intended OEM feature.
     - It requires a **USB flash drive** (one-time hook install + restart), not a raw SD card alone.
     - It is verified on `74.00.324A NA` (and targeted for `74.00.324A EU` / `74.00.333A ADR`), while `v70` behavior is **unverified** in our records.

3. **Honest Product Recommendation for Greenlight OS v1.0 (`#32`):**
   - **Keep Greenlight OS's own installer strictly clean-room and honest:**
     - **Path 1 (Pre-`59.00.502`):** First-party plug-and-play FAT32 USB bootstrapper (zero tools, zero serial).
     - **Path 2 (Existing Open Connect / SSH / AIO — including `74.00.324A` users who installed Open Connect via USB):** One-command reversible, non-destructive co-resident hook install (never clobbers Open Connect!).
     - **Path 3 (Bone-stock `v70` / `v74` without Open Connect):** Document honestly that stock `v70`/`v74` has **no** non-exploit plug-and-play OEM path; owners either (a) use Open Connect first as a compatible zero-serial co-resident carrier on supported `74.00.324A+` units, or (b) perform one-time 3-wire 3.3 V TTL UART access (noting `74.00.324A` locked `cmu login:` credentials require existing access or bootloader-level entry).
   - **Forever after (all paths):** Zero internal flash writes — plug SD to drive Greenlight OS, pull SD to return to 100% stock Mazda Connect (or Open Connect).
