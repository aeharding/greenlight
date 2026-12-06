# Early-Boot Hook Architecture, Stock `74.00.324A` Probe #2 Findings & Honest Plug-and-Play Floor (Issue #32 Track B)

This document captures the empirically verified engineering findings for **Issue #32 Track B**:
1. Pinpointing the stock Mazda Connect Linux `3.0.35` init chain and the **10-second `0424:2640` USB hub delay** on live `74.00.324A NA` silicon (Probes #1 and #2), establishing the honest Zero-Brick cold-boot floor (**~10–12 s** via opt-in targeted early USB bring-up vs. ~20.4 s passive `stage_1.sh` wait and ~30 s stock Mazda Connect; ~2.7 s inside Linux 7), while preserving FMVSS 111 Reverse deferral, zero-brick `/tmp/mnt/data_persist` quiesce, and **100% side-by-side compatibility with Open Connect**.
2. Establishing the **honest technical floor** for plug-and-play installation on bone-stock Mazda Connect Gen-1 **v70 / v74** firmware without guesswork or hidden exploits.

> **Evidence Discipline:** Every timing and firmware fact below distinguishes strictly between **empirically verified on live `74.00.324A NA` silicon (Probes #1 & #2)** versus **UNVERIFIED (requires live bench run)**.

---

## Part 1 — Stock Mazda Connect Linux 3.0.35 Boot Timeline & Opt-In Early USB Bring-Up

### 1.1 Empirically Verified Stock Boot Timeline (`74.00.324A NA`, Probes #1 & #2)

| Kernel / SM Uptime | Stock Milestone | Status | Notes |
|---|---|---|---|
| `0.000 s` | U-Boot → Linux `3.0.35` SMP (`usbcore.authorized_default=0`) | **Verified (Probe #1 & #2)** | Stock cmdline enforces `usbcore.authorized_default=0`; USB devices stay unauthorized until explicitly authorized by userspace. |
| `0.791 – 1.227 s` | `imx-ipuv3.0/.1`, `mxc_sdc_fb.0` (LDB LVDS @ `1.046 s`), `lvds_cdrv`, `LVDS TouchScreen` | **Verified (Probe #1 & #2)** | LVDS framebuffer is live at `1.05 s`. |
| `1.228 – 1.328 s` | `ehci_hcd` (`fsl-ehci.0` bus 1 + `fsl-ehci.1` bus 2) & built-in `sd_mod` | **Verified (Probe #1 & #2)** | Both EHCI host controllers and `sd_mod` are **built-in** (not loadable modules). Internal `usb 1-1` (`0508:b002`) enumerates at `1.598 s`. |
| `~1.3 – 5.6 s` | PID 1 (`/sbin/init -> init_target`, `/proc/1/exe -> /sbin/init_cmu`) mounts `relfs`, spawns `lvds_service` (PID 61) & `udevd` (PID 132) | **Verified (Probe #2)** | **Monolithic binary PID 1:** `/etc/inittab`, `/etc/init.d/rcS`, `/etc/rc.sysinit`, `/etc/rc.local`, and `/etc/rc.d/*` are **all absent** on stock `74.00.324A` (`/etc/init.d/` contains only `fuse`, `gpsd`, `nscd`). |
| `5.656 – 5.954 s` | `vim_app` (PID 114) opens `cmu_io_ioctl` (`gpio:42` VIP IRQ); `GpioChip` exports VIP GPIOs (`DO_USB_PWR_EN`, `USB Power Good`, `Power Hold`, `Reverse` `active_low=1`) | **Verified (Probe #1 & #2)** | Confirms both `DO_USB_PWR_EN` (VIP `GpioChip`) and `Reverse` (`val=1 active_low=1` in Park, `val=0` in Reverse) are active by `~6 s`. |
| `6.38 – 6.56 s` | `/usr/bin/autostart` (PID 258, **Open Connect–pinned**) | **Verified (Probe #2)** | Open Connect integrates here and exposes an early `exec /tmp/open-connect/ignition/ignition` path before Service Manager starts. Greenlight never modifies `/usr/bin/autostart`. |
| `7.99 – 8.58 s` | `/jci/sm/sm` (PID 264) launches **`stage_1` (`/jci/scripts/stage_1.sh`, unpinned!)**, `jciVideoctrl`, `system_mazda_my14` | **Verified (Probe #1 & #2)** | Earliest **unpinned, 100% Open Connect–safe** first-party hook point on `74.00.324A`. At `~8.4 s`, LVDS, `ehci_hcd`, `vim_app`, `DO_HOST1_PWR`, `DO_USB_PWR_EN`, and `Reverse` GPIO are all live. |
| **`10.60 – 11.19 s`** | **`sm` starts `usb_drivers` (`/jci/scripts/usb_drivers.sh`):** `insmod usb-storage.ko` @ `10.732 s`, `i2c_session` @ `11.190 s`, `arcotg_udc`, `g_iap_ncm` | **Verified (Probe #2 — CRITICAL)** | `usb-storage.ko` (`/lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko`) has **zero module dependencies** in `lsmod`. `usb_drivers.sh` does not use `set -e`, so pre-loading `usb-storage.ko` is idempotent on fallthrough. |
| `11.35 – 14.06 s` | `sm` starts `jciUSBMGR` (PID 441) & `Opera` HMI (PID 713) | **Verified (Probe #2)** | `jciUSBMGR` depends on `usb_drivers` and governs USB VBUS enable + per-device sysfs authorization (`usbcore.authorized_default=0`). |
| **`16.158 – 18.419 s`** | **`jciUSBMGR` enables `DO_USB_PWR_EN` / authorizes `usb1`/`usb2`:** `2-1` (`0424:2640` hub) @ `16.588 s` → `2-1.1` (`0424:4040` SD reader) @ `17.028 s` → **`/dev/sda1` ready @ `18.419 s`** | **Verified (Probe #2 — CRITICAL)** | Once `0424:2640` powers up and authorizes, `/dev/sda1` is ready in just **`1.83 s`** (`16.59 s → 18.42 s`). Stock waits **~10 s** passively between `stage_1.sh` (`8.4 s`) and `/dev/sda1` (`18.42 s`). |

### 1.2 Probe #2 Breakthrough: Exact `0424:2640` USB Hub Gating & Honest Zero-Brick Cold-Boot Floor

Probe #2 on live `74.00.324A` answered every remaining unknown from Probe #1:

1. **Why `/dev/sda1` currently waits until `18.42 s` (10 s wasted after `stage_1.sh`):**
   - `ehci_hcd` (`usb1` + `usb2`) and `sd_mod` are built-in and live at **`1.33 s`**.
   - However, three userspace steps hold back the center-console SD slot (`usb2` → `2-1` `0424:2640` hub → `2-1.1` `0424:4040` SD reader):
     1. `usb-storage.ko` (zero module dependencies) is not `insmod`'d until `usb_drivers.sh` at `10.73 s`.
     2. Hub VBUS power GPIOs — SoC `DO_HOST1_PWR` (`/sys/class/gpio/DO_HOST1_PWR/value`) and Renesas VIP `GpioChip` `DO_USB_PWR_EN` (`/sys/class/gpio/DO_USB_PWR_EN/value`, exported by `vim_app` by `~6 s`) — plus per-device USB authorization (`usbcore.authorized_default=0`) wait until `jciUSBMGR` runs at `16.16 s`.
     3. Once powered and authorized (`16.59 s`), `/dev/sda1` enumerates in **`1.83 s`**.
2. **Honest Zero-Brick Cold-Boot Floor on Stock `74.00.324A`:**
   - **Can we hit `< 4 s` cold boot from stock `74.00.324A` without touching SPI NOR / U-Boot or `/sbin/init_cmu`?** **No — honestly impossible under Zero-Brick rules.** PID 1 is monolithic compiled `/sbin/init_cmu` (no unpinned pre-`autostart` sysinit script exists), `/usr/bin/autostart` is SHA-256-pinned by Open Connect, and `DO_USB_PWR_EN` lives behind `vim_app`'s VIP `GpioChip` (`5.65 s`). Replacing `/sbin/init_cmu` or flashing SPI NOR U-Boot would violate both our Zero-Brick rule and Open Connect co-residency.
   - **What IS cleanly achievable with ZERO internal flash writes and 100% Open Connect safety:**
     - **Inside Linux 7 (post-kexec to live 60 FPS Kodo UI):** `~2.0 – 2.7 s`.
     - **Passive `stage_1.sh` wait (v1.0 default today):** `~18.4 s` (`/dev/sda1`) + `~2.0 s` (Linux 7) ≈ **`~20.4 s`**.
     - **Opt-In Targeted Early USB Bring-Up (`GL_EARLY_USB_BRINGUP=1` in `stage_1.sh` @ `8.4 s`):** `8.4 s` + `~1.83 s` (`0424:2640` → `0424:4040` → `/dev/sda1`) + `~2.0 s` (Linux 7) ≈ **`~12.2 s`** (or **`~10.2 s`** if invoked from Open Connect's `ignition` hook @ `6.4 s`) — reclaiming **~8–10 s off every cold boot** and beating stock Mazda Connect's `~30 s` HMI boot by **~2.5–3×** with zero NOR/eMMC risk!
     - *(Live silicon timing confirmation of `GL_EARLY_USB_BRINGUP=1` at `stage_1.sh` remains **UNVERIFIED** until bench-tested; therefore `GL_EARLY_USB_BRINGUP` defaults strictly to **`0`**!)*

3. **How Opt-In `GL_EARLY_USB_BRINGUP=1` Works Safely in `scripts/early-boot/greenlight-early-hook.sh`:**
   - **Strictly opt-in (`GL_EARLY_USB_BRINGUP=0` default):** Zero GPIO, module, or sysfs writes unless explicitly opted in.
   - **FMVSS 111 Reverse pre-check BEFORE any USB bring-up or wait:** Inspects `/sys/class/gpio/Reverse` (with `active_low=1` polarity: `0` = Reverse, `1` = Park) and `/sys/class/gpio/gpio43` (`active_low=0`: `1` = Reverse, `0` = Park), failing closed on unreadable/corrupt values and exiting `0` immediately with **zero** USB delay or kexec if Reverse is engaged.
   - **Zero-dep `usb-storage.ko` pre-load:** Checks `/proc/modules` and runs `insmod /lib/modules/3.0.35/kernel/drivers/usb/storage/usb-storage.ko` only if not already loaded (regular non-symlink `.ko`).
   - **Scoped VBUS enable:** Writes `1` only to writable non-symlink `/sys/class/gpio/DO_HOST1_PWR/value` and `/sys/class/gpio/DO_USB_PWR_EN/value` if not already `1`.
   - **Strictly VID:PID-scoped USB authorization (NEVER blanket `authorized_default=1`):** Scans only Bus 2 (`/sys/bus/usb/devices/2-*`) on every poll tick and writes `1` to `authorized` **exclusively** for exact `0424:2640` (center-console hub) and `0424:4040` (SD card reader). Leaves `usb1`/`usb2` `authorized_default=0` untouched and never authorizes arbitrary user USB sticks, Ethernet adapters, or phones!
   - **Clean Stock Mazda & Open Connect Fall-Through:** If the SD card is pulled, Reverse engages (`exit 13`), `skip-once` is active (`exit 14`), or budget is exhausted (`exit 12`), `greenlight-early-hook.sh` unmounts `/tmp/mnt/cmuboot`, restores RO on pre-mounted paths, restores `/tmp/mnt/data_persist` RW if needed, and exits `0`. Stock `usb_drivers.sh` (no `set -e`) tolerates already-loaded `usb_storage` cleanly and loads all remaining HID/MTP/audio/CarPlay (`g_iap_ncm`) drivers normally; `jciUSBMGR` sees `DO_HOST1_PWR=1` / `DO_USB_PWR_EN=1` (its own steady state) and authorizes all remaining USB & CarPlay ports cleanly.

### 1.3 Safety Interlock Analysis at `stage_1.sh` (`~8.4 s`) / Open Connect Ignition (`~6.4 s`)

| Invariant | Behavior with Opt-In Early USB Bring-Up (`GL_EARLY_USB_BRINGUP=1`) | Verification Status |
|---|---|---|
| **FMVSS 111 Reverse (`GPIO43`)** | Checked **before** early USB bring-up and on every scan tick via `/sys/class/gpio/Reverse` (`active_low=1`: `0` = Reverse, `1` = Park) / `gpio43` (`active_low=0`), failing closed on malformed values; then `greenlight-boot` performs its own 3× Reverse check before kexec. | **Verified (Probe #2 + unit tests):** `Reverse/value=1 active_low=1` confirmed live after `vim_app` (`5.65 s`). |
| **Zero-Brick `/tmp/mnt/data_persist` Quiesce** | `LinuxPlatform::quiesce_storage()` remounts `/tmp/mnt/data_persist` RO (with `FIFREEZE` + double `sync()` fallback on stock `EBUSY`) and passes `--quiesce-mount "$BOOT_DIR"` for `CMUBOOT`; on any fallthrough, hook cleanup guarantees `/tmp/mnt/data_persist` is left RW. | **Verified** in `crates/greenlight-boot/src/platform.rs` & `greenlight-early-hook.sh`. |
| **Renesas VIP `DO_WDI` Watchdog** | At `~8.4–10.2 s`, `vim_app` (`5.65 s`) is actively petting `DO_WDI`; Linux 7's `greenlightd` takes over `DO_WDI` within `~2 s` of kexec (well under the 5 s VIP timeout). | **Verified** on `74.00.324A` cold boots. |
| **LVDS / IPUv3 `0x18000000` Handoff** | `imx-ipuv3.0/.1` (`0.79–0.81 s`) and `mxc_sdc_fb.0` LDB (`1.046 s`) are live long before `stage_1.sh`. | **Verified (Probe #1 & #2).** |
| **Escape Hatches (`Pull-SD` / `skip-once` / `hold-back`)** | **(1) Pull-SD-to-Stock** (unconditional eject), **(2) `greenlight-boot skip-once`** (`exit 14`), **(3) `/tmp/greenlight-escape-hatch`**, and **(4) Commander Back** once `vim_app`/`devices` uinput is up (`~8.5–11 s`). | **Verified** (`crates/greenlight-boot/src/engine.rs`). |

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
2. **Disjoint Hook Placement:** On `74.00.324A` (where `/etc/init.d/rcS` does not exist), first-party hooks target only unpinned `/jci/scripts/stage_1.sh` (or custom unpinned `--target` on older firmware variants) and **NEVER** touch `/usr/bin/autostart` or `/sbin/init_cmu`.
3. **Isolated Install & Uninstall:** `install-early-hook.sh` detects Open Connect presence read-only, rejects every protected file above, and installs only an isolated `# BEGIN GREENLIGHT EARLY BOOT HOOK` block + `/jci/scripts/greenlight-early-hook.sh`. `uninstall-early-hook.sh` removes only Greenlight's isolated hook/script, leaving Open Connect and Stock Mazda 100% untouched.
4. **Clean Fallthrough to Open Connect:** Whenever the early hook skips boot (SD pulled, Reverse `13`, `skip-once`/`hold-back` `14`, exhausted `12`, or `deferred_no_usb`), it guarantees:
   - `/` remains `/dev/ffx01p1` `relfs ro,noatime`
   - `/tmp/mnt/data_persist` remains RW (untouched if unmounted, or restored RW by `greenlight-boot` / hook cleanup)
   - `usb1`/`usb2` `authorized_default` remains `0`, and zero non-`0424:2640`/`0424:4040` USB devices are authorized
   - Zero leftover mounts under `/tmp/mnt/cmuboot` or `/tmp/open-connect`
   - Zero leftover temp files in `/tmp` (except the volatile `/tmp/.greenlight-boot-state` double-invocation guard)

### 1.5 Bench Verification Runbook (Zero-Write Probe + Opt-In Early USB Trial)

Probes #1 and #2 (`scripts/early-boot/bench-probe-early-boot.sh`) are complete on live `74.00.324A NA`. To bench-verify the opt-in `~8–10 s` cold-boot speedup once ready (reversible, zero flash writes during trial):

```sh
# 1. Read-only hardware sanity check (zero flash writes)
sh /tmp/bench-probe-early-boot.sh > /tmp/gl-early-boot-probe2.txt

# 2. Opt-in trial of targeted 0424:2640 / 0424:4040 early USB bring-up (default is 0)
GL_EARLY_USB_BRINGUP=1 sh /jci/scripts/greenlight-early-hook.sh
```

Bench acceptance criteria before considering enabling `GL_EARLY_USB_BRINGUP=1` by default:
1. Measure cold-boot time from power-on to `/dev/sda1` ready (target: `~10.2 s` at `stage_1.sh` vs. `18.4 s` baseline) and total time to 60 FPS Kodo UI (target: `~12–13 s`).
2. Pull-SD fallthrough test: boot with `GL_EARLY_USB_BRINGUP=1` and **no** Greenlight SD card → confirm stock Mazda Connect boots cleanly, `usb_drivers.sh` sets `/var/run/usb_driver_ready`, and both stock USB media and USB CarPlay ports enumerate normally under `jciUSBMGR`.
3. Reverse-at-boot test: hold Reverse engaged at power-on → confirm `greenlight-early-hook.sh` aborts immediately with zero USB wait and stock backup camera appears without delay.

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

3. **Shipped Standard Zero-Serial USB Install (`#32` / `#38`):**
   - Greenlight OS ships Kenatia's MIT-licensed `jci-autoupdate` + 0-byte `.up` trigger directly inside `scripts/bootstrap/build-usb-bootstrapper.sh` (full license text in [`LICENSES/MIT-Kenatia.txt`](../LICENSES/MIT-Kenatia.txt), attribution in [`NOTICE`](../NOTICE)) as the **single standard zero-serial install path**:
     - One FAT32 USB bundle (`./scripts/bootstrap/build-usb-bootstrapper.sh --out-dir ...` or `--zip ...`, also shipped in `--public-release` archives) quietly includes both `jci-autoupdate` + the strict `N=1` `.up` trigger (invoking hardened `greenlight-bootstrap/run.sh` with TOCTOU-free RAM staging + fail-closed `SHA256SUMS` verification via `sha256sum` or `openssl dgst -sha256`) and legacy `tweaks.sh`.
     - Plug USB in with ACC ON → wait ~15 s → unplug → reboot → plug Greenlight SD and drive, with **zero serial wires**, **zero Open Connect dependency**, **100% Open Connect co-residency** (auto-defers if Open Connect already dispatches `greenlight-boot`), and one-step `UNINSTALL_GREENLIGHT_BOOTSTRAP`!
     - *(Bench/advanced fallback: `scripts/bootstrap/serial-install.sh` remains available for bench or intermediate `59.00.502`–`v70` units without updating to `74.00.324A`.)*
   - **Forever after:** Zero internal flash writes — plug SD to drive Greenlight OS, pull SD to return to 100% stock Mazda Connect (or Open Connect).
