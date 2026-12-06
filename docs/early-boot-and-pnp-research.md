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
| `0.00 s .. ~5.66 s` | U-Boot → Linux `3.0.35` SMP → `init_cmu` / `rcS` | **Pre-`autostart` internals UNVERIFIED** | Exact `/etc/inittab`, `/etc/init.d/rcS`, LVDS/backlight bring-up, `usbh1` module load, and `/tmp/mnt/data_persist` mount timestamps require live UART capture (`bench-probe-early-boot.sh`). |
| `~1.7 s` *(target)* | Proposed early-boot hook window (post-LVDS, pre-`autostart`) | **Target (`< 4 s` total cold boot)** | Reclaims `~6.8 s` vs `stage_1.sh` (`~8.4 s`), allowing Linux 7 + Kodo GLES2 splash to paint before stock Mazda UI ever initializes (`~1.7 s` + `~1.8–2.1 s` Linux 7 boot ≈ `3.5–3.8 s`). |
| `6.38 – 6.56 s` | `/usr/bin/autostart` (`echo $MESSAGE_NORMALMODE`) | **Verified** | Open Connect `startup-hook.sh` enters here (`5.66–6.51 s` on software reboot). |
| `7.99 – 8.16 s` | `/usr/bin/autostart` → `get_board_type.sh` → `sm` launch | **Verified** | Open Connect `startup-join.sh` joins here (`0.00 s` wait) and launches Service Manager (`sm`). |
| `8.15 – 8.58 s` | `sm` starts `stage_1` (`/jci/scripts/stage_1.sh`), `lvds_service`, `jciVideoctrl`, `vim_app` | **Verified** | Stock `stage_1.sh` is an empty shell script with zero dependencies and exit permitted; current Track A carrier hook (`scripts/carrier-hook/`) runs here (`~8.4 s`). |
| `8.65 – 9.72 s` | `sm` starts `settings` | **Verified** | Depends on `stage_1`. |
| **`9.74 – 11.38 s`** | **`sm` starts `usb_drivers` (`9.74–9.85 s` → `11.21–11.38 s`), `devices`, `jciBUCPSA`** | **Verified (CRITICAL)** | **Stock `jciUSBMGR`'s transitive SM dependency closure is `{usb_drivers, settings, stage_1}`.** See §1.2! |
| `11.35 – 12.75 s` | `sm` starts `jciUSBMGR` | **Verified** | Manages USB flash drives and center-console SD reader (`0424:4040`, `/tmp/mnt/sd_nav`). |
| `12.73 – 14.06 s` | `sm` starts `Opera` HMI | **Verified** | Stock Mazda Connect UI rendering begins. |

### 1.2 Critical Discovery: The `usb_drivers` Ordering Risk

The center-console SD card slot sits behind Microchip USB hub `0424:4040` on `usbh1` and enumerates as `/dev/sd[a-d]1`. In stock Service Manager on `74.00.324A NA`, `usb_drivers` does not start until **`9.74–9.85 s`** (finishing at **`11.21–11.38 s`**), strictly **after** `stage_1` (`8.15–8.58 s`) and `settings` (`8.65–9.72 s`).

This surfaces two concrete engineering risks that must be verified on live hardware before enabling an early `< 4 s` hook by default:

1. **At `t ~ +1.7 s` (pre-`autostart`):** If stock Linux `3.0.35` builds `ehci-hcd`, `usb-storage`, or `sd_mod` as loadable modules (or enables USB hub VBUS power) inside `usb_drivers` rather than built-in at kernel boot, `/dev/sd[a-d]1` will **not** exist at `+1.7 s` unless the early hook explicitly loads those stock kernel modules (opt-in via `GL_EARLY_MODPROBE_LIST`) and waits briefly for SCSI/block enumeration.
2. **Even inside `stage_1.sh` (`~8.4 s`):** Because `usb_drivers` transitively depends on `stage_1`, synchronously polling `/dev/sd[a-d]1` inside `stage_1.sh` blocks `settings` and `usb_drivers` during the wait window if USB host drivers are not built-in.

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
| **LVDS / IPUv3 `0x18000000` Handoff** | `docs/boot-spec.md` expects live IPUv3 + LDB LVDS `800×480×32` scanout at `0x18000000` for flicker-free splash. | Exact `+1.7 s` framebuffer/backlight state **UNVERIFIED** (in §1.5 bench probe). |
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

### 1.5 Zero-Write Live Bench Verification Runbook (for Bench Controller)

Before activating any pre-`autostart` early-boot hook on a vehicle, run the zero-write read-only diagnostic script once on a stock `74.00.324A` bench CMU:

```sh
sh /tmp/bench-probe-early-boot.sh > /tmp/gl-early-boot-probe.txt
```

It records (with **zero flash writes**):
1. `/etc/inittab`, `/etc/init.d/rcS`, `/etc/rcS.d/*`, and the stock `usb_drivers` Service Manager script (confirming whether `ehci-hcd`/`usb-storage`/`sd_mod` are built-in or module-loaded).
2. `lsmod`, `/proc/mounts`, `/dev/sd*`, and USB device tree (`0424:4040` enumeration timestamp in `dmesg`).
3. Live `/sys/class/gpio/Reverse` vs temporary `gpio43` export/read/unexport test.
4. IPUv3/LVDS framebuffer state (`/dev/fb0`, `dmesg` LDB init timestamp) and VIP/watchdog kernel log lines.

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
