# In-Car SD Card Installation & Recovery Guide

Greenlight OS runs **100% from a standard removable SD card** inserted into the Mazda Connect Gen-1 center-console SD slot (`usbh1`, `0424:4040`) — with **zero writes to internal CMU flash** during normal operation or updates (internal NOR, NAND, eMMC `usdhc3`, and OCOTP eFuses are hardware-disabled in both DTS and Kconfig).

> **Pull-SD-to-Stock Guarantee:** Once the one-time carrier hook below is in place, Greenlight OS never touches internal flash. Ejecting the Greenlight SD card (and optionally reinserting your factory Mazda Nav SD card) always boots 100% stock Mazda Connect with zero residual state.

---

## 0. Prerequisites: One-Time Reversible `greenlight-bootstrap` & Factory Nav SD Card

### One-Time Zero-Serial USB Setup (`greenlight-bootstrap`)
Plugging a Greenlight SD card into a completely untouched factory CMU will **not** auto-boot on its own — stock Mazda Connect Gen-1 Linux 3.0.35 does not execute binaries from the SD card slot. Greenlight OS ships one universal, auditable, **100% reversible** FAT32 USB bootstrapper (`scripts/bootstrap/`) with **zero serial wires**, **zero Open Connect dependency**, and **zero bootloader, NOR, NAND, eMMC, or OCOTP eFuse writes**:

1. **Prepare one FAT32 USB flash drive** — either extract the `greenlight-usb-bootstrapper-<version>.zip` from a Greenlight Release directly onto the root of a FAT32 USB stick, or build it directly from this repo:
   ```bash
   # Stage directly onto a mounted FAT32 USB drive:
   ./scripts/bootstrap/build-usb-bootstrapper.sh --out-dir /Volumes/USB_STICK

   # Or create an extract-to-USB-root .zip for Windows / macOS / Linux:
   ./scripts/bootstrap/build-usb-bootstrapper.sh --zip ./dist/greenlight-usb-bootstrapper.zip
   ```
   *(The USB root includes both Kenatia's MIT-licensed `jci-autoupdate` + strict `N=1` 0-byte `.up` trigger for `74.00.324A+` — attributed in [`NOTICE`](../NOTICE) & [`LICENSES/MIT-Kenatia.txt`](../LICENSES/MIT-Kenatia.txt) — and legacy `tweaks.sh` for pre-`59.00.502` units on the same stick; do not rename the 0-byte trigger files.)*
2. **Plug USB in with ignition ACC ON:** Wait for the Mazda Connect home screen to finish loading, ensure no second Greenlight USB bootstrapper stick is plugged in, and insert the USB drive into a center-console USB port.
3. **Wait ~15 seconds:** `greenlight-bootstrap/run.sh` copies the verified scripts into `0700` RAM `/tmp`, checks `SHA256SUMS` fail-closed (via `sha256sum` or stock `openssl dgst -sha256`), installs the isolated `/jci/scripts/stage_1.sh` hook, runs `verify`, displays an on-screen notification, and writes `greenlight-bootstrap-install.log` to the USB root.
4. **Unplug USB → reboot → plug Greenlight SD and drive!** Turn ignition OFF, unplug the USB stick, eject your factory Nav SD card, insert your Greenlight SD card, and turn ignition ACC ON.

**Co-Residency, Safety & Reversibility:**
- **100% Open Connect co-resident:** Both share the identical `docs/boot-spec.md` `CMUBOOT` SD contract. If Open Connect is already installed and already dispatches `greenlight-boot`, the installer detects it and **defers cleanly without modifying Open Connect** — just insert your Greenlight SD card and drive! Otherwise it inserts only an isolated `# BEGIN GREENLIGHT BOOTSTRAP` block in `/jci/scripts/stage_1.sh` (never clobbering `/usr/bin/autostart` or Open Connect).
- **Verified Stock `74.00.324A` BusyBox compatibility & `0 ms` stock delay:** `greenlight-bootstrap.sh` uses portable POSIX `awk`/`dd` checks compatible with stock Linux `3.0.35` BusyBox (`verify`, `status`, idempotent re-install / hook refresh, and `uninstall`). The installed `stage_1.sh` block launches `/jci/scripts/greenlight-bootstrap-hook.sh` detached via `setsid ... &` (`0 ms` delay to stock Mazda Connect when no Greenlight SD card is inserted), while waiting up to `25 s` (`GL_HOOK_WAIT_S=25`, clamped to `60 s`) for the `0424:4040` USB SD reader to enumerate (`T=17.9–23.4 s`).
- **One-step plug-and-play uninstall:** Use the `greenlight-usb-uninstaller` bundle (or pass `--uninstall-mode` / drop a 0-byte `UNINSTALL_GREENLIGHT_BOOTSTRAP` file on the USB root) and plug in with ACC ON. It strips **only** Greenlight's isolated hook and marker block, restoring the byte-identical factory `/jci/scripts/stage_1.sh` (or leaving Open Connect / Mazda AIO edits 100% intact).
- **Forever after (zero flash writes):** All Greenlight OS boots, updates, settings, Bluetooth/CarPlay vaults, and rollbacks happen strictly on the removable SD card. Plug SD to drive Greenlight; pull SD to boot stock Mazda Connect (or Open Connect).
- *Advanced / bench footnote:* If you already have an SSH/UART shell (or are working on an intermediate `59.00.502`–`v70` bench unit without updating to `74.00.324A`), you can also run `sh /tmp/greenlight-bootstrap/greenlight-bootstrap.sh install && sh /tmp/greenlight-bootstrap/greenlight-bootstrap.sh verify` directly, or print the 3.3 V TTL UART helper via `./scripts/bootstrap/serial-install.sh --stage-usb /Volumes/USB_STICK --print-only`.

### Factory Mazda Navigation SD Card
Your Mazda's center console has **one SD card slot**. Before inserting your Greenlight SD card:
1. Turn ignition **OFF**.
2. Press and eject your **factory Mazda Navigation SD card** and store it safely in your glovebox.
3. Reinserting the factory Nav SD card at any time immediately restores stock Mazda Connect + OEM Mazda Navigation.

---

## 1. SD Card Partition Layout (`docs/boot-spec.md`)

Use any reliable **8 GB – 64 GB** high-endurance microSD/SDHC card (industrial/endurance rated for automotive cabin temperatures). `scripts/pack-sd-card.sh` formats a single MBR table with 4 aligned partitions:

| Partition | Type / FS | Label | Default Size | Role |
|---|---|---|---|---|
| `p1` | `0x0C` FAT32 (bootable) | `CMUBOOT` | `256 MiB` | `cmu-boot.toml`, `cmu-boot.state`, static ARMv7 `greenlight-boot`, `boot/{oc_kexec_jump*.ko, zImage*, *.dtb, initramfs*.cpio.{xz,gz}}` |
| `p2` | `0x83` ext4 | `GL_SYS_A` | `1024 MiB` | Atomic A/B OS slot A (read-only) |
| `p3` | `0x83` ext4 | `GL_SYS_B` | `1024 MiB` | Atomic A/B OS slot B (rollback-safe OTA) |
| `p4` | `0x83` ext4 (`noatime,sync`) | `GL_DATA` | `512 MiB`+ | Persistent settings, FM presets, BlueZ & CarPlay/HomeKit secret vaults (`greenlight-persist`) |

---

## 2. Build & Verify the SD Card Image (One Command, No `sudo` Required)

First build CMU image artifacts into `./dist` (see `docs/building.md`), then run the unprivileged, loop-free SD card image builder:

```bash
# 1. Build a verified 4-partition sparse SD card image (including static ARMv7 musl greenlight-boot):
./scripts/pack-sd-card.sh \
  --artifact-dir ./dist \
  --output-image ./dist/greenlight-sd.img \
  --build-carrier

# 2. Optional: re-verify any existing .img file completely offline at any time:
./scripts/pack-sd-card.sh --verify-only ./dist/greenlight-sd.img
```

`scripts/pack-sd-card.sh` automatically discovers decoupled `#18` staged payloads (`oc_kexec_jump*.ko` + `zImage*` + `*.dtb` + `initramfs*.cpio.{xz,gz}`, defaulting `--kexec-mode` to `auto` -> `staged` for up to 64 MiB payloads via the DDR3 stager, bypassing stock Linux 3.0.35's 11.86 MiB `MODULES_VADDR` ceiling), builds to a staged temp image, and performs all offline checks before atomically publishing `--output-image`:
- **MBR geometry:** 1 MiB alignment, zero partition overlaps, bootable `p1` (`0x0C`), `p2`/`p3`/`p4` (`0x83`).
- **FAT32 `CMUBOOT` integrity:** strict FAT32 cluster count (`65,525..0x0FFFFFF4`), primary & backup boot sector / FSInfo match, `FAT1 == FAT2` mirror, strict VFAT LFN sequence & checksums, and external `fsck_msdos -n` (macOS) or `fsck.fat -n` / `dosfsck -n` (Linux) when available.
- **ext4 integrity:** `0xEF53` superblock magic, volume labels (`GL_SYS_A`, `GL_SYS_B`, `GL_DATA`), clean unmount state, geometry bounds, required `EXTENTS` + `HAS_JOURNAL` feature flags (`^orphan_file` for Ubuntu 22.04 `e2fsprogs 1.46.5` compatibility), plus `e2fsck -fn` when available.
- **Zero-Brick & Chainloader verification:** extracts `p1` offline and runs `greenlight-boot verify`, `greenlight-boot dry-run --reverse-active-low` (verifying `WOULD_CHAINLOAD` at idle AND **FMVSS 111** exit code `13` `REVERSE_ENGAGED` when Reverse is asserted), TOML-parses `cmu-boot.toml` to confirm zero internal-flash references (including Unicode escapes & non-`/dev/` `mtdparts=`/`ubi.mtd=`/`mtdblock`/`0x112000` forms), and verifies `/greenlight-boot` is a static `ELF32 LE ARM EABI v5` executable with non-zero entry point, `>= 1` `PT_LOAD`, zero `PT_INTERP`, zero `DT_NEEDED`, and zero `.note.ABI-tag` (stock Linux 3.0.35 compatible).

### Updating an Already-Flashed SD Card (`--target-dir`)

Once your SD card already has the 4 partitions, you can update `p1` (`CMUBOOT`) directly in place:

```bash
./scripts/pack-sd-card.sh \
  --artifact-dir ./dist \
  --target-dir /Volumes/CMUBOOT \
  --build-carrier
```

`--target-dir` pre-stages and validates all payloads, `cmu-boot.toml`, `--carrier-bin` ELF ABI, and idle + FMVSS 111 Reverse dry-runs in a temp directory *before* mutating the target, installs `/greenlight-boot` atomically with `fsync`, and enforces strict Zero-Brick host guards (rejecting symlinks, system paths like `/etc`/`/private/etc`/`/System`/`/jci`/`/tmp/mnt/data_persist`, and internal flash/eMMC mounts on Linux).

### Packaging Verified Release Bundles (`scripts/release-v1.sh`)

Greenlight OS enforces strict **GPL-3.0 public-vs-local blob separation** via `scripts/release-v1.sh`:

```bash
# 1. Public GitHub Release bundle (100% open-source, ZERO proprietary firmware blobs):
./scripts/release-v1.sh \
  --public-release \
  --version v1.0.0 \
  --out-dir ./dist/release-v1.0.0 \
  --build-carrier

# 2. Local user-owned SD bundle (includes runnable 4-partition SD .img — NEVER redistribute):
./scripts/release-v1.sh \
  --local-sd-bundle \
  --version v1.0.0 \
  --artifact-dir ./dist \
  --out-dir ./dist/local-v1.0.0 \
  --build-carrier

# 3. Offline verification of any release directory (defaults to strict --public-release rules):
./scripts/release-v1.sh --verify-only ./dist/release-v1.0.0 --public-release
```

- `--public-release` packages deterministic `.tar.gz`/`.zip` archives for the universal zero-serial FAT32 USB bootstrapper & uninstaller (`74.00.324A+` `jci-autoupdate` + `.up` and pre-`59.00.502` `tweaks.sh`), guided legacy serial bootstrap bundle, static ARMv7 musl `greenlight-boot` carrier binary, host SD-card packing toolkit (with `LICENSE`, `NOTICE`, and `LICENSES/MIT-Kenatia.txt`), `RELEASE-MANIFEST.json`, and `SHA256SUMS`. It **fails closed** if any proprietary firmware blob, disk `.img`, kernel/initramfs payload, symlink, traversal entry, or private path/hostname is detected in the output or inside any archive.
- `--local-sd-bundle` additionally packs and verifies the full 4-partition `greenlight-sd-<ver>.img` using your locally built artifacts and writes a mandatory `LOCAL-USER-BUILD-DO-NOT-REDISTRIBUTE.txt` guard marker (unconditionally rejected by `--verify-only --public-release`).

---

## 3. Flash the Verified Image to Your SD Card

`scripts/pack-sd-card.sh` **never** writes directly to `/dev/*` block devices.

### Recommended (GUI — Safest for Most Users)
Use **balenaEtcher** or **Raspberry Pi Imager** (`Operating System -> Use custom`), select `./dist/greenlight-sd.img`, choose your removable SD card, and flash. GUI flashers automatically hide your computer's internal OS drive so you cannot accidentally overwrite the wrong disk.

### Command-Line (`dd` — Advanced Users)
Double-check your removable SD device node carefully before flashing:

#### macOS
```bash
# 1. Identify your removable SD card (e.g. /dev/disk4 — NEVER pick internal disk0/disk1!)
diskutil list external physical

# 2. Unmount partitions and write the verified sparse image via raw disk (/dev/rdiskN)
diskutil unmountDisk /dev/diskN
sudo dd if=./dist/greenlight-sd.img of=/dev/rdiskN bs=4m status=progress
diskutil eject /dev/diskN
```

#### Linux
```bash
# 1. Identify your removable SD card (e.g. /dev/sdX or /dev/mmcblkX — verify RM=1 / USB reader!)
lsblk -o NAME,SIZE,RM,TYPE,MODEL,MOUNTPOINTS

# 2. Unmount any auto-mounted partitions and flash with fsync
sudo umount /dev/sdX?* 2>/dev/null || true
sudo dd if=./dist/greenlight-sd.img of=/dev/sdX bs=4M conv=fsync status=progress
sync
```

*(Optional: after flashing onto a larger 16–64 GB card, you may grow `p4` `GL_DATA` to fill the remaining card space using `growpart` + `resize2fs`, or leave the default 512 MiB data partition as-is — user settings and vaults use < 10 MiB.)*

---

## 4. First In-Car Boot Checklist

1. **Ignition OFF** (car parked, cabin quiet).
2. Insert the flashed SD card into the Mazda Connect center-console SD slot until it clicks.
3. Turn ignition to **ACC ON** (keep gear selector in **Park / Neutral**):
   - On stock `74.00.324A`, `stage_1.sh` launches `greenlight-bootstrap-hook.sh` asynchronously (`0 ms` stock boot delay) and catches the `0424:4040` USB SD reader immediately upon enumeration (`T=17.9–23.4 s`), invoking `/tmp/greenlight-boot.run.<pid> boot --boot-dir <CMUBOOT> --quiesce-mount <CMUBOOT>` (staged into a `0700` `/tmp` file when `CMUBOOT` is mounted `noexec`).
   - `greenlight-boot` verifies all 4 SHA-256 hashes, atomically decrements & `fsync`s `cmu-boot.state`, locks `CMUBOOT` strictly read-only (`MS_REMOUNT | MS_RDONLY`, with atomic rollback on failure), and quiesces stock `/tmp/mnt/data_persist` cleanly — tolerating `EBUSY` when stock `sm_svclauncher` already holds `reflash.log` open by flushing via `FIFREEZE` (when supported, paired with `FITHAW` on fall-through/rollback) + double `sync()`, while still failing closed on non-`EBUSY` errors.
   - It then streams the verified `zImage+dtb` payload (supporting `.cpio.xz` or `.cpio.gz` initramfs up to 64 MiB) into DDR3 via `/dev/mem` with readback FNV-1a + SHA-256 verification and loads the ~5.1 KiB `oc_kexec_jump.ko`, handing off cleanly to mainline Linux 7 + Greenlight OS (~8.9 s Linux 7 cold boot after handoff).
   - **Automatic healthy-boot settle (`greenlight-boot settle`):** Once `greenlightd` verifies live DRM/KMS scanout, Renesas VIP SPI heartbeats, and `DO_WDI` kicks, `/etc/greenlight/init/settle-boot.sh` briefly mounts `CMUBOOT` RW, runs `greenlight-boot settle --boot-dir /mnt/cmuboot` to reset `cmu-boot.state` back to `status = "settled"`, syncs, and immediately unmounts `CMUBOOT`. If a broken image fails to become healthy twice in a row, Layer 3 automatically falls back to stock Mazda Connect on Boot 3.
4. Verify **FMVSS 111 backup camera** immediately by shifting into Reverse — full-screen camera must appear instantaneously with zero lag.

---

## 5. In-Car Safety Interlocks & Recovery Procedures

Greenlight OS enforces **four independent fail-closed recovery layers**:

### Layer 1 — Instant Pull-SD-to-Stock (Always Works)
1. Turn ignition **OFF** (or shift to Park).
2. Press and eject the SD card from the center-console slot.
3. Turn ignition **ACC ON** — factory Mazda Connect boots immediately, 100% stock.

### Layer 2 — Single-Drive Stock Boot (`skip-once` & `hold-back` Escape Hatch)
Want factory Mazda Connect (for OEM BCM/TPMS settings) for one trip without ejecting the SD card?
- **From Greenlight OS UI:** Tap **Settings → System → Reboot to Stock Mazda** (runs `greenlight-boot skip-once --boot-dir /mnt/cmuboot`, arming a one-shot flag cleared automatically on the next ignition).
- **Or during early boot:** Hold the center-console Commander **Back** button (or have the carrier hook touch `/tmp/greenlight-escape-hatch`).
- `greenlight-boot` exits with code **`14` (`SKIP_ONCE_REQUESTED` / `ESCAPE_HATCH_TRIGGERED`)** **without decrementing** `max_unsettled_boots`, leaves `/tmp/mnt/data_persist` RW with zero stale mounts, and falls straight through to factory Mazda Connect (or Open Connect) for that drive.
- On the next ignition cycle (without holding Back), Greenlight OS boots normally again.
- *(Honest hardware note: during very early stock 3.0.35 boot before `vim_app` spawns a Linux `uinput` device, the physical Commander Back button arrives over Renesas VIP SPI rather than `/dev/input/event*`. Pre-`vim_app` carrier hooks should surface VIP Back via `/tmp/greenlight-escape-hatch`; **Pull-SD-to-Stock [Layer 1]** and **`skip-once`** always work unconditionally regardless of hook timing.)*

### Layer 3 — Automatic `max_unsettled_boots` Anti-Bootloop Recovery
If a newly flashed kernel or userspace image crashes before calling `greenlight-boot settle`:
1. **Boot 1:** `greenlight-boot` atomically decrements `remaining_attempts` (`2 -> 1`) and calls `fsync` on both `cmu-boot.state` and the `CMUBOOT` directory *before* `SYS_init_module`.
2. **Boot 2:** If Boot 1 never settled, Boot 2 decrements (`1 -> 0`) and `fsync`s before kexec.
3. **Boot 3 (Automatic Stock Fallback):** Seeing `remaining_attempts = 0` (or a corrupt/truncated `cmu-boot.state`), `greenlight-boot` refuses kexec with exit code **`12` (`ATTEMPTS_EXHAUSTED`)** and automatically boots factory Mazda Connect!

**How to recover an exhausted SD card on your laptop:**
- **Option A (Flash a fixed build):** Re-run `./scripts/pack-sd-card.sh --artifact-dir ./dist --target-dir /Volumes/CMUBOOT`. Packing updates the manifest fingerprint and resets `cmu-boot.state` to `settled` automatically.
- **Option B (Re-arm the existing build):** Run:
  ```bash
  cargo run -p greenlight-boot -- settle --boot-dir /Volumes/CMUBOOT
  ```
  (or simply delete `cmu-boot.state` on the FAT32 `CMUBOOT` partition after inspecting logs).

### Layer 4 — FMVSS 111 Unconditional Reverse Deferral
If the driver shifts into **Reverse** before or during early boot (checked three times: before hashing, after hashing before burning an attempt, and immediately before `SYS_init_module`):
- `greenlight-boot` immediately aborts kexec with exit code **`13` (`REVERSE_ENGAGED`)**, restores `/tmp/mnt/data_persist` RW if already quiesced (and wipes any staged DDR3 handoff header), and falls through to stock Mazda Connect so the backup camera is **never** delayed or interrupted.
- An unreadable Reverse GPIO also fails closed with code **`13` (`REVERSE_PROBE_FAILED`)**.

---

## 6. Carrier Exit-Code Quick Reference

| Exit Code | Label | Meaning & Recovery |
|---|---|---|
| `0` | `OK` | Verified / settled / handoff complete |
| `10` | `MANIFEST_INVALID` | Missing or invalid `cmu-boot.toml` — re-run `scripts/pack-sd-card.sh` |
| `11` | `INTEGRITY_FAILED` | Missing file, symlink rejected, size cap exceeded, or SHA-256 mismatch — re-pack SD card |
| `12` | `ATTEMPTS_EXHAUSTED` / `STATE_CORRUPT` | Anti-bootloop limit hit (`0` attempts left) or corrupt `cmu-boot.state` — inspect build & re-pack or `settle` |
| `13` | `REVERSE_ENGAGED` / `REVERSE_PROBE_FAILED` | FMVSS 111 deferred for Reverse gear (no attempt burned) |
| `14` | `ESCAPE_HATCH_TRIGGERED` / `SKIP_ONCE_REQUESTED` / `ESCAPE_PROBE_FAILED` | Driver requested one-shot stock boot (`skip-once`), held Back during early boot, or escape-hatch probe failed closed (no attempt burned) |
| `15` | `STATE_PERSIST` / `QUIESCE` / `STAGING` / `KEXEC_FAILED` | Pre-kexec I/O, storage quiesce, DDR3 staging, or `SYS_init_module` failed — storage restored RW & fell through to stock |
