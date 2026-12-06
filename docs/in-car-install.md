# In-Car SD Card Installation & Recovery Guide

Greenlight OS runs **100% from a standard removable SD card** inserted into the Mazda Connect Gen-1 center-console SD slot (`usbh1`, `0424:4040`) — with **zero writes to internal CMU flash** during normal operation or updates (internal NOR, NAND, eMMC `usdhc3`, and OCOTP eFuses are hardware-disabled in both DTS and Kconfig).

> **Pull-SD-to-Stock Guarantee:** Once the one-time carrier hook below is in place, Greenlight OS never touches internal flash. Ejecting the Greenlight SD card (and optionally reinserting your factory Mazda Nav SD card) always boots 100% stock Mazda Connect with zero residual state.

---

## 0. Prerequisites: One-Time Reversible Carrier Hook & Factory Nav SD Card

### One-Time Carrier Hook (Stock Mazda Connect v70 / v74)
Plugging a Greenlight SD card into a completely untouched factory CMU will **not** auto-boot on its own — stock Mazda Connect Gen-1 firmware (especially v70/v74, where USB autorun is locked) requires a tiny **one-time, reversible carrier hook** (installed via **Open Connect** or a one-time serial console session) that runs `/mnt/cmuboot/greenlight-boot boot --boot-dir /mnt/cmuboot` during early boot and falls straight through to stock Mazda Connect whenever the SD card is absent or `greenlight-boot` returns non-zero.

- **One-time setup (reversible):** Install the carrier hook once on stock Mazda Connect. If you ever sell the car or want a 100% factory software image, remove that single hook line (or run Open Connect's uninstall) and the CMU is completely back to factory.
- **Forever after (zero flash writes):** All Greenlight OS boots, upgrades, settings, Bluetooth/CarPlay keys, and rollbacks happen strictly on the removable SD card. Plug SD to drive Greenlight; pull SD to boot stock Mazda Connect.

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
   - Stock Mazda carrier runs `/mnt/cmuboot/greenlight-boot boot --boot-dir /mnt/cmuboot`.
   - `greenlight-boot` verifies all 4 SHA-256 hashes, atomically decrements & `fsync`s `cmu-boot.state`, quiesces stock `/tmp/mnt/data_persist` read-only, stages the verified kernel/DTB/initramfs (`.cpio.xz` or `.cpio.gz`) into DDR3 via `/dev/mem` and loads the ~5.1 KiB `oc_kexec_jump.ko` (or legacy embedded module), handing off cleanly to mainline Linux 7 + Greenlight OS (~8.9 s cold boot).
   - **Settling healthy boots (`greenlight-boot settle`):** Once Greenlight OS boots cleanly, `greenlight-boot settle --boot-dir /mnt/cmuboot` resets `cmu-boot.state` back to `status = "settled"`. *(Note: automated `settle` invocation from mainline `/init` / `greenlightd` after KMS + VIP readiness is being wired on the v1.0 integration track; until wired, two consecutive boots without running `settle` will intentionally trip Layer 3's automatic fallback to stock Mazda Connect — see §5 Layer 3.)*
4. Verify **FMVSS 111 backup camera** immediately by shifting into Reverse — full-screen camera must appear instantaneously with zero lag.

---

## 5. In-Car Safety Interlocks & Recovery Procedures

Greenlight OS enforces **four independent fail-closed recovery layers**:

### Layer 1 — Instant Pull-SD-to-Stock (Always Works)
1. Turn ignition **OFF** (or shift to Park).
2. Press and eject the SD card from the center-console slot.
3. Turn ignition **ACC ON** — factory Mazda Connect boots immediately, 100% stock.

### Layer 2 — Early-Boot `hold-back` Escape Hatch (Single-Drive Stock Boot)
Want factory Mazda Connect for one trip without ejecting the SD card?
- Hold the center-console Commander **Back** button during early boot (or have the carrier hook touch `/tmp/greenlight-escape-hatch`).
- `greenlight-boot` exits with code **`14` (`ESCAPE_HATCH_TRIGGERED`)** **without decrementing** `max_unsettled_boots`, and falls straight through to factory Mazda Connect for that drive.
- On the next ignition cycle (without holding Back), Greenlight OS boots normally again.
- *(Honest hardware note: during very early stock 3.0.35 boot before `vim_app` spawns a Linux `uinput` device, the physical Commander Back button arrives over Renesas VIP SPI rather than `/dev/input/event*`. Pre-`vim_app` carrier hooks should surface VIP Back via `/tmp/greenlight-escape-hatch`; **Pull-SD-to-Stock [Layer 1]** always works unconditionally regardless of hook timing.)*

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
| `14` | `ESCAPE_HATCH_TRIGGERED` / `ESCAPE_PROBE_FAILED` | Driver held Back button during early boot or escape-hatch probe failed closed (no attempt burned) |
| `15` | `STATE_PERSIST` / `QUIESCE` / `STAGING` / `KEXEC_FAILED` | Pre-kexec I/O, storage quiesce, DDR3 staging, or `SYS_init_module` failed — storage restored RW & fell through to stock |
