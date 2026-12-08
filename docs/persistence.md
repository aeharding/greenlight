# Live-USB & `mzd-boot` Persistent State Store (`greenlight-persist`)

## Goal

Enable crash-safe in-car persistence across power cycles across Greenlight OS's two supported modes — **1-partition FAT32 Live USB** (zero internal flash writes; unplugging the USB drive always restores 100% factory Mazda Connect) and opt-in **`mzd-boot`** (`/dev/mmcblk0boot1` raw A/B persistence behind a 3-layer kernel hard-RO eMMC guard; SPI-NOR, raw NAND, and eFuses remain permanently disabled).

---

## Storage Layout (1-Partition FAT32 Live USB & `mzd-boot` `boot1`)

Per `docs/boot-spec.md`, Greenlight OS runs in two storage-backed modes:
1. **1-Partition FAT32 Live USB (default):** On-demand burst persistence mounts the removable FAT32 Live USB strictly under the shared `/run/greenlight/usb-fat32.lock` kernel `flock(2)` lock (`fmask=0177,dmask=0077,shortname=mixed,utf8` so secret keys are owner-only `0600`/`0700` even on FAT32) and stores state under `<USB>/greenlight-data/` (including the `GLM1` Mesa `24.0.9` shader cache `mesa-shader-cache.glm1`, capped at `512 KiB`, excluded from the `+0.41 s` ACC-OFF quiesce window) plus the `<8 KiB` Stage-1 RAM cache `<USB>/greenlight-vault.bin`, unmounting immediately after each atomic commit.
2. **`mzd-boot` Fast-Boot (`--fastboot-emmc-boot1`):** Stores raw A/B `GLC1`/`GLB1`/`GLM1` vaults + Mesa `24.0.9` shader cache directly on unused eMMC `boot1` (`/dev/mmcblk0boot1`, `60 ms` early restore before USB/SD enumeration, dynamic `>= 512 KiB`).

```text
<USB>/greenlight-data/
├── settings.glp              # 0644 GLP1 CRC32-framed UserSettings (schema v1)
├── settings.glp.bak          # Double-buffered last-known-good settings backup
├── carplay_pairings.glp      # 0600 GLP1 CRC32-framed CarPlay/HomeKit Ed25519 keys
├── carplay_pairings.glp.bak  # Double-buffered last-known-good pairings backup
├── mesa-shader-cache.glm1    # <= 512 KiB CRC32 + mesa_build_id Mesa 24.0.9 shader archive
└── vaults/                   # 0700 owner-only directory (created atomically via DirBuilder)
    ├── bluez.vault           # 0600 atomic snapshot of /var/lib/bluetooth
    ├── bluez.vault.bak
    ├── carplay-homekit.vault # 0600 atomic snapshot of /var/lib/greenlight/carplay
    └── carplay-homekit.vault.bak
```

---

## Zero-Brick Internal Flash Guard & Mount-Boundary Enforcement

Under `StoragePolicy::RemovableOnly` (the production CMU default), `greenlight-persist` enforces strict fail-closed checks on `/proc/mounts`, `/dev/...`, `/sys/block/<base>`, and open directory descriptors before mounting or writing:

- **Explicitly forbidden devices & controllers:**
  - Block device classes: `mtd*`, `ubi*`, `ffx*`, `loop*`, `zram*`, `ram*`, eMMC `boot0`/`boot1`/`rpmb`.
  - i.MX6Q internal flash controllers (canonicalized `/sys/block/<base>`):
    - Internal eMMC: `2198000` / `usdhc3` (`MMC04G`) and `219c000` / `usdhc4`
    - Internal NAND: `00112000`, `112000.nand` (mainline Linux DT `112000.nand-controller`), `112000.gpmi`, `gpmi`
    - Internal NOR: `2008000` / `ecspi1`
    - eFuses: `21bc000` / `ocotp`
  - Volatile/pseudo filesystems: `tmpfs`, `ramfs`, `rootfs`, `devtmpfs`, `overlay`, `squashfs`, etc.
  - `CMUBOOT` boot partitions: any already-mounted or auto-mounted partition containing `cmu-boot.toml` (e.g. `sda1`) is immediately skipped / unmounted (`umount2`) and never mutated.
- **Fail-closed removable classification:**
  - `/dev/...` symlinks are canonicalized before extracting `base_block_device`.
  - Canonical `/sys/block/<base>` (`sysfs_target`) is **mandatory** — missing sysfs metadata always fails closed (`Unverified`).
  - `/dev/sd*` requires verified `sysfs_target` AND (`removable == 1` OR USB bus path `/usb`).
  - `/dev/mmcblk*` is permitted **only** when `removable == 1`, `/sys/block/<base>/device/type == "SD"` (rejects `"MMC"` eMMC), and `sysfs_target` excludes `2198000`/`usdhc3`/`219c000`/`usdhc4`.
- **Anti-traversal, anti-symlink & post-mount `st_dev` verification:**
  - `verify_removable_dir` rejects `..` (`Component::ParentDir`), walks up via `symlink_metadata` to canonicalize the deepest existing ancestor (catching dangling symlinks), rejects any symlink or sub-mount along the mount path, and verifies `stat(mp).st_dev != stat(mp/..).st_dev`.
  - Opening or mounting removable storage records the mount's `expected_st_dev`. Every write, vault operation, and `syncfs` opens the target directory with `O_DIRECTORY | O_NOFOLLOW` and re-verifies `fstat(dir_fd).st_dev == expected_st_dev` — never calling `create_dir_all` across an unmounted or hot-unplugged mountpoint.
  - Auto-mount always calls `umount2(2)` if post-mount verification, `CMUBOOT` detection, or `probe_writable` fails (zero leaked/stacked mounts).
- **Access Modes (`AccessMode`):**
  - `AccessMode::ReadWrite`: full persistence (creates `greenlight-data` if absent, probes writability with unique `O_CREAT | O_EXCL | O_NOFOLLOW` probe file).
  - `AccessMode::ReadOnly`: zero-write mode used by `status`, `restore`, and `settings show`; accepts read-only removable mounts with zero `create_dir`, zero `probe_writable`, and zero auto-mount.
  - `AccessMode::QuiesceFast`: fast ACC-OFF path used by `quiesce`; accepts only already-mounted RW removable mounts with zero auto-mount, zero `probe_writable`, and zero JSON loading.
- **Graceful In-Memory Fallback:** If no verified removable partition is available (bench CMU without SD/USB, macOS host, or `greenlight-hal-sim`), `PersistManager::open` seamlessly activates `StorageMode::InMemory`.

---

## Crash-Safe Write Protocol (`GLP1` + Double Buffering)

Every persisted file uses a human-readable header whose metadata (`schema`, `gen`, `ts`, `len`) AND exact UTF-8 JSON body are jointly protected by IEEE 802.3 CRC32:

```text
GLP1 crc32=a1b2c3d4 schema=1 gen=7 ts=1764988800 len=412
{
  "tuner": { ... },
  "display": { ... },
  "commander": { ... },
  "audio": { ... },
  "vehicle": { ... }
}
```

The CRC32 is computed over the canonical metadata prefix followed directly by the body bytes:

```text
GLP1 schema=<schema> gen=<gen> ts=<ts> len=<len>\n<UTF-8 JSON payload bytes>
```

Header parsing requires exact 8 hex digits for `crc32=`, strict unsigned digits for `schema=`/`gen=`/`ts=`/`len=`, and rejects duplicate or unknown keys.

1. **Write-side size cap enforcement:** Encoded byte length is checked against `max_bytes` **before** rotating `.bak` or touching disk, preventing self-inflicted `TooLarge` load failures on the next boot.
2. **Rotate known-good primary to `.bak`:** If the existing primary file passes `O_NOFOLLOW | O_NONBLOCK` bounded read and full `GLP1` CRC32 verification, it is atomically rotated into `.bak`.
3. **TOCTOU-free atomic commit:** Each write opens a unique staging file `.{filename}.{pid}.{seq}.tmp` with `O_CREAT | O_EXCL | O_NOFOLLOW` and explicit `mode` (`0600` for secret pairings/vaults), guarded by an RAII unlink-on-failure drop guard, then `fchmod` (failing closed on POSIX filesystem errors), `write_all`, `flush`, `fsync(tmp)`, `rename(2)`, and `fsync(dir_fd)`.
4. **Automatic semantic & integrity recovery on load:** `load_double_buffered_validated` verifies CRC32, JSON decoding, AND domain validation (`CarPlayPairingRegistry::validate`, full `VaultSnapshot` `vault_name`/`total_raw_bytes`/`content_crc32`/path-prefix checks). If primary fails any check, load transparently recovers from `.bak` (`LoadStatus::RecoveredFromBackup`); only if both fail does it fall back to sanitized defaults (`LoadStatus::FallbackToDefaults`).

### Secret Handling & Vault Hardening
- `CarPlayPairingRegistry`, `VaultFileEntry`, and `VaultSnapshot` implement redacted `Debug` (never logging `accessory_ltsk_hex` or `data_b64`) and zeroize secret buffers with volatile writes on `Drop`.
- `vaults/` and restored `runtime_dir` trees are created atomically with `DirBuilder::mode(0o700)` (no `0755 -> chmod` window), symlinked dirs/files are rejected, capture depth is capped at `16`, `read_dir` I/O errors propagate cleanly, and restored file modes are clamped to owner-only `(mode & 0o600) | 0o400`.
- `PersistManager::clear_vault(&mut self, &VaultKind)` persists an intentional empty vault snapshot when the last Bluetooth or CarPlay device is unpaired so removed pairings do not resurrect on the next boot.
- `VaultKind::validate` rejects FAT32/Windows reserved names (`con`, `prn`, `aux`, `nul`, `com1..9`, `lpt1..9`).

### Persisted Domains
- **FM/AM Tuner & Presets:** Active band, last tuned frequency (clamped to FM `87.5–108.0 MHz` / AM `530–1710 kHz`), up to 18 deduplicated presets.
- **Display, Night Trim & Auto Screen-Off (#1):** Day/night LVDS backlight (`0..=5000`), Night Trim offset (`-1000..=1000`), Auto Screen-Off (`Off`/`15s`/`30s`/`60s`/`2m`), CAN night gate (`NightOnly` vs `Always`), `wake_for_nav_guidance`, `wake_on_audio_volume`, `backlight_ramp_ms` (`100..=3000`, default `800`).
- **Commander Mapping (#2):** `HomeButtonMode` (`StockMazda` short=CarPlay `AC Home` / long=Greenlight Home vs `ShortGreenlight`), `FavoritesAction` (`ToggleCarPlayHome`, `NativeFavorites`, `ToggleScreenOff`, `BookmarkFlightRecorder`), and `long_press_ms` (`250..=1500`, default `600`).
- **Audio & Vehicle Preferences:** Media/Nav/Voice volumes, mute state, last source, and bounded `greenlight-hal::VehicleSettingKey` preferences (max 64 entries, max 64-char keys).
- **BlueZ BT Pairings & CarPlay/HomeKit Keys:** Both structured `0600` `CarPlayPairingRegistry` (max 32 controllers, duplicate `controller_id` rejected, lowercase hex normalization) AND atomic snapshot vaults (`bluez.vault`, `carplay-homekit.vault`).

---

## ACC-OFF Power-Cut Quiesce Timeline & FMVSS 111 Isolation (#4)

### Empirical Mazda Gen-1 Real-Silicon ACC-OFF Timeline (Linux 7.3.7 + Renesas VIP)
Measured on live Mazda Gen-1 bench hardware with 4 ms `DI_ACC_SENSE` (`gpio-106`) polling and UART2 millisecond timestamps relative to switched-ACC (pin `1K`) relay open (`T = 0`):

| Elapsed Time | Observed Hardware / Kernel Event | Implication |
| :--- | :--- | :--- |
| **`T + 0 ms`** | Switched ACC (pin `1K`) opens | ACC-fed center-console USB/SD hub rail begins discharging |
| **`T + 130 ms`** | `EXT4-fs (sda2/sda4): shut down requested (2)` | ACC-fed external USB/SD hub disconnects **first**; kernel deletes `/sys/block/sd*` |
| **`T + 238 ms`** | `DI_ACC_SENSE` (`gpio-106` / `GPIO4_IO10`) `0 → 1` | RC-filtered SoC ACC sense line crosses threshold (`108 ms` after ACC-fed USB hub collapse) |
| **`T + 1032 ms`** | Renesas VIP SPI `0x0044 [02, 00]` (`AccChanged { on: false }`) | VIP debounced ACC-OFF notification (`+825 ms` after `gpio-106`) |
| **`T + 3716 ms`** | Renesas VIP SPI `0x0041 [02, 00]` | Secondary VIP standby frame |

**Architectural Consequence (Two-Layer Power-Loss Protection):**
1. **Primary durability barrier (zero-race on ACC-fed USB hubs):** Because an ACC-fed center-console USB hub collapses at **`T + 130 ms`** — ahead of both RC-filtered `gpio-106` (`T + 238 ms`) and VIP `0x0044` (`T + 1032 ms`) — Live-USB burst persistence mounts briefly under `/run/greenlight/usb-fat32.lock`, commits every `GLP1` / vault write atomically (`tmp -> fsync(tmp) -> rename -> fsync(dir)` with `.bak` double-buffering), and unmounts cleanly immediately after each burst; in `mzd-boot` mode, `/dev/mmcblk0boot1` commits atomic A/B CRC32 slots directly on B+-powered internal eMMC. Even an instantaneous hard power cut leaves zero torn records.
2. **Secondary quiesce barrier (B+-powered hubs, soft `ShutdownRequested`, & Reboot-to-Stock):** On `PowerEvent::AccChanged { on: false }` / `ShutdownRequested` / Reboot-to-Stock, `gl-persist-quiesce` executes a bounded `<= 250 ms` flush + `syncfs` + `MS_REMOUNT | MS_RDONLY` sequence. If an ACC-fed hub already disconnected `/sys/block/sd*` before quiesce ran, `QuiesceFast` detects the vanished removable mount and emits a clear diagnostic warning (`removable mount /mnt/data (...) already disconnected before quiesce ... prior rw,sync commits durable`) rather than silently failing; if the mount is already read-only, `QuiesceFast` reports `storage_was_persistent=true, remounted_read_only=true` cleanly with zero writes.

### Quiesce Sequence
On `PowerEvent::AccChanged { on: false }` / `ShutdownRequested`:

1. Transition to `QuiesceState::Quiescing` (new writes are deferred to RAM only).
2. Reserve explicit headroom (`QUIESCE_SYNC_REMOUNT_HEADROOM = 60 ms`) at the tail of the `250 ms` budget so optional writes stop at `190 ms`, guaranteeing time for `syncfs` + `remount_ro` well inside the `410 ms` power-cut window.
3. Re-verify `expected_st_dev` and call `syncfs(dir_fd)` (never falls back to unbounded global `libc::sync()` on `ENOSYS`).
4. Call `mount(NULL, mount_point, NULL, MS_REMOUNT | MS_RDONLY | preserved_flags, NULL)`, preserving existing `MS_NOATIME | MS_SYNCHRONOUS | MS_NOSUID | MS_NODEV | MS_NOEXEC` flags (and preserving them again when `resume_writable()` clears `MS_RDONLY` on an ACC OFF→ON bounce).
5. Transition to `QuiesceState::ReadOnlyQuiesced` **only** if both `syncfs` and `remount_ro` succeeded; if either failed (e.g. `EBUSY`), record `QuiesceState::QuiescedPartial { filesystem_synced, remounted_read_only }` so a subsequent retry genuinely re-attempts the failed step(s).

### FMVSS 111 & 500 ms `DO_WDI` Worker-Thread Isolation
A failing or abruptly unplugged USB SD card reader can block synchronous `fsync`/`syncfs`/`mount` calls in kernel `TASK_UNINTERRUPTIBLE` state for up to 30 s. **NEVER** invoke synchronous disk quiesce directly on `greenlightd`'s main VIP/FMVSS-111 thread (which must service 500 ms `DO_WDI` watchdogs and 0 ms Reverse camera preemption).

Instead, offload persistence and ACC-OFF quiesce to a dedicated worker thread using `spawn_quiesce_mounted_only(cfg, platform, DEFAULT_ACC_OFF_QUIESCE_BUDGET)` (which runs `PersistManager::quiesce_mounted_only` on a named `gl-persist-quiesce` thread and returns a non-blocking `QuiesceTask` polled via `try_recv()` / `wait_timeout()` between VIP ticks).

### Early-Boot / Shutdown CLI Usage

```sh
# Read-only status inspection (zero writes; works on RO mounts):
greenlight-persist status [--live-usb | --boot1 /dev/mmcblk0boot1]

# Early boot restore (before bluetoothd & CarPlay start):
greenlight-persist restore [--live-usb | --boot1 /dev/mmcblk0boot1]

# Periodic or post-pairing checkpoint:
greenlight-persist sync [--live-usb | --boot1 /dev/mmcblk0boot1]

# Immediately on ACC OFF (starts timer at entry; no auto-mount, no probe, no JSON load):
greenlight-persist quiesce --budget-ms 250
```
