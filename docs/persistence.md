# Removable SD/USB Persistent State Store (`greenlight-persist`, Issue #14)

## Goal

Enable true self-contained in-car driving across power cycles with **zero writes to internal CMU flash** (NOR, NAND, internal eMMC, or eFuses). Pulling the SD card / USB drive always restores 100% factory Mazda Connect.

---

## Storage Layout (`p4` Data Partition)

Per `docs/boot-spec.md`, persistent runtime data lives on **partition 4 (`ext4`, `noatime,sync`)** of the removable SD card behind `usbh1` (`/dev/sda4`, mounted at `/mnt/data/greenlight-data`) — or on a verified removable USB drive (`/mnt/usb/greenlight-data`):

```text
/mnt/data/greenlight-data/
├── settings.glp              # GLP1 CRC32-framed UserSettings (schema v1)
├── settings.glp.bak          # Double-buffered last-known-good settings backup
├── carplay_pairings.glp      # 0600 GLP1 CRC32-framed CarPlay/HomeKit Ed25519 keys
├── carplay_pairings.glp.bak  # Double-buffered last-known-good pairings backup
└── vaults/
    ├── bluez.vault           # 0600 atomic snapshot of /var/lib/bluetooth
    ├── bluez.vault.bak
    ├── carplay-homekit.vault # 0600 atomic snapshot of /var/lib/greenlight/carplay
    └── carplay-homekit.vault.bak
```

---

## Zero-Brick Internal Flash Guard

Under `StoragePolicy::RemovableOnly` (the production CMU default), `greenlight-persist` inspects `/proc/mounts` and `/sys/block/<base>` before mounting or writing:

- **Explicitly forbidden:** `mtd*`, `ubi*`, `ffx*`, eMMC `boot0`/`boot1`/`rpmb`, any `mmcblk*` behind `2198000` / `usdhc3` (internal `MMC04G` eMMC), any controller path referencing `gpmi`/`00112000`, `ecspi1`/`2008000`, or `ocotp`/`21bc000`, and volatile filesystems (`tmpfs`, `ramfs`, `rootfs`, `overlay`, `squashfs`).
- **Allowed:** Verified removable USB mass-storage devices (`/dev/sd*` on `/usb` or `removable=1`) and external removable SD slots (`mmcblk*` with `removable=1` outside `usdhc3`).
- **Graceful In-Memory Fallback:** If no verified writable removable partition is mounted (e.g., bench CMU without SD/USB, macOS laptop, or `greenlight-hal-sim`), `PersistManager::open` seamlessly activates `StorageMode::InMemory` so every API continues working in RAM with zero errors.

---

## Crash-Safe Write Protocol (`GLP1` + Double Buffering)

Every persisted file uses a human-readable header + IEEE 802.3 CRC32 over the exact UTF-8 JSON body:

```text
GLP1 crc32=a1b2c3d4 schema=1 gen=7 ts=1764988800
{
  "tuner": { ... },
  "display": { ... },
  "commander": { ... },
  "audio": { ... },
  "vehicle": { ... }
}
```

1. **Rotate known-good primary to `.bak`:** If the existing primary file passes CRC32 verification, it is atomically rotated (`tmp` → `fsync` → `rename` → `fsync(dir)`) into `.bak`.
2. **Atomic commit of new generation:** The new framed file is written to `.tmp`, `fsync`'d, `rename(2)`'d over primary, and the parent directory is `fsync`'d.
3. **Automatic recovery on load:** If primary is missing or fails CRC32/JSON validation (e.g. abrupt power cut mid-FTL flush), load transparently recovers from `.bak` (`LoadStatus::RecoveredFromBackup`). If both are corrupt, load falls back to sanitized defaults (`LoadStatus::FallbackToDefaults`) — never panicking or blocking boot.

### Persisted Domains
- **FM/AM Tuner & Presets:** Active band, last tuned frequency (clamped to FM `87.5–108.0 MHz` / AM `530–1710 kHz`), up to 18 deduplicated presets.
- **Display, Night Trim & Auto Screen-Off (#1):** Day/night LVDS backlight (`0..=5000`), Night Trim offset (`-1000..=1000`), Auto Screen-Off (`Off`/`15s`/`30s`/`60s`/`2m`), CAN night gate (`NightOnly` vs `Always`), `wake_for_nav_guidance`, `wake_on_audio_volume`, `backlight_ramp_ms` (`100..=3000`, default `800`).
- **Commander Mapping (#2):** `HomeButtonMode` (`StockMazda` short=CarPlay `AC Home` / long=Greenlight Home vs `ShortGreenlight`), `FavoritesAction` (`ToggleCarPlayHome`, `NativeFavorites`, `ToggleScreenOff`, `BookmarkFlightRecorder`), and `long_press_ms` (`250..=1500`, default `600`).
- **Audio & Vehicle Preferences:** Media/Nav/Voice volumes, mute state, last source, and `greenlight-hal::VehicleSettingKey` values.
- **BlueZ BT Pairings & CarPlay/HomeKit Keys:** Both structured `0600` `CarPlayPairingRegistry` (accessory Ed25519 keys + paired controllers) AND atomic snapshot vaults (`bluez.vault`, `carplay-homekit.vault`) that preserve `0600`/`0700` POSIX permissions even on FAT32 USB drives and skip writes completely when unchanged.

---

## 0.41 s ACC-OFF Power-Cut Quiesce Timeline (#4)

On Mazda Gen-1, switched ACC pin `1K` drops external USB hub / SD card power **0.41 s (410 ms)** after ACC OFF while the i.MX6 remains awake under VIP power hold.

On `PowerEvent::AccChanged { on: false }` / `ShutdownRequested`, call `PersistManager::quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET)` (`250 ms` budget, leaving `160 ms` margin before rail collapse):

1. Switch to `QuiesceState::Quiescing` (new writes are deferred to RAM only).
2. Within budget: flush any deferred dirty settings/pairings and sync changed BlueZ/CarPlay vaults.
3. Call `syncfs(data_dir)` to flush only the removable data filesystem page cache.
4. Call `mount(NULL, mount_point, NULL, MS_REMOUNT | MS_RDONLY, NULL)` to close the ext4 journal / mark FAT32 clean **before** power drops.
5. Switch to `QuiesceState::ReadOnlyQuiesced` (call `resume_writable()` if ACC turns back ON before VIP sleep).

### Early-Boot / Shutdown CLI Usage

```sh
# Early boot (before bluetoothd & CarPlay start):
greenlight-persist restore

# Periodic or post-pairing checkpoint:
greenlight-persist sync

# Immediately on ACC OFF (completes well inside the 410 ms USB/SD power-drop window):
greenlight-persist quiesce --budget-ms 250
```
