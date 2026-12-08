# Quickstart & 1-Tap Uninstall

Greenlight OS supports **two modes** on 2014+ Mazda Connect Gen-1 CMUs (`74.00.324A+` zero-serial `jci-autoupdate` or pre-`59.00.502` `tweaks.sh`). There is **no** 4-partition SD OS install — your center-console SD slot stays free for optional offline `.glmap` maps or music.

---

## Mode A — Live USB ("Live CD", Zero Internal Flash Writes)

Best for trying Greenlight OS risk-free. Pull the USB drive at any time to boot 100% factory Mazda Connect.

1. **One-time reversible USB bootstrap hook:**
   ```bash
   ./scripts/bootstrap/build-usb-bootstrapper.sh --out-dir /Volumes/USB_STICK
   ```
   Wait for Stock Mazda Connect to finish booting with ignition **ACC ON**, plug the USB drive into a center-console port for ~15 seconds until the install notification finishes (confirm `status=ok` in `greenlight-bootstrap-install.log`), then unplug and reboot.
   - Co-resident with Open Connect (defers cleanly if another hook already dispatches `greenlight-boot`).
   - Includes a **SHA-256 self-updating bootstrap hook** and automatic **post-Reverse deferred boot retry** (`exit 13` while reversing retries automatically once you shift out of Reverse).
2. **Stage your 1-partition FAT32 Live USB:**
   Format any USB flash drive as a single **FAT32** partition and copy `/greenlight-boot`, `/cmu-boot.toml`, and `/boot/` payloads from your build ([`docs/developing.md`](developing.md)).
3. **Plug in & drive:**
   Insert the Live USB with ignition **ACC ON**. Settings, Bluetooth/CarPlay vaults, and the Mesa `24.0.9` shader cache persist automatically in coalesced bursts under `<USB>/greenlight-data/` (`flock`-serialized and unmounted between writes).

---

## Mode B — `mzd-boot` (Zero-SD Direct Fast Boot + Fast USB Dev Override)

Powered by **[`aeharding/mzd-boot`](https://github.com/aeharding/mzd-boot)** + Greenlight's Split-TOOB fast-boot image (`--fastboot-emmc-boot1`):

- **Direct Internal Boot:** **1.67 s** kernel / **3.36 s** IBC-to-glass cold boot with zero USB drive and zero SD card.
- **Zero-SD Persistence:** Raw A/B atomic persistence (`GLC1`/`GLB1`/`GLM1`) on unused `/dev/mmcblk0boot1` (`60 ms` restore before USB/SD enumeration), protected by a 3-layer kernel hard-RO guard (`mmcblk0` user area & `boot0` un-bypassably read-only, `rpmb` hidden, `MMC_IOC_CMD` blocked; SPI-NOR, raw NAND, and eFuses permanently disabled).
- **Zero Proprietary Blobs in Git:** The 6-layer fail-closed installer (`scripts/usb-key/build-usb-key.sh`) verifies the SPI-NOR bootloader allowlist (`mtd0`/`mtd2`/`mtd3`), backs up and embeds your own unit's Stock `3.0.35` (`0..7,783`) on-device, and commits Sector 0 atomically only after full SHA-256 readback.
- **Fast USB Live-CD Dev Override (`12.45 s` IBC-to-glass):** Plug a FAT32 Live-CD USB stick into a `mzd-boot` unit to boot a test image `>3×` faster than Stock `jci-autoupdate` (`1.54 s` post-kexec to glass, zero internal flash writes). Unplug the USB stick to return immediately to internal boot (`+3.59 s`).

---

## 1-Tap Reboot to Stock & `2.0 s` Hold to Uninstall

You are **never** trapped in Greenlight OS — every recovery path works without a laptop or serial cable:

| Action | Where | What Happens |
|---|---|---|
| **One-Shot Stock Boot** | `Settings → System → Reboot to Stock Mazda` *(or `mzd-boot reboot-stock`)* | Reboots straight into unmodified Stock Mazda Connect for one drive. Next ignition returns to Greenlight automatically. |
| **Permanent Uninstall (`mzd-boot`)** | `Settings → System → Uninstall Greenlight` | Available while **stationary** (`0 km/h`, Reverse off, ACC ON) with battery **`>= 11.8 V`**. Confirm, then **hold Commander or touch continuously for `2.0 s`**. The zero-blob PID-1 helper feeds the Renesas VIP watchdog live and restores byte-exact factory Mazda Connect with **no USB or SD card required**. |
| **Uninstall Live USB Hook** | Drop an empty `UNINSTALL_GREENLIGHT_BOOTSTRAP` file on a FAT32 USB root *(or `--uninstall-mode`)* | Plug into Stock Mazda Connect (ACC ON) for ~10 seconds to restore the byte-identical factory `/jci/scripts/stage_1.sh`. |

---

## Quick FAQ

| Question | Answer |
|---|---|
| **I shifted into Reverse right after starting the car.** | FMVSS 111 always wins (`0 ms`). Live USB defers safely (`exit 13`) and automatically retries booting Greenlight once you leave Reverse. |
| **`Uninstall Greenlight` says `Low Battery` or `Park Required`.** | Safety interlocks require stationary (`0 km/h`, Reverse off, ACC ON) and `>= 11.8 V` via Renesas VIP ATOD before any flash write. Start the engine or connect a battery tender (`Reboot to Stock Mazda` stays unlocked). |
| **What happens to my factory Mazda Nav SD card?** | Store it in the glovebox while running Greenlight, or swap it back in anytime you use Stock Mazda Connect. |
| **Do I need an SD card in `mzd-boot` mode?** | No — settings, pairings, and Mesa shaders persist on `mmcblk0boot1`. The SD slot is optional for offline `.glmap` maps or media. |
| **How do I pair a phone?** | Open `Settings → Phone` (direct BlueZ D-Bus pairing, multi-phone switching, zero `bluetoothctl`). |
