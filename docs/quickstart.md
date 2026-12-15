# Quickstart & Boot Options

Greenlight OS runs as a **Layer-2 infotainment Guest** packaged onto **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** for 2014+ Mazda Connect Gen-1 CMUs (`74.00.324A+` zero-serial `jci-autoupdate` or pre-`59.00.502` `tweaks.sh`). There is **no** 4-partition SD OS install — your center-console SD slot stays free for optional offline `.glmap` maps or USB/SD music.

> **Flashing, Bootstrapping & Image Packing:** Live-USB bootstrap hooks, `mzd-boot` Split-TOOB installers, and `mzd-pack` CLI instructions live in **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)**. To build and pack this Guest from source, see [`docs/developing.md`](developing.md).

---

## Mode A — Live USB ("Live CD", Zero Internal Flash Writes)

Best for trying Greenlight OS risk-free. Pull the USB drive at any time to boot 100% factory Mazda Connect.

1. **Pack a 1-partition FAT32 Live USB** using `mzd-pack` from [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) with this repo's [`mzd-guest.toml`](../mzd-guest.toml) and [`mzd-kit.lock`](../mzd-kit.lock) (and install `mzd-kit`'s reversible one-time USB bootstrap hook on Stock Mazda Connect if not already installed).
2. **Plug in & drive:**
   Insert the Live USB with ignition **ACC ON**. Guest UI preferences (`$MZD_GUEST_DIR`), Bluetooth/CarPlay vaults, and the Mesa `24.0.9` shader cache persist automatically via `mzd-persist` in coalesced atomic bursts under `<USB>/greenlight-data/`.
3. **Instant Return to Stock:** Unplug the USB drive to boot 100% factory Mazda Connect on the next power cycle.

---

## Mode B — `mzd-boot` (Zero-SD Direct Fast Boot + Fast USB Dev Override)

Powered by **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** (`mzd-boot` Split-TOOB fast-boot):

- **Direct Internal Boot:** Fast cold boot with zero USB drive and zero SD card.
- **Zero-SD Persistence:** Raw A/B atomic persistence (`mzd-persist`) on unused `/dev/mmcblk0boot1`, protected by `mzd-kit`'s kernel hard-RO guard (`mmcblk0` user area & `boot0` read-only; SPI-NOR, raw NAND, and eFuses disabled).
- **Fast USB Live-CD Dev Override:** Plug a FAT32 Live-CD USB stick into a `mzd-boot` unit to boot a dev build with zero internal flash writes; unplug to return immediately to your known-good internal boot.

---

## Boot Options & Factory Recovery

You are **never** trapped in Greenlight — every recovery path works without a laptop or serial cable:

| Action | Where | What Happens |
|---|---|---|
| **Boot Options (`mzd-boot`)** | `Settings → System → Boot Options…` *(installed mode)* | Available while **stationary** (`0 km/h`, Reverse off, ACC ON). Emits `HalCommand::EnterBootMenu` (`0x0169`) and hands off straight into standalone `mzd-boot`'s interactive menu — offering **Stock Mazda Connect** (one-shot), **Restore Factory** (`>= 11.8 V`, with live Renesas VIP watchdog feeding), and **USB Boot** with zero double-confirm inside Greenlight (`Cancel` returns straight back to Greenlight). |
| **Return to Mazda Connect** | `Settings → System → Return to Mazda Connect` *(Live-USB Try mode)* | Confirms `"Mazda Connect?"` and restarts cleanly back into unmodified Stock Mazda Connect (`HalCommand::RebootStock`). |
| **Uninstall Live USB Hook** | See [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) | Drop `mzd-kit`'s uninstall trigger file on a FAT32 USB root and plug into Stock Mazda Connect (ACC ON) for ~10 seconds to restore factory `/jci/scripts/stage_1.sh`. |

---

## Quick FAQ

| Question | Answer |
|---|---|
| **I shifted into Reverse right after starting the car.** | FMVSS 111 always wins (`0 ms`). `mzd-kit` defers Live-USB boot cleanly while reversing and enforces crash-proof Layer-1 DRM Reverse failover even if the Guest is still starting. |
| **`Boot Options…` says `Park Required` (or `Restore Factory` inside `mzd-boot` says `Low Battery`).** | Entering `Boot Options…` requires stationary (`0 km/h`, Reverse off, ACC ON) via Renesas VIP telemetry. Flash-writing options inside standalone `mzd-boot` additionally require `>= 11.8 V` (booting Stock Mazda Connect stays unlocked). |
| **What happens to my factory Mazda Nav SD card?** | Store it in the glovebox while running Greenlight, or swap it back in anytime you use Stock Mazda Connect. |
| **Do I need an SD card in `mzd-boot` mode?** | No — settings, pairings, and Mesa shaders persist via `mzd-persist` on `mmcblk0boot1`. The SD slot is optional for offline `.glmap` maps or media. |
| **How do I pair a phone?** | Open `Settings → Phone` (or Down-Bump on Home Stop 0 → `Pair Phone`). |
