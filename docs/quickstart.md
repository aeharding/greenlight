# Quickstart & 1-Tap Restore Factory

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

## 1-Tap Reboot to Stock & Restore Factory

You are **never** trapped in Greenlight — every recovery path works without a laptop or serial cable:

| Action | Where | What Happens |
|---|---|---|
| **One-Shot Stock Boot** | `Settings → System → Reboot to Stock Mazda` | Signals `mzdd` to boot unmodified Stock Mazda Connect for one drive. Next ignition returns to Greenlight automatically. |
| **Restore Factory (`mzd-boot`)** | `Settings → System → Restore Factory` | Available while **stationary** (`0 km/h`, Reverse off, ACC ON) with battery **`>= 11.8 V`**. Hands off directly to standalone `mzd-boot`'s `Restore Factory?` confirmation screen (zero double-confirm; `Cancel` returns straight back to Greenlight). `mzd-boot` feeds the Renesas VIP watchdog live and restores byte-exact factory Mazda Connect. |
| **Uninstall Live USB Hook** | See [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) | Drop `mzd-kit`'s uninstall trigger file on a FAT32 USB root and plug into Stock Mazda Connect (ACC ON) for ~10 seconds to restore factory `/jci/scripts/stage_1.sh`. |

---

## Quick FAQ

| Question | Answer |
|---|---|
| **I shifted into Reverse right after starting the car.** | FMVSS 111 always wins (`0 ms`). `mzd-kit` defers Live-USB boot cleanly while reversing and enforces crash-proof Layer-1 DRM Reverse failover even if the Guest is still starting. |
| **`Restore Factory` says `Low Battery` or `Park Required`.** | Safety interlocks require stationary (`0 km/h`, Reverse off, ACC ON) and `>= 11.8 V` via Renesas VIP ATOD before handing off to standalone `mzd-boot`. Start the engine or connect a battery tender (`Reboot to Stock Mazda` stays unlocked). |
| **What happens to my factory Mazda Nav SD card?** | Store it in the glovebox while running Greenlight, or swap it back in anytime you use Stock Mazda Connect. |
| **Do I need an SD card in `mzd-boot` mode?** | No — settings, pairings, and Mesa shaders persist via `mzd-persist` on `mmcblk0boot1`. The SD slot is optional for offline `.glmap` maps or media. |
| **How do I pair a phone?** | Open `Settings → Phone` (or Down-Bump on Home Stop 0 → `Pair Phone`). |
