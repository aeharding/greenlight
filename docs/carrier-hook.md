# Minimal Reversible Stock Mazda Connect Carrier Hook & `greenlight-bootstrap`

This document describes the **minimal, one-time, 100% reversible carrier hook** referenced in `docs/in-car-install.md §0` and `docs/boot-spec.md`.

> **Recommended First-Party Entry Point (`#32`):** For new installs, use the standalone first-party **`scripts/bootstrap/`** suite (`greenlight-bootstrap.sh`, `build-usb-bootstrapper.sh`, and `serial-install.sh`), which adds automatic **side-by-side Open Connect co-residency detection**, non-destructive uninstall (preserving Open Connect / Mazda AIO edits), `/tmp/mnt/data_persist` RW fall-through recovery, and guided pre-`59.00.502` USB + `v70`/`v74` serial flows. The lower-level `scripts/carrier-hook/` scripts remain supported and can be migrated cleanly via `greenlight-bootstrap.sh install --upgrade-legacy`.

---

## Why a One-Time Carrier Hook Is Required

Stock Mazda Connect Gen-1 firmware (especially **v70 / v74**, where factory USB autorun is locked) does not automatically execute binaries from the removable SD card slot. Installing a 3-line hook once via **Open Connect** or a one-time serial console session lets stock Linux 3.0.35 hand off cleanly to `/tmp/mnt/cmuboot/greenlight-boot` whenever a Greenlight SD card is inserted — while leaving **100% of Greenlight OS, settings, updates, and rollbacks strictly on the removable SD card**.

- **Zero runtime internal flash writes:** After the one-time hook install, Greenlight OS never touches internal NOR, NAND, eMMC (`usdhc3`), or OCOTP eFuses (all four are hardware-disabled in both DTS and Kconfig).
- **Zero OEM binary edits:** Does **not** modify `sm.conf`, `sm_WCP.conf`, `jci-fw.sh`, or any JCI binary. It hooks only `/jci/scripts/stage_1.sh` (an empty stock shell script invoked early by Service Manager with zero service dependencies and exit permitted on v70/v74).
- **Pull-SD-to-Stock:** Ejecting the Greenlight SD card (and optionally reinserting your factory Mazda Nav SD card) immediately boots 100% stock Mazda Connect.
- **One-command factory uninstall:** Running `uninstall-carrier-hook.sh` restores the exact byte-identical original `/jci/scripts/stage_1.sh` backup and removes the hook script.

---

## Files

| File | Purpose |
|---|---|
| `scripts/carrier-hook/greenlight-carrier-hook.sh` | Early-boot POSIX `sh` stub copied to `/jci/scripts/greenlight-carrier-hook.sh`. Probes removable `CMUBOOT` SD partition and invokes `greenlight-boot boot --boot-dir <CMUBOOT>`. Falls straight through to stock Mazda Connect (`exit 0`) if SD is absent or `greenlight-boot` exits `10..15`. |
| `scripts/carrier-hook/install-carrier-hook.sh` | One-time reversible installer. Saves `/jci/scripts/stage_1.sh.greenlight-orig`, syntax-checks (`sh -n`) before atomic rename, and remounts `/` read-only. |
| `scripts/carrier-hook/uninstall-carrier-hook.sh` | Clean uninstaller. Restores `/jci/scripts/stage_1.sh` from `.greenlight-orig`, removes `greenlight-carrier-hook.sh`, and remounts `/` read-only. |

---

## One-Time Installation (via Open Connect or Serial Console)

1. Copy the `scripts/carrier-hook/` directory onto a temporary USB drive (or over SSH via Open Connect) to `/tmp/carrier-hook/` on stock Mazda Connect.
2. Run the reversible installer once:
   ```sh
   sh /tmp/carrier-hook/install-carrier-hook.sh
   ```
3. Verify the root filesystem returned to read-only and the backup exists:
   ```sh
   ls -la /jci/scripts/stage_1.sh /jci/scripts/stage_1.sh.greenlight-orig /jci/scripts/greenlight-carrier-hook.sh
   mount | grep ' / '
   ```
4. Turn ignition **OFF**, swap in your Greenlight SD card (packed with `scripts/pack-sd-card.sh --rootfs-a ...`), and turn ignition **ACC ON**.

---

## Automatic Boot Settle & Fail-Closed Rollback

1. Stock `stage_1.sh` runs `greenlight-carrier-hook.sh` → `greenlight-boot boot --boot-dir /tmp/mnt/cmuboot`.
2. `greenlight-boot` checks all 4 safety interlocks:
   - **FMVSS 111 Reverse check (3×):** Aborts (`exit 13`) immediately if Reverse is engaged or unreadable — never delays the factory backup camera.
   - **Escape hatch (`hold-back`):** Aborts (`exit 14`) without burning an attempt if `/tmp/greenlight-escape-hatch` or Commander Back evdev is held. *(Note: during early `stage_1.sh` execution before `vim_app` spawns a Linux uinput device, Pull-SD-to-Stock is the unconditional hardware escape hatch.)*
   - **SHA-256 payload verification:** Verifies `oc_kexec_jump*.ko`, `zImage`, `dtb`, and `initramfs` against `cmu-boot.toml`.
   - **Anti-bootloop budget (`max_unsettled_boots = 2`):** Atomically decrements `remaining_attempts` and `fsync`s `cmu-boot.state` before `SYS_init_module`.
3. Inside mainline Linux 7, `greenlightd` publishes `/run/greenlight/healthy` **only** after verifying:
   - DRM/KMS scanout has physically painted and flipped its first frame, **AND**
   - Renesas VIP SPI has received live ACKs (`vip_acks > 0`), **AND**
   - External hardware watchdog (`DO_WDI`) is actively kicking (`wdi_kicks > 0`).
4. `/etc/greenlight/init/settle-boot.sh` detects `/run/greenlight/healthy`, briefly mounts `CMUBOOT` (`p1`) RW, runs `greenlight-boot settle --boot-dir /mnt/cmuboot`, calls `sync`, and immediately remounts RO / unmounts `CMUBOOT`.
5. If a bad image fails to become healthy twice in a row, boot 3 sees `remaining_attempts = 0` (`exit 12`) and `greenlight-carrier-hook.sh` falls cleanly back into factory Mazda Connect automatically!

---

## Clean Uninstall (Restore 100% Factory Stock)

If you ever sell the vehicle or want a completely untouched stock software image:

```sh
sh /tmp/carrier-hook/uninstall-carrier-hook.sh
```

This atomically restores `/jci/scripts/stage_1.sh` from `/jci/scripts/stage_1.sh.greenlight-orig`, deletes `/jci/scripts/greenlight-carrier-hook.sh`, syncs, and remounts `/` read-only.
