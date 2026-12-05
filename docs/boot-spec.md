# Generic CMU SD-Card Chainload Boot Specification (`greenlight-boot` v1)

## Goal

Decouple **how an alternative OS boots on a Mazda Connect CMU** from **Greenlight OS itself**.

Any bootloader hook (such as an optional module in **Open Connect**, or a future minimal standalone USB bootstrapper) that implements this specification can cleanly, safely chainload **Greenlight OS**, **PostmarketOS**, **Yocto**, or any custom mainline Linux kernel straight from a standard FAT32/ext4 SD card — with **zero flash writes and zero brick risk**.

---

## SD Card Partition Layout

The Mazda CMU's SD card slot sits behind the USB 2.0 hub (`usbh1`, `0424:4040`).

| Partition | Filesystem | Mount / Role |
|---|---|---|
| `p1` (Boot, 128–256 MiB) | `FAT32` (label `CMUBOOT`) | Holds `cmu-boot.toml`, kernel image (`zImage`), DTB, initramfs, and signed/hashed kexec payload. Easily editable on macOS/Windows/Linux! |
| `p2` (System A, 1 GiB) | `ext4` or `squashfs` (RO) | Atomic A/B OS image slot A (verified read-only) |
| `p3` (System B, 1 GiB) | `ext4` or `squashfs` (RO) | Atomic A/B OS image slot B (for rollback-safe OTA updates) |
| `p4` (Data, remainder) | `ext4` (`noatime,sync`) | User config, CarPlay/AA pairing keys, logs |

---

## Boot Descriptor (`/cmu-boot.toml` on Partition 1)

```toml
schema = 1
name = "Greenlight OS 0.1.0"
board = "mazda-gen1-imx6q"

# Files relative to the boot partition root
kexec_module = "boot/oc_kexec.ko"
kernel = "boot/zImage-7.3.7-greenlight"
dtb = "boot/imx6q-mazda-cmu.dtb"
initramfs = "boot/initramfs.cpio.gz"

# Optional kernel cmdline override
cmdline = "console=ttymxc1,115200 quiet loglevel=4 root=/dev/sda2 ro"

# Integrity (required — chainloader refuses to boot on SHA-256 mismatch)
[sha256]
kexec_module = "..."
kernel = "..."
dtb = "..."
initramfs = "..."

# Safety policy
[safety]
# If set, chainloader decrements boot_attempts before kexec; OS clears on healthy boot.
# When boot_attempts reaches 0, chainloader skips kexec and boots stock Mazda Connect!
max_unsettled_boots = 2
# Defer kexec if Reverse gear GPIO is asserted at handoff time (FMVSS 111 protection)
defer_on_reverse = true
# Escape hatch: holding Back button during early boot skips chainload -> stock Mazda
escape_hatch = "hold-back"
```

---

## Chainloader Contract (Zero-Brick Guarantees)

Before calling `SYS_init_module(oc_kexec.ko)`, the chainloader MUST:
1. **Verify integrity:** Check SHA-256 of every listed payload file; on any error, silently fall through to normal stock Mazda Connect boot.
2. **Check safety interlocks:**
   - If `max_unsettled_boots` counter is exhausted (previous boot crashed before signaling healthy settle), fall through to stock Mazda Connect.
   - Decrement and `fsync` the attempt counter *before* `init_module` so a bad kernel can **never** bootloop.
   - If `defer_on_reverse = true` and the hardware `Reverse` GPIO is asserted, defer or fall through so backup camera availability is never interrupted.
3. **Clean storage quiesce:** `sync()` and remount `/tmp/mnt/data_persist` read-only (`MS_REMOUNT | MS_RDONLY`) before jumping into the new kernel.
4. **Pull-to-Stock Guarantee:** Removing the SD card leaves the CMU 100% stock with zero residual effect.

---

## Handoff State Guaranteed to the Target Kernel

The ARMv7 soft-kexec trampoline (`oc_kexec.ko`) guarantees the incoming mainline kernel receives:
- CPU0 in `SVC` mode, IRQs/FIQs masked, MMU/L1/PL310 L2 caches flushed & disabled, CPU1 held in hardware reset (`SRC_SCR` bit 22 cleared so mainline SMP brings CPU1 up cleanly).
- UART2 (`0x021e8000`) stale interrupts cleared (`UCR1=0x0001`, `UCR4=0`, `USR1/USR2` W1C cleared).
- Live IPUv3 + LDB LVDS `800×480×32` scanout active at physical `0x18000000` (`PLL5_VIDEO` running at 60 Hz) for flicker-free splash handoff until `imx-drm` takes over.
- `r0 = 0`, `r1 = 0xffffffff`, `r2 = 0` (DTB appended to `zImage` via `CONFIG_ARM_APPENDED_DTB=y`, `CONFIG_ARM_ATAG_DTB_COMPAT=n`).
