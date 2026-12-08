# Generic CMU Live-USB Chainload Boot Specification (`greenlight-boot` v1)

## Goal

Decouple **how an alternative OS boots on a Mazda Connect CMU** from **Greenlight OS itself**.

Any bootloader hook (such as `scripts/bootstrap/` or an optional module in **Open Connect**) that implements this specification can cleanly, safely chainload **Greenlight OS**, **PostmarketOS**, **Yocto**, or any custom mainline Linux kernel straight from a plain 1-partition FAT32 Live USB stick — with **zero flash writes and zero brick risk**.

---

## Live USB Partition Layout

Greenlight OS supports **two clean boot modes**:
1. **Plain 1-partition FAT32 Live USB** (works in any Mazda center-console USB port behind `usbh1`):
   - Single standard `FAT32` partition (optionally labeled `CMUBOOT`, or unlabeled — discovered automatically via `cmu-boot.toml` + `greenlight-boot`).
   - Holds `cmu-boot.toml`, `cmu-boot.state`, static ARMv7 `greenlight-boot`, `boot/{oc_kexec_jump*.ko, zImage*, *.dtb}`, `greenlight-vault.bin` (`<8 KiB` Stage-1 RAM handoff cache), and `greenlight-data/` (on-demand atomic persistence + `mesa-shader-cache.glm1` via `greenlight-persist` under `/run/greenlight/usb-fat32.lock`).
   - Mode A Stock bootstrap hook (`scripts/bootstrap/`) includes **SHA-256 self-updating hook refresh** and automatic **post-Reverse deferred boot retry** when `greenlight-boot` defers with exit code `13`.
   - Completely RAM-resident single-stage initramfs — **no** 4-partition SD OS install (`GL_SYS_A`/`GL_SYS_B`/`GL_DATA`) required.
2. **[`aeharding/mzd-boot`](https://github.com/aeharding/mzd-boot) (Split-TOOB Fast-Boot + Fast USB Live-CD Dev Override):**
   - Direct IBC boot (`1.67 s` kernel / `3.36 s` IBC-to-glass) with `/dev/mmcblk0boot1` raw A/B persistence (`--fastboot-emmc-boot1`, 3-layer kernel hard-RO eMMC guard; SPI-NOR/GPMI/eFuses permanently disabled).
   - **Fast USB Live-CD Dev Override (`12.45 s` IBC-to-glass):** When staged with `--mzd-boot-bin`, inserting a FAT32 Live USB (`/dev/sda1`) kexecs straight into the USB payload (`1.54 s` post-kexec to glass, `mzd_boot.live_usb=1`, zero internal flash writes, zero kexec loop); unplugging USB returns immediately to internal boot (`+3.59 s`).

---

## Boot Descriptor (`/cmu-boot.toml` on Partition 1)

```toml
schema = 1
name = "Greenlight OS 2.0.0"
board = "mazda-gen1-imx6q"
# Optional: "staged" (recommended — ~5.1 KiB oc_kexec_jump.ko + DDR3 0x38000000 stager, up to 64 MiB)
# or "embedded" (legacy monolithic .incbin oc_kexec.ko, bounded by stock 3.0.35's 11.86 MiB MODULES_VADDR ceiling)
kexec_mode = "staged"

# Files relative to the boot partition root
kexec_module = "boot/oc_kexec_jump-hw11.ko"
kernel = "boot/zImage-7.3.7-greenlight"
dtb = "boot/imx6q-mazda-cmu.dtb"
initramfs = "boot/initramfs.cpio.gz"

# Optional kernel cmdline override
cmdline = "console=ttymxc1,115200 quiet loglevel=3 clk_ignore_unused rdinit=/init"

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
4. **Pull-USB-to-Stock Guarantee:** Unplugging the Live USB leaves the CMU 100% stock with zero residual effect.

---

## Handoff State Guaranteed to the Target Kernel

The ARMv7 soft-kexec trampoline (`oc_kexec_jump.ko` in `kexec_mode = "staged"`, or legacy `oc_kexec.ko` in `kexec_mode = "embedded"`) guarantees the incoming mainline kernel receives:
- CPU0 in `SVC` mode, IRQs/FIQs masked, MMU/L1/PL310 L2 caches flushed & disabled, CPU1 held in hardware reset (`SRC_SCR` bit 22 cleared so mainline SMP brings CPU1 up cleanly).
- UART2 (`0x021e8000`) stale interrupts cleared (`UCR1=0x0001`, `UCR4=0`, `USR1/USR2` W1C cleared).
- Live IPUv3 + LDB LVDS `800×480×32` scanout active at physical `0x18000000` (`PLL5_VIDEO` running at 60 Hz) for flicker-free splash handoff until `imx-drm` takes over.
- `r0 = 0`, `r1 = 0xffffffff`, `r2 = 0` (DTB appended to `zImage` via `CONFIG_ARM_APPENDED_DTB=y`, `CONFIG_ARM_ATAG_DTB_COMPAT=n`).

### Decoupled DDR3 Staging ABI (`kexec_mode = "staged"`, Issue #18)

Stock Mazda Connect ARMv7 Linux 3.0.35 reserves only `16 MiB` for `MODULES_VADDR..MODULES_END` (`0x7f000000..0x80000000`), of which stock modules consume `4.14 MiB` — imposing an exact **`11.86 MiB` (`12,435,456 B`)** hard ceiling on any monolithic `.ko`.

In `kexec_mode = "staged"`, `greenlight-boot` bypasses this ceiling forever (raising payload capacity to **64 MiB**) and achieves true decoupled `kernel` + `dtb` loading:
1. After manifest/SHA-256 verification, anti-bootloop decrement+`fsync`, and storage quiesce, `greenlight-boot` maps physical `[0x37ff0000, 0x38000000 + pay_aligned)` inside stock Linux 3.0.35's `256 MiB` Vivante `galcore` carveout (`0x30000000..0x3fffffff` — outside Linux System RAM).
2. `hdr[0]` at `0x37ff1000` is zeroed first; `zImage || dtb` (32-byte zero-padded; stripping any stale embedded DTB so `cmu-boot.toml`'s `dtb` is always authoritative) is streamed into `0x38000000` in 64 KiB chunks.
3. `greenlight-boot` reads every word back straight from DDR3, verifying ARM `zImage` magic (`0x016f2818` at `+0x24`), word-wise FNV-1a checksum (`init=2166136261`, `prime=16777619`), and SHA-256 before publishing the 16-byte handoff header at `0x37ff1000`:
   - `hdr[0]` (`+0x00`): `0x474c4b58` (`"GLKX"`, written last after `SeqCst` barrier; cleared to `0` on any late Reverse abort or failed `SYS_init_module`)
   - `hdr[1]` (`+0x04`): exact `zImage || dtb` byte length (`4096..=67108864`)
   - `hdr[2]` (`+0x08`): 32-bit word-wise FNV-1a checksum over `pay_aligned / 4` words
   - `hdr[3]` (`+0x0c`): `0x016f2818` (ARM `zImage` magic)
4. `greenlight-boot` frees its temporary staging buffers, performs a final FMVSS 111 Reverse check, pauses & drains active userspace PU-domain clients (`/dev/galcore*`, `/dev/mxc_vpu*` via `SIGSTOP` + thread-stop confirmation + 150 ms AXI pipeline drain, with `SIGCONT` rollback on error so GC2000/VPU are 100% idle before PU reset/power-gate), pins itself strictly to **CPU 0** (`sched_setaffinity`), cleanly offlines secondary CPUs (`/sys/devices/system/cpu/cpu[1..N]/online <- 0` so stock Linux 3.0.35 executes `imx_cpu_die()` — flushing L1 and exiting Cortex-A9 SCU coherency before hardware reset, with automatic rollback on error), and then calls `SYS_init_module(oc_kexec_jump.ko)` (~5.1 KiB). `oc_kexec_jump.ko` enforces CPU 0 via ARMv7 `MPIDR`, independently re-verifies the header, `zImage` magic, and full DDR3 FNV-1a checksum via `ioremap(MT_DEVICE)`, holds CPU 1 in reset, and jumps to Linux 7.
