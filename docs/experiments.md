# Greenlight OS — Silicon Experiments, Dead Ends & Hardware Traps

*Empirical hardware/software log verified on real Mazda Connect Gen-1 silicon (i.MX6Q rev 1.2 Dual Cortex-A9 @ 996 MHz, 1 GiB DDR3, Vivante GC2000 rev 5108, CODA960 VPU, TI WL1285Q).*

**Rule:** Whenever we try an optimization, driver change, or architecture experiment and it **fails, stalls, or hits a silicon/firmware limit**, log the exact hypothesis, measurement, root cause, and re-evaluation condition here before moving on. Never let a future sprint re-discover a dead end twice.

---

## 1. Proven Dead Ends & Hardware Traps

### 1.1 Mesa `etnaviv` Disk Shader Cache — Phase 1 False Dead End (`-Dshader-cache=disabled`) → **SOLVED (`10.1×` Win!)**
- **Phase 1 Symptom:** Testing `MESA_SHADER_CACHE_DIR` against the initial Mesa 22.3.6 build wrote **`0 bytes`** and reported `GL_NUM_PROGRAM_BINARY_FORMATS == 0` (even though `GL_OES_get_program_binary` was advertised).
- **Root Cause Found:** `scripts/build-etnaviv-userspace.sh` had explicitly passed **`-Dshader-cache=disabled`**! In actual Mesa source (`etnaviv_disk_cache.c`), `etnaviv` *does* implement full GLSL→NIR + Vivante GC2000 ISA disk caching for only `+20 KiB` raw.
- **Live GC2000 Resolution (`EXP-4`, landed in `cb13016`):** Re-enabling `-Dshader-cache=enabled` on **Mesa 24.0.9** cut warm Kodo shader compilation **`10.1×` (`702.5 → 69.6 ms`; all 10 linked programs `639.6 → 25.6 ms` = `25.0×`; `mist` `170 → 5.21 ms`; Frame-2 render `578 → 81.2 ms`)** — proving why build flags must always be audited before declaring a driver dead end!

---

### 1.2 Stock `3.0.35` Has NO `ext4` Filesystem Driver
- **Hypothesis:** Stage Stage-1 RAM vault (`GLV1`) directly from `GL_DATA` (`ext4` partition p4) inside the Stock `3.0.35` carrier (`greenlight-boot`) before kexec.
- **Empirical Result on Live Stock `3.0.35`:** `/proc/filesystems` exposes only `vfat`, `msdos`, `squashfs`, and proprietary `relfs` — **`ext4` is NOT compiled in**.
- **Consequence & Working Path:** Stock `3.0.35` cannot mount `GL_DATA` (`ext4`). The Stage-1 `< 8 KiB` `GLV1` vault MUST be transported via FAT32 `CMUBOOT/greenlight-vault.bin` (refreshed atomically by Linux 7 `settle-boot.sh` with anti-clobber & zero-wear unchanged guards).
- **Do Not Retry:** Never add `ext4` mount attempts inside Stock `3.0.35` carrier code.

---

### 1.3 IBC `1.68.21` Does NOT Auto-Fallback to `mtd7` on Corrupt `/dev/ffx00`
- **Hypothesis (Phase 2 Option A2):** If a direct-boot kernel written to `/dev/ffx00` fails to boot, IBC `1.68.21` will automatically fall back to the recovery image in SPI NOR `mtd7`.
- **Empirical Result (Binary & Live Flash Recon):**
  - IBC `1.68.21` checks `mtd1[0] != 0xff` (factory recovery flag) to decide `mtd7` vs `/dev/ffx00`. It has **no CRC/boot-failure auto-fallback** from a bad `/dev/ffx00` image to `mtd7`.
  - However, `/dev/ffx00` (`TOOB` header, zero CRC, supports native `type=3` FDT `.dtb`) has **`18.05 MiB` of unused empty space** (`sectors 7,784..44,743`) after Stock `3.0.35`.
- **Consequence & Working Path:**
  - Never flash `/dev/ffx00` without verified physical hardware recovery (`uuu` USB OTG1 SDP or SOIC-8 3.3 V SPI NOR clip + verified off-device 8 MiB NOR + `/dev/ffx00` backup + 1 read-only drill).
  - Keep Linux 7 `zImage` **`< 17 MiB`** so Phase 2 dual-slot fits cleanly inside `/dev/ffx00`'s `18.05 MiB` empty space without overwriting Stock `3.0.35`.

---

### 1.4 Mainline Linux `7.3.7` `clk-imx6q` Corrupts WL1285Q `32.768 kHz` Slow Clock (`CCM_CCOSR` Bit 8)
- **Symptom:** Any cold reset of TI WL1285Q Bluetooth (`DO_BT_EN` / `GPIO4_IO16` `0 → 1`) — including early kexec before Stock's BT daemon ran or Phase 2 direct boot — hung WL1285Q's BT ROM bootloader dead (`UART4_USR1.RTSS = 0`, `hci0: command 0x1001 tx timeout (-110)`, zero bytes on `HCI_Reset` at `115,200` bps).
- **Root Cause Proven via Live Register Diff:**
  - Stock `3.0.35`: `CCM_CCOSR (0x020c4060) = 0x012E008E` (bit 8 `CLK_OUT_SEL = 0` → pin `CCM_CLKO1` drives `cko1 = 32.768 kHz` to WL1285Q `SLOW_CLK`).
  - Mainline Linux `7.3.7` default: `CCM_CCOSR = 0x012E018E` (bit 8 `CLK_OUT_SEL = 1` → `clk-imx6q` parented `cko` to `cko2 = 12 MHz`, clocking WL1285Q `SLOW_CLK` 366× too fast!).
- **Working Fix (Permanent DTS Invariant):** Pin `IMX6QDL_CLK_CKO1_SEL -> IMX6QDL_CLK_CKIL` and `IMX6QDL_CLK_CKO -> IMX6QDL_CLK_CKO1` in `board/mazda-gen1/imx6q-mazda-cmu.dts` `&clks`. Never remove `assigned-clock-parents` for `IMX6QDL_CLK_CKO`.

---

### 1.5 `btattach -P h4 -S 3000000` Cannot Boot Cold WL1285Q Bluetooth
- **Symptom:** Works only when Stock `3.0.35` (`bds`) already loaded `TI128x_INIT.bts` and switched `UART4` from `115,200` → `3,000,000` bps prior to kexec (~22.6 s into Stock boot). Fails `-110` on any faster kexec or Phase 2 cold boot.
- **Working Fix:** Use mainline `serdev` `ti,wl1285-st` (`hci_ll.c` + Patch `0008` switching `0xFF36` to `3 Mbps` before streaming the 46 KiB `TIInit_10.6.15.bts` script, completing in `< 200 ms`). Legacy `btattach` + Patch `0007` (`hci_ldisc`) is obsolete.

---

### 1.6 BlueZ 5.66 `btmgmt` Exits Empty When `stdin` Is `/dev/null`
- **Symptom:** Running `btmgmt --index 0 info` inside any POSIX background subshell (`(...) &`, where `stdin = /dev/null`) returned **0 bytes** immediately, causing `sync_bt_public_addr` to spin all retry loops (`3.10 s` wasted on every boot) without ever programming the BD_ADDR.
- **Root Cause:** BlueZ `bt_shell` exits immediately upon reading `EOF` on `stdin` before the asynchronous kernel MGMT reply arrives.
- **Working Fix:** Short-term: keep fd 0 open via an `O_RDWR` FIFO (`run_btmgmt`, `20 ms`). Ideal path: replace `btmgmt` + `libreadline` + `libtinfo` (`-444 KiB`) completely with a direct `AF_BLUETOOTH` (`BTPROTO_HCI`, `HCI_CHANNEL_CONTROL`) MGMT socket call in Rust (`< 2 ms`).

---

### 1.7 `CONFIG_NVMEM=n` Starts `hci-ti` Serdev `hci0` in `HCI_UNCONFIGURED` State
- **Symptom:** With `CONFIG_NVMEM=n` (required by our Zero-Brick policy keeping `ocotp` disabled), `hci_ti_probe()` logs `Failed to get "bd-address" nvmem cell (-95)` (`-EOPNOTSUPP`) and sets `HCI_QUIRK_INVALID_BDADDR`.
- **Trap:** `btmgmt --index 0 info` and `power on/off` return **`status 0x11 (Invalid Index)`** while unconfigured — ONLY `MGMT_OP_READ_CONFIG_INFO` (`btmgmt --index 0 config` showing `missing options: public-address`) and direct `MGMT_OP_SET_PUBLIC_ADDRESS` (`btmgmt --index 0 public-addr <MAC>`) succeed!
- **Working Fix:** Check config-info / unconfigured state and send `MGMT_OP_SET_PUBLIC_ADDRESS` directly (no `power on/off` roundtrip).

---

### 1.8 Unlabeled `vfat` Auto-Mount Race Hijacks `/mnt/data` & Clobbers `GLV1` Vault
- **Symptom:** When a removable FAT32 USB drive enumerated before SD card `GL_DATA` (`ext4`), `greenlightd`'s `ProbeLateMount` auto-mounted the USB stick onto `/mnt/data`, causing `/init` to skip `GL_DATA` and `settle-boot.sh` `vault-pack` to overwrite the `5,175 B` `greenlight-vault.bin` with a `44 B` empty vault (wiping BlueZ/HomeKit on the next boot).
- **Working Fix (3-Layer Defense):**
  1. `greenlight-persist` requires `ext4` superblock volume label `GL_DATA` (never `vfat` USB sticks); `greenlightd --cmu` sets `allow_auto_mount = false` (`/init` is sole mounter).
  2. `/init` validates `/mnt/data` backing device and falls back to `greenlight-persist restore` if a pre-staged vault lacks BlueZ/HomeKit files.
  3. `greenlight-boot vault-pack` refuses to overwrite a populated `GLV1` vault with an empty/unpaired vault (`VAULT_PACK_REFUSED`, exit 2) and skips unchanged writes (`VAULT_PACK_UNCHANGED`).

---

### 1.9 WL1285Q 2.4 GHz BT/Wi-Fi Coex Stall During Wireless CarPlay RTSP
- **Symptom:** Leaving `bt_coex_state=1` (or `bt_coex_state=0` stuck across daemon restarts) caused up to 64× RTSP/Wi-Fi stalls or failed BT paging on restart.
- **Working Fix:** Strict ref-counted lifecycle in `greenlight-carplay-rx`: `1` on startup / `bt_page_start` / shutdown / `SIGTERM`; `connectable=off, fast_connectable=off` at `bt_wifi_creds_sent`; `0` immediately at `mdns_phone_found` (`+0.5–0.9 ms`) held through RTSP `SETUP`/`RECORD`/first IDR and active streaming.

---

### 1.10 Stock `3.0.35` LZO `zImage` First-Magic Trap & Uncached `ioremap` Kexec Tax
- **Trap A:** Stock `3.0.35`'s `zImage` is LZO1X-compressed, and the first `\x89LZO` signature at offset `0x16a0` is the decompressor's constant — the actual LZO stream starts at `0x17e4`.
- **Trap B:** Stock `3.0.35` `ioremap()` defaults to `MT_DEVICE` (uncached, `~15 MB/s` copy tax during kexec staging). Live kernel inspection proved `MT_DEVICE_CACHED == 2` (`prot_pte=0x26f` WB cached), enabling `GLK2` 55× faster cached staging + `0 ms` in-place `0x38000000` decompression (`Patch 0006`).

---

### 1.11 Standalone Uncompressed `initramfs.cpio` Overflows `63 MiB` `CMUBOOT`
- **Symptom:** Staging a `26.1 MiB` LZ4 `zImage` (which already embeds the raw cpio) alongside a `36.6 MiB` standalone `initramfs.cpio` exceeds `63.0 MiB` FAT32 `CMUBOOT` (`ENOSPC`).
- **Working Fix:** `greenlight-boot pack --no-initramfs` (3-payload staged manifest: `oc_kexec_jump-hw11.ko`, `zImage-dtb`, `dtb` = **`27.0 / 63.0 MiB`**, 43% used).

---

### 1.12 `bench-e2e.sh` Telnet Echo `kv()` First-Match Trap
- **Symptom:** Running `VAULT_NAMES=""` followed later by `echo "VAULT_NAMES=$VAULT_NAMES"` over telnet echoed the assignment line first; `re.search()` matched the echoed `""` instead of the real output line.
- **Working Fix:** Use `re.findall(...)[-1]` in `kv()` (landed in `78cf400`).

---

### 1.13 CarPlay `GET /info` `initialModes` & Post-`RECORD` `requestUI` Nudge (`EXP-1` Dead End)
- **Hypothesis:** Eliminating `Take(MainScreen, MainAudio)=AccessoryHas` from `GET /info` (`initialModes=controller` or `empty_perm`) or sending `requestUI` / `untake + requestUI` immediately upon RTSP `RECORD` would eliminate the `~1.9–2.6 s` `RECORD → SETUP Screen` gap.
- **Empirical Result on Live Silicon (14 controlled trials on iOS 15.8.8 / A9 iPhone SE):**
  - Alternating 6-trial A/B (`legacy` vs `controller`, `nudge=none`): `controller` **regressed** `RECORD → SETUP Screen` (`1,959–2,566 ms` vs `500–2,270 ms` for `legacy`).
  - 8-trial nudge sweep (`request_ui`, `untake_request_ui`, `empty_perm`): even when `legacy + request_ui` moved `RECORD → SETUP Screen` down to **`392 ms`**, iOS simply held back the first H.264 IDR frame for **`2,385 ms`** (`RECORD → first_idr_rx = 2,776 ms`). Across 7/8 trials, `(RECORD → SETUP) + (SETUP → first_idr_rx)` summed to a constant **`2,218–2,788 ms`** (iOS `CarPlayApp` scene/encoder bring-up window on A9; only 1 warm back-to-back rejoin hit `372 ms`).
- **Do Not Retry:** Keep `initialModes=legacy` (`AccessoryHas`) as default; do not chase `RECORD → SETUP Screen` in isolation without measuring end-to-end `RECORD → first_idr_rx`.

---

### 1.14 WL1285Q Early `bt_coex_state=0` Without BT ACL Teardown Triggers 5.0 s LMP Supervision Timeout (`EXP-2`)
- **Hypothesis:** Flipping WL1285Q `bt_coex_state=0` `+150 ms` (or `+50 ms` / `+500 ms`) after sending BT iAP2 Wi-Fi credentials gives the 2.4 GHz Ch 6 AP uncontested airtime and cuts the `1.4–5.1 s` Wi-Fi join / mDNS tail.
- **Empirical Result on Live Silicon (12 pure `STA=0` BT→Wi-Fi switches after 12 s AP drop):**
  - **Wi-Fi win confirmed:** `coex_off=+150 ms` slashed `bt_wifi_creds_sent → mdns_phone_found` from `3,618 ms` mean (`2,953–4,815 ms`) down to **`2,533 ms` (`-1,085 ms`)**, and `creds → RECORD` from `4,786 ms` down to **`3,327 ms` (`-1,459 ms`)**, with `0` `wlcore: down`. (`+50 ms` is too early and starved iAP2 cred delivery on 1/2 trials.)
  - **Hidden Trap Discovered:** Cutting `bt_coex_state=0` while the BT iAP2 ACL connection is still active drops WL1285Q's shared 2.4 GHz RF switch away from BT, causing the active BT iAP2 session to stall until **`IO error: Connection timed out (os error 110)` exactly `4.84–5.00 s` later** (the Bluetooth LMP Link Supervision Timeout). iOS stalls `ModesChanged` / `SETUP Screen` until that zombie BT link times out (`RECORD → first_idr_rx` jumped `+1,403 ms`, from `1,740 ms` to `3,143 ms`, canceling the Wi-Fi gain!).
  - **Watchdog Pitfall:** Any restore watchdog timer for early `bt_coex_state=0` MUST be cancelled immediately on `mdns_phone_found` and `rtsp_tcp_accepted` (never left running until `open_screen`, or it can fire mid-RTSP and flip `bt_coex_state` back to `1`).
- **Next Path (`EXP-2b`):** Explicitly disconnect the BT iAP2 / ACL link cleanly (`LMP_DETACH`, ~20 ms while `bt_coex_state=1` is still active) `+200–250 ms` after sending Wi-Fi credentials, wait for disconnect completion, and *then* flip `bt_coex_state=0` (see §1.17 — **PROVEN `-3.20 s` WIN!**).

---

### 1.15 Linux `wlcore` Single-VIF AP & STA Both Load `wl128x-fw-5-sr.bin` (NOT `wl128x-fw-5-mr.bin`)
- **Symptom:** Removing `wl128x-fw-5-sr.bin` (`364 KiB`) while keeping `wl128x-fw-5-mr.bin` (`361 KiB`) caused `hostapd` AP startup to fail with `wlcore: ERROR could not get firmware ti-connectivity/wl128x-fw-5-sr.bin: -2` across 3 retries.
- **Root Cause Proven in Linux `7.3.7` (`drivers/net/wireless/ti/wlcore/main.c:828-834`):** `wl12xx_fetch_firmware()` selects `wl->mr_fw_name` (`wl128x-fw-5-mr.bin`) **only** when `wl->last_vif_count > 1` (concurrent multi-VIF). For all single-interface operations (`last_vif_count <= 1`, covering both `wlan0` CarPlay AP and sequential `wlan0` post-drive STA), `wlcore` strictly requests `wl->sr_fw_name` (`wl128x-fw-5-sr.bin`, Rev `7.3.10.0.142`).
- **Working Fix:** Always stage `wl128x-fw-5-sr.bin` in T=0 initramfs and omit `wl128x-fw-5-mr.bin` (`-361 KiB` saved, zero multi-VIF usage; verified **8/8** full `wlan0` down/up slim `hostapd` restarts with `wl128x-fw-5-sr.bin` only, `0` `wlcore: down`, `tx_failed=0`).

---

### 1.16 Mesa 22.3.6 `-Dopengl=false` Rejected & GCC 12 ARMv7 LTO `+220 KiB` Bloat (`#49`)
- **Dead End A (Mesa 22.3.6 `-Dopengl=false`):** Rejected at configure time by Mesa 22.3.6 `meson.build:164` (`building OpenGL ES without OpenGL is not supported`). Stripping `xmlconfig`/`libexpat.so.1` alone on 22.3.6 saved only `128 KiB` raw (`7.67 → 7.55 MiB`).
- **Dead End B (GCC 12 ARMv7 `-Db_lto=true` on Mesa):** Enabling LTO + `-Os` on GCC 12 ARMv7 **bloated** `etnaviv_dri.so` by **`+220.1 KiB`** (`7,221.1 KiB` vs `7,001.0 KiB` non-LTO) due to aggressive LTO inlining and `-mcpu=cortex-a9`/`-march` conflict, while requiring ~10× more build RAM.
- **Shipped Winner (Mesa 24.0.9 GLES2-only, landed in `cb13016`):** Non-LTO `-Os -ffunction-sections -fdata-sections -fmerge-all-constants -fno-exceptions -fno-rtti -Wl,--gc-sections -Wl,--build-id=sha1` with `-Dopengl=false -Dxmlconfig=disabled -Dexpat=disabled -Dshader-cache=enabled` (Bookworm glibc 2.36 / libdrm 2.4.114 ABI, zero source patches):
  - `etnaviv_dri.so`: `7,289.1 → 6,928.6 KiB` (`-360.5 KiB` raw, `.text -898 KiB`); full overlay **`2.72 MiB` LZ4-9 (`-460.3 KiB`) / `1.73 MiB` XZ-9e (`-309.3 KiB`)**, **`EXPAT_COUNT=0`**.
  - Live GC2000: cold shaders `702.5 → 483.3 ms` (`-219 ms` faster cold), warm shaders `702.5 → 69.6 ms` (`10.1×`; 10 linked programs `639.6 → 25.6 ms` = `25.0×`; Frame-2 `578.3 → 81.2 ms`), steady `gpu_avg_us = 16,219 us` (60 Hz), crisp 7″ glass verified, `0` `etnaviv`/DRM errors.
- **Do Not Retry:** Never enable `-Db_lto=true` on GCC 12 ARMv7 Mesa or `-Dopengl=false` on Mesa 22.3.6.

---

### 1.17 BlueZ `Device1.Disconnect()` 2-Second RFCOMM Wait & `+150 ms` Floor (`EXP-2b`, `#51`)
- **Trap A (BlueZ `Device1.Disconnect()` Stall):** Calling BlueZ `Device1.Disconnect()` while the process still holds an open BT iAP2 RFCOMM socket fd stalled for **`~1.99 s`** (timing out an 800 ms wait with `ok=false` on 5/5 trials) because BlueZ waits for profile teardown before sending `HCI_Disconnect`.
- **Trap B (`+150 ms` Cut Too Early):** Triggering BT disconnect at `+150 ms` after `carplay_bt_wifi_creds_sent` cut BT before iOS finished reading credentials on 1/2 trials (forcing a 6 s watchdog recovery to `16.2 s`).
- **Working Fix (`v3.3` / locked `v3.3.1` with `250 ms` margin):** Drop the active RFCOMM task/fd FIRST (`< 1 ms`), then issue raw kernel `MGMT_OP_DISCONNECT` (`0x0014`) on `AF_BLUETOOTH` while `bt_coex_state=1` is still ON, wait `10 ms`, then flip `bt_coex_state=0` at **`>= +200 ms`** (`250 ms` production default for 2× RF safety margin):
  - **Live Silicon Proof (8 pure `STA=0` trials):** Clean disconnect completed **`6/6 ok=true` in `86–138 ms`**, **`0/8` BT LMP timeouts** (`os error 110`).
  - `+200 ms` vs v2 baseline: `creds → IDR` **`5.02 s` vs `8.95 s` (`-3.93 s`!)**, `TOTAL → IDR` **`7.85 s` vs `11.04 s` (`-3.20 s`**, best `7.39 s`)!

---

### 1.18 ARMv7 `panic="abort"` Still Requires `libgcc_s.so.1` (`#48`) & `CONFIG_ARM_APPENDED_DTB` `cmdline` Precedence (`#47`)
- **ARMv7 ABI Note:** Enabling `opt-level = "z"` + `panic = "abort"` across the workspace (`4678190`, `-13,481` net LOC) cut 5 ARMv7 Rust binaries by **`-776.1 KiB` raw / `-462.5 KiB` LZ4-9** (`greenlightd` `4.12 → 3.52 MiB`, `.ARM.extab -87.2%`), **but `libgcc_s.so.1` remains `DT_NEEDED`** for ARM EABI division/softfp helpers (`__aeabi_*`). Never remove `libgcc_s.so.1` from initramfs.
- **Appended DTB Note:** When booting `zImage-dtb` (`CONFIG_ARM_APPENDED_DTB=y`), the appended DTB's `/chosen/bootargs` overrides a standalone `dtb` / `cmu-boot.toml` `cmdline=` unless patched into the appended DTB directly.

---

### 1.19 Linux `net/bluetooth/hci_sock.c` `write()` Returns `0` on `HCI_UNCONFIGURED` Early Rejection (`#47`)
- **Symptom:** On a cold `HCI_UNCONFIGURED` `hci0`, `greenlight-boot bt-addr` failed with `BT_ADDR_FAIL: MGMT socket I/O error: short MGMT write (0 != 6 bytes)` on 3/3 boots (even though it succeeded in `10 ms` once `hci0` was configured).
- **Root Cause Proven in Linux `7.3.7` (`net/bluetooth/hci_sock.c:1671-1742`, `hci_mgmt_cmd()`):** When `MGMT_OP_READ_INFO (0x0004)` is sent to an `HCI_UNCONFIGURED` (or absent) controller, `hci_mgmt_cmd()` early-rejects via `err = mgmt_cmd_status(sk, index, opcode, MGMT_STATUS_INVALID_INDEX);` (`net/bluetooth/mgmt_util.c`) — queueing the `INVALID_INDEX` event onto the socket **and returning `0` instead of `msglen` (`6`) from `write()`**!
- **Working Fix (`92099e9`):** Accept `write() == 0` alongside `write() == pkt.len()` in `LinuxMgmtSocket::send_cmd()` (matching BlueZ `src/shared/mgmt.c`, which only checks `ret < 0`). Verified **3/3 cold `HCI_UNCONFIGURED` PASS** (`BT_ADDR_OK: changed=1`, `bt_ready = 1.220 s` exact on all 3 boots!).

---

### 1.20 Linux `7.3.7` → Stock `3.0.35` `kexec-stock` USB Host1 (`hub 2-0`) Shutdown Trap (`PORTSC1.PHCD=1` + `PLL_USB2` Off + `USBPHY_IP[18]`, `#46` / `#53`)
- **Symptom:** After `greenlight-boot kexec-stock` booted unmodified Stock `3.0.35` with `IPU1/2` reset, `GPC_IMR1..4=0` (WAIT mode ON), and `CSI0_DAT11=ALT3` (full 7″ Mazda Connect LVDS carousel), `usb 1-1` (OTG) came up cleanly, **but `hub 2-0` (`fsl-ehci.1` → SMSC `0424:2640` hub → `0424:4040` SD reader + USB Ethernet) failed to enumerate** (`USBDTC` logged `NormHMon DTC 16`).
- **Root Cause Proven via Live Register Diff (`ci_hdrc` shutdown):**
  1. During mainline Linux `7.3.7` `device_shutdown()`, `ci_hdrc` sets `PORTSC1.PHCD=1` (`BIT(23) = 0x00800000`) on both OTG (`0x02184184`) and Host1 (`0x02184384`) and powers down `ANATOP PLL_USB2` (`0x020c8020 = 0x00000040`, `POWER=0 / ENABLE=0 / LOCK=0`).
  2. On i.MX6Q ChipIdea, `USBCMD.RST=1` does **not** clear `PORTSC1.PHCD`, and Stock `3.0.35` `usbh1_init()` (`0x80063858`) never touches `PORTSC1_H1`. While `PHCD=1` or `PLL_USB2` is unlocked, `USBPHY2` has no `480 MHz` clock so both `USBPHY2_CTRL.SFTRST=1` and Stock `usbh1_init()` PHY writes are silently dropped (`PWD=0x001E1C00 / CLKGATE=1 / LOCK=0` permanently).
  3. Mainline `phy-mxs-usb.c:351` also sets `BM_USBPHY_IP_FIX` bit 18 (`0x00040000`) in `USBPHY1/2_IP` (`0x020c9090` / `0x020ca090`, outside the `SFTRST` reset domain) and `usbmisc_imx` sets `USBNC` bit 1 (`NON_BURST_SETTING = 0x1282` vs Stock `0x1280`).
- **Working Fix (`81ee994`, MMU-off `board/mazda-gen1/kexec/kexec_stock_shim.S`):**
  1. Drop USB 5 V VBUS (`GPIO3_IO31=0`, `GPIO4_IO15=0`) so downstream hubs/dongles cold power-cycle across decompression.
  2. Clear `PORTSC1.PHCD` (`BIT(23)`) on OTG (`+0x184`) and H1 (`+0x384`), write `0x00003040` (`ENABLE|POWER|EN_USB_CLKS, BYPASS=0`) to `PLL_USB1` (`0x020c8010`) and `PLL_USB2` (`0x020c8020`), and bounded-poll `LOCK` (`BIT(31)`) on both PLLs (`0x80003040`).
  3. Restore `USBNC_OTG/UH1_CTRL = 0x00001280`, clear `USBPHY1/2` `CLKGATE=0` (`+0x38`) and stale `USBPHY1/2_IP` bit 18 (`+0x98`), then assert `SFTRST=1` (`+0x34`).
- **Live Silicon Proof (`81ee994` & Phase 2A Direct-IBC Escape-Hatch Drill):** Unmodified Stock `3.0.35` boots with full WAIT mode ON, 7″ LVDS Mazda Connect Home carousel (`1.12 s`), `SM alive!` (`7.89 s`), **both** USB buses (`0424:2640` → `0424:4040` SD + USB Ethernet SSH `:36000`), and live `option-a2-ffx00 inspect` (`RC=0` under Stock default `ulimit -s=128`).

---

### 1.21 PID-1 Clean-Room Flash-Helper `+20.4 s` Renesas VIP Watchdog & Stock `spidev.ko` Location (`#56`)
- **Symptom:** During live 1-Tap Zero-USB Uninstall (`rdinit=/gl-flash-helper` with `GL_FH_RESTORE_ERASED_FILL=1`), PID 1 loaded `ffxos.ko`/`flashfx.ko`/`ffxblk.ko` by `+3.03 s` and atomically restored factory Sector 0 (`63929151...`) at `~+3.3 s` (so the CMU booted 100% bone-stock Mazda Connect with zero brick risk), **but the Renesas VIP MCU reset the i.MX6Q CPU at `+20.402 s`** (`"Detected CMU reboot in previous cycle"`) mid-way through refilling `36,488` tail sectors (`18.68 MiB` @ `~0.75 MiB/s` FlashFX NAND = `~23 s`), leaving sectors `~33,000..43,112` non-`0xfe`.
- **Root Cause Proven on Live Stock `3.0.35`:**
  1. Even with external HW WDI disabled (`GPIO3_IO23 = DO_WDI_DISABLE = 1` in `kexec_stock_shim.S`), the Renesas VIP MCU runs an independent **`~20 s` SPI heartbeat watchdog** expecting `0x0030` (`MSG_HB_RESP`) over `/dev/spidev1.0` (`ecspi2`, `4 MHz`, `SPI_MODE_3`, paced by `GPIO42` falling edge). Both `uninstall --restore-erased-fill` (`~23 s`) and `action=update` (`~28 s` for `17.8 MiB` Split-TOOB + readback) exceed `20 s`.
  2. Stock `3.0.35`'s `spidev` driver is a **loadable module** (`spidev.ko`, `10,193 B`), NOT built into Stock's `zImage` and NOT inside Stock's `type=1` initrd — it lives on Stock rootfs `/dev/ffx01p1` at `/lib/modules/3.0.35/kernel/drivers/spi/spidev.ko`, while Stock's `type=1` initrd already carries `relos.ko`, `reliance.ko`, and `relfs.ko`.
- **Zero-Blob Working Fix (`tools/option-a2-ffx00/src/pid1_helper.rs`, `#56`):**
  1. Load `relos.ko` → `reliance.ko` → `relfs.ko`, mount `/dev/ffx01p1` strictly read-only (`MS_RDONLY | MS_NOATIME = 0x401`) onto `/newroot`, `SYS_init_module` the user's own `spidev.ko`, and **unconditionally `umount("/newroot")` before any `/dev/ffx00` write**.
  2. Spawn a `128 KiB`-stack background `VipKeepaliveGuard` thread strictly locked to `/dev/spidev1.0` (refusing `spidev0.*` SPI-NOR!), polling `GPIO42`, pulsing `DO_WDI` (`GPIO84`, `400 ms`), and running the 20-byte startup (`0x0030`/`0x0043`/`0x0050`/`0x0051`/`0x0002`/`0x0160`) + `900 ms`/reactive `0x0030` heartbeat with adaptive `cs_change = 0 → 1` fallback. Fail closed before writing `/dev/ffx00` on long flashes (`update` or `restore_erased_fill=1`) if VIP keepalive fails to start.

---

### 1.22 `imx6q.dtsi` `mmc2 = &usdhc3` Alias Trap (`/dev/mmcblk2*` vs `/dev/mmcblk0*`, `#52`)
- **Symptom:** On the first Phase 2B zero-flash RAM-emu boot with `&usdhc3` enabled, Linux `7.3.7` exposed the internal `MMC04G` eMMC as `/dev/mmcblk2` & `/dev/mmcblk2boot1` instead of `/dev/mmcblk0*`, causing `/init`, `greenlight-persist`, and `kexec-stock` (`DEFAULT_EMMC_USER_DEV = "/dev/mmcblk0"`) to miss it.
- **Root Cause:** Upstream `arch/arm/boot/dts/nxp/imx/imx6q.dtsi` defines `aliases { mmc0 = &usdhc1; mmc1 = &usdhc2; mmc2 = &usdhc3; };`, pinning `usdhc3` to block index `2` even when `usdhc1`/`usdhc2` are disabled.
- **Working Fix (`board/mazda-gen1/imx6q-mazda-cmu-fastboot.dts`):** Override `aliases { mmc0 = &usdhc3; mmc1 = &usdhc2; /delete-property/ mmc2; };` so internal eMMC deterministically binds to `/dev/mmcblk0` and `/dev/mmcblk0boot1` (100% matching Stock `3.0.35`, `/init`, `greenlight-persist`, and `kexec-stock`).

---

### 1.23 Warm `kexec-stock` eMMC Handoff (`CMD5` `mmc_go_idle()` + `PARTITION_ACCESS = 0` + `uSDHC3` `RSTA`, `#52`/`#53`)
- **Symptom / Risk:** Once mainline Linux `7.3.7` enables `&usdhc3` and writes to `/dev/mmcblk0boot1` (`EXT_CSD[179] PARTITION_ACCESS = 2`), a warm `kexec-stock` into Stock `3.0.35` could leave the eMMC card in sleep (`CMD5`) or parked on `boot1`, causing `mmc0: error -110` and failing to mount Stock's `/tmp/mnt/resources` (`p1`) & `/tmp/mnt/data_persist` (`p2`).
- **Working Defense-in-Depth Fix:**
  1. Mainline kernel shutdown (`0010-mmc-block-mazda-boot1-only-rw.patch`) switches `EXT_CSD[179] PARTITION_ACCESS` back to `0` (user area) and issues `CMD0` (`mmc_go_idle()`) instead of `CMD5` sleep on `kexec` shutdown.
  2. Userspace `greenlight-boot kexec-stock` executes a cache-dropped (`BLKFLSBUF`) 1-sector RO read on `/dev/mmcblk0` right before `reboot(KEXEC)`.
  3. MMU-off `kexec_stock_shim.S` (`1,128 B`) ungates `CCM_CCGR6 |= 0xc3` (`usboh3 | usdhc3`), masks/clears `uSDHC3` (`0x02198000`) IRQs, and asserts `SYS_CTRL.RSTA` (`BIT(24)`).
- **Live Silicon Proof (Post-`boot1`-Write Drill):** Immediately after `greenlight-persist sync --boot1 /dev/mmcblk0boot1` (`PARTITION_ACCESS=2`), warm `kexec-stock` booted unmodified Stock `3.0.35` with **`DMESG_ERR_110=0`**, `mmc1: new high speed DDR MMC card`, and both `/dev/mmcblk0p1` (`ro`) and `/dev/mmcblk0p2` (`rw`) mounted cleanly.

---

### 1.24 Kernel `lib/zstd` `-O3` Hot-Loop Override Under `-Os` (`-309 ms` Initramfs Unpack, `73ab6fe`)
- **Hypothesis:** `CONFIG_CC_OPTIMIZE_FOR_SIZE=y` (`-Os`) shrank the ARMv7 kernel cleanly, but penalized `lib/zstd` decompression (`1.33 s` to unpack the `25 MiB` ZSTD-19 initramfs in Phase 2B Split-TOOB).
- **Working Fix (`73ab6fe`, Patch `0011`):** Override `-O3` exclusively for `lib/zstd/decompress/*.o` (`zstd_decompress_block.o`, `huf_decompress.o`, `fse_decompress.o`) while keeping the rest of the kernel at `-Os`.
- **Live Silicon Proof (`a2aebb0`):** ZSTD-19 initramfs unpack dropped from **`1.334 s` → `1.016–1.045 s` (`-309 ms`)** at negligible kernel-size cost (`+785.2 KiB` headroom preserved), bringing dead-cold Split-TOOB `kodo_first_frame` down to **`1.451–1.518 s`** kernel and `backlight_revealed` to **`1.604–1.691 s`**.

---

## 2. Phase 1 (`867cc58`) vs Phase 1.5 (`92099e9`) Verified Cold-Boot Benchmarks

Measured across 3 consecutive `0.000 A` cold power cycles on real silicon (`12.02 V / 2.0 A`, zero internal flash writes):

| Metric | Phase 1 Baseline (`867cc58`) | Phase 1.5 Verified (`92099e9`) | Delta / Notes |
|---|---|---|---|
| `zImage-dtb` size (pure single-pass LZ4) | `26.15 MiB` (`36.65` initramfs + `11.03` kernel) | **`16.95 MiB`** (`zImage` `16.91/17.00 MiB`) | **`-9.20 MiB (-35.2%)`** — `1.10 MiB` inside `/dev/ffx00` tail! |
| `CMUBOOT` usage (`--no-initramfs`) | `27.0 / 63.0 MiB` (`43%`) | **`17.6 / 63.0 MiB` (`28%`)** | **`-9.4 MiB`**; `5,175 B` vault intact 3/3 |
| OpenSSL / systemd / gcrypt / libdw / libexpat (Mesa) / btmgmt | All present | **`0 / 0 / 0 / 0 / 0 / NONE` (3/3)** | Verified via `/proc/<pid>/maps` (`dbus-daemon` still uses `libexpat.so.1` for XML config; Mesa/`greenlightd` `EXPAT_COUNT=0`) |
| Kernel `T=0` → Kodo GC2000 Frame-0 | `0.789–0.829 s` (`134.9–146.4 ms`) | `0.863–0.893 s` (`163–166 ms` cold Mesa 24.0.9) | Warm Mesa 24.0.9 shader cache: `10.1×` (`702→69.6 ms`, §1.1) |
| Kernel `T=0` → Lit 7″ Glass Reveal | `0.913–0.934 s` | `0.983–1.001 s` | `60.0 fps` Home & CarPlay (`missed_vsync=0`) |
| Cold Serdev WL1285Q `bt_ready` | `1.260–1.290 s` (`btmgmt` + FIFO) | **`1.220 s` exact (3/3)** | Native Rust `greenlight-boot bt-addr` (`-444 KiB`, §1.19) |
| `wlcore: loaded` → `wifi_ap_ready` | `0.913 s` → `1.710–1.760 s` | **`1.750–1.760 s`** (`0` `wlcore: down`) | Slim `CONFIG_TLS=internal` `hostapd` + `wl128x-fw-5-sr.bin` |
| Linux-7 `T=0` → Live `60.0 fps` CarPlay | `8.454 s` / `9.060 s` / `13.118 s` (mean `10.21 s`) | **`8.225 s` (NEW RECORD) / `10.094 s` / `11.314 s`** (mean `9.88 s`) | `mDNS` spread `0.48 s` (`6.11–6.59 s` vs `4.66 s` P1); `RECORD` `6.66–6.78 s`; clean BT disc `107–146 ms ok=true` |

---

## 3. Active Phase 1.5 Experiments Log *(Append Results Here!)*

| ID | Experiment | Hypothesis / Target | Status | Live Silicon Result |
|---|---|---|---|---|
| **EXP-1** | CarPlay `RECORD → ModesChanged` `1.9–2.6 s` gap | Check `initialModes` (`controller`/`empty_perm`) & post-`RECORD` `requestUI` nudges | **DEAD END** | 14 trials: `controller` regressed `rec→setup` (`1.96–2.57 s`); even `392 ms` `rec→setup` held IDR `2,385 ms` (constant `2.22–2.79 s` iOS A9 bring-up; see §1.13) |
| **EXP-2** | Early `bt_coex_state=0` (`+50/150/500 ms`) after Wi-Fi creds | Clamp `1.36–5.10 s` Wi-Fi assoc/mDNS tail on 2.4 GHz Ch 6 | **PARTIAL / TRAP** | `+150 ms` cut `creds→RECORD` **`-1.46 s`** (`3.33 s` vs `4.79 s`), `0` `wlcore: down`, but unclosed BT ACL caused 4.84–5.00 s LMP timeout (`+1.40 s` `rec→IDR`; see §1.14) |
| **EXP-2b** | Clean RFCOMM drop (`< 1 ms`) + raw `MGMT_OP_DISCONNECT` (`0x0014`) *before* `bt_coex_state=0` | Bank `-1.46 s` Wi-Fi speedup without 5.0 s BT LMP timeout | **PASS (`250 ms` locked)** | `6/6 ok=true` in `86–138 ms`, `0/8` BT timeouts; `creds→IDR` **`5.02 s` vs `8.95 s` (`-3.93 s`)**, `TOTAL` **`7.85 s` vs `11.04 s` (`-3.20 s`)**! (`+150 ms` too early; locked `250 ms` default, §1.17) |
| **EXP-3** | Mesa `-Dopengl=false -Dxmlconfig=disabled` + `--gc-sections` | Shrink `imx-drm_dri.so` + drop `libexpat.so.1` | **PASS (24.0.9)** | 22.3.6 rejected `-Dopengl=false` & GCC 12 LTO bloated `+220 KiB` (dead ends, §1.16); **Mesa 24.0.9** non-LTO `-fno-exceptions -fno-rtti`: **`-460.3 KiB` LZ4-9 / `-309.3 KiB` XZ-9e**, `EXPAT_COUNT=0` (`cb13016`) |
| **EXP-4** | Mesa `-Dshader-cache=enabled` on Vivante GC2000 | Check if `etnaviv` caches GLSL→NIR + GC2000 ISA on real silicon | **PASS (`10.1×`)** | 22.3.6 warm `6.4×` (`702→109 ms`, `228 KiB`); **24.0.9 warm `10.1×` (`702→69.6 ms`, `25.0×` ex-`fs_vs`, `mist` `170→5.21 ms`, Frame-2 `578→81.2 ms`)**, `0` GPU errors (`cb13016`) |
| **EXP-5** | Slim `dbus` (`--disable-systemd`) + slim `bluetoothd` (no `libdw`) | Eliminate `libsystemd`, `libgcrypt`, `libzstd`, `liblz4`, `libdw` (`-2.3 to -3.0 MiB`) | **PASS** | Live silicon PASS (`dbus-daemon` `119 KiB`, `libdbus-1` `171 KiB`, `bluetoothd` `421 KiB`): zero systemd/gcrypt/zstd/lz4/dw; paged iPhone SE & delivered BT iAP2 creds cleanly on cold boot |
| **EXP-6** | Kernel config trim (`imx_v6_v7` bloat removal) | Shrink uncompressed kernel `11.0 MiB → ~8.9 MiB` (`-Os`, `FB=n/VT=n`, Mazda-only) | **PASS** | Live silicon PASS: `11.03 → 8.94 MiB` raw (`-2.09 MiB`); `init_start=0.640 s`, `kodo_first_frame=0.818 s`, `backlight=0.910 s`, `60.0 fps` Home / `59.6 fps` NV12 DMABUF CarPlay, all 13 Zero-Brick locks intact |
| **EXP-7** | Slim `hostapd` (`CONFIG_TLS=internal`) + `ZSTD` vs `LZ4` `zImage` A/B | Eliminate OpenSSL in `hostapd` & test `< 17.0 MiB` `zImage-dtb` | **PASS** | Live silicon PASS: `hostapd` `376 KiB` (`0` `libssl`/`libcrypto` in `/proc/maps`), MCS 7 `65 MBit/s` CarPlay (`0` `wlcore: down`); ARM32 Linux 7.3.7 lacks `HAVE_KERNEL_ZSTD` upstream, and unified pure single-pass **LZ4 = `16.95 MiB`** (`-9.20 MiB` vs baseline; `-1.10 MiB` inside `/dev/ffx00` tail; reference `GZIP-9 = 15.11 MiB`, `XZ = 11.31 MiB`) |
| **EXP-8** | Native Rust `AF_BLUETOOTH` MGMT public-addr (`greenlight-boot bt-addr` / `--mgmt-public-addr`) | Zero-fork `public-addr`, delete `btmgmt` + `libreadline` + `libtinfo` (`-444 KiB`) | **PASS (3/3 cold)** | Live silicon PASS (`92099e9`): **3/3 cold `HCI_UNCONFIGURED`** `BT_ADDR_OK: changed=1` at exact **`1.220 s`**, `bt-addr --info` `10 ms`, `BTMGMT_EXISTS=NONE` (after `write()==0` fix, §1.19) |
| **EXP-9** | OpenSSL-free `greenlight-carplay-rx` (pure-Rust crypto + ARM asm ChaCha) | Drop `libssl.so.3` + `libcrypto.so.3` (`-3.0 MiB`) + shrink binary (`4.66 → 2.82 MiB`) | **PASS** | Live silicon PASS: `2.80–2.82 MiB`, `0` `libssl`/`libcrypto` in `/proc/maps`, `2 ms` Pair-Verify, `60 fps` NV12 DMABUF (`-4.86 MiB` total unlocked!) |
| **EXP-10** | Rust workspace cuts (AA/fastconnect/lazy pairing) + `opt-level="z"` + `panic="abort"` (`#48`) | Shrink `greenlightd` + 4 Rust binaries (`-13,481` net LOC) | **PASS** | `-776.1 KiB` raw / `-462.5 KiB` LZ4-9 across 5 binaries (`greenlightd` `4.12→3.52 MiB`), `0` boot `bluetoothctl`, `60.0 fps` verified (`4678190`; keep `libgcc_s.so.1`, §1.18) |
| **EXP-11** | `IPU1 DP-FG` hardware atomic overlay plane feasibility (`#68`) | Offload settled fullscreen NV12 CarPlay from GC2000 `REVERSE_EXT_FRAG` to `DP-FG` | **DEFERRED (KISS)** | Feasible only for *unobstructed* settled CarPlay via full `DRM_CLIENT_CAP_ATOMIC` + per-DMABUF `AddFB2` cache; `DP-FG` is opaque foreground (`normalized_zpos=1`, no scaling/blur/frosted Vol HUD) and Drive #9b already locks `60.0 fps / 0 missed_vsync` (`~5 ms` GPU, `11 ms` headroom) across 11-min soak |
| **EXP-12** | Live-USB / `mzd-boot` persisted Mesa 24.0.9 `etnaviv` shader cache (`#68`) | Extend `GLM1` (`<= 512 KiB`, CRC32 + `build_id_hash`) to `LiveUsbStore` for warm post-USB shaders & restarts | **SHIPPED** | `<usb>/greenlight-data/mesa-shader-cache.glm1`: strictly RO restore via `restore --live-usb` (`vault_complete=0`) AND `PersistRuntime::try_open_live_usb()` RO attach (steady-state Drive #2+ `vault_complete=1`, 0 extra mounts); RO unchanged probe (`0` RW mounts / `0` FAT32 wear), atomic `.tmp -> fsync -> rename`, auto-heals bit-rot, excluded from `+0.41 s` ACC-OFF quiesce. Note: because `/init` starts `greenlightd` at `T=0.05 s` before Step 5a/5b USB discovery (`~1–2 s`), Live-USB restore accelerates post-USB deferred/lazy shaders (`kawase*`, `composite_ext`, `reverse_ext`, `vol_veil`) and `greenlightd` restarts (Frame-1 `10.1×` warm compile requires pre-`greenlightd` `mmcblk0boot1` or Stage-1 RAM staging) |
