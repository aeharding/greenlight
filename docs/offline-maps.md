# Offline Vector Map Tile Store & Turn-by-Turn Engine (`greenlight-maps`)

> **Status:** Implemented (GitHub Issue `#24`) · **Layer:** Layer 2 (Vehicle-Agnostic Application & Core Engine) · **External Crates Added:** `0`

`crates/greenlight-maps` provides Greenlight OS's clean-room offline vector map store, zero-allocation 60 fps 800×480 viewport culler, built-in Madison, WI Isthmus fixture, and deterministic turn-by-turn guidance engine powering **Issue `#1` (Wake for Navigation Updates)**, **Issue `#2` (CarPlay `turnByTurn` mutual exclusion)**, and **Issue `#4` (Home Wi-Fi OTA `OtaAssetKind::OsmTiles` updates)**.

---

## 1. Architecture Overview

```mermaid
flowchart LR
    OTA["#4 Signed OTA OsmTiles (.glmap)"] -->|"read_pack_file_secure + apply_ota_pack_file"| STORE["TileStore (Bounded LRU + Anti-Rollback)"]
    MAD["Madison WI Isthmus Fixture"] -->|"encode_pack (GLMP v1 + Dual CRC32)"| STORE
    STORE -->|"cull_into_viewport (0 allocs/frame)"| FRAME["ViewportFrame (800x480 Screen Batches)"]
    GPS["GNSS / Dead-Reckoning GpsFix"] --> ENGINE["GuidanceEngine"]
    ENGINE -->|"CarCommand::Hud(HudCommand::SetNavGuidance)"| HUD["greenlight-hal HUD / Active Driving Display"]
    ENGINE -->|"WakeForNavTrigger (WakeReason::NavigationManeuver)"| DIM["#1 Night Auto-Dim Controller"]
    CP["#2 CarPlay turnByTurn ResourceOwner"] -->|"yield_turn_by_turn_to_carplay"| ENGINE
```

### Layer-2 Purity
- Depends ONLY on `greenlight-hal`, `serde`, `serde_json`, and `libc` (`cfg(unix)`).
- Contains zero hardware-specific board code (`greenlight-hal-mazda-gen1` is never imported), zero `/dev/mem` or `/dev/dri/card0` access, and zero third-party map/crypto/protobuf crates.

---

## 2. Binary Vector Tile Pack Format (`.glmap` v1, `format.rs`)

Each regional tile pack is a compact little-endian binary container with **double IEEE 802.3 CRC32 verification** (`crc32_ieee`):

1. **Header (`30 + region_len` bytes):**
   - `magic = b"GLMP"`, `format_version = 1`, `flags = 0` (non-zero rejected).
   - `pack_version: u64` (monotonic anti-rollback counter aligned with `#4` `OtaManifest.version_code`).
   - `created_epoch_s: u64`, `tile_count: u32`, `region_len: u16` + sanitized UTF-8 region name (`<= MAX_LABEL_BYTES = 64`).
2. **Tile Directory (`24` bytes/entry):**
   - Slippy tile ID `(z: u8, x: u32, y: u32)`, `offset: u32`, `payload_len: u32`, `tile_crc32: u32`.
   - Decoder enforces strictly contiguous, non-overlapping slices covering the exact body with zero duplicate `TileId`s and zero trailing bytes.
3. **Quantized Tile Payloads (`TILE_EXTENT = 4_096`):**
   - Layers ordered back-to-front: `FeatureLayer::{Water, Park, Road, Arterial, RouteOverlay, Label}`.
   - Precomputed per-feature local AABB verified against decoded vertices on load to prevent culling spoofing.
4. **Whole-Pack Footer (`4` bytes):**
   - Full-file IEEE CRC32 verified **before** trusting any directory count or offset.

### 1 GiB CMU Safety Limits
| Constant | Ceiling | Purpose |
| :--- | :--- | :--- |
| `MAX_PACK_BYTES` | `16 MiB` | Bounds single regional pack RAM |
| `MAX_TILES_PER_PACK` | `4,096` | Bounds directory decode work |
| `MAX_TILE_PAYLOAD_BYTES` | `512 KiB` | Prevents tile payload bombs |
| `MAX_FEATURES_PER_TILE` | `2,048` | Bounds per-tile decode & culling time |
| `MAX_VERTICES_PER_FEATURE` | `512` | Bounds polyline/polygon allocation |
| `MAX_TOTAL_VERTICES_PER_TILE` | `16,384` | Bounds decoded tile vertex footprint |
| `MAX_LABEL_BYTES` | `64` | Control-char-stripped UTF-8 labels |

---

## 3. Symlink-Safe Tile Store & Atomic OTA Hot-Swap (`store.rs`)

- **`read_pack_file_secure`:** Enforces absolute paths without `.` or `..`, validates membership under `DEFAULT_ALLOWED_MAP_ROOTS` (`/data/maps`, `/var/lib/greenlight/maps`, `/mnt/usb/maps`, `/run/greenlight/maps`), traverses step-by-step via `libc::openat(dir_fd, seg, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)` anchored at the allowed root FD (zero check-then-open symlink TOCTOU, matching `greenlight-boot`), verifies `fstat` `S_IFREG` + `st_dev == root_dev` on every directory and the `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC` leaf, uses fallible `try_reserve_exact`, and caps reads with `File::take(max_pack_bytes + 1)`.
- **Bounded LRU Cache:** `TileStore` keeps at most `max_cached_tiles` (`DEFAULT_MAX_CACHED_TILES = 64`, hard cap `512`) decoded `VectorTile` entries in RAM, verifying per-tile `tile_crc32` on every cache miss.
- **Atomic OTA Update (`apply_ota_pack_bytes` / `apply_ota_pack_file`):** Verifies whole-pack CRC32, monotonic anti-rollback `pack_version` (`OtaSwapPolicy`), and **every** tile's individual CRC32 + schema BEFORE replacing active state. Any verification failure leaves the live map 100% untouched.

---

## 4. Zero-Alloc 60 FPS 800×480 Viewport Culling (`cull.rs`, `madison.rs`)

- **`ViewportFrame::with_default_capacities()`** pre-allocates reusable `vertices` (`8,192`), `primitives` (`1,024`), inline-buffer `labels` (`64`, fixed `[u8; 64]` with zero `String` heap allocations), and `tile_scratch` (`25`).
- **`cull_into_viewport`:**
  - Projects heading-up rotated automotive cameras (`ViewportCamera::automotive_800x480`, lower-third `vehicle_anchor_y_frac = 0.68`) with automatic multi-zoom fallback scaling (`2^(camera.zoom - tile.z)`).
  - Enumerates visible tiles outward from the vehicle's own center tile via zero-allocation expanding Chebyshev rings (`r = 0, 1, 2, ...`) so zoomed-out fallback or wide viewports never starve the map around the vehicle cursor.
  - Performs fast 4-corner rotated AABB culling, rejects non-finite `NaN`/`Inf` camera centers, skips non-finite route vertices, de-overlaps screen-space labels (`>= 48 px`), projects active route polylines (`FeatureLayer::RouteOverlay`), and sorts back-to-front via zero-alloc `sort_unstable_by_key`.
- **Madison, WI Isthmus Fixture (`madison.rs`):**
  - `build_madison_isthmus_pack` / `build_madison_isthmus_store` encodes real WGS84 coordinates around the Wisconsin State Capitol (`MADISON_CAPITOL_COORD`), Lakes Mendota & Monona, Capitol Square / James Madison / Tenney / Law parks, E Washington Ave, John Nolen Dr, University Ave, Gorham/Johnson/Blair/State/Williamson streets, and landmarks across z14 + z15 tiles.
  - `madison_isthmus_sample_route()` provides a realistic 4-maneuver drive from John Nolen Dr -> S Blair St -> E Washington Ave -> N Pinckney St -> Wisconsin State Capitol.

---

## 5. Turn-by-Turn Guidance, Wake-for-Nav (`#1`) & CarPlay Arbitration (`#2`) (`guidance.rs`)

`GuidanceEngine` tracks GNSS progress along a validated `RoutePlan` and coordinates cleanly with `greenlight-hal`:

- **HAL HUD Output:** Emits coalesced `CarCommand::Hud(HudCommand::SetNavGuidance { active, maneuver, distance_m, road_name, speed_limit_kph })` on maneuver changes, step advances, off-route transitions, arrival, or `>= min_hud_update_distance_delta_m` (`5 m`) changes.
- **Wake-for-Nav Triggers (`#1`):** Emits one-shot-per-step `WakeForNavTrigger` with `WakeReason::NavigationManeuver` when crossing approach thresholds (`DEFAULT_WAKE_THRESHOLDS_M = [500, 150, 40] m`), advancing steps, triggering debounced off-route (`3` consecutive fixes `> 45 m` cross-track), or arriving — immune to GPS jitter spam.
- **FMVSS 111 Reverse Safety:** While `set_reverse_engaged(true)` is active, display wake triggers are suppressed because hardware Reverse already owns the LVDS panel, while route tracking remains continuous.
- **CarPlay `turnByTurn` Mutual Exclusion (`#2`):**
  - `yield_turn_by_turn_to_carplay()` switches `ResourceOwner::CarPlay`, clears native guidance, and suppresses native HUD/wake output **without** emitting `HudCommand::ClearHud` so CarPlay's active HUD arrow is never erased.
  - `start_route()` fails closed with `MapError::TurnByTurnOwnedByCarPlay` until `reclaim_turn_by_turn_for_native()` is called explicitly.
  - `cancel_route()` emits `HudCommand::ClearHud` ONLY when Native owned the HUD.
