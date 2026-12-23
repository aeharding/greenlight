use greenlight_compositor::{HudCommand, HudManeuver, ResourceOwner, WakeReason};
use greenlight_maps::{
    FeatureLayer, GeoCoord, GeometryKind, GpsFix, GuidanceConfig, GuidanceEngine, GuidanceState,
    MADISON_CAPITOL_COORD, MAX_TILES_PER_PACK, MAX_VISIBLE_TILES_PER_FRAME, MapError, MapPack,
    NavWakeKind, OtaSwapPolicy, RoutePlan, RouteStep, TILE_EXTENT, TileId, TileStore,
    TileStoreConfig, VectorFeature, VectorTile, ViewportCamera, ViewportFrame,
    build_madison_isthmus_pack, build_madison_isthmus_store, crc32_ieee, cull_into_viewport,
    decode_pack, encode_pack, enumerate_visible_tiles, fractional_tile_to_geo,
    geo_to_fractional_tile, geo_to_tile, geo_to_tile_local_u16, haversine_distance_m,
    initial_bearing_deg, madison_isthmus_sample_route, project_point_to_segment_m,
    read_pack_file_secure, signed_angle_delta_deg, tile_local_to_geo,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

static TMP_SEQ: AtomicUsize = AtomicUsize::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(tag: &str) -> Self {
        let id = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "greenlight_maps_test_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn patch_pack_crc(bytes: &mut [u8]) {
    let body_len = bytes.len() - 4;
    let crc = crc32_ieee(&bytes[..body_len]);
    bytes[body_len..].copy_from_slice(&crc.to_le_bytes());
}

// ── 1. Geodesy, Slippy-Tile Quantization & NaN Rejection ─────────────────────

#[test]
fn test_geodesy_slippy_tiles_and_nan_rejection() {
    assert!(GeoCoord::new(f64::NAN, -89.38).is_none());
    assert!(GeoCoord::new(43.07, f64::INFINITY).is_none());
    assert!(GeoCoord::new(90.0, 0.0).is_none());
    assert!(GeoCoord::new(43.07, 181.0).is_none());

    let cap = MADISON_CAPITOL_COORD;
    let (fx, fy) = geo_to_fractional_tile(cap, 15);
    let back = fractional_tile_to_geo(fx, fy, 15);
    assert!(haversine_distance_m(cap, back) < 0.01);

    let tile = geo_to_tile(cap, 15);
    let (lx, ly) = geo_to_tile_local_u16(cap, tile);
    let unq = tile_local_to_geo(tile, lx, ly);
    assert!(
        haversine_distance_m(cap, unq) < 1.0,
        "z15 4096-extent quantization must stay sub-meter"
    );

    // Bearings & angle deltas
    let north = GeoCoord::new(43.0847, -89.3841).unwrap();
    let east = GeoCoord::new(43.0747, -89.3700).unwrap();
    assert!((initial_bearing_deg(cap, north) - 0.0).abs() < 0.5);
    assert!((initial_bearing_deg(cap, east) - 90.0).abs() < 0.5);
    assert!((signed_angle_delta_deg(350.0, 10.0) - 20.0).abs() < 1e-6);
    assert!((signed_angle_delta_deg(10.0, 350.0) + 20.0).abs() < 1e-6);

    // Tangent-plane segment projection
    let mid = GeoCoord::new(43.0797, -89.3841).unwrap();
    let proj = project_point_to_segment_m(mid, cap, north);
    assert!(proj.distance_m < 0.5);
    assert!((proj.along_fraction - 0.5).abs() < 0.01);
}

// ── 2. Binary .glmap Format, IEEE CRC32 & Adversarial Corruption Matrix ──────

#[test]
fn test_glmap_binary_roundtrip_crc32_and_corrupt_pack_rejection() {
    // Standard IEEE 802.3 CRC32 test vector
    assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);

    let pack = build_madison_isthmus_pack(7);
    assert!(
        pack.tiles.len() >= 10,
        "expected multi-zoom Madison tile grid"
    );
    let encoded = encode_pack(&pack).expect("encode madison pack");
    assert!(
        encoded.len() < 32 * 1024,
        "expected compact pack (< 32 KiB), got {}",
        encoded.len()
    );

    let decoded = decode_pack(&encoded).expect("decode madison pack");
    assert_eq!(decoded, pack);

    // 1) Flipped bit in body -> PackCrcMismatch
    let mut bad_crc = encoded.clone();
    bad_crc[12] ^= 0x01;
    assert!(matches!(
        decode_pack(&bad_crc),
        Err(MapError::PackCrcMismatch { .. })
    ));

    // 2) Flipped bit in tile payload WITH recomputed outer pack CRC -> TileCrcMismatch
    let mut bad_tile_crc = encoded.clone();
    let last_payload_byte = bad_tile_crc.len() - 6;
    bad_tile_crc[last_payload_byte] ^= 0x80;
    patch_pack_crc(&mut bad_tile_crc);
    assert!(matches!(
        decode_pack(&bad_tile_crc),
        Err(MapError::TileCrcMismatch { .. })
    ));

    // 3) Truncated pack
    assert_eq!(decode_pack(&encoded[..20]), Err(MapError::Truncated));

    // 4) Bad magic
    let mut bad_magic = encoded.clone();
    bad_magic[0] = b'X';
    assert_eq!(decode_pack(&bad_magic), Err(MapError::InvalidMagic));

    // 5) Unsupported format version with valid CRC
    let mut bad_ver = encoded.clone();
    bad_ver[4..6].copy_from_slice(&2u16.to_le_bytes());
    patch_pack_crc(&mut bad_ver);
    assert_eq!(decode_pack(&bad_ver), Err(MapError::UnsupportedVersion(2)));

    // 6) Non-zero reserved flags with valid CRC
    let mut bad_flags = encoded.clone();
    bad_flags[6..8].copy_from_slice(&1u16.to_le_bytes());
    patch_pack_crc(&mut bad_flags);
    assert_eq!(decode_pack(&bad_flags), Err(MapError::NonZeroReserved));

    // 7) Trailing garbage bytes with valid outer CRC
    let mut trailing = encoded.clone();
    trailing.insert(trailing.len() - 4, 0xFF);
    patch_pack_crc(&mut trailing);
    assert_eq!(decode_pack(&trailing), Err(MapError::TrailingBytes(1)));

    // 8) Excessive tile_count (> MAX_TILES_PER_PACK) with valid outer CRC
    let mut bomb = encoded.clone();
    let huge_tiles = (MAX_TILES_PER_PACK as u32) + 1;
    bomb[24..28].copy_from_slice(&huge_tiles.to_le_bytes());
    patch_pack_crc(&mut bomb);
    assert_eq!(
        decode_pack(&bomb),
        Err(MapError::LimitExceeded("MAX_TILES_PER_PACK"))
    );

    // 9) Out-of-extent vertex rejected at feature construction
    assert!(matches!(
        VectorFeature::new(
            FeatureLayer::Road,
            GeometryKind::Polyline,
            12,
            3,
            vec![(0, 0), (TILE_EXTENT + 1, 100)],
            None,
        ),
        Err(MapError::InvalidFeature(_))
    ));
}

// ── 3. Secure TileStore, Symlink/FIFO Defenses, Bounded LRU & Atomic OTA ─────

#[test]
fn test_secure_tile_store_symlinks_fifo_lru_and_atomic_ota_hotswap() {
    let tmp = TempDir::new("store_ota");
    let maps_dir = tmp.path().join("maps");
    let outside_dir = tmp.path().join("outside");
    fs::create_dir_all(&maps_dir).unwrap();
    fs::create_dir_all(&outside_dir).unwrap();

    let v1_bytes = encode_pack(&build_madison_isthmus_pack(1)).unwrap();
    let v2_bytes = encode_pack(&build_madison_isthmus_pack(2)).unwrap();

    let v1_path = maps_dir.join("madison_v1.glmap");
    let v2_path = maps_dir.join("madison_v2.glmap");
    let outside_path = outside_dir.join("secret.glmap");
    fs::write(&v1_path, &v1_bytes).unwrap();
    fs::write(&v2_path, &v2_bytes).unwrap();
    fs::write(&outside_path, &v2_bytes).unwrap();

    // Production config MUST reject host temp path
    assert!(matches!(
        read_pack_file_secure(&v1_path, &TileStoreConfig::mazda_default()),
        Err(MapError::PermissionDenied(_))
    ));

    // Traversal '..' rejected
    let cfg = TileStoreConfig::for_test_root(&maps_dir);
    let trav = maps_dir.join("..").join("maps").join("madison_v1.glmap");
    assert!(matches!(
        read_pack_file_secure(&trav, &cfg),
        Err(MapError::PermissionDenied(_))
    ));

    // Tight max_pack_bytes rejected without full allocation
    let mut tiny_cfg = cfg.clone();
    tiny_cfg.max_pack_bytes = 128;
    assert!(matches!(
        read_pack_file_secure(&v1_path, &tiny_cfg),
        Err(MapError::PackTooLarge { .. })
    ));

    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        // Leaf symlink rejected via O_NOFOLLOW
        let sym_leaf = maps_dir.join("leaf_escape.glmap");
        symlink(&outside_path, &sym_leaf).unwrap();
        assert!(matches!(
            read_pack_file_secure(&sym_leaf, &cfg),
            Err(MapError::PermissionDenied(_))
        ));

        // Intermediate directory symlink beneath allowed root rejected
        let sym_dir = maps_dir.join("escape_dir");
        symlink(&outside_dir, &sym_dir).unwrap();
        assert!(matches!(
            read_pack_file_secure(&sym_dir.join("secret.glmap"), &cfg),
            Err(MapError::PermissionDenied(_))
        ));

        // Live FIFO rejected immediately without hanging (O_NONBLOCK + fstat S_IFREG)
        let fifo_path = maps_dir.join("trap.glmap");
        let c_fifo = std::ffi::CString::new(fifo_path.to_str().unwrap()).unwrap();
        assert_eq!(unsafe { libc::mkfifo(c_fifo.as_ptr(), 0o600) }, 0);
        assert!(matches!(
            read_pack_file_secure(&fifo_path, &cfg),
            Err(MapError::PermissionDenied(_))
        ));
    }

    // Load v1 with tiny LRU cap = 2 tiles and prove eviction keeps cache strictly bounded
    let mut lru_cfg = cfg.clone();
    lru_cfg.max_cached_tiles = 2;
    let mut store = TileStore::from_file(&v1_path, &lru_cfg).expect("load v1 store");
    assert_eq!(store.pack_version(), 1);
    assert_eq!(store.region_name(), "Madison WI Isthmus");
    store.verify_all_tiles().expect("all v1 tiles valid");

    let pack_v1 = build_madison_isthmus_pack(1);
    for id in pack_v1.tiles.keys().copied().take(5) {
        assert!(store.get_or_load_tile(id).unwrap().is_some());
        assert!(store.cached_tile_count() <= 2);
    }
    assert!(store.cache_evictions() >= 3);

    // Corrupt OTA pack MUST fail atomically without modifying active v1 store
    let mut bad_ota = v2_bytes.clone();
    bad_ota[15] ^= 0xFF;
    assert!(matches!(
        store.apply_ota_pack_bytes(
            bad_ota,
            OtaSwapPolicy {
                require_strictly_newer: true
            }
        ),
        Err(MapError::PackCrcMismatch { .. })
    ));
    assert_eq!(store.pack_version(), 1);
    assert_eq!(store.ota_swaps_applied(), 0);

    // Valid OTA v2 upgrade succeeds atomically
    let swapped_ver = store
        .apply_ota_pack_file(
            &v2_path,
            &cfg,
            OtaSwapPolicy {
                require_strictly_newer: true,
            },
        )
        .expect("atomic OTA v2 upgrade");
    assert_eq!(swapped_ver, 2);
    assert_eq!(store.pack_version(), 2);
    assert_eq!(store.ota_swaps_applied(), 1);
    assert_eq!(
        store.cached_tile_count(),
        0,
        "stale v1 cache cleared on swap"
    );

    // Rollback attempt back to v1 strictly rejected!
    assert_eq!(
        store.apply_ota_pack_file(&v1_path, &cfg, OtaSwapPolicy::default()),
        Err(MapError::RollbackRejected {
            current_version: 2,
            candidate_version: 1
        })
    );
    assert_eq!(store.pack_version(), 2);
}

// ── 4. 60 FPS 800×480 Viewport Culling & Zero-Alloc Hot Loop Proof ───────────

#[test]
fn test_madison_isthmus_60fps_800x480_culling_and_zero_alloc_hot_loop() {
    let mut store = build_madison_isthmus_store(1).expect("madison store");
    let loaded = store.preload_zoom(15).expect("preload z15");
    assert!(loaded > 0);
    let route = madison_isthmus_sample_route();

    let mut frame = ViewportFrame::with_default_capacities();
    let initial_caps = frame.capacities();

    // Simulate 600 consecutive frames (10 s @ 60 fps) panning & rotating across Madison Isthmus
    let mut saw_water = false;
    let mut saw_park = false;
    let mut saw_arterial = false;
    let mut saw_road = false;
    let mut saw_route = false;
    let mut saw_labels = false;

    for tick in 0..600u32 {
        let t = f64::from(tick) / 599.0;
        let lat = 43.0630 + t * (43.0765 - 43.0630);
        let lon = -89.3775 + t * (-89.3845 + 89.3775);
        let heading = (tick as f32 * 0.6) % 360.0;
        let cam = ViewportCamera::automotive_800x480(GeoCoord::new(lat, lon).unwrap(), 15, heading);

        cull_into_viewport(&mut store, &cam, Some(&route.polyline), &mut frame).unwrap();

        // Zero heap reallocations guaranteed on every single frame!
        assert_eq!(
            frame.capacities(),
            initial_caps,
            "allocation occurred on frame {tick}"
        );
        assert!(frame.stats.tiles_hit > 0);
        assert!(frame.stats.features_emitted > 0);

        // Verify strict back-to-front painter's ordering & finite screen coords
        for pair in frame.primitives.windows(2) {
            assert!(pair[0].layer <= pair[1].layer);
        }
        for prim in &frame.primitives {
            match prim.layer {
                FeatureLayer::Water => saw_water = true,
                FeatureLayer::Park => saw_park = true,
                FeatureLayer::Arterial => saw_arterial = true,
                FeatureLayer::Road => saw_road = true,
                FeatureLayer::RouteOverlay => saw_route = true,
                FeatureLayer::Label => {}
            }
            for v in frame.primitive_vertices(prim) {
                assert!(v.x.is_finite() && v.y.is_finite());
            }
        }

        // Verify label bezel safety & non-overlap spacing
        if !frame.labels.is_empty() {
            saw_labels = true;
        }
        for (i, a) in frame.labels.iter().enumerate() {
            assert!(!a.as_str().is_empty());
            assert!((24.0..=776.0).contains(&a.x));
            assert!((20.0..=460.0).contains(&a.y));
            for b in &frame.labels[i + 1..] {
                let d = (a.x - b.x).hypot(a.y - b.y);
                assert!(
                    d >= 47.9,
                    "labels overlapped: '{}' & '{}' dist={d}",
                    a.as_str(),
                    b.as_str()
                );
            }
        }
    }

    assert!(saw_water && saw_park && saw_arterial && saw_road && saw_route && saw_labels);

    // Multi-zoom fallback (z16 scales z15 tiles; NaN heading sanitized cleanly)
    let zoom16_cam = ViewportCamera {
        center: MADISON_CAPITOL_COORD,
        zoom: 16,
        heading_deg: f32::NAN,
        width_px: 800,
        height_px: 480,
        vehicle_anchor_y_frac: f32::INFINITY,
        night_mode: true,
    };
    cull_into_viewport(&mut store, &zoom16_cam, Some(&route.polyline), &mut frame).unwrap();
    assert_eq!(frame.stats.tile_zoom_used, 15);
    assert!(frame.stats.features_emitted > 0);

    // Verify off-screen feature culling actually rejects far-away tiles/features
    let empty_tile = TileId::new(15, 0, 0).unwrap();
    let mut single_tiles = BTreeMap::new();
    single_tiles.insert(
        empty_tile,
        VectorTile {
            id: empty_tile,
            features: vec![
                VectorFeature::new(
                    FeatureLayer::Road,
                    GeometryKind::Polyline,
                    10,
                    3,
                    vec![(100, 100), (200, 200)],
                    None,
                )
                .unwrap(),
            ],
        },
    );
    let far_bytes = encode_pack(&MapPack {
        region_name: "Far".into(),
        pack_version: 1,
        created_epoch_s: 1,
        tiles: single_tiles,
    })
    .unwrap();
    let mut far_store = TileStore::from_pack_bytes(far_bytes, 8).unwrap();
    let mad_cam = ViewportCamera::automotive_800x480(MADISON_CAPITOL_COORD, 15, 0.0);
    cull_into_viewport(&mut far_store, &mad_cam, None, &mut frame).unwrap();
    assert_eq!(frame.stats.tiles_hit, 0);
    assert_eq!(frame.stats.features_emitted, 0);
}

// ── 5. Turn-by-Turn Madison Route, HudCommand, Wake-for-Nav & Off-Route ──────

fn lerp_coord(a: GeoCoord, b: GeoCoord, t: f64) -> GeoCoord {
    GeoCoord {
        lat_deg: a.lat_deg + (b.lat_deg - a.lat_deg) * t,
        lon_deg: a.lon_deg + (b.lon_deg - a.lon_deg) * t,
    }
}

#[test]
fn test_turn_by_turn_madison_route_hud_wake_for_nav_off_route_and_arrival() {
    let route = madison_isthmus_sample_route();
    let mut engine = GuidanceEngine::new(GuidanceConfig::default());

    let start = engine
        .start_route(route.clone())
        .expect("start madison route");
    assert_eq!(start.state, GuidanceState::Navigating);
    assert_eq!(start.current_step_index, 0);
    assert!(matches!(
        start.hud_command,
        Some(HudCommand::SetNavGuidance {
            active: true,
            maneuver: HudManeuver::Left,
            speed_limit_kph: Some(70),
            ..
        })
    ));

    // Reject invalid NaN GPS fix cleanly
    let bad_fix = GpsFix {
        coord: route.polyline[0],
        speed_mps: f32::NAN,
        heading_deg: 0.0,
        horizontal_accuracy_m: 3.0,
        timestamp_ms: 1_000,
    };
    assert!(engine.on_gps_fix(bad_fix).is_err());

    // Drive along segment 0->3 (John Nolen Dr northbound -> S Blair St) watching 500m / 150m / 40m
    // Wake-for-Nav triggers fire ONCE each!
    let mut ts = 1_000u64;
    let mut wake_thresholds_seen = Vec::new();
    for seg in 0..3 {
        for sub in 0..25 {
            let pt = lerp_coord(
                route.polyline[seg],
                route.polyline[seg + 1],
                f64::from(sub) / 25.0,
            );
            ts += 500;
            let upd = engine
                .on_gps_fix(GpsFix::new(pt, 15.0, 350.0, 3.0, ts).unwrap())
                .unwrap();
            if upd.current_step_index == 0
                && let Some(wake) = upd.wake_trigger
            {
                assert_eq!(wake.reason, WakeReason::NavigationManeuver);
                if let NavWakeKind::ApproachThreshold { threshold_m } = wake.kind {
                    wake_thresholds_seen.push(threshold_m);
                }
            }
        }
    }
    assert_eq!(wake_thresholds_seen, vec![500, 150, 40]);

    // Step should now advance cleanly onto Step 1 (Left onto E Washington Ave)
    ts += 500;
    let at_blair = engine
        .on_gps_fix(GpsFix::new(route.polyline[3], 10.0, 330.0, 3.0, ts).unwrap())
        .unwrap();
    assert_eq!(at_blair.current_step_index, 1);
    assert_eq!(at_blair.road_name.as_deref(), Some("E Washington Ave"));

    // Regressive timestamp fix must be ignored without corrupting state
    let stale = engine
        .on_gps_fix(GpsFix::new(route.polyline[0], 10.0, 0.0, 3.0, ts - 100).unwrap())
        .unwrap();
    assert_eq!(stale.hud_command, None);
    assert_eq!(stale.wake_trigger, None);

    // Off-route debounce: 2 bad fixes do NOT trigger OffRoute; 3rd triggers OffRoute + Wake!
    let far_off = GeoCoord::new(43.0748, -89.3700).unwrap(); // ~700 m east of S Blair St
    for i in 0..3 {
        ts += 1_000;
        let upd = engine
            .on_gps_fix(GpsFix::new(far_off, 10.0, 90.0, 4.0, ts).unwrap())
            .unwrap();
        if i < 2 {
            assert_eq!(upd.state, GuidanceState::Navigating);
        } else {
            assert_eq!(upd.state, GuidanceState::OffRoute);
            assert!(matches!(
                upd.hud_command,
                Some(HudCommand::SetNavGuidance {
                    maneuver: HudManeuver::OffRoute,
                    ..
                })
            ));
            assert_eq!(
                upd.wake_trigger.as_ref().map(|w| w.kind),
                Some(NavWakeKind::OffRouteAlert)
            );
        }
    }

    // Returning back onto S Blair St recovers cleanly to Navigating and refreshes HUD
    ts += 1_000;
    let recovered = engine
        .on_gps_fix(GpsFix::new(route.polyline[4], 10.0, 330.0, 3.0, ts).unwrap())
        .unwrap();
    assert_eq!(recovered.state, GuidanceState::Navigating);
    assert!(matches!(
        recovered.hud_command,
        Some(HudCommand::SetNavGuidance {
            maneuver: HudManeuver::Left,
            ..
        })
    ));

    // Continue through E Washington Ave -> N Pinckney St -> Arrive at Capitol Square!
    for &pt in &route.polyline[5..] {
        ts += 1_000;
        let _ = engine
            .on_gps_fix(GpsFix::new(pt, 8.0, 260.0, 3.0, ts).unwrap())
            .unwrap();
    }
    assert_eq!(engine.state(), GuidanceState::Arrived);

    // Dismissing arrival emits ClearHud because Native owned HUD
    assert_eq!(engine.cancel_route(), Some(HudCommand::ClearHud));
    assert_eq!(engine.state(), GuidanceState::Idle);
    // Repeated cancel does NOT spam ClearHud
    assert_eq!(engine.cancel_route(), None);
}

// ── 6. CarPlay turnByTurn Mutual Exclusion & FMVSS 111 Reverse Suppression ───

#[test]
fn test_carplay_turn_by_turn_mutual_exclusion_and_fmvss111_reverse_wake_suppression() {
    let route = madison_isthmus_sample_route();
    let mut engine = GuidanceEngine::default();
    engine.start_route(route.clone()).unwrap();

    // CarPlay takes turnByTurn ownership (#2 mutual exclusion)
    engine.yield_turn_by_turn_to_carplay();
    assert_eq!(engine.turn_by_turn_owner(), ResourceOwner::CarPlay);
    assert_eq!(engine.state(), GuidanceState::YieldedToCarPlay);
    assert!(engine.active_route().is_none());

    // Starting native route while CarPlay owns turnByTurn MUST fail closed
    assert_eq!(
        engine.start_route(route.clone()),
        Err(MapError::TurnByTurnOwnedByCarPlay)
    );
    // Cancelling while yielded MUST NOT emit ClearHud (never clobber CarPlay's HUD!)
    assert_eq!(engine.cancel_route(), None);

    // GPS fixes while yielded emit ZERO HUD commands & ZERO wake triggers
    let noop = engine
        .on_gps_fix(GpsFix::new(route.polyline[2], 12.0, 0.0, 3.0, 2_000).unwrap())
        .unwrap();
    assert_eq!(noop.hud_command, None);
    assert_eq!(noop.wake_trigger, None);

    // Reclaim ownership for Native -> Idle (no auto-hijack)
    engine.reclaim_turn_by_turn_for_native();
    assert_eq!(engine.turn_by_turn_owner(), ResourceOwner::Native);
    assert_eq!(engine.state(), GuidanceState::Idle);

    // FMVSS 111 Reverse: suppress Wake-for-Nav triggers while Reverse owns the display
    let short_poly = vec![
        GeoCoord::new(43.0700, -89.3790).unwrap(),
        GeoCoord::new(43.0731, -89.3775).unwrap(), // ~365 m away
    ];
    let short_route = RoutePlan::new(
        "rev-test",
        "Blair St",
        short_poly.clone(),
        vec![RouteStep {
            maneuver: HudManeuver::Right,
            road_name: "S Blair St".into(),
            target_coord: short_poly[1],
            polyline_end_idx: 1,
            speed_limit_kph: Some(40),
        }],
    )
    .unwrap();
    engine.start_route(short_route).unwrap();

    engine.set_reverse_engaged(true);
    let mid_rev = lerp_coord(short_poly[0], short_poly[1], 0.65); // ~128 m from turn (< 150 m)
    let upd_rev = engine
        .on_gps_fix(GpsFix::new(mid_rev, 5.0, 15.0, 3.0, 5_000).unwrap())
        .unwrap();
    assert!(upd_rev.distance_to_maneuver_m < 150);
    assert_eq!(
        upd_rev.wake_trigger, None,
        "FMVSS 111 Reverse must suppress display wake triggers"
    );

    // Disengage Reverse while STILL inside 150 m threshold -> P2-1 verifies the unlatched 150 m
    // Wake-for-Nav trigger is immediately delivered rather than silently swallowed!
    engine.set_reverse_engaged(false);
    let after_rev = engine
        .on_gps_fix(GpsFix::new(mid_rev, 5.0, 15.0, 3.0, 5_500).unwrap())
        .unwrap();
    assert_eq!(
        after_rev.wake_trigger.as_ref().map(|w| (w.reason, w.kind)),
        Some((
            WakeReason::NavigationManeuver,
            NavWakeKind::ApproachThreshold { threshold_m: 150 }
        ))
    );

    // Crossing 40 m threshold next fires cleanly!
    let near_turn = lerp_coord(short_poly[0], short_poly[1], 0.90); // ~36 m from turn (< 40 m)
    let upd_fwd = engine
        .on_gps_fix(GpsFix::new(near_turn, 5.0, 15.0, 3.0, 6_000).unwrap())
        .unwrap();
    assert_eq!(
        upd_fwd.wake_trigger.as_ref().map(|w| (w.reason, w.kind)),
        Some((
            WakeReason::NavigationManeuver,
            NavWakeKind::ApproachThreshold { threshold_m: 40 }
        ))
    );
}

// ── 7. Audit Regressions: P0-1 CurDir/Nested openat, P1-1 Chebyshev Rings, P1-2 NaN GeoCoord ──

#[test]
fn test_audit_regressions_p0_1_openat_p1_1_zoomed_out_center_tile_p1_2_nan_geocoord() {
    // 1) P0-1: nested subdirectories open cleanly via openat while '.' (CurDir) is rejected
    let tmp = TempDir::new("openat_nested");
    let maps_dir = tmp.path().join("maps");
    let nested = maps_dir.join("us/wi");
    fs::create_dir_all(&nested).unwrap();
    let pack_bytes = encode_pack(&build_madison_isthmus_pack(1)).unwrap();
    let pack_path = nested.join("madison.glmap");
    fs::write(&pack_path, &pack_bytes).unwrap();

    let cfg = TileStoreConfig::for_test_root(&maps_dir);
    assert_eq!(
        read_pack_file_secure(&pack_path, &cfg).expect("nested valid pack"),
        pack_bytes
    );
    let curdir_path = PathBuf::from(format!("{}/./us/wi/madison.glmap", maps_dir.display()));
    assert!(matches!(
        read_pack_file_secure(&curdir_path, &cfg),
        Err(MapError::PermissionDenied(_))
    ));

    // 2) P1-1: zoomed-out fallback (z11, z12, z13 against z14/z15 Madison pack) MUST ALWAYS put
    // the vehicle's own center tile FIRST and render Madison Isthmus features without starving!
    let mut store = build_madison_isthmus_store(1).unwrap();
    let mut frame = ViewportFrame::with_default_capacities();
    let expected_z14_center = geo_to_tile(MADISON_CAPITOL_COORD, 14);
    let mut tile_list = Vec::with_capacity(MAX_VISIBLE_TILES_PER_FRAME);

    for zoom in [11u8, 12u8, 13u8] {
        let cam = ViewportCamera::automotive_800x480(MADISON_CAPITOL_COORD, zoom, 45.0);
        enumerate_visible_tiles(&cam, 14, &mut tile_list);
        assert_eq!(
            tile_list.first().copied(),
            Some(expected_z14_center),
            "zoom {zoom} must enumerate vehicle center tile first"
        );
        // Verify uniqueness (no duplicate tiles in Chebyshev ring enumeration)
        let unique: std::collections::BTreeSet<TileId> = tile_list.iter().copied().collect();
        assert_eq!(
            unique.len(),
            tile_list.len(),
            "Chebyshev ring produced duplicate tiles"
        );
        assert!(tile_list.len() <= MAX_VISIBLE_TILES_PER_FRAME);

        cull_into_viewport(&mut store, &cam, None, &mut frame).unwrap();
        assert_eq!(frame.stats.tile_zoom_used, 14);
        assert!(
            frame.stats.tiles_hit > 0,
            "zoom {zoom} must hit Madison tiles"
        );
        assert!(
            frame.stats.features_emitted > 0,
            "zoom {zoom} must render features around Capitol Square"
        );
    }

    // 3) P1-2: Unsanitized NaN/Inf GeoCoord (pub fields / Deserialize) safely guarded everywhere
    let nan_coord = GeoCoord {
        lat_deg: f64::NAN,
        lon_deg: f64::INFINITY,
    };
    let (fx, fy) = geo_to_fractional_tile(nan_coord, 15);
    assert!(fx.is_finite() && fy.is_finite());
    assert!(haversine_distance_m(nan_coord, MADISON_CAPITOL_COORD).is_finite());
    let bad_proj =
        project_point_to_segment_m(nan_coord, MADISON_CAPITOL_COORD, MADISON_CAPITOL_COORD);
    assert!(bad_proj.distance_m.is_finite());

    let nan_cam = ViewportCamera {
        center: nan_coord,
        zoom: 15,
        heading_deg: 0.0,
        width_px: 800,
        height_px: 480,
        vehicle_anchor_y_frac: 0.68,
        night_mode: true,
    };
    assert!(matches!(
        cull_into_viewport(&mut store, &nan_cam, None, &mut frame),
        Err(MapError::InvalidRoute(_))
    ));

    // Route overlay with embedded NaN point skips bad points without corrupting valid vertices
    let good_cam = ViewportCamera::automotive_800x480(MADISON_CAPITOL_COORD, 15, 0.0);
    let dirty_route = [
        MADISON_CAPITOL_COORD,
        nan_coord,
        GeoCoord::new(43.0764, -89.3798).unwrap(),
    ];
    cull_into_viewport(&mut store, &good_cam, Some(&dirty_route), &mut frame).unwrap();
    let route_prim = frame
        .primitives
        .iter()
        .find(|p| p.layer == FeatureLayer::RouteOverlay)
        .expect("valid points of dirty route still project cleanly");
    assert_eq!(route_prim.vertex_len, 2);
    for v in frame.primitive_vertices(route_prim) {
        assert!(v.x.is_finite() && v.y.is_finite());
    }
}

#[test]
fn test_madison_tile_clipped_polygons_have_zero_folded_corners_or_self_intersections() {
    fn orient(a: (u16, u16), b: (u16, u16), c: (u16, u16)) -> i64 {
        (i64::from(b.0) - i64::from(a.0)) * (i64::from(c.1) - i64::from(a.1))
            - (i64::from(b.1) - i64::from(a.1)) * (i64::from(c.0) - i64::from(a.0))
    }
    fn strict_cross(a: (u16, u16), b: (u16, u16), c: (u16, u16), d: (u16, u16)) -> bool {
        let o1 = orient(a, b, c);
        let o2 = orient(a, b, d);
        let o3 = orient(c, d, a);
        let o4 = orient(c, d, b);
        ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))
    }

    let pack = build_madison_isthmus_pack(1);
    let mut polygon_count = 0usize;
    let mut polyline_count = 0usize;
    for (tile_id, tile) in &pack.tiles {
        for feat in &tile.features {
            match feat.kind {
                GeometryKind::Polygon => {
                    polygon_count += 1;
                    let v = &feat.vertices;
                    assert!(v.len() >= 3, "tile {tile_id:?} polygon has < 3 verts");
                    // Zero consecutive duplicate vertices (and wrap-around duplicate)
                    for i in 0..v.len() {
                        assert_ne!(
                            v[i],
                            v[(i + 1) % v.len()],
                            "tile {tile_id:?} polygon has consecutive duplicate vertex {:?}",
                            v[i]
                        );
                    }
                    // Strictly non-zero area
                    let mut area2: i64 = 0;
                    for i in 0..v.len() {
                        let a = v[i];
                        let b = v[(i + 1) % v.len()];
                        area2 += i64::from(a.0) * i64::from(b.1) - i64::from(b.0) * i64::from(a.1);
                    }
                    assert!(area2.abs() >= 4, "tile {tile_id:?} polygon has zero area");
                    // Zero strict self-intersections between non-adjacent edges!
                    for i in 0..v.len() {
                        let a = v[i];
                        let b = v[(i + 1) % v.len()];
                        for j in (i + 2)..v.len() {
                            if i == 0 && j + 1 == v.len() {
                                continue;
                            }
                            let c = v[j];
                            let d = v[(j + 1) % v.len()];
                            assert!(
                                !strict_cross(a, b, c, d),
                                "tile {tile_id:?} polygon self-intersects between ({a:?}->{b:?}) and ({c:?}->{d:?})"
                            );
                        }
                    }
                }
                GeometryKind::Polyline => {
                    polyline_count += 1;
                    assert!(feat.vertices.len() >= 2);
                }
                GeometryKind::Point => {
                    assert!(!feat.vertices.is_empty());
                }
            }
        }
    }
    assert!(
        polygon_count >= 10,
        "expected clipped lake/park polygons across tiles"
    );
    assert!(
        polyline_count >= 20,
        "expected clipped road/arterial polylines across tiles"
    );
}

#[test]
fn test_long_route_start_clamps_finite_eta() {
    // Long transcontinental route ETA stays finite and non-zero.
    let poly = vec![
        GeoCoord::new(43.0747, -89.3841).unwrap(),
        GeoCoord::new(34.0522, -118.2437).unwrap(),
    ];
    let plan = RoutePlan::new(
        "long-route",
        "Los Angeles",
        poly.clone(),
        vec![RouteStep {
            maneuver: HudManeuver::Straight,
            road_name: "US-151".into(),
            target_coord: poly[1],
            polyline_end_idx: 1,
            speed_limit_kph: None,
        }],
    )
    .expect("valid long route");
    let mut eng = GuidanceEngine::default();
    let upd = eng.start_route(plan).expect("start long route");
    assert!(upd.eta_seconds > 10_000 && upd.eta_seconds < u32::MAX);
}
