//! `greenlight-persist` CLI — Removable SD/USB Persistent State & Key Vault Tool.
//!
//! Subcommands:
//!   status           Show detected storage mode (Removable vs InMemory), settings & vaults (zero writes)
//!   restore          Restore BlueZ & CarPlay/HomeKit key vaults into volatile runtime dirs (zero SD writes)
//!   sync             Atomically sync changed BlueZ & CarPlay/HomeKit vaults to removable storage
//!   quiesce          Flush dirty vaults + syncfs + MS_REMOUNT|MS_RDONLY for 0.41 s ACC-OFF cut
//!   wifi-psk         Ensure/persist a per-car CSPRNG CarPlay Wi-Fi WPA2-PSK passphrase (`0600`)
//!   settings show    Print current validated UserSettings JSON (zero writes)
//!   settings reset   Reset UserSettings to clean defaults and persist atomically

use greenlight_persist::{
    AccessMode, Boot1Policy, Boot1Store, DEFAULT_ACC_OFF_QUIESCE_BUDGET, DEFAULT_BLUEZ_RUNTIME_DIR,
    DEFAULT_CARPLAY_RUNTIME_DIR, DEFAULT_MESA_BUILD_ID, DEFAULT_MESA_SHADER_CACHE_DIR,
    DiscoveryConfig, PersistConfig, PersistManager, StorageMode, StoragePolicy, VaultBinding,
    VaultRestoreOutcome, VaultSyncOutcome, atomic_write_file, generate_wpa2_passphrase,
    native_storage_platform, validate_wpa2_passphrase, zeroize_string,
};
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::{Duration, Instant};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if matches!(args[0].as_str(), "-V" | "--version") {
        println!("greenlight-persist {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    let code = match args[0].as_str() {
        "status" => cmd_status(&args[1..]),
        "restore" => cmd_restore(&args[1..]),
        "sync" => cmd_sync(&args[1..]),
        "quiesce" => cmd_quiesce(&args[1..]),
        "wifi-psk" => cmd_wifi_psk(&args[1..]),
        "settings" => cmd_settings(&args[1..]),
        other => {
            eprintln!("error: unknown subcommand `{other}`\n");
            print_usage();
            1
        }
    };
    ExitCode::from(code as u8)
}

fn print_usage() {
    println!(
        "\
greenlight-persist {} — Crash-Safe Removable SD/USB Persistence (Zero Internal Flash Writes)

USAGE:
  greenlight-persist status   [OPTIONS]
  greenlight-persist restore  [OPTIONS]
  greenlight-persist sync     [OPTIONS]
  greenlight-persist quiesce  [OPTIONS] [--budget-ms <MS>]
  greenlight-persist wifi-psk [OPTIONS] [--out <FILE>]
  greenlight-persist settings show|reset [OPTIONS]

OPTIONS:
  --data-dir <DIR>       Explicit data directory (validated removable unless --explicit-dir)
  --explicit-dir         Allow non-removable/desktop directory (for dev/sim/tests)
  --bluez-dir <DIR>      Live BlueZ runtime dir (default: {DEFAULT_BLUEZ_RUNTIME_DIR})
  --carplay-dir <DIR>    Live CarPlay/HomeKit key dir (default: {DEFAULT_CARPLAY_RUNTIME_DIR})
  --no-auto-mount        Do not auto-mount unmounted /dev/sd* removable partitions
  --budget-ms <MS>       ACC-OFF quiesce flush budget in ms (default: 250; power cut at 410 ms)
  --out <FILE>           (wifi-psk) Atomically write 0600 passphrase file instead of stdout
  --boot1 <DEV>          Raw /dev/mmcblk0boot1 A/B store (strict HardwareBoot1Only guard)
  --boot1-image <FILE>   Explicit boot1 image file (tests/offline inspection only)
  --shader-dir <DIR>     Mesa 24.0.9 shader cache dir (default: {DEFAULT_MESA_SHADER_CACHE_DIR})
  --wifi-psk-out <FILE>  (boot1 restore) Write restored 0600 Wi-Fi PSK to FILE
  --timezone-out <FILE>  (boot1 restore) Write restored POSIX timezone to FILE
  --build-id <STR>       Mesa build ID for GLM1 cache validation (default: {DEFAULT_MESA_BUILD_ID})

ENVIRONMENT:
  GREENLIGHT_DATA_DIR    Default for --data-dir if set",
        env!("CARGO_PKG_VERSION")
    );
}

struct CommonOpts {
    cfg: PersistConfig,
    budget: Duration,
    out_file: Option<PathBuf>,
    boot1_target: Option<(PathBuf, Boot1Policy)>,
    shader_dir: Option<PathBuf>,
    wifi_psk_out: Option<PathBuf>,
    timezone_out: Option<PathBuf>,
    mesa_build_id: String,
    bluez_dir: PathBuf,
    carplay_dir: PathBuf,
}

fn parse_common(
    args: &[String],
    allow_budget: bool,
    allow_out: bool,
    access_mode: AccessMode,
    default_auto_mount: bool,
) -> Result<CommonOpts, String> {
    let mut data_dir = std::env::var("GREENLIGHT_DATA_DIR")
        .ok()
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    let mut explicit_dir = false;
    let mut bluez_dir = PathBuf::from(DEFAULT_BLUEZ_RUNTIME_DIR);
    let mut carplay_dir = PathBuf::from(DEFAULT_CARPLAY_RUNTIME_DIR);
    let mut allow_auto_mount = default_auto_mount;
    let mut budget = DEFAULT_ACC_OFF_QUIESCE_BUDGET;
    let mut out_file = None;
    let mut boot1_target: Option<(PathBuf, Boot1Policy)> = None;
    let mut shader_dir: Option<PathBuf> = None;
    let mut wifi_psk_out: Option<PathBuf> = None;
    let mut timezone_out: Option<PathBuf> = None;
    let mut mesa_build_id = DEFAULT_MESA_BUILD_ID.to_string();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--data-dir" => data_dir = Some(PathBuf::from(next_val(args, &mut i, "--data-dir")?)),
            "--explicit-dir" => explicit_dir = true,
            "--bluez-dir" => bluez_dir = PathBuf::from(next_val(args, &mut i, "--bluez-dir")?),
            "--carplay-dir" => {
                carplay_dir = PathBuf::from(next_val(args, &mut i, "--carplay-dir")?)
            }
            "--no-auto-mount" => allow_auto_mount = false,
            "--boot1" => {
                let dev = PathBuf::from(next_val(args, &mut i, "--boot1")?);
                boot1_target = Some((dev, Boot1Policy::HardwareBoot1Only));
            }
            "--boot1-image" => {
                let img = PathBuf::from(next_val(args, &mut i, "--boot1-image")?);
                boot1_target = Some((img, Boot1Policy::ExplicitImageFile));
            }
            "--shader-dir" => {
                shader_dir = Some(PathBuf::from(next_val(args, &mut i, "--shader-dir")?));
            }
            "--wifi-psk-out" => {
                wifi_psk_out = Some(PathBuf::from(next_val(args, &mut i, "--wifi-psk-out")?));
            }
            "--timezone-out" => {
                timezone_out = Some(PathBuf::from(next_val(args, &mut i, "--timezone-out")?));
            }
            "--build-id" => {
                mesa_build_id = next_val(args, &mut i, "--build-id")?;
            }
            "--budget-ms" if allow_budget => {
                let raw = next_val(args, &mut i, "--budget-ms")?;
                let ms: u64 = raw
                    .parse()
                    .map_err(|_| format!("invalid --budget-ms `{raw}`"))?;
                budget = Duration::from_millis(ms);
            }
            "--out" if allow_out => {
                out_file = Some(PathBuf::from(next_val(args, &mut i, "--out")?));
            }
            other => return Err(format!("unknown argument `{other}`")),
        }
        i += 1;
    }

    let policy = if explicit_dir {
        StoragePolicy::ExplicitDirectory
    } else {
        StoragePolicy::RemovableOnly
    };

    let cfg = PersistConfig {
        discovery: DiscoveryConfig {
            policy,
            access_mode,
            explicit_dir: data_dir,
            allow_auto_mount: allow_auto_mount && access_mode == AccessMode::ReadWrite,
            ..DiscoveryConfig::default()
        },
        vaults: vec![
            VaultBinding::bluez(bluez_dir.clone()),
            VaultBinding::carplay_homekit(carplay_dir.clone()),
        ],
    };

    Ok(CommonOpts {
        cfg,
        budget,
        out_file,
        boot1_target,
        shader_dir,
        wifi_psk_out,
        timezone_out,
        mesa_build_id,
        bluez_dir,
        carplay_dir,
    })
}

fn next_val(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`"))
}

fn cmd_status(args: &[String]) -> i32 {
    let opts = match parse_common(args, false, false, AccessMode::ReadOnly, false) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    if let Some((path, policy)) = opts.boot1_target {
        let store = match Boot1Store::open(path, policy) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("BOOT1_STATUS_FAIL: {e}");
                return 1;
            }
        };
        let ctrl = match store.load_control() {
            Ok(c) => c,
            Err(e) => {
                eprintln!("BOOT1_STATUS_FAIL: {e}");
                return 1;
            }
        };
        let vault = match store.load_vault() {
            Ok(v) => v,
            Err(e) => {
                eprintln!("BOOT1_STATUS_FAIL: {e}");
                return 1;
            }
        };
        println!("STORAGE_MODE: InternalPersistent (mmcblk0boot1)");
        println!("  device:          {}", store.path().display());
        println!("  device_bytes:    {}", store.device_bytes());
        println!("  shader_capacity: {}", store.shader_capacity());
        println!(
            "  control:         initialized={} slot={:?} seq={} flags=0x{:08x}",
            ctrl.initialized, ctrl.active_slot, ctrl.block.seq, ctrl.block.flags
        );
        println!(
            "  vault:           slot={:?} seq={} recovered={} wifi_psk={} controllers={}",
            vault.active_slot,
            vault.seq,
            vault.recovered_from_fallback,
            vault.bundle.wifi_psk.is_some(),
            vault.bundle.pairings.controllers.len()
        );
        return 0;
    }
    let mgr = PersistManager::open(opts.cfg, native_storage_platform());
    match mgr.storage_mode() {
        StorageMode::Persistent {
            data_dir,
            mount_point,
            backing_device,
            fstype,
            read_only,
            ..
        } => {
            println!("STORAGE_MODE: Persistent");
            println!("  data_dir:       {}", data_dir.display());
            println!(
                "  mount_point:    {}",
                mount_point
                    .as_ref()
                    .map(|p| p.display().to_string())
                    .unwrap_or_else(|| "<none>".to_string())
            );
            println!(
                "  backing_device: {}",
                backing_device.as_deref().unwrap_or("<unknown>")
            );
            println!(
                "  fstype:         {}",
                fstype.as_deref().unwrap_or("<unknown>")
            );
            println!("  read_only:      {read_only}");
        }
        StorageMode::InMemory { reason } => {
            println!("STORAGE_MODE: InMemory ({reason})");
        }
    }
    println!(
        "SETTINGS: gen={} status={:?} presets={} night_auto_off={:?} home_mode={:?}",
        mgr.settings_generation(),
        mgr.settings_load_status(),
        mgr.settings().tuner.presets.len(),
        mgr.settings().display.auto_screen_off,
        mgr.settings().commander.home_button_mode
    );
    println!(
        "CARPLAY_PAIRINGS: gen={} status={:?} controllers={}",
        mgr.pairings_generation(),
        mgr.pairings_load_status(),
        mgr.carplay_pairings().controllers.len()
    );
    0
}

fn cmd_restore(args: &[String]) -> i32 {
    let opts = match parse_common(args, false, false, AccessMode::ReadOnly, false) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    if let Some((path, policy)) = opts.boot1_target {
        let store = match Boot1Store::open(path, policy) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("BOOT1_RESTORE_FAIL: {e}");
                return 1;
            }
        };
        let shader_dir = opts
            .shader_dir
            .unwrap_or_else(|| PathBuf::from(DEFAULT_MESA_SHADER_CACHE_DIR));
        match store.restore_runtime(
            Some(&opts.bluez_dir),
            Some(&opts.carplay_dir),
            opts.wifi_psk_out.as_deref(),
            opts.timezone_out.as_deref(),
            Some(&shader_dir),
            &opts.mesa_build_id,
        ) {
            Ok(rep) => {
                println!(
                    "BOOT1_RESTORE_OK: bytes={} slot={:?} seq={} recovered={} flags=0x{:08x} bluez={} carplay={} wifi_psk={} tz={} shaders={:?}",
                    rep.device_bytes,
                    rep.vault_slot,
                    rep.vault_seq,
                    rep.vault_recovered_from_fallback,
                    rep.control_flags,
                    rep.bluez_files_restored,
                    rep.carplay_files_restored,
                    rep.wifi_psk_restored,
                    rep.timezone_restored.as_deref().unwrap_or("none"),
                    rep.shader_cache
                );
                return 0;
            }
            Err(e) => {
                eprintln!("BOOT1_RESTORE_FAIL: {e}");
                return 1;
            }
        }
    }
    let mgr = PersistManager::open(opts.cfg, native_storage_platform());
    match mgr.restore_all_vaults() {
        Ok(outcomes) => {
            for o in outcomes {
                match o {
                    VaultRestoreOutcome::Restored {
                        vault,
                        file_count,
                        raw_bytes,
                        recovered_from_backup,
                    } => println!(
                        "RESTORE_OK [{vault}]: files={file_count} bytes={raw_bytes} recovered_from_backup={recovered_from_backup}"
                    ),
                    VaultRestoreOutcome::NoPersistedVault { vault } => {
                        println!("RESTORE_SKIP [{vault}]: no persisted vault yet")
                    }
                }
            }
            0
        }
        Err(e) => {
            eprintln!("RESTORE_FAIL: {e}");
            1
        }
    }
}

fn cmd_sync(args: &[String]) -> i32 {
    let opts = match parse_common(args, false, false, AccessMode::ReadWrite, true) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    if let Some((path, policy)) = opts.boot1_target {
        let store = match Boot1Store::open(path, policy) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("BOOT1_SYNC_FAIL: {e}");
                return 1;
            }
        };
        let (slot, seq) = match store.sync_runtime_vaults(
            Some(&opts.bluez_dir),
            Some(&opts.carplay_dir),
            None,
        ) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("BOOT1_SYNC_FAIL: {e}");
                return 1;
            }
        };
        let shader_out = if let Some(ref sdir) = opts.shader_dir {
            match store.save_shader_cache(sdir, &opts.mesa_build_id) {
                Ok(v) => Some(v),
                Err(e) => {
                    eprintln!("BOOT1_SHADER_SYNC_WARN: {e}");
                    None
                }
            }
        } else {
            None
        };
        println!("BOOT1_SYNC_OK: slot={slot:?} seq={seq} shaders={shader_out:?}");
        return 0;
    }
    let mgr = PersistManager::open(opts.cfg, native_storage_platform());
    if !mgr.storage_mode().is_persistent() {
        println!("SYNC_SKIP: storage is InMemory (no removable partition mounted)");
        return 0;
    }
    match mgr.sync_all_vaults() {
        Ok(outcomes) => {
            for o in outcomes {
                match o {
                    VaultSyncOutcome::Synced {
                        vault,
                        file_count,
                        raw_bytes,
                        generation,
                    } => println!(
                        "SYNC_OK [{vault}]: files={file_count} bytes={raw_bytes} gen={generation}"
                    ),
                    VaultSyncOutcome::Unchanged { vault, file_count } => {
                        println!("SYNC_UNCHANGED [{vault}]: files={file_count}")
                    }
                    VaultSyncOutcome::RuntimeEmpty { vault } => {
                        println!("SYNC_EMPTY [{vault}]: runtime directory empty")
                    }
                    VaultSyncOutcome::Cleared { vault, generation } => {
                        println!("SYNC_CLEARED [{vault}]: gen={generation}")
                    }
                }
            }
            0
        }
        Err(e) => {
            eprintln!("SYNC_FAIL: {e}");
            1
        }
    }
}

fn cmd_quiesce(args: &[String]) -> i32 {
    // P0-4: Start ACC-OFF timer immediately at entry, disable auto-mount, skip write-probe & JSON load!
    let started = Instant::now();
    let opts = match parse_common(args, true, false, AccessMode::QuiesceFast, false) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    let rep =
        PersistManager::quiesce_mounted_only(opts.cfg, native_storage_platform(), started, opts.budget);
    println!(
        "QUIESCE_DONE: elapsed_ms={} within_410ms={} persistent={} synced_fs={} remounted_ro={} synced_vaults={}",
        rep.elapsed.as_millis(),
        rep.within_power_cut_window,
        rep.storage_was_persistent,
        rep.filesystem_synced,
        rep.remounted_read_only,
        rep.synced_vaults.len()
    );
    for w in &rep.warnings {
        eprintln!("QUIESCE_WARN: {w}");
    }
    if rep.storage_was_persistent
        && !rep.filesystem_synced
        && !(rep.remounted_read_only && rep.warnings.is_empty())
    {
        1
    } else {
        0
    }
}

fn cmd_wifi_psk(args: &[String]) -> i32 {
    let opts = match parse_common(args, false, true, AccessMode::ReadWrite, true) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    if let Some((path, policy)) = opts.boot1_target {
        let store = match Boot1Store::open(path, policy) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("WIFI_PSK_FAIL: {e}");
                return 1;
            }
        };
        let mut loaded = match store.load_vault() {
            Ok(v) => v,
            Err(e) => {
                eprintln!("WIFI_PSK_FAIL: {e}");
                return 1;
            }
        };
        let (mut psk, persisted) = if let Some(existing) = loaded
            .bundle
            .wifi_psk
            .take()
            .filter(|p| validate_wpa2_passphrase(p).is_ok())
        {
            (existing, true)
        } else {
            let fresh = match generate_wpa2_passphrase() {
                Ok(p) => p,
                Err(e) => {
                    eprintln!("WIFI_PSK_FAIL: csprng failed: {e}");
                    return 1;
                }
            };
            loaded.bundle.wifi_psk = Some(fresh.clone());
            let saved = store.save_vault(&loaded.bundle, loaded.flags).is_ok();
            (fresh, saved)
        };
        if let Some(out_path) = opts.out_file {
            let Some(fname) = out_path.file_name().and_then(|s| s.to_str()) else {
                zeroize_string(&mut psk);
                eprintln!("WIFI_PSK_FAIL: invalid --out path {}", out_path.display());
                return 1;
            };
            let parent = out_path
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or_else(|| std::path::Path::new("."));
            if let Err(e) = std::fs::create_dir_all(parent) {
                zeroize_string(&mut psk);
                eprintln!("WIFI_PSK_FAIL: mkdir {} failed: {e}", parent.display());
                return 1;
            }
            let res = atomic_write_file(parent, fname, psk.as_bytes(), 0o600);
            zeroize_string(&mut psk);
            if let Err(e) = res {
                eprintln!("WIFI_PSK_FAIL: write {} failed: {e}", out_path.display());
                return 1;
            }
            println!(
                "WIFI_PSK_OK: persistent={persisted} backend=boot1 out={}",
                out_path.display()
            );
        } else {
            println!("{psk}");
            zeroize_string(&mut psk);
        }
        return 0;
    }
    let mut mgr = PersistManager::open(opts.cfg.clone(), native_storage_platform());
    // P1-1: If concurrent boot auto-mount returned EBUSY because `greenlightd` just mounted
    // `/mnt/data` milliseconds earlier, re-check already-mounted RW storage before RO fallback.
    if !mgr.storage_mode().is_persistent() && opts.cfg.discovery.allow_auto_mount {
        let mut rw_mounted_cfg = opts.cfg.clone();
        rw_mounted_cfg.discovery.access_mode = AccessMode::ReadWrite;
        rw_mounted_cfg.discovery.allow_auto_mount = false;
        let rw_mgr = PersistManager::open(rw_mounted_cfg, native_storage_platform());
        if rw_mgr.storage_mode().is_persistent() {
            mgr = rw_mgr;
        }
    }
    // If RW discovery fell back to InMemory (e.g. write-protected SD card mounted RO),
    // check RO storage for an already-persisted per-car passphrase before generating ephemeral.
    if !mgr.storage_mode().is_persistent() {
        let mut ro_cfg = opts.cfg;
        ro_cfg.discovery.access_mode = AccessMode::ReadOnly;
        ro_cfg.discovery.allow_auto_mount = false;
        let ro_mgr = PersistManager::open(ro_cfg, native_storage_platform());
        if ro_mgr.storage_mode().is_persistent() {
            mgr = ro_mgr;
        }
    }
    let (mut psk, outcome) = match mgr.ensure_carplay_wifi_passphrase() {
        Ok(v) => v,
        Err(e) => {
            eprintln!("WIFI_PSK_FAIL: {e}");
            return 1;
        }
    };
    if let Some(out_path) = opts.out_file {
        let Some(fname) = out_path.file_name().and_then(|s| s.to_str()) else {
            zeroize_string(&mut psk);
            eprintln!("WIFI_PSK_FAIL: invalid --out path {}", out_path.display());
            return 1;
        };
        let parent = out_path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| std::path::Path::new("."));
        if let Err(e) = std::fs::create_dir_all(parent) {
            zeroize_string(&mut psk);
            eprintln!("WIFI_PSK_FAIL: mkdir {} failed: {e}", parent.display());
            return 1;
        }
        let res = atomic_write_file(parent, fname, psk.as_bytes(), 0o600);
        zeroize_string(&mut psk);
        if let Err(e) = res {
            eprintln!("WIFI_PSK_FAIL: write {} failed: {e}", out_path.display());
            return 1;
        }
        println!(
            "WIFI_PSK_OK: persistent={} outcome={outcome:?} out={}",
            mgr.storage_mode().is_persistent(),
            out_path.display()
        );
    } else {
        println!("{psk}");
        zeroize_string(&mut psk);
    }
    0
}

fn cmd_settings(args: &[String]) -> i32 {
    let Some(action) = args.first().map(String::as_str) else {
        eprintln!("error: `settings` requires subcommand `show` or `reset`");
        return 1;
    };
    let (access_mode, default_auto_mount) = match action {
        "show" => (AccessMode::ReadOnly, false),
        "reset" => (AccessMode::ReadWrite, true),
        other => {
            eprintln!("error: unknown settings action `{other}` (use `show` or `reset`)");
            return 1;
        }
    };
    let opts = match parse_common(&args[1..], false, false, access_mode, default_auto_mount) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    let mut mgr = PersistManager::open(opts.cfg, native_storage_platform());
    match action {
        "show" => match serde_json::to_string_pretty(mgr.settings()) {
            Ok(json) => {
                println!("{json}");
                0
            }
            Err(e) => {
                eprintln!("error: {e}");
                1
            }
        },
        "reset" => match mgr.reset_settings() {
            Ok(out) => {
                println!("SETTINGS_RESET_OK: {out:?}");
                0
            }
            Err(e) => {
                eprintln!("SETTINGS_RESET_FAIL: {e}");
                1
            }
        },
        _ => unreachable!(),
    }
}
