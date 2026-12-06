//! `greenlight-persist` — Standalone Removable SD/USB Persistent State Store (Issue #14).
//!
//! Provides crash-safe persistence on removable SD/USB storage (`p4` Data partition per
//! `docs/boot-spec.md`, zero writes to internal CMU NOR/NAND/eMMC/eFuses):
//! - Versioned, header+body CRC32-framed, double-buffered `UserSettings` (FM/AM presets, Night Trim &
//!   Auto Screen-Off #1, Commander Home/Favorites mapping #2, audio & vehicle preferences)
//! - Structured `0600` HomeKit/CarPlay pairing key registry (`CarPlayPairingRegistry`) with
//!   redacted `Debug` and drop zeroization
//! - Atomic, permission-preserving directory snapshot vaults for BlueZ (`/var/lib/bluetooth`)
//!   and CarPlay/HomeKit runtime key trees (`vault`)
//! - Bounded ACC-OFF read-only quiesce (`quiesce_for_power_loss`, `quiesce_mounted_only`,
//!   `spawn_quiesce_mounted_only`) engineered for Mazda Gen-1's **0.41 s** switched-ACC USB/SD
//!   power-drop window (#4)
//! - Clean `InMemory` fallback for bench/simulator runs with no removable media attached

pub mod integrity;
pub mod manager;
pub mod schema;
pub mod storage;
pub mod vault;

pub use integrity::{
    DoubleBufferLoad, FRAME_MAGIC, FrameHeader, IntegrityError, ZeroizingBytes, atomic_write_file,
    atomic_write_file_on_dev, b64_decode, b64_encode, compute_frame_crc32, crc32, decode_framed,
    encode_framed, load_double_buffered, load_double_buffered_validated, read_regular_bounded,
    save_double_buffered, save_double_buffered_on_dev, verify_dir_st_dev, zeroize_bytes,
    zeroize_string,
};
pub use manager::{
    ACC_OFF_USB_POWER_CUT_WINDOW, CARPLAY_PAIRINGS_FILENAME, DEFAULT_ACC_OFF_QUIESCE_BUDGET,
    LoadStatus, MAX_PAIRINGS_BYTES, MAX_SETTINGS_BYTES, PendingQuiesceState, PersistConfig,
    PersistError, PersistManager, QUIESCE_SYNC_REMOUNT_HEADROOM, QuiesceReport, QuiesceState,
    QuiesceTask, SETTINGS_FILENAME, WriteOutcome, spawn_quiesce_mounted_only,
    spawn_quiesce_mounted_only_with_pending,
};
pub use schema::{
    AM_MAX_KHZ, AM_MIN_KHZ, AudioSettings, AudioSource, AutoScreenOff, CARPLAY_PAIRINGS_SCHEMA_V1,
    CarPlayPairingRegistry, CommanderSettings, DEFAULT_TIMEZONE, DisplaySettings, FM_MAX_KHZ,
    FM_MIN_KHZ, FavoritesAction, HomeButtonMode, IlluminationMode, MAX_BACKLIGHT_LEVEL,
    MAX_PAIRED_CONTROLLERS, MAX_RADIO_PRESETS, MAX_TIMEZONE_LEN, MAX_VEHICLE_PREF_KEY_LEN,
    MAX_VEHICLE_PREFERENCES, PairedController, RadioPreset, SETTINGS_SCHEMA_V1, ScreenOffGate,
    TunerSettings, UserSettings, VehiclePreferences, WPA2_PSK_MAX_LEN, WPA2_PSK_MIN_LEN,
    generate_wpa2_passphrase, sanitize_timezone, validate_wpa2_passphrase,
};
pub use storage::{
    AccessMode, CMUBOOT_MARKER_FILE, DATA_SUBDIR_NAME, DEFAULT_DATA_MOUNT, DeviceSafety,
    DiscoveryConfig, GL_DATA_VOLUME_LABEL, MockStoragePlatform, MountEntry, PreservedMountFlags,
    StorageError, StorageMode, StorageOp, StoragePlatform, StoragePolicy, SysBlockInfo,
    VFAT_SECRET_MOUNT_OPTIONS, base_block_device, classify_device, discover_storage,
    find_mount_for_path, is_cmu_boot_partition, mount_options_for_fstype, native_storage_platform,
    parse_ext4_volume_label, parse_proc_mounts, verify_mount_boundary_stat, verify_removable_dir,
    verify_removable_dir_with_mode,
};
pub use vault::{
    DEFAULT_BLUEZ_RUNTIME_DIR, DEFAULT_CARPLAY_RUNTIME_DIR, DEFAULT_MAX_VAULT_RAW_BYTES,
    MAX_VAULT_ENCODED_BYTES, MAX_VAULT_ENTRIES, MAX_VAULT_RECURSION_DEPTH, VAULT_SCHEMA_V1,
    VAULTS_SUBDIR, VaultBinding, VaultError, VaultFileEntry, VaultKind, VaultRestoreOutcome,
    VaultSnapshot, VaultSyncOutcome, capture_runtime_dir, clamp_vault_file_mode,
    clear_vault_on_disk, clear_vault_on_disk_on_dev, restore_vault_from_disk,
    restore_vault_from_disk_on_dev, sync_vault_to_disk, sync_vault_to_disk_on_dev,
    validate_vault_rel_path,
};
