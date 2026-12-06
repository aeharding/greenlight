//! `greenlight-persist` — Standalone Removable SD/USB Persistent State Store (Issue #14).
//!
//! Provides crash-safe persistence on removable SD/USB storage (`p4` Data partition per
//! `docs/boot-spec.md`, zero writes to internal CMU NOR/NAND/eMMC/eFuses):
//! - Versioned, CRC32-framed, double-buffered `UserSettings` (FM/AM presets, Night Trim &
//!   Auto Screen-Off #1, Commander Home/Favorites mapping #2, audio & vehicle preferences)
//! - Structured `0600` HomeKit/CarPlay pairing key registry (`CarPlayPairingRegistry`)
//! - Atomic, permission-preserving directory snapshot vaults for BlueZ (`/var/lib/bluetooth`)
//!   and CarPlay/HomeKit runtime key trees (`vault`)
//! - Bounded ACC-OFF read-only quiesce (`quiesce_for_power_loss`) engineered for Mazda Gen-1's
//!   **0.41 s** switched-ACC USB/SD power-drop window (#4)
//! - Clean `InMemory` fallback for bench/simulator runs with no removable media attached

pub mod integrity;
pub mod manager;
pub mod schema;
pub mod storage;
pub mod vault;

pub use integrity::{
    DoubleBufferLoad, FRAME_MAGIC, FrameHeader, IntegrityError, atomic_write_file, b64_decode,
    b64_encode, crc32, decode_framed, encode_framed, load_double_buffered, save_double_buffered,
};
pub use manager::{
    ACC_OFF_USB_POWER_CUT_WINDOW, CARPLAY_PAIRINGS_FILENAME, DEFAULT_ACC_OFF_QUIESCE_BUDGET,
    LoadStatus, PersistConfig, PersistError, PersistManager, QuiesceReport, QuiesceState,
    SETTINGS_FILENAME, WriteOutcome,
};
pub use schema::{
    AM_MAX_KHZ, AM_MIN_KHZ, AudioSettings, AudioSource, AutoScreenOff, CARPLAY_PAIRINGS_SCHEMA_V1,
    CarPlayPairingRegistry, CommanderSettings, DisplaySettings, FM_MAX_KHZ, FM_MIN_KHZ,
    FavoritesAction, HomeButtonMode, MAX_BACKLIGHT_LEVEL, MAX_RADIO_PRESETS, PairedController,
    RadioPreset, SETTINGS_SCHEMA_V1, ScreenOffGate, TunerSettings, UserSettings,
    VehiclePreferences,
};
pub use storage::{
    DATA_SUBDIR_NAME, DEFAULT_DATA_MOUNT, DeviceSafety, DiscoveryConfig, MockStoragePlatform,
    MountEntry, StorageError, StorageMode, StorageOp, StoragePlatform, StoragePolicy, SysBlockInfo,
    base_block_device, classify_device, discover_storage, find_mount_for_path,
    native_storage_platform, parse_proc_mounts, verify_removable_dir,
};
pub use vault::{
    DEFAULT_BLUEZ_RUNTIME_DIR, DEFAULT_CARPLAY_RUNTIME_DIR, DEFAULT_MAX_VAULT_RAW_BYTES,
    VAULT_SCHEMA_V1, VAULTS_SUBDIR, VaultBinding, VaultError, VaultFileEntry, VaultKind,
    VaultRestoreOutcome, VaultSnapshot, VaultSyncOutcome, capture_runtime_dir,
    restore_vault_from_disk, sync_vault_to_disk, validate_vault_rel_path,
};
