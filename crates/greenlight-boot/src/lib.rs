//! `greenlight-boot` v1 — Generic Zero-Brick SD-Card Chainloader for Mazda Connect Gen-1 CMUs.
//!
//! Implements the full `docs/boot-spec.md` v1 specification:
//! - Strict `cmu-boot.toml` schema v1 parser & path-traversal validator (`manifest`)
//! - Streaming FIPS 180-4 SHA-256 verifier with symlink/containment checks (`sha256`, `verify`)
//! - Crash-safe anti-bootloop attempt counter (`state`) + healthy `settle` API
//! - Testable hardware/OS safety interlock boundary (`platform`) for Reverse GPIO (FMVSS 111),
//!   `hold-back` escape hatch, storage quiesce (`sync()` + `MS_REMOUNT | MS_RDONLY`), and
//!   `SYS_init_module(oc_kexec.ko)` compatible with stock Mazda Linux 3.0.35 ARMv7
//! - Chainload orchestrator (`engine`) and FAT32 `CMUBOOT` SD-card packer (`pack`)

pub mod engine;
pub mod manifest;
pub mod pack;
pub mod platform;
pub mod sha256;
pub mod stager;
pub mod state;
pub mod vault;
pub mod verify;

pub use engine::{BootOutcome, DryRunOutcome, FallthroughReason, dry_run, execute_boot};
pub use manifest::{
    BootManifest, DEFAULT_MANIFEST_FILENAME, EscapeHatch, KexecMode, MANIFEST_SCHEMA_V1,
    ManifestError, PayloadKind, SafeRelPath, SafetyPolicy, Sha256Manifest,
};
pub use pack::{
    DiscoveredArtifacts, DiscoveredArtifactsOptional, PackError, PackOptions, PackResult,
    discover_artifacts, discover_artifacts_optional, pack_boot_dir, resolve_kexec_mode,
};
pub use platform::{
    ChainloadPlatform, KexecRequest, MockPlatform, PlatformConfig, PlatformError, PlatformEvent,
    PreloadedStagePayload, StageRequest, read_vault_handoff_mem, write_vault_handoff_mem,
};
pub use sha256::{Digest, DigestParseError, Sha256};
pub use stager::{
    AlignedStagePayload, DTB_INPLACE_ZRELADDR_PROP, Fnv1a32Words, GLK2_HDR_XOR_MASK, GLK2_MAGIC,
    GLKX_FLAG_INPLACE_BOOT, GLKX_MAGIC, GLKX_V2_ABI_MARKER, MAX_STAGED_JUMP_MODULE_BYTES,
    MAX_STAGED_PAYLOAD_BYTES, MIN_STAGED_PAYLOAD_BYTES, MockStagingRegion, PHYS_STAGING,
    PHYS_TRAMP, PreparedCachedPayload, STOCK_3035_MODULES_CEILING_BYTES, StageError,
    StagedPayloadPlan, StagedSummary, StagingRegion, USER_VADDR_LIMIT_32, ZIMAGE_MAGIC,
    clear_handoff_header, compute_glk2_header_check, dtb_has_chosen_property,
    module_supports_glk2_cached, plan_staged_payload, plan_staged_payload_from_slices,
    prepare_cached_stage_payload, stage_boot_dir_into_region, stage_verified_files_into_region,
    stage_verified_slices_into_region, write_glk2_handoff_header,
};
pub use state::{
    AttemptPlan, BootState, BootStatus, DEFAULT_STATE_FILENAME, StateError, clear_skip_once,
    load_state, plan_next_attempt, request_skip_once, save_state_atomic, settle_boot,
    state_file_path,
};
pub use vault::{
    DEFAULT_VAULT_CACHE_FILENAME, MAX_VAULT_ENTRY_COUNT, MAX_VAULT_HANDOFF_BYTES,
    MAX_VAULT_PAYLOAD_BYTES, PHYS_VAULT, VAULT_HEADER_LEN, VAULT_MAGIC, VAULT_VERSION, VaultBundle,
    VaultEntry, VaultEntryKind, VaultHandoffError, VaultPackSources, VaultPackWriteOutcome,
    VaultUnpackPaths, VaultUnpackSummary, atomic_write_nofollow, collect_vault_bundle, crc32_ieee,
    load_vault_cache_file, unpack_bundle_to_roots, write_vault_cache_guarded, zeroize_bytes,
};
pub use verify::{
    MAX_DTB_BYTES, MAX_INITRAMFS_BYTES, MAX_KERNEL_BYTES, MAX_KEXEC_MODULE_BYTES,
    StagedBootBuffers, VerificationReport, VerifiedBootPayloads, VerifiedPayload, VerifyError,
    max_bytes_for_manifest_payload, max_bytes_for_payload, open_contained_file,
    resolve_contained_file, verify_all_streaming, verify_and_load_boot_payloads,
    verify_and_load_kexec,
};
