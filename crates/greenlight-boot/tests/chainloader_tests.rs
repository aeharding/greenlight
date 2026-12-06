//! Exhaustive unit & end-to-end integration tests for `greenlight-boot` v1.
//!
//! Covers:
//! - FIPS 180-4 / RFC 6234 SHA-256 test vectors & arbitrary chunk-boundary streaming
//! - Schema v1 TOML parsing, strict validation, path traversal & unknown-key rejection
//! - Streaming integrity verification (bad hash on each payload, missing file, symlink escape, directory)
//! - Anti-bootloop state machine (decrement-before-kexec ordering, exhaustion -> stock, corrupt state -> fail-closed, settle reset, manifest update reset)
//! - Safety interlocks (FMVSS 111 defer_on_reverse, Reverse probe error fail-closed, hold-back escape hatch, storage quiesce error, kexec error, zero-TOCTOU kexec bytes)
//! - End-to-end `pack` + `verify` + `dry-run` + `boot` + `settle` + CLI binary execution

use greenlight_boot::manifest::{
    BootManifest, DEFAULT_MANIFEST_FILENAME, EscapeHatch, MAX_UNSETTLED_BOOTS_LIMIT,
    ManifestError, PayloadKind, SafeRelPath, SafetyPolicy,
};
use greenlight_boot::pack::{PackOptions, discover_artifacts, pack_boot_dir};
use greenlight_boot::platform::{
    MockPlatform, MountState, PlatformError, PlatformEvent, parse_gpio_value,
    parse_proc_mounts_state,
};
use greenlight_boot::sha256::{Digest, Sha256};
use greenlight_boot::state::{
    BootState, BootStatus, StateError, load_state, plan_next_attempt, save_state_atomic,
    settle_boot, state_file_path,
};
use greenlight_boot::verify::{
    ARM_ZIMAGE_MAGIC_LE, ARM_ZIMAGE_MAGIC_OFFSET, ELF_MAGIC, FDT_MAGIC, MAX_DTB_BYTES,
    UIMAGE_MAGIC_BE, VerifyError, verify_all_streaming,
};
use greenlight_boot::{BootOutcome, DryRunOutcome, FallthroughReason, dry_run, execute_boot};
use std::collections::VecDeque;
use std::fs;
use std::io::Cursor;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_COUNTER: AtomicU64 = AtomicU64::new(1);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let path = std::env::temp_dir().join(format!("greenlight-boot-test-{prefix}-{pid}-{id}"));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp test dir");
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

fn synthetic_kexec_bytes(tag: &[u8]) -> Vec<u8> {
    let mut v = Vec::new();
    v.extend_from_slice(&ELF_MAGIC);
    v.extend_from_slice(&[1, 1, 1, 0]); // ELF32 LE v1 SYSV
    v.extend_from_slice(&tag.repeat(256));
    v
}

fn synthetic_zimage_bytes(tag: &[u8]) -> Vec<u8> {
    let mut v = vec![0x00; ARM_ZIMAGE_MAGIC_OFFSET];
    v.extend_from_slice(&ARM_ZIMAGE_MAGIC_LE);
    v.extend_from_slice(&tag.repeat(512));
    v
}

fn synthetic_dtb_bytes(tag: &[u8]) -> Vec<u8> {
    let mut v = Vec::new();
    v.extend_from_slice(&FDT_MAGIC);
    v.extend_from_slice(&tag.repeat(128));
    v
}

fn synthetic_initramfs_bytes(tag: &[u8]) -> Vec<u8> {
    let mut v = vec![0x1f, 0x8b, 0x08, 0x00];
    v.extend_from_slice(&tag.repeat(384));
    v
}

struct Fixture {
    dir: TempDir,
    manifest_path: PathBuf,
    kexec_bytes: Vec<u8>,
}

impl Fixture {
    fn create(prefix: &str, safety: SafetyPolicy) -> Self {
        let dir = TempDir::new(prefix);
        let src = TempDir::new(&format!("{prefix}-src"));

        // Synthetic payloads large enough to span multiple SHA-256 blocks with valid binary headers
        let kexec_bytes = synthetic_kexec_bytes(b"OC-KEXEC-TRAMPOLINE-PAYLOAD");
        let kernel_bytes = synthetic_zimage_bytes(b"ARM-ZIMAGE-7.3.7-GREENLIGHT");
        let dtb_bytes = synthetic_dtb_bytes(b"IMX6Q-MAZDA-CMU-DTB");
        let initramfs_bytes = synthetic_initramfs_bytes(b"INITRAMFS-CPIO-GZ");

        let kexec_src = src.path().join("oc_kexec_greenlight-hw11.ko");
        let kernel_src = src.path().join("zImage-7.3.7-greenlight");
        let dtb_src = src.path().join("imx6q-mazda-cmu.dtb");
        let initramfs_src = src.path().join("initramfs-hw11.cpio.gz");

        fs::write(&kexec_src, &kexec_bytes).unwrap();
        fs::write(&kernel_src, &kernel_bytes).unwrap();
        fs::write(&dtb_src, &dtb_bytes).unwrap();
        fs::write(&initramfs_src, &initramfs_bytes).unwrap();

        let packed = pack_boot_dir(&PackOptions {
            out_dir: dir.path().to_path_buf(),
            name: "Greenlight OS 0.1.0".to_string(),
            board: "mazda-gen1-imx6q".to_string(),
            cmdline: Some("console=ttymxc1,115200 quiet loglevel=4 root=/dev/sda2 ro".to_string()),
            safety,
            kexec_module_src: kexec_src,
            kernel_src,
            dtb_src,
            initramfs_src,
            boot_subdir: "boot".to_string(),
            in_place: false,
        })
        .expect("pack valid fixture");

        // Remove initial settled state when testing fresh boot behavior unless caller wants it
        let _ = fs::remove_file(state_file_path(dir.path()));

        Self {
            dir,
            manifest_path: packed.manifest_path,
            kexec_bytes,
        }
    }

    fn boot_dir(&self) -> &Path {
        self.dir.path()
    }
}

// ── 1. SHA-256 FIPS 180-4 / RFC 6234 & Streaming Tests ───────────────────────

#[test]
fn sha256_nist_fips_180_4_vectors() {
    assert_eq!(
        Sha256::hash_bytes(b"").to_hex(),
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
    );
    assert_eq!(
        Sha256::hash_bytes(b"abc").to_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    assert_eq!(
        Sha256::hash_bytes(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq").to_hex(),
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
    );
    assert_eq!(
        Sha256::hash_bytes(
            b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"
        )
        .to_hex(),
        "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1"
    );
    // 1,000,000 repetitions of 'a' (NIST vector)
    let mut h = Sha256::new();
    let chunk = [b'a'; 1000];
    for _ in 0..1000 {
        h.update(&chunk);
    }
    assert_eq!(
        h.finalize().to_hex(),
        "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
    );
}

#[test]
fn sha256_streaming_matches_across_arbitrary_chunk_boundaries() {
    // Exercise 55/56/63/64/65-byte block padding edges plus multi-buffer 150 KiB stream.
    let data: Vec<u8> = (0..150_000u32)
        .map(|i| ((i.wrapping_mul(31) ^ (i >> 3)) & 0xff) as u8)
        .collect();
    let expected = Sha256::hash_bytes(&data);

    for chunk_size in [1usize, 7, 55, 56, 63, 64, 65, 127, 4096] {
        let mut h = Sha256::new();
        for c in data.chunks(chunk_size) {
            h.update(c);
        }
        assert_eq!(h.finalize(), expected, "mismatch at chunk_size={chunk_size}");
    }

    let mut cur = Cursor::new(&data);
    let (stream_digest, len) = Sha256::hash_reader(&mut cur).unwrap();
    assert_eq!(len, data.len() as u64);
    assert_eq!(stream_digest, expected);
}

#[test]
fn digest_hex_validation() {
    let upper = "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD";
    let d = Digest::from_hex(upper).unwrap();
    assert_eq!(d.to_hex(), upper.to_ascii_lowercase());
    assert!(d.ct_eq(&Sha256::hash_bytes(b"abc")));
    assert!(!d.ct_eq(&Sha256::hash_bytes(b"abd")));

    assert!(Digest::from_hex("short").is_err());
    assert!(Digest::from_hex(&"g".repeat(64)).is_err());
    assert!(Digest::from_hex(&format!(" {} ", "a".repeat(62))).is_err());
}

// ── 2. cmu-boot.toml Schema v1 Parser & Strict Validator Tests ───────────────

#[test]
fn manifest_parses_boot_spec_example_and_round_trips() {
    let h1 = "1".repeat(64);
    let h2 = "2".repeat(64);
    let h3 = "3".repeat(64);
    let h4 = "4".repeat(64);
    let doc = format!(
        "\
schema = 1 # schema v1
name = \"Greenlight OS 0.1.0\"
board = 'mazda-gen1-imx6q'

# Files relative to the boot partition root
kexec_module = \"boot/oc_kexec.ko\"
kernel = \"boot/zImage-7.3.7-greenlight\"
dtb = \"boot/imx6q-mazda-cmu.dtb\"
initramfs = \"boot/initramfs.cpio.gz\"

cmdline = \"console=ttymxc1,115200 quiet loglevel=4 root=/dev/sda2 ro # not a comment\"

[sha256]
kexec_module = \"{h1}\"
kernel = \"{h2}\"
dtb = \"{h3}\"
initramfs = \"{h4}\"

[safety]
max_unsettled_boots = 2
defer_on_reverse = true
escape_hatch = \"hold-back\"
"
    );

    // Also test CRLF line endings + UTF-8 BOM (Windows-edited FAT32 SD card!)
    let crlf_bom = format!("\u{feff}{}", doc.replace('\n', "\r\n"));
    let parsed = BootManifest::parse(&crlf_bom).expect("parse spec example");
    assert_eq!(parsed.schema, 1);
    assert_eq!(parsed.name, "Greenlight OS 0.1.0");
    assert_eq!(parsed.board, "mazda-gen1-imx6q");
    assert_eq!(
        parsed.cmdline.as_deref(),
        Some("console=ttymxc1,115200 quiet loglevel=4 root=/dev/sda2 ro # not a comment")
    );
    assert_eq!(parsed.safety.max_unsettled_boots, 2);
    assert!(parsed.safety.defer_on_reverse);
    assert_eq!(parsed.safety.escape_hatch, EscapeHatch::HoldBack);

    let serialized = parsed.to_toml_string();
    let reparsed = BootManifest::parse(&serialized).expect("round-trip parse");
    assert_eq!(parsed, reparsed);
}

#[test]
fn manifest_rejects_path_traversal_and_absolute_paths() {
    let bad_paths = [
        "",
        "/boot/zImage",
        "/etc/passwd",
        "../evil.ko",
        "boot/../evil.ko",
        "boot/../../etc/passwd",
        "./boot/zImage",
        "boot/./zImage",
        "boot//zImage",
        "boot/zImage/",
        "boot\\zImage",
        "C:boot/zImage",
        "boot/z\0Image",
    ];
    for p in bad_paths {
        assert!(
            matches!(SafeRelPath::parse(p), Err(ManifestError::InvalidPath { .. })),
            "expected InvalidPath for {p:?}"
        );
    }

    assert!(SafeRelPath::parse("oc_kexec.ko").is_ok());
    assert!(SafeRelPath::parse("boot/zImage-7.3.7-greenlight").is_ok());
    assert!(SafeRelPath::parse("a/b/c/initramfs.cpio.gz").is_ok());
}

#[test]
fn manifest_rejects_bad_schema_missing_sha256_unknown_keys_and_invalid_safety() {
    let h = "a".repeat(64);
    let base = format!(
        "\
schema = 1
name = \"Greenlight\"
board = \"mazda-gen1-imx6q\"
kexec_module = \"boot/oc_kexec.ko\"
kernel = \"boot/zImage\"
dtb = \"boot/cmu.dtb\"
initramfs = \"boot/initramfs.cpio.gz\"
[sha256]
kexec_module = \"{h}\"
kernel = \"{h}\"
dtb = \"{h}\"
initramfs = \"{h}\"
"
    );
    assert!(BootManifest::parse(&base).is_ok());

    // Wrong schema version
    let bad_schema = base.replace("schema = 1", "schema = 2");
    assert!(matches!(
        BootManifest::parse(&bad_schema),
        Err(ManifestError::UnsupportedSchema {
            got: 2,
            expected: 1
        })
    ));

    // Missing one of the 4 required SHA-256 entries
    let missing_dtb_sha = base.replace(&format!("dtb = \"{h}\"\n"), "");
    assert!(matches!(
        BootManifest::parse(&missing_dtb_sha),
        Err(ManifestError::MissingField("sha256.dtb"))
    ));

    // Unknown table
    let unknown_table = format!("{base}\n[extra]\nfoo = \"bar\"\n");
    assert!(matches!(
        BootManifest::parse(&unknown_table),
        Err(ManifestError::UnknownTable { .. })
    ));

    // Unknown key
    let unknown_key = format!("{base}\nextra_key = \"nope\"\n");
    assert!(matches!(
        BootManifest::parse(&unknown_key),
        Err(ManifestError::UnknownKey { .. })
    ));

    // Duplicate key
    let dup_key = format!("schema = 1\n{base}");
    assert!(matches!(
        BootManifest::parse(&dup_key),
        Err(ManifestError::DuplicateKey { .. })
    ));

    // Path traversal inside manifest
    let trav = base.replace("boot/oc_kexec.ko", "boot/../../tmp/evil.ko");
    assert!(matches!(
        BootManifest::parse(&trav),
        Err(ManifestError::InvalidPath { .. })
    ));

    // Zero max_unsettled_boots rejected
    let zero_attempts = format!("{base}\n[safety]\nmax_unsettled_boots = 0\n");
    assert!(matches!(
        BootManifest::parse(&zero_attempts),
        Err(ManifestError::InvalidValue { .. })
    ));

    // Unknown escape_hatch rejected
    let bad_hatch = format!("{base}\n[safety]\nescape_hatch = \"magic-button\"\n");
    assert!(matches!(
        BootManifest::parse(&bad_hatch),
        Err(ManifestError::InvalidValue { .. })
    ));
}

// ── 3. Streaming Integrity Verifier Failure Modes ────────────────────────────

#[test]
fn verifier_detects_bad_hash_on_every_payload() {
    for kind in PayloadKind::ALL {
        let fix = Fixture::create(&format!("bad-hash-{}", kind.as_key()), SafetyPolicy::default());
        let manifest = BootManifest::from_file(&fix.manifest_path).unwrap();
        let rel = match kind {
            PayloadKind::KexecModule => &manifest.kexec_module,
            PayloadKind::Kernel => &manifest.kernel,
            PayloadKind::Dtb => &manifest.dtb,
            PayloadKind::Initramfs => &manifest.initramfs,
        };
        let target = rel.join_under(fix.boot_dir());
        let mut bytes = fs::read(&target).unwrap();
        bytes[0] ^= 0xff; // flip 1 byte
        fs::write(&target, bytes).unwrap();

        let err = verify_all_streaming(fix.boot_dir(), &manifest).unwrap_err();
        assert!(
            matches!(err, VerifyError::HashMismatch { kind: k, .. } if k == kind),
            "expected HashMismatch for {kind}, got {err:?}"
        );

        // And execute_boot MUST fail closed without touching state or calling kexec!
        let mut mock = MockPlatform::with_state_inspection(fix.boot_dir());
        let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
        assert!(matches!(
            out,
            BootOutcome::FallthroughToStock {
                reason: FallthroughReason::Integrity(VerifyError::HashMismatch { kind: k, .. })
            } if k == kind
        ));
        assert!(
            !state_file_path(fix.boot_dir()).exists(),
            "bad hash must NOT burn an anti-bootloop attempt"
        );
        assert!(
            !mock
                .events
                .iter()
                .any(|e| matches!(e, PlatformEvent::QuiesceStorage | PlatformEvent::KexecLoadModule { .. }))
        );
    }
}

#[test]
fn verifier_rejects_missing_file_symlink_and_directory() {
    // Missing file
    let fix = Fixture::create("missing-file", SafetyPolicy::default());
    let manifest = BootManifest::from_file(&fix.manifest_path).unwrap();
    fs::remove_file(manifest.kernel.join_under(fix.boot_dir())).unwrap();
    assert!(matches!(
        verify_all_streaming(fix.boot_dir(), &manifest),
        Err(VerifyError::Missing {
            kind: PayloadKind::Kernel,
            ..
        })
    ));

    // Directory masquerading as payload
    fs::create_dir(manifest.kernel.join_under(fix.boot_dir())).unwrap();
    assert!(matches!(
        verify_all_streaming(fix.boot_dir(), &manifest),
        Err(VerifyError::NotRegularFile {
            kind: PayloadKind::Kernel,
            ..
        })
    ));

    // Symlink escaping boot_dir
    #[cfg(unix)]
    {
        let fix_sym = Fixture::create("symlink-escape", SafetyPolicy::default());
        let outside = TempDir::new("outside-secret");
        let outside_file = outside.path().join("fake.dtb");
        let manifest_sym = BootManifest::from_file(&fix_sym.manifest_path).unwrap();
        let dtb_path = manifest_sym.dtb.join_under(fix_sym.boot_dir());
        fs::copy(&dtb_path, &outside_file).unwrap();
        fs::remove_file(&dtb_path).unwrap();
        std::os::unix::fs::symlink(&outside_file, &dtb_path).unwrap();

        assert!(matches!(
            verify_all_streaming(fix_sym.boot_dir(), &manifest_sym),
            Err(VerifyError::SymlinkRejected {
                kind: PayloadKind::Dtb,
                ..
            })
        ));
    }
}

// ── 4. Anti-Bootloop State Machine & Ordering Guarantees ─────────────────────

#[test]
fn anti_bootloop_decrements_before_quiesce_and_kexec_and_exhausts_safely() {
    let fix = Fixture::create(
        "bootloop",
        SafetyPolicy {
            max_unsettled_boots: 2,
            defer_on_reverse: true,
            escape_hatch: EscapeHatch::HoldBack,
        },
    );

    // --- Boot #1: fresh -> decrements 2 -> 1 BEFORE quiesce & kexec ---
    let mut mock1 = MockPlatform::with_state_inspection(fix.boot_dir());
    let out1 = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock1);
    assert!(matches!(
        out1,
        BootOutcome::Chainloaded {
            ref persisted_state,
            ..
        } if persisted_state.status == BootStatus::Unsettled
            && persisted_state.remaining_attempts == 1
            && persisted_state.boot_count == 1
    ));

    // Assert exact platform event ordering (including post-hash & pre-kexec FMVSS 111 Reverse re-checks)!
    let expected_kexec_sha = Sha256::hash_bytes(&fix.kexec_bytes);
    assert_eq!(
        mock1.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::QuiesceStorage,
            PlatformEvent::CheckReverse,
            PlatformEvent::KexecLoadModule {
                module_len: fix.kexec_bytes.len(),
                module_sha256: expected_kexec_sha,
            },
        ]
    );

    // Assert zero-TOCTOU exact module bytes delivered to SYS_init_module!
    assert_eq!(mock1.last_kexec_bytes.as_deref(), Some(fix.kexec_bytes.as_slice()));

    // Assert decremented state was ALREADY persisted & fsync'd on disk BEFORE quiesce AND BEFORE kexec!
    let snap_q = BootState::parse(
        mock1
            .state_snapshot_at_quiesce
            .as_deref()
            .expect("state must exist on disk before quiesce_storage"),
    )
    .unwrap();
    assert_eq!(snap_q.status, BootStatus::Unsettled);
    assert_eq!(snap_q.remaining_attempts, 1);

    let snap_k = BootState::parse(
        mock1
            .state_snapshot_at_kexec
            .as_deref()
            .expect("state must exist on disk before kexec_load_module"),
    )
    .unwrap();
    assert_eq!(snap_k.status, BootStatus::Unsettled);
    assert_eq!(snap_k.remaining_attempts, 1);

    // --- Simulate Boot #1 crashing before settle -> Boot #2: decrements 1 -> 0 ---
    let mut mock2 = MockPlatform::with_state_inspection(fix.boot_dir());
    let out2 = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock2);
    assert!(matches!(
        out2,
        BootOutcome::Chainloaded {
            ref persisted_state,
            ..
        } if persisted_state.remaining_attempts == 0 && persisted_state.boot_count == 2
    ));
    let snap_k2 = BootState::parse(mock2.state_snapshot_at_kexec.as_deref().unwrap()).unwrap();
    assert_eq!(snap_k2.remaining_attempts, 0);

    // --- Simulate Boot #2 crashing before settle -> Boot #3: EXHAUSTED! Must fall through! ---
    let mut mock3 = MockPlatform::with_state_inspection(fix.boot_dir());
    let out3 = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock3);
    assert!(matches!(
        out3,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::AttemptsExhausted {
                max_attempts: 2,
                boot_count: 2
            }
        }
    ));
    assert_eq!(
        mock3.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
        ],
        "exhausted boot must NEVER call quiesce_storage or kexec_load_module"
    );

    // --- Now settle resets the counter -> next boot succeeds again with remaining = 1 ---
    let manifest = BootManifest::from_file(&fix.manifest_path).unwrap();
    let settled = settle_boot(fix.boot_dir(), &manifest).unwrap();
    assert_eq!(settled.status, BootStatus::Settled);
    assert_eq!(settled.remaining_attempts, 2);
    assert_eq!(settled.boot_count, 2);

    let mut mock4 = MockPlatform::with_state_inspection(fix.boot_dir());
    let out4 = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock4);
    assert!(matches!(
        out4,
        BootOutcome::Chainloaded {
            ref persisted_state,
            ..
        } if persisted_state.remaining_attempts == 1 && persisted_state.boot_count == 3
    ));
}

#[test]
fn corrupt_state_file_fails_closed_never_kexecs() {
    let fix = Fixture::create("corrupt-state", SafetyPolicy::default());
    fs::write(state_file_path(fix.boot_dir()), "garbage=corrupt\n!!!").unwrap();

    let mut mock = MockPlatform::default();
    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::CorruptState(_)
        }
    ));
    assert!(
        !mock
            .events
            .iter()
            .any(|e| matches!(e, PlatformEvent::QuiesceStorage | PlatformEvent::KexecLoadModule { .. }))
    );
}

#[test]
fn newly_packed_manifest_resets_exhausted_counter_from_prior_broken_build() {
    let fix = Fixture::create("new-manifest-reset", SafetyPolicy::default());
    let old_manifest = BootManifest::from_file(&fix.manifest_path).unwrap();

    // Exhaust old manifest (remaining = 0)
    save_state_atomic(
        fix.boot_dir(),
        &BootState {
            schema: 1,
            status: BootStatus::Unsettled,
            remaining_attempts: 0,
            max_attempts: 2,
            boot_count: 2,
            manifest_sha256: Some(old_manifest.fingerprint()),
        },
    )
    .unwrap();

    // Verify old manifest is indeed blocked
    let mut m_old = MockPlatform::default();
    assert!(matches!(
        execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut m_old),
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::AttemptsExhausted { .. }
        }
    ));

    // User updates kernel + cmu-boot.toml with a fixed kernel (without deleting state file)
    let mut new_manifest = old_manifest;
    let kernel_path = new_manifest.kernel.join_under(fix.boot_dir());
    let new_kernel_bytes = synthetic_zimage_bytes(b"FIXED-ZIMAGE-7.3.7-GREENLIGHT");
    fs::write(&kernel_path, &new_kernel_bytes).unwrap();
    new_manifest.sha256.kernel = Sha256::hash_bytes(&new_kernel_bytes);
    fs::write(&fix.manifest_path, new_manifest.to_toml_string()).unwrap();

    let mut m_new = MockPlatform::with_state_inspection(fix.boot_dir());
    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut m_new);
    assert!(matches!(
        out,
        BootOutcome::Chainloaded {
            ref persisted_state,
            ..
        } if persisted_state.remaining_attempts == 1 && persisted_state.boot_count == 3
    ));
}

// ── 5. Safety Interlock Tests (FMVSS 111 Reverse, Hold-Back, Quiesce, Kexec) ─

#[test]
fn reverse_engaged_defers_kexec_without_burning_attempt() {
    let fix = Fixture::create("reverse-engaged", SafetyPolicy::default());
    let mut mock = MockPlatform {
        reverse_result: Ok(true),
        ..MockPlatform::default()
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::ReverseEngaged
        }
    ));
    assert_eq!(mock.events, vec![PlatformEvent::CheckReverse]);
    assert!(
        load_state(fix.boot_dir()).unwrap().is_none(),
        "deferring on Reverse must NOT decrement attempt counter"
    );
}

#[test]
fn reverse_probe_error_fails_closed_for_fmvss_111() {
    let fix = Fixture::create("reverse-probe-err", SafetyPolicy::default());
    let mut mock = MockPlatform {
        reverse_result: Err(PlatformError::ReverseProbe("sysfs missing".into())),
        ..MockPlatform::default()
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::ReverseProbeFailed(_)
        }
    ));
    assert!(load_state(fix.boot_dir()).unwrap().is_none());
}

#[test]
fn defer_on_reverse_false_allows_boot_even_when_reverse_is_high() {
    let fix = Fixture::create(
        "reverse-disabled",
        SafetyPolicy {
            max_unsettled_boots: 2,
            defer_on_reverse: false,
            escape_hatch: EscapeHatch::HoldBack,
        },
    );
    let mut mock = MockPlatform {
        reverse_result: Ok(true),
        ..MockPlatform::default()
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(out, BootOutcome::Chainloaded { .. }));
    assert!(!mock.events.contains(&PlatformEvent::CheckReverse));
}

#[test]
fn hold_back_escape_hatch_skips_kexec_without_burning_attempt() {
    let fix = Fixture::create("hold-back", SafetyPolicy::default());
    let mut mock = MockPlatform {
        escape_result: Ok(true),
        ..MockPlatform::default()
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::EscapeHatchTriggered(EscapeHatch::HoldBack)
        }
    ));
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
        ]
    );
    assert!(
        load_state(fix.boot_dir()).unwrap().is_none(),
        "hold-back escape hatch must NOT burn an anti-bootloop attempt"
    );
}

#[test]
fn escape_hatch_none_skips_hold_back_check() {
    let fix = Fixture::create(
        "escape-none",
        SafetyPolicy {
            max_unsettled_boots: 2,
            defer_on_reverse: true,
            escape_hatch: EscapeHatch::None,
        },
    );
    let mut mock = MockPlatform {
        escape_result: Ok(true),
        ..MockPlatform::default()
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(out, BootOutcome::Chainloaded { .. }));
    assert!(
        !mock
            .events
            .iter()
            .any(|e| matches!(e, PlatformEvent::CheckEscapeHatch(_)))
    );
}

#[test]
fn storage_quiesce_failure_aborts_before_kexec() {
    let fix = Fixture::create("quiesce-fail", SafetyPolicy::default());
    let mut mock = MockPlatform {
        quiesce_result: Err(PlatformError::StorageQuiesce("EBUSY".into())),
        ..MockPlatform::with_state_inspection(fix.boot_dir())
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::StorageQuiesceFailed(_)
        }
    ));
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::QuiesceStorage,
        ]
    );
    assert!(mock.last_kexec_bytes.is_none());
}

#[test]
fn kexec_failure_returns_fallthrough_restores_storage_and_keeps_decremented_counter() {
    let fix = Fixture::create("kexec-fail", SafetyPolicy::default());
    let mut mock = MockPlatform {
        kexec_result: Err(PlatformError::KexecFailed("EINVAL".into())),
        ..MockPlatform::with_state_inspection(fix.boot_dir())
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::KexecFailed(_)
        }
    ));
    let expected_kexec_sha = Sha256::hash_bytes(&fix.kexec_bytes);
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::QuiesceStorage,
            PlatformEvent::CheckReverse,
            PlatformEvent::KexecLoadModule {
                module_len: fix.kexec_bytes.len(),
                module_sha256: expected_kexec_sha,
            },
            PlatformEvent::RestoreStorage,
        ]
    );
    let persisted = load_state(fix.boot_dir()).unwrap().unwrap();
    assert_eq!(persisted.status, BootStatus::Unsettled);
    assert_eq!(persisted.remaining_attempts, 1);
}

#[test]
fn gpio_polarity_and_proc_mounts_parsers() {
    // Active-low (Mazda Gen-1 default: 1 = idle, 0 = Reverse asserted)
    assert_eq!(parse_gpio_value("1\n", true), Ok(false));
    assert_eq!(parse_gpio_value("0\n", true), Ok(true));
    // Active-high
    assert_eq!(parse_gpio_value("1\n", false), Ok(true));
    assert_eq!(parse_gpio_value("0\n", false), Ok(false));
    assert!(parse_gpio_value("2\n", true).is_err());

    let mounts = "\
rootfs / rootfs rw 0 0
/dev/mmcblk0p5 /tmp/mnt/data_persist ext4 rw,relatime,data=ordered 0 0
/dev/sda1 /tmp/mnt/sd_nav vfat rw,noatime 0 0
";
    assert_eq!(
        parse_proc_mounts_state(mounts, "/tmp/mnt/data_persist"),
        MountState::MountedReadWrite
    );
    assert_eq!(
        parse_proc_mounts_state(mounts, "/tmp/mnt/missing"),
        MountState::NotMounted
    );

    let mounts_ro = format!("{mounts}/dev/mmcblk0p5 /tmp/mnt/data_persist ext4 ro,relatime 0 0\n");
    assert_eq!(
        parse_proc_mounts_state(&mounts_ro, "/tmp/mnt/data_persist"),
        MountState::MountedReadOnly
    );
}

// ── 6. End-to-End Pack + Verify + Dry-Run + CLI Tests ────────────────────────

#[test]
fn dry_run_has_zero_side_effects_on_disk() {
    let fix = Fixture::create("dry-run", SafetyPolicy::default());
    let mut mock = MockPlatform::default();

    let outcome = dry_run(fix.boot_dir(), &fix.manifest_path, &mut mock);
    assert!(matches!(
        outcome,
        DryRunOutcome::WouldChainload {
            ref planned_state,
            ..
        } if planned_state.remaining_attempts == 1 && planned_state.boot_count == 1
    ));
    assert!(
        !state_file_path(fix.boot_dir()).exists(),
        "dry-run must NOT create or mutate cmu-boot.state"
    );
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
        ],
        "dry-run must NEVER call quiesce_storage or kexec_load_module"
    );
}

#[test]
fn end_to_end_cli_pack_verify_dry_run_settle_and_tamper_detection() {
    let bin = env!("CARGO_BIN_EXE_greenlight-boot");
    let artifacts = TempDir::new("cli-artifacts");
    let sd_card = TempDir::new("cli-cmuboot");

    fs::write(
        artifacts.path().join("oc_kexec_greenlight-hw11.ko"),
        synthetic_kexec_bytes(b"KEXEC-BINARY-CONTENT"),
    )
    .unwrap();
    fs::write(
        artifacts.path().join("zImage-7.3.7-greenlight-hw11"),
        synthetic_zimage_bytes(b"ZIMAGE-CONTENT"),
    )
    .unwrap();
    fs::write(
        artifacts.path().join("imx6q-mazda-cmu.dtb"),
        synthetic_dtb_bytes(b"DTB-CONTENT"),
    )
    .unwrap();
    fs::write(
        artifacts.path().join("initramfs-hw11.cpio.gz"),
        synthetic_initramfs_bytes(b"INITRAMFS-CONTENT"),
    )
    .unwrap();

    // Auto-discovery helper picks all 4 cleanly
    let discovered = discover_artifacts(artifacts.path(), None, None, None, None).unwrap();
    assert!(discovered.kexec_module.ends_with("oc_kexec_greenlight-hw11.ko"));
    assert!(discovered.kernel.ends_with("zImage-7.3.7-greenlight-hw11"));
    assert!(discovered.dtb.ends_with("imx6q-mazda-cmu.dtb"));
    assert!(discovered.initramfs.ends_with("initramfs-hw11.cpio.gz"));

    // 1. CLI `pack`
    let pack_out = Command::new(bin)
        .args([
            "pack",
            "--artifact-dir",
            artifacts.path().to_str().unwrap(),
            "--out-dir",
            sd_card.path().to_str().unwrap(),
            "--name",
            "Greenlight OS 0.1.0 Test",
            "--max-unsettled-boots",
            "3",
        ])
        .output()
        .expect("run greenlight-boot pack");
    assert!(
        pack_out.status.success(),
        "pack failed: {}",
        String::from_utf8_lossy(&pack_out.stderr)
    );
    assert!(sd_card.path().join(DEFAULT_MANIFEST_FILENAME).is_file());

    // 2. CLI `verify`
    let verify_out = Command::new(bin)
        .args(["verify", "--boot-dir", sd_card.path().to_str().unwrap()])
        .output()
        .expect("run greenlight-boot verify");
    assert!(
        verify_out.status.success(),
        "verify failed: {}",
        String::from_utf8_lossy(&verify_out.stderr)
    );
    assert!(String::from_utf8_lossy(&verify_out.stdout).contains("VERIFY_OK"));

    // 3. CLI `dry-run` with explicit idle Reverse GPIO file (active-low: '1' = idle)
    let rev_gpio = sd_card.path().join("sim-reverse-gpio");
    fs::write(&rev_gpio, "1\n").unwrap();
    let dry_ok = Command::new(bin)
        .args([
            "dry-run",
            "--boot-dir",
            sd_card.path().to_str().unwrap(),
            "--reverse-gpio",
            rev_gpio.to_str().unwrap(),
        ])
        .output()
        .expect("run greenlight-boot dry-run");
    assert!(
        dry_ok.status.success(),
        "dry-run failed: {}",
        String::from_utf8_lossy(&dry_ok.stderr)
    );
    assert!(String::from_utf8_lossy(&dry_ok.stdout).contains("WOULD_CHAINLOAD"));

    // 4. CLI `dry-run` with Reverse asserted ('0' = engaged) -> exit code 13!
    fs::write(&rev_gpio, "0\n").unwrap();
    let dry_rev = Command::new(bin)
        .args([
            "dry-run",
            "--boot-dir",
            sd_card.path().to_str().unwrap(),
            "--reverse-gpio",
            rev_gpio.to_str().unwrap(),
        ])
        .output()
        .expect("run dry-run reverse");
    assert_eq!(dry_rev.status.code(), Some(13));
    assert!(String::from_utf8_lossy(&dry_rev.stderr).contains("REVERSE_ENGAGED"));

    // 5. CLI `dry-run` with escape flag present -> exit code 14!
    fs::write(&rev_gpio, "1\n").unwrap();
    let esc_flag = sd_card.path().join("sim-escape-flag");
    fs::write(&esc_flag, "1").unwrap();
    let dry_esc = Command::new(bin)
        .args([
            "dry-run",
            "--boot-dir",
            sd_card.path().to_str().unwrap(),
            "--reverse-gpio",
            rev_gpio.to_str().unwrap(),
            "--escape-flag",
            esc_flag.to_str().unwrap(),
        ])
        .output()
        .expect("run dry-run escape");
    assert_eq!(dry_esc.status.code(), Some(14));
    assert!(String::from_utf8_lossy(&dry_esc.stderr).contains("ESCAPE_HATCH_TRIGGERED"));
    fs::remove_file(&esc_flag).unwrap();

    // 6. CLI `settle`
    let settle_out = Command::new(bin)
        .args(["settle", "--boot-dir", sd_card.path().to_str().unwrap()])
        .output()
        .expect("run greenlight-boot settle");
    assert!(settle_out.status.success());
    assert!(String::from_utf8_lossy(&settle_out.stdout).contains("SETTLE_OK"));

    // 7. Tamper with packed initramfs -> `verify` returns exit code 11!
    let initramfs_packed = sd_card.path().join("boot/initramfs-hw11.cpio.gz");
    let mut raw = fs::read(&initramfs_packed).unwrap();
    raw[10] ^= 0x01;
    fs::write(&initramfs_packed, raw).unwrap();

    let verify_bad = Command::new(bin)
        .args(["verify", "--boot-dir", sd_card.path().to_str().unwrap()])
        .output()
        .expect("run verify after tamper");
    assert_eq!(verify_bad.status.code(), Some(11));
    assert!(String::from_utf8_lossy(&verify_bad.stderr).contains("INTEGRITY_FAILED"));
}

#[test]
fn pack_in_place_and_missing_manifest_fallthrough() {
    let dir = TempDir::new("in-place");
    let boot = dir.path().join("boot");
    fs::create_dir_all(&boot).unwrap();

    let kexec = boot.join("oc_kexec.ko");
    let kernel = boot.join("zImage-7.3.7");
    let dtb = boot.join("imx6q-mazda-cmu.dtb");
    let initramfs = boot.join("initramfs.cpio.gz");

    fs::write(&kexec, synthetic_kexec_bytes(b"in-place-kexec")).unwrap();
    fs::write(&kernel, synthetic_zimage_bytes(b"in-place-kernel")).unwrap();
    fs::write(&dtb, synthetic_dtb_bytes(b"in-place-dtb")).unwrap();
    fs::write(&initramfs, synthetic_initramfs_bytes(b"in-place-initramfs")).unwrap();

    // Before packing, missing manifest must cleanly fall through with code 10.
    let mut mock = MockPlatform::default();
    let missing_out = execute_boot(
        dir.path(),
        &dir.path().join(DEFAULT_MANIFEST_FILENAME),
        "",
        &mut mock,
    );
    assert!(matches!(
        missing_out,
        BootOutcome::FallthroughToStock { ref reason } if reason.exit_code() == 10
    ));
    assert!(mock.events.is_empty());

    // Pack in place
    let packed = pack_boot_dir(&PackOptions {
        out_dir: dir.path().to_path_buf(),
        name: "Greenlight In-Place".to_string(),
        board: "mazda-gen1-imx6q".to_string(),
        cmdline: None,
        safety: SafetyPolicy::default(),
        kexec_module_src: kexec,
        kernel_src: kernel,
        dtb_src: dtb,
        initramfs_src: initramfs,
        boot_subdir: "boot".to_string(),
        in_place: true,
    })
    .unwrap();
    assert_eq!(packed.manifest.kexec_module.as_str(), "boot/oc_kexec.ko");
    assert_eq!(packed.state.status, BootStatus::Settled);

    // Boot succeeds after in-place pack
    let mut mock2 = MockPlatform::with_state_inspection(dir.path());
    let ok = execute_boot(dir.path(), &packed.manifest_path, "debug=0", &mut mock2);
    assert!(matches!(ok, BootOutcome::Chainloaded { .. }));
    assert_eq!(mock2.last_kexec_params.as_deref(), Some("debug=0"));
}

#[test]
fn manifest_symlink_is_rejected() {
    #[cfg(unix)]
    {
        let fix = Fixture::create("manifest-symlink", SafetyPolicy::default());
        let dir2 = TempDir::new("manifest-symlink-link");
        let link = dir2.path().join(DEFAULT_MANIFEST_FILENAME);
        std::os::unix::fs::symlink(&fix.manifest_path, &link).unwrap();
        assert!(BootManifest::from_file(&link).is_err());
    }
}

#[test]
fn lowering_max_unsettled_boots_clamps_remaining_attempts() {
    let fix = Fixture::create(
        "clamp-max",
        SafetyPolicy {
            max_unsettled_boots: 5,
            defer_on_reverse: false,
            escape_hatch: EscapeHatch::None,
        },
    );
    let mut manifest = BootManifest::from_file(&fix.manifest_path).unwrap();
    // Simulate prior unsettled state with 4 remaining out of 5
    save_state_atomic(
        fix.boot_dir(),
        &BootState {
            schema: 1,
            status: BootStatus::Unsettled,
            remaining_attempts: 4,
            max_attempts: 5,
            boot_count: 1,
            manifest_sha256: Some(manifest.fingerprint()),
        },
    )
    .unwrap();

    // Operator lowers max_unsettled_boots to 2 (same payloads -> same fingerprint)
    manifest.safety.max_unsettled_boots = 2;
    fs::write(&fix.manifest_path, manifest.to_toml_string()).unwrap();

    let mut mock = MockPlatform::default();
    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::Chainloaded {
            ref persisted_state,
            ..
        } if persisted_state.remaining_attempts == 1 && persisted_state.max_attempts == 2
    ));
}

#[cfg(target_os = "linux")]
#[test]
fn linux_platform_reads_reverse_gpio_escape_flag_and_quiesce_mounts() {
    use greenlight_boot::platform::{ChainloadPlatform, LinuxPlatform, PlatformConfig};

    let dir = TempDir::new("linux-platform");
    let gpio = dir.path().join("reverse_val");
    let esc = dir.path().join("escape_flag");
    let mounts = dir.path().join("proc_mounts");

    fs::write(&gpio, "1\n").unwrap(); // active-low idle -> false
    fs::write(
        &mounts,
        "rootfs / rootfs rw 0 0\n/dev/mmcblk0p5 /tmp/mnt/data_persist ext4 ro,relatime 0 0\n",
    )
    .unwrap();

    let mut plat = LinuxPlatform::new(PlatformConfig {
        reverse_gpio_paths: vec![gpio.clone()],
        explicit_reverse_gpio: true,
        reverse_gpio_export_num: None,
        reverse_active_low: true,
        escape_flag_paths: vec![esc.clone()],
        input_dev_dir: dir.path().join("no-input"),
        escape_keycodes: vec![158, 14, 1],
        quiesce_mount_path: PathBuf::from("/tmp/mnt/data_persist/"),
        proc_mounts_path: mounts.clone(),
    });

    assert_eq!(plat.is_reverse_engaged(), Ok(false));
    fs::write(&gpio, "0\n").unwrap(); // active-low asserted -> true
    assert_eq!(plat.is_reverse_engaged(), Ok(true));

    assert_eq!(plat.is_escape_hatch_triggered(EscapeHatch::HoldBack), Ok(false));
    fs::write(&esc, "1").unwrap();
    assert_eq!(plat.is_escape_hatch_triggered(EscapeHatch::HoldBack), Ok(true));
    assert_eq!(plat.is_escape_hatch_triggered(EscapeHatch::None), Ok(false));

    // Already mounted RO in proc_mounts (even with trailing slash!) -> quiesce_storage succeeds without EPERM
    assert_eq!(plat.quiesce_storage(), Ok(()));
    // restore_storage is a clean no-op because quiesce_storage didn't flip RW -> RO
    assert_eq!(plat.restore_storage(), Ok(()));

    // Missing Reverse GPIO -> fail-closed ReverseProbe error
    fs::remove_file(&gpio).unwrap();
    assert!(matches!(
        plat.is_reverse_engaged(),
        Err(PlatformError::ReverseProbe(_))
    ));
}

// ── 7. Security & Audit Remediation Regression Tests (P0-2..P0-4, P1, P2) ────

#[test]
fn mid_hash_reverse_aborts_before_burning_attempt_or_quiesce() {
    let fix = Fixture::create("mid-hash-reverse", SafetyPolicy::default());
    let mut mock = MockPlatform {
        reverse_sequence: VecDeque::from([Ok(false), Ok(true)]),
        ..MockPlatform::with_state_inspection(fix.boot_dir())
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::ReverseEngaged
        }
    ));
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::CheckReverse,
        ]
    );
    assert!(
        load_state(fix.boot_dir()).unwrap().is_none(),
        "mid-hash Reverse must abort BEFORE burning an anti-bootloop attempt"
    );
    assert!(mock.last_kexec_bytes.is_none());
}

#[test]
fn late_reverse_after_quiesce_restores_storage_and_skips_kexec() {
    let fix = Fixture::create("late-reverse", SafetyPolicy::default());
    let mut mock = MockPlatform {
        reverse_sequence: VecDeque::from([Ok(false), Ok(false), Ok(true)]),
        ..MockPlatform::with_state_inspection(fix.boot_dir())
    };

    let out = execute_boot(fix.boot_dir(), &fix.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::ReverseEngaged
        }
    ));
    assert_eq!(
        mock.events,
        vec![
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::CheckReverse,
            PlatformEvent::CheckEscapeHatch(EscapeHatch::HoldBack),
            PlatformEvent::QuiesceStorage,
            PlatformEvent::CheckReverse,
            PlatformEvent::RestoreStorage,
        ]
    );
    assert!(mock.last_kexec_bytes.is_none());
}

#[test]
fn plan_next_attempt_rejects_zero_or_excessive_max_unsettled_boots() {
    let fix = Fixture::create("zero-max-policy", SafetyPolicy::default());
    let mut manifest = BootManifest::from_file(&fix.manifest_path).unwrap();

    // Direct API caller constructing max_unsettled_boots = 0 must NEVER wrap 0u32 - 1 -> u32::MAX!
    manifest.safety.max_unsettled_boots = 0;
    assert!(matches!(
        plan_next_attempt(None, &manifest),
        Err(StateError::InvalidPolicy { .. })
    ));

    // Also guard > MAX_UNSETTLED_BOOTS_LIMIT
    manifest.safety.max_unsettled_boots = MAX_UNSETTLED_BOOTS_LIMIT + 1;
    assert!(matches!(
        plan_next_attempt(None, &manifest),
        Err(StateError::InvalidPolicy { .. })
    ));
}

#[test]
fn boot_state_rejects_duplicate_keys() {
    let dup = "\
schema = 1
status = \"unsettled\"
remaining_attempts = 1
remaining_attempts = 99
max_attempts = 2
boot_count = 1
";
    assert!(
        BootState::parse(dup).is_err(),
        "duplicate keys in cmu-boot.state must fail closed"
    );
}

#[test]
fn proc_mounts_normalizes_trailing_slashes_and_octal_escapes() {
    let mounts = "\
/dev/mmcblk0p5 /tmp/mnt/data_persist ext4 rw,relatime 0 0
/dev/sda1 /mnt/my\\040sd\\011card vfat ro,noatime 0 0
rootfs / rootfs rw 0 0
";
    assert_eq!(
        parse_proc_mounts_state(mounts, "/tmp/mnt/data_persist/"),
        MountState::MountedReadWrite
    );
    assert_eq!(
        parse_proc_mounts_state(mounts, "/tmp/mnt/data_persist///"),
        MountState::MountedReadWrite
    );
    assert_eq!(
        parse_proc_mounts_state(mounts, "/mnt/my sd\tcard"),
        MountState::MountedReadOnly
    );
    assert_eq!(
        parse_proc_mounts_state(mounts, "/mnt/my sd\tcard/"),
        MountState::MountedReadOnly
    );
    assert_eq!(
        parse_proc_mounts_state(mounts, "/"),
        MountState::MountedReadWrite
    );
}

#[test]
fn verifier_rejects_empty_payload_oversized_dtb_and_invalid_magic_before_step_5() {
    // 1. 0-byte kexec_module (even with matching SHA-256 of empty bytes) must fail closed before Step 5!
    let fix_empty = Fixture::create("empty-kexec", SafetyPolicy::default());
    let mut m_empty = BootManifest::from_file(&fix_empty.manifest_path).unwrap();
    let kexec_path = m_empty.kexec_module.join_under(fix_empty.boot_dir());
    fs::write(&kexec_path, b"").unwrap();
    m_empty.sha256.kexec_module = Sha256::hash_bytes(b"");
    fs::write(&fix_empty.manifest_path, m_empty.to_toml_string()).unwrap();

    let mut mock = MockPlatform::with_state_inspection(fix_empty.boot_dir());
    let out = execute_boot(fix_empty.boot_dir(), &fix_empty.manifest_path, "", &mut mock);
    assert!(matches!(
        out,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::Integrity(VerifyError::EmptyPayload {
                kind: PayloadKind::KexecModule,
                ..
            })
        }
    ));
    assert!(load_state(fix_empty.boot_dir()).unwrap().is_none());
    assert!(!mock.events.contains(&PlatformEvent::QuiesceStorage));

    // 2. Bad ELF magic on kexec_module (with matching SHA-256)
    let fix_magic = Fixture::create("bad-magic", SafetyPolicy::default());
    let mut m_magic = BootManifest::from_file(&fix_magic.manifest_path).unwrap();
    let bad_ko = b"NOT-AN-ELF-MODULE".repeat(16);
    fs::write(m_magic.kexec_module.join_under(fix_magic.boot_dir()), &bad_ko).unwrap();
    m_magic.sha256.kexec_module = Sha256::hash_bytes(&bad_ko);
    assert!(matches!(
        verify_all_streaming(fix_magic.boot_dir(), &m_magic),
        Err(VerifyError::InvalidMagic {
            kind: PayloadKind::KexecModule,
            ..
        })
    ));

    // 3. Bad FDT magic on DTB (with matching SHA-256)
    let fix_dtb = Fixture::create("bad-dtb-magic", SafetyPolicy::default());
    let mut m_dtb = BootManifest::from_file(&fix_dtb.manifest_path).unwrap();
    let bad_dtb = b"NOT-A-DTB-HEADER".repeat(16);
    fs::write(m_dtb.dtb.join_under(fix_dtb.boot_dir()), &bad_dtb).unwrap();
    m_dtb.sha256.dtb = Sha256::hash_bytes(&bad_dtb);
    assert!(matches!(
        verify_all_streaming(fix_dtb.boot_dir(), &m_dtb),
        Err(VerifyError::InvalidMagic {
            kind: PayloadKind::Dtb,
            ..
        })
    ));

    // 4. Bad ARM zImage magic on kernel rejected, while U-Boot uImage magic is accepted
    let fix_kern = Fixture::create("bad-kernel-magic", SafetyPolicy::default());
    let mut m_kern = BootManifest::from_file(&fix_kern.manifest_path).unwrap();
    let bad_kern = b"NOT-A-KERNEL-IMAGE".repeat(16);
    fs::write(m_kern.kernel.join_under(fix_kern.boot_dir()), &bad_kern).unwrap();
    m_kern.sha256.kernel = Sha256::hash_bytes(&bad_kern);
    assert!(matches!(
        verify_all_streaming(fix_kern.boot_dir(), &m_kern),
        Err(VerifyError::InvalidMagic {
            kind: PayloadKind::Kernel,
            ..
        })
    ));

    let mut uimage = UIMAGE_MAGIC_BE.to_vec();
    uimage.extend_from_slice(&[0u8; 64]);
    fs::write(m_kern.kernel.join_under(fix_kern.boot_dir()), &uimage).unwrap();
    m_kern.sha256.kernel = Sha256::hash_bytes(&uimage);
    assert!(verify_all_streaming(fix_kern.boot_dir(), &m_kern).is_ok());

    // 5. DTB exceeding MAX_DTB_BYTES (4 MiB) is rejected
    let fix_big = Fixture::create("big-dtb", SafetyPolicy::default());
    let m_big = BootManifest::from_file(&fix_big.manifest_path).unwrap();
    let dtb_p = m_big.dtb.join_under(fix_big.boot_dir());
    let f = fs::File::create(&dtb_p).unwrap();
    f.set_len(MAX_DTB_BYTES + 1).unwrap();
    assert!(matches!(
        verify_all_streaming(fix_big.boot_dir(), &m_big),
        Err(VerifyError::TooLarge {
            kind: PayloadKind::Dtb,
            ..
        })
    ));
}

#[cfg(unix)]
#[test]
fn symlink_state_stale_tmp_symlink_and_intermediate_dir_symlink_are_handled_safely() {
    use std::os::unix::fs::symlink;

    // 1. Symlink at cmu-boot.state is rejected by load_state (O_NOFOLLOW)
    let dir = TempDir::new("symlink-state");
    let outside = TempDir::new("symlink-state-outside");
    let outside_target = outside.path().join("secret.txt");
    fs::write(&outside_target, "UNTOUCHED").unwrap();

    symlink(&outside_target, state_file_path(dir.path())).unwrap();
    assert!(load_state(dir.path()).is_err());
    fs::remove_file(state_file_path(dir.path())).unwrap();

    // 2. Pre-existing symlink at cmu-boot.state.tmp is unlinked safely without overwriting target!
    let tmp_path = dir.path().join("cmu-boot.state.tmp");
    symlink(&outside_target, &tmp_path).unwrap();
    let sample_state = BootState {
        schema: 1,
        status: BootStatus::Settled,
        remaining_attempts: 2,
        max_attempts: 2,
        boot_count: 0,
        manifest_sha256: None,
    };
    save_state_atomic(dir.path(), &sample_state).unwrap();
    assert_eq!(
        fs::read_to_string(&outside_target).unwrap(),
        "UNTOUCHED",
        "stale .tmp symlink target must NEVER be overwritten"
    );
    assert!(load_state(dir.path()).unwrap().is_some());

    // 3. Intermediate directory symlink inside boot_dir (`boot -> outside_dir`) rejected by openat(O_NOFOLLOW)
    let fix = Fixture::create("intermediate-dir-symlink", SafetyPolicy::default());
    let manifest = BootManifest::from_file(&fix.manifest_path).unwrap();
    let relocated = TempDir::new("relocated-boot-dir");
    let real_boot = fix.boot_dir().join("boot");
    let dst_boot = relocated.path().join("boot");
    fs::rename(&real_boot, &dst_boot).unwrap();
    symlink(&dst_boot, &real_boot).unwrap();

    assert!(matches!(
        verify_all_streaming(fix.boot_dir(), &manifest),
        Err(VerifyError::SymlinkRejected { .. })
    ));
}

#[test]
fn manifest_rejects_control_chars_in_cmdline_and_pack_accepts_root_boot_subdir() {
    let h = "b".repeat(64);
    let bad_cmdline_esc = format!(
        "\
schema = 1
name = \"Greenlight\"
board = \"mazda-gen1-imx6q\"
kexec_module = \"oc_kexec.ko\"
kernel = \"zImage\"
dtb = \"cmu.dtb\"
initramfs = \"initramfs.cpio.gz\"
cmdline = \"console=ttymxc1\\u0007quiet\"
[sha256]
kexec_module = \"{h}\"
kernel = \"{h}\"
dtb = \"{h}\"
initramfs = \"{h}\"
"
    );
    assert!(matches!(
        BootManifest::parse(&bad_cmdline_esc),
        Err(ManifestError::InvalidValue { .. })
    ));

    let bad_cmdline_raw = bad_cmdline_esc.replace("\\u0007", "\x07");
    assert!(matches!(
        BootManifest::parse(&bad_cmdline_raw),
        Err(ManifestError::Syntax { .. })
    ));

    // Pack with --boot-subdir "/" normalizes cleanly to root of out_dir
    let src = TempDir::new("root-subdir-src");
    let out = TempDir::new("root-subdir-out");
    let kexec = src.path().join("oc_kexec.ko");
    let kernel = src.path().join("zImage-7.3.7");
    let dtb = src.path().join("imx6q-mazda-cmu.dtb");
    let initramfs = src.path().join("initramfs.cpio.gz");
    fs::write(&kexec, synthetic_kexec_bytes(b"root-k")).unwrap();
    fs::write(&kernel, synthetic_zimage_bytes(b"root-z")).unwrap();
    fs::write(&dtb, synthetic_dtb_bytes(b"root-d")).unwrap();
    fs::write(&initramfs, synthetic_initramfs_bytes(b"root-i")).unwrap();

    let packed = pack_boot_dir(&PackOptions {
        out_dir: out.path().to_path_buf(),
        name: "Greenlight Root".to_string(),
        board: "mazda-gen1-imx6q".to_string(),
        cmdline: None,
        safety: SafetyPolicy::default(),
        kexec_module_src: kexec,
        kernel_src: kernel,
        dtb_src: dtb,
        initramfs_src: initramfs,
        boot_subdir: "/".to_string(),
        in_place: false,
    })
    .expect("pack with boot_subdir '/' should succeed");
    assert_eq!(packed.manifest.kexec_module.as_str(), "oc_kexec.ko");

    // CLI dry-run with explicit nonexistent --reverse-gpio MUST fail closed with exit code 13
    let bin = env!("CARGO_BIN_EXE_greenlight-boot");
    let missing_gpio = out.path().join("does-not-exist-gpio");
    let dry_missing = Command::new(bin)
        .args([
            "dry-run",
            "--boot-dir",
            out.path().to_str().unwrap(),
            "--reverse-gpio",
            missing_gpio.to_str().unwrap(),
        ])
        .output()
        .expect("run dry-run missing explicit reverse-gpio");
    assert_eq!(dry_missing.status.code(), Some(13));
    assert!(String::from_utf8_lossy(&dry_missing.stderr).contains("REVERSE_PROBE_FAILED"));
}
