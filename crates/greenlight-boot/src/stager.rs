//! Decoupled DDR3 physical-RAM kernel+DTB stager for `oc_kexec_jump.ko` (#18).
//!
//! Breaks stock Mazda Connect ARMv7 Linux 3.0.35's `11.86 MiB` (`12,435,456 B`)
//! `MODULES_VADDR` ceiling (`0x7f000000..0x80000000` minus `4.14 MiB` stock modules)
//! by staging a SHA-256-verified `zImage || dtb` payload directly into the i.MX6Q
//! Vivante `galcore` carveout (`0x30000000..0x3fffffff`) at physical `0x38000000`,
//! reading it back from DDR3 to verify FNV-1a + ARM `zImage` magic + SHA-256, and
//! publishing a 16-byte `"GLKX"` handoff header at physical `0x37ff1000` consumed by
//! the ~5.1 KiB `oc_kexec_jump.ko` module.
//!
//! Safety invariants:
//! - Strictly confined to `[0x37ff0000, 0x3c000000)` inside the 256 MiB `galcore`
//!   carveout — never touches Linux System RAM (`0x10000000..0x2f7fffff`), MMIO, or flash.
//! - Uses a fixed 64 KiB streaming buffer (zero multi-megabyte heap spikes).
//! - Invalidates `hdr[0] = 0` before writing and on any error/abort so no stale
//!   `GLKX` magic ever lingers in DDR3.
//! - 100% Linux 3.0.35 compatible (`openat`, `O_NOFOLLOW`, `O_SYNC`, `mmap`/`munmap`).

use crate::manifest::{PayloadKind, SafeRelPath};
use crate::sha256::{Digest, Sha256};
use crate::verify::{
    ARM_ZIMAGE_MAGIC_LE, ARM_ZIMAGE_MAGIC_OFFSET, FDT_MAGIC, MAX_DTB_BYTES, MAX_KERNEL_BYTES,
    open_contained_file,
};
use std::fmt;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use std::sync::atomic::{Ordering, fence};

/// Physical base of the MMU-off trampoline + handoff header page (`galcore` carveout).
pub const PHYS_TRAMP: u64 = 0x37ff_0000;
/// Byte offset from `PHYS_TRAMP` to the 16-byte `"GLKX"` handoff header (`0x37ff_1000`).
pub const HDR_OFF: usize = 0x1000;
/// Word (`u32`) offset from `PHYS_TRAMP` to the handoff header.
pub const HDR_WORD_OFF: usize = HDR_OFF / 4;
/// Byte offset from `PHYS_TRAMP` to the DDR3 payload staging buffer (`0x3800_0000`).
pub const STAGING_OFF: usize = 0x10000;
/// Word (`u32`) offset from `PHYS_TRAMP` to the DDR3 payload staging buffer.
pub const STAGING_WORD_OFF: usize = STAGING_OFF / 4;
/// Physical base of the DDR3 payload staging buffer.
pub const PHYS_STAGING: u64 = PHYS_TRAMP + (STAGING_OFF as u64);

/// Handoff header magic `"GLKX"` (`0x474c4b58` little-endian `u32`, legacy v1 pre-staged DDR3).
pub const GLKX_MAGIC: u32 = 0x474c_4b58;
/// Handoff header magic `"GLK2"` (`0x474c4b32` little-endian `u32`, v2 cached `__copy_from_user`).
pub const GLK2_MAGIC: u32 = 0x474c_4b32;
/// XOR mask mixed into `hdr[7]` to guard the 32-byte `GLK2` descriptor against torn writes.
pub const GLK2_HDR_XOR_MASK: u32 = 0xa5a5_5a5a;
/// `GLK2` header flag (bit 0): target Linux 7 kernel supports in-place boot at `0x38000000`
/// (0 ms trampoline copy; detected from DTB `/chosen/greenlight,inplace-zreladdr`).
pub const GLKX_FLAG_INPLACE_BOOT: u32 = 0x0000_0001;
/// `.modinfo` capability marker embedded in `oc_kexec_jump.ko` when `GLK2` cached staging is supported.
pub const GLKX_V2_ABI_MARKER: &[u8] = b"glkx_abi=v2_cached\0";
/// Authoritative DTB boolean property under `/chosen` advertising zero-copy `0x38000000` zImage boot.
pub const DTB_INPLACE_ZRELADDR_PROP: &str = "greenlight,inplace-zreladdr";
/// Strict Stock Linux 3.0.35 `VMSPLIT_2G` userspace virtual address ceiling (`0x7f000000`).
pub const USER_VADDR_LIMIT_32: u64 = 0x7f00_0000;
/// ARM32 Linux `zImage` header magic (`0x016f2818` at byte offset `0x24`).
pub const ZIMAGE_MAGIC: u32 = 0x016f_2818;
/// Word index of `ZIMAGE_MAGIC` inside the staged payload (`0x24 / 4 = 9`).
pub const ZIMAGE_MAGIC_WORD_IDX: usize = ARM_ZIMAGE_MAGIC_OFFSET / 4;

/// Minimum staged `zImage+dtb` payload size accepted by `oc_kexec_jump.ko` (4 KiB).
pub const MIN_STAGED_PAYLOAD_BYTES: usize = 4096;
/// Maximum staged `zImage+dtb` payload size accepted by `oc_kexec_jump.ko` (64 MiB).
/// Bounds staging strictly to `0x38000000..0x3c000000` inside the `0x30000000..0x3fffffff`
/// `galcore` carveout.
pub const MAX_STAGED_PAYLOAD_BYTES: usize = 64 * 1024 * 1024;
/// Required 32-byte payload alignment for the `ldmia`/`stmia` copy loop in `oc_kexec_jump_tramp.S`.
pub const STAGING_ALIGN: usize = 32;
/// Page granularity for `/dev/mem` `mmap` sizing.
pub const PAGE_ALIGN: usize = 4096;

/// Stock Mazda Connect ARMv7 Linux 3.0.35 `MODULES_VADDR..MODULES_END` usable ceiling:
/// 16 MiB (`0x7f000000..0x80000000`) minus 4.14 MiB occupied by stock modules = `11.86 MiB`.
/// Any monolithic `.ko` exceeding this ceiling fails `SYS_init_module` with `vmap allocation failed`.
pub const STOCK_3035_MODULES_CEILING_BYTES: u64 = 12_435_456;

/// Upper bound on a decoupled `oc_kexec_jump.ko` jump module (actual compiled size is ~5.1 KiB).
pub const MAX_STAGED_JUMP_MODULE_BYTES: u64 = 512 * 1024;

/// FNV-1a 32-bit offset basis matching `oc_kexec_jump.c` and `stage_zimage.c`.
pub const FNV1A_OFFSET_BASIS: u32 = 2_166_136_261;
/// FNV-1a 32-bit prime matching `oc_kexec_jump.c` and `stage_zimage.c`.
pub const FNV1A_PRIME: u32 = 16_777_619;

const STREAM_BUF_LEN: usize = 64 * 1024;
/// Bulk word chunk size (16,384 `u32` words = 64 KiB) for `/dev/mem` burst transfers.
const BULK_WORDS_LEN: usize = STREAM_BUF_LEN / 4;

/// Word-wise (`u32`) FNV-1a checksum matching `oc_kexec_jump.c` bit-for-bit.
#[derive(Debug, Clone, Copy)]
pub struct Fnv1a32Words(u32);

impl Default for Fnv1a32Words {
    fn default() -> Self {
        Self::new()
    }
}

impl Fnv1a32Words {
    pub const fn new() -> Self {
        Self(FNV1A_OFFSET_BASIS)
    }

    #[inline]
    pub fn update_word(&mut self, word: u32) {
        self.0 ^= word;
        self.0 = self.0.wrapping_mul(FNV1A_PRIME);
    }

    #[inline]
    pub const fn finalize(self) -> u32 {
        self.0
    }
}

/// Round `n` up to the next multiple of 32 bytes (returns `None` on overflow).
pub const fn align_up_32(n: usize) -> Option<usize> {
    match n.checked_add(STAGING_ALIGN - 1) {
        Some(v) => Some(v & !(STAGING_ALIGN - 1)),
        None => None,
    }
}

/// Compute the page-aligned `/dev/mem` mapping length required for `pay_sz` bytes.
pub const fn required_map_bytes(pay_sz: usize) -> Option<usize> {
    let Some(pay_aligned) = align_up_32(pay_sz) else {
        return None;
    };
    let Some(raw) = STAGING_OFF.checked_add(pay_aligned) else {
        return None;
    };
    match raw.checked_add(PAGE_ALIGN - 1) {
        Some(v) => Some(v & !(PAGE_ALIGN - 1)),
        None => None,
    }
}

/// Verified plan computed before touching `/dev/mem`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StagedPayloadPlan {
    /// Bytes from `kernel` that will be written to DDR3 (`zImage` prefix if an old DTB was appended).
    pub kernel_staged_len: usize,
    /// Total length of the `kernel` file on disk (hashed in full against `manifest.sha256.kernel`).
    pub kernel_file_len: usize,
    /// Whether an already-appended DTB at `zImage` `_end - _start` will be replaced by `manifest.dtb`.
    pub replaced_embedded_dtb: bool,
    /// Exact length of the `dtb` file appended after `kernel_staged_len`.
    pub dtb_len: usize,
    /// Combined `zImage || dtb` payload length written into `hdr[1]`.
    pub payload_bytes: usize,
    /// 32-byte-aligned payload size hashed by FNV-1a and copied by `oc_kexec_jump_tramp.S`.
    pub payload_aligned_bytes: usize,
    /// Page-aligned mapping size starting at `PHYS_TRAMP`.
    pub map_bytes: usize,
}

/// Summary returned after DDR3 staging and readback verification succeed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StagedSummary {
    pub phys_addr: u64,
    pub payload_bytes: usize,
    pub payload_aligned_bytes: usize,
    pub fnv1a: u32,
    pub replaced_embedded_dtb: bool,
    /// `true` when v2 in-kernel `MT_DEVICE_CACHED` + `__copy_from_user` (`GLK2`) was armed.
    pub cached_v2: bool,
    /// `true` when DTB `/chosen/greenlight,inplace-zreladdr` armed 0 ms in-place `0x38000000` boot.
    pub in_place_boot: bool,
}

/// Staging errors (always fail-closed; `hdr[0]` is invalidated before returning).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StageError {
    InvalidSize {
        payload_bytes: u64,
        min: usize,
        max: usize,
    },
    InvalidZimageHeader(String),
    IntegrityMismatch(String),
    ReadbackMismatch {
        expected_fnv1a: u32,
        actual_fnv1a: u32,
    },
    RegionTooSmall {
        needed_words: usize,
        available_words: usize,
    },
    Io(String),
}

impl fmt::Display for StageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSize {
                payload_bytes,
                min,
                max,
            } => write!(
                f,
                "staged zImage+dtb payload size {payload_bytes} bytes outside [{min}, {max}]"
            ),
            Self::InvalidZimageHeader(s) => write!(f, "invalid ARM zImage header: {s}"),
            Self::IntegrityMismatch(s) => write!(f, "staging integrity check failed: {s}"),
            Self::ReadbackMismatch {
                expected_fnv1a,
                actual_fnv1a,
            } => write!(
                f,
                "DDR3 readback FNV-1a mismatch: expected 0x{expected_fnv1a:08x}, got 0x{actual_fnv1a:08x}"
            ),
            Self::RegionTooSmall {
                needed_words,
                available_words,
            } => write!(
                f,
                "staging region too small: need {needed_words} u32 words, have {available_words}"
            ),
            Self::Io(s) => write!(f, "staging I/O error: {s}"),
        }
    }
}

impl std::error::Error for StageError {}

/// Testable volatile word-addressable view of `[PHYS_TRAMP, PHYS_TRAMP + map_bytes)`.
pub trait StagingRegion {
    fn len_words(&self) -> usize;
    fn read_word(&self, word_idx: usize) -> u32;
    fn write_word(&mut self, word_idx: usize, val: u32);

    /// Bulk-read `dst.len()` contiguous 32-bit words starting at `start_word`.
    /// Platform implementations override this with aligned burst transfers (`ldmia` on ARMv7).
    fn read_words(&self, start_word: usize, dst: &mut [u32]) {
        for (i, slot) in dst.iter_mut().enumerate() {
            *slot = self.read_word(start_word + i);
        }
    }

    /// Bulk-write `src.len()` contiguous 32-bit words starting at `start_word`.
    /// Platform implementations override this with aligned burst transfers (`stmia` on ARMv7).
    fn write_words(&mut self, start_word: usize, src: &[u32]) {
        for (i, &val) in src.iter().enumerate() {
            self.write_word(start_word + i, val);
        }
    }

    fn memory_barrier(&self) {
        fence(Ordering::SeqCst);
    }
}

/// In-memory mock DDR3 region for deterministic host tests (exact `0x37ff0000` layout).
#[derive(Debug, Clone)]
pub struct MockStagingRegion {
    pub words: Vec<u32>,
    /// Optional word index inside the staging payload (`0..pay_words`) whose value is
    /// flipped on readback to simulate DDR3 bit corruption.
    pub inject_readback_flip_payload_word: Option<usize>,
}

impl MockStagingRegion {
    pub fn for_payload_bytes(pay_sz: usize) -> Self {
        let map_bytes = required_map_bytes(pay_sz).expect("valid payload size");
        Self {
            words: vec![0u32; map_bytes / 4],
            inject_readback_flip_payload_word: None,
        }
    }

    pub fn header(&self) -> [u32; 4] {
        [
            self.words[HDR_WORD_OFF],
            self.words[HDR_WORD_OFF + 1],
            self.words[HDR_WORD_OFF + 2],
            self.words[HDR_WORD_OFF + 3],
        ]
    }

    /// Return the full 8-word (32-byte) `GLK2` handoff header at `0x37ff1000`.
    pub fn header_v2(&self) -> [u32; 8] {
        [
            self.words[HDR_WORD_OFF],
            self.words[HDR_WORD_OFF + 1],
            self.words[HDR_WORD_OFF + 2],
            self.words[HDR_WORD_OFF + 3],
            self.words[HDR_WORD_OFF + 4],
            self.words[HDR_WORD_OFF + 5],
            self.words[HDR_WORD_OFF + 6],
            self.words[HDR_WORD_OFF + 7],
        ]
    }

    /// Return the exact staged bytes `[0..pay_sz]` starting at `STAGING_OFF`.
    pub fn staged_bytes(&self, pay_sz: usize) -> Vec<u8> {
        let mut out = Vec::with_capacity(pay_sz);
        let full_words = pay_sz.div_ceil(4);
        for i in 0..full_words {
            out.extend_from_slice(&self.words[STAGING_WORD_OFF + i].to_le_bytes());
        }
        out.truncate(pay_sz);
        out
    }
}

impl StagingRegion for MockStagingRegion {
    fn len_words(&self) -> usize {
        self.words.len()
    }

    fn read_word(&self, word_idx: usize) -> u32 {
        let val = self.words[word_idx];
        if let Some(flip_rel) = self.inject_readback_flip_payload_word
            && word_idx == STAGING_WORD_OFF + flip_rel
        {
            return val ^ 0x0000_0001;
        }
        val
    }

    fn write_word(&mut self, word_idx: usize, val: u32) {
        self.words[word_idx] = val;
    }

    fn read_words(&self, start_word: usize, dst: &mut [u32]) {
        let end = start_word
            .checked_add(dst.len())
            .expect("MockStagingRegion read range overflow");
        dst.copy_from_slice(&self.words[start_word..end]);
        if let Some(flip_rel) = self.inject_readback_flip_payload_word {
            let flip_abs = STAGING_WORD_OFF + flip_rel;
            if flip_abs >= start_word && flip_abs < end {
                dst[flip_abs - start_word] ^= 0x0000_0001;
            }
        }
    }

    fn write_words(&mut self, start_word: usize, src: &[u32]) {
        let end = start_word
            .checked_add(src.len())
            .expect("MockStagingRegion write range overflow");
        self.words[start_word..end].copy_from_slice(src);
    }
}

/// Immediately invalidate `hdr[0]` (`GLKX`/`GLK2` magic = 0) and scrub `hdr[1..8]` with barriers.
pub fn clear_handoff_header(region: &mut dyn StagingRegion) {
    if region.len_words() > HDR_WORD_OFF {
        region.memory_barrier();
        region.write_word(HDR_WORD_OFF, 0);
        region.memory_barrier();
        let clear_words = (region.len_words() - HDR_WORD_OFF).min(8);
        for off in 1..clear_words {
            region.write_word(HDR_WORD_OFF + off, 0);
        }
        if clear_words > 1 {
            region.memory_barrier();
        }
    }
}

/// Return `true` iff `module_bytes` advertises `glkx_abi=v2_cached\0` in `.modinfo`.
pub fn module_supports_glk2_cached(module_bytes: &[u8]) -> bool {
    module_bytes
        .windows(GLKX_V2_ABI_MARKER.len())
        .any(|w| w == GLKX_V2_ABI_MARKER)
}

/// Compute the `GLK2` header integrity check word (`hdr[7]`) matching `oc_kexec_jump.c`.
pub const fn compute_glk2_header_check(hdr: [u32; 7]) -> u32 {
    hdr[0] ^ hdr[1] ^ hdr[2] ^ hdr[3] ^ hdr[4] ^ hdr[5] ^ hdr[6] ^ GLK2_HDR_XOR_MASK
}

/// Guaranteed 4-byte-aligned, 32-byte-padded contiguous `zImage || dtb || zero_pad` buffer
/// owned in userspace RAM for `GLK2` `oc_kexec_jump.ko` `__copy_from_user` staging (#45).
#[derive(Debug)]
pub enum AlignedStagePayload {
    /// Zero-copy reuse of `kernel_bytes` when allocator address is already 4-byte aligned.
    Bytes(Vec<u8>),
    /// Fallback `Vec<u32>` guarantee when a tiny `Vec<u8>` happened not to be 4-byte aligned.
    Words(Vec<u32>),
}

impl AlignedStagePayload {
    pub fn as_ptr(&self) -> *const u8 {
        match self {
            Self::Bytes(v) => v.as_ptr(),
            Self::Words(v) => v.as_ptr().cast::<u8>(),
        }
    }

    pub fn byte_len(&self) -> usize {
        match self {
            Self::Bytes(v) => v.len(),
            Self::Words(v) => v.len() * 4,
        }
    }

    pub fn as_bytes(&self) -> &[u8] {
        match self {
            Self::Bytes(v) => v.as_slice(),
            Self::Words(v) => unsafe {
                std::slice::from_raw_parts(v.as_ptr().cast::<u8>(), v.len() * 4)
            },
        }
    }
}

/// Result of assembling a cached `GLK2` userspace payload (zero extra multi-MiB copy).
#[derive(Debug)]
pub struct PreparedCachedPayload {
    pub buffer: AlignedStagePayload,
    pub fnv1a: u32,
    pub in_place_boot: bool,
}

/// Assemble a single contiguous, 4-byte-aligned, 32-byte-padded `zImage || dtb || zero_pad`
/// userspace buffer in-place from SHA-256-verified `kernel_bytes` + `dtb_bytes`, computing
/// word-wise FNV-1a (4x unrolled) and detecting `/chosen/greenlight,inplace-zreladdr`.
pub fn prepare_cached_stage_payload(
    mut kernel_bytes: Vec<u8>,
    dtb_bytes: &[u8],
    plan: &StagedPayloadPlan,
) -> Result<PreparedCachedPayload, StageError> {
    if kernel_bytes.len() != plan.kernel_file_len
        || dtb_bytes.len() != plan.dtb_len
        || plan.kernel_staged_len < 48
        || plan.kernel_staged_len > kernel_bytes.len()
        || plan.kernel_staged_len.checked_add(dtb_bytes.len()) != Some(plan.payload_bytes)
        || plan.payload_bytes < MIN_STAGED_PAYLOAD_BYTES
        || plan.payload_bytes > MAX_STAGED_PAYLOAD_BYTES
        || align_up_32(plan.payload_bytes) != Some(plan.payload_aligned_bytes)
    {
        return Err(StageError::IntegrityMismatch(
            "cached stage payload plan does not match verified kernel/dtb buffers".to_string(),
        ));
    }
    if kernel_bytes[ARM_ZIMAGE_MAGIC_OFFSET..ARM_ZIMAGE_MAGIC_OFFSET + 4] != ARM_ZIMAGE_MAGIC_LE {
        return Err(StageError::InvalidZimageHeader(
            "verified kernel slice missing ARM zImage magic 0x016f2818 at offset 0x24".to_string(),
        ));
    }
    if dtb_bytes.len() < 4 || dtb_bytes[..4] != FDT_MAGIC {
        return Err(StageError::InvalidZimageHeader(
            "verified dtb slice missing FDT magic 0xd00dfeed".to_string(),
        ));
    }

    let in_place_boot = dtb_has_chosen_property(dtb_bytes, DTB_INPLACE_ZRELADDR_PROP);

    // Reuse `kernel_bytes` in-place (zero multi-MiB copy!): truncate any stale appended DTB,
    // reserve exact room for authoritative `dtb_bytes` + <=31 bytes zero padding.
    kernel_bytes.truncate(plan.kernel_staged_len);
    let extra = plan.payload_aligned_bytes - plan.kernel_staged_len;
    kernel_bytes
        .try_reserve_exact(extra)
        .map_err(|e| StageError::Io(format!("reserve {extra} bytes for cached staging: {e}")))?;
    kernel_bytes.extend_from_slice(dtb_bytes);
    kernel_bytes.resize(plan.payload_aligned_bytes, 0u8);

    let buffer = if (kernel_bytes.as_ptr() as usize).is_multiple_of(4) {
        AlignedStagePayload::Bytes(kernel_bytes)
    } else {
        let mut words = Vec::new();
        words
            .try_reserve_exact(plan.payload_aligned_bytes / 4)
            .map_err(|e| StageError::Io(format!("reserve aligned words buffer: {e}")))?;
        for chunk in kernel_bytes.as_chunks::<4>().0 {
            words.push(u32::from_le_bytes(*chunk));
        }
        AlignedStagePayload::Words(words)
    };

    // Fast 4x-unrolled word-wise FNV-1a over cached userspace RAM (matches oc_kexec_jump.c bit-for-bit).
    let raw = buffer.as_bytes();
    let mut hash = FNV1A_OFFSET_BASIS;
    let (word_chunks, rem) = raw.as_chunks::<4>();
    debug_assert!(rem.is_empty());
    let (quads, tail) = word_chunks.as_chunks::<4>();
    for q in quads {
        hash ^= u32::from_le_bytes(q[0]);
        hash = hash.wrapping_mul(FNV1A_PRIME);
        hash ^= u32::from_le_bytes(q[1]);
        hash = hash.wrapping_mul(FNV1A_PRIME);
        hash ^= u32::from_le_bytes(q[2]);
        hash = hash.wrapping_mul(FNV1A_PRIME);
        hash ^= u32::from_le_bytes(q[3]);
        hash = hash.wrapping_mul(FNV1A_PRIME);
    }
    for w in tail {
        hash ^= u32::from_le_bytes(*w);
        hash = hash.wrapping_mul(FNV1A_PRIME);
    }

    Ok(PreparedCachedPayload {
        buffer,
        fnv1a: hash,
        in_place_boot,
    })
}

/// Publish the 32-byte `GLK2` handoff descriptor at `0x37ff1000` (writing `GLK2_MAGIC` LAST
/// after a full memory barrier so partial writes can never appear valid).
pub fn write_glk2_handoff_header(
    region: &mut dyn StagingRegion,
    plan: &StagedPayloadPlan,
    fnv1a: u32,
    user_vaddr: u32,
    in_place_boot: bool,
    caller_pid: u32,
) -> Result<StagedSummary, StageError> {
    if region.len_words() < HDR_WORD_OFF + 8 {
        clear_handoff_header(region);
        return Err(StageError::RegionTooSmall {
            needed_words: HDR_WORD_OFF + 8,
            available_words: region.len_words(),
        });
    }
    if user_vaddr == 0
        || !user_vaddr.is_multiple_of(4)
        || u64::from(user_vaddr) >= USER_VADDR_LIMIT_32
        || (plan.payload_aligned_bytes as u64) > (USER_VADDR_LIMIT_32 - u64::from(user_vaddr))
    {
        clear_handoff_header(region);
        return Err(StageError::IntegrityMismatch(format!(
            "invalid GLK2 user_vaddr 0x{user_vaddr:08x} for {} bytes (must be 4B-aligned below 0x{USER_VADDR_LIMIT_32:08x})",
            plan.payload_aligned_bytes
        )));
    }

    let flags = if in_place_boot {
        GLKX_FLAG_INPLACE_BOOT
    } else {
        0u32
    };
    let hdr_words = [
        GLK2_MAGIC,
        plan.payload_bytes as u32,
        fnv1a,
        ZIMAGE_MAGIC,
        user_vaddr,
        flags,
        caller_pid,
    ];
    let chk = compute_glk2_header_check(hdr_words);

    clear_handoff_header(region);
    region.write_word(HDR_WORD_OFF + 1, hdr_words[1]);
    region.write_word(HDR_WORD_OFF + 2, hdr_words[2]);
    region.write_word(HDR_WORD_OFF + 3, hdr_words[3]);
    region.write_word(HDR_WORD_OFF + 4, hdr_words[4]);
    region.write_word(HDR_WORD_OFF + 5, hdr_words[5]);
    region.write_word(HDR_WORD_OFF + 6, hdr_words[6]);
    region.write_word(HDR_WORD_OFF + 7, chk);
    region.memory_barrier();
    region.write_word(HDR_WORD_OFF, GLK2_MAGIC);
    region.memory_barrier();

    Ok(StagedSummary {
        phys_addr: PHYS_STAGING,
        payload_bytes: plan.payload_bytes,
        payload_aligned_bytes: plan.payload_aligned_bytes,
        fnv1a,
        replaced_embedded_dtb: plan.replaced_embedded_dtb,
        cached_v2: true,
        in_place_boot,
    })
}

/// Inspect `kernel` and `dtb` open file descriptors (already opened with `openat(O_NOFOLLOW)`)
/// and compute the exact DDR3 staging plan without allocating payload buffers.
pub fn plan_staged_payload(
    kernel_file: &mut File,
    dtb_file: &mut File,
) -> Result<StagedPayloadPlan, StageError> {
    let kernel_len_u64 = kernel_file
        .metadata()
        .map_err(|e| StageError::Io(format!("fstat kernel: {e}")))?
        .len();
    let dtb_len_u64 = dtb_file
        .metadata()
        .map_err(|e| StageError::Io(format!("fstat dtb: {e}")))?
        .len();

    if kernel_len_u64 < 48 {
        return Err(StageError::InvalidZimageHeader(format!(
            "kernel too small ({kernel_len_u64} bytes; need >= 48 for ARM zImage header)"
        )));
    }
    if kernel_len_u64 > MAX_KERNEL_BYTES {
        return Err(StageError::InvalidSize {
            payload_bytes: kernel_len_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_KERNEL_BYTES as usize,
        });
    }
    if dtb_len_u64 < 4 {
        return Err(StageError::InvalidZimageHeader(format!(
            "dtb too small ({dtb_len_u64} bytes)"
        )));
    }
    if dtb_len_u64 > MAX_DTB_BYTES {
        return Err(StageError::InvalidSize {
            payload_bytes: dtb_len_u64,
            min: 4,
            max: MAX_DTB_BYTES as usize,
        });
    }

    dtb_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("seek dtb start: {e}")))?;
    let mut dtb_magic = [0u8; 4];
    dtb_file
        .read_exact(&mut dtb_magic)
        .map_err(|e| StageError::Io(format!("read dtb FDT magic: {e}")))?;
    if dtb_magic != FDT_MAGIC {
        return Err(StageError::InvalidZimageHeader(
            "dtb missing FDT magic 0xd00dfeed".to_string(),
        ));
    }

    kernel_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("seek kernel start: {e}")))?;
    let mut hdr = [0u8; 48];
    kernel_file
        .read_exact(&mut hdr)
        .map_err(|e| StageError::Io(format!("read kernel zImage header: {e}")))?;

    if hdr[ARM_ZIMAGE_MAGIC_OFFSET..ARM_ZIMAGE_MAGIC_OFFSET + 4] != ARM_ZIMAGE_MAGIC_LE {
        return Err(StageError::InvalidZimageHeader(
            "decoupled oc_kexec_jump.ko requires ARM zImage magic 0x016f2818 at offset 0x24"
                .to_string(),
        ));
    }

    // Standard ARM Linux zImage header:
    //   0x24: _magic_sig (0x016f2818)
    //   0x28: _start     (zImage link start, normally 0)
    //   0x2c: _end       (zImage link end; _end - _start == pure zImage byte length)
    let z_start = u32::from_le_bytes(hdr[0x28..0x2c].try_into().unwrap());
    let z_end = u32::from_le_bytes(hdr[0x2c..0x30].try_into().unwrap());
    let mut kernel_staged_u64 = kernel_len_u64;
    let mut replaced_embedded_dtb = false;

    if z_end > z_start {
        let zsz = u64::from(z_end - z_start);
        if zsz >= 48 && zsz < kernel_len_u64 && kernel_len_u64 - zsz >= 4 {
            kernel_file
                .seek(SeekFrom::Start(zsz))
                .map_err(|e| StageError::Io(format!("seek kernel zImage end: {e}")))?;
            let mut tail_magic = [0u8; 4];
            kernel_file
                .read_exact(&mut tail_magic)
                .map_err(|e| StageError::Io(format!("read appended DTB magic: {e}")))?;
            if tail_magic == FDT_MAGIC {
                // Kernel already has an appended DTB; splice manifest.dtb at exact `_end - _start`
                // so the SHA-256-verified `dtb` entry in `cmu-boot.toml` is always authoritative.
                kernel_staged_u64 = zsz;
                replaced_embedded_dtb = true;
            }
        }
    }

    kernel_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("rewind kernel: {e}")))?;
    dtb_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("rewind dtb: {e}")))?;

    let payload_bytes_u64 = kernel_staged_u64.saturating_add(dtb_len_u64);
    if payload_bytes_u64 < MIN_STAGED_PAYLOAD_BYTES as u64
        || payload_bytes_u64 > MAX_STAGED_PAYLOAD_BYTES as u64
    {
        return Err(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        });
    }

    let kernel_file_len = usize::try_from(kernel_len_u64).map_err(|_| StageError::InvalidSize {
        payload_bytes: kernel_len_u64,
        min: MIN_STAGED_PAYLOAD_BYTES,
        max: MAX_STAGED_PAYLOAD_BYTES,
    })?;
    let kernel_staged_len =
        usize::try_from(kernel_staged_u64).map_err(|_| StageError::InvalidSize {
            payload_bytes: kernel_staged_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;
    let dtb_len = usize::try_from(dtb_len_u64).map_err(|_| StageError::InvalidSize {
        payload_bytes: dtb_len_u64,
        min: MIN_STAGED_PAYLOAD_BYTES,
        max: MAX_STAGED_PAYLOAD_BYTES,
    })?;
    let payload_bytes = kernel_staged_len
        .checked_add(dtb_len)
        .ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;
    let payload_aligned_bytes =
        align_up_32(payload_bytes).ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;
    let map_bytes =
        required_map_bytes(payload_bytes).ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;

    Ok(StagedPayloadPlan {
        kernel_staged_len,
        kernel_file_len,
        replaced_embedded_dtb,
        dtb_len,
        payload_bytes,
        payload_aligned_bytes,
        map_bytes,
    })
}

/// Compute the exact DDR3 staging plan directly from in-memory `kernel` and `dtb` slices
/// (already opened via `openat(O_NOFOLLOW)` and SHA-256-verified in RAM).
pub fn plan_staged_payload_from_slices(
    kernel: &[u8],
    dtb: &[u8],
) -> Result<StagedPayloadPlan, StageError> {
    let kernel_len_u64 = kernel.len() as u64;
    let dtb_len_u64 = dtb.len() as u64;

    if kernel_len_u64 < 48 {
        return Err(StageError::InvalidZimageHeader(format!(
            "kernel too small ({kernel_len_u64} bytes; need >= 48 for ARM zImage header)"
        )));
    }
    if kernel_len_u64 > MAX_KERNEL_BYTES {
        return Err(StageError::InvalidSize {
            payload_bytes: kernel_len_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_KERNEL_BYTES as usize,
        });
    }
    if dtb_len_u64 < 4 {
        return Err(StageError::InvalidZimageHeader(format!(
            "dtb too small ({dtb_len_u64} bytes)"
        )));
    }
    if dtb_len_u64 > MAX_DTB_BYTES {
        return Err(StageError::InvalidSize {
            payload_bytes: dtb_len_u64,
            min: 4,
            max: MAX_DTB_BYTES as usize,
        });
    }
    if dtb[..4] != FDT_MAGIC {
        return Err(StageError::InvalidZimageHeader(
            "dtb missing FDT magic 0xd00dfeed".to_string(),
        ));
    }
    if kernel[ARM_ZIMAGE_MAGIC_OFFSET..ARM_ZIMAGE_MAGIC_OFFSET + 4] != ARM_ZIMAGE_MAGIC_LE {
        return Err(StageError::InvalidZimageHeader(
            "decoupled oc_kexec_jump.ko requires ARM zImage magic 0x016f2818 at offset 0x24"
                .to_string(),
        ));
    }

    let z_start = u32::from_le_bytes(kernel[0x28..0x2c].try_into().unwrap());
    let z_end = u32::from_le_bytes(kernel[0x2c..0x30].try_into().unwrap());
    let mut kernel_staged_len = kernel.len();
    let mut replaced_embedded_dtb = false;

    if z_end > z_start {
        let zsz = (z_end - z_start) as usize;
        if zsz >= 48 && zsz < kernel.len() && kernel.len() - zsz >= 4 && kernel[zsz..zsz + 4] == FDT_MAGIC {
            kernel_staged_len = zsz;
            replaced_embedded_dtb = true;
        }
    }

    finalize_staged_plan(kernel.len(), kernel_staged_len, replaced_embedded_dtb, dtb.len())
}

fn finalize_staged_plan(
    kernel_file_len: usize,
    kernel_staged_len: usize,
    replaced_embedded_dtb: bool,
    dtb_len: usize,
) -> Result<StagedPayloadPlan, StageError> {
    let payload_bytes_u64 = (kernel_staged_len as u64).saturating_add(dtb_len as u64);
    if payload_bytes_u64 < MIN_STAGED_PAYLOAD_BYTES as u64
        || payload_bytes_u64 > MAX_STAGED_PAYLOAD_BYTES as u64
    {
        return Err(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        });
    }

    let payload_bytes = kernel_staged_len
        .checked_add(dtb_len)
        .ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;
    let payload_aligned_bytes =
        align_up_32(payload_bytes).ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;
    let map_bytes =
        required_map_bytes(payload_bytes).ok_or(StageError::InvalidSize {
            payload_bytes: payload_bytes_u64,
            min: MIN_STAGED_PAYLOAD_BYTES,
            max: MAX_STAGED_PAYLOAD_BYTES,
        })?;

    Ok(StagedPayloadPlan {
        kernel_staged_len,
        kernel_file_len,
        replaced_embedded_dtb,
        dtb_len,
        payload_bytes,
        payload_aligned_bytes,
        map_bytes,
    })
}

/// Deterministic LE `u32` word generator for `kernel_staged || dtb || zero_pad` (zero allocations).
struct StagedWordCursor<'a> {
    kernel_staged: &'a [u8],
    dtb: &'a [u8],
    byte_off: usize,
    payload_bytes: usize,
    total_aligned_bytes: usize,
}

impl<'a> StagedWordCursor<'a> {
    fn new(kernel_staged: &'a [u8], dtb: &'a [u8], total_aligned_bytes: usize) -> Self {
        Self {
            kernel_staged,
            dtb,
            byte_off: 0,
            payload_bytes: kernel_staged.len() + dtb.len(),
            total_aligned_bytes,
        }
    }

    #[inline]
    fn byte_at(&self, off: usize) -> u8 {
        if off < self.kernel_staged.len() {
            self.kernel_staged[off]
        } else if off < self.payload_bytes {
            self.dtb[off - self.kernel_staged.len()]
        } else {
            0
        }
    }

    /// Fill up to `dst.len()` LE `u32` words from the virtual `kernel_staged || dtb || 0` stream.
    fn fill_words(&mut self, dst: &mut [u32]) -> usize {
        let mut produced = 0usize;
        while produced < dst.len() && self.byte_off < self.total_aligned_bytes {
            let klen = self.kernel_staged.len();
            if self.byte_off + 4 <= klen {
                // Fast bulk slice inside `kernel_staged`
                let avail_words = (klen - self.byte_off) / 4;
                let take = avail_words.min(dst.len() - produced);
                let slice = &self.kernel_staged[self.byte_off..self.byte_off + take * 4];
                for (slot, chunk) in dst[produced..produced + take]
                    .iter_mut()
                    .zip(slice.as_chunks::<4>().0)
                {
                    *slot = u32::from_le_bytes(*chunk);
                }
                self.byte_off += take * 4;
                produced += take;
            } else if self.byte_off >= klen && self.byte_off + 4 <= self.payload_bytes {
                // Fast bulk slice inside `dtb`
                let dtb_off = self.byte_off - klen;
                let avail_words = (self.payload_bytes - self.byte_off) / 4;
                let take = avail_words.min(dst.len() - produced);
                let slice = &self.dtb[dtb_off..dtb_off + take * 4];
                for (slot, chunk) in dst[produced..produced + take]
                    .iter_mut()
                    .zip(slice.as_chunks::<4>().0)
                {
                    *slot = u32::from_le_bytes(*chunk);
                }
                self.byte_off += take * 4;
                produced += take;
            } else if self.byte_off >= self.payload_bytes {
                // Trailing 32-byte alignment zero-padding
                let avail_words = (self.total_aligned_bytes - self.byte_off) / 4;
                let take = avail_words.min(dst.len() - produced);
                dst[produced..produced + take].fill(0);
                self.byte_off += take * 4;
                produced += take;
            } else {
                // Boundary word straddling `kernel_staged -> dtb` or `payload -> zero_pad`
                let off = self.byte_off;
                let b = [
                    self.byte_at(off),
                    self.byte_at(off + 1),
                    self.byte_at(off + 2),
                    self.byte_at(off + 3),
                ];
                dst[produced] = u32::from_le_bytes(b);
                self.byte_off += 4;
                produced += 1;
            }
        }
        produced
    }
}

/// Stage SHA-256-verified in-memory `kernel` and `dtb` slices into `region` using bulk
/// burst transfers (`write_words`/`read_words`), verifying FNV-1a + ARM `zImage` magic +
/// bit-for-bit DDR3 readback equivalence against the verified RAM buffers before publishing
/// the `"GLKX"` header at `0x37ff1000`.
///
/// Precondition: caller has already verified `SHA-256(kernel)` and `SHA-256(dtb)` against
/// `cmu-boot.toml`. Bit-exact readback equality against those verified RAM buffers guarantees
/// `SHA-256(DDR3)` equals the manifest digest with zero redundant SD reads or extra SHA-256 passes.
///
/// Guarantees `hdr[0]` is zeroed on entry and on ANY error path.
pub fn stage_verified_slices_into_region(
    kernel: &[u8],
    dtb: &[u8],
    plan: &StagedPayloadPlan,
    region: &mut dyn StagingRegion,
) -> Result<StagedSummary, StageError> {
    if kernel.len() != plan.kernel_file_len
        || dtb.len() != plan.dtb_len
        || plan.kernel_staged_len < 48
        || plan.kernel_staged_len > kernel.len()
        || plan.kernel_staged_len.checked_add(dtb.len()) != Some(plan.payload_bytes)
        || plan.payload_bytes < MIN_STAGED_PAYLOAD_BYTES
        || plan.payload_bytes > MAX_STAGED_PAYLOAD_BYTES
        || align_up_32(plan.payload_bytes) != Some(plan.payload_aligned_bytes)
    {
        clear_handoff_header(region);
        return Err(StageError::IntegrityMismatch(
            "staged payload plan does not match verified kernel/dtb buffers".to_string(),
        ));
    }
    if kernel[ARM_ZIMAGE_MAGIC_OFFSET..ARM_ZIMAGE_MAGIC_OFFSET + 4] != ARM_ZIMAGE_MAGIC_LE {
        clear_handoff_header(region);
        return Err(StageError::InvalidZimageHeader(
            "verified kernel slice missing ARM zImage magic 0x016f2818 at offset 0x24".to_string(),
        ));
    }
    if dtb.len() < 4 || dtb[..4] != FDT_MAGIC {
        clear_handoff_header(region);
        return Err(StageError::InvalidZimageHeader(
            "verified dtb slice missing FDT magic 0xd00dfeed".to_string(),
        ));
    }

    let pay_words = plan.payload_aligned_bytes / 4;
    let needed_words = STAGING_WORD_OFF + pay_words;
    if region.len_words() < needed_words {
        clear_handoff_header(region);
        return Err(StageError::RegionTooSmall {
            needed_words,
            available_words: region.len_words(),
        });
    }

    // 1. Invalidate handoff header BEFORE touching staging words.
    clear_handoff_header(region);

    let res = stage_slices_inner(&kernel[..plan.kernel_staged_len], dtb, plan, region);
    if res.is_err() {
        clear_handoff_header(region);
    }
    res
}

fn stage_slices_inner(
    kernel_staged: &[u8],
    dtb: &[u8],
    plan: &StagedPayloadPlan,
    region: &mut dyn StagingRegion,
) -> Result<StagedSummary, StageError> {
    let pay_words = plan.payload_aligned_bytes / 4;
    let mut tx_chunk = vec![0u32; BULK_WORDS_LEN.min(pay_words.max(1))];
    let mut rx_chunk = vec![0u32; tx_chunk.len()];

    // 1. Bulk-write staged payload into DDR3 while computing word-wise FNV-1a.
    let mut fnv_write = Fnv1a32Words::new();
    let mut tx_cursor = StagedWordCursor::new(kernel_staged, dtb, plan.payload_aligned_bytes);
    let mut word_off = 0usize;
    while word_off < pay_words {
        let n = tx_cursor.fill_words(&mut tx_chunk);
        debug_assert!(n > 0);
        for &w in &tx_chunk[..n] {
            fnv_write.update_word(w);
        }
        region.write_words(STAGING_WORD_OFF + word_off, &tx_chunk[..n]);
        word_off += n;
    }
    let fnv_write = fnv_write.finalize();

    region.memory_barrier();

    // 2. Full DDR3 bulk readback: ARM zImage magic + FNV-1a + bit-exact compare vs RAM!
    let rb_zmagic = region.read_word(STAGING_WORD_OFF + ZIMAGE_MAGIC_WORD_IDX);
    if rb_zmagic != ZIMAGE_MAGIC {
        return Err(StageError::InvalidZimageHeader(format!(
            "DDR3 readback zImage magic mismatch: got 0x{rb_zmagic:08x}, expected 0x{ZIMAGE_MAGIC:08x}"
        )));
    }

    let mut fnv_rb = Fnv1a32Words::new();
    let mut exp_cursor = StagedWordCursor::new(kernel_staged, dtb, plan.payload_aligned_bytes);
    let mut first_mismatch_word: Option<usize> = None;
    let mut rb_off = 0usize;
    while rb_off < pay_words {
        let n = exp_cursor.fill_words(&mut tx_chunk);
        debug_assert!(n > 0);
        let rx_slice = &mut rx_chunk[..n];
        region.read_words(STAGING_WORD_OFF + rb_off, rx_slice);
        for &w in rx_slice.iter() {
            fnv_rb.update_word(w);
        }
        if first_mismatch_word.is_none() && rx_slice != &tx_chunk[..n] {
            for (idx, (&got, &exp)) in rx_slice.iter().zip(tx_chunk[..n].iter()).enumerate() {
                if got != exp {
                    first_mismatch_word = Some(rb_off + idx);
                    break;
                }
            }
        }
        rb_off += n;
    }

    let fnv_rb_final = fnv_rb.finalize();
    if fnv_rb_final != fnv_write {
        return Err(StageError::ReadbackMismatch {
            expected_fnv1a: fnv_write,
            actual_fnv1a: fnv_rb_final,
        });
    }
    if let Some(bad_word) = first_mismatch_word {
        return Err(StageError::IntegrityMismatch(format!(
            "DDR3 readback bit mismatch at payload word {bad_word} (caught by bit-exact compare)"
        )));
    }

    // 3. Publish handoff header at 0x37ff1000 (GLKX_MAGIC MUST be written LAST after barrier!).
    region.write_word(HDR_WORD_OFF + 1, plan.payload_bytes as u32);
    region.write_word(HDR_WORD_OFF + 2, fnv_write);
    region.write_word(HDR_WORD_OFF + 3, ZIMAGE_MAGIC);
    region.memory_barrier();
    region.write_word(HDR_WORD_OFF, GLKX_MAGIC);
    region.memory_barrier();

    Ok(StagedSummary {
        phys_addr: PHYS_STAGING,
        payload_bytes: plan.payload_bytes,
        payload_aligned_bytes: plan.payload_aligned_bytes,
        fnv1a: fnv_write,
        replaced_embedded_dtb: plan.replaced_embedded_dtb,
        cached_v2: false,
        in_place_boot: false,
    })
}

/// Incremental LE `u32` word packer that writes streamed bytes in bulk chunks into `region[STAGING_WORD_OFF..]`.
struct RegionWordWriter<'a> {
    region: &'a mut dyn StagingRegion,
    word_idx: usize,
    pending: [u8; 4],
    pending_len: usize,
    batch: Vec<u32>,
    fnv: Fnv1a32Words,
    bytes_written: usize,
}

impl<'a> RegionWordWriter<'a> {
    fn new(region: &'a mut dyn StagingRegion) -> Self {
        Self {
            region,
            word_idx: 0,
            pending: [0u8; 4],
            pending_len: 0,
            batch: Vec::with_capacity(BULK_WORDS_LEN),
            fnv: Fnv1a32Words::new(),
            bytes_written: 0,
        }
    }

    fn flush_batch(&mut self) {
        if !self.batch.is_empty() {
            let n = self.batch.len();
            self.region
                .write_words(STAGING_WORD_OFF + self.word_idx, &self.batch);
            self.word_idx += n;
            self.batch.clear();
        }
    }

    fn write_bytes(&mut self, mut data: &[u8]) {
        self.bytes_written += data.len();
        if self.pending_len > 0 {
            let need = 4 - self.pending_len;
            let take = need.min(data.len());
            self.pending[self.pending_len..self.pending_len + take].copy_from_slice(&data[..take]);
            self.pending_len += take;
            data = &data[take..];
            if self.pending_len == 4 {
                let w = u32::from_le_bytes(self.pending);
                self.emit_word(w);
                self.pending_len = 0;
            }
        }
        let (chunks, rem) = data.as_chunks::<4>();
        for chunk in chunks {
            self.emit_word(u32::from_le_bytes(*chunk));
        }
        if !rem.is_empty() {
            self.pending[..rem.len()].copy_from_slice(rem);
            self.pending_len = rem.len();
        }
    }

    fn finish_padded(mut self, pay_aligned_bytes: usize) -> (u32, usize) {
        if self.pending_len > 0 {
            for b in &mut self.pending[self.pending_len..] {
                *b = 0;
            }
            let w = u32::from_le_bytes(self.pending);
            self.emit_word(w);
            self.pending_len = 0;
        }
        let total_words = pay_aligned_bytes / 4;
        while self.word_idx + self.batch.len() < total_words {
            self.emit_word(0);
        }
        self.flush_batch();
        (self.fnv.finalize(), self.bytes_written)
    }

    #[inline]
    fn emit_word(&mut self, w: u32) {
        self.fnv.update_word(w);
        self.batch.push(w);
        if self.batch.len() == BULK_WORDS_LEN {
            self.flush_batch();
        }
    }
}

/// Stream verified `kernel || dtb` into `region`, perform full DDR3 readback verification
/// (FNV-1a + ARM `zImage` magic + SHA-256), and commit the `"GLKX"` header at `0x37ff1000`.
///
/// Guarantees `hdr[0]` is zeroed on entry and on ANY error path.
pub fn stage_verified_files_into_region(
    kernel_file: &mut File,
    expected_kernel_sha256: Digest,
    dtb_file: &mut File,
    expected_dtb_sha256: Digest,
    plan: &StagedPayloadPlan,
    region: &mut dyn StagingRegion,
) -> Result<StagedSummary, StageError> {
    let pay_words = plan.payload_aligned_bytes / 4;
    let needed_words = STAGING_WORD_OFF + pay_words;
    if region.len_words() < needed_words {
        clear_handoff_header(region);
        return Err(StageError::RegionTooSmall {
            needed_words,
            available_words: region.len_words(),
        });
    }

    // 1. Invalidate handoff header BEFORE touching staging words.
    clear_handoff_header(region);

    let res = stage_inner(
        kernel_file,
        expected_kernel_sha256,
        dtb_file,
        expected_dtb_sha256,
        plan,
        region,
    );
    if res.is_err() {
        clear_handoff_header(region);
    }
    res
}

fn stage_inner(
    kernel_file: &mut File,
    expected_kernel_sha256: Digest,
    dtb_file: &mut File,
    expected_dtb_sha256: Digest,
    plan: &StagedPayloadPlan,
    region: &mut dyn StagingRegion,
) -> Result<StagedSummary, StageError> {
    kernel_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("rewind kernel: {e}")))?;
    dtb_file
        .seek(SeekFrom::Start(0))
        .map_err(|e| StageError::Io(format!("rewind dtb: {e}")))?;

    let mut buf = vec![0u8; STREAM_BUF_LEN];
    let mut sha_kernel = Sha256::new();
    let mut sha_kernel_staged = Sha256::new();
    let mut sha_dtb = Sha256::new();

    let (fnv_write, written_payload_bytes) = {
        let mut writer = RegionWordWriter::new(region);

        // Stream full kernel file: hash ALL bytes, stage bytes 0..plan.kernel_staged_len.
        let mut kernel_read = 0usize;
        let max_kernel_read = plan.kernel_file_len.saturating_add(1);
        loop {
            let n = kernel_file
                .read(&mut buf)
                .map_err(|e| StageError::Io(format!("read kernel during staging: {e}")))?;
            if n == 0 {
                break;
            }
            let next_total = kernel_read.saturating_add(n);
            if next_total > max_kernel_read {
                return Err(StageError::IntegrityMismatch(
                    "kernel file grew during staging (TOCTOU)".to_string(),
                ));
            }
            sha_kernel.update(&buf[..n]);
            if kernel_read < plan.kernel_staged_len {
                let take = (plan.kernel_staged_len - kernel_read).min(n);
                if plan.replaced_embedded_dtb {
                    sha_kernel_staged.update(&buf[..take]);
                }
                writer.write_bytes(&buf[..take]);
            }
            kernel_read = next_total;
        }
        if kernel_read != plan.kernel_file_len {
            return Err(StageError::IntegrityMismatch(format!(
                "kernel size changed during staging: expected {}, read {kernel_read}",
                plan.kernel_file_len
            )));
        }
        let actual_kernel_sha = sha_kernel.finalize();
        if !actual_kernel_sha.ct_eq(&expected_kernel_sha256) {
            return Err(StageError::IntegrityMismatch(format!(
                "kernel SHA-256 mismatch during staging: expected {expected_kernel_sha256}, got {actual_kernel_sha}"
            )));
        }

        // Stream full DTB file directly after kernel_staged_len.
        let mut dtb_read = 0usize;
        let max_dtb_read = plan.dtb_len.saturating_add(1);
        loop {
            let n = dtb_file
                .read(&mut buf)
                .map_err(|e| StageError::Io(format!("read dtb during staging: {e}")))?;
            if n == 0 {
                break;
            }
            let next_total = dtb_read.saturating_add(n);
            if next_total > max_dtb_read {
                return Err(StageError::IntegrityMismatch(
                    "dtb file grew during staging (TOCTOU)".to_string(),
                ));
            }
            sha_dtb.update(&buf[..n]);
            writer.write_bytes(&buf[..n]);
            dtb_read = next_total;
        }
        if dtb_read != plan.dtb_len {
            return Err(StageError::IntegrityMismatch(format!(
                "dtb size changed during staging: expected {}, read {dtb_read}",
                plan.dtb_len
            )));
        }
        let actual_dtb_sha = sha_dtb.finalize();
        if !actual_dtb_sha.ct_eq(&expected_dtb_sha256) {
            return Err(StageError::IntegrityMismatch(format!(
                "dtb SHA-256 mismatch during staging: expected {expected_dtb_sha256}, got {actual_dtb_sha}"
            )));
        }

        writer.finish_padded(plan.payload_aligned_bytes)
    };

    if written_payload_bytes != plan.payload_bytes {
        return Err(StageError::IntegrityMismatch(format!(
            "staged byte count mismatch: expected {}, wrote {written_payload_bytes}",
            plan.payload_bytes
        )));
    }

    region.memory_barrier();

    // 2. Full DDR3 readback verification: ARM zImage magic + FNV-1a + SHA-256 straight from DDR3!
    let rb_zmagic = region.read_word(STAGING_WORD_OFF + ZIMAGE_MAGIC_WORD_IDX);
    if rb_zmagic != ZIMAGE_MAGIC {
        return Err(StageError::InvalidZimageHeader(format!(
            "DDR3 readback zImage magic mismatch: got 0x{rb_zmagic:08x}, expected 0x{ZIMAGE_MAGIC:08x}"
        )));
    }

    let pay_words = plan.payload_aligned_bytes / 4;
    let mut fnv_rb = Fnv1a32Words::new();
    let mut sha_rb_kernel = Sha256::new();
    let mut sha_rb_dtb = Sha256::new();
    let mut rb_words = vec![0u32; BULK_WORDS_LEN.min(pay_words.max(1))];
    let mut k_chunk = [0u8; 4096];
    let mut k_chunk_len = 0usize;
    let mut d_chunk = [0u8; 4096];
    let mut d_chunk_len = 0usize;

    let mut word_base = 0usize;
    while word_base < pay_words {
        let take = (pay_words - word_base).min(rb_words.len());
        region.read_words(STAGING_WORD_OFF + word_base, &mut rb_words[..take]);
        for (rel, &w) in rb_words[..take].iter().enumerate() {
            let i = word_base + rel;
            fnv_rb.update_word(w);

            let bytes = w.to_le_bytes();
            let base_off = i * 4;
            if base_off + 4 <= plan.kernel_staged_len {
                k_chunk[k_chunk_len..k_chunk_len + 4].copy_from_slice(&bytes);
                k_chunk_len += 4;
                if k_chunk_len == k_chunk.len() {
                    sha_rb_kernel.update(&k_chunk);
                    k_chunk_len = 0;
                }
            } else if base_off >= plan.kernel_staged_len && base_off + 4 <= plan.payload_bytes {
                d_chunk[d_chunk_len..d_chunk_len + 4].copy_from_slice(&bytes);
                d_chunk_len += 4;
                if d_chunk_len == d_chunk.len() {
                    sha_rb_dtb.update(&d_chunk);
                    d_chunk_len = 0;
                }
            } else if base_off >= plan.payload_bytes {
                if w != 0 {
                    return Err(StageError::ReadbackMismatch {
                        expected_fnv1a: fnv_write,
                        actual_fnv1a: fnv_rb.finalize(),
                    });
                }
            } else {
                // Boundary word crossing `kernel_staged_len` or `payload_bytes`.
                if k_chunk_len > 0 {
                    sha_rb_kernel.update(&k_chunk[..k_chunk_len]);
                    k_chunk_len = 0;
                }
                if d_chunk_len > 0 {
                    sha_rb_dtb.update(&d_chunk[..d_chunk_len]);
                    d_chunk_len = 0;
                }
                for (j, &b) in bytes.iter().enumerate() {
                    let off = base_off + j;
                    if off < plan.kernel_staged_len {
                        sha_rb_kernel.update(&[b]);
                    } else if off < plan.payload_bytes {
                        sha_rb_dtb.update(&[b]);
                    } else if b != 0 {
                        return Err(StageError::ReadbackMismatch {
                            expected_fnv1a: fnv_write,
                            actual_fnv1a: fnv_rb.finalize(),
                        });
                    }
                }
            }
        }
        word_base += take;
    }
    if k_chunk_len > 0 {
        sha_rb_kernel.update(&k_chunk[..k_chunk_len]);
    }
    if d_chunk_len > 0 {
        sha_rb_dtb.update(&d_chunk[..d_chunk_len]);
    }

    let fnv_rb_final = fnv_rb.finalize();
    if fnv_rb_final != fnv_write {
        return Err(StageError::ReadbackMismatch {
            expected_fnv1a: fnv_write,
            actual_fnv1a: fnv_rb_final,
        });
    }

    let rb_dtb_sha = sha_rb_dtb.finalize();
    if !rb_dtb_sha.ct_eq(&expected_dtb_sha256) {
        return Err(StageError::IntegrityMismatch(format!(
            "DDR3 readback dtb SHA-256 mismatch: expected {expected_dtb_sha256}, got {rb_dtb_sha}"
        )));
    }
    let expected_staged_kernel_sha = if plan.replaced_embedded_dtb {
        sha_kernel_staged.finalize()
    } else {
        expected_kernel_sha256
    };
    let rb_kernel_sha = sha_rb_kernel.finalize();
    if !rb_kernel_sha.ct_eq(&expected_staged_kernel_sha) {
        return Err(StageError::IntegrityMismatch(format!(
            "DDR3 readback kernel SHA-256 mismatch: expected {expected_staged_kernel_sha}, got {rb_kernel_sha}"
        )));
    }

    // 3. Publish handoff header at 0x37ff1000 (GLKX_MAGIC MUST be written LAST after barrier!).
    region.write_word(HDR_WORD_OFF + 1, plan.payload_bytes as u32);
    region.write_word(HDR_WORD_OFF + 2, fnv_write);
    region.write_word(HDR_WORD_OFF + 3, ZIMAGE_MAGIC);
    region.memory_barrier();
    region.write_word(HDR_WORD_OFF, GLKX_MAGIC);
    region.memory_barrier();

    Ok(StagedSummary {
        phys_addr: PHYS_STAGING,
        payload_bytes: plan.payload_bytes,
        payload_aligned_bytes: plan.payload_aligned_bytes,
        fnv1a: fnv_write,
        replaced_embedded_dtb: plan.replaced_embedded_dtb,
        cached_v2: false,
        in_place_boot: false,
    })
}

/// Convenience helper for opening `kernel` and `dtb` via `openat(O_NOFOLLOW)` and staging into `region`.
pub fn stage_boot_dir_into_region(
    boot_dir: &Path,
    kernel_rel: &SafeRelPath,
    expected_kernel_sha256: Digest,
    dtb_rel: &SafeRelPath,
    expected_dtb_sha256: Digest,
    region: &mut dyn StagingRegion,
) -> Result<StagedSummary, StageError> {
    let (mut kernel_file, _) = open_contained_file(boot_dir, PayloadKind::Kernel, kernel_rel)
        .map_err(|e| StageError::Io(e.to_string()))?;
    let (mut dtb_file, _) = open_contained_file(boot_dir, PayloadKind::Dtb, dtb_rel)
        .map_err(|e| StageError::Io(e.to_string()))?;
    let plan = plan_staged_payload(&mut kernel_file, &mut dtb_file)?;
    stage_verified_files_into_region(
        &mut kernel_file,
        expected_kernel_sha256,
        &mut dtb_file,
        expected_dtb_sha256,
        &plan,
        region,
    )
}

/// Strictly walk a Devicetree Blob (FDT v16/v17) and return `true` iff boolean/value property
/// `prop_name` exists directly under `/chosen` (e.g. `greenlight,inplace-zreladdr`).
///
/// Pure Rust, zero external crates, strictly bounds-checked against malformed/truncated DTBs.
pub fn dtb_has_chosen_property(dtb: &[u8], prop_name: &str) -> bool {
    const FDT_HEADER_LEN: usize = 40;
    const FDT_BEGIN_NODE: u32 = 1;
    const FDT_END_NODE: u32 = 2;
    const FDT_PROP: u32 = 3;
    const FDT_NOP: u32 = 4;
    const FDT_END: u32 = 9;

    if dtb.len() < FDT_HEADER_LEN || dtb[0..4] != FDT_MAGIC {
        return false;
    }
    let rd_be32 = |off: usize| -> Option<u32> {
        let bytes: [u8; 4] = dtb.get(off..off + 4)?.try_into().ok()?;
        Some(u32::from_be_bytes(bytes))
    };

    let Some(totalsize) = rd_be32(4).map(|v| v as usize) else {
        return false;
    };
    let Some(off_struct) = rd_be32(8).map(|v| v as usize) else {
        return false;
    };
    let Some(off_strings) = rd_be32(12).map(|v| v as usize) else {
        return false;
    };
    let Some(version) = rd_be32(20) else {
        return false;
    };
    let Some(size_strings) = rd_be32(32).map(|v| v as usize) else {
        return false;
    };
    let Some(size_struct) = rd_be32(36).map(|v| v as usize) else {
        return false;
    };

    if version < 16 || totalsize > dtb.len() || totalsize < FDT_HEADER_LEN {
        return false;
    }
    let Some(struct_end) = off_struct.checked_add(size_struct) else {
        return false;
    };
    let Some(strings_end) = off_strings.checked_add(size_strings) else {
        return false;
    };
    if struct_end > totalsize || strings_end > totalsize || !off_struct.is_multiple_of(4) {
        return false;
    }
    let strings = &dtb[off_strings..strings_end];

    let mut pos = off_struct;
    let mut depth = 0usize;
    let mut in_chosen = false;

    while pos + 4 <= struct_end {
        let Some(token) = rd_be32(pos) else {
            return false;
        };
        pos += 4;
        match token {
            FDT_BEGIN_NODE => {
                let Some(rel_nul) = dtb[pos..struct_end].iter().position(|&b| b == 0) else {
                    return false;
                };
                let name = std::str::from_utf8(&dtb[pos..pos + rel_nul]).unwrap_or("");
                let name_padded = (rel_nul + 1 + 3) & !3;
                pos = match pos.checked_add(name_padded) {
                    Some(next) if next <= struct_end => next,
                    _ => return false,
                };
                depth += 1;
                if depth == 2 && name == "chosen" {
                    in_chosen = true;
                }
            }
            FDT_END_NODE => {
                if depth == 0 {
                    return false;
                }
                if depth == 2 {
                    in_chosen = false;
                }
                depth -= 1;
            }
            FDT_PROP => {
                let Some(prop_len) = rd_be32(pos).map(|v| v as usize) else {
                    return false;
                };
                let Some(nameoff) = rd_be32(pos + 4).map(|v| v as usize) else {
                    return false;
                };
                pos += 8;
                let padded_len = match prop_len.checked_add(3) {
                    Some(v) => v & !3,
                    None => return false,
                };
                if pos.checked_add(padded_len).is_none_or(|e| e > struct_end) {
                    return false;
                }
                if in_chosen
                    && depth == 2
                    && nameoff < strings.len()
                    && let Some(nul) = strings[nameoff..].iter().position(|&b| b == 0)
                    && let Ok(found) = std::str::from_utf8(&strings[nameoff..nameoff + nul])
                    && found == prop_name
                {
                    return true;
                }
                pos += padded_len;
            }
            FDT_NOP => {}
            FDT_END => break,
            _ => return false,
        }
    }
    false
}
