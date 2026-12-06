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

/// Handoff header magic `"GLKX"` (`0x474c4b58` little-endian `u32`).
pub const GLKX_MAGIC: u32 = 0x474c_4b58;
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
}

/// Immediately invalidate `hdr[0]` (`GLKX_MAGIC = 0`) and scrub `hdr[1..4]` with barriers.
pub fn clear_handoff_header(region: &mut dyn StagingRegion) {
    if region.len_words() > HDR_WORD_OFF {
        region.memory_barrier();
        region.write_word(HDR_WORD_OFF, 0);
        region.memory_barrier();
        if region.len_words() >= HDR_WORD_OFF + 4 {
            region.write_word(HDR_WORD_OFF + 1, 0);
            region.write_word(HDR_WORD_OFF + 2, 0);
            region.write_word(HDR_WORD_OFF + 3, 0);
            region.memory_barrier();
        }
    }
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

/// Incremental LE `u32` word packer that writes streamed bytes directly into `region[STAGING_WORD_OFF..]`.
struct RegionWordWriter<'a> {
    region: &'a mut dyn StagingRegion,
    word_idx: usize,
    pending: [u8; 4],
    pending_len: usize,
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
            fnv: Fnv1a32Words::new(),
            bytes_written: 0,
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
        while self.word_idx < total_words {
            self.emit_word(0);
        }
        (self.fnv.finalize(), self.bytes_written)
    }

    #[inline]
    fn emit_word(&mut self, w: u32) {
        self.region.write_word(STAGING_WORD_OFF + self.word_idx, w);
        self.fnv.update_word(w);
        self.word_idx += 1;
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
    let mut k_chunk = [0u8; 4096];
    let mut k_chunk_len = 0usize;
    let mut d_chunk = [0u8; 4096];
    let mut d_chunk_len = 0usize;

    for i in 0..pay_words {
        let w = region.read_word(STAGING_WORD_OFF + i);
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
