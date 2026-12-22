//! Pure-Rust, zero-external-dependency cryptographic primitives for signed OTA
//! verification (with minimal `unsafe` confined solely to volatile secret zeroization):
//! - FIPS 180-4 SHA-256 (streaming file verification & manifest hashing)
//! - FIPS 180-4 SHA-512 (RFC 8032 Ed25519 digest engine)
//! - RFC 8032 Ed25519 strict canonical signature verification & signing
//!
//! Verified against official NIST FIPS 180-4 and RFC 8032 §7.1 test vectors
//! (and cross-checked against OpenSSL `ED25519` keys).

use std::fmt;
use std::io::{self, Read};
use std::sync::atomic::{Ordering, compiler_fence};

const STREAM_BUF_LEN: usize = 64 * 1024;

/// Overwrite a sensitive byte slice with zeros using volatile writes + a `SeqCst`
/// compiler fence so the optimizer cannot elide secret scrubbing.
pub fn zeroize_bytes(buf: &mut [u8]) {
    for b in buf.iter_mut() {
        // SAFETY: `b` is a valid, uniquely borrowed `&mut u8` inside `buf`.
        unsafe {
            std::ptr::write_volatile(b, 0);
        }
    }
    compiler_fence(Ordering::SeqCst);
}

/// Overwrite a sensitive `String`'s backing bytes with zeros before clearing it.
pub fn zeroize_string(s: &mut String) {
    // SAFETY: writing ASCII NUL (`0x00`) bytes preserves valid UTF-8 before `clear()`.
    unsafe {
        zeroize_bytes(s.as_bytes_mut());
    }
    s.clear();
}

// ── Hex & Digest Types ───────────────────────────────────────────────────────

#[derive(Copy, Clone, PartialEq, Eq, Hash)]
pub struct Sha256Digest(pub [u8; 32]);

impl Sha256Digest {
    pub fn from_hex(s: &str) -> Result<Self, CryptoError> {
        Ok(Self(decode_hex_array::<32>(s)?))
    }

    pub fn to_hex(&self) -> String {
        encode_hex(&self.0)
    }

    pub fn ct_eq(&self, other: &Self) -> bool {
        ct_eq_bytes(&self.0, &other.0)
    }

    pub fn as_bytes(&self) -> &[u8; 32] {
        &self.0
    }
}

impl fmt::Display for Sha256Digest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_hex())
    }
}

impl fmt::Debug for Sha256Digest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Sha256Digest({})", self.to_hex())
    }
}

#[derive(Copy, Clone, PartialEq, Eq, Hash)]
pub struct Ed25519PublicKey(pub [u8; 32]);

impl Ed25519PublicKey {
    pub fn from_hex(s: &str) -> Result<Self, CryptoError> {
        Ok(Self(decode_hex_array::<32>(s)?))
    }

    pub fn to_hex(&self) -> String {
        encode_hex(&self.0)
    }

    pub fn verify(&self, message: &[u8], sig: &Ed25519Signature) -> Result<(), CryptoError> {
        ed25519_verify(&self.0, message, &sig.0)
    }
}

impl fmt::Display for Ed25519PublicKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_hex())
    }
}

impl fmt::Debug for Ed25519PublicKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Ed25519PublicKey({})", self.to_hex())
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub struct Ed25519Signature(pub [u8; 64]);

impl Ed25519Signature {
    pub fn from_hex(s: &str) -> Result<Self, CryptoError> {
        Ok(Self(decode_hex_array::<64>(s)?))
    }

    pub fn to_hex(&self) -> String {
        encode_hex(&self.0)
    }
}

impl fmt::Debug for Ed25519Signature {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Ed25519Signature({})", self.to_hex())
    }
}

/// Ed25519 signing seed (32-byte private key seed per RFC 8032 §5.1.5).
///
/// The secret seed is zeroized on drop and redacted in [`fmt::Debug`].
#[derive(Clone)]
pub struct Ed25519SigningKey {
    seed: [u8; 32],
    public: Ed25519PublicKey,
}

impl Drop for Ed25519SigningKey {
    fn drop(&mut self) {
        zeroize_bytes(&mut self.seed);
    }
}

impl fmt::Debug for Ed25519SigningKey {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ed25519SigningKey")
            .field("seed", &"<redacted>")
            .field("public", &self.public)
            .finish()
    }
}

impl Ed25519SigningKey {
    pub fn from_seed(seed: [u8; 32]) -> Self {
        let public = Ed25519PublicKey(ed25519_public_from_seed(&seed));
        Self { seed, public }
    }

    pub fn from_seed_hex(s: &str) -> Result<Self, CryptoError> {
        let seed = decode_hex_array::<32>(s)?;
        Ok(Self::from_seed(seed))
    }

    pub fn public_key(&self) -> Ed25519PublicKey {
        self.public
    }

    pub fn sign(&self, message: &[u8]) -> Ed25519Signature {
        Ed25519Signature(ed25519_sign(&self.seed, &self.public.0, message))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CryptoError {
    InvalidHex(String),
    InvalidPublicKey,
    InvalidSignatureEncoding,
    NonCanonicalScalar,
    SignatureMismatch,
}

impl fmt::Display for CryptoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidHex(s) => write!(f, "invalid hex encoding: {s}"),
            Self::InvalidPublicKey => write!(f, "invalid or non-canonical Ed25519 public key"),
            Self::InvalidSignatureEncoding => {
                write!(f, "invalid or non-canonical Ed25519 signature point")
            }
            Self::NonCanonicalScalar => write!(f, "non-canonical Ed25519 scalar S >= L"),
            Self::SignatureMismatch => write!(f, "Ed25519 signature verification failed"),
        }
    }
}

impl std::error::Error for CryptoError {}

pub fn encode_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

pub fn decode_hex_array<const N: usize>(s: &str) -> Result<[u8; N], CryptoError> {
    let bytes = s.as_bytes();
    if bytes.len() != N * 2 {
        return Err(CryptoError::InvalidHex(format!(
            "expected {} hex chars, got {}",
            N * 2,
            bytes.len()
        )));
    }
    let mut out = [0u8; N];
    for (i, pair) in bytes.as_chunks::<2>().0.iter().enumerate() {
        let hi = hex_nibble(pair[0])?;
        let lo = hex_nibble(pair[1])?;
        out[i] = (hi << 4) | lo;
    }
    Ok(out)
}

fn hex_nibble(b: u8) -> Result<u8, CryptoError> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        _ => Err(CryptoError::InvalidHex(format!("non-hex byte 0x{b:02x}"))),
    }
}

fn ct_eq_bytes(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for (&x, &y) in a.iter().zip(b.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}

// ── FIPS 180-4 SHA-256 ───────────────────────────────────────────────────────

const SHA256_H0: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

const SHA256_K: [u32; 64] = [
    0x428a_2f98,
    0x7137_4491,
    0xb5c0_fbcf,
    0xe9b5_dba5,
    0x3956_c25b,
    0x59f1_11f1,
    0x923f_82a4,
    0xab1c_5ed5,
    0xd807_aa98,
    0x1283_5b01,
    0x2431_85be,
    0x550c_7dc3,
    0x72be_5d74,
    0x80de_b1fe,
    0x9bdc_06a7,
    0xc19b_f174,
    0xe49b_69c1,
    0xefbe_4786,
    0x0fc1_9dc6,
    0x240c_a1cc,
    0x2de9_2c6f,
    0x4a74_84aa,
    0x5cb0_a9dc,
    0x76f9_88da,
    0x983e_5152,
    0xa831_c66d,
    0xb003_27c8,
    0xbf59_7fc7,
    0xc6e0_0bf3,
    0xd5a7_9147,
    0x06ca_6351,
    0x1429_2967,
    0x27b7_0a85,
    0x2e1b_2138,
    0x4d2c_6dfc,
    0x5338_0d13,
    0x650a_7354,
    0x766a_0abb,
    0x81c2_c92e,
    0x9272_2c85,
    0xa2bf_e8a1,
    0xa81a_664b,
    0xc24b_8b70,
    0xc76c_51a3,
    0xd192_e819,
    0xd699_0624,
    0xf40e_3585,
    0x106a_a070,
    0x19a4_c116,
    0x1e37_6c08,
    0x2748_774c,
    0x34b0_bcb5,
    0x391c_0cb3,
    0x4ed8_aa4a,
    0x5b9c_ca4f,
    0x682e_6ff3,
    0x748f_82ee,
    0x78a5_636f,
    0x84c8_7814,
    0x8cc7_0208,
    0x90be_fffa,
    0xa450_6ceb,
    0xbef9_a3f7,
    0xc671_78f2,
];

#[derive(Clone)]
pub struct Sha256 {
    state: [u32; 8],
    block: [u8; 64],
    block_len: usize,
    total_bytes: u64,
}

impl Default for Sha256 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256 {
    pub fn new() -> Self {
        Self {
            state: SHA256_H0,
            block: [0u8; 64],
            block_len: 0,
            total_bytes: 0,
        }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u64);
        if self.block_len > 0 {
            let need = 64 - self.block_len;
            if data.len() < need {
                self.block[self.block_len..self.block_len + data.len()].copy_from_slice(data);
                self.block_len += data.len();
                return;
            }
            self.block[self.block_len..64].copy_from_slice(&data[..need]);
            let blk = self.block;
            sha256_compress(&mut self.state, &blk);
            self.block_len = 0;
            data = &data[need..];
        }
        while data.len() >= 64 {
            let blk: &[u8; 64] = data[..64].try_into().expect("len >= 64");
            sha256_compress(&mut self.state, blk);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.block[..data.len()].copy_from_slice(data);
            self.block_len = data.len();
        }
    }

    pub fn finalize(mut self) -> Sha256Digest {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.block[self.block_len] = 0x80;
        self.block_len += 1;
        if self.block_len > 56 {
            self.block[self.block_len..64].fill(0);
            let blk = self.block;
            sha256_compress(&mut self.state, &blk);
            self.block_len = 0;
        }
        self.block[self.block_len..56].fill(0);
        self.block[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.block;
        sha256_compress(&mut self.state, &blk);

        let mut out = [0u8; 32];
        for (i, &w) in self.state.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
        }
        Sha256Digest(out)
    }

    pub fn hash_bytes(data: &[u8]) -> Sha256Digest {
        let mut h = Self::new();
        h.update(data);
        h.finalize()
    }

    pub fn hash_reader<R: Read>(reader: &mut R) -> io::Result<(Sha256Digest, u64)> {
        let mut h = Self::new();
        let mut buf = vec![0u8; STREAM_BUF_LEN];
        let mut total = 0u64;
        loop {
            let n = reader.read(&mut buf)?;
            if n == 0 {
                break;
            }
            h.update(&buf[..n]);
            total = total.saturating_add(n as u64);
        }
        Ok((h.finalize(), total))
    }
}

fn sha256_compress(state: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 64];
    for (slot, chunk) in w.iter_mut().zip(block.as_chunks::<4>().0) {
        *slot = u32::from_be_bytes(*chunk);
    }
    for i in 16..64 {
        let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
        let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16]
            .wrapping_add(s0)
            .wrapping_add(w[i - 7])
            .wrapping_add(s1);
    }

    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for i in 0..64 {
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ ((!e) & g);
        let t1 = h
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(SHA256_K[i])
            .wrapping_add(w[i]);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);

        h = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    state[0] = state[0].wrapping_add(a);
    state[1] = state[1].wrapping_add(b);
    state[2] = state[2].wrapping_add(c);
    state[3] = state[3].wrapping_add(d);
    state[4] = state[4].wrapping_add(e);
    state[5] = state[5].wrapping_add(f);
    state[6] = state[6].wrapping_add(g);
    state[7] = state[7].wrapping_add(h);
}

// ── FIPS 180-4 SHA-512 ───────────────────────────────────────────────────────

const SHA512_H0: [u64; 8] = [
    0x6a09_e667_f3bc_c908,
    0xbb67_ae85_84ca_a73b,
    0x3c6e_f372_fe94_f82b,
    0xa54f_f53a_5f1d_36f1,
    0x510e_527f_ade6_82d1,
    0x9b05_688c_2b3e_6c1f,
    0x1f83_d9ab_fb41_bd6b,
    0x5be0_cd19_137e_2179,
];

const SHA512_K: [u64; 80] = [
    0x428a_2f98_d728_ae22,
    0x7137_4491_23ef_65cd,
    0xb5c0_fbcf_ec4d_3b2f,
    0xe9b5_dba5_8189_dbbc,
    0x3956_c25b_f348_b538,
    0x59f1_11f1_b605_d019,
    0x923f_82a4_af19_4f9b,
    0xab1c_5ed5_da6d_8118,
    0xd807_aa98_a303_0242,
    0x1283_5b01_4570_6fbe,
    0x2431_85be_4ee4_b28c,
    0x550c_7dc3_d5ff_b4e2,
    0x72be_5d74_f27b_896f,
    0x80de_b1fe_3b16_96b1,
    0x9bdc_06a7_25c7_1235,
    0xc19b_f174_cf69_2694,
    0xe49b_69c1_9ef1_4ad2,
    0xefbe_4786_384f_25e3,
    0x0fc1_9dc6_8b8c_d5b5,
    0x240c_a1cc_77ac_9c65,
    0x2de9_2c6f_592b_0275,
    0x4a74_84aa_6ea6_e483,
    0x5cb0_a9dc_bd41_fbd4,
    0x76f9_88da_8311_53b5,
    0x983e_5152_ee66_dfab,
    0xa831_c66d_2db4_3210,
    0xb003_27c8_98fb_213f,
    0xbf59_7fc7_beef_0ee4,
    0xc6e0_0bf3_3da8_8fc2,
    0xd5a7_9147_930a_a725,
    0x06ca_6351_e003_826f,
    0x1429_2967_0a0e_6e70,
    0x27b7_0a85_46d2_2ffc,
    0x2e1b_2138_5c26_c926,
    0x4d2c_6dfc_5ac4_2aed,
    0x5338_0d13_9d95_b3df,
    0x650a_7354_8baf_63de,
    0x766a_0abb_3c77_b2a8,
    0x81c2_c92e_47ed_aee6,
    0x9272_2c85_1482_353b,
    0xa2bf_e8a1_4cf1_0364,
    0xa81a_664b_bc42_3001,
    0xc24b_8b70_d0f8_9791,
    0xc76c_51a3_0654_be30,
    0xd192_e819_d6ef_5218,
    0xd699_0624_5565_a910,
    0xf40e_3585_5771_202a,
    0x106a_a070_32bb_d1b8,
    0x19a4_c116_b8d2_d0c8,
    0x1e37_6c08_5141_ab53,
    0x2748_774c_df8e_eb99,
    0x34b0_bcb5_e19b_48a8,
    0x391c_0cb3_c5c9_5a63,
    0x4ed8_aa4a_e341_8acb,
    0x5b9c_ca4f_7763_e373,
    0x682e_6ff3_d6b2_b8a3,
    0x748f_82ee_5def_b2fc,
    0x78a5_636f_4317_2f60,
    0x84c8_7814_a1f0_ab72,
    0x8cc7_0208_1a64_39ec,
    0x90be_fffa_2363_1e28,
    0xa450_6ceb_de82_bde9,
    0xbef9_a3f7_b2c6_7915,
    0xc671_78f2_e372_532b,
    0xca27_3ece_ea26_619c,
    0xd186_b8c7_21c0_c207,
    0xeada_7dd6_cde0_eb1e,
    0xf57d_4f7f_ee6e_d178,
    0x06f0_67aa_7217_6fba,
    0x0a63_7dc5_a2c8_98a6,
    0x113f_9804_bef9_0dae,
    0x1b71_0b35_131c_471b,
    0x28db_77f5_2304_7d84,
    0x32ca_ab7b_40c7_2493,
    0x3c9e_be0a_15c9_bebc,
    0x431d_67c4_9c10_0d4c,
    0x4cc5_d4be_cb3e_42b6,
    0x597f_299c_fc65_7e2a,
    0x5fcb_6fab_3ad6_faec,
    0x6c44_198c_4a47_5817,
];

#[derive(Clone)]
pub struct Sha512 {
    state: [u64; 8],
    block: [u8; 128],
    block_len: usize,
    total_bytes: u128,
}

impl Default for Sha512 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha512 {
    pub fn new() -> Self {
        Self {
            state: SHA512_H0,
            block: [0u8; 128],
            block_len: 0,
            total_bytes: 0,
        }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u128);
        if self.block_len > 0 {
            let need = 128 - self.block_len;
            if data.len() < need {
                self.block[self.block_len..self.block_len + data.len()].copy_from_slice(data);
                self.block_len += data.len();
                return;
            }
            self.block[self.block_len..128].copy_from_slice(&data[..need]);
            let blk = self.block;
            sha512_compress(&mut self.state, &blk);
            self.block_len = 0;
            data = &data[need..];
        }
        while data.len() >= 128 {
            let blk: &[u8; 128] = data[..128].try_into().expect("len >= 128");
            sha512_compress(&mut self.state, blk);
            data = &data[128..];
        }
        if !data.is_empty() {
            self.block[..data.len()].copy_from_slice(data);
            self.block_len = data.len();
        }
    }

    pub fn finalize(mut self) -> [u8; 64] {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.block[self.block_len] = 0x80;
        self.block_len += 1;
        if self.block_len > 112 {
            self.block[self.block_len..128].fill(0);
            let blk = self.block;
            sha512_compress(&mut self.state, &blk);
            self.block_len = 0;
        }
        self.block[self.block_len..112].fill(0);
        self.block[112..128].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.block;
        sha512_compress(&mut self.state, &blk);

        let mut out = [0u8; 64];
        for (i, &w) in self.state.iter().enumerate() {
            out[i * 8..i * 8 + 8].copy_from_slice(&w.to_be_bytes());
        }
        out
    }

    pub fn hash_bytes(data: &[u8]) -> [u8; 64] {
        let mut h = Self::new();
        h.update(data);
        h.finalize()
    }
}

fn sha512_compress(state: &mut [u64; 8], block: &[u8; 128]) {
    let mut w = [0u64; 80];
    for (slot, chunk) in w.iter_mut().zip(block.as_chunks::<8>().0) {
        *slot = u64::from_be_bytes(*chunk);
    }
    for i in 16..80 {
        let s0 = w[i - 15].rotate_right(1) ^ w[i - 15].rotate_right(8) ^ (w[i - 15] >> 7);
        let s1 = w[i - 2].rotate_right(19) ^ w[i - 2].rotate_right(61) ^ (w[i - 2] >> 6);
        w[i] = w[i - 16]
            .wrapping_add(s0)
            .wrapping_add(w[i - 7])
            .wrapping_add(s1);
    }

    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for i in 0..80 {
        let s1 = e.rotate_right(14) ^ e.rotate_right(18) ^ e.rotate_right(41);
        let ch = (e & f) ^ ((!e) & g);
        let t1 = h
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(SHA512_K[i])
            .wrapping_add(w[i]);
        let s0 = a.rotate_right(28) ^ a.rotate_right(34) ^ a.rotate_right(39);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);

        h = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    state[0] = state[0].wrapping_add(a);
    state[1] = state[1].wrapping_add(b);
    state[2] = state[2].wrapping_add(c);
    state[3] = state[3].wrapping_add(d);
    state[4] = state[4].wrapping_add(e);
    state[5] = state[5].wrapping_add(f);
    state[6] = state[6].wrapping_add(g);
    state[7] = state[7].wrapping_add(h);
}

// ── RFC 8032 Ed25519 (Pure Rust, 5x51-bit GF(2^255 - 19)) ────────────────────

const MASK51: u64 = (1u64 << 51) - 1;

/// Field element in GF(2^255 - 19), stored as 5 limbs in radix 2^51.
#[derive(Copy, Clone)]
struct Fe([u64; 5]);

impl Fe {
    const ZERO: Self = Self([0, 0, 0, 0, 0]);
    const ONE: Self = Self([1, 0, 0, 0, 0]);

    fn from_u64(v: u64) -> Self {
        Self([v & MASK51, v >> 51, 0, 0, 0])
    }

    fn add(self, rhs: Self) -> Self {
        Self([
            self.0[0] + rhs.0[0],
            self.0[1] + rhs.0[1],
            self.0[2] + rhs.0[2],
            self.0[3] + rhs.0[3],
            self.0[4] + rhs.0[4],
        ])
        .reduce_weak()
    }

    fn sub(self, rhs: Self) -> Self {
        // Add 2*p to prevent underflow (limbs of rhs are < 2^52 after reduce_weak).
        const TWO_P: [u64; 5] = [
            0x000f_ffff_ffff_ffda,
            0x000f_ffff_ffff_fffe,
            0x000f_ffff_ffff_fffe,
            0x000f_ffff_ffff_fffe,
            0x000f_ffff_ffff_fffe,
        ];
        Self([
            self.0[0] + TWO_P[0] - rhs.0[0],
            self.0[1] + TWO_P[1] - rhs.0[1],
            self.0[2] + TWO_P[2] - rhs.0[2],
            self.0[3] + TWO_P[3] - rhs.0[3],
            self.0[4] + TWO_P[4] - rhs.0[4],
        ])
        .reduce_weak()
    }

    fn neg(self) -> Self {
        Self::ZERO.sub(self)
    }

    fn reduce_weak(self) -> Self {
        let mut h = self.0;
        let c0 = h[0] >> 51;
        h[0] &= MASK51;
        h[1] += c0;
        let c1 = h[1] >> 51;
        h[1] &= MASK51;
        h[2] += c1;
        let c2 = h[2] >> 51;
        h[2] &= MASK51;
        h[3] += c2;
        let c3 = h[3] >> 51;
        h[3] &= MASK51;
        h[4] += c3;
        let c4 = h[4] >> 51;
        h[4] &= MASK51;
        h[0] += c4 * 19;
        let c0b = h[0] >> 51;
        h[0] &= MASK51;
        h[1] += c0b;
        Self(h)
    }

    fn mul(self, rhs: Self) -> Self {
        let a = self.0;
        let b = rhs.0;

        let a0 = u128::from(a[0]);
        let a1 = u128::from(a[1]);
        let a2 = u128::from(a[2]);
        let a3 = u128::from(a[3]);
        let a4 = u128::from(a[4]);

        let b0 = u128::from(b[0]);
        let b1 = u128::from(b[1]);
        let b2 = u128::from(b[2]);
        let b3 = u128::from(b[3]);
        let b4 = u128::from(b[4]);

        let b1_19 = b1 * 19;
        let b2_19 = b2 * 19;
        let b3_19 = b3 * 19;
        let b4_19 = b4 * 19;

        let mut t0 = a0 * b0 + a1 * b4_19 + a2 * b3_19 + a3 * b2_19 + a4 * b1_19;
        let mut t1 = a0 * b1 + a1 * b0 + a2 * b4_19 + a3 * b3_19 + a4 * b2_19;
        let mut t2 = a0 * b2 + a1 * b1 + a2 * b0 + a3 * b4_19 + a4 * b3_19;
        let mut t3 = a0 * b3 + a1 * b2 + a2 * b1 + a3 * b0 + a4 * b4_19;
        let mut t4 = a0 * b4 + a1 * b3 + a2 * b2 + a3 * b1 + a4 * b0;

        let mask = u128::from(MASK51);
        t1 += t0 >> 51;
        t0 &= mask;
        t2 += t1 >> 51;
        t1 &= mask;
        t3 += t2 >> 51;
        t2 &= mask;
        t4 += t3 >> 51;
        t3 &= mask;
        t0 += (t4 >> 51) * 19;
        t4 &= mask;
        t1 += t0 >> 51;
        t0 &= mask;

        Self([t0 as u64, t1 as u64, t2 as u64, t3 as u64, t4 as u64])
    }

    fn sq(self) -> Self {
        self.mul(self)
    }

    fn pow_u256(self, exp: &[u8; 32]) -> Self {
        let mut res = Self::ONE;
        let mut base = self;
        for &byte in exp {
            for bit in 0..8 {
                if (byte >> bit) & 1 != 0 {
                    res = res.mul(base);
                }
                base = base.sq();
            }
        }
        res
    }

    /// Compute multiplicative inverse `self^(p - 2) mod p`.
    fn invert(self) -> Self {
        // p - 2 = 2^255 - 21 = 0x7fff...ffeb (little-endian)
        let mut exp = [0xffu8; 32];
        exp[0] = 0xeb;
        exp[31] = 0x7f;
        self.pow_u256(&exp)
    }

    /// Compute `self^((p - 5) / 8) = self^(2^252 - 3) mod p`.
    fn pow22523(self) -> Self {
        // 2^252 - 3 = 0x0fff...fffd (little-endian)
        let mut exp = [0xffu8; 32];
        exp[0] = 0xfd;
        exp[31] = 0x0f;
        self.pow_u256(&exp)
    }

    /// Canonical 32-byte little-endian encoding in `[0, p - 1]`.
    fn to_bytes(self) -> [u8; 32] {
        let mut h = self.reduce_weak().reduce_weak().0;

        // Constant-time conditional subtraction of p = [2^51-19, 2^51-1, 2^51-1, 2^51-1, 2^51-1]
        let mut q = (h[0] + 19) >> 51;
        q = (h[1] + q) >> 51;
        q = (h[2] + q) >> 51;
        q = (h[3] + q) >> 51;
        q = (h[4] + q) >> 51;

        h[0] += 19 * q;
        let c0 = h[0] >> 51;
        h[0] &= MASK51;
        h[1] += c0;
        let c1 = h[1] >> 51;
        h[1] &= MASK51;
        h[2] += c1;
        let c2 = h[2] >> 51;
        h[2] &= MASK51;
        h[3] += c2;
        let c3 = h[3] >> 51;
        h[3] &= MASK51;
        h[4] = (h[4] + c3) & MASK51;

        let mut out = [0u8; 32];
        let w0 = h[0] | (h[1] << 51);
        let w1 = (h[1] >> 13) | (h[2] << 38);
        let w2 = (h[2] >> 26) | (h[3] << 25);
        let w3 = (h[3] >> 39) | (h[4] << 12);
        out[0..8].copy_from_slice(&w0.to_le_bytes());
        out[8..16].copy_from_slice(&w1.to_le_bytes());
        out[16..24].copy_from_slice(&w2.to_le_bytes());
        out[24..32].copy_from_slice(&w3.to_le_bytes());
        out
    }

    /// Strictly decode 255-bit canonical coordinate `< p = 2^255 - 19` (caller clears sign bit).
    fn from_bytes_canonical(bytes: &[u8; 32]) -> Option<Self> {
        let w0 = u64::from_le_bytes(bytes[0..8].try_into().unwrap());
        let w1 = u64::from_le_bytes(bytes[8..16].try_into().unwrap());
        let w2 = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
        let w3 = u64::from_le_bytes(bytes[24..32].try_into().unwrap());

        let h0 = w0 & MASK51;
        let h1 = ((w0 >> 51) | (w1 << 13)) & MASK51;
        let h2 = ((w1 >> 38) | (w2 << 26)) & MASK51;
        let h3 = ((w2 >> 25) | (w3 << 39)) & MASK51;
        let h4 = (w3 >> 12) & MASK51;

        // Reject non-canonical values >= 2^255 - 19
        if h4 == MASK51 && h3 == MASK51 && h2 == MASK51 && h1 == MASK51 && h0 >= (MASK51 - 18) {
            return None;
        }
        Some(Self([h0, h1, h2, h3, h4]))
    }

    fn eq_canonical(self, other: Self) -> bool {
        ct_eq_bytes(&self.to_bytes(), &other.to_bytes())
    }
}

fn edwards_d() -> Fe {
    // d = -121665 / 121666 mod p
    Fe::from_u64(121_665)
        .neg()
        .mul(Fe::from_u64(121_666).invert())
}

fn sqrt_minus_one() -> Fe {
    // sqrt(-1) = 2^((p - 1) / 4) = 2^(2^253 - 5) mod p
    let mut exp = [0xffu8; 32];
    exp[0] = 0xfb;
    exp[31] = 0x1f;
    Fe::from_u64(2).pow_u256(&exp)
}

/// Extended twisted Edwards point (X, Y, Z, T) where x=X/Z, y=Y/Z, xy=T/Z.
#[derive(Copy, Clone)]
struct EdwardsPoint {
    x: Fe,
    y: Fe,
    z: Fe,
    t: Fe,
}

impl EdwardsPoint {
    const IDENTITY: Self = Self {
        x: Fe::ZERO,
        y: Fe::ONE,
        z: Fe::ONE,
        t: Fe::ZERO,
    };

    fn basepoint() -> Self {
        // B_y = 4/5 mod p, B_x > 0 (even LSB per RFC 8032 §5.1)
        let mut enc = Fe::from_u64(4).mul(Fe::from_u64(5).invert()).to_bytes();
        enc[31] &= 0x7f; // sign bit = 0
        Self::decode(&enc).expect("RFC 8032 basepoint is always valid")
    }

    fn decode(bytes: &[u8; 32]) -> Option<Self> {
        let sign = (bytes[31] >> 7) & 1;
        let mut y_bytes = *bytes;
        y_bytes[31] &= 0x7f;
        let y = Fe::from_bytes_canonical(&y_bytes)?;

        // x^2 = (y^2 - 1) / (d * y^2 + 1) mod p
        let y2 = y.sq();
        let u = y2.sub(Fe::ONE);
        let v = edwards_d().mul(y2).add(Fe::ONE);
        let v3 = v.sq().mul(v);
        let v7 = v3.sq().mul(v);

        let mut x = u.mul(v3).mul(u.mul(v7).pow22523());
        let vx2 = v.mul(x.sq());
        if !vx2.eq_canonical(u) {
            if vx2.eq_canonical(u.neg()) {
                x = x.mul(sqrt_minus_one());
            } else {
                return None;
            }
        }

        let x_bytes = x.to_bytes();
        let is_zero = x_bytes.iter().all(|&b| b == 0);
        if is_zero && sign == 1 {
            return None;
        }
        if (x_bytes[0] & 1) != sign {
            x = x.neg();
        }

        Some(Self {
            x,
            y,
            z: Fe::ONE,
            t: x.mul(y),
        })
    }

    fn encode(self) -> [u8; 32] {
        let zinv = self.z.invert();
        let x = self.x.mul(zinv);
        let y = self.y.mul(zinv);
        let mut out = y.to_bytes();
        out[31] |= (x.to_bytes()[0] & 1) << 7;
        out
    }

    /// Complete unified addition on twisted Edwards curve with a = -1.
    fn add(self, rhs: Self, two_d: Fe) -> Self {
        let a = self.y.sub(self.x).mul(rhs.y.sub(rhs.x));
        let b = self.y.add(self.x).mul(rhs.y.add(rhs.x));
        let c = self.t.mul(two_d).mul(rhs.t);
        let d = self.z.add(self.z).mul(rhs.z);
        let e = b.sub(a);
        let f = d.sub(c);
        let g = d.add(c);
        let h = b.add(a);
        Self {
            x: e.mul(f),
            y: g.mul(h),
            t: e.mul(h),
            z: f.mul(g),
        }
    }

    /// Complete unified doubling on twisted Edwards curve with a = -1.
    fn double(self, two_d: Fe) -> Self {
        self.add(self, two_d)
    }

    /// Returns `true` iff `self` lies in the 8-torsion small-order subgroup (`[8]P == IDENTITY`).
    fn is_small_order(self, two_d: Fe) -> bool {
        let p2 = self.double(two_d);
        let p4 = p2.double(two_d);
        let p8 = p4.double(two_d);
        ct_eq_bytes(&p8.encode(), &Self::IDENTITY.encode())
    }

    fn scalar_mul(self, scalar: &[u8; 32]) -> Self {
        let d = edwards_d();
        let two_d = d.add(d);
        let mut acc = Self::IDENTITY;
        let mut cur = self;
        for &byte in scalar {
            for bit in 0..8 {
                if (byte >> bit) & 1 != 0 {
                    acc = acc.add(cur, two_d);
                }
                cur = cur.add(cur, two_d);
            }
        }
        acc
    }
}

/// Group order L = 2^252 + 27742317777372353535851937790883648493 (little-endian 4x u64).
const SCALAR_L: [u64; 4] = [
    0x5812_631a_5cf5_d3ed,
    0x14de_f9de_a2f7_9cd6,
    0x0000_0000_0000_0000,
    0x1000_0000_0000_0000,
];

fn u256_from_le(bytes: &[u8; 32]) -> [u64; 4] {
    [
        u64::from_le_bytes(bytes[0..8].try_into().unwrap()),
        u64::from_le_bytes(bytes[8..16].try_into().unwrap()),
        u64::from_le_bytes(bytes[16..24].try_into().unwrap()),
        u64::from_le_bytes(bytes[24..32].try_into().unwrap()),
    ]
}

fn u256_to_le(v: [u64; 4]) -> [u8; 32] {
    let mut out = [0u8; 32];
    out[0..8].copy_from_slice(&v[0].to_le_bytes());
    out[8..16].copy_from_slice(&v[1].to_le_bytes());
    out[16..24].copy_from_slice(&v[2].to_le_bytes());
    out[24..32].copy_from_slice(&v[3].to_le_bytes());
    out
}

fn u256_gte(a: [u64; 4], b: [u64; 4]) -> bool {
    for i in (0..4).rev() {
        if a[i] > b[i] {
            return true;
        }
        if a[i] < b[i] {
            return false;
        }
    }
    true
}

fn u256_sub(a: [u64; 4], b: [u64; 4]) -> [u64; 4] {
    let mut out = [0u64; 4];
    let mut borrow = 0u64;
    for i in 0..4 {
        let (d1, b1) = a[i].overflowing_sub(b[i]);
        let (d2, b2) = d1.overflowing_sub(borrow);
        out[i] = d2;
        borrow = u64::from(b1 || b2);
    }
    out
}

/// Exact big-integer reduction of a 512-bit little-endian integer modulo `SCALAR_L`.
fn scalar_reduce_u512(bytes: &[u8; 64]) -> [u8; 32] {
    let mut rem = [0u64; 4];
    for bit_idx in (0..512).rev() {
        let bit = u64::from((bytes[bit_idx / 8] >> (bit_idx % 8)) & 1);
        // rem = (rem << 1) | bit (since rem < L < 2^253, no carry out of bit 255)
        let mut carry = bit;
        for limb in &mut rem {
            let next_carry = *limb >> 63;
            *limb = (*limb << 1) | carry;
            carry = next_carry;
        }
        if u256_gte(rem, SCALAR_L) {
            rem = u256_sub(rem, SCALAR_L);
        }
    }
    u256_to_le(rem)
}

/// Compute `(r + k * a) mod L` using exact 512-bit product + reduction.
fn scalar_mul_add_mod_l(r: &[u8; 32], k: &[u8; 32], a: &[u8; 32]) -> [u8; 32] {
    let rv = u256_from_le(r);
    let kv = u256_from_le(k);
    let av = u256_from_le(a);

    let mut acc = [0u64; 8];
    acc[..4].copy_from_slice(&rv);

    for (i, &ki) in kv.iter().enumerate() {
        let mut carry = 0u128;
        for (j, &aj) in av.iter().enumerate() {
            let prod = u128::from(ki) * u128::from(aj) + u128::from(acc[i + j]) + carry;
            acc[i + j] = prod as u64;
            carry = prod >> 64;
        }
        let mut idx = i + 4;
        while carry > 0 && idx < 8 {
            let sum = u128::from(acc[idx]) + carry;
            acc[idx] = sum as u64;
            carry = sum >> 64;
            idx += 1;
        }
    }

    let mut wide = [0u8; 64];
    for (i, &limb) in acc.iter().enumerate() {
        wide[i * 8..i * 8 + 8].copy_from_slice(&limb.to_le_bytes());
    }
    scalar_reduce_u512(&wide)
}

fn clamp_secret(digest_lo: &[u8]) -> [u8; 32] {
    let mut a = [0u8; 32];
    a.copy_from_slice(&digest_lo[..32]);
    a[0] &= 248;
    a[31] &= 127;
    a[31] |= 64;
    a
}

fn ed25519_public_from_seed(seed: &[u8; 32]) -> [u8; 32] {
    let mut h = Sha512::hash_bytes(seed);
    let mut a = clamp_secret(&h[..32]);
    let pk = EdwardsPoint::basepoint().scalar_mul(&a).encode();
    zeroize_bytes(&mut h);
    zeroize_bytes(&mut a);
    pk
}

fn ed25519_sign(seed: &[u8; 32], public: &[u8; 32], message: &[u8]) -> [u8; 64] {
    let mut h = Sha512::hash_bytes(seed);
    let mut a = clamp_secret(&h[..32]);

    let mut hr = Sha512::new();
    hr.update(&h[32..64]);
    hr.update(message);
    let mut r_wide = hr.finalize();
    let mut r = scalar_reduce_u512(&r_wide);
    let r_enc = EdwardsPoint::basepoint().scalar_mul(&r).encode();

    let mut hk = Sha512::new();
    hk.update(&r_enc);
    hk.update(public);
    hk.update(message);
    let k = scalar_reduce_u512(&hk.finalize());

    let s = scalar_mul_add_mod_l(&r, &k, &a);

    zeroize_bytes(&mut h);
    zeroize_bytes(&mut a);
    zeroize_bytes(&mut r_wide);
    zeroize_bytes(&mut r);

    let mut sig = [0u8; 64];
    sig[..32].copy_from_slice(&r_enc);
    sig[32..64].copy_from_slice(&s);
    sig
}

fn ed25519_verify(public: &[u8; 32], message: &[u8], sig: &[u8; 64]) -> Result<(), CryptoError> {
    let d = edwards_d();
    let two_d = d.add(d);

    let a_pt = EdwardsPoint::decode(public).ok_or(CryptoError::InvalidPublicKey)?;
    if a_pt.is_small_order(two_d) {
        return Err(CryptoError::InvalidPublicKey);
    }

    let mut r_bytes = [0u8; 32];
    r_bytes.copy_from_slice(&sig[..32]);
    let r_pt = EdwardsPoint::decode(&r_bytes).ok_or(CryptoError::InvalidSignatureEncoding)?;
    if r_pt.is_small_order(two_d) {
        return Err(CryptoError::InvalidSignatureEncoding);
    }

    let mut s_bytes = [0u8; 32];
    s_bytes.copy_from_slice(&sig[32..64]);
    if u256_gte(u256_from_le(&s_bytes), SCALAR_L) {
        return Err(CryptoError::NonCanonicalScalar);
    }

    let mut hk = Sha512::new();
    hk.update(&r_bytes);
    hk.update(public);
    hk.update(message);
    let k = scalar_reduce_u512(&hk.finalize());

    let lhs = EdwardsPoint::basepoint().scalar_mul(&s_bytes);
    let rhs = r_pt.add(a_pt.scalar_mul(&k), two_d);

    if ct_eq_bytes(&lhs.encode(), &rhs.encode()) {
        Ok(())
    } else {
        Err(CryptoError::SignatureMismatch)
    }
}
