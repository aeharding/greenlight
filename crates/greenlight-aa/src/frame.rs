//! AAP Multiplexed Binary Framing, Fragmentation, Reassembly & Cipher Abstraction.
//!
//! Wire header layout per AAP frame:
//! - Byte 0: `channel_id: u8` (`0` = Control, `1..=255` = service channels)
//! - Byte 1: `flags: u8`
//!   - `0x01`: `FLAG_FIRST` (first fragment of a logical message)
//!   - `0x02`: `FLAG_LAST` (final fragment; `0x03` = unfragmented single/bulk frame)
//!   - `0x04`: `FLAG_CONTROL` (`0` = channel-specific message, `1` = control-plane message)
//!   - `0x08`: `FLAG_ENCRYPTED` (`0` = plaintext, `1` = encrypted via session TLS cipher)
//! - Bytes 2..4: `frame_len: u16 BE` (byte length of THIS frame's wire payload, after any TLS wrap)
//! - Bytes 4..8 (ONLY when `FIRST && !LAST`): `total_len: u32 BE` (total unencrypted logical size)
//! - Payload bytes: `[u16 BE msg_type][message body...]` (encrypted if `FLAG_ENCRYPTED` is set)
//!
//! Embedded 1 GiB CMU memory & security invariants enforced directly inside `AapDeframer`:
//! - Hard caps on `rx_buf` (`128 KiB`), concurrent partials (`10`), aggregate partial bytes (`2 MiB`),
//!   pre-TLS message size (`64 KiB`, channel `0` plaintext only), and fragments per message (`128`).
//! - Post-TLS enforcement rejecting plaintext frames/fragments before decryption or partial insertion.
//! - Rejects `0`-byte continuation frames, duplicate `FIRST` frames, mismatched encryption/control
//!   flags, and `expected_total != actual_len` truncation/oversize attacks.

use std::collections::BTreeMap;
use std::fmt;

pub const FLAG_FIRST: u8 = 0x01;
pub const FLAG_LAST: u8 = 0x02;
pub const FLAG_BULK: u8 = FLAG_FIRST | FLAG_LAST;
pub const FLAG_CONTROL: u8 = 0x04;
pub const FLAG_ENCRYPTED: u8 = 0x08;

/// Standard AAP maximum unfragmented logical chunk size per frame (16 KiB).
pub const MAX_FRAME_PAYLOAD: usize = 16 * 1024;
/// Hard cap on a single reassembled AAP logical message (1 MiB).
pub const MAX_MESSAGE_BYTES: usize = 1024 * 1024;
/// Maximum encrypted single-frame length on the wire (16 KiB + generous TLS record overhead).
pub const MAX_WIRE_FRAME_LEN: usize = MAX_FRAME_PAYLOAD + 2048;
/// Hard cap on unread streaming receive buffer bytes (128 KiB).
pub const MAX_RX_BUF_BYTES: usize = 128 * 1024;
/// Hard cap on concurrent in-flight fragmented messages across all `(channel, is_control)` streams.
pub const MAX_CONCURRENT_PARTIALS: usize = 10;
/// Hard aggregate RAM cap across all active partial reassembly buffers (2 MiB).
pub const MAX_TOTAL_PARTIAL_BYTES: usize = 2 * 1024 * 1024;
/// Maximum permitted logical message size before TLS authentication completes (64 KiB).
pub const MAX_PRE_TLS_MESSAGE_BYTES: usize = 64 * 1024;
/// Maximum fragments allowed per logical AAP message (prevents tiny-fragment CPU DoS).
pub const MAX_FRAGMENTS_PER_MSG: usize = 128;

/// Framing-level TLS policy enforced directly by `AapDeframer` before buffering partials.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum TlsFramePolicy {
    /// Raw low-level framing without session TLS restrictions (standalone framing tests).
    #[default]
    Unrestricted,
    /// Pre-TLS handshake phase: ONLY channel `0`, plaintext (`!FLAG_ENCRYPTED`), `<= 64 KiB`.
    PreTlsControlOnly,
    /// Post-TLS authenticated session: EVERY frame MUST carry `FLAG_ENCRYPTED`.
    PostTlsEncryptedOnly,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    FrameTooLarge(usize),
    MessageTooLarge(usize),
    RxBufferOverflow(usize),
    TooManyPartials(usize),
    TooManyFragments { channel: u8, count: usize },
    EmptyContinuation { channel: u8 },
    DuplicateFirstFrame { channel: u8 },
    UnexpectedContinuation { channel: u8 },
    MixedFragmentEncryption { channel: u8 },
    MixedFragmentControl { channel: u8 },
    LengthMismatch {
        channel: u8,
        expected: usize,
        actual: usize,
    },
    PreTlsViolation { channel: u8 },
    PostTlsPlaintextViolation { channel: u8 },
    CipherError(String),
    ShortPayload { channel: u8, len: usize },
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FrameTooLarge(n) => {
                write!(f, "AAP wire frame length {n} exceeds {MAX_WIRE_FRAME_LEN}")
            }
            Self::MessageTooLarge(n) => {
                write!(f, "AAP reassembled message {n} exceeds limit")
            }
            Self::RxBufferOverflow(n) => {
                write!(f, "AAP rx_buf ({n} B) exceeded {MAX_RX_BUF_BYTES} B cap")
            }
            Self::TooManyPartials(n) => {
                write!(
                    f,
                    "AAP concurrent partial assemblies ({n}) exceeded {MAX_CONCURRENT_PARTIALS}"
                )
            }
            Self::TooManyFragments { channel, count } => write!(
                f,
                "AAP channel {channel} exceeded {MAX_FRAGMENTS_PER_MSG} fragments (got {count})"
            ),
            Self::EmptyContinuation { channel } => {
                write!(f, "AAP empty 0-byte continuation frame on channel {channel}")
            }
            Self::DuplicateFirstFrame { channel } => {
                write!(f, "AAP duplicate FIRST frame while partial active on channel {channel}")
            }
            Self::UnexpectedContinuation { channel } => {
                write!(f, "AAP continuation frame on channel {channel} without prior FIRST")
            }
            Self::MixedFragmentEncryption { channel } => {
                write!(
                    f,
                    "AAP continuation frame on channel {channel} mismatched encryption flag"
                )
            }
            Self::MixedFragmentControl { channel } => {
                write!(
                    f,
                    "AAP continuation frame on channel {channel} mismatched control flag"
                )
            }
            Self::LengthMismatch {
                channel,
                expected,
                actual,
            } => write!(
                f,
                "AAP channel {channel} reassembled length mismatch (expected {expected}, got {actual})"
            ),
            Self::PreTlsViolation { channel } => {
                write!(f, "AAP pre-TLS framing violation on channel {channel}")
            }
            Self::PostTlsPlaintextViolation { channel } => {
                write!(f, "AAP plaintext frame rejected post-TLS on channel {channel}")
            }
            Self::CipherError(msg) => write!(f, "AAP cipher error: {msg}"),
            Self::ShortPayload { channel, len } => {
                write!(f, "AAP logical message on channel {channel} too short ({len} < 2)")
            }
        }
    }
}

impl std::error::Error for FrameError {}

/// Pluggable in-band TLS / record cipher abstraction (`BIO_s_mem` OpenSSL, rustls, or test cipher).
///
/// Android Auto performs TLS in-band inside `Control (0)` `SSL_HANDSHAKE (0x0003)` frames
/// and then encrypts every subsequent `FLAG_ENCRYPTED` frame payload through the established
/// TLS session.
pub trait AapCipher: Send {
    /// Returns `true` once the TLS handshake has finished and application encryption is active.
    fn is_established(&self) -> bool;

    /// Reset cipher state for a fresh TCP connection (optional override).
    fn reset(&mut self) {}

    /// Drive the in-band TLS handshake with incoming peer bytes (or empty slice to start).
    /// Returns handshake bytes to send back inside `SSL_HANDSHAKE (0x0003)` frames.
    fn step_handshake(&mut self, incoming: &[u8]) -> Result<Vec<u8>, FrameError>;

    /// Encrypt one AAP frame payload (`FLAG_ENCRYPTED`).
    fn encrypt(&mut self, plaintext: &[u8]) -> Result<Vec<u8>, FrameError>;

    /// Decrypt one AAP frame payload (`FLAG_ENCRYPTED`).
    fn decrypt(&mut self, ciphertext: &[u8]) -> Result<Vec<u8>, FrameError>;
}

/// Loopback / simulation passthrough cipher for host unit tests and deterministic protocol replay.
/// Completes a 1-RTT mock TLS handshake (`"GL_AA_MOCK_TLS_HELLO"` <-> `"GL_AA_MOCK_TLS_SERVER_DONE"`).
#[derive(Debug, Default)]
pub struct LoopbackTestCipher {
    established: bool,
    xor_mask: u8,
}

impl LoopbackTestCipher {
    pub fn new(xor_mask: u8) -> Self {
        Self {
            established: false,
            xor_mask,
        }
    }
}

impl AapCipher for LoopbackTestCipher {
    fn is_established(&self) -> bool {
        self.established
    }

    fn reset(&mut self) {
        self.established = false;
    }

    fn step_handshake(&mut self, incoming: &[u8]) -> Result<Vec<u8>, FrameError> {
        if incoming.is_empty() && !self.established {
            return Ok(b"GL_AA_MOCK_TLS_HELLO".to_vec());
        }
        if incoming == b"GL_AA_MOCK_TLS_SERVER_DONE" {
            self.established = true;
            return Ok(Vec::new());
        }
        if incoming == b"GL_AA_MOCK_TLS_HELLO" {
            self.established = true;
            return Ok(b"GL_AA_MOCK_TLS_SERVER_DONE".to_vec());
        }
        Err(FrameError::CipherError(
            "unexpected mock TLS handshake token".into(),
        ))
    }

    fn encrypt(&mut self, plaintext: &[u8]) -> Result<Vec<u8>, FrameError> {
        if !self.established {
            return Err(FrameError::CipherError("cipher not established".into()));
        }
        Ok(plaintext.iter().map(|b| b ^ self.xor_mask).collect())
    }

    fn decrypt(&mut self, ciphertext: &[u8]) -> Result<Vec<u8>, FrameError> {
        if !self.established {
            return Err(FrameError::CipherError("cipher not established".into()));
        }
        Ok(ciphertext.iter().map(|b| b ^ self.xor_mask).collect())
    }
}

/// Complete, reassembled AAP logical message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AapMessage {
    pub channel: u8,
    pub is_control: bool,
    pub encrypted: bool,
    pub msg_type: u16,
    pub payload: Vec<u8>,
}

impl AapMessage {
    pub fn new(
        channel: u8,
        is_control: bool,
        encrypted: bool,
        msg_type: u16,
        payload: Vec<u8>,
    ) -> Self {
        Self {
            channel,
            is_control,
            encrypted,
            msg_type,
            payload,
        }
    }

    /// Encode this logical message into one or more AAP wire frames, splitting into
    /// `<= max_chunk` fragments when needed and applying `cipher` when `self.encrypted` is set.
    pub fn encode_frames(
        &self,
        cipher: Option<&mut dyn AapCipher>,
        max_chunk: usize,
    ) -> Result<Vec<u8>, FrameError> {
        // Bound check BEFORE allocating `logical` to prevent OOM on huge payloads!
        if self.payload.len() > MAX_MESSAGE_BYTES - 2 {
            return Err(FrameError::MessageTooLarge(
                self.payload.len().saturating_add(2),
            ));
        }
        let chunk_lim = max_chunk.clamp(16, MAX_FRAME_PAYLOAD);
        let mut logical = Vec::with_capacity(2 + self.payload.len());
        logical.extend_from_slice(&self.msg_type.to_be_bytes());
        logical.extend_from_slice(&self.payload);

        let mut cipher = cipher;
        let total_len = logical.len();
        let num_chunks = total_len.div_ceil(chunk_lim).max(1);
        let mut wire = Vec::with_capacity(total_len + num_chunks * 12);

        for idx in 0..num_chunks {
            let start = idx * chunk_lim;
            let end = (start + chunk_lim).min(total_len);
            let slice = &logical[start..end];

            let mut flags = 0u8;
            if idx == 0 {
                flags |= FLAG_FIRST;
            }
            if idx + 1 == num_chunks {
                flags |= FLAG_LAST;
            }
            if self.is_control {
                flags |= FLAG_CONTROL;
            }
            if self.encrypted {
                flags |= FLAG_ENCRYPTED;
            }

            let wire_payload = if self.encrypted {
                let c = cipher.as_deref_mut().ok_or_else(|| {
                    FrameError::CipherError("encrypted frame requested without cipher".into())
                })?;
                c.encrypt(slice)?
            } else {
                slice.to_vec()
            };

            if wire_payload.len() > MAX_WIRE_FRAME_LEN {
                return Err(FrameError::FrameTooLarge(wire_payload.len()));
            }

            wire.push(self.channel);
            wire.push(flags);
            wire.extend_from_slice(&(wire_payload.len() as u16).to_be_bytes());
            if (flags & FLAG_BULK) == FLAG_FIRST {
                wire.extend_from_slice(&(total_len as u32).to_be_bytes());
            }
            wire.extend_from_slice(&wire_payload);
        }

        Ok(wire)
    }
}

#[derive(Debug)]
struct PartialAssembly {
    is_control: bool,
    encrypted: bool,
    expected_total: usize,
    fragments: usize,
    buf: Vec<u8>,
}

/// Streaming AAP binary frame parser & bounded per-`(channel, is_control)` reassembler.
#[derive(Debug, Default)]
pub struct AapDeframer {
    rx_buf: Vec<u8>,
    rx_pos: usize,
    partials: BTreeMap<(u8, bool), PartialAssembly>,
    total_partial_bytes: usize,
    tls_policy: TlsFramePolicy,
}

impl AapDeframer {
    pub fn new() -> Self {
        Self {
            rx_buf: Vec::with_capacity(32 * 1024),
            rx_pos: 0,
            partials: BTreeMap::new(),
            total_partial_bytes: 0,
            tls_policy: TlsFramePolicy::Unrestricted,
        }
    }

    pub fn set_tls_policy(&mut self, policy: TlsFramePolicy) {
        if self.tls_policy != policy {
            self.tls_policy = policy;
            // Clear any partial fragments from a prior security phase
            self.partials.clear();
            self.total_partial_bytes = 0;
        }
    }

    pub fn tls_policy(&self) -> TlsFramePolicy {
        self.tls_policy
    }

    pub fn unread_len(&self) -> usize {
        self.rx_buf.len().saturating_sub(self.rx_pos)
    }

    pub fn push_bytes(&mut self, bytes: &[u8]) -> Result<(), FrameError> {
        let unread = self.unread_len();
        let new_len = unread.saturating_add(bytes.len());
        if new_len > MAX_RX_BUF_BYTES {
            return Err(FrameError::RxBufferOverflow(new_len));
        }
        if self.rx_pos > 0 && (self.rx_pos >= self.rx_buf.len() || self.rx_buf.len() + bytes.len() > MAX_RX_BUF_BYTES) {
            self.compact_rx_buf();
        }
        self.rx_buf.extend_from_slice(bytes);
        Ok(())
    }

    pub fn clear(&mut self) {
        self.rx_buf.clear();
        self.rx_pos = 0;
        if self.rx_buf.capacity() > 64 * 1024 {
            self.rx_buf.shrink_to(32 * 1024);
        }
        self.partials.clear();
        self.total_partial_bytes = 0;
    }

    fn compact_rx_buf(&mut self) {
        if self.rx_pos == 0 {
            return;
        }
        if self.rx_pos >= self.rx_buf.len() {
            self.rx_buf.clear();
            self.rx_pos = 0;
            if self.rx_buf.capacity() > 64 * 1024 {
                self.rx_buf.shrink_to(32 * 1024);
            }
        } else if self.rx_pos >= 32 * 1024 || self.rx_pos * 2 >= self.rx_buf.len() {
            let rem = self.rx_buf.len() - self.rx_pos;
            self.rx_buf.copy_within(self.rx_pos.., 0);
            self.rx_buf.truncate(rem);
            self.rx_pos = 0;
        }
    }

    fn remove_partial(&mut self, key: (u8, bool)) -> Option<PartialAssembly> {
        let removed = self.partials.remove(&key)?;
        self.total_partial_bytes = self.total_partial_bytes.saturating_sub(removed.buf.len());
        Some(removed)
    }

    /// Pop the next complete reassembled `AapMessage`, or `Ok(None)` if more bytes are needed.
    pub fn next_message(
        &mut self,
        mut cipher: Option<&mut dyn AapCipher>,
    ) -> Result<Option<AapMessage>, FrameError> {
        loop {
            let avail = self.unread_len();
            if avail < 4 {
                self.compact_rx_buf();
                return Ok(None);
            }
            let base = self.rx_pos;
            let channel = self.rx_buf[base];
            let flags = self.rx_buf[base + 1];
            let frame_len =
                u16::from_be_bytes([self.rx_buf[base + 2], self.rx_buf[base + 3]]) as usize;
            if frame_len > MAX_WIRE_FRAME_LEN {
                self.clear();
                return Err(FrameError::FrameTooLarge(frame_len));
            }
            let is_first = (flags & FLAG_FIRST) != 0;
            let is_last = (flags & FLAG_LAST) != 0;
            let is_control = (flags & FLAG_CONTROL) != 0;
            let is_encrypted = (flags & FLAG_ENCRYPTED) != 0;

            let hdr_len = if is_first && !is_last { 8 } else { 4 };
            if avail < hdr_len + frame_len {
                return Ok(None);
            }

            let max_msg_cap = match self.tls_policy {
                TlsFramePolicy::PreTlsControlOnly => MAX_PRE_TLS_MESSAGE_BYTES,
                TlsFramePolicy::Unrestricted | TlsFramePolicy::PostTlsEncryptedOnly => {
                    MAX_MESSAGE_BYTES
                }
            };

            let total_len = if hdr_len == 8 {
                let t = u32::from_be_bytes([
                    self.rx_buf[base + 4],
                    self.rx_buf[base + 5],
                    self.rx_buf[base + 6],
                    self.rx_buf[base + 7],
                ]) as usize;
                if t > max_msg_cap {
                    self.clear();
                    return Err(FrameError::MessageTooLarge(t));
                }
                t
            } else {
                frame_len
            };

            // Enforce framing-level TLS security policy BEFORE decryption or partial buffering!
            match self.tls_policy {
                TlsFramePolicy::PreTlsControlOnly => {
                    if channel != 0 || is_encrypted || !is_control || frame_len > max_msg_cap {
                        self.rx_pos += hdr_len + frame_len;
                        self.compact_rx_buf();
                        return Err(FrameError::PreTlsViolation { channel });
                    }
                }
                TlsFramePolicy::PostTlsEncryptedOnly => {
                    if !is_encrypted {
                        self.rx_pos += hdr_len + frame_len;
                        self.compact_rx_buf();
                        return Err(FrameError::PostTlsPlaintextViolation { channel });
                    }
                }
                TlsFramePolicy::Unrestricted => {}
            }

            let raw_payload = self.rx_buf[base + hdr_len..base + hdr_len + frame_len].to_vec();
            self.rx_pos += hdr_len + frame_len;
            self.compact_rx_buf();

            if !is_first && raw_payload.is_empty() {
                self.remove_partial((channel, is_control));
                return Err(FrameError::EmptyContinuation { channel });
            }

            let plain = if is_encrypted {
                let c = cipher.as_deref_mut().ok_or_else(|| {
                    FrameError::CipherError("received encrypted frame without active cipher".into())
                })?;
                c.decrypt(&raw_payload)?
            } else {
                raw_payload
            };

            let key = (channel, is_control);

            if is_first && is_last {
                if self.partials.contains_key(&key) {
                    self.remove_partial(key);
                    return Err(FrameError::DuplicateFirstFrame { channel });
                }
                if plain.len() > max_msg_cap {
                    return Err(FrameError::MessageTooLarge(plain.len()));
                }
                return Self::finish_message(channel, is_control, is_encrypted, plain).map(Some);
            } else if is_first {
                if self.partials.contains_key(&key) {
                    self.remove_partial(key);
                    return Err(FrameError::DuplicateFirstFrame { channel });
                }
                if self.partials.len() >= MAX_CONCURRENT_PARTIALS {
                    return Err(FrameError::TooManyPartials(self.partials.len() + 1));
                }
                if plain.len() > total_len || total_len > max_msg_cap {
                    return Err(FrameError::LengthMismatch {
                        channel,
                        expected: total_len,
                        actual: plain.len(),
                    });
                }
                let new_total_partial = self.total_partial_bytes.saturating_add(plain.len());
                if new_total_partial > MAX_TOTAL_PARTIAL_BYTES {
                    return Err(FrameError::MessageTooLarge(new_total_partial));
                }
                let mut buf = Vec::with_capacity(total_len.min(64 * 1024));
                buf.extend_from_slice(&plain);
                self.total_partial_bytes = new_total_partial;
                self.partials.insert(
                    key,
                    PartialAssembly {
                        is_control,
                        encrypted: is_encrypted,
                        expected_total: total_len,
                        fragments: 1,
                        buf,
                    },
                );
            } else {
                if plain.is_empty() {
                    self.remove_partial(key);
                    return Err(FrameError::EmptyContinuation { channel });
                }
                if !self.partials.contains_key(&key) {
                    // Distinguish control-flag mismatch against an active partial on same channel
                    if self.partials.contains_key(&(channel, !is_control)) {
                        return Err(FrameError::MixedFragmentControl { channel });
                    }
                    return Err(FrameError::UnexpectedContinuation { channel });
                }
                let (enc_mismatch, ctrl_mismatch, frag_over, msg_over, tot_over, new_len, next_frags) = {
                    let partial = self.partials.get(&key).unwrap();
                    let next_frags = partial.fragments.saturating_add(1);
                    let new_len = partial.buf.len().saturating_add(plain.len());
                    let new_tot = self.total_partial_bytes.saturating_add(plain.len());
                    (
                        partial.encrypted != is_encrypted,
                        partial.is_control != is_control,
                        next_frags > MAX_FRAGMENTS_PER_MSG,
                        new_len > max_msg_cap || new_len > partial.expected_total,
                        new_tot > MAX_TOTAL_PARTIAL_BYTES,
                        new_len,
                        next_frags,
                    )
                };
                if enc_mismatch {
                    self.remove_partial(key);
                    return Err(FrameError::MixedFragmentEncryption { channel });
                }
                if ctrl_mismatch {
                    self.remove_partial(key);
                    return Err(FrameError::MixedFragmentControl { channel });
                }
                if frag_over {
                    self.remove_partial(key);
                    return Err(FrameError::TooManyFragments {
                        channel,
                        count: next_frags,
                    });
                }
                if msg_over {
                    let expected = self.partials.get(&key).map_or(0, |p| p.expected_total);
                    self.remove_partial(key);
                    if new_len > max_msg_cap {
                        return Err(FrameError::MessageTooLarge(new_len));
                    }
                    return Err(FrameError::LengthMismatch {
                        channel,
                        expected,
                        actual: new_len,
                    });
                }
                if tot_over {
                    let over = self.total_partial_bytes.saturating_add(plain.len());
                    self.remove_partial(key);
                    return Err(FrameError::MessageTooLarge(over));
                }

                let partial = self.partials.get_mut(&key).unwrap();
                partial.fragments = next_frags;
                partial.buf.extend_from_slice(&plain);
                self.total_partial_bytes = self.total_partial_bytes.saturating_add(plain.len());

                if is_last {
                    let done = self.remove_partial(key).unwrap();
                    if done.buf.len() != done.expected_total {
                        return Err(FrameError::LengthMismatch {
                            channel,
                            expected: done.expected_total,
                            actual: done.buf.len(),
                        });
                    }
                    return Self::finish_message(channel, done.is_control, done.encrypted, done.buf)
                        .map(Some);
                }
            }
        }
    }

    fn finish_message(
        channel: u8,
        is_control: bool,
        encrypted: bool,
        mut logical: Vec<u8>,
    ) -> Result<AapMessage, FrameError> {
        if logical.len() < 2 {
            return Err(FrameError::ShortPayload {
                channel,
                len: logical.len(),
            });
        }
        let msg_type = u16::from_be_bytes([logical[0], logical[1]]);
        logical.drain(..2);
        Ok(AapMessage {
            channel,
            is_control,
            encrypted,
            msg_type,
            payload: logical,
        })
    }
}
