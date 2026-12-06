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

use std::collections::BTreeMap;
use std::fmt;

pub const FLAG_FIRST: u8 = 0x01;
pub const FLAG_LAST: u8 = 0x02;
pub const FLAG_BULK: u8 = FLAG_FIRST | FLAG_LAST;
pub const FLAG_CONTROL: u8 = 0x04;
pub const FLAG_ENCRYPTED: u8 = 0x08;

/// Standard AAP maximum unfragmented logical chunk size per frame (16 KiB).
pub const MAX_FRAME_PAYLOAD: usize = 16 * 1024;
/// Hard cap on a single reassembled AAP logical message (1 MiB, prevents OOM from corrupt frames).
pub const MAX_MESSAGE_BYTES: usize = 1024 * 1024;
/// Maximum encrypted single-frame length on the wire (16 KiB + generous TLS record overhead).
pub const MAX_WIRE_FRAME_LEN: usize = MAX_FRAME_PAYLOAD + 2048;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    FrameTooLarge(usize),
    MessageTooLarge(usize),
    UnexpectedContinuation { channel: u8 },
    MixedFragmentEncryption { channel: u8 },
    CipherError(String),
    ShortPayload { channel: u8, len: usize },
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FrameTooLarge(n) => write!(f, "AAP wire frame length {n} exceeds {MAX_WIRE_FRAME_LEN}"),
            Self::MessageTooLarge(n) => write!(f, "AAP reassembled message {n} exceeds {MAX_MESSAGE_BYTES}"),
            Self::UnexpectedContinuation { channel } => {
                write!(f, "AAP continuation frame on channel {channel} without prior FIRST")
            }
            Self::MixedFragmentEncryption { channel } => {
                write!(
                    f,
                    "AAP continuation frame on channel {channel} mismatched encryption flag"
                )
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
/// Completes a 1-RTT mock TLS handshake (`"MOCK_TLS_CLIENT_HELLO"` <-> `"MOCK_TLS_SERVER_HELLO"`).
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
    pub fn new(channel: u8, is_control: bool, encrypted: bool, msg_type: u16, payload: Vec<u8>) -> Self {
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
        let chunk_lim = max_chunk.clamp(16, MAX_FRAME_PAYLOAD);
        let mut logical = Vec::with_capacity(2 + self.payload.len());
        logical.extend_from_slice(&self.msg_type.to_be_bytes());
        logical.extend_from_slice(&self.payload);

        if logical.len() > MAX_MESSAGE_BYTES {
            return Err(FrameError::MessageTooLarge(logical.len()));
        }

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
    buf: Vec<u8>,
}

/// Streaming AAP binary frame parser & per-channel multi-frame reassembler.
#[derive(Debug, Default)]
pub struct AapDeframer {
    rx_buf: Vec<u8>,
    partials: BTreeMap<u8, PartialAssembly>,
}

impl AapDeframer {
    pub fn new() -> Self {
        Self {
            rx_buf: Vec::with_capacity(32 * 1024),
            partials: BTreeMap::new(),
        }
    }

    pub fn push_bytes(&mut self, bytes: &[u8]) {
        self.rx_buf.extend_from_slice(bytes);
    }

    pub fn clear(&mut self) {
        self.rx_buf.clear();
        self.partials.clear();
    }

    /// Pop the next complete reassembled `AapMessage`, or `Ok(None)` if more bytes are needed.
    pub fn next_message(
        &mut self,
        mut cipher: Option<&mut dyn AapCipher>,
    ) -> Result<Option<AapMessage>, FrameError> {
        loop {
            if self.rx_buf.len() < 4 {
                return Ok(None);
            }
            let channel = self.rx_buf[0];
            let flags = self.rx_buf[1];
            let frame_len = u16::from_be_bytes([self.rx_buf[2], self.rx_buf[3]]) as usize;
            if frame_len > MAX_WIRE_FRAME_LEN {
                self.rx_buf.clear();
                return Err(FrameError::FrameTooLarge(frame_len));
            }
            let is_first = (flags & FLAG_FIRST) != 0;
            let is_last = (flags & FLAG_LAST) != 0;
            let is_control = (flags & FLAG_CONTROL) != 0;
            let is_encrypted = (flags & FLAG_ENCRYPTED) != 0;

            let hdr_len = if is_first && !is_last { 8 } else { 4 };
            if self.rx_buf.len() < hdr_len + frame_len {
                return Ok(None);
            }

            let total_len = if hdr_len == 8 {
                let t = u32::from_be_bytes([
                    self.rx_buf[4],
                    self.rx_buf[5],
                    self.rx_buf[6],
                    self.rx_buf[7],
                ]) as usize;
                if t > MAX_MESSAGE_BYTES {
                    self.rx_buf.clear();
                    return Err(FrameError::MessageTooLarge(t));
                }
                t
            } else {
                frame_len
            };

            let raw_payload = self.rx_buf[hdr_len..hdr_len + frame_len].to_vec();
            self.rx_buf.drain(..hdr_len + frame_len);

            let plain = if is_encrypted {
                let c = cipher.as_deref_mut().ok_or_else(|| {
                    FrameError::CipherError("received encrypted frame without active cipher".into())
                })?;
                c.decrypt(&raw_payload)?
            } else {
                raw_payload
            };

            if is_first && is_last {
                // Single unfragmented frame — clear any stale partial on this channel
                self.partials.remove(&channel);
                return Self::finish_message(channel, is_control, is_encrypted, plain).map(Some);
            } else if is_first {
                let mut buf = Vec::with_capacity(total_len.min(64 * 1024));
                buf.extend_from_slice(&plain);
                self.partials.insert(
                    channel,
                    PartialAssembly {
                        is_control,
                        encrypted: is_encrypted,
                        expected_total: total_len,
                        buf,
                    },
                );
            } else {
                let Some(partial) = self.partials.get_mut(&channel) else {
                    return Err(FrameError::UnexpectedContinuation { channel });
                };
                if partial.encrypted != is_encrypted {
                    self.partials.remove(&channel);
                    return Err(FrameError::MixedFragmentEncryption { channel });
                }
                if partial.buf.len().saturating_add(plain.len()) > MAX_MESSAGE_BYTES {
                    let over = partial.buf.len().saturating_add(plain.len());
                    self.partials.remove(&channel);
                    return Err(FrameError::MessageTooLarge(over));
                }
                partial.buf.extend_from_slice(&plain);
                if is_last {
                    let done = self.partials.remove(&channel).unwrap();
                    let _ = done.expected_total;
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
