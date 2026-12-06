//! Minimal, zero-dependency, fuzz-hardened Protocol Buffers (proto2/proto3) wire codec.
//!
//! Designed for clean-room Wireless Android Auto (WPP & AAP) messages on embedded
//! ARMv7 targets with zero external `prost`/`protoc` build overhead and strict
//! bounds checking so malformed peer frames never panic or OOM.

use std::fmt;

pub const WIRE_VARINT: u8 = 0;
pub const WIRE_FIXED64: u8 = 1;
pub const WIRE_LEN: u8 = 2;
pub const WIRE_FIXED32: u8 = 5;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ProtoError {
    Truncated,
    VarintOverflow,
    InvalidTag,
    UnsupportedWireType(u8),
    InvalidUtf8,
    UnexpectedWireType { field: u32, expected: u8, got: u8 },
}

impl fmt::Display for ProtoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated => f.write_str("protobuf buffer truncated"),
            Self::VarintOverflow => f.write_str("protobuf varint exceeded 64 bits"),
            Self::InvalidTag => f.write_str("protobuf field number 0 is invalid"),
            Self::UnsupportedWireType(w) => write!(f, "unsupported protobuf wire type {w}"),
            Self::InvalidUtf8 => f.write_str("protobuf string is not valid UTF-8"),
            Self::UnexpectedWireType {
                field,
                expected,
                got,
            } => write!(
                f,
                "protobuf field {field}: expected wire type {expected}, got {got}"
            ),
        }
    }
}

impl std::error::Error for ProtoError {}

/// Encode signed integer using Protobuf ZigZag (`sint32`).
#[inline]
pub fn zigzag_encode_i32(v: i32) -> u64 {
    u64::from(((v << 1) ^ (v >> 31)) as u32)
}

/// Decode Protobuf ZigZag (`sint32`).
#[inline]
pub fn zigzag_decode_i32(v: u64) -> i32 {
    let n = v as u32;
    ((n >> 1) as i32) ^ -((n & 1) as i32)
}

/// Streaming Protobuf wire encoder backed by a `Vec<u8>`.
#[derive(Debug, Default, Clone)]
pub struct ProtoWriter {
    buf: Vec<u8>,
}

impl ProtoWriter {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }

    pub fn with_capacity(cap: usize) -> Self {
        Self {
            buf: Vec::with_capacity(cap),
        }
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf
    }

    pub fn write_varint_raw(&mut self, mut v: u64) {
        while v >= 0x80 {
            self.buf.push(((v as u8) & 0x7F) | 0x80);
            v >>= 7;
        }
        self.buf.push(v as u8);
    }

    fn write_tag(&mut self, field: u32, wire_type: u8) {
        debug_assert!(
            field > 0 && field <= 536_870_911,
            "protobuf field number out of 29-bit range: {field}"
        );
        let tag = (u64::from(field) << 3) | u64::from(wire_type);
        self.write_varint_raw(tag);
    }

    pub fn write_uint32(&mut self, field: u32, value: u32) {
        self.write_tag(field, WIRE_VARINT);
        self.write_varint_raw(u64::from(value));
    }

    pub fn write_uint64(&mut self, field: u32, value: u64) {
        self.write_tag(field, WIRE_VARINT);
        self.write_varint_raw(value);
    }

    pub fn write_int32(&mut self, field: u32, value: i32) {
        self.write_tag(field, WIRE_VARINT);
        self.write_varint_raw(value as i64 as u64);
    }

    pub fn write_sint32(&mut self, field: u32, value: i32) {
        self.write_tag(field, WIRE_VARINT);
        self.write_varint_raw(zigzag_encode_i32(value));
    }

    pub fn write_bool(&mut self, field: u32, value: bool) {
        self.write_tag(field, WIRE_VARINT);
        self.buf.push(u8::from(value));
    }

    pub fn write_bytes(&mut self, field: u32, data: &[u8]) {
        self.write_tag(field, WIRE_LEN);
        self.write_varint_raw(data.len() as u64);
        self.buf.extend_from_slice(data);
    }

    pub fn write_string(&mut self, field: u32, s: &str) {
        self.write_bytes(field, s.as_bytes());
    }

    pub fn write_message<F>(&mut self, field: u32, f: F)
    where
        F: FnOnce(&mut ProtoWriter),
    {
        let mut sub = ProtoWriter::new();
        f(&mut sub);
        self.write_bytes(field, sub.as_bytes());
    }

    pub fn write_fixed32(&mut self, field: u32, value: u32) {
        self.write_tag(field, WIRE_FIXED32);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_fixed64(&mut self, field: u32, value: u64) {
        self.write_tag(field, WIRE_FIXED64);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }
}

/// Decoded single Protobuf wire field value (zero-copy slice for length-delimited values).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireValue<'a> {
    Varint(u64),
    Fixed64(u64),
    Bytes(&'a [u8]),
    Fixed32(u32),
}

impl<'a> WireValue<'a> {
    pub fn as_u32(self, field: u32) -> Result<u32, ProtoError> {
        match self {
            Self::Varint(v) => Ok(v as u32),
            other => Err(ProtoError::UnexpectedWireType {
                field,
                expected: WIRE_VARINT,
                got: other.wire_type(),
            }),
        }
    }

    pub fn as_u64(self, field: u32) -> Result<u64, ProtoError> {
        match self {
            Self::Varint(v) => Ok(v),
            other => Err(ProtoError::UnexpectedWireType {
                field,
                expected: WIRE_VARINT,
                got: other.wire_type(),
            }),
        }
    }

    pub fn as_i32(self, field: u32) -> Result<i32, ProtoError> {
        match self {
            Self::Varint(v) => Ok(v as i32),
            other => Err(ProtoError::UnexpectedWireType {
                field,
                expected: WIRE_VARINT,
                got: other.wire_type(),
            }),
        }
    }

    pub fn as_sint32(self, field: u32) -> Result<i32, ProtoError> {
        match self {
            Self::Varint(v) => Ok(zigzag_decode_i32(v)),
            other => Err(ProtoError::UnexpectedWireType {
                field,
                expected: WIRE_VARINT,
                got: other.wire_type(),
            }),
        }
    }

    pub fn as_bool(self, field: u32) -> Result<bool, ProtoError> {
        Ok(self.as_u64(field)? != 0)
    }

    pub fn as_bytes(self, field: u32) -> Result<&'a [u8], ProtoError> {
        match self {
            Self::Bytes(b) => Ok(b),
            other => Err(ProtoError::UnexpectedWireType {
                field,
                expected: WIRE_LEN,
                got: other.wire_type(),
            }),
        }
    }

    pub fn as_str(self, field: u32) -> Result<&'a str, ProtoError> {
        std::str::from_utf8(self.as_bytes(field)?).map_err(|_| ProtoError::InvalidUtf8)
    }

    fn wire_type(self) -> u8 {
        match self {
            Self::Varint(_) => WIRE_VARINT,
            Self::Fixed64(_) => WIRE_FIXED64,
            Self::Bytes(_) => WIRE_LEN,
            Self::Fixed32(_) => WIRE_FIXED32,
        }
    }
}

/// Zero-copy Protobuf wire reader over a borrowed byte slice.
pub struct ProtoReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> ProtoReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn is_empty(&self) -> bool {
        self.pos >= self.data.len()
    }

    pub fn read_varint(&mut self) -> Result<u64, ProtoError> {
        let mut out = 0u64;
        let mut shift = 0u32;
        loop {
            let b = *self.data.get(self.pos).ok_or(ProtoError::Truncated)?;
            self.pos += 1;
            if shift == 63 && b > 1 {
                return Err(ProtoError::VarintOverflow);
            }
            out |= u64::from(b & 0x7F) << shift;
            if (b & 0x80) == 0 {
                return Ok(out);
            }
            shift += 7;
            if shift >= 64 {
                return Err(ProtoError::VarintOverflow);
            }
        }
    }

    /// Read the next `(field_number, WireValue)`, or `Ok(None)` at clean EOF.
    pub fn next_field(&mut self) -> Result<Option<(u32, WireValue<'a>)>, ProtoError> {
        if self.pos >= self.data.len() {
            return Ok(None);
        }
        let tag = self.read_varint()?;
        if tag > u64::from(u32::MAX) {
            return Err(ProtoError::InvalidTag);
        }
        let field = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field == 0 || field > 536_870_911 {
            return Err(ProtoError::InvalidTag);
        }
        let value = match wire_type {
            WIRE_VARINT => WireValue::Varint(self.read_varint()?),
            WIRE_FIXED64 => {
                let end = self.pos.checked_add(8).ok_or(ProtoError::Truncated)?;
                let slice = self.data.get(self.pos..end).ok_or(ProtoError::Truncated)?;
                self.pos = end;
                WireValue::Fixed64(u64::from_le_bytes(slice.try_into().unwrap()))
            }
            WIRE_LEN => {
                let len_u64 = self.read_varint()?;
                let len = usize::try_from(len_u64).map_err(|_| ProtoError::Truncated)?;
                let end = self.pos.checked_add(len).ok_or(ProtoError::Truncated)?;
                let slice = self.data.get(self.pos..end).ok_or(ProtoError::Truncated)?;
                self.pos = end;
                WireValue::Bytes(slice)
            }
            WIRE_FIXED32 => {
                let end = self.pos.checked_add(4).ok_or(ProtoError::Truncated)?;
                let slice = self.data.get(self.pos..end).ok_or(ProtoError::Truncated)?;
                self.pos = end;
                WireValue::Fixed32(u32::from_le_bytes(slice.try_into().unwrap()))
            }
            other => return Err(ProtoError::UnsupportedWireType(other)),
        };
        Ok(Some((field, value)))
    }
}
