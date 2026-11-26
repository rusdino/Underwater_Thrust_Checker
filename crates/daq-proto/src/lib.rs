#![no_std]

use cobs::DecodeError;
use crc::{Crc, CRC_32_ISO_HDLC};
use serde::{de::DeserializeOwned, Deserialize, Serialize};

/// Current wire protocol version checked on every decoded envelope.
pub const PROTOCOL_VERSION: u8 = 1;

/// Maximum wire frame size in bytes, including the trailing `0x00` COBS delimiter.
pub const MAX_FRAME_BYTES: usize = 128;

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);
const CRC_LEN: usize = 4;

/// Top-level versioned wire envelope carrying a request or response payload.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Envelope<T> {
    pub version: u8,
    pub seq: u16,
    pub payload: T,
}

/// Health status reported for the HX711 load cell ADC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SensorStatus {
    Ok,
    Timeout,
    RailStuck,
}

/// Firmware-level operational errors returned in `Response::Error`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DaqError {
    SensorTimeout,
    SensorRailStuck,
    InvalidWeight,
    InsufficientAdcDelta,
    CalibrationNotStarted,
    FlashStorageError,
    ProtocolVersionMismatch,
    Busy,
}

/// Host -> ESP32 commands.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Command {
    Ping,
    GetInfo,
    Tare,
    CalReadZero,
    CalCommitLoad { known_weight_kg: f32 },
    CalCancel,
    SetStreaming { enabled: bool },
    ReadSnapshot,
}

/// ESP32 -> Host responses and unsolicited stream samples.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Response {
    Pong {
        uptime_ms: u64,
    },
    Info {
        cal_factor_counts_per_gf: f32,
        tare_offset_raw: i32,
        streaming: bool,
        sensor_status: SensorStatus,
        latest_raw_gf: f32,
        latest_filtered_gf: f32,
        cal_persisted: bool,
    },
    TareOk {
        new_offset_raw: i32,
        cal_factor_counts_per_gf: f32,
    },
    CalZeroReady {
        raw_zero_baseline: i32,
    },
    CalCommitted {
        cal_factor_counts_per_gf: f32,
        raw_zero_baseline: i32,
        raw_loaded: i32,
        verify_kgf: f32,
        verify_gf: f32,
    },
    CalCancelled,
    StreamState {
        enabled: bool,
    },
    StreamSample {
        time_ms: u64,
        raw_kgf: f32,
        filtered_kgf: f32,
        filtered_gf: f32,
    },
    Snapshot {
        avg_kgf: f32,
        avg_gf: f32,
        std_dev_gf: f32,
    },
    Error(DaqError),
}

/// Wire framing, integrity, and deserialization errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodecError {
    BufferTooSmall,
    SerializeFailed,
    CobsFailed,
    CrcMismatch,
    DeserializeFailed,
    VersionMismatch(u8),
}

/// Encodes `env` as `COBS(postcard(env) || crc32_ieee_le) || 0x00` into `out`.
///
/// Returns the total encoded frame length in bytes (including trailing `0x00`).
pub fn encode_frame<T: Serialize>(
    env: &Envelope<T>,
    out: &mut [u8; MAX_FRAME_BYTES],
) -> Result<usize, CodecError> {
    let mut raw_buf = [0u8; MAX_FRAME_BYTES];

    let msg_len = postcard::to_slice(env, &mut raw_buf[..MAX_FRAME_BYTES - CRC_LEN])
        .map_err(|e| match e {
            postcard::Error::SerializeBufferFull => CodecError::BufferTooSmall,
            _ => CodecError::SerializeFailed,
        })?
        .len();

    let crc = CRC32.checksum(&raw_buf[..msg_len]);
    let raw_len = msg_len + CRC_LEN;
    raw_buf[msg_len..raw_len].copy_from_slice(&crc.to_le_bytes());

    let cobs_len = cobs::try_encode(&raw_buf[..raw_len], &mut out[..MAX_FRAME_BYTES - 1])
        .map_err(|_| CodecError::BufferTooSmall)?;

    out[cobs_len] = 0x00;
    Ok(cobs_len + 1)
}

/// Decodes a single COBS frame body (excluding the trailing `0x00` delimiter),
/// verifies its trailing 4-byte little-endian IEEE CRC-32, deserializes the
/// `Envelope<T>`, and checks `PROTOCOL_VERSION`.
pub fn decode_frame<T: DeserializeOwned>(
    cobs_body_without_zero: &[u8],
) -> Result<Envelope<T>, CodecError> {
    if cobs_body_without_zero.is_empty() || cobs_body_without_zero.contains(&0x00) {
        return Err(CodecError::CobsFailed);
    }

    let mut raw_buf = [0u8; MAX_FRAME_BYTES];
    let report = cobs::decode(cobs_body_without_zero, &mut raw_buf).map_err(|e| match e {
        DecodeError::TargetBufTooSmall => CodecError::BufferTooSmall,
        DecodeError::EmptyFrame | DecodeError::InvalidFrame { .. } => CodecError::CobsFailed,
    })?;

    if report.parsed_size() != cobs_body_without_zero.len() {
        return Err(CodecError::CobsFailed);
    }

    let raw_len = report.frame_size();
    if raw_len < CRC_LEN {
        return Err(CodecError::DeserializeFailed);
    }

    let payload_len = raw_len - CRC_LEN;
    let (payload_bytes, crc_bytes) = raw_buf[..raw_len].split_at(payload_len);
    let expected_crc = CRC32.checksum(payload_bytes);
    let actual_crc = u32::from_le_bytes([crc_bytes[0], crc_bytes[1], crc_bytes[2], crc_bytes[3]]);
    if actual_crc != expected_crc {
        return Err(CodecError::CrcMismatch);
    }

    let (env, trailing) = postcard::take_from_bytes::<Envelope<T>>(payload_bytes)
        .map_err(|_| CodecError::DeserializeFailed)?;
    if !trailing.is_empty() {
        return Err(CodecError::DeserializeFailed);
    }

    if env.version != PROTOCOL_VERSION {
        return Err(CodecError::VersionMismatch(env.version));
    }

    Ok(env)
}

/// Fixed-buffer streaming COBS + CRC-32 frame decoder with zero heap allocation.
///
/// Accumulates non-zero bytes up to `MAX_FRAME_BYTES`. Oversized bursts enter an
/// overflow-discard state until the next `0x00` delimiter, where
/// `Err(CodecError::BufferTooSmall)` is emitted and state resets cleanly.
pub struct FrameDecoder {
    buf: [u8; MAX_FRAME_BYTES],
    len: usize,
    overflowed: bool,
}

impl FrameDecoder {
    /// Creates an empty `FrameDecoder` ready to receive wire bytes.
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_FRAME_BYTES],
            len: 0,
            overflowed: false,
        }
    }

    /// Feeds one byte from the serial stream.
    ///
    /// Returns `Some(Ok(env))` when a complete valid frame ends at `0x00`,
    /// `Some(Err(err))` when a delimited frame fails validation or overflowed,
    /// and `None` while accumulating or skipping empty `0x00` delimiters.
    pub fn push_byte<T: DeserializeOwned>(
        &mut self,
        byte: u8,
    ) -> Option<Result<Envelope<T>, CodecError>> {
        if byte == 0x00 {
            if self.overflowed {
                self.overflowed = false;
                self.len = 0;
                return Some(Err(CodecError::BufferTooSmall));
            }
            if self.len == 0 {
                return None;
            }
            let frame_len = self.len;
            self.len = 0;
            return Some(decode_frame(&self.buf[..frame_len]));
        }

        if self.overflowed {
            return None;
        }

        if self.len >= self.buf.len() {
            self.overflowed = true;
            self.len = 0;
            return None;
        }

        self.buf[self.len] = byte;
        self.len += 1;
        None
    }
}

impl Default for FrameDecoder {
    fn default() -> Self {
        Self::new()
    }
}
