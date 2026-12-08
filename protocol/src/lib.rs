#![no_std]

use cobs::{decode_in_place, encode};
use crc::{Crc, CRC_16_IBM_3740};
use serde::{Deserialize, Serialize};

pub const SYNC_BYTE: u8 = 0xA5;
pub const SCHEMA_VERSION: u8 = 0x01;
pub const MAX_FRAME_LEN: usize = 256;

const CRC16: Crc<u16> = Crc::<u16>::new(&CRC_16_IBM_3740);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum NodeId {
    Companion = 0x01,
    FlightController = 0x02,
    GnssMag = 0x03,
    TofLidar = 0x04,
    Camera = 0x05,
    ElrsRx = 0x06,
    Sim = 0x07,
    Broadcast = 0xFF,
}

impl NodeId {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0x01 => Some(Self::Companion),
            0x02 => Some(Self::FlightController),
            0x03 => Some(Self::GnssMag),
            0x04 => Some(Self::TofLidar),
            0x05 => Some(Self::Camera),
            0x06 => Some(Self::ElrsRx),
            0x07 => Some(Self::Sim),
            0xFF => Some(Self::Broadcast),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModuleKind {
    FlightController,
    GnssMag,
    TofLidar,
    GlobalShutterCamera,
    ElrsReceiver,
    Simulator,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum UniversalMsg {
    CapabilityAnnounce {
        kind: ModuleKind,
        fw_major: u8,
        fw_minor: u8,
        rate_hz: u16,
    },
    Heartbeat {
        uptime_ms: u32,
        armed: bool,
    },
    ImuSample {
        timestamp_us: u64,
        accel_mps2: [f32; 3],
        gyro_rps: [f32; 3],
        temp_c: f32,
    },
    GnssFix {
        timestamp_us: u64,
        lat_deg: f64,
        lon_deg: f64,
        alt_m: f32,
        vel_ned_mps: [f32; 3],
        hdop: f32,
        num_sats: u8,
    },
    MagSample {
        timestamp_us: u64,
        mag_ut: [f32; 3],
    },
    TofRange {
        timestamp_us: u64,
        range_m: f32,
        signal_quality: u8,
    },
    RcChannels {
        timestamp_us: u64,
        channels: [u16; 16],
        link_quality: u8,
        failsafe: bool,
    },
    OffboardSetpoint {
        timestamp_us: u64,
        vel_ned_mps: [f32; 3],
        yaw_rate_rps: f32,
        arm_request: bool,
    },
    AttitudeRateCmd {
        roll_rps: f32,
        pitch_rps: f32,
        yaw_rps: f32,
        thrust_norm: f32,
        arm: bool,
    },
    MotorOutputs {
        dshot: [u16; 4],
        armed: bool,
    },
    FcTelemetry {
        timestamp_us: u64,
        attitude_rpy_rad: [f32; 3],
        rates_rps: [f32; 3],
        battery_mv: u16,
        armed: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    BufferTooSmall,
    SerializeError,
    DeserializeError,
    InvalidHeader,
    UnsupportedSchema,
    CobsError,
    CrcMismatch,
}

#[derive(Debug, Clone)]
pub struct Frame {
    pub src: NodeId,
    pub dst: NodeId,
    pub seq: u16,
    pub msg: UniversalMsg,
}

/// Encode a `Frame` into `out` as COBS-encoded bytes followed by a `0x00` delimiter.
/// Returns the total number of bytes written to `out`.
pub fn encode_frame(frame: &Frame, out: &mut [u8]) -> Result<usize, FrameError> {
    let mut raw = [0u8; MAX_FRAME_LEN];
    raw[0] = SYNC_BYTE;
    raw[1] = SCHEMA_VERSION;
    raw[2] = frame.src as u8;
    raw[3] = frame.dst as u8;
    let seq_bytes = frame.seq.to_le_bytes();
    raw[4] = seq_bytes[0];
    raw[5] = seq_bytes[1];

    let msg_slice = postcard::to_slice(&frame.msg, &mut raw[6..MAX_FRAME_LEN - 2])
        .map_err(|_| FrameError::SerializeError)?;
    let msg_len = msg_slice.len();
    let payload_end = 6 + msg_len;

    let crc = CRC16.checksum(&raw[..payload_end]);
    let crc_bytes = crc.to_le_bytes();
    raw[payload_end] = crc_bytes[0];
    raw[payload_end + 1] = crc_bytes[1];
    let raw_len = payload_end + 2;

    if out.len() < cobs::max_encoding_length(raw_len) + 1 {
        return Err(FrameError::BufferTooSmall);
    }

    let encoded_len = encode(&raw[..raw_len], out);
    out[encoded_len] = 0x00;
    Ok(encoded_len + 1)
}

/// Decode a COBS-encoded frame (with or without trailing `0x00` delimiter).
/// Mutates `buf` in place during COBS decoding.
pub fn decode_frame(buf: &mut [u8]) -> Result<Frame, FrameError> {
    let trimmed_len = if buf.last() == Some(&0x00) {
        buf.len().saturating_sub(1)
    } else {
        buf.len()
    };

    if trimmed_len == 0 {
        return Err(FrameError::InvalidHeader);
    }

    let raw_len = decode_in_place(&mut buf[..trimmed_len]).map_err(|_| FrameError::CobsError)?;
    if raw_len < 8 {
        return Err(FrameError::InvalidHeader);
    }

    let raw = &buf[..raw_len];
    if raw[0] != SYNC_BYTE {
        return Err(FrameError::InvalidHeader);
    }
    if raw[1] != SCHEMA_VERSION {
        return Err(FrameError::UnsupportedSchema);
    }

    let src = NodeId::from_u8(raw[2]).ok_or(FrameError::InvalidHeader)?;
    let dst = NodeId::from_u8(raw[3]).ok_or(FrameError::InvalidHeader)?;
    let seq = u16::from_le_bytes([raw[4], raw[5]]);

    let crc_offset = raw_len - 2;
    let expected_crc = u16::from_le_bytes([raw[crc_offset], raw[crc_offset + 1]]);
    let actual_crc = CRC16.checksum(&raw[..crc_offset]);
    if expected_crc != actual_crc {
        return Err(FrameError::CrcMismatch);
    }

    let msg: UniversalMsg =
        postcard::from_bytes(&raw[6..crc_offset]).map_err(|_| FrameError::DeserializeError)?;

    Ok(Frame { src, dst, seq, msg })
}
