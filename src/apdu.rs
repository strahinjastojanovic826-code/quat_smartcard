use crate::error::QuatError;
use crate::packed_buf::PackedQuatSlice;
use crate::quat::Quat;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuatInstruction {
    /// Read packed bytes (`INS = 0xB0`).
    ReadPacked = 0xB0,
    /// Read stored quaternary symbols decoded as ASCII '0'..'3' (`INS = 0xB2`).
    ReadAsciiQuats = 0xB2,
    /// Write ASCII '0'..'3' symbols packed at 2 bits per symbol (`INS = 0xD6`).
    WriteAsciiPacked = 0xD6,
    /// Write raw packed bytes (`INS = 0xD8`) into target storage.
    WriteRawPacked = 0xD8,
}

impl QuatInstruction {
    pub const fn from_byte(ins: u8) -> Result<Self, QuatError> {
        match ins {
            0xB0 => Ok(Self::ReadPacked),
            0xB2 => Ok(Self::ReadAsciiQuats),
            0xD6 => Ok(Self::WriteAsciiPacked),
            0xD8 => Ok(Self::WriteRawPacked),
            _ => Err(QuatError::InvalidApdu),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResponseApdu {
    pub sw1: u8,
    pub sw2: u8,
}

impl ResponseApdu {
    pub const OK: Self = Self { sw1: 0x90, sw2: 0x00 };
    pub const WRONG_LENGTH: Self = Self { sw1: 0x67, sw2: 0x00 };
    pub const WRONG_P1_P2: Self = Self { sw1: 0x6A, sw2: 0x86 };
    pub const INS_NOT_SUPPORTED: Self = Self { sw1: 0x6D, sw2: 0x00 };
    pub const CLA_NOT_SUPPORTED: Self = Self { sw1: 0x6E, sw2: 0x00 };
    pub const MEMORY_FAILURE: Self = Self { sw1: 0x65, sw2: 0x81 };
    pub const DATA_CORRUPT: Self = Self { sw1: 0x62, sw2: 0x81 };

    pub const fn from_error(err: QuatError) -> Self {
        match err {
            QuatError::InvalidLength { .. } | QuatError::QuatLengthOverflow { .. } => {
                Self::WRONG_LENGTH
            }
            QuatError::IndexOutOfBounds { .. } | QuatError::InvalidParameter => Self::WRONG_P1_P2,
            QuatError::InvalidApdu => Self::INS_NOT_SUPPORTED,
            QuatError::CrcMismatch { .. } | QuatError::CorruptedBanks => Self::DATA_CORRUPT,
            QuatError::DeviceIoError
            | QuatError::BufferTooSmall { .. }
            | QuatError::NoAvailableSlot => Self::MEMORY_FAILURE,
            QuatError::InvalidQuatValue(_)
            | QuatError::InvalidBitPair(_, _)
            | QuatError::InvalidAsciiDigit(_) => Self { sw1: 0x6A, sw2: 0x80 },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApduHeader {
    pub cla: u8,
    pub ins: QuatInstruction,
    pub p1: u8,
    pub p2: u8,
    pub lc: u8,
}

impl ApduHeader {
    pub const EXPECTED_CLA: u8 = 0x80;

    pub const fn start_quat_offset(&self) -> usize {
        (((self.p1 as u16) << 8) | (self.p2 as u16)) as usize
    }

    pub const fn parse(raw: &[u8]) -> Result<Self, QuatError> {
        if raw.len() < 5 {
            return Err(QuatError::InvalidApdu);
        }

        let cla: u8 = raw[0];
        if cla != Self::EXPECTED_CLA {
            return Err(QuatError::InvalidParameter);
        }

        let ins: QuatInstruction = match QuatInstruction::from_byte(raw[1]) {
            Ok(instruction) => instruction,
            Err(err) => return Err(err),
        };

        Ok(Self {
            cla,
            ins,
            p1: raw[2],
            p2: raw[3],
            lc: raw[4],
        })
    }
}

/// Executes `WriteAsciiPacked` (0xD6) into `target` starting at `header.start_quat_offset()`.
pub fn handle_write_ascii_apdu(
    header: ApduHeader,
    data: &[u8],
    target: &mut PackedQuatSlice<'_>,
) -> Result<ResponseApdu, QuatError> {
    if header.ins != QuatInstruction::WriteAsciiPacked {
        return Err(QuatError::InvalidApdu);
    }

    let expected_len: usize = header.lc as usize;
    if data.len() != expected_len {
        return Err(QuatError::InvalidLength {
            expected: expected_len,
            actual: data.len(),
        });
    }

    let start_quat: usize = header.start_quat_offset();
    let end_quat: usize = start_quat
        .checked_add(data.len())
        .ok_or(QuatError::IndexOutOfBounds {
            index: usize::MAX,
            len: target.len(),
        })?;

    if end_quat > target.len() {
        return Err(QuatError::IndexOutOfBounds {
            index: end_quat,
            len: target.len(),
        });
    }

    let mut idx: usize = 0;
    while idx < data.len() {
        let q: Quat = Quat::from_ascii_digit(data[idx])?;
        target.set(start_quat + idx, q)?;
        idx += 1;
    }

    Ok(ResponseApdu::OK)
}

/// Executes `ReadAsciiQuats` (0xB2) into `out_ascii` starting at `header.start_quat_offset()`.
pub fn handle_read_ascii_apdu(
    header: ApduHeader,
    source: &PackedQuatSlice<'_>,
    out_ascii: &mut [u8],
) -> Result<ResponseApdu, QuatError> {
    if header.ins != QuatInstruction::ReadAsciiQuats {
        return Err(QuatError::InvalidApdu);
    }

    let count: usize = header.lc as usize;
    if out_ascii.len() < count {
        return Err(QuatError::BufferTooSmall {
            required_bytes: count,
            available_bytes: out_ascii.len(),
        });
    }

    let start_quat: usize = header.start_quat_offset();
    let end_quat: usize = start_quat
        .checked_add(count)
        .ok_or(QuatError::IndexOutOfBounds {
            index: usize::MAX,
            len: source.len(),
        })?;

    if end_quat > source.len() {
        return Err(QuatError::IndexOutOfBounds {
            index: end_quat,
            len: source.len(),
        });
    }

    let mut idx: usize = 0;
    while idx < count {
        let q: Quat = source.get(start_quat + idx)?;
        out_ascii[idx] = q.to_ascii_digit();
        idx += 1;
    }

    Ok(ResponseApdu::OK)
}

/// Top-level APDU dispatcher that maps domain errors to `ResponseApdu`.
pub fn dispatch_apdu(
    raw_apdu: &[u8],
    target: &mut PackedQuatSlice<'_>,
    out_buf: &mut [u8],
) -> ResponseApdu {
    if !raw_apdu.is_empty() && raw_apdu[0] != ApduHeader::EXPECTED_CLA {
        return ResponseApdu::CLA_NOT_SUPPORTED;
    }

    let header: ApduHeader = match ApduHeader::parse(raw_apdu) {
        Ok(h) => h,
        Err(e) => return ResponseApdu::from_error(e),
    };

    let payload: &[u8] = &raw_apdu[5..];

    let res: Result<ResponseApdu, QuatError> = match header.ins {
        QuatInstruction::WriteAsciiPacked => handle_write_ascii_apdu(header, payload, target),
        QuatInstruction::ReadAsciiQuats => handle_read_ascii_apdu(header, target, out_buf),
        QuatInstruction::ReadPacked => {
            let packed_slice: &[u8] = target.as_bytes();
            let count: usize = header.lc as usize;
            if count > packed_slice.len() {
                Err(QuatError::InvalidLength {
                    expected: packed_slice.len(),
                    actual: count,
                })
            } else if out_buf.len() < count {
                Err(QuatError::BufferTooSmall {
                    required_bytes: count,
                    available_bytes: out_buf.len(),
                })
            } else {
                out_buf[..count].copy_from_slice(&packed_slice[..count]);
                Ok(ResponseApdu::OK)
            }
        }
        QuatInstruction::WriteRawPacked => {
            let count: usize = header.lc as usize;
            if payload.len() != count {
                Err(QuatError::InvalidLength {
                    expected: count,
                    actual: payload.len(),
                })
            } else {
                let dst: &mut [u8] = target.as_bytes_mut();
                if count > dst.len() {
                    Err(QuatError::BufferTooSmall {
                        required_bytes: count,
                        available_bytes: dst.len(),
                    })
                } else {
                    dst[..count].copy_from_slice(&payload[..count]);
                    Ok(ResponseApdu::OK)
                }
            }
        }
    };

    match res {
        Ok(resp) => resp,
        Err(err) => ResponseApdu::from_error(err),
    }
}