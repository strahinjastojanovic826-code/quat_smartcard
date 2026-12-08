#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuatError {
    /// Input value is outside the 2-bit quaternary domain (0..=3).
    InvalidQuatValue(u8),
    /// Bit pair contains values outside 0 or 1.
    InvalidBitPair(u8, u8),
    /// ASCII character is not one of '0', '1', '2', '3'.
    InvalidAsciiDigit(u8),
    /// Requested symbol index exceeds capacity.
    IndexOutOfBounds { index: usize, len: usize },
    /// Target or scratch slice is too small to hold the required packed bytes.
    BufferTooSmall { required_bytes: usize, available_bytes: usize },
    /// Source, destination, or command payload length is invalid.
    InvalidLength { expected: usize, actual: usize },
    /// Symbol count exceeds u16::MAX protocol/header capacity.
    QuatLengthOverflow { max_quats: usize, actual_quats: usize },
    /// APDU command parameter (CLA, INS, P1, P2) is invalid or unsupported.
    InvalidParameter,
    /// No active or writable wear-leveled slot is available.
    NoAvailableSlot,
    /// Stored checksum/integrity tag does not match computed value.
    CrcMismatch { expected: u16, actual: u16 },
    /// Both dual-bank slots lack valid headers or integrity tags.
    CorruptedBanks,
    /// Underlying EEPROM hardware driver returned an error.
    DeviceIoError,
    /// APDU command header or frame is malformed.
    InvalidApdu,
}