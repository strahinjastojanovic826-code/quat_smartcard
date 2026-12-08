use crate::error::QuatError;
use crate::packed_buf::PackedQuatSlice;

/// Overall diagnostic health classification for the quaternary storage subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HealthStatus {
    /// No integrity, I/O, or bank-corruption anomalies observed.
    Healthy,
    /// Non-fatal anomalies observed (e.g., CRC mismatch or single bank recovery).
    Degraded,
    /// Critical storage failure (e.g., both banks corrupted or repeated I/O faults).
    Critical,
}

/// Non-intrusive `no_std` diagnostic and telemetry counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TelemetryCounters {
    pub eeprom_reads: u64,
    pub eeprom_writes: u64,
    pub bytes_read: u64,
    pub bytes_written: u64,
    pub quats_encoded: u64,
    pub quats_decoded: u64,
    pub crc_mismatches: u32,
    pub corrupted_bank_events: u32,
    pub io_errors: u32,
    pub apdu_errors: u32,
    pub wear_advances: u32,
    pub last_error_code: u16,
}

impl TelemetryCounters {
    pub const fn new() -> Self {
        Self {
            eeprom_reads: 0,
            eeprom_writes: 0,
            bytes_read: 0,
            bytes_written: 0,
            quats_encoded: 0,
            quats_decoded: 0,
            crc_mismatches: 0,
            corrupted_bank_events: 0,
            io_errors: 0,
            apdu_errors: 0,
            wear_advances: 0,
            last_error_code: 0,
        }
    }

    pub fn record_read(&mut self, byte_count: usize, quat_count: usize) {
        self.eeprom_reads = self.eeprom_reads.saturating_add(1);
        self.bytes_read = self.bytes_read.saturating_add(byte_count as u64);
        self.quats_decoded = self.quats_decoded.saturating_add(quat_count as u64);
    }

    pub fn record_write(&mut self, byte_count: usize, quat_count: usize) {
        self.eeprom_writes = self.eeprom_writes.saturating_add(1);
        self.bytes_written = self.bytes_written.saturating_add(byte_count as u64);
        self.quats_encoded = self.quats_encoded.saturating_add(quat_count as u64);
    }

    pub fn record_wear_advance(&mut self) {
        self.wear_advances = self.wear_advances.saturating_add(1);
    }

    pub fn record_error(&mut self, err: QuatError) {
        match err {
            QuatError::CrcMismatch { .. } => {
                self.crc_mismatches = self.crc_mismatches.saturating_add(1);
                self.last_error_code = 0x01;
            }
            QuatError::CorruptedBanks | QuatError::NoAvailableSlot => {
                self.corrupted_bank_events = self.corrupted_bank_events.saturating_add(1);
                self.last_error_code = 0x02;
            }
            QuatError::DeviceIoError | QuatError::BufferTooSmall { .. } => {
                self.io_errors = self.io_errors.saturating_add(1);
                self.last_error_code = 0x03;
            }
            QuatError::InvalidApdu
            | QuatError::InvalidParameter
            | QuatError::InvalidLength { .. }
            | QuatError::QuatLengthOverflow { .. }
            | QuatError::IndexOutOfBounds { .. }
            | QuatError::InvalidQuatValue(_)
            | QuatError::InvalidBitPair(_, _)
            | QuatError::InvalidAsciiDigit(_) => {
                self.apdu_errors = self.apdu_errors.saturating_add(1);
                self.last_error_code = 0x04;
            }
        }
    }

    pub const fn health_status(&self) -> HealthStatus {
        if self.corrupted_bank_events > 0 || self.io_errors >= 3 {
            HealthStatus::Critical
        } else if self.crc_mismatches > 0 || self.io_errors > 0 || self.apdu_errors > 0 {
            HealthStatus::Degraded
        } else {
            HealthStatus::Healthy
        }
    }

    /// Returns space savings vs 1 byte per symbol in permille (0..=1000; 750 = 75.0%).
    pub const fn savings_permille(quat_count: usize) -> u16 {
        if quat_count == 0 {
            return 0;
        }
        let raw_bytes: usize = quat_count;
        let packed_bytes: usize = PackedQuatSlice::exact_packed_bytes(quat_count);
        let saved_bytes: usize = raw_bytes.saturating_sub(packed_bytes);
        ((saved_bytes.saturating_mul(1000)) / raw_bytes) as u16
    }

    pub fn reset_transient_errors(&mut self) {
        self.crc_mismatches = 0;
        self.corrupted_bank_events = 0;
        self.io_errors = 0;
        self.apdu_errors = 0;
        self.last_error_code = 0;
    }
}