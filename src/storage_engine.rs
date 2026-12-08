use crate::error::QuatError;
use crate::journal::DualBankCommit;
use crate::packed_buf::PackedQuatSlice;
use crate::quat::Quat;
use crate::smartcard::EepromDevice;
use crate::telemetry::TelemetryCounters;
use crate::wear::WearLeveler;

/// Coordinates wear-leveled slot selection (`WearLeveler`) with atomic dual-bank
/// persistence (`DualBankCommit`) and 2-bit quaternary packing (`00, 01, 10, 11`).
pub struct QuatStorageEngine {
    pub wear: WearLeveler,
    pub max_quats_per_slot: usize,
    pub region_base_addr: usize,
    pub slot_stride_bytes: usize,
}

impl QuatStorageEngine {
    /// Creates a new storage engine where each wear-leveled slot holds a full
    /// `DualBankCommit` pair (Bank A + Bank B) with zero address overlap.
    pub fn new(
        region_base_addr: usize,
        slot_count: u16,
        max_quats_per_slot: usize,
    ) -> Result<Self, QuatError> {
        let wear: WearLeveler = WearLeveler::new(slot_count)?;
        let bank_bytes: usize = DualBankCommit::bank_footprint_bytes(max_quats_per_slot);
        let slot_stride_bytes: usize = bank_bytes.checked_mul(2).ok_or(QuatError::IndexOutOfBounds {
            index: usize::MAX,
            len: max_quats_per_slot,
        })?;

        Ok(Self {
            wear,
            max_quats_per_slot,
            region_base_addr,
            slot_stride_bytes,
        })
    }

    /// Builds a `DualBankCommit` descriptor for the currently active wear-leveled slot.
    fn active_bank_commit(&self) -> Result<DualBankCommit, QuatError> {
        let rel_slot_addr: usize = self.wear.current_slot_addr(self.slot_stride_bytes)?;
        let slot_base: usize = self
            .region_base_addr
            .checked_add(rel_slot_addr)
            .ok_or(QuatError::IndexOutOfBounds {
                index: usize::MAX,
                len: self.slot_stride_bytes,
            })?;

        let bank_footprint: usize = DualBankCommit::bank_footprint_bytes(self.max_quats_per_slot);
        let bank_a_addr: usize = slot_base;
        let bank_b_addr: usize = slot_base
            .checked_add(bank_footprint)
            .ok_or(QuatError::IndexOutOfBounds {
                index: usize::MAX,
                len: bank_footprint,
            })?;

        DualBankCommit::new(bank_a_addr, bank_b_addr, self.max_quats_per_slot)
    }

    /// Packs `quats` (`00, 01, 10, 11`) into `pack_scratch`, atomically commits to the
    /// active slot's dual-bank journal, advances wear leveling, and updates telemetry.
    pub fn write_quats_atomic<D: EepromDevice>(
        &mut self,
        dev: &mut D,
        quats: &[Quat],
        pack_scratch: &mut [u8],
        telemetry: &mut TelemetryCounters,
    ) -> Result<u8, QuatError> {
        if quats.len() > self.max_quats_per_slot {
            let err: QuatError = QuatError::InvalidLength {
                expected: self.max_quats_per_slot,
                actual: quats.len(),
            };
            telemetry.record_error(err);
            return Err(err);
        }

        let required_packed: usize = PackedQuatSlice::exact_packed_bytes(quats.len());
        if pack_scratch.len() < required_packed {
            let err: QuatError = QuatError::BufferTooSmall {
                required_bytes: required_packed,
                available_bytes: pack_scratch.len(),
            };
            telemetry.record_error(err);
            return Err(err);
        }

        let mut packed_view: PackedQuatSlice<'_> =
            match PackedQuatSlice::new(&mut pack_scratch[..required_packed], quats.len()) {
                Ok(v) => v,
                Err(err) => {
                    telemetry.record_error(err);
                    return Err(err);
                }
            };

        let mut idx: usize = 0;
        while idx < quats.len() {
            // SAFETY: `idx < quats.len() == packed_view.len()`, and `PackedQuatSlice::new`
            // verified `pack_scratch[..required_packed].len() >= exact_packed_bytes(quats.len())`,
            // so `idx / 4` is strictly within `packed_view.storage`.
            unsafe {
                packed_view.set_unchecked(idx, quats[idx]);
            }
            idx += 1;
        }

        let mut commit: DualBankCommit = match self.active_bank_commit() {
            Ok(c) => c,
            Err(err) => {
                telemetry.record_error(err);
                return Err(err);
            }
        };

        let seq: u8 = match commit.commit_packed(dev, quats.len(), &pack_scratch[..required_packed]) {
            Ok(s) => s,
            Err(err) => {
                telemetry.record_error(err);
                return Err(err);
            }
        };

        if let Err(err) = self.wear.advance() {
            telemetry.record_error(err);
            return Err(err);
        }

        telemetry.record_write(required_packed, quats.len());
        telemetry.record_wear_advance();
        Ok(seq)
    }

    /// Loads the newest valid quaternary sequence from the active slot's dual banks
    /// and unpacks `Quat` symbols (`00, 01, 10, 11`) into `out_quats`.
    pub fn read_latest_quats<D: EepromDevice>(
        &mut self,
        dev: &D,
        out_quats: &mut [Quat],
        packed_out: &mut [u8],
        scratch_a: &mut [u8],
        scratch_b: &mut [u8],
        telemetry: &mut TelemetryCounters,
    ) -> Result<usize, QuatError> {
        let mut commit: DualBankCommit = match self.active_bank_commit() {
            Ok(c) => c,
            Err(err) => {
                telemetry.record_error(err);
                return Err(err);
            }
        };

        let q_len: usize = match commit.load_latest_with_scratch(
            dev,
            packed_out,
            scratch_a,
            scratch_b,
        ) {
            Ok(len) => len,
            Err(err) => {
                telemetry.record_error(err);
                return Err(err);
            }
        };

        if out_quats.len() < q_len {
            let err: QuatError = QuatError::BufferTooSmall {
                required_bytes: q_len,
                available_bytes: out_quats.len(),
            };
            telemetry.record_error(err);
            return Err(err);
        }

        let used_bytes: usize = PackedQuatSlice::exact_packed_bytes(q_len);
        let packed_view: PackedQuatSlice<'_> =
            match PackedQuatSlice::new(&mut packed_out[..used_bytes], q_len) {
                Ok(v) => v,
                Err(err) => {
                    telemetry.record_error(err);
                    return Err(err);
                }
            };

        let mut idx: usize = 0;
        while idx < q_len {
            // SAFETY: `idx < q_len == packed_view.len()`, and `PackedQuatSlice::new`
            // guarantees `packed_out[..used_bytes].len() >= exact_packed_bytes(q_len)`,
            // so `idx / 4` is strictly within `packed_view.storage`.
            out_quats[idx] = unsafe { packed_view.get_unchecked(idx) };
            idx += 1;
        }

        telemetry.record_read(used_bytes, q_len);
        Ok(q_len)
    }
}