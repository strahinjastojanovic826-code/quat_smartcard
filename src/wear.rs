use crate::error::QuatError;

/// Rotating wear-leveling cursor across `slot_count` identical logical slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WearLeveler {
    pub slot_count: u16,
    pub current_slot: u16,
    pub write_count: u32,
}

impl WearLeveler {
    pub const fn new(slot_count: u16) -> Result<Self, QuatError> {
        if slot_count == 0 {
            return Err(QuatError::NoAvailableSlot);
        }

        Ok(Self {
            slot_count,
            current_slot: 0,
            write_count: 0,
        })
    }

    /// Computes the byte offset for `slot_id` given a fixed `slot_stride_bytes`.
    pub const fn slot_base_addr(&self, slot_id: u16, slot_stride_bytes: usize) -> Result<usize, QuatError> {
        if slot_id >= self.slot_count {
            return Err(QuatError::IndexOutOfBounds {
                index: slot_id as usize,
                len: self.slot_count as usize,
            });
        }

        match (slot_id as usize).checked_mul(slot_stride_bytes) {
            Some(addr) => Ok(addr),
            None => Err(QuatError::IndexOutOfBounds {
                index: usize::MAX,
                len: self.slot_count as usize,
            }),
        }
    }

    /// Returns the base EEPROM address of the currently active slot.
    pub const fn current_slot_addr(&self, slot_stride_bytes: usize) -> Result<usize, QuatError> {
        self.slot_base_addr(self.current_slot, slot_stride_bytes)
    }

    /// Advances to the next slot in round-robin order and increments total wear writes.
    pub fn advance(&mut self) -> Result<u16, QuatError> {
        if self.slot_count == 0 {
            return Err(QuatError::NoAvailableSlot);
        }

        self.current_slot = (self.current_slot + 1) % self.slot_count;
        self.write_count = self.write_count.saturating_add(1);
        Ok(self.current_slot)
    }
}