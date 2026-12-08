use crate::error::QuatError;
use crate::quat::Quat;

/// View over a mutable EEPROM/RAM byte slice storing packed quaternary symbols.
/// Bit layout inside each byte (MSB-first lane 0..=3):
/// - lane 0: bits 7..6 (`shift = 6`)
/// - lane 1: bits 5..4 (`shift = 4`)
/// - lane 2: bits 3..2 (`shift = 2`)
/// - lane 3: bits 1..0 (`shift = 0`)
pub struct PackedQuatSlice<'a> {
    storage: &'a mut [u8],
    len: usize,
}

impl<'a> PackedQuatSlice<'a> {
    /// Wraps `storage` for `len` quaternary symbols, verifying byte capacity.
    pub fn new(storage: &'a mut [u8], len: usize) -> Result<Self, QuatError> {
        let required_bytes = Quat::packed_bytes_for_quats(len);
        if storage.len() < required_bytes {
            return Err(QuatError::BufferTooSmall {
                required_bytes,
                available_bytes: storage.len(),
            });
        }
        Ok(Self { storage, len })
    }

    /// Number of addressable quaternary symbols.
    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns the mutable underlying packed EEPROM/RAM bytes used for `self.len` quats.
    #[inline]
    pub fn as_bytes_mut(&mut self) -> &mut [u8] {
        let used: usize = Self::exact_packed_bytes(self.len);
        &mut self.storage[..used]
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Reads the quaternary symbol at `index`.
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index,
                len: self.len,
            });
        }
        let byte_idx = index / 4;
        let lane = index % 4;
        let shift = (3 - lane) * 2;
        let bits = (self.storage[byte_idx] >> shift) & 0b11;
        Ok(Quat::from_bits_masked(bits))
    }

    /// Writes `quat` at `index` without disturbing neighboring 2-bit lanes.
    pub fn set(&mut self, index: usize, quat: Quat) -> Result<(), QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index,
                len: self.len,
            });
        }
        let byte_idx = index / 4;
        let lane = index % 4;
        let shift = (3 - lane) * 2;
        let mask = !(0b11u8 << shift);
        self.storage[byte_idx] = (self.storage[byte_idx] & mask) | (quat.bits() << shift);
        Ok(())
    }

    /// Fills all `len` quaternary symbols with `quat`.
    pub fn fill(&mut self, quat: Quat) -> Result<(), QuatError> {
        for i in 0..self.len {
            self.set(i, quat)?;
        }
        Ok(())
    }

    /// Writes a slice of `Quat` values into the packed buffer.
    pub fn encode_quats(&mut self, quats: &[Quat]) -> Result<(), QuatError> {
        if quats.len() != self.len {
            return Err(QuatError::InvalidLength {
                expected: self.len,
                actual: quats.len(),
            });
        }
        for (i, &q) in quats.iter().enumerate() {
            self.set(i, q)?;
        }
        Ok(())
    }

    /// Reads all packed `Quat` values into `out_quats`.
    pub fn decode_quats(&self, out_quats: &mut [Quat]) -> Result<(), QuatError> {
        if out_quats.len() != self.len {
            return Err(QuatError::InvalidLength {
                expected: self.len,
                actual: out_quats.len(),
            });
        }
        for (i, slot) in out_quats.iter_mut().enumerate() {
            *slot = self.get(i)?;
        }
        Ok(())
    }

    /// Encodes ASCII `'0'..'3'` bytes into packed quaternary storage,
    /// saving 75% of bits compared to 1 byte per symbol.
    pub fn encode_ascii(&mut self, ascii_digits: &[u8]) -> Result<(), QuatError> {
        if ascii_digits.len() != self.len {
            return Err(QuatError::InvalidLength {
                expected: self.len,
                actual: ascii_digits.len(),
            });
        }
        for (i, &ch) in ascii_digits.iter().enumerate() {
            let q = Quat::from_ascii_digit(ch)?;
            self.set(i, q)?;
        }
        Ok(())
    }

    /// Decodes packed quaternary symbols into an ASCII `'0'..'3'` output buffer.
    pub fn decode_ascii(&self, out_ascii: &mut [u8]) -> Result<(), QuatError> {
        if out_ascii.len() != self.len {
            return Err(QuatError::InvalidLength {
                expected: self.len,
                actual: out_ascii.len(),
            });
        }
        for (i, slot) in out_ascii.iter_mut().enumerate() {
            *slot = self.get(i)?.to_ascii_digit();
        }
        Ok(())
    }

    /// Returns the underlying packed EEPROM bytes.
    #[inline]
    pub fn as_bytes(&self) -> &[u8] {
        let used = Quat::packed_bytes_for_quats(self.len);
        &self.storage[..used]
    }

    /// Exact number of packed bytes needed for `quat_count` quaternary symbols (4 quats/byte).
    #[inline]
    pub const fn exact_packed_bytes(quat_count: usize) -> usize {
        quat_count.div_ceil(4)
    }

    /// Number of unused padding bits in the final packed byte (0..=3).
    #[inline]
    pub const fn tail_padding_bits(quat_count: usize) -> usize {
        let rem: usize = quat_count % 4;
        if rem == 0 {
            0
        } else {
            (4 - rem) * 2
        }
    }

    /// Actual byte savings vs storing 1 byte per symbol, accounting for byte ceiling.
    #[inline]
    pub const fn actual_bytes_saved_vs_1byte_per_symbol(quat_count: usize) -> usize {
        let packed: usize = Self::exact_packed_bytes(quat_count);
        quat_count.saturating_sub(packed)
    }

    /// Writes a single quaternary symbol at `index` without bounds or capacity checks.
    ///
    /// # Safety
    /// Caller must guarantee:
    /// 1. `index < self.len`.
    /// 2. `index / 4 < self.storage.len()`.
    /// 3. `quat` is a valid 2-bit `Quat` (`0b00..=0b11`).
    #[inline]
    pub unsafe fn set_unchecked(&mut self, index: usize, quat: Quat) {
        // SAFETY: Caller guarantees `index < self.len` and `index / 4 < self.storage.len()`,
        // so `byte_idx` is strictly within `self.storage` bounds.
        unsafe {
            let byte_idx: usize = index / 4;
            let lane: usize = index % 4;
            let shift: usize = (3 - lane) * 2;
            let mask: u8 = !(0b11u8 << shift);
            let current: u8 = *self.storage.get_unchecked(byte_idx);
            let updated: u8 = (current & mask) | (quat.bits() << shift);
            *self.storage.get_unchecked_mut(byte_idx) = updated;
        }
    }

    /// Reads a single quaternary symbol at `index` without bounds checks.
    ///
    /// # Safety
    /// Caller must guarantee:
    /// 1. `index < self.len`.
    /// 2. `index / 4 < self.storage.len()`.
    #[inline]
    pub unsafe fn get_unchecked(&self, index: usize) -> Quat {
        // SAFETY: Caller guarantees `index < self.len` and `index / 4 < self.storage.len()`,
        // so `byte_idx` is strictly within `self.storage` bounds.
        unsafe {
            let byte_idx: usize = index / 4;
            let lane: usize = index % 4;
            let shift: usize = (3 - lane) * 2;
            let raw: u8 = (*self.storage.get_unchecked(byte_idx) >> shift) & 0b11;
            Quat::from_bits_masked(raw)
        }
    }

    /// Copies a sub-range `[start..start + count)` of quaternary symbols into `out_quats`.
    pub fn read_range(&self, start: usize, count: usize, out_quats: &mut [Quat]) -> Result<(), QuatError> {
        if out_quats.len() != count {
            return Err(QuatError::InvalidLength {
                expected: count,
                actual: out_quats.len(),
            });
        }

        let end: usize = start.checked_add(count).ok_or(QuatError::IndexOutOfBounds {
            index: usize::MAX,
            len: self.len,
        })?;

        if end > self.len {
            return Err(QuatError::IndexOutOfBounds {
                index: end,
                len: self.len,
            });
        }

        let mut offset: usize = 0;
        while offset < count {
            let idx: usize = start + offset;
            // SAFETY: `idx < end <= self.len` is verified above, and `PackedQuatSlice::new`
            // guarantees `self.storage.len() >= exact_packed_bytes(self.len)`.
            let q: Quat = unsafe { self.get_unchecked(idx) };
            out_quats[offset] = q;
            offset += 1;
        }

        Ok(())
    }

    /// Writes `quats` starting at `start` with strict boundary and overflow checks.
    pub fn write_range(&mut self, start: usize, quats: &[Quat]) -> Result<(), QuatError> {
        let count: usize = quats.len();
        let end: usize = start.checked_add(count).ok_or(QuatError::IndexOutOfBounds {
            index: usize::MAX,
            len: self.len,
        })?;

        if end > self.len {
            return Err(QuatError::IndexOutOfBounds {
                index: end,
                len: self.len,
            });
        }

        let mut offset: usize = 0;
        while offset < count {
            let idx: usize = start + offset;
            // SAFETY: `idx < end <= self.len` is verified above, and `PackedQuatSlice::new`
            // guarantees `self.storage.len() >= exact_packed_bytes(self.len)`.
            unsafe {
                self.set_unchecked(idx, quats[offset]);
            }
            offset += 1;
        }

        Ok(())
    }
    
}