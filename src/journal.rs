use crate::error::QuatError;
use crate::integrity::IntegrityTag;
use crate::packed_buf::PackedQuatSlice;
use crate::smartcard::EepromDevice;

pub const MAGIC_BANK: u8 = 0x51; // 'Q'

/// 7-byte bank header:
/// - [0]: MAGIC_BANK (0x51)
/// - [1]: monotonic sequence counter (`seq`)
/// - [2..4]: `quat_len` as big-endian `u16`
/// - [4..7]: `IntegrityTag` (`crc8` + big-endian `crc16`) over packed payload bytes
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BankHeader {
    pub magic: u8,
    pub seq: u8,
    pub quat_len: u16,
    pub tag: IntegrityTag,
}

impl BankHeader {
    pub const SIZE: usize = 7;

    pub const fn to_bytes(self) -> [u8; Self::SIZE] {
        let len_hi: u8 = ((self.quat_len >> 8) & 0xFF) as u8;
        let len_lo: u8 = (self.quat_len & 0xFF) as u8;
        let tag_bytes: [u8; 3] = self.tag.to_bytes();
        [
            self.magic,
            self.seq,
            len_hi,
            len_lo,
            tag_bytes[0],
            tag_bytes[1],
            tag_bytes[2],
        ]
    }

    pub const fn from_bytes(buf: [u8; Self::SIZE]) -> Self {
        let quat_len: u16 = ((buf[2] as u16) << 8) | (buf[3] as u16);
        let tag: IntegrityTag = IntegrityTag::from_bytes([buf[4], buf[5], buf[6]]);
        Self {
            magic: buf[0],
            seq: buf[1],
            quat_len,
            tag,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DualBankCommit {
    pub bank_a_addr: usize,
    pub bank_b_addr: usize,
    pub max_quats: usize,
    pub last_seq: u8,
}

impl DualBankCommit {
    pub const fn bank_footprint_bytes(max_quats: usize) -> usize {
        BankHeader::SIZE + PackedQuatSlice::exact_packed_bytes(max_quats)
    }

    pub const fn new(
        bank_a_addr: usize,
        bank_b_addr: usize,
        max_quats: usize,
    ) -> Result<Self, QuatError> {
        if max_quats > (u16::MAX as usize) {
            return Err(QuatError::QuatLengthOverflow {
                max_quats: u16::MAX as usize,
                actual_quats: max_quats,
            });
        }

        Ok(Self {
            bank_a_addr,
            bank_b_addr,
            max_quats,
            last_seq: 0,
        })
    }

    fn read_bank_if_valid<D: EepromDevice>(
        &self,
        dev: &D,
        addr: usize,
        out_packed: &mut [u8],
    ) -> Result<Option<(u8, usize)>, QuatError> {
        let max_packed: usize = PackedQuatSlice::exact_packed_bytes(self.max_quats);
        if out_packed.len() < max_packed {
            return Err(QuatError::BufferTooSmall {
                required_bytes: max_packed,
                available_bytes: out_packed.len(),
            });
        }

        let mut hdr_bytes: [u8; BankHeader::SIZE] = [0u8; BankHeader::SIZE];
        dev.read_eeprom(addr, &mut hdr_bytes)
            .map_err(|_| QuatError::DeviceIoError)?;

        let hdr: BankHeader = BankHeader::from_bytes(hdr_bytes);
        if hdr.magic != MAGIC_BANK {
            return Ok(None);
        }

        let q_len: usize = hdr.quat_len as usize;
        if q_len > self.max_quats {
            return Ok(None);
        }

        let used_bytes: usize = PackedQuatSlice::exact_packed_bytes(q_len);
        dev.read_eeprom(addr + BankHeader::SIZE, &mut out_packed[..used_bytes])
            .map_err(|_| QuatError::DeviceIoError)?;

        let actual_tag: IntegrityTag = IntegrityTag::compute(&out_packed[..used_bytes]);
        if actual_tag != hdr.tag {
            return Ok(None);
        }

        Ok(Some((hdr.seq, q_len)))
    }

    /// Commits payload first, then writes the valid header last so an interrupted write
    /// leaves either the previous valid bank intact or an invalid header on the target bank.
    pub fn commit_packed<D: EepromDevice>(
        &mut self,
        dev: &mut D,
        quat_len: usize,
        packed_src: &[u8],
    ) -> Result<u8, QuatError> {
        let allowed_max: usize = self.max_quats.min(u16::MAX as usize);
        if quat_len > allowed_max {
            return Err(QuatError::InvalidLength {
                expected: allowed_max,
                actual: quat_len,
            });
        }

        let used_bytes: usize = PackedQuatSlice::exact_packed_bytes(quat_len);
        if packed_src.len() < used_bytes {
            return Err(QuatError::BufferTooSmall {
                required_bytes: used_bytes,
                available_bytes: packed_src.len(),
            });
        }

        let next_seq: u8 = self.last_seq.wrapping_add(1);
        let target_addr: usize = if (next_seq % 2) == 1 {
            self.bank_a_addr
        } else {
            self.bank_b_addr
        };

        let tag: IntegrityTag = IntegrityTag::compute(&packed_src[..used_bytes]);
        let hdr: BankHeader = BankHeader {
            magic: MAGIC_BANK,
            seq: next_seq,
            quat_len: quat_len as u16,
            tag,
        };

        dev.write_eeprom(target_addr + BankHeader::SIZE, &packed_src[..used_bytes])
            .map_err(|_| QuatError::DeviceIoError)?;
        dev.write_eeprom(target_addr, &hdr.to_bytes())
            .map_err(|_| QuatError::DeviceIoError)?;

        self.last_seq = next_seq;
        Ok(next_seq)
    }

    /// Loads the newest valid bank using caller-supplied scratch buffers `scratch_a` and `scratch_b`.
    pub fn load_latest_with_scratch<D: EepromDevice>(
        &mut self,
        dev: &D,
        out_packed: &mut [u8],
        scratch_a: &mut [u8],
        scratch_b: &mut [u8],
    ) -> Result<usize, QuatError> {
        let max_packed: usize = PackedQuatSlice::exact_packed_bytes(self.max_quats);
        if out_packed.len() < max_packed {
            return Err(QuatError::BufferTooSmall {
                required_bytes: max_packed,
                available_bytes: out_packed.len(),
            });
        }
        if scratch_a.len() < max_packed {
            return Err(QuatError::BufferTooSmall {
                required_bytes: max_packed,
                available_bytes: scratch_a.len(),
            });
        }
        if scratch_b.len() < max_packed {
            return Err(QuatError::BufferTooSmall {
                required_bytes: max_packed,
                available_bytes: scratch_b.len(),
            });
        }

        let valid_a: Option<(u8, usize)> =
            self.read_bank_if_valid(dev, self.bank_a_addr, &mut scratch_a[..max_packed])?;
        let valid_b: Option<(u8, usize)> =
            self.read_bank_if_valid(dev, self.bank_b_addr, &mut scratch_b[..max_packed])?;

        match (valid_a, valid_b) {
            (Some((seq_a, len_a)), Some((seq_b, len_b))) => {
                let a_is_newer: bool = seq_a.wrapping_sub(seq_b) < 128;
                if a_is_newer {
                    let used: usize = PackedQuatSlice::exact_packed_bytes(len_a);
                    out_packed[..used].copy_from_slice(&scratch_a[..used]);
                    self.last_seq = seq_a;
                    Ok(len_a)
                } else {
                    let used: usize = PackedQuatSlice::exact_packed_bytes(len_b);
                    out_packed[..used].copy_from_slice(&scratch_b[..used]);
                    self.last_seq = seq_b;
                    Ok(len_b)
                }
            }
            (Some((seq_a, len_a)), None) => {
                let used: usize = PackedQuatSlice::exact_packed_bytes(len_a);
                out_packed[..used].copy_from_slice(&scratch_a[..used]);
                self.last_seq = seq_a;
                Ok(len_a)
            }
            (None, Some((seq_b, len_b))) => {
                let used: usize = PackedQuatSlice::exact_packed_bytes(len_b);
                out_packed[..used].copy_from_slice(&scratch_b[..used]);
                self.last_seq = seq_b;
                Ok(len_b)
            }
            (None, None) => Err(QuatError::CorruptedBanks),
        }
    }

    /// Recovery helper when both banks are corrupted: formats bank A with a clean empty/default
    /// payload so subsequent `commit_packed` calls can resume cleanly.
    pub fn recover_empty<D: EepromDevice>(&mut self, dev: &mut D) -> Result<(), QuatError> {
        let zero_hdr: [u8; BankHeader::SIZE] = [0u8; BankHeader::SIZE];
        dev.write_eeprom(self.bank_a_addr, &zero_hdr)
            .map_err(|_| QuatError::DeviceIoError)?;
        dev.write_eeprom(self.bank_b_addr, &zero_hdr)
            .map_err(|_| QuatError::DeviceIoError)?;

        let empty_tag: IntegrityTag = IntegrityTag::compute(&[]);
        let initial_hdr: BankHeader = BankHeader {
            magic: MAGIC_BANK,
            seq: 1,
            quat_len: 0,
            tag: empty_tag,
        };
        dev.write_eeprom(self.bank_a_addr, &initial_hdr.to_bytes())
            .map_err(|_| QuatError::DeviceIoError)?;

        self.last_seq = 1;
        Ok(())
    }
}