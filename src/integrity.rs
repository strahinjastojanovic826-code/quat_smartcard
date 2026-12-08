use crate::crc::crc8_smbus;

/// Combined integrity tag for stronger error detection than CRC-8 alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntegrityTag {
    pub crc8: u8,
    pub crc16: u16,
}

impl IntegrityTag {
    /// Computes CRC-8 (SMBus) and CRC-16 (CCITT-FALSE, poly 0x1021, init 0xFFFF)
    /// over a byte slice in a `no_std` environment.
    pub const fn compute(data: &[u8]) -> Self {
        Self {
            crc8: crc8_smbus(data),
            crc16: crc16_ccitt(data),
        }
    }

    pub const fn to_bytes(self) -> [u8; 3] {
        let hi: u8 = ((self.crc16 >> 8) & 0xFF) as u8;
        let lo: u8 = (self.crc16 & 0xFF) as u8;
        [self.crc8, hi, lo]
    }

    pub const fn from_bytes(buf: [u8; 3]) -> Self {
        let crc16: u16 = ((buf[1] as u16) << 8) | (buf[2] as u16);
        Self {
            crc8: buf[0],
            crc16,
        }
    }
}

/// Deterministic CRC-16/CCITT-FALSE over bytes in `no_std` environments.
pub const fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    let mut i: usize = 0;

    while i < data.len() {
        crc ^= (data[i] as u16) << 8;
        let mut bit: u8 = 0;
        while bit < 8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        i += 1;
    }

    crc
}