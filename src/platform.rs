use crate::error::QuatError;
use crate::packed_buf::PackedQuatSlice;
use crate::smartcard::{DeviceProfile, EepromDevice};

/// Target hardware bus or memory architecture class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardwareBus {
    /// ISO-7816 / internal smartcard or secure-element EEPROM.
    Iso7816Internal,
    /// External I2C serial EEPROM (typically page-constrained).
    I2cEeprom,
    /// External SPI serial EEPROM or NOR flash.
    SpiFlash,
    /// Memory-mapped register or RAM-backed test/emulation target.
    MemoryMapped,
}

/// Hardware capability and constraint descriptor for a target platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlatformSpec {
    pub profile: DeviceProfile,
    pub bus: HardwareBus,
    /// Minimum write/program unit in bytes (1 for byte-addressable EEPROM, >1 for page/word flash).
    pub write_granularity_bytes: usize,
    /// Required address alignment in bytes (1 for unaligned byte access).
    pub required_alignment_bytes: usize,
    /// Total addressable non-volatile capacity in bytes for this target.
    pub total_capacity_bytes: usize,
    /// Whether the target requires explicit erase/page handling before overwrite.
    pub needs_page_aware_writes: bool,
}

impl PlatformSpec {
    pub const fn smartcard_default(total_capacity_bytes: usize) -> Self {
        Self {
            profile: DeviceProfile::SimCard,
            bus: HardwareBus::Iso7816Internal,
            write_granularity_bytes: 1,
            required_alignment_bytes: 1,
            total_capacity_bytes,
            needs_page_aware_writes: false,
        }
    }

    pub const fn i2c_eeprom_32byte_page(total_capacity_bytes: usize) -> Self {
        Self {
            profile: DeviceProfile::RfidTag,
            bus: HardwareBus::I2cEeprom,
            write_granularity_bytes: 32,
            required_alignment_bytes: 1,
            total_capacity_bytes,
            needs_page_aware_writes: true,
        }
    }

    pub const fn mmio_target(total_capacity_bytes: usize, alignment: usize) -> Self {
        Self {
            profile: DeviceProfile::SecurityToken,
            bus: HardwareBus::MemoryMapped,
            write_granularity_bytes: 1,
            required_alignment_bytes: if alignment == 0 { 1 } else { alignment },
            total_capacity_bytes,
            needs_page_aware_writes: false,
        }
    }

    /// Validates whether `[addr .. addr + len)` satisfies alignment and capacity constraints.
    pub const fn validate_span(&self, addr: usize, len: usize) -> Result<(), QuatError> {
        if self.required_alignment_bytes > 1 && (addr % self.required_alignment_bytes) != 0 {
            return Err(QuatError::InvalidParameter);
        }

        let end: usize = match addr.checked_add(len) {
            Some(v) => v,
            None => {
                return Err(QuatError::IndexOutOfBounds {
                    index: usize::MAX,
                    len: self.total_capacity_bytes,
                });
            }
        };

        if end > self.total_capacity_bytes {
            return Err(QuatError::IndexOutOfBounds {
                index: end,
                len: self.total_capacity_bytes,
            });
        }

        Ok(())
    }

    /// Computes how many quaternary symbols fit inside `available_eeprom_bytes`
    /// after reserving `header_bytes` of metadata.
    pub const fn max_quats_in_budget(header_bytes: usize, available_eeprom_bytes: usize) -> usize {
        if available_eeprom_bytes <= header_bytes {
            0
        } else {
            (available_eeprom_bytes - header_bytes).saturating_mul(4)
        }
    }

    /// Computes actual byte savings for `quat_count` symbols on this platform.
    pub const fn packed_bytes_needed(quat_count: usize) -> usize {
        PackedQuatSlice::exact_packed_bytes(quat_count)
    }
}

/// Deterministic RAM-backed EEPROM device for unit tests, simulators, and staging.
pub struct RamBackedEeprom<'a> {
    pub spec: PlatformSpec,
    mem: &'a mut [u8],
}

impl<'a> RamBackedEeprom<'a> {
    pub fn new(spec: PlatformSpec, mem: &'a mut [u8]) -> Result<Self, QuatError> {
        let cap: usize = spec.total_capacity_bytes.min(mem.len());
        if cap == 0 {
            return Err(QuatError::BufferTooSmall {
                required_bytes: 1,
                available_bytes: mem.len(),
            });
        }
        let mut adjusted_spec: PlatformSpec = spec;
        adjusted_spec.total_capacity_bytes = cap;
        Ok(Self {
            spec: adjusted_spec,
            mem: &mut mem[..cap],
        })
    }
}

impl<'a> EepromDevice for RamBackedEeprom<'a> {
    type Error = QuatError;

    fn read_eeprom(&self, addr: usize, dst: &mut [u8]) -> Result<(), Self::Error> {
        self.spec.validate_span(addr, dst.len())?;
        dst.copy_from_slice(&self.mem[addr..addr + dst.len()]);
        Ok(())
    }

    fn write_eeprom(&mut self, addr: usize, src: &[u8]) -> Result<(), Self::Error> {
        self.spec.validate_span(addr, src.len())?;
        self.mem[addr..addr + src.len()].copy_from_slice(src);
        Ok(())
    }
}

/// Direct pointer-backed memory region for bare-metal / MMIO targets in `no_std`.
pub struct MmioEeprom {
    pub spec: PlatformSpec,
    base_ptr: *mut u8,
}

impl MmioEeprom {
    /// Creates a new `MmioEeprom` over a raw hardware address range.
    ///
    /// # Safety
    /// Caller must guarantee:
    /// 1. `base_ptr` is non-null, properly aligned for `spec.required_alignment_bytes`,
    ///    and points to valid mapped memory of at least `spec.total_capacity_bytes` bytes.
    /// 2. No overlapping mutable aliases exist to `[base_ptr .. base_ptr + spec.total_capacity_bytes)`
    ///    during `read_eeprom` or `write_eeprom` calls.
    /// 3. The memory region remains valid for the entire lifetime of `MmioEeprom`.
    pub unsafe fn new(spec: PlatformSpec, base_ptr: *mut u8) -> Result<Self, QuatError> {
        if base_ptr.is_null() || spec.total_capacity_bytes == 0 {
            return Err(QuatError::InvalidParameter);
        }
        Ok(Self { spec, base_ptr })
    }
}

impl EepromDevice for MmioEeprom {
    type Error = QuatError;

    fn read_eeprom(&self, addr: usize, dst: &mut [u8]) -> Result<(), Self::Error> {
        self.spec.validate_span(addr, dst.len())?;
        let mut i: usize = 0;
        while i < dst.len() {
            // SAFETY: `self.spec.validate_span(addr, dst.len())` verified `addr + dst.len() <= total_capacity_bytes`,
            // and `MmioEeprom::new` guarantees `base_ptr` is valid and non-null for that span.
            unsafe {
                let src_ptr: *const u8 = self.base_ptr.add(addr + i) as *const u8;
                dst[i] = core::ptr::read_volatile(src_ptr);
            }
            i += 1;
        }
        Ok(())
    }

    fn write_eeprom(&mut self, addr: usize, src: &[u8]) -> Result<(), Self::Error> {
        self.spec.validate_span(addr, src.len())?;
        let mut i: usize = 0;
        while i < src.len() {
            // SAFETY: `self.spec.validate_span(addr, src.len())` verified `addr + src.len() <= total_capacity_bytes`,
            // and `MmioEeprom::new` guarantees `base_ptr` is valid and non-null for that span.
            unsafe {
                let dst_ptr: *mut u8 = self.base_ptr.add(addr + i);
                core::ptr::write_volatile(dst_ptr, src[i]);
            }
            i += 1;
        }
        Ok(())
    }
}