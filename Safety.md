# Safety Guidelines & `unsafe` Audit

This document details every `unsafe` function and `unsafe` block across `quat_smartcard`, the safety invariants required before execution, and how those invariants are upheld in code.

---

## Summary Table

| File | Item / Block | Kind | Purpose | Key Invariants |
| :--- | :--- | :--- | :--- | :--- |
| `src/packed_buf.rs` | `PackedQuatSlice::set_unchecked` | `pub unsafe fn` + inner `unsafe` | Unchecked 2-bit lane write (`get_unchecked` / `get_unchecked_mut`) | `index < self.len`, `index / 4 < self.storage.len()`, valid 2-bit `Quat` (`00..=11`) |
| `src/packed_buf.rs` | `PackedQuatSlice::get_unchecked` | `pub unsafe fn` + inner `unsafe` | Unchecked 2-bit lane read (`get_unchecked`) | `index < self.len`, `index / 4 < self.storage.len()` |
| `src/packed_buf.rs` | `PackedQuatSlice::read_range` | inner `unsafe` | Calls `self.get_unchecked(idx)` across a checked range | `idx < end <= self.len`, `self.storage.len() >= exact_packed_bytes(self.len)` |
| `src/packed_buf.rs` | `PackedQuatSlice::write_range` | inner `unsafe` | Calls `self.set_unchecked(idx, quats[offset])` across a checked range | `idx < end <= self.len`, `self.storage.len() >= exact_packed_bytes(self.len)` |
| `src/platform.rs` | `MmioEEPROM::new` | `pub unsafe fn` | Constructs an MMIO EEPROM handle from a raw `base_ptr` and `PlatformSpec` | Non-null/valid mapped region for `spec.total_capacity_bytes`, no overlapping mutable aliases during I/O, valid for lifetime |
| `src/platform.rs` | `MmioEEPROM::read_eeprom` | inner `unsafe` | Volatile byte reads (`ptr::read_volatile`) from `base_ptr + addr + i` | `validate_span(addr, dst.len())` passed; `base_ptr` valid and non-null across span |
| `src/platform.rs` | `MmioEEPROM::write_eeprom` | inner `unsafe` | Volatile byte writes (`ptr::write_volatile`) to `base_ptr + addr + i` | `validate_span(addr, src.len())` passed; `base_ptr` valid and non-null across span |
| `src/storage_engine.rs` | `QuatStorageEngine::write_quats_atomic` | inner `unsafe` | Calls `packed_view.set_unchecked(idx, quats[idx])` while packing | `idx < quats.len() == packed_view.len()`, `pack_scratch` sized via `PackedQuatSlice::new` |
| `src/storage_engine.rs` | `QuatStorageEngine::read_latest_quats` | inner `unsafe` | Calls `packed_view.get_unchecked(idx)` while unpacking | `idx < q_len == packed_view.len()`, `packed_out[..used_bytes]` sized via `PackedQuatSlice::new` |

---

## Detailed Block-by-Block Analysis

### 1. `src/packed_buf.rs` — Packed 2-Bit Lane Access

#### `PackedQuatSlice::set_unchecked`
- **What it does:** Computes `byte_idx = index / 4`, `lane = index % 4`, and `shift = (3 - lane) * 2`, masks out the target 2-bit lane (`!(0b11u8 << shift)`), reads the existing byte via `storage.get_unchecked(byte_idx)`, merges `quat.bits() << shift`, and writes the updated byte via `storage.get_unchecked_mut(byte_idx)`.
- **Why `unsafe` is used:** Avoids repeated slice bounds checks inside tight packing/update loops.
- **Required invariants:**
  1. `index < self.len` (logical quaternary symbol index is in bounds).
  2. `index / 4 < self.storage.len()` (target byte is within the backing slice).
  3. `quat` represents a valid 2-bit quaternary state (`00`, `01`, `10`, or `11`).

#### `PackedQuatSlice::get_unchecked`
- **What it does:** Computes `byte_idx = index / 4`, `lane = index % 4`, and `shift = (3 - lane) * 2`, reads `*self.storage.get_unchecked(byte_idx)`, extracts `(raw >> shift) & 0b11`, and converts via `Quat::from_bits_masked(raw)`.
- **Why `unsafe` is used:** Eliminates bounds checking when reading packed symbols in hot paths.
- **Required invariants:**
  1. `index < self.len`.
  2. `index / 4 < self.storage.len()`.

#### `PackedQuatSlice::read_range` and `PackedQuatSlice::write_range`
- **What they do:** Both validate `start`, `count`, `end = start.checked_add(count)`, `end <= self.len`, and output/input slice lengths upfront in safe Rust before looping from `offset = 0` to `count` (`idx = start + offset`) and calling `self.get_unchecked(idx)` or `self.set_unchecked(idx, quats[offset])`.
- **Why `unsafe` is used:** Reuses the unchecked single-lane primitives after bounds and overflow checks have already succeeded.
- **Required invariants:** Because `PackedQuatSlice::new` enforces `storage.len() >= exact_packed_bytes(len)` and the range checks verify `idx < end <= self.len`, `idx / 4` is guaranteed to lie within `self.storage`.

---

### 2. `src/platform.rs` — Raw MMIO EEPROM Access

#### `MmioEEPROM::new`
- **What it does:** Checks `base_ptr.is_null() || spec.total_capacity_bytes == 0` (returning `Err(QuatError::InvalidParameter)` if invalid) and constructs `MmioEEPROM { spec, base_ptr }`.
- **Why `unsafe` is used:** Accepting a raw `*mut u8` pointer for memory-mapped hardware cannot be verified by the Rust borrow checker alone.
- **Required invariants (caller contract):**
  1. `base_ptr` points to valid, properly mapped memory covering at least `spec.total_capacity_bytes` bytes.
  2. No overlapping mutable aliases alias `[base_ptr .. base_ptr + spec.total_capacity_bytes)` during `read_eeprom` or `write_eeprom` calls.
  3. The backing memory region remains valid for the entire lifetime of `MmioEEPROM`.

#### `MmioEEPROM::read_eeprom` and `MmioEEPROM::write_eeprom`
- **What they do:** Each calls `self.spec.validate_span(addr, len)?` first, then loops `i` across `0..len`, computes `self.base_ptr.add(addr + i)`, and performs `core::ptr::read_volatile(src_ptr)` or `core::ptr::write_volatile(dst_ptr, src[i])`.
- **Why `unsafe` is used:** Pointer arithmetic (`ptr::add`) and volatile MMIO reads/writes (`read_volatile` / `write_volatile`) are required so the compiler does not elide or reorder hardware register/EEPROM accesses.
- **Required invariants:** `self.spec.validate_span` confirms `addr + len <= total_capacity_bytes` (without overflow), and `MmioEEPROM::new` guarantees `base_ptr` is valid and non-null across that byte range.

---

### 3. `src/storage_engine.rs` — Atomic Engine Pack/Unpack Loops

#### `QuatStorageEngine::write_quats_atomic`
- **What it does:** After constructing `packed_view` over `pack_scratch[..required_packed]` for `quats.len()`, loops `idx` from `0` to `quats.len()` and calls `packed_view.set_unchecked(idx, quats[idx])`.
- **Why `unsafe` is used:** Avoids per-symbol bounds checks while packing validated `Quat` values into the scratch buffer prior to journal commit.
- **Required invariants:** `idx < quats.len() == packed_view.len()`, and `PackedQuatSlice::new` has already verified `pack_scratch[..required_packed].len() >= exact_packed_bytes(quats.len())`, so `idx / 4` stays strictly within `packed_view.storage`.

#### `QuatStorageEngine::read_latest_quats`
- **What it does:** After constructing `packed_view` over `packed_out[..used_bytes]` for `q_len`, loops `idx` from `0` to `q_len` and sets `out_quats[idx] = packed_view.get_unchecked(idx)`.
- **Why `unsafe` is used:** Avoids repeated bounds checks when unpacking verified journal payload bytes into `out_quats`.
- **Required invariants:** `idx < q_len == packed_view.len()`, and `PackedQuatSlice::new` has verified `packed_out[..used_bytes].len() >= exact_packed_bytes(q_len)`, keeping `idx / 4` strictly within `packed_view.storage`.