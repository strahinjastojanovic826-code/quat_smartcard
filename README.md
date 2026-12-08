# `quat_smartcard`

A precision `no_std` Rust library built around **2-bit quaternary logic** (`00`, `01`, `10`, `11` / `0..=3`) for devices with tightly constrained non-volatile memory such as **eSIM chips**, **RFID tags**, **SIM cards**, and **security tokens**.

## Project Structure

```text
quat_smartcard/
├── Cargo.toml
├── README.md
├── src/
│   ├── lib.rs
│   ├── quat.rs
│   ├── packed_buf.rs
│   ├── integrity.rs
│   ├── journal.rs
│   ├── wear.rs
│   ├── apdu.rs
│   ├── platform.rs
│   ├── storage_engine.rs
│   └── telemetry.rs
├── tests/
│   └── proptests.rs
└── examples/
    ├── quaternary_savings_and_slice.rs
    ├── apdu_smartcard_session.rs
    └── platform_journal_and_wear.rs
```

---

## File Responsibilities

| Path | Role & Responsibility |
| :--- | :--- |
| `Cargo.toml` | Crate manifest defining package metadata, `no_std`-compatible configuration, test targets, and example binaries. |
| `README.md` | Project overview, feature list, licensing (`AGPL-3.0` / commercial), usage example, test/benchmark tables, and documentation of practical examples. |
| `src/lib.rs` | Crate root declaring modules, re-exporting public types/APIs, and housing the unit and micro-benchmark test suite (`mod tests`). |
| `src/quat.rs` | Core quaternary (`00`, `01`, `10`, `11`) symbol type (`Quat`), bit-pair/ASCII conversions, packing size/savings math, errors (`QuatError`), and zero-allocation iterator (`QuatIter`). |
| `src/packed_buf.rs` | `PackedQuatSlice` buffer wrapper packing 4 quaternary symbols per byte (2 bits per lane), supporting single-lane updates without disturbing neighbors, range read/write, and ASCII roundtrips. |
| `src/integrity.rs` | Data integrity helpers including `crc8_smbus` checksums and `IntegrityTag` (CRC-8 + CRC-16) for detecting corruption or tampering. |
| `src/journal.rs` | `DualBankCommit` atomic dual-bank commit journal with sequence tracking, scratch-buffer loading, and recovery under power loss or bank corruption. |
| `src/wear.rs` | `WearLeveler`, `EepromSlot`, and `DeviceProfile` (`Esim`, `RfidTag`, `SimCard`, `SecurityToken`) for rotating write slots and tracking slot usage. |
| `src/apdu.rs` | Smartcard APDU parsing and dispatch (`ApduHeader`, `QuatInstruction`, `ResponseApdu`, `dispatch_apdu`, `handle_write_ascii_apdu`) for writing and reading quaternary data. |
| `src/platform.rs` | Hardware platform specifications (`PlatformSpec`) and `RamBackedEeprom` memory abstraction with explicit bounds checks and no heap allocation. |
| `src/storage_engine.rs` | `QuatStorageEngine` coordinating wear leveling, dual-bank journal commits, packing, and integrity verification for atomic quaternary read/write operations. |
| `src/telemetry.rs` | `TelemetryCounters` and `HealthStatus` tracking EEPROM reads/writes, wear advances, device health, and storage savings metrics. |
| `tests/proptests.rs` | Deterministic property-based tests verifying quaternary bijections, packing invariants, storage engine roundtrips, and APDU command flows. |
| `examples/quaternary_savings_and_slice.rs` | Runnable demo showing 75% memory savings math, byte/bit layout, neighbor-safe lane overwrites, and ASCII roundtrips. |
| `examples/apdu_smartcard_session.rs` | Runnable demo simulating APDU write/read commands, symbol offsets, packed reads, and out-of-bounds `SW1`/`SW2` error responses. |
| `examples/platform_journal_and_wear.rs` | Runnable demo exercising `PlatformSpec`, wear-leveled slot rotation, dual-bank commits, integrity tags, and telemetry reporting. |

## Safety & `unsafe` Usage

`quat_smartcard` is `no_std` and uses a small, isolated set of `unsafe` operations in `src/packed_buf.rs`, `src/platform.rs`, and `src/storage_engine.rs` to avoid redundant bounds checks on hot packing/unpacking loops and perform volatile MMIO EEPROM accesses. Every `unsafe` block and `unsafe` function relies on explicit runtime or type-level preconditions (`PackedQuatSlice::new`, `validate_span`, and non-null/lifetime guarantees). See [SAFETY.md](SAFETY.md) for the full audit and invariants.

## 📊 Benchmark

| Test Function | Bench Label | Iterations | Total Time | Avg Time / Iter | What It Verifies | Status |
| :--- | :--- | ---: | ---: | ---: | :--- | :---: |
| `test_01_quat_four_states_and_bit_pairs` | `01_quat_four_states_and_bit_pairs` | 50000 | 5887700 ns | 0.117 ns/iter | Quaternary `00, 01, 10, 11` states and 2-bit pair conversions | `ok` |
| `test_02_seventy_five_percent_savings_math` | `02_seventy_five_percent_savings_math` | 50000 | 1641100 ns | 0.32 ns/iter | 75% memory savings math (2-bit quaternary vs. 8-bit per symbol) | `ok` |
| `test_03_single_byte_four_lane_packing` | `03_single_byte_four_lane_packing` | 25000 | 6428300 ns | 0.257 ns/iter | Packing 4 quaternary symbols into a single byte across 4 lanes | `ok` |
| `test_04_neighbor_lane_isolation_on_overwrite` | `04_neighbor_lane_isolation_on_overwrite` | 25000 | 15411500 ns | 0.616 ns/iter | Overwriting a 2-bit lane without mutating neighboring lanes or bytes | `ok` |
| `test_05_ascii_encode_decode_roundtrip` | `05_ascii_encode_decode_roundtrip` | 10000 | 16356000 ns | 1.635 ns/iter | Roundtrip encoding and decoding between ASCII digits and packed quats | `ok` |
| `test_06_validation_and_bounds_errors` | `06_validation_and_bounds_errors` | 25000 | 4692800 ns | 0.187 ns/iter | Invalid values, buffer capacity checks, and out-of-bounds errors | `ok` |
| `test_07_exact_size_quat_iterator` | `07_exact_size_quat_iterator` | 10000 | 9558600 ns | 0.955 ns/iter | Zero-allocation `Iterator` and `ExactSizeIterator` over packed quats | `ok` |
| `test_08_eeprom_slot_and_wear_leveler` | `08_eeprom_slot_and_wear_leveler` | 10000 | 8016100 ns | 0.801 ns/iter | Device profile slot metadata and round-robin wear leveling | `ok` |
| `test_09_crc8_tamper_detection` | `09_crc8_tamper_detection` | 10000 | 1986900 ns | 0.198 ns/iter | CRC-8 SMBus checksum mismatch detection on tampered payloads | `ok` |
| `test_10_apdu_parse_and_packed_write` | `10_apdu_parse_and_packed_write` | 10000 | 3191800 ns | 0.319 ns/iter | APDU header parsing and packed quaternary write handling | `ok` |
| `test_11_dual_bank_power_loss_recovery` | `11_dual_bank_power_loss_recovery` | 1000 | 6261400 ns | 6.261 ns/iter | Dual-bank commit recovery after simulated bank corruption / power loss | `ok` |
| `test_12_stress_high_volume_quats_and_commits` | `12_stress_high_volume_quats_and_commits` | 250 | 27180300 ns | 108.721 ns/iter | High-volume packing, roundtrip, CRC-8, and repeated journal commits | `ok` |
| `test_13_exact_bounds_and_subranges` | `13_exact_bounds_and_subranges` | 10000 | 6622500 ns | 0.662 ns/iter | Exact byte footprint, tail padding, and subrange read/write bounds | `ok` |
| `test_14_integrity_tag_and_journal_recovery` | `14_integrity_tag_and_journal_recovery` | 2000 | 2800200 ns | 1.400 ns/iter | Integrity tag serialization and empty/corrupted journal recovery | `ok` |
| `test_15_apdu_dispatcher_and_offsets` | `15_apdu_dispatcher_and_offsets` | 10000 | 4266800 ns | 0.426 ns/iter | APDU dispatch with symbol offsets and status responses | `ok` |
| `test_16_wear_storage_engine_and_telemetry` | `16_wear_storage_engine_and_telemetry` | 2000 | 4308000 ns | 2.154 ns/iter | End-to-end storage engine writes, reads, wear state, and telemetry | `ok` |

# With release:

| Test Function | Bench Label | Iterations | Total Time | Avg Time / Iter | What It Verifies | Status |
| :--- | :--- | ---: | ---: | ---: | :--- | :---: |
| `test_01_quat_four_states_and_bit_pairs` | `01_quat_four_states_and_bit_pairs` | 50000 | 100 ns | 0.0 ns/iter | Quaternary `00, 01, 10, 11` states and 2-bit pair conversions | `ok` |
| `test_02_seventy_five_percent_savings_math` | `02_seventy_five_percent_savings_math` | 50000 | 0 ns | 0.0 ns/iter | 75% memory savings math (2-bit quaternary vs. 8-bit per symbol) | `ok` |
| `test_03_single_byte_four_lane_packing` | `03_single_byte_four_lane_packing` | 25000 | 0 ns | 0.0 ns/iter | Packing 4 quaternary symbols into a single byte across 4 lanes | `ok` |
| `test_04_neighbor_lane_isolation_on_overwrite` | `04_neighbor_lane_isolation_on_overwrite` | 25000 | 0 ns | 0.0 ns/iter | Overwriting a 2-bit lane without mutating neighboring lanes or bytes | `ok` |
| `test_05_ascii_encode_decode_roundtrip` | `05_ascii_encode_decode_roundtrip` | 10000 | 0 ns | 0.0 ns/iter | Roundtrip encoding and decoding between ASCII digits and packed quats | `ok` |
| `test_06_validation_and_bounds_errors` | `06_validation_and_bounds_errors` | 25000 | 100 ns | 0.0 ns/iter | Invalid values, buffer capacity checks, and out-of-bounds errors | `ok` |
| `test_07_exact_size_quat_iterator` | `07_exact_size_quat_iterator` | 10000 | 800 ns | 0.0 ns/iter | Zero-allocation `Iterator` and `ExactSizeIterator` over packed quats | `ok` |
| `test_08_eeprom_slot_and_wear_leveler` | `08_eeprom_slot_and_wear_leveler` | 10000 | 352500 ns | 0.35 ns/iter | Device profile slot metadata and round-robin wear leveling | `ok` |
| `test_09_crc8_tamper_detection` | `09_crc8_tamper_detection` | 10000 | 0 ns | 0.0 ns/iter | CRC-8 SMBus checksum mismatch detection on tampered payloads | `ok` |
| `test_10_apdu_parse_and_packed_write` | `10_apdu_parse_and_packed_write` | 10000 | 0 ns | 0.0 ns/iter | APDU header parsing and packed quaternary write handling | `ok` |
| `test_11_dual_bank_power_loss_recovery` | `11_dual_bank_power_loss_recovery` | 1000 | 251400 ns | 0.251 ns/iter | Dual-bank commit recovery after simulated bank corruption / power loss | `ok` |
| `test_12_stress_high_volume_quats_and_commits` | `12_stress_high_volume_quats_and_commits` | 250 | 1278900 ns | 5.115 ns/iter | High-volume packing, roundtrip, CRC-8, and repeated journal commits | `ok` |
| `test_13_exact_bounds_and_subranges` | `13_exact_bounds_and_subranges` | 10000 | 0 ns | 0.0 ns/iter | Exact byte footprint, tail padding, and subrange read/write bounds | `ok` |
| `test_14_integrity_tag_and_journal_recovery` | `14_integrity_tag_and_journal_recovery` | 2000 | 50800 ns | 0.25 ns/iter | Integrity tag serialization and empty/corrupted journal recovery | `ok` |
| `test_15_apdu_dispatcher_and_offsets` | `15_apdu_dispatcher_and_offsets` | 10000 | 176600 ns | 0.17 ns/iter | APDU dispatch with symbol offsets and status responses | `ok` |
| `test_16_wear_storage_engine_and_telemetry` | `16_wear_storage_engine_and_telemetry` | 2000 | 138000 ns | 0.69 ns/iter | End-to-end storage engine writes, reads, wear state, and telemetry | `ok` |

## Features

- **`no_std` compatible:** Zero heap allocations (`alloc` or `std` are not required by the library itself).
- **2-bit quaternary representation:** Models `00`, `01`, `10`, and `11` explicitly with validation against out-of-range values and bit pairs.
- **75% memory savings vs. 8-bit per symbol:** Packs 2 bits per symbol instead of 8 bits per symbol (`6` bits saved per symbol; `4` symbols packed per EEPROM byte).
- **Neighbor-safe lane updates:** Masks and updates only the target 2-bit lane inside an EEPROM byte.
- **Zero-allocation iteration:** `QuatIter` implements `Iterator` and `ExactSizeIterator` over packed quaternary slices.
- **Wear leveling & device traits:** `EepromDevice`, `EepromSlot`, and `WearLeveler` support constrained EEPROM write cycles across hardware profiles (`Esim`, `RfidTag`, `SimCard`, `SecurityToken`).
- **Integrity & power-loss resilience:** Includes `crc8_smbus` and `DualBankCommit` to recover the latest valid bank after incomplete writes or power loss.
- **APDU support:** Provides `ApduHeader`, `QuatInstruction`, and `handle_write_ascii_apdu` for packed smartcard writes.
- **Integrity tags:** Combines CRC-8 and CRC-16 checksums (`IntegrityTag`) alongside `crc8_smbus` for tamper and corruption detection.
- **Platform & EEPROM abstraction:** Configurable `PlatformSpec` profiles and `RamBackedEeprom` with explicit bounds checks and zero heap allocation.
- **Storage engine & telemetry:** `QuatStorageEngine` coordinates wear leveling and dual-bank commits while `TelemetryCounters` tracks I/O stats, health status, and space savings.
- **APDU dispatcher & status responses:** `dispatch_apdu` and `ResponseApdu` handle command routing, symbol offsets, and `SW1`/`SW2` status codes.

## Practical Examples (`examples/`)

This section documents the three runnable practical examples in `examples/` and explains how they execute, how they behave on sample inputs, and what their terminal output demonstrates for the `quat_smartcard` library.

### Overview

| Example Target | Command | Core Modules Exercised | Primary Behavior Demonstrated |
| :--- | :--- | :--- | :--- |
| `quaternary_savings_and_slice` | `cargo run --example quaternary_savings_and_slice` | `quat`, `packed_buf` | 2-bit quaternary (`00, 01, 10, 11`) packing, 75% size reduction, 4-lane byte layout, and neighbor-safe overwrites |
| `apdu_smartcard_session` | `cargo run --example apdu_smartcard_session` | `apdu`, `packed_buf` | APDU command dispatch (`WriteAsciiPacked`, `ReadAsciiQuats`, packed read) with symbol offsets and `SW1`/`SW2` status codes |
| `platform_journal_and_wear` | `cargo run --example platform_journal_and_wear` | `platform`, `storage_engine`, `wear`, `journal`, `integrity`, `telemetry` | Hardware platform profile (`SimCard` / `Iso7816Internal`), wear-leveled slot advancement, integrity tags (`CRC-8` + `CRC-16`), and telemetry tracking |

---

### 1. `quaternary_savings_and_slice`

**Purpose & Execution Flow:**
Demonstrates how quaternary digits (`00`, `01`, `10`, `11`) are packed at 2 bits per symbol instead of 1 byte (8 bits) per symbol, verifies exact byte sizing and bit alignment, and checks that updating a single 2-bit lane leaves adjacent lanes untouched.

**Observed Behavior:**
- Starts from the 16-character ASCII input `"0123321000112233"`, representing 16 quaternary symbols (128 bits if stored as 1 byte per symbol).
- Packs the 16 symbols into **4 bytes** (32 bits total), leaving **0 tail padding bits**, saving **12 bytes** (96 bits, or **75% per symbol**).
- Displays each packed byte in hexadecimal and binary (`byte[0] = 0x1B (0b00011011)`, `byte[1] = 0xE4 (0b11100100)`, `byte[2] = 0x05 (0b00000101)`, `byte[3] = 0xAF (0b10101111)`).
- Performs a targeted overwrite on **lane 5** (`OneZero -> ZeroZero`), keeping neighboring **lane 4** (`OneOne`) and **lane 6** (`ZeroOne`) intact, and decodes the stream back to ASCII (`0123321000112233`).

---

### 2. `apdu_smartcard_session`

**Purpose & Execution Flow:**
Simulates a smartcard APDU command session against a packed quaternary buffer (`PackedQuatSlice`) using `dispatch_apdu`, covering ASCII writes, ASCII reads, packed byte reads, and boundary error reporting.

**Observed Behavior:**
- **Write ASCII (`offset=2, len=4, payload="1230"`):** Parses the header and payload, writes 4 quaternary symbols starting at symbol offset `2`, and returns status `SW1=0x90, SW2=0x00` (success).
- **Read ASCII (`offset=2, len=4`):** Reads back the 4 symbols from offset `2` as ASCII `"1230"` with `SW1=0x90, SW2=0x00`.
- **Read Packed (`len=4`):** Returns the raw packed bytes `[06, C0, 00, 00]` with `SW1=0x90, SW2=0x00`.
- **Bounds Error (`offset=15, len=4`):** Rejects an out-of-range read past buffer capacity and returns error status `SW1=0x6A, SW2=0x86`.

---

### 3. `platform_journal_and_wear`

**Purpose & Execution Flow:**
Exercises the higher-level storage stack on a simulated smartcard platform (`profile=SimCard`, `bus=Iso7816Internal`, `cap=1024 bytes`), combining platform constraints, wear-leveling slot rotation, journaled commits, integrity checksums, and telemetry counters.

**Observed Behavior:**
- Reports platform capacity metrics, including `228 symbols` maximum in a 64-byte budget after accounting for the 7-byte header (`57B` payload).
- Executes two sequential commits (`[COMMIT 1]` writing 6 quats into slot `0`, and `[COMMIT 2]` writing 8 quats into slot `1`), advancing the wear slot counter (`next wear slot=1`, then `next wear slot=2`, `wear_advances=2`).
- Reads back 8 quats from slot `1` (`packed_bytes=2`), producing integrity tag `crc8=0x09, crc16=0x7683` and unpacked sequence `[OneOne, ZeroOne, ZeroOne, ZeroZero, OneZero, OneOne, ZeroOne, ZeroOne]`.
- Reports telemetry state: `reads=1, writes=2, bytes_read=2, bytes_written=4, wear_advances=2, health=Healthy, savings_permille=750 (750=75.0%)`.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_smartcard` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## Import & Usage Example

Add `quat_smartcard` to your `Cargo.toml`:

```toml
[dependencies]
quat_smartcard = "0.2.0"
```

Import and use the core types in your crate:

```rust
use quat_smartcard::integrity::crc8_smbus;
use quat_smartcard::packed_buf::PackedQuatSlice;
use quat_smartcard::quat::{Quat, QuatIter};
use quat_smartcard::wear::{DeviceProfile, EepromSlot, WearLeveler};

fn main() {
    // 16 quaternary symbols = 32 bits (4 bytes) vs. 128 bits (16 bytes) at 1 byte/symbol -> 75% saved.
    let symbols = 16usize;
    let saved_bytes = Quat::bytes_saved_vs_byte_per_symbol(symbols);
    let required_bytes = Quat::packed_bytes_for_quats(symbols);
    assert_eq!(saved_bytes, 12);
    assert_eq!(required_bytes, 4);

    let mut eeprom = [0u8; 8];
    let mut slot = EepromSlot::init(DeviceProfile::Esim, 1, &mut eeprom, symbols, Quat::ZeroZero)
        .expect("valid EEPROM slot");

    slot.quats
        .encode_ascii(b"0001101100011011")
        .expect("valid quaternary ASCII digits");

    let collected: [Quat; 16] = {
        let mut arr = [Quat::ZeroZero; 16];
        for (i, q) in QuatIter::new(&slot.quats).enumerate() {
            arr[i] = q;
        }
        arr
    };
    assert_eq!(collected[2], Quat::OneZero);

    let checksum = crc8_smbus(slot.quats.as_bytes());
    let mut wear = WearLeveler::new(4).expect("non-zero slot count");
    let next_slot = wear.advance().expect("advance wear leveler");
    println!(
        "bytes_used={}, crc=0x{:02X}, next_slot={}",
        slot.eeprom_bytes_used(),
        checksum,
        next_slot
    );
}
```

## Running Tests & Benchmarks

Run the full test suite:

```bash
cargo test
```

Run tests with benchmark output (`println!`) visible in the terminal:

```bash
cargo test -- --nocapture
```

```bash
cargo test --release 
```

```bash
cargo test --release -- --nocapture
```