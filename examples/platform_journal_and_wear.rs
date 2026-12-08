use quat_smartcard::integrity::IntegrityTag;
use quat_smartcard::packed_buf::PackedQuatSlice;
use quat_smartcard::platform::{PlatformSpec, RamBackedEeprom};
use quat_smartcard::quat::Quat;
use quat_smartcard::storage_engine::QuatStorageEngine;
use quat_smartcard::telemetry::TelemetryCounters;

fn main() {
    println!("=== Example 3: Platform Spec, Wear Leveling, Dual-Bank & Telemetry ===");

    let spec = PlatformSpec::smartcard_default(1024);
    println!(
        "Platform spec        : profile={:?}, bus={:?}, cap={} bytes",
        spec.profile, spec.bus, spec.total_capacity_bytes
    );
    println!(
        "Max quats in 64B     : {} symbols (after 7B header -> {}B payload)",
        PlatformSpec::max_quats_in_budget(7, 64),
        64 - 7
    );

    let mut mem = [0u8; 1024];
    let mut dev = RamBackedEeprom::new(spec, &mut mem).expect("failed to init RamBackedEeprom");

    let slot_count: u16 = 3;
    let max_quats_per_slot: usize = 12;
    let mut engine = QuatStorageEngine::new(0, slot_count, max_quats_per_slot)
        .expect("failed to init QuatStorageEngine");
    let mut telemetry = TelemetryCounters::new();
    let mut pack_scratch = [0u8; 8];

    let batch_1 = [
        Quat::ZeroZero,
        Quat::ZeroOne,
        Quat::OneZero,
        Quat::OneOne,
        Quat::ZeroOne,
        Quat::OneOne,
    ];
    let batch_2 = [
        Quat::OneOne,
        Quat::OneZero,
        Quat::ZeroOne,
        Quat::ZeroZero,
        Quat::OneZero,
        Quat::OneOne,
        Quat::ZeroZero,
        Quat::ZeroOne,
    ];

    let slot_before_1 = engine.wear.current_slot;
    let seq_1 = engine
        .write_quats_atomic(&mut dev, &batch_1, &mut pack_scratch, &mut telemetry)
        .expect("commit 1 failed");
    println!(
        "[COMMIT 1] wrote {} quats into slot {} (seq={}), next wear slot={}",
        batch_1.len(),
        slot_before_1,
        seq_1,
        engine.wear.current_slot
    );

    let slot_before_2 = engine.wear.current_slot;
    let seq_2 = engine
        .write_quats_atomic(&mut dev, &batch_2, &mut pack_scratch, &mut telemetry)
        .expect("commit 2 failed");
    println!(
        "[COMMIT 2] wrote {} quats into slot {} (seq={}), next wear slot={}",
        batch_2.len(),
        slot_before_2,
        seq_2,
        engine.wear.current_slot
    );

    // Read back from slot_before_2
    engine.wear.current_slot = slot_before_2;
    let mut unpacked = [Quat::ZeroZero; 12];
    let mut packed_out = [0u8; 8];
    let mut scratch_a = [0u8; 8];
    let mut scratch_b = [0u8; 8];
    let loaded_len = engine
        .read_latest_quats(
            &dev,
            &mut unpacked,
            &mut packed_out,
            &mut scratch_a,
            &mut scratch_b,
            &mut telemetry,
        )
        .expect("read_latest_quats failed");

    let used_bytes = PackedQuatSlice::exact_packed_bytes(loaded_len);
    let tag = IntegrityTag::compute(&packed_out[..used_bytes]);

    println!(
        "[READBACK] slot={}, loaded={} quats, packed_bytes={}, tag=(crc8=0x{:02X}, crc16=0x{:04X})",
        slot_before_2, loaded_len, used_bytes, tag.crc8, tag.crc16
    );
    println!("Unpacked quats       : {:?}", &unpacked[..loaded_len]);
    println!(
        "[TELEMETRY] reads={}, writes={}, bytes_read={}, bytes_written={}, wear_advances={}, health={:?}, savings_permille={} (750=75.0%)",
        telemetry.eeprom_reads,
        telemetry.eeprom_writes,
        telemetry.bytes_read,
        telemetry.bytes_written,
        telemetry.wear_advances,
        telemetry.health_status(),
        TelemetryCounters::savings_permille(8)
    );
}