use quat_smartcard::apdu::{dispatch_apdu, ApduHeader, QuatInstruction, ResponseApdu};
use quat_smartcard::integrity::IntegrityTag;
use quat_smartcard::packed_buf::PackedQuatSlice;
use quat_smartcard::platform::{PlatformSpec, RamBackedEeprom};
use quat_smartcard::quat::Quat;
use quat_smartcard::storage_engine::QuatStorageEngine;
use quat_smartcard::telemetry::{HealthStatus, TelemetryCounters};

fn next_prng(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z: u64 = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

#[test]
fn proptest_01_quat_bijection_and_bit_pairs() {
    let mut rng: u64 = 0x1234_5678_9ABC_DEF0;

    for _ in 0..5_000 {
        let r: u64 = next_prng(&mut rng);
        let q_val: u8 = (r & 0b11) as u8;
        let q = Quat::from_u8(q_val).unwrap();
        assert_eq!(q.bits(), q_val);

        let (msb, lsb) = q.to_bit_pair();
        assert!(msb <= 1 && lsb <= 1);
        assert_eq!(Quat::from_bit_pair(msb, lsb).unwrap(), q);

        let digit = q.to_ascii_digit();
        assert!((b'0'..=b'3').contains(&digit));
        assert_eq!(Quat::from_ascii_digit(digit).unwrap(), q);

        let invalid_val: u8 = 4 + (((r >> 8) as u8) % 250);
        assert!(Quat::from_u8(invalid_val).is_err());
    }
}

#[test]
fn proptest_02_packed_slice_invariants_and_savings() {
    let mut rng: u64 = 0xCAFE_BABE_1357_2468;

    for _ in 0..2_000 {
        let r: u64 = next_prng(&mut rng);
        let quat_len: usize = 1 + ((r as usize) % 64);
        let required_bytes: usize = PackedQuatSlice::exact_packed_bytes(quat_len);

        assert_eq!(required_bytes, quat_len.div_ceil(4));
        assert!(PackedQuatSlice::tail_padding_bits(quat_len) <= 6);
        assert_eq!(
            PackedQuatSlice::actual_bytes_saved_vs_1byte_per_symbol(quat_len),
            quat_len.saturating_sub(required_bytes)
        );

        let mut storage = [0u8; 16];
        let mut slice = PackedQuatSlice::new(&mut storage, quat_len).unwrap();
        let mut expected = [Quat::ZeroZero; 64];

        let mut i: usize = 0;
        while i < quat_len {
            let step_r: u64 = next_prng(&mut rng);
            let q = Quat::from_bits_masked(((step_r >> (i % 48)) & 0b11) as u8);
            expected[i] = q;
            slice.set(i, q).unwrap();
            i += 1;
        }

        let mut j: usize = 0;
        while j < quat_len {
            assert_eq!(slice.get(j).unwrap(), expected[j]);
            j += 1;
        }
    }
}

#[test]
fn proptest_03_integrity_and_storage_engine_roundtrip() {
    let mut rng: u64 = 0x0BAD_F00D_FEED_FACE;

    for _ in 0..500 {
        let r: u64 = next_prng(&mut rng);
        let q_len: usize = 1 + ((r as usize) % 24);
        let mut quats = [Quat::ZeroZero; 24];

        let mut i: usize = 0;
        while i < q_len {
            let wr: u64 = next_prng(&mut rng);
            quats[i] = Quat::from_bits_masked((wr & 0b11) as u8);
            i += 1;
        }

        let spec = PlatformSpec::smartcard_default(1024);
        let mut mem = [0u8; 1024];
        let mut dev = RamBackedEeprom::new(spec, &mut mem).unwrap();
        let mut engine = QuatStorageEngine::new(0, 4, 24).unwrap();
        let mut telemetry = TelemetryCounters::new();
        let mut pack_scratch = [0u8; 8];

        let active_slot: u16 = engine.wear.current_slot;
        let _seq = engine
            .write_quats_atomic(&mut dev, &quats[..q_len], &mut pack_scratch, &mut telemetry)
            .unwrap();

        engine.wear.current_slot = active_slot;
        let mut unpacked = [Quat::ZeroZero; 24];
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
            .unwrap();

        assert_eq!(loaded_len, q_len);
        assert_eq!(&unpacked[..q_len], &quats[..q_len]);
        assert_eq!(telemetry.health_status(), HealthStatus::Healthy);

        let used_bytes = PackedQuatSlice::exact_packed_bytes(q_len);
        let tag = IntegrityTag::compute(&packed_out[..used_bytes]);
        assert_eq!(IntegrityTag::from_bytes(tag.to_bytes()), tag);
    }
}

#[test]
fn proptest_04_apdu_ascii_write_and_read_roundtrip() {
    let mut rng: u64 = 0x55AA_33CC_99FF_1122;

    for _ in 0..2_000 {
        let r: u64 = next_prng(&mut rng);
        let total_quats: usize = 16;
        let start_pos: usize = (r as usize) % 8;
        let count: usize = 1 + (((r >> 16) as usize) % 8);

        let mut eeprom = [0u8; 4];
        let mut target = PackedQuatSlice::new(&mut eeprom, total_quats).unwrap();
        let mut out_buf = [0u8; 16];

        let mut cmd = [0u8; 5 + 8];
        cmd[0] = ApduHeader::EXPECTED_CLA;
        cmd[1] = QuatInstruction::WriteAsciiPacked as u8;
        cmd[2] = ((start_pos >> 8) & 0xFF) as u8;
        cmd[3] = (start_pos & 0xFF) as u8;
        cmd[4] = count as u8;

        let mut idx: usize = 0;
        while idx < count {
            let d_r: u64 = next_prng(&mut rng);
            cmd[5 + idx] = b'0' + ((d_r & 0b11) as u8);
            idx += 1;
        }

        assert_eq!(
            dispatch_apdu(&cmd[..(5 + count)], &mut target, &mut out_buf),
            ResponseApdu::OK
        );

        let read_cmd = [
            ApduHeader::EXPECTED_CLA,
            QuatInstruction::ReadAsciiQuats as u8,
            ((start_pos >> 8) & 0xFF) as u8,
            (start_pos & 0xFF) as u8,
            count as u8,
        ];
        assert_eq!(
            dispatch_apdu(&read_cmd, &mut target, &mut out_buf),
            ResponseApdu::OK
        );
        assert_eq!(&out_buf[..count], &cmd[5..(5 + count)]);
    }
}