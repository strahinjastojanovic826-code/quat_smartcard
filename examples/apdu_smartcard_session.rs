use quat_smartcard::apdu::{dispatch_apdu, ApduHeader, QuatInstruction, ResponseApdu};
use quat_smartcard::packed_buf::PackedQuatSlice;

fn main() {
    println!("=== Example 2: APDU Command Session (Quaternary 00..11) ===");

    let mut eeprom_buf = [0u8; 4]; // 4 bytes = up to 16 quaternary symbols
    let mut target = PackedQuatSlice::new(&mut eeprom_buf, 16)
        .expect("failed to initialize target PackedQuatSlice");
    let mut out_buf = [0u8; 32];

    // 1) Write 4 ASCII quaternary digits ('1','2','3','0' -> 01, 10, 11, 00) at offset 2
    let write_cmd = [
        ApduHeader::EXPECTED_CLA,
        QuatInstruction::WriteAsciiPacked as u8,
        0x00, // P1 (offset high)
        0x02, // P2 (offset low -> start_quat = 2)
        0x04, // Lc = 4 symbols
        b'1',
        b'2',
        b'3',
        b'0',
    ];
    let resp_write: ResponseApdu = dispatch_apdu(&write_cmd, &mut target, &mut out_buf);
    println!(
        "[WRITE ASCII] offset=2, len=4, payload=\"1230\" -> SW1=0x{:02X}, SW2=0x{:02X}",
        resp_write.sw1, resp_write.sw2
    );

    // 2) Read back 4 quaternary symbols as ASCII starting at offset 2
    let read_ascii_cmd = [
        ApduHeader::EXPECTED_CLA,
        QuatInstruction::ReadAsciiQuats as u8,
        0x00,
        0x02,
        0x04,
    ];
    let resp_read_ascii: ResponseApdu = dispatch_apdu(&read_ascii_cmd, &mut target, &mut out_buf);
    println!(
        "[READ ASCII]  offset=2, len=4 -> SW1=0x{:02X}, SW2=0x{:02X}, data=\"{}\"",
        resp_read_ascii.sw1,
        resp_read_ascii.sw2,
        core::str::from_utf8(&out_buf[..4]).unwrap()
    );

    // 3) Read raw packed bytes (Lc = 4 bytes)
    let read_packed_cmd = [
        ApduHeader::EXPECTED_CLA,
        QuatInstruction::ReadPacked as u8,
        0x00,
        0x00,
        0x04,
    ];
    let resp_read_packed: ResponseApdu = dispatch_apdu(&read_packed_cmd, &mut target, &mut out_buf);
    println!(
        "[READ PACKED] len=4 -> SW1=0x{:02X}, SW2=0x{:02X}, bytes={:02X?}",
        resp_read_packed.sw1,
        resp_read_packed.sw2,
        &out_buf[..4]
    );

    // 4) Trigger an out-of-bounds offset error (start_quat = 15, len = 4 -> exceeds 16)
    let bad_cmd = [
        ApduHeader::EXPECTED_CLA,
        QuatInstruction::ReadAsciiQuats as u8,
        0x00,
        0x0F,
        0x04,
    ];
    let resp_bad: ResponseApdu = dispatch_apdu(&bad_cmd, &mut target, &mut out_buf);
    println!(
        "[BOUNDS ERR]  offset=15, len=4 -> SW1=0x{:02X}, SW2=0x{:02X}",
        resp_bad.sw1, resp_bad.sw2
    );
}