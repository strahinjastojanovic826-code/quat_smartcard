use quat_smartcard::packed_buf::PackedQuatSlice;
use quat_smartcard::quat::Quat;

fn main() {
    println!("=== Example 1: Quaternary Packing (00, 01, 10, 11) & Memory Savings ===");

    let ascii_stream: &[u8] = b"0123321000112233";
    let quat_count: usize = ascii_stream.len();
    let mut packed_storage = [0u8; 4];

    let mut slice = PackedQuatSlice::new(&mut packed_storage, quat_count)
        .expect("failed to create PackedQuatSlice");
    slice
        .encode_ascii(ascii_stream)
        .expect("failed to encode ASCII quaternary digits");

    let exact_bytes: usize = PackedQuatSlice::exact_packed_bytes(quat_count);
    let tail_bits: usize = PackedQuatSlice::tail_padding_bits(quat_count);
    let saved_bytes: usize = PackedQuatSlice::actual_bytes_saved_vs_1byte_per_symbol(quat_count);
    let saved_bits: usize = Quat::bits_saved_vs_byte_per_symbol(quat_count);

    println!("Input ASCII stream   : {:?}", core::str::from_utf8(ascii_stream).unwrap());
    println!("Symbol count         : {} quats (2 bits each)", quat_count);
    println!("Raw 1-byte/sym size  : {} bytes ({} bits)", quat_count, quat_count * 8);
    println!("Packed size          : {} bytes ({} bits)", exact_bytes, exact_bytes * 8);
    println!("Tail padding bits    : {} bits", tail_bits);
    println!("Actual bytes saved   : {} bytes", saved_bytes);
    println!("Theoretical bits saved: {} bits (75% per symbol)", saved_bits);
    println!("Packed bytes (hex/bin):");
    for (idx, b) in slice.as_bytes().iter().enumerate() {
        println!("  byte[{idx}] = 0x{b:02X} (0b{b:08b})");
    }

    // Demonstrate isolated overwrite of lane index 5 without touching neighbors.
    let before_5 = slice.get(5).unwrap();
    slice.set(5, Quat::ZeroZero).unwrap();
    let after_5 = slice.get(5).unwrap();

    let mut decoded = [0u8; 16];
    slice.decode_ascii(&mut decoded).unwrap();
    println!(
        "Lane 5 overwrite     : {:?} -> {:?}, neighbors intact: lane 4={:?}, lane 6={:?}",
        before_5,
        after_5,
        slice.get(4).unwrap(),
        slice.get(6).unwrap()
    );
    println!("Decoded ASCII stream : {}", core::str::from_utf8(&decoded).unwrap());
}