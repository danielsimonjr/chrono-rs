//! Limits of the HDF5 reader on files that the crate's writer produces and the test then patches: a chunk grid of
//! one-element chunks (hdf5-one-element-chunks.h5, whose memory hdf5_limits.mjs measures in Wasm), the sign bit
//! location of a floating-point type, and unsigned 64-bit integers above `i64::MAX`.
use chrono_rs::hdf5::{write::Writer, Error, File};
/// Bob Jenkins' lookup3 hashlittle with seed 0, the checksum of HDF5 version 2 structures.
fn lookup3(key: &[u8]) -> u32 {
    let mut a = 0xdeadbeef_u32.wrapping_add(key.len() as u32);
    let (mut b, mut c) = (a, a);
    let word = |s: &[u8]| {
        let mut w = [0u8; 4];
        w[..s.len()].copy_from_slice(s);
        u32::from_le_bytes(w)
    };
    let mut rest = key;
    while rest.len() > 12 {
        a = a.wrapping_add(word(&rest[0..4]));
        b = b.wrapping_add(word(&rest[4..8]));
        c = c.wrapping_add(word(&rest[8..12]));
        a = a.wrapping_sub(c) ^ c.rotate_left(4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c) ^ c.rotate_left(16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(4);
        b = b.wrapping_add(a);
        rest = &rest[12..];
    }
    if rest.is_empty() {
        return c;
    }
    a = a.wrapping_add(word(&rest[..rest.len().min(4)]));
    if rest.len() > 4 {
        b = b.wrapping_add(word(&rest[4..rest.len().min(8)]));
    }
    if rest.len() > 8 {
        c = c.wrapping_add(word(&rest[8..]));
    }
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(14));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(11));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(25));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(16));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(4));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(14));
    c ^= b;
    c.wrapping_sub(b.rotate_left(24))
}

/// A writer file whose data set `d` of `n` doubles has chunks of one element, indexed by a version 4 fixed array of
/// four entries (the grid has `n`). The file holds no data: the data set is refused or read from address 96.
fn one_element_chunks(n: u64) -> Vec<u8> {
    let mut w = Writer::new();
    w.create_f64("d", &[1], &[0.]).unwrap();
    let mut bytes = w.finish();
    // The dataspace message of rank 1 with one element.
    let mut space = vec![1, 1, 0, 0, 0, 0, 0, 0];
    let mut wide = space.clone();
    space.extend(1u64.to_le_bytes());
    wide.extend(n.to_le_bytes());
    patch(&mut bytes, &space, &wide);
    // The reader expects a file of at least 1/1032 of the data (the deflate ratio): 16 KiB of padding.
    bytes.resize(bytes.len() + (16 << 10), 0);
    let header = bytes.len() as u64;
    let mut layout = vec![4, 2, 0, 2, 1, 1, 8, 3, 10];
    layout.extend(header.to_le_bytes());
    layout.resize(24, 0);
    let at = (0..bytes.len() - 10)
        .find(|&i| bytes[i..i + 10] == [8, 0, 24, 0, 0, 0, 0, 0, 3, 1])
        .unwrap();
    bytes[at + 8..at + 32].copy_from_slice(&layout);
    let mut fahd = b"FAHD".to_vec();
    fahd.extend([0, 0, 8, 10]);
    fahd.extend(4u64.to_le_bytes());
    fahd.extend((header + 28).to_le_bytes());
    fahd.extend(lookup3(&fahd).to_le_bytes());
    let mut fadb = b"FADB".to_vec();
    fadb.extend([0, 0]);
    fadb.extend(header.to_le_bytes());
    for _ in 0..4 {
        fadb.extend(96u64.to_le_bytes());
    }
    fadb.extend(lookup3(&fadb).to_le_bytes());
    bytes.extend(fahd);
    bytes.extend(fadb);
    bytes
}

/// Replace the one occurrence of `from` by `to`.
fn patch(bytes: &mut [u8], from: &[u8], to: &[u8]) {
    let at: Vec<usize> = (0..=bytes.len() - from.len())
        .filter(|&i| &bytes[i..i + from.len()] == from)
        .collect();
    assert_eq!(at.len(), 1);
    bytes[at[0]..at[0] + to.len()].copy_from_slice(to);
}

#[test]
fn reader_limits() {
    // 2^21 doubles (the 16 MiB data limit) in one-element chunks: the grid of chunk origins took 64 MiB more than the
    // data, natively (2^21 vectors), before the four entries of the index were found too few.
    let bytes = one_element_chunks(1 << 21);
    assert_eq!(bytes, include_bytes!("hdf5-one-element-chunks.h5"));
    let f = File::parse(&bytes).unwrap();
    let r = f.read(&f.dataset("d").unwrap());
    assert!(matches!(r, Err(Error::Format(_))), "{r:?}");
    // A grid that the four entries cover reads.
    let small = one_element_chunks(4);
    let f = File::parse(&small).unwrap();
    let expected = f64::from_le_bytes(small[96..104].try_into().unwrap());
    assert_eq!(f.read_f64("d").unwrap(), [expected; 4]);

    // The sign bit of an IEEE double is bit 63 (bits 8 to 15 of the class flags); another location is refused.
    let mut w = Writer::new();
    w.create_f64("x", &[2], &[1., -1.]).unwrap();
    let good = w.finish();
    assert_eq!(
        File::parse(&good).unwrap().read_f64("x").unwrap(),
        [1., -1.]
    );
    let double = [0x11, 0x20, 0x3f, 0x00, 8, 0, 0, 0];
    for sign in [0x00, 0x1f, 0x3e] {
        let mut bytes = good.clone();
        patch(&mut bytes, &double, &[0x11, 0x20, sign, 0x00, 8, 0, 0, 0]);
        let r = File::parse(&bytes).and_then(|f| f.read_f64("x"));
        assert!(matches!(r, Err(Error::Unsupported(_))), "{sign}: {r:?}");
    }

    // The same bytes as unsigned 64-bit integers: 1.0 is 0x3ff0..., below i64::MAX; -1.0 is 0xbff0..., above it.
    let mut bytes = good.clone();
    let mut unsigned = vec![0x10, 0x00, 0x00, 0x00, 8, 0, 0, 0, 0, 0, 64, 0];
    unsigned.resize(20, 0);
    let mut from = double.to_vec();
    from.extend([0, 0, 64, 0, 52, 11, 0, 52]);
    patch(&mut bytes, &from, &unsigned);
    let f = File::parse(&bytes).unwrap();
    let value = f.read(&f.dataset("x").unwrap()).unwrap();
    assert!(matches!(value.to_i64(), Err(Error::Limit(_))));
    // Only the first value: below the limit.
    let mut bytes = good.clone();
    patch(&mut bytes, &(-1f64).to_le_bytes(), &0.5f64.to_le_bytes());
    patch(&mut bytes, &from, &unsigned);
    let f = File::parse(&bytes).unwrap();
    let value = f.read(&f.dataset("x").unwrap()).unwrap();
    assert_eq!(
        value.to_i64().unwrap(),
        [1f64.to_bits() as i64, 0.5f64.to_bits() as i64]
    );
}
