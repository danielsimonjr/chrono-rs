//! Standalone by-value streams written by ChArchiveOutBinary (little endian, 64-bit size_t).
//! Tolerance: none. The decoded values equal the ChArchiveOutJSON values, and the
//! Rust encoder reproduces every C++ stream byte for byte.
use chrono_rs::chrono_archive::MathArchive;
use chrono_rs::chrono_serialization::binary::{
    decode_math, encode_math, BinaryReader, BinaryWriter, LongWidth, MathKind,
};

const BIN: [&[u8]; 12] = [
    include_bytes!("archive-binary-0.bin"),
    include_bytes!("archive-binary-1.bin"),
    include_bytes!("archive-binary-2.bin"),
    include_bytes!("archive-binary-3.bin"),
    include_bytes!("archive-binary-4.bin"),
    include_bytes!("archive-binary-5.bin"),
    include_bytes!("archive-binary-6.bin"),
    include_bytes!("archive-binary-7.bin"),
    include_bytes!("archive-binary-8.bin"),
    include_bytes!("archive-binary-9.bin"),
    include_bytes!("archive-binary-10.bin"),
    include_bytes!("archive-binary-11.bin"),
];

const JSON: [&str; 12] = [
    include_str!("archive-math-0.json"),
    include_str!("archive-math-1.json"),
    include_str!("archive-math-2.json"),
    include_str!("archive-math-3.json"),
    include_str!("archive-math-4.json"),
    include_str!("archive-math-5.json"),
    include_str!("archive-math-6.json"),
    include_str!("archive-math-7.json"),
    include_str!("archive-math-8.json"),
    include_str!("archive-math-9.json"),
    include_str!("archive-math-10.json"),
    include_str!("archive-math-11.json"),
];

fn kind(row: &str) -> MathKind {
    // Column 1 of archive-math.csv: 0 vector, 1 quaternion, 2 frame, 3 moving frame,
    // 4 vector2, 5 coordsys.
    let code: usize = row.split(',').nth(1).unwrap().parse().unwrap();
    [
        MathKind::Vector,
        MathKind::Quaternion,
        MathKind::Frame,
        MathKind::MovingFrame,
        MathKind::Vector2,
        MathKind::Coordsys,
    ][code]
}

#[test]
fn cpp_binary_decodes_and_reencodes_byte_for_byte() {
    let csv = include_str!("archive-binary.csv");
    for (i, row) in csv.lines().enumerate() {
        let reference = MathArchive::parse(JSON[i]).unwrap();
        let decoded = decode_math(reference.name(), kind(row), BIN[i], LongWidth::Llp64)
            .unwrap_or_else(|| panic!("example {i} does not decode"));
        assert_eq!(decoded, reference, "example {i}");
        for long in [LongWidth::Llp64, LongWidth::Lp64] {
            assert_eq!(encode_math(&decoded, long).unwrap(), BIN[i], "example {i}");
        }
    }
}

#[test]
fn damaged_binary_is_rejected_as_a_whole() {
    let csv = include_str!("archive-binary.csv");
    let row = csv.lines().nth(7).unwrap();
    let (bytes, name) = (BIN[7], "motion");
    let wrong = [
        MathKind::Vector,
        MathKind::Quaternion,
        MathKind::Frame,
        MathKind::Coordsys,
    ];
    for end in 0..bytes.len() {
        assert!(decode_math(name, kind(row), &bytes[..end], LongWidth::Llp64).is_none());
    }
    let mut longer = bytes.to_vec();
    longer.push(0);
    assert!(decode_math(name, kind(row), &longer, LongWidth::Llp64).is_none());
    for other in wrong {
        assert!(decode_math(name, other, bytes, LongWidth::Llp64).is_none());
    }
    // A NaN in place of the first double, after the 4-byte version of the moving frame.
    let mut nan = bytes.to_vec();
    let at = bytes.len() - 8;
    nan[at..].copy_from_slice(&f64::NAN.to_le_bytes());
    assert!(decode_math(name, kind(row), &nan, LongWidth::Llp64).is_none());
    // A class version below zero is not a version.
    let mut negative = bytes.to_vec();
    negative[..4].copy_from_slice(&(-1i32).to_le_bytes());
    assert!(decode_math(name, kind(row), &negative, LongWidth::Llp64).is_none());
    assert!(decode_math(name, kind(row), bytes, LongWidth::Llp64).is_some());
}

#[test]
fn binary_writer_and_reader_keep_the_little_endian_layout() {
    // The C++ vector and quaternion streams: a 4-byte class version, then doubles. The
    // values are those of rows 0 and 1 of archive-binary.csv.
    let csv = include_str!("archive-binary.csv");
    for (k, n, skip) in [(0usize, 3usize, 2usize), (1, 4, 5)] {
        let want: Vec<f64> = csv
            .lines()
            .nth(k)
            .unwrap()
            .split(',')
            .skip(skip)
            .take(n)
            .map(|x| x.parse().unwrap())
            .collect();
        let mut r = BinaryReader::new(BIN[k], LongWidth::Llp64);
        assert_eq!(r.i32(), Some(0));
        let got: Vec<f64> = (0..n).map(|_| r.f64().unwrap()).collect();
        assert!(r.done());
        assert_eq!(got, want);
        let mut w = BinaryWriter::new(LongWidth::Llp64);
        w.i32(0).unwrap();
        for v in &got {
            w.f64(*v).unwrap();
        }
        assert_eq!(w.finish(), BIN[k]);
    }
    // Every scalar of ChArchiveOutBinary, least significant byte first on every host
    // (StreamSwapBytes of a big-endian machine).
    for long in [LongWidth::Llp64, LongWidth::Lp64] {
        let mut w = BinaryWriter::new(long);
        w.bool(true).unwrap();
        w.char(-2).unwrap();
        w.i32(-3).unwrap();
        w.u32(0x0102_0304).unwrap();
        w.ulong(5).unwrap();
        w.u64(0x0102_0304_0506_0708).unwrap();
        w.f32(1.0).unwrap();
        w.f64(-2.0).unwrap();
        w.string("ab").unwrap();
        w.count(1).unwrap();
        w.bool(false).unwrap();
        assert!(w.f64(f64::NAN).is_none() && w.f32(f32::INFINITY).is_none());
        let wide = long == LongWidth::Lp64;
        assert_eq!(w.ulong(1 << 32).is_some(), wide);
        let bytes = w.finish();
        let mut want = vec![1u8, 0xfe, 0xfd, 0xff, 0xff, 0xff, 4, 3, 2, 1, 5, 0, 0, 0];
        if wide {
            want.extend([0, 0, 0, 0]);
        }
        want.extend([
            8, 7, 6, 5, 4, 3, 2, 1, 0, 0, 0x80, 0x3f, 0, 0, 0, 0, 0, 0, 0, 0xc0,
        ]);
        want.extend([
            2, 0, 0, 0, 0, 0, 0, 0, b'a', b'b', 1, 0, 0, 0, 0, 0, 0, 0, 0,
        ]);
        if wide {
            want.extend([0, 0, 0, 0, 1, 0, 0, 0]);
        }
        assert_eq!(bytes, want);
        let mut r = BinaryReader::new(&bytes, long);
        assert_eq!(r.bool(), Some(true));
        assert_eq!(r.char(), Some(-2));
        assert_eq!(r.i32(), Some(-3));
        assert_eq!(r.u32(), Some(0x0102_0304));
        assert_eq!(r.ulong(), Some(5));
        assert_eq!(r.u64(), Some(0x0102_0304_0506_0708));
        assert_eq!(r.f32(), Some(1.0));
        assert_eq!(r.f64(), Some(-2.0));
        assert_eq!(r.string(), Some("ab"));
        // A count of one record of at least one byte needs a byte after it.
        assert_eq!(r.count(1), Some(1));
        assert_eq!(r.bool(), Some(false));
        if wide {
            assert_eq!(r.ulong(), Some(1 << 32));
        }
        assert!(r.done() && r.u64().is_none());
    }
    // A bool byte other than 0 or 1, a count beyond the bytes left and a short value fail.
    assert!(BinaryReader::new(&[2], LongWidth::Llp64).bool().is_none());
    assert!(
        BinaryReader::new(&[9, 0, 0, 0, 0, 0, 0, 0, 1], LongWidth::Llp64)
            .count(1)
            .is_none()
    );
    assert!(BinaryReader::new(&[1, 2, 3], LongWidth::Llp64)
        .i32()
        .is_none());
}
