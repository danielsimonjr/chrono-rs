//! Standalone by-value streams written by ChArchiveOutBinary (little endian, 64-bit size_t).
//! Tolerance: none. The decoded values equal the ChArchiveOutJSON values, and the
//! Rust encoder reproduces every C++ stream byte for byte.
use chrono_rs::chrono_archive::MathArchive;
use chrono_rs::chrono_serialization::binary::{decode_math, encode_math, LongWidth, MathKind};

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
