//! Write the files of ChFilterSave, ChFilterSavePtCloud and
//! ChFilterRadarSavePC from the generated buffers of sensor-save.sh and
//! compare them byte for byte with the files of the compiled filters.
use chrono_rs::sensor::save::{csv_rows, float_binary, frame_name, png, rgba16_binary, FrameFiles};

/// The byte pattern of the generator.
pub fn pattern(width: usize, height: usize, channels: usize) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(width * height * channels);
    for y in 0..height {
        for x in 0..width {
            for c in 0..channels {
                bytes.push(if (x / 16 + y / 10) % 3 == 0 {
                    (200 + c) as u8
                } else {
                    ((x * 37 + y * 11 + c * 101 + (x / 8) * (y / 5) * 3) % 256) as u8
                });
            }
        }
    }
    bytes
}

/// The hashed bytes of case 8: rows from 80 on repeat the rows 78 above.
pub fn hashed() -> Vec<u8> {
    let mut bytes = Vec::with_capacity(104 * 88 * 4);
    for y in 0..88u32 {
        for x in 0..104u32 {
            for c in 0..4u32 {
                let k = ((if y >= 80 { y - 78 } else { y }) * 104 + x) * 4 + c;
                bytes.push((k.wrapping_mul(2_654_435_761) >> 24) as u8);
            }
        }
    }
    bytes
}

pub fn points() -> Vec<[f32; 4]> {
    // The generator negates the integer index, so zero stays positive.
    (0..6i16)
        .map(|i| {
            let f = f32::from(i);
            [
                f * 0.37 - 1.,
                f * f * 1.5e-3,
                f32::from(-i) * 123.456,
                f / 7.,
            ]
        })
        .collect()
}

pub fn radar() -> Vec<[f32; 8]> {
    (0..3i16)
        .map(|i| {
            let f = f32::from(i);
            [
                f * 2.5,
                f32::from(-i) * 1e-4,
                1e7 * f,
                0.5,
                f32::from(-i) * 3.,
                f / 3.,
                12.75 * f,
                f + 1.,
            ]
        })
        .collect()
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn save_filters_match_cpp() {
    let rows: Vec<Vec<&str>> = include_str!("sensor-save.csv")
        .lines()
        .map(|l| l.split(',').collect())
        .collect();
    assert_eq!(rows.len(), 9);
    let r8 = png(&pattern(37, 23, 1), 37, 23, 1, true).unwrap();
    let words: Vec<u16> = pattern(5, 3, 8)
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&b| u16::from_le_bytes(b))
        .collect();
    let depths: Vec<f32> = pattern(7, 4, 4)
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&b| f32::from_le_bytes(b))
        .collect();
    let files = [
        r8.clone(),
        png(&pattern(150, 60, 4), 150, 60, 4, true).unwrap(),
        png(&pattern(9, 7, 4), 9, 7, 4, true).unwrap(),
        rgba16_binary(5, 3, &words).unwrap(),
        float_binary(7, 4, &depths).unwrap(),
        csv_rows(&points()).unwrap().into_bytes(),
        csv_rows(&radar()).unwrap().into_bytes(),
        r8,
        png(&hashed(), 104, 88, 4, true).unwrap(),
    ];
    let names = [
        "png", "png", "png", "bin", "bin", "csv", "csv", "png", "png",
    ];
    for row in &rows {
        let case: usize = row[0].parse().unwrap();
        let (file, extension) = (&files[case], names[case]);
        let frame = u64::from(case == 7);
        let prefix = if case == 6 { "radar_" } else { "" };
        assert_eq!(row[1], frame_name(prefix, frame, extension), "case {case}");
        assert_eq!(row[2].parse::<usize>().unwrap(), file.len(), "case {case}");
        assert_eq!(row[3], hex(file), "case {case}");
    }
}

// sensor-save-paths.csv: three frames of a filter, with ChangeDataPath after
// the first one.
#[test]
fn frame_files_match_cpp() {
    let rows = include_str!("sensor-save-paths.csv").lines();
    assert_eq!(rows.clone().count(), 11);
    for line in rows {
        let row: Vec<&str> = line.split(',').collect();
        let (mut files, extension) = match row[0] {
            "0" => (FrameFiles::directory(row[1]).unwrap(), "png"),
            _ => (FrameFiles::prefix(row[1]).unwrap(), "csv"),
        };
        for (frame, name) in row[3..].iter().enumerate() {
            if frame == 1 && row[2] != "-" {
                assert!(files.change_data_path(row[2], true));
            }
            assert_eq!(files.next_name(extension), *name, "{line}");
        }
    }
    // The documented path is a directory.
    let mut files = FrameFiles::directory("a").unwrap();
    assert_eq!(files.path(), "a/");
    assert_eq!(files.next_name("png"), "a/frame_0.png");
    assert!(files.change_data_path("new", false));
    assert_eq!(files.next_name("bin"), "new/frame_1.bin");
    assert_eq!(FrameFiles::directory("c:\\a\\").unwrap().path(), "c:\\a\\");
    let before = files.clone();
    for refused in ["a\0", &"a".repeat(4097)] {
        assert!(!files.change_data_path(refused, false));
        assert!(FrameFiles::directory(refused).is_none() && FrameFiles::prefix(refused).is_none());
    }
    assert_eq!(files, before);
    assert!(FrameFiles::prefix(&"a".repeat(4096)).is_some());
}

#[test]
fn invalid_buffers_are_rejected() {
    assert!(png(&[0; 5], 2, 2, 1, false).is_none());
    assert!(png(&[], 0, 0, 1, false).is_none());
    assert!(png(&[0; 10], 2, 1, 5, false).is_none());
    assert!(rgba16_binary(2, 1, &[0; 7]).is_none());
    assert!(float_binary(2, 2, &[0.0; 3]).is_none());
}
