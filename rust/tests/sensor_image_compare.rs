//! Replay of ChSensorImageCompare.h from rust/tests/sensor-image-compare.csv
//! (src/tests/rust/sensor-image-compare.sh).
//!
//! Tolerance: 1e-12 absolute on the statistics. Both sides sum the same
//! integers in f64 in pixel order, so the values agree to the last bit except
//! where log10 or sqrt of the two math libraries differ by one step. The bytes
//! of the difference images and the report text must match exactly.
use chrono_rs::image::{abs_diff_rgba8, compare_rgba8, invalid_compare_report};

const TABLE: &str = include_str!("sensor-image-compare.csv");
const TOLERANCE: f64 = 1e-12;
const GAINS: [f32; 4] = [1., 2.5, -1., 0.3];

/// `Image()` of the generator.
fn image(kind: u32, w: usize, h: usize) -> Vec<u8> {
    let mut out = Vec::new();
    for i in 0..(w * h) as u32 {
        for c in 0..4u32 {
            out.push(match kind {
                0 => (i * 37 + c * 11) % 256,
                1 => (i * 37 + c * 11 + (i % 3) * (c + 1)) % 256,
                2 => {
                    if (i + c) % 2 == 0 {
                        255
                    } else {
                        0
                    }
                }
                _ => {
                    if c == 3 {
                        7
                    } else {
                        (i * 101 + c * 53) % 256
                    }
                }
            } as u8);
        }
    }
    out
}

/// One case of the generator: kind and size of both images, threshold.
type Case = (u32, [usize; 2], u32, [usize; 2], u32);

/// The six cases of the generator.
const CASES: [Case; 6] = [
    (1, [3, 2], 0, [3, 2], 2),
    (0, [4, 3], 0, [4, 3], 2),
    (2, [5, 1], 3, [5, 1], 0),
    (3, [7, 9], 1, [7, 9], 200),
    (0, [3, 2], 0, [2, 3], 2),
    (0, [0, 5], 0, [0, 5], 2),
];

fn rows(kind: &str) -> Vec<Vec<&'static str>> {
    TABLE
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0] == kind)
        .map(|r| r[1..].to_vec())
        .collect()
}

/// The report lines of a case, stored as character codes.
fn report(case: usize) -> Vec<String> {
    rows("2")
        .iter()
        .filter(|r| r[0] == case.to_string())
        .map(|r| {
            r[2..]
                .iter()
                .map(|c| char::from(c.parse::<u8>().unwrap()))
                .collect()
        })
        .collect()
}

#[test]
fn statistics_difference_images_and_reports_match_the_header() {
    let (mut largest, mut checked) = (0f64, 0);
    for (k, &(ka, sa, kb, sb, threshold)) in CASES.iter().enumerate() {
        let (a, b) = (image(ka, sa[0], sa[1]), image(kb, sb[0], sb[1]));
        let header: Vec<f64> = rows("0")[k].iter().map(|v| v.parse().unwrap()).collect();
        assert_eq!(header[0], k as f64);
        // The C++ compares the buffer sizes; the Rust function takes one size
        // and the byte counts, which tell the mismatch of case 4.
        let result = if sa == sb {
            compare_rgba8(&a, &b, sa[0], sa[1], threshold)
        } else {
            None
        };
        let lines = report(k);
        let label = if k % 2 == 1 { "case" } else { "" };
        match result {
            None => {
                assert_eq!(header[1], 0.);
                assert_eq!(
                    invalid_compare_report(label).lines().collect::<Vec<_>>(),
                    lines
                );
            }
            Some(r) => {
                assert_eq!(
                    header[1..5],
                    [1., r.width as f64, r.height as f64, threshold as f64]
                );
                let values: Vec<f64> = [r.rmse, r.mae, r.max_abs, r.bias]
                    .iter()
                    .flatten()
                    .copied()
                    .chain([
                        r.rmse_rgb,
                        r.mae_rgb,
                        r.max_abs_rgb,
                        r.bias_rgb,
                        r.psnr_rgb,
                        r.frac_over_threshold,
                    ])
                    .collect();
                for (v, e) in values.iter().zip(&header[5..]) {
                    // The generator writes -1 for an infinite PSNR.
                    if *e == -1. {
                        assert_eq!(*v, f64::INFINITY);
                    } else {
                        largest = largest.max((v - e).abs());
                        assert!((v - e).abs() <= TOLERANCE, "case {k}: {v} vs {e}");
                    }
                }
                assert_eq!(r.report(label).lines().collect::<Vec<_>>(), lines);
            }
        }
        for row in rows("1").iter().filter(|r| r[0] == k.to_string()) {
            let g: usize = row[1].parse().unwrap();
            let diff = if sa == sb {
                abs_diff_rgba8(&a, &b, sa[0], sa[1], GAINS[g])
            } else {
                None
            };
            match row[2] {
                "-1" => assert!(diff.is_none(), "case {k}"),
                count => {
                    let bytes: Vec<u8> = row[3..].iter().map(|v| v.parse().unwrap()).collect();
                    assert_eq!(bytes.len(), count.parse::<usize>().unwrap());
                    assert_eq!(diff.unwrap(), bytes, "case {k} gain {g}");
                }
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 24);
    println!("largest error {largest:e}");
}

#[test]
fn invalid_inputs_are_rejected() {
    let a = image(0, 3, 2);
    assert!(compare_rgba8(&a, &a, 2, 3, 2).is_some());
    assert!(compare_rgba8(&a, &a, 3, 3, 2).is_none());
    assert!(compare_rgba8(&a, &a[..20], 3, 2, 2).is_none());
    assert!(compare_rgba8(&a[..23], &a[..23], 3, 2, 2).is_none());
    assert!(compare_rgba8(&[], &[], 0, 0, 2).is_none());
    assert!(compare_rgba8(&a, &a, usize::MAX, 2, 2).is_none());
    assert!(abs_diff_rgba8(&a, &a, 3, 2, f32::NAN).is_none());
    assert!(abs_diff_rgba8(&a, &a, 3, 2, f32::INFINITY).is_none());
    assert!(abs_diff_rgba8(&a, &a[..20], 3, 2, 1.).is_none());
    assert!(abs_diff_rgba8(&a, &a, usize::MAX, 2, 1.).is_none());
    assert_eq!(abs_diff_rgba8(&[], &[], 0, 5, 1.), Some(Vec::new()));
}
