//! `denoiseMain`, the despeckle pass of the Metal back-end of Chrono::Sensor,
//! against metal-despeckle.csv (src/tests/rust/metal-despeckle.sh): the MSL
//! source compiled for the host on six images, one pixel, one column, one
//! row, a flat image, speckles on a smooth field and noise.
use chrono_rs::camera::despeckle;

// The kernel uses +, -, *, /, min and max in f32 only, and the port the same
// operations in the same order: the values are the same bit for bit.
const TOLERANCE: f32 = 0.;

struct Case {
    width: usize,
    height: usize,
    input: Vec<f32>,
    output: Vec<f32>,
}

fn cases() -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();
    for line in include_str!("metal-despeckle.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        if row[0] == 0. {
            cases.push(Case {
                width: row[2] as usize,
                height: row[3] as usize,
                input: row[4..].iter().map(|&v| v as f32).collect(),
                output: Vec::new(),
            });
        } else {
            cases.last_mut().unwrap().output = row[2..].iter().map(|&v| v as f32).collect();
        }
    }
    cases
}

#[test]
fn the_pass_matches_the_compiled_kernel() {
    let cases = cases();
    assert_eq!(cases.len(), 6);
    let mut moved = 0;
    for (id, case) in cases.iter().enumerate() {
        let mut image = case.input.clone();
        despeckle(case.width, case.height, &mut image, true).unwrap();
        for (i, (a, e)) in image.iter().zip(&case.output).enumerate() {
            assert!((a - e).abs() <= TOLERANCE, "case {id} value {i}: {a} {e}");
        }
        moved += (image.iter().zip(&case.input))
            .filter(|(a, b)| a != b)
            .count();
    }
    assert!(moved > 100, "{moved}");
}

// The documented clamp: a speckle in a flat field takes the color of the
// field, since its neighbourhood has no range. The compiled kernel keeps the
// speckle. In both, each neighbour moves 0.9 of the way to the mean of its
// neighbourhood, which holds the speckle.
#[test]
fn a_speckle_in_a_flat_field() {
    let (w, h) = (5, 5);
    let mut image = vec![0.3f32; 4 * w * h];
    image.iter_mut().skip(3).step_by(4).for_each(|a| *a = 1.);
    image[4 * 12] = 8.;
    let mut documented = image.clone();
    despeckle(w, h, &mut documented, false).unwrap();
    assert_eq!(documented[4 * 12], 0.3);
    let mut compiled = image.clone();
    despeckle(w, h, &mut compiled, true).unwrap();
    assert_eq!(compiled[4 * 12], 8.);
    let mean = (8. + 8. * 0.3f32) / 9.;
    let neighbour = 0.3 + (mean - 0.3) * 0.9;
    for image in [&documented, &compiled] {
        assert!(
            (image[4 * 13] - neighbour).abs() < 1e-6,
            "{}",
            image[4 * 13]
        );
        assert!((image[4 * 13 + 1] - 0.3).abs() < 1e-7);
        assert_eq!(image[0], 0.3);
    }
    assert!(documented
        .iter()
        .zip(&compiled)
        .enumerate()
        .all(|(i, (a, b))| a == b || i == 48));
}

#[test]
fn invalid_images_are_refused_unchanged() {
    let original = vec![0.5f32; 4 * 6];
    for (w, h, len) in [
        (0, 6, 24),
        (2, 3, 23),
        (3, 3, 24),
        (usize::MAX, 2, 24),
        (2048, 1025, 24),
    ] {
        let mut image = original[..len].to_vec();
        assert!(despeckle(w, h, &mut image, false).is_none());
        assert_eq!(image, original[..len]);
    }
    for bad in [f32::NAN, f32::INFINITY] {
        let mut image = original.clone();
        image[5] = bad;
        let marked = image.clone();
        assert!(despeckle(2, 3, &mut image, true).is_none());
        assert_eq!(format!("{image:?}"), format!("{marked:?}"));
    }
}
