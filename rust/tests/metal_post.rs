//! `cameraPost`, the exposure, vignette, gamma and noise of the Metal
//! back-end of Chrono::Sensor, against metal-post.csv
//! (src/tests/rust/metal-post.sh): the MSL source compiled for the host on
//! nine images.
use chrono_rs::camera::ScenePost;

// An image value is at most 1, where one rounding of f32 is 2^-25. The port
// rounds `pow`, `log` and `cos` once and the math library of the host stays
// below one unit in the last place, 2^-24 at 1. Without noise that unit is the
// whole difference. The noise is sigma times a radius of at most 5.26 times a
// cosine: a unit of the logarithm and of the cosine move it by at most
// 5.26 * 0.1 * 2^-23 for sigma = 0.1, and the sum is rounded once more.
const GAMMA: f64 = 5.97e-8;
const NOISE: f64 = GAMMA + 6.3e-8 + 2. * 2.99e-8;

struct Case {
    width: usize,
    height: usize,
    post: ScenePost,
    seed: u64,
    input: Vec<f32>,
    output: Vec<f32>,
}

// Three values of each pixel with a fourth that names it.
fn rgba(values: &[f64]) -> Vec<f32> {
    let pixels = values.as_chunks::<3>().0;
    (pixels.iter().enumerate())
        .flat_map(|(i, p)| [p[0] as f32, p[1] as f32, p[2] as f32, i as f32 - 0.5])
        .collect()
}

fn cases() -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();
    for line in include_str!("metal-post.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        if row[0] == 0. {
            cases.push(Case {
                width: row[2] as usize,
                height: row[3] as usize,
                post: ScenePost {
                    exposure: row[4] as f32,
                    vignette: row[5] as f32,
                    gamma: row[6] as f32,
                    noise: row[7] as f32,
                },
                seed: (row[9] as u64) << 32 | row[8] as u64,
                input: rgba(&row[10..]),
                output: Vec::new(),
            });
        } else {
            cases.last_mut().unwrap().output = rgba(&row[2..]);
        }
    }
    cases
}

#[test]
fn the_image_matches_the_compiled_shader() {
    let cases = cases();
    assert_eq!(cases.len(), 9);
    assert_eq!(cases[0].post, ScenePost::default());
    let mut worst = [0_f64; 2];
    for (id, case) in cases.iter().enumerate() {
        let mut image = case.input.clone();
        (case.post)
            .apply(case.width, case.height, &mut image, case.seed)
            .unwrap();
        let noisy = usize::from(case.post.noise > 0.);
        assert_eq!(image.len(), case.output.len());
        for (i, (a, e)) in image.iter().zip(&case.output).enumerate() {
            let error = f64::from((a - e).abs());
            assert!(
                error <= [GAMMA, NOISE][noisy],
                "case {id} value {i}: {a} {e}"
            );
            worst[noisy] = worst[noisy].max(error);
        }
    }
    println!("largest error without and with noise {worst:?}");
}

#[test]
fn each_setting_follows_its_formula() {
    let (w, h) = (4, 2);
    let gray = vec![0.25f32; 4 * w * h];
    let linear = ScenePost {
        gamma: 1.,
        ..Default::default()
    };
    // Nothing but a limit at 0 and 1.
    let mut image = vec![-1., 0.5, 3., 7.];
    linear.apply(1, 1, &mut image, 0).unwrap();
    assert_eq!(image, [0., 0.5, 1., 7.]);
    let mut image = vec![1., 0.5, f32::MAX, 7.];
    let bright = ScenePost {
        exposure: f32::MAX,
        ..linear
    };
    bright.apply(1, 1, &mut image, 0).unwrap();
    assert_eq!(image, [1., 1., 1., 7.]);
    // A gray image that falls from the center: x = 0.25 and 0.75, y = 0.5.
    let mut image = gray.clone();
    let post = ScenePost {
        exposure: 2.,
        vignette: 0.5,
        ..linear
    };
    post.apply(w, h, &mut image, 0).unwrap();
    for (i, pixel) in image.as_chunks::<4>().0.iter().enumerate() {
        let x = [-0.75, -0.25, 0.25, 0.75][i % w];
        let expected = 0.5 * (1. - 0.5 * (x * x + 0.25));
        assert_eq!(pixel, &[expected, expected, expected, 0.25], "{i}");
    }
    // A vignette that takes all the light does not turn a negative color.
    let dark = ScenePost {
        vignette: 9.,
        ..linear
    };
    let mut image = vec![-0.5f32; 4 * w * h];
    dark.apply(w, h, &mut image, 0).unwrap();
    assert!((image.as_chunks::<4>().0.iter()).all(|p| p[..3].iter().all(|&v| v == 0.)));
    // The noise has the mean 0 and the given deviation, and follows the seed.
    let (w, h) = (128, 128);
    let noisy = ScenePost {
        noise: 0.05,
        ..linear
    };
    let render = |seed| {
        let mut image = vec![0.5f32; 4 * w * h];
        noisy.apply(w, h, &mut image, seed).unwrap();
        image
    };
    let image = render(5);
    assert_eq!(image, render(5));
    assert_ne!(image, render(6));
    assert_ne!(image, render(5 | 1 << 32));
    let colors: Vec<f64> = (image.as_chunks::<4>().0.iter())
        .flat_map(|p| p[..3].iter().map(|&v| f64::from(v) - 0.5))
        .collect();
    let n = colors.len() as f64;
    let mean = colors.iter().sum::<f64>() / n;
    let deviation = (colors.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
    // Seven of these numbers are expected beyond 3.8 deviations.
    assert!(colors.iter().any(|v| v.abs() > 3.8 * 0.05));
    // Five standard errors of the mean and of the deviation.
    assert!(mean.abs() < 5. * 0.05 / n.sqrt(), "{mean}");
    assert!(
        (deviation - 0.05).abs() < 5. * 0.05 / (2. * n).sqrt(),
        "{deviation}"
    );
}

#[test]
fn invalid_settings_and_images_are_refused_unchanged() {
    let good = ScenePost::default();
    let original = vec![0.5f32; 4 * 6];
    let refused = |post: ScenePost, w, h, image: &[f32]| {
        let mut changed = image.to_vec();
        assert!(post.apply(w, h, &mut changed, 0).is_none(), "{post:?}");
        assert_eq!(format!("{changed:?}"), format!("{image:?}"));
    };
    for bad in [f32::NAN, f32::INFINITY, -1.] {
        for post in [
            ScenePost {
                exposure: bad,
                ..good
            },
            ScenePost {
                vignette: bad,
                ..good
            },
            ScenePost { gamma: bad, ..good },
            ScenePost { noise: bad, ..good },
        ] {
            refused(post, 3, 2, &original);
        }
    }
    refused(
        ScenePost {
            exposure: 0.,
            ..good
        },
        3,
        2,
        &original,
    );
    refused(ScenePost { gamma: 0., ..good }, 3, 2, &original);
    for (w, h) in [(0, 6), (3, 3), (usize::MAX, 2), (2, 2)] {
        refused(good, w, h, &original);
    }
    for bad in [f32::NAN, f32::INFINITY] {
        let mut image = original.clone();
        image[23] = bad;
        refused(good, 3, 2, &image);
    }
    let above = vec![0.5f32; 4 * 2048 * 1025];
    refused(good, 2048, 1025, &above);
    let mut largest = above[..4 * 2048 * 1024].to_vec();
    good.apply(2048, 1024, &mut largest, 0).unwrap();
}
