//! Both branches of the chrono_sensor filters, src/tests/rust/sensor-formulas.sh.
use chrono_rs::{
    image::{
        self,
        physical::{vignette, Curve, Defocus, Electrons, Exposure, Response},
        CameraNoise, ExposureCorrect,
    },
    lidar::{self, Beam, Lidar, Noise, Return, ReturnMode},
    math::{Frame, Vec3},
    physics::System,
    sensor::Formulas,
};

const FORMULAS: [Formulas; 2] = [Formulas::Cuda, Formulas::Cpu];
const MODES: [ReturnMode; 5] = [
    ReturnMode::Strongest,
    ReturnMode::Mean,
    ReturnMode::First,
    ReturnMode::Last,
    ReturnMode::Dual,
];

fn table() -> Vec<Vec<f64>> {
    let text = include_str!("sensor-formulas.csv").lines();
    text.map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn reductions_match_both_branches() {
    let mut beams = (0, 0, 0, Vec::new());
    let mut far = 0;
    let mut differ = 0;
    let mut other = Vec::new();
    for row in table() {
        if row[0] == 0. {
            let [w, h, r] = [1, 2, 3].map(|i| row[i] as usize);
            beams = (w, h, r, row[4..].as_chunks::<2>().0.to_vec());
        }
        if row[0] != 1. {
            continue;
        }
        let (width, height, radius, samples) = &beams;
        let d = 2 * radius - 1;
        let (formulas, mode) = (FORMULAS[row[1] as usize], MODES[row[2] as usize]);
        let echoes = if mode == ReturnMode::Dual { 2 } else { 1 };
        let expected = row[3..].as_chunks::<2>().0;
        assert_eq!(expected.len(), echoes * width * height);
        for (i, expected) in expected.chunks_exact(echoes).enumerate() {
            let at = |k: usize| {
                let (x, y) = (i % width * d + k % d, i / width * d + k / d);
                samples[y * width * d + x]
            };
            let beam: Vec<_> = (0..d * d)
                .map(at)
                .map(|[range, intensity]| Return {
                    range,
                    intensity,
                    ..Return::default()
                })
                .collect();
            let out = formulas.reduce(&beam, mode, Vec3::Y).unwrap();
            for (out, [range, intensity]) in out.iter().zip(expected) {
                // The kernel divides a difference of f32 ranges by 0.05 m.
                assert!((out.range - range).abs() <= 2e-6 * range.max(1.), "{row:?}");
                assert!((out.intensity - intensity).abs() < 2e-5);
                assert_eq!(out.point, out.range * Vec3::Y);
                far += usize::from(*range == 1e10);
            }
        }
        if formulas == Formulas::Cuda {
            other.push(row);
        } else {
            differ += usize::from(row[3..] != other.remove(0)[3..]);
        }
    }
    // Beam 4 has no return, and a noisy beam can lose all of them.
    assert!(far >= 6, "{far}");
    // The first, the last and the dual return.
    assert_eq!(differ, 9);
}

#[test]
fn a_scan_gets_the_far_echoes_of_cuda() {
    let lidar = Lidar::new(3, 2, 1., 0., 0.2, 0., 9.).unwrap();
    let scan = |formulas: Formulas, mode| {
        let beam = Beam {
            mode,
            ..Beam::default()
        };
        let system = System::default();
        let mut scan =
            (lidar.scan_beam(&system, Frame::IDENTITY, None, formulas.beam(beam))).unwrap();
        formulas.fill(&lidar, mode, &mut scan).unwrap();
        assert!(formulas.fill(&lidar, mode, &mut scan[1..]).is_none());
        scan
    };
    for mode in MODES {
        assert!(scan(Formulas::Cpu, mode).iter().all(|r| r.range == 0.));
        for (i, r) in scan(Formulas::Cuda, mode).iter().enumerate() {
            let far = mode == ReturnMode::First || (mode == ReturnMode::Dual && i % 2 == 1);
            assert_eq!(r.range, if far { 1e10 } else { 0. });
            assert!((r.point.norm() - r.range).abs() < 1e-5);
            assert_eq!((r.intensity, r.body), (0., None));
        }
    }
}

#[test]
fn point_noise_matches_both_branches() {
    let mut input = Vec::new();
    let mut runs = 0;
    for row in table() {
        if row[0] == 2. {
            input = row[1..].to_vec();
        }
        if row[0] != 3. {
            continue;
        }
        runs += 1;
        let formulas = FORMULAS[row[1] as usize];
        let noise = Noise {
            range: input[1],
            horizontal: input[2],
            vertical: input[3],
            intensity: input[4],
        };
        let mut seed = input[0] as u32;
        let points = input[5..].as_chunks::<4>().0;
        let expected = row[2..].as_chunks::<4>().0;
        assert_eq!(points.len(), expected.len());
        for (&[x, y, z, i], &[ex, ey, ez, ei]) in points.iter().zip(expected) {
            let p = Vec3::new(x, y, z);
            let (q, intensity) = formulas.lidar_noise(noise, p, i, &mut seed).unwrap();
            // The arccosine of the CUDA kernel amplifies the rounding of its
            // argument by the inverse sine of the azimuth.
            let range = p.norm() + 1e-6;
            let cosine = x / (range * (z / range).asin().cos());
            let sine = (1. - cosine * cosine).max(0.).sqrt();
            let amplify = if formulas == Formulas::Cuda {
                1. / sine.max(1e-4)
            } else {
                1.
            };
            let bound = 1e-6 * p.norm().max(1.) * (1. + 0.2 * amplify);
            let error = (q - Vec3::new(ex, ey, ez)).norm();
            assert!(error < bound, "{formulas:?} {p:?}: {error} {bound}");
            assert!((intensity - ei).abs() < 1e-6);
        }
        // The same points as a scan. Its filter removes zero intensities.
        let scan: Vec<_> = (points.iter())
            .map(|&[x, y, z, intensity]| Return {
                point: Vec3::new(x, y, z),
                range: Vec3::new(x, y, z).norm(),
                intensity,
                body: None,
            })
            .filter(|r| r.range > 0.)
            .collect();
        let cloud = formulas
            .point_cloud(&scan, 0., noise, input[0] as u32)
            .unwrap();
        assert_eq!(cloud.next_seed, seed);
        if formulas == Formulas::Cpu {
            assert_eq!(
                lidar::point_cloud(&scan, 0., noise, input[0] as u32).unwrap(),
                cloud
            );
        }
    }
    assert_eq!(runs, 6);
}

#[test]
fn camera_filters_match_both_branches() {
    let bytes = |v: &[f64]| v.iter().map(|&v| v as u8).collect::<Vec<_>>();
    let (mut seed, mut input) = (0, Vec::new());
    let mut runs = 0;
    for row in table() {
        match row[0] as usize {
            4 => (seed, input) = (row[1] as u32, bytes(&row[2..])),
            5 => {
                let (a, b) = (row[3] as f32, row[4] as f32);
                let noise = match row[2] as usize {
                    0 => CameraNoise::Gaussian { mean: a, stdev: b },
                    _ => CameraNoise::PixelDependent {
                        slope: a,
                        intercept: b,
                    },
                };
                let mut frame = input.clone();
                let formulas = FORMULAS[row[1] as usize];
                formulas.camera_noise(noise, &mut frame, seed).unwrap();
                assert_eq!(frame, bytes(&row[5..]), "{formulas:?} {noise:?}");
                runs += 1;
            }
            6 => {
                let gray = FORMULAS[row[1] as usize].grayscale(&input).unwrap();
                assert_eq!(gray, bytes(&row[2..]));
                runs += 1;
            }
            _ => {}
        }
    }
    assert_eq!(runs, 8);
    // The functions without an argument keep the CUDA formula.
    assert_eq!(Formulas::Cuda.grayscale(&input), image::grayscale(&input));
    for formulas in FORMULAS {
        assert!(formulas.grayscale(&input[1..]).is_none());
        let mut frame = input.clone();
        formulas
            .camera_noise(CameraNoise::None, &mut frame, 1)
            .unwrap();
        assert_eq!(frame, input);
        assert!(formulas
            .camera_noise(CameraNoise::None, &mut frame[1..], 1)
            .is_none());
        let noise = CameraNoise::Gaussian {
            mean: 0.,
            stdev: -1.,
        };
        assert!(formulas
            .camera_noise(noise, &mut input.clone(), 1)
            .is_none());
    }
}

#[test]
fn physical_filters_match_the_kernels() {
    let single = |v: &[f64]| v.iter().map(|&v| v as f32).collect::<Vec<_>>();
    let mut input = Vec::new();
    let (mut seed, mut width, mut height) = (0, 0, 0);
    let mut runs = 0;
    for row in table() {
        if row[0] == 7. {
            seed = row[1] as u32;
            [width, height] = [row[2], row[3]].map(|v| v as usize);
            input = single(&row[4..]);
        }
        if row[0] != 8. {
            continue;
        }
        runs += 1;
        let p: [f32; 10] = std::array::from_fn(|i| row[2 + i] as f32);
        let expected = single(&row[12..]);
        let mut image = input.clone();
        let three = |i: usize| [p[i], p[i + 1], p[i + 2]];
        // Pixels near the right and the lower border, where the kernel of the blur
        // reads the next row.
        let mut border = vec![false; width * height];
        let curve = [Curve::Gamma(p[7]), Curve::Sigmoid, Curve::Linear];
        match row[1] as usize {
            0 => {
                let blur = Defocus {
                    focal_length: p[0],
                    focus_distance: p[1],
                    f_number: p[2],
                    pixel_size: p[3],
                    gain: p[4],
                    bias: p[5],
                    compiled_quirks: false,
                };
                let sizes: Vec<_> = input
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|q| blur.kernel(q[3]))
                    .collect();
                assert!(sizes.contains(&0) && sizes.iter().any(|&s| s >= 7));
                for (i, size) in sizes.iter().enumerate() {
                    let (x, y) = (i % width + size / 2, i / width + size / 2);
                    border[i] = *size > 1 && (x >= width || y >= height);
                }
                image = blur.apply(&input, width, height).unwrap();
                assert!(blur.apply(&input, width, height + 1).is_none());
            }
            1 => vignette(&mut image, width, height, p[0], p[1], p[2]).unwrap(),
            2 => Exposure {
                f_number: p[0],
                time: p[1],
                pixel_size: p[2],
                light: p[3],
                efficiencies: three(4),
                gain: p[7],
            }
            .apply(&mut image)
            .unwrap(),
            3 => Electrons {
                time: p[0],
                dark_currents: three(1),
                gains: three(4),
                read_noise: three(7),
                compiled_quirks: false,
            }
            .apply(&mut image, seed)
            .unwrap(),
            kind => Response {
                curve: curve[kind - 4],
                iso: p[0],
                gains: three(1),
                biases: three(4),
            }
            .apply(&mut image)
            .unwrap(),
        }
        let mut differ = 0;
        for (i, (a, b)) in image.iter().zip(&expected).enumerate() {
            // A dark pixel has no logarithm.
            if !b.is_finite() {
                assert!(!a.is_finite());
                continue;
            }
            // Two f32 ulps: the largest measured difference off the border is
            // 1.79e-7 relative (1.5 ulps) in the vignette, 6.0e-8 in the
            // sigmoid response and zero in the other filters.
            let same = (a - b).abs() <= 2. * f32::EPSILON * b.abs().max(1.);
            if border[i / 4] {
                differ += usize::from(!same);
            } else {
                assert!(same, "filter {} value {i}: {a} {b}", row[1]);
            }
        }
        assert_eq!(differ > 0, row[1] == 0., "filter {}", row[1]);
    }
    assert_eq!(runs, 8);
}

// Bytes must match exactly: both sides round the same f32 formulas, and the
// truncation of p * 255.999 is the only step that can flip, which no row does.
#[test]
fn exposure_correction_matches_the_kernels() {
    let mut runs = 0;
    let mut filter = None;
    for row in table() {
        if row[0] == 9. {
            let p: Vec<f32> = row[1..10].iter().map(|&v| v as f32).collect();
            let correct = ExposureCorrect {
                a0: p[0],
                a1: p[1],
                a2: p[2],
                b0: p[3],
                b1: p[4],
                b2: p[5],
                time: p[6],
                compiled_quirks: false,
            };
            assert_eq!(correct.coefficients(), (p[7], p[8]));
            let image: Vec<u8> = row[10..].iter().map(|&v| v as u8).collect();
            filter = Some((correct, image));
        }
        if row[0] != 10. {
            continue;
        }
        let (correct, image) = filter.take().unwrap();
        let expected: Vec<u8> = row[1..].iter().map(|&v| v as u8).collect();
        // A red channel at 0 and 255 only has no mean.
        let saturated = image.chunks(4).all(|p| p[0] == 0 || p[0] == 255);
        let mut compiled = image.clone();
        let quirks = ExposureCorrect {
            compiled_quirks: true,
            ..correct
        };
        quirks.apply(&mut compiled).unwrap();
        assert_eq!(compiled, expected, "{correct:?}");
        let mut documented = image.clone();
        correct.apply(&mut documented).unwrap();
        for (i, (a, b)) in documented.iter().zip(&expected).enumerate() {
            if saturated && i % 4 == 0 {
                assert_eq!(*a, image[i]);
            } else {
                assert_eq!(a, b, "{i}");
            }
        }
        assert_eq!(saturated, documented != compiled);
        // The R8 path: each channel of the kernels is independent, so the red
        // bytes alone as a gray image give the red bytes of the kernels.
        let red = |bytes: &[u8]| bytes.iter().step_by(4).copied().collect::<Vec<u8>>();
        let mut gray = red(&image);
        quirks.apply_gray(&mut gray).unwrap();
        assert_eq!(gray, red(&expected));
        let mut gray = red(&image);
        correct.apply_gray(&mut gray).unwrap();
        assert_eq!(gray, red(&documented));
        runs += 1;
    }
    assert_eq!(runs, 6);
}
