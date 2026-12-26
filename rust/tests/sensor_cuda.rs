//! The CUDA filters of the lidar, the radar and the camera, against
//! sensor-cuda.csv of src/tests/rust/sensor-cuda.sh, which runs the .cu files
//! on the host.
use chrono_rs::{
    image::{
        downsample_f32, downsample_gray, downsample_rgba, downsample_u16, gaussian_rgba,
        gaussian_rgba_in_place, normalize, rgb_f32, rgba8, rgba_tensor, tensor_rgba, CameraNoise,
        ExposureCorrect, Layout,
    },
    lidar::{Noise, ReturnMode, MAX_RAYS},
    sensor::{
        scan::{clip, compact, lidar_noise, point_cloud, radar_points, reduce},
        Formulas::{self, Cpu, Cuda},
    },
};

// The kernels compute in f32, the library in f64. Each result of a kernel has a
// few roundings of values up to the largest one of the row.
const RELATIVE: f64 = 1e-6;

// The kernel of the lidar noise finds the azimuth as the arc cosine of a quotient
// with four roundings of 2^-24, two of the range and two of the cosine of the
// elevation. Near the axis of the sensor a small error of the cosine is a large
// error of the angle. This is the largest distance in metres that it moves a point.
fn azimuth_error(point: &[f32]) -> f64 {
    let [x, y, z] = [point[0], point[1], point[2]].map(f64::from);
    let range = (x * x + y * y + z * z).sqrt() + 1e-6;
    let cosine = x / (range * (z / range).asin().cos());
    let acos = |v: f64| v.clamp(-1., 1.).acos();
    let d = 4. / f64::from(1 << 24);
    range * (acos(cosine - d) - acos(cosine)).max(acos(cosine) - acos(cosine + d))
}

struct Row {
    op: usize,
    size: [usize; 2],
    p: [f32; 5],
    seed: u32,
    input: Vec<f32>,
    output: Vec<f64>,
}

fn rows() -> impl Iterator<Item = Row> {
    include_str!("sensor-cuda.csv").lines().map(|line| {
        let v: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let n = v[9] as usize;
        Row {
            op: v[0] as usize,
            size: [v[1] as usize, v[2] as usize],
            p: std::array::from_fn(|i| v[3 + i] as f32),
            seed: v[8] as u32,
            input: v[10..10 + n].iter().map(|&v| v as f32).collect(),
            output: v[10 + n..].to_vec(),
        }
    })
}

impl Row {
    fn bytes(&self) -> Vec<u8> {
        self.input.iter().map(|&v| v as u8).collect()
    }

    // Every value is equal.
    fn same<T: Copy + Into<f64>>(&self, got: Option<Vec<T>>) {
        let got: Vec<f64> = got.unwrap().into_iter().map(Into::into).collect();
        let expected: Vec<f64> = self.output.iter().map(|&v| f64::from(v as f32)).collect();
        assert_eq!(
            got, expected,
            "op {} size {:?} {:?}",
            self.op, self.size, self.p
        );
    }

    // The largest difference relative to the largest value of the row.
    fn near(&self, got: Option<Vec<f32>>) -> f64 {
        let got = got.unwrap();
        assert_eq!(got.len(), self.output.len());
        let finite = self.output.iter().filter(|v| **v < 1e9);
        let scale = finite.fold(1f64, |m, v| m.max(v.abs()));
        let mut worst = 0f64;
        for (i, (&g, &e)) in got.iter().zip(&self.output).enumerate() {
            // The range of a beam without a return is 1e10 m.
            let scale = if e >= 1e9 { e } else { scale };
            let error = (f64::from(g) - e).abs();
            let mut bound = RELATIVE * scale;
            if self.op == 9 && i % 4 < 3 {
                // Relative to the range of the point, before and after.
                let point = i / 4 * 4..i / 4 * 4 + 3;
                let before = self.input[point.clone()]
                    .iter()
                    .map(|v| v.abs())
                    .sum::<f32>();
                let after = self.output[point.clone()]
                    .iter()
                    .map(|v| v.abs())
                    .sum::<f64>();
                bound = RELATIVE * (f64::from(before) + after) + azimuth_error(&self.input[point]);
            }
            assert!(error <= bound, "op {} {i}: {g} {e}", self.op);
            worst = worst.max(error / scale);
        }
        worst
    }
}

#[test]
fn filters_match_the_kernels() {
    let mut counts = [0; 25];
    let mut worst = [0f64; 25];
    for r in rows() {
        let [w, h] = r.size;
        let [a, b, c, d, _] = r.p;
        let radius = a as usize;
        let reduced = |mode| reduce(Cuda, &r.input, r.size, radius, mode);
        let mut error = 0.;
        match r.op {
            0 => r.same(Cuda.grayscale(&r.bytes())),
            1 => r.same(clip(&r.input, a, b)),
            2 => {
                error = r.near(reduced(ReturnMode::Mean));
                // CUDA has no kernel for the last return.
                r.near(reduced(ReturnMode::Last));
            }
            3 => error = r.near(reduced(ReturnMode::Strongest)),
            4 => error = r.near(reduced(ReturnMode::First)),
            5 => error = r.near(reduced(ReturnMode::Dual)),
            6 | 7 => error = r.near(point_cloud(&r.input, r.size, a, b, c, r.op == 7)),
            8 => error = r.near(radar_points(&r.input)),
            9 => {
                let noise = Noise {
                    range: a.into(),
                    vertical: b.into(),
                    horizontal: c.into(),
                    intensity: d.into(),
                };
                let (points, _) = lidar_noise(Cuda, &r.input, noise, r.seed).unwrap();
                error = r.near(Some(points));
            }
            10 | 11 => {
                let noise = if r.op == 10 {
                    CameraNoise::Gaussian { mean: a, stdev: b }
                } else {
                    CameraNoise::PixelDependent {
                        slope: a,
                        intercept: b,
                    }
                };
                let mut image = r.bytes();
                Cuda.camera_noise(noise, &mut image, r.seed).unwrap();
                r.same(Some(image));
            }
            12 => r.same(rgb_f32(&r.bytes())),
            13 => r.same(rgba_tensor(&r.bytes(), Layout::Hwc)),
            14 => r.same(tensor_rgba(&r.input, Layout::Hwc)),
            15 => r.same(rgba_tensor(&r.bytes(), Layout::Chw)),
            16 => r.same(tensor_rgba(&r.input, Layout::Chw)),
            17 => {
                let mut values = r.input.clone();
                normalize(&mut values, a, b).unwrap();
                r.same(Some(values));
            }
            18 => {
                r.same(gaussian_rgba_in_place(&r.bytes(), w, h, radius));
                blur_keeps_the_mean(&r);
            }
            19 => r.same(downsample_rgba(&r.bytes(), w, h, radius)),
            24 => r.same(downsample_gray(&r.bytes(), w, h, radius)),
            20 => r.same(downsample_f32(&r.input, w, h, b as usize, radius)),
            21 => {
                let values: Vec<u16> = r.input.iter().map(|&v| v as u16).collect();
                for compiled_quirks in [false, true] {
                    r.same(downsample_u16(
                        &values,
                        w,
                        h,
                        b as usize,
                        radius,
                        compiled_quirks,
                    ));
                }
            }
            22 => r.same(rgba8(&r.input)),
            _ => {
                // The gain a and the offset b without the exposure time.
                let filter = ExposureCorrect {
                    a0: 0.,
                    a1: b,
                    a2: a,
                    b0: 0.,
                    b1: d,
                    b2: c,
                    time: 1.,
                    compiled_quirks: true,
                };
                let mut image = r.bytes();
                filter.apply(&mut image).unwrap();
                r.same(Some(image));
            }
        }
        counts[r.op] += 1;
        worst[r.op] = worst[r.op].max(error);
    }
    println!("largest relative error of each filter {worst:?}");
    assert_eq!(
        counts,
        [4, 9, 13, 13, 13, 13, 9, 3, 9, 27, 12, 12, 3, 3, 3, 3, 3, 3, 12, 6, 18, 18, 3, 4, 6]
    );
}

// The default blur has weights that add up to one; the compiled one does not:
// a pass with the factor 1 turns 100 into 159 and 159 into 253.
fn blur_keeps_the_mean(r: &Row) {
    let [w, h] = r.size;
    let flat = vec![100; 4 * w * h];
    let factor = r.p[0] as usize;
    assert_eq!(gaussian_rgba(&flat, w, h, factor).unwrap(), flat);
    if factor == 1 {
        assert_eq!(
            gaussian_rgba_in_place(&flat, w, h, factor).unwrap(),
            vec![253; 4 * w * h]
        );
    }
}

#[test]
fn back_ends_differ_where_the_filters_do() {
    let di = [2., 0.5, 0., 0., 4., 0.25, 0., 0., 0., 0., 0., 0.];
    // The last of the returns, and a beam without a return.
    let last = |f: Formulas| reduce(f, &[di, di, di].concat(), [6, 3], 2, ReturnMode::Last);
    let mean = f64::from((3. * 2. + 3. * 4.) / 6f32);
    assert_eq!(f64::from(last(Cuda).unwrap()[0]), mean);
    assert_eq!(last(Cpu).unwrap()[0], 4.);
    let first = |f: Formulas| reduce(f, &[0., 0.], [1, 1], 1, ReturnMode::First).unwrap();
    assert_eq!(first(Cuda), [1e10, 0.]);
    assert_eq!(first(Cpu), [0., 0.]);
    // A return at the sensor itself is not a missing one.
    let near = |mode| reduce(Cuda, &[0., 0.5], [1, 1], 1, mode).unwrap();
    assert_eq!(near(ReturnMode::First), [0., 0.5]);
    assert_eq!(near(ReturnMode::Dual), [0., 0.5, 0., 0.5]);
    // CUDA lets a negative range mirror the point; the other code does not.
    let noise = Noise {
        range: 10.,
        ..Noise::default()
    };
    let points = |f| {
        lidar_noise(f, &[0.1, 0., 0., 1.].repeat(40), noise, 1)
            .unwrap()
            .0
    };
    assert!(points(Cuda).chunks(4).any(|p| p[0] < 0.));
    assert!(points(Cpu).chunks(4).all(|p| p[0] >= 0.));
}

#[test]
fn clouds_keep_the_points_with_a_measure() {
    let mut cloud = point_cloud(&[1., 0.5, 2., 0., 3., 1.], [3, 1], 0., 0., 0., false).unwrap();
    assert_eq!(cloud, [1., 0., 0., 0.5, 2., 0., 0., 0., 3., 0., 0., 1.]);
    assert_eq!(compact(&mut cloud, 4), Some(2));
    assert_eq!(cloud, [1., 0., 0., 0.5, 3., 0., 0., 1.]);
    let radar = [
        2., 0., 0., 1., 2., 3., 0., 4., // no amplitude
        2., 0., 0., 1., 2., 3., 0.1, 5.,
    ];
    let mut points = radar_points(&radar).unwrap();
    assert_eq!(compact(&mut points, 8), Some(1));
    assert_eq!(points, [2., 0., 0., 1., 2., 3., 0.1, 5.]);
    assert_eq!(compact(&mut vec![0.; 8], 4), Some(0));
    assert_eq!(compact(&mut vec![0.; 6], 3), None);
}

#[test]
fn seeds_continue_the_noise() {
    let noise = Noise {
        range: 0.1,
        horizontal: 0.01,
        vertical: 0.02,
        intensity: 0.1,
    };
    let points = [1., 2., 0.5, 0.7, -3., 1., 0.2, 0.9];
    let (whole, last) = lidar_noise(Cuda, &points, noise, 5).unwrap();
    let (first, next) = lidar_noise(Cuda, &points[..4], noise, 5).unwrap();
    let (second, end) = lidar_noise(Cuda, &points[4..], noise, next).unwrap();
    assert_eq!([first, second].concat(), whole);
    assert_eq!(end, last);
}

// The sum of a white square needs more than 32 bits from the factor 257 on:
// 257^2 * 65535 = 2^32 + 33553919, which the kernel divides by 257^2 to 508.
#[test]
fn wide_blocks_of_16_bit_pixels_keep_their_mean() {
    let mean = |n: usize, quirks| downsample_u16(&vec![u16::MAX; n * n], n, n, 1, n, quirks);
    assert_eq!(mean(256, true).unwrap(), [u16::MAX]);
    assert_eq!(mean(257, true).unwrap(), [508]);
    assert_eq!(mean(257, false).unwrap(), [u16::MAX]);
}

#[test]
fn invalid_buffers_are_rejected() {
    let mean = |di: &[f32], size, radius| reduce(Cuda, di, size, radius, ReturnMode::Mean);
    assert!(mean(&[1.; 18], [3, 3], 2).is_some());
    for (n, size, radius) in [
        (0, [0, 0], 1),
        (17, [3, 3], 2),
        (18, [3, 2], 2),
        (18, [3, 3], 0),
        (8, [2, 2], 2),
        (18, [3, 3], usize::MAX),
        (2, [usize::MAX, 2], 1),
    ] {
        assert!(mean(&vec![1.; n], size, radius).is_none());
    }
    for bad in [f32::NAN, f32::INFINITY] {
        assert!(mean(&[1., bad], [1, 1], 1).is_none());
        assert!(clip(&[1., bad], 0., 0.).is_none());
        assert!(clip(&[1., 1.], bad, 0.).is_none());
        assert!(clip(&[1., 1.], 0., bad).is_none());
        assert!(point_cloud(&[1., bad], [1, 1], 1., 0.1, 0., false).is_none());
        assert!(point_cloud(&[1., 1.], [1, 1], bad, 0.1, 0., false).is_none());
        assert!(radar_points(&[bad; 8]).is_none());
        assert!(lidar_noise(Cuda, &[bad; 4], Noise::default(), 0).is_none());
    }
    assert!(mean(&[-1., 1.], [1, 1], 1).is_none());
    assert!(clip(&[1.; 3], 0., 0.).is_none());
    // The lowest elevation is above the highest; a dual scan needs two echoes.
    assert!(point_cloud(&[1., 1.], [1, 1], 1., 0., 0.1, false).is_none());
    assert!(point_cloud(&[1., 1.], [1, 1], 1., 0.1, 0., true).is_none());
    assert!(radar_points(&[1.; 7]).is_none());
    let bad = Noise {
        range: -1.,
        ..Noise::default()
    };
    assert!(lidar_noise(Cuda, &[1.; 4], bad, 0).is_none());
    // The largest accepted scan and one ray above.
    let most = vec![1.; 2 * MAX_RAYS + 2];
    assert_eq!(
        mean(&most[2..], [MAX_RAYS, 1], 1).unwrap().len(),
        2 * MAX_RAYS
    );
    assert!(mean(&most, [MAX_RAYS + 1, 1], 1).is_none());
    assert!(point_cloud(&most, [MAX_RAYS + 1, 1], 1., 0., 0., false).is_none());
    // The kernels read outside of an image that is not larger than their radius.
    assert!(gaussian_rgba_in_place(&[1; 16], 2, 2, 2).is_some());
    assert!(gaussian_rgba_in_place(&[1; 16], 2, 2, 3).is_none());
    assert!(gaussian_rgba_in_place(&[1; 16], 1, 4, 2).is_none());
    assert!(gaussian_rgba_in_place(&[1; 16], 2, 2, 17).is_none());
    assert!(downsample_u16(&[1; 4], 2, 2, 1, 3, false).is_none());
    assert!(downsample_u16(&[1; 5], 5, 1, 5, 1, false).is_none());
}
