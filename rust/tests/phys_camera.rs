//! The filter chain of ChPhysCameraSensor against phys-camera.csv
//! (src/tests/rust/phys-camera.sh): the parameters that the sensor hands each
//! filter, its field of view, collection window and lag, the image before the
//! last conversion and the RGBA16 image.
use chrono_rs::{
    camera::{Lens, PhysCamera, PhysControl, PhysFilters, PhysGains, PhysModel, PhysNoise},
    image::physical::Curve,
};

// The C++ chain runs the CUDA kernels in f32 on the host, and Rust evaluates
// the same f32 operations in the same order. The port rounds exp, atan, cos and
// log2 once from f64, so its values are the same on each platform and through
// Wasm (phys_camera.mjs). The bound is two f32 epsilons; the parameters that
// the filters hold are exact.
const TOLERANCE: f64 = 2.4e-7;
// The atanf and cosf of the reference are one step of the last place off for
// some pixels. In cos(atan(r / f))^4 a step of the angle (1.2e-7) moves the
// factor by at most 1.3 times that step, and a step of the cosine (6e-8) by at
// most 4 times it: 3.93e-7 in all, for a largest input of 1.04.
const VIGNETTED: f64 = 4.1e-7;

struct Table {
    width: usize,
    height: usize,
    rgbd: Vec<f32>,
    cases: Vec<Case>,
}

struct Case {
    id: usize,
    head: Vec<f64>,
    develop: Option<Vec<f64>>,
    rgba16: Option<Vec<u16>>,
    threw: bool,
}

fn number(v: &str) -> f64 {
    if v.ends_with("nan") {
        return f64::NAN;
    }
    v.parse().unwrap()
}

fn table() -> Table {
    let mut table = Table {
        width: 0,
        height: 0,
        rgbd: Vec::new(),
        cases: Vec::new(),
    };
    for line in include_str!("phys-camera.csv").lines() {
        let row: Vec<f64> = line.split(',').map(number).collect();
        let case = table.cases.last_mut();
        match row[0] as usize {
            0 => {
                (table.width, table.height) = (row[1] as usize, row[2] as usize);
                table.rgbd = row[3..].iter().map(|&v| v as f32).collect();
            }
            1 => table.cases.push(Case {
                id: row[1] as usize,
                head: row[2..].to_vec(),
                develop: None,
                rgba16: None,
                threw: false,
            }),
            2 => case.unwrap().develop = Some(row[2..].to_vec()),
            3 => case.unwrap().rgba16 = Some(row[2..].iter().map(|&v| v as u16).collect()),
            _ => case.unwrap().threw = true,
        }
    }
    table
}

// The control and model parameters of the bright cases of the generator.
fn bright(curve: Curve) -> (PhysControl, PhysModel) {
    let control = PhysControl {
        f_number: 1.8,
        exposure_time: 0.02,
        iso: 0.8,
        focal_length: 0.05,
        focus_distance: 2.,
    };
    let model = PhysModel {
        sensor_width: 0.024,
        pixel_size: 4e-6,
        max_scene_light: 1e3,
        efficiencies: [0.4, 0.55, 0.3],
        gains: PhysGains {
            defocus_gain: 1.,
            defocus_bias: 0.5,
            vignetting_gain: 0.8,
            aggregator_gain: 5e5,
            curve,
            response_gains: [0.002, 0.0025, 0.0015],
            response_biases: [0.01, -0.02, 0.],
        },
        noise: PhysNoise {
            dark_currents: [5., 6., 7.],
            gains: [0.1, 0.2, 0.3],
            read_noise: [0.5, 1., 1.5],
            fpn_seed: 4321,
        },
    };
    (control, model)
}

// The sensor of each case of the generator; None for the invalid curve.
fn camera(id: usize, flags: PhysFilters, width: usize, height: usize) -> Option<PhysCamera> {
    let mut camera = PhysCamera::new(
        width as u32,
        height as u32,
        Lens::Pinhole,
        flags,
        flags.defocus,
        30.,
    )?;
    camera.compiled_quirks = true;
    let setup = match id {
        4 | 7 | 8 | 10 | 12 => Some(bright(Curve::Linear)),
        5 => Some(bright(Curve::Gamma(1.4))),
        6 | 9 => Some(bright(Curve::Sigmoid)),
        11 => return None,
        _ => None,
    };
    if let Some((control, model)) = setup {
        camera.set_control(control).unwrap();
        camera.set_model(model).unwrap();
    }
    if id == 12 {
        camera
            .set_control(PhysControl {
                f_number: 2.8,
                exposure_time: 0.01,
                iso: 1.6,
                focal_length: 0.035,
                focus_distance: 0.9,
            })
            .unwrap();
    }
    Some(camera)
}

#[test]
fn the_chain_matches_the_compiled_sensor() {
    let table = table();
    let (w, h) = (table.width, table.height);
    assert_eq!(table.cases.len(), 13);
    let (mut compared, mut outside, mut wrapped, mut largest) = (0, 0, 0, 0f64);
    for case in &table.cases {
        let head = &case.head;
        let flag = |i: usize| head[i] != 0.;
        let flags = PhysFilters {
            defocus: flag(0),
            vignetting: flag(1),
            aggregator: flag(2),
            noise: flag(3),
            response: flag(4),
        };
        let Some(camera) = camera(case.id, flags, w, h) else {
            assert!(case.threw && case.id == 11);
            continue;
        };
        let context = format!("case {}", case.id);
        assert_eq!(f64::from(camera.fov()), head[5], "{context}");
        assert_eq!(f64::from(camera.collection_window()), head[6], "{context}");
        assert_eq!(f64::from(camera.lag()), head[7], "{context}");
        assert_eq!(camera.filter_count() as f64, head[8], "{context}");
        let seed = if flags.noise {
            f64::from(camera.noise_seed())
        } else {
            0.
        };
        assert_eq!(seed, head[9], "{context}");
        let held: Vec<f64> = camera
            .filter_parameters()
            .into_iter()
            .map(f64::from)
            .collect();
        assert_eq!(held, head[10..], "{context}");

        let developed = camera.develop(&table.rgbd, camera.noise_seed()).unwrap();
        let expected = case.develop.as_ref().unwrap();
        // The pixels whose blur window reads past the buffer in C++: the row
        // img_h, or the column img_w of the last row (phys_cam_ops.cu:82-94).
        // The GPU leaves those reads undefined; the generator and
        // Defocus::compiled_quirks read zeros there.
        let past = |i: usize| {
            let half = camera.defocus().kernel(table.rgbd[4 * i + 3]) / 2;
            let (x, y) = (i % w, i / w);
            flags.defocus && half > 0 && (y + half >= h || (y + half == h - 1 && x + half >= w))
        };
        outside += (0..w * h).filter(|&i| past(i)).count();
        // The pixels that read the column img_w inside the buffer: the first
        // pixel of the next row.
        wrapped += (0..w * h)
            .filter(|&i| {
                let half = camera.defocus().kernel(table.rgbd[4 * i + 3]) / 2;
                flags.defocus && half > 0 && i % w + half >= w && i / w + half < h - 1
            })
            .count();
        let mut worst = 0f64;
        let bound = if flags.vignetting {
            VIGNETTED
        } else {
            TOLERANCE
        };
        for (i, (a, e)) in developed.iter().zip(expected).enumerate() {
            let a = f64::from(*a);
            if e.is_nan() {
                assert!(a.is_nan(), "{context} value {i}: {a} {e}");
                continue;
            }
            let error = (a - e).abs() / e.abs().max(1.);
            assert!(error <= bound, "{context} value {i}: {a} {e}");
            worst = worst.max(error);
        }
        largest = largest.max(worst);
        let rgba16 = camera.capture(&table.rgbd, camera.noise_seed()).unwrap();
        assert_eq!(&rgba16, case.rgba16.as_ref().unwrap(), "{context}");
        compared += 1;
    }
    assert_eq!(compared, 12);
    // Case 1 blurs with the constructor defaults: its windows reach both
    // borders, so the in-buffer reads of the next row are compared above.
    assert!(outside > 0 && wrapped > 0);
    println!(
        "largest error {largest:e}, {wrapped} pixels read the next row, {outside} past the buffer"
    );
}

#[test]
fn the_documented_seed_follows_the_model_parameters() {
    let (control, model) = bright(Curve::Linear);
    let all = PhysFilters {
        noise: true,
        ..Default::default()
    };
    let mut camera = PhysCamera::new(4, 3, Lens::Pinhole, all, false, 10.).unwrap();
    assert_eq!(camera.noise_seed(), 1234);
    camera.set_control(control).unwrap();
    camera.set_model(model).unwrap();
    assert_eq!(camera.noise_seed(), 4321);
    camera.compiled_quirks = true;
    assert_eq!(camera.noise_seed(), 1234);
}

#[test]
fn analytic_chain_of_the_linear_camera() {
    // Aggregation, no noise gain or read noise, and a linear response: each
    // channel is gain * iso * (value * k * qe + dark * t) + bias with
    // k = G P C^2 t / N^2.
    let (control, mut model) = bright(Curve::Linear);
    model.noise.gains = [0.; 3];
    model.noise.read_noise = [0.; 3];
    let flags = PhysFilters {
        aggregator: true,
        noise: true,
        response: true,
        ..Default::default()
    };
    let mut camera = PhysCamera::new(2, 1, Lens::Pinhole, flags, false, 10.).unwrap();
    camera.set_control(control).unwrap();
    camera.set_model(model).unwrap();
    let rgbd = [0.25, 0.5, 1., 3., 0., 0.1, 0.2, 0.];
    let out = camera.develop(&rgbd, 7).unwrap();
    let k = 5e5 * 1e3 * 4e-6f64.powi(2) * 0.02 / 1.8f64.powi(2);
    for (i, &v) in out.iter().enumerate() {
        let c = i % 4;
        if c == 3 {
            assert_eq!(v, 1.);
            continue;
        }
        let g = &model.gains;
        let electrons = f64::from(rgbd[i]) * k * f64::from(model.efficiencies[c])
            + f64::from(model.noise.dark_currents[c]) * 0.02;
        let expected =
            f64::from(g.response_gains[c]) * 0.8 * electrons + f64::from(g.response_biases[c]);
        assert!(
            (f64::from(v) - expected).abs() < 1e-6 * expected.abs().max(1.),
            "{i} {v} {expected}"
        );
    }
}

#[test]
fn invalid_parameters_leave_the_sensor_unchanged() {
    let flags = PhysFilters {
        defocus: true,
        response: true,
        ..Default::default()
    };
    assert!(PhysCamera::new(0, 4, Lens::Pinhole, flags, false, 30.).is_none());
    assert!(PhysCamera::new(2048, 1025, Lens::Pinhole, flags, false, 30.).is_none());
    assert!(PhysCamera::new(2048, 1024, Lens::Pinhole, flags, false, 30.).is_some());
    for rate in [0., -1., f32::NAN, f32::INFINITY] {
        assert!(PhysCamera::new(4, 4, Lens::Pinhole, flags, false, rate).is_none());
    }
    let mut camera = PhysCamera::new(4, 4, Lens::Pinhole, flags, true, 30.).unwrap();
    let before = camera;
    let good = PhysControl::default();
    for control in [
        PhysControl {
            f_number: 0.,
            ..good
        },
        PhysControl {
            exposure_time: -1.,
            ..good
        },
        PhysControl { iso: -1., ..good },
        PhysControl {
            iso: f32::NAN,
            ..good
        },
        PhysControl {
            focal_length: 0.,
            ..good
        },
        PhysControl {
            focus_distance: 0.012,
            ..good
        },
        PhysControl {
            focus_distance: f32::INFINITY,
            ..good
        },
    ] {
        assert!(camera.set_control(control).is_none(), "{control:?}");
        assert_eq!(camera, before);
    }
    // A FOV lens cannot see a field of view of 180 degrees or more.
    let mut wide = PhysCamera::new(4, 4, Lens::Fov, flags, false, 30.).unwrap();
    let wide_before = wide;
    let model = PhysModel {
        sensor_width: 1e9,
        ..PhysModel::default()
    };
    assert!(wide.set_model(model).is_none());
    assert_eq!(wide, wide_before);
    let good = PhysModel::default();
    let gains = good.gains;
    let noise = good.noise;
    for model in [
        PhysModel {
            sensor_width: 0.,
            ..good
        },
        PhysModel {
            pixel_size: f32::NAN,
            ..good
        },
        PhysModel {
            max_scene_light: -1.,
            ..good
        },
        PhysModel {
            efficiencies: [1., -0.1, 1.],
            ..good
        },
        PhysModel {
            gains: PhysGains {
                defocus_gain: f32::INFINITY,
                ..gains
            },
            ..good
        },
        PhysModel {
            gains: PhysGains {
                curve: Curve::Gamma(f32::NAN),
                ..gains
            },
            ..good
        },
        PhysModel {
            gains: PhysGains {
                response_biases: [0., f32::NAN, 0.],
                ..gains
            },
            ..good
        },
        PhysModel {
            noise: PhysNoise {
                read_noise: [0., 0., -1.],
                ..noise
            },
            ..good
        },
        PhysModel {
            noise: PhysNoise {
                dark_currents: [f32::INFINITY, 0., 0.],
                ..noise
            },
            ..good
        },
    ] {
        assert!(camera.set_model(model).is_none(), "{model:?}");
        assert_eq!(camera, before);
    }
    assert!(camera.develop(&[0.; 15], 1).is_none());
    assert!(camera.capture(&[0.; 4 * 16 + 4], 1).is_none());
    assert_eq!(camera.capture(&[0.; 64], 1).unwrap().len(), 64);
}

// Defect d: a negative count of electrons. The documented filter has no shot
// noise there; the compiled kernel takes sqrt of the negative count and gives
// NaN (phys_cam_ops.cu:228).
#[test]
fn a_negative_count_has_no_shot_noise_unless_compiled() {
    let flags = PhysFilters {
        noise: true,
        ..Default::default()
    };
    let mut camera = PhysCamera::new(1, 1, Lens::Pinhole, flags, false, 10.).unwrap();
    let mut model = PhysModel::default();
    model.noise.read_noise = [0.; 3];
    camera.set_model(model).unwrap();
    // Dark current 1 e/s over 0.512 s: the count is -2 + 0.512 < 0.
    let rgbd = [-2., -2., 0.25, 1.];
    let documented = camera.develop(&rgbd, 5).unwrap();
    for value in &documented[..2] {
        assert_eq!(*value, (-2. + f64::from(0.512f32)) as f32);
    }
    assert!(documented[2].is_finite() && documented[2] != 0.25 + 0.512);
    camera.compiled_quirks = true;
    let compiled = camera.develop(&rgbd, 5).unwrap();
    assert!(compiled[0].is_nan() && compiled[1].is_nan() && compiled[2].is_finite());
}

// Defect e: a blur window at the right border reads the column img_w, the
// first pixel of the next row (phys_cam_ops.cu:82-94).
#[test]
fn the_compiled_blur_reads_the_next_row_at_the_right_border() {
    use chrono_rs::image::physical::Defocus;
    // A 2 x 3 image, each pixel at 5 m, the kernel of size 3 everywhere.
    let mut blur = Defocus {
        focal_length: 0.05,
        focus_distance: 2.,
        f_number: 1.8,
        pixel_size: 1.6e-4,
        gain: 1.,
        bias: 0.,
        compiled_quirks: false,
    };
    assert_eq!(blur.kernel(5.), 3);
    let mut rgbd = vec![0f32; 4 * 6];
    for (i, p) in rgbd.chunks_mut(4).enumerate() {
        p[0] = (i + 1) as f32;
        p[3] = 5.;
    }
    let documented = blur.apply(&rgbd, 2, 3).unwrap();
    blur.compiled_quirks = true;
    let compiled = blur.apply(&rgbd, 2, 3).unwrap();
    // Pixel (1, 0) also reads (2, 0) = pixel 2 and (2, 1) = pixel 4: weights
    // g(1) g(0) and g(1) g(1) with g the unnormalized Gaussian of sigma 0.5.
    let sigma = 0.5f64;
    let g = |k: f64| {
        (-k * k / (2. * sigma * sigma)).exp() / ((2. * std::f64::consts::PI).sqrt() * sigma)
    };
    let extra = 3. * g(1.) * g(0.) + 5. * g(1.) * g(1.);
    assert!(
        (f64::from(compiled[4] - documented[4]) - extra).abs() < 1e-5,
        "{} {}",
        compiled[4],
        documented[4]
    );
    // Pixel (1, 2) of the top row reads past the buffer: zeros, so only
    // the next-row column of its own rows adds, pixel (2, 1) = pixel 4.
    let extra = 5. * g(1.) * g(1.);
    assert!((f64::from(compiled[20] - documented[20]) - extra).abs() < 1e-5);
    // The left column reads nothing new.
    assert_eq!(compiled[0], documented[0]);
}
