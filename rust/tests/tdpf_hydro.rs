//! Replay rust/tests/tdpf-hydro.csv: the real ChFsiFluidSystemTDPF (SEA-Stack's
//! HydroModel) on the 5 m BEMIO sphere and the two-body OSWEC under prescribed six-axis
//! motions, in still water, regular waves, irregular single-heading seas (excitation IRF)
//! and spread multi-partition seas (frequency domain), with kernel truncation, smoothing
//! and taper.
//!
//! Tolerance: forces are compared relative to the largest load of the body and step
//! (1e-11) and the wave kinematics to 1e-11 m and m/s. The loads sum hundreds of products
//! of 1e5 to 1e8 N terms and the transcendental functions of glibc and of the Rust
//! runtime may differ by one ulp, so an absolute 1e-11 N is below the rounding of the sums.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::tdpf::{
    ExcitationInterpolation, ExcitationMethod, Partition, TdpfDescription,
};
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::hydro::{BodyState, HydroModel, HydroOptions};

const RELATIVE: f64 = 1e-11;
const KINEMATICS: f64 = 1e-11;

fn bytes(file: &str) -> Vec<u8> {
    std::fs::read(format!(
        "{}/../data/fsi-tdpf/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

/// The settings of the scenes of src/tests/rust/tdpf-hydro.sh. Scene 0 reads them from
/// the TDPF YAML files of data/yaml/fsi/sphere_regular_waves.
pub fn scene(index: usize) -> (&'static str, usize, HydroOptions) {
    let mut o = HydroOptions::default();
    let partition = |spectrum: &str, hs: f64, tp: f64| Partition {
        spectrum: spectrum.into(),
        hs,
        tp,
        ..Partition::default()
    };
    match index {
        0 => {
            let dir = concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../data/yaml/fsi/sphere_regular_waves/"
            );
            let read = |name: &str| std::fs::read_to_string(format!("{dir}{name}")).ok();
            let text = read("tdpf.yaml").unwrap();
            let d = TdpfDescription::load("tdpf.yaml", &text, &read, Default::default()).unwrap();
            return (
                "sphere_5.0/sphere.h5",
                1,
                HydroOptions::from_description(&d),
            );
        }
        1 => {
            o.gravity = Vec3::new(0.1, -0.2, -9.81);
            o.radiation.taper_enabled = true;
            o.radiation.taper_start_fraction = 0.3;
            o.radiation.taper_end_fraction = 0.6;
            o.radiation.taper_final_amplitude = 0.25;
            o.radiation.truncation_time = 12.;
        }
        2 => {
            o.sea_state.kind = "irregular".into();
            let mut p = partition("jonswap", 2.5, 8.);
            p.gamma = 2.1;
            p.mean_direction_deg = 20.;
            o.sea_state.partitions = vec![p];
            o.sea_state.n_omega = 150;
            o.sea_state.seed = 7;
            o.ramp_duration = 4.;
            o.excitation_truncation_time = 15.;
            o.radiation.smoothing_type = "sg".into();
        }
        3 => {
            o.sea_state.kind = "irregular".into();
            let mut a = partition("pierson_moskowitz", 1.5, 6.);
            a.spreading = "cos2s".into();
            a.mean_direction_deg = -30.;
            a.s = 4.;
            let mut b = partition("jonswap", 1., 11.);
            b.spreading = "cos2s".into();
            b.mean_direction_deg = 75.;
            b.s = 180.;
            o.sea_state.partitions = vec![a, b];
            o.sea_state.n_omega = 20;
            o.sea_state.n_theta = 5;
            o.sea_state.omega_min = 0.3;
            o.sea_state.omega_max = 2.2;
            o.sea_state.depth = 40.;
            o.sea_state.seed = 1234;
            o.excitation_interpolation = ExcitationInterpolation::Polar;
            o.radiation.smoothing_type = "moving_average".into();
            o.radiation.smoothing_window = 4;
            o.ramp_duration = 2.5;
        }
        4 => {
            o.sea_state.kind = "regular".into();
            o.sea_state.amplitude = 0.8;
            o.sea_state.omega = 0.9;
            o.sea_state.direction_deg = 30.;
            o.sea_state.phase_rad = -0.4;
            return ("oswec/oswec.h5", 2, o);
        }
        5 => {
            o.sea_state.kind = "irregular".into();
            let mut p = partition("jonswap", 1.2, 9.);
            p.spreading = "cos2s".into();
            p.mean_direction_deg = 200.;
            p.s = 6.;
            o.sea_state.partitions = vec![p];
            o.sea_state.n_omega = 40;
            o.sea_state.n_theta = 3;
            o.excitation_method = ExcitationMethod::FrequencyDomain;
            return ("oswec/oswec.h5", 2, o);
        }
        _ => {
            // The elevation record that the generator writes, rebuilt from its rows.
            let text: String = rows()
                .iter()
                .filter(|r| r[0] == 3.)
                .map(|r| format!("{} : {}\n", r[2], r[3]))
                .collect();
            o.eta_record = Some(chrono_rs::tdpf::waves::parse_eta(&text).unwrap());
            o.sea_state.kind = "irregular".into();
            o.sea_state.eta_file_path = "eta.txt".into();
            o.sea_state.n_omega = 30;
            o.sea_state.omega_min = 0.4;
            o.sea_state.omega_max = 2.5;
            o.sea_state.direction_deg = 10.;
            o.sea_state.g = 9.5;
            o.compiled_quirks = true;
            o.sea_state.depth = 25.;
            o.excitation_method = ExcitationMethod::FrequencyDomain;
        }
    }
    ("sphere_5.0/sphere.h5", 1, o)
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("tdpf-hydro.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn model(index: usize) -> HydroModel {
    let (file, bodies, options) = scene(index);
    let data = BemioData::read(&bytes(file), bodies).unwrap();
    HydroModel::new(&data, bodies, &options).unwrap()
}

fn state(row: &[f64]) -> BodyState {
    let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
    BodyState {
        position: v(5),
        rotation: Quat::new(row[8], row[9], row[10], row[11]),
        velocity: v(12),
        angular_velocity: v(15),
    }
}

#[test]
fn hydro_loads_match_chrono() {
    let rows = rows();
    let mut checked = [0usize; 3];
    let (mut worst_load, mut worst_wave) = (0f64, 0f64);
    for index in 0..7 {
        let mut m = model(index);
        assert_eq!(
            m.excitation_by_impulse_response(),
            index == 2,
            "scene {index}"
        );
        let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[1] as usize == index).collect();
        // Added mass blocks.
        for r in mine.iter().filter(|r| r[0] == 0.) {
            let a = m.added_mass(r[2] as usize).unwrap();
            for (k, &v) in a.iter().flatten().enumerate() {
                assert_eq!(v, r[3 + k], "scene {index} added mass {k}");
            }
            checked[0] += 1;
        }
        // Loads: every step of the generator is evaluated; only some are printed, so
        // replay the printed states and rebuild the others from the next printed one.
        let printed: Vec<&&Vec<f64>> = mine.iter().filter(|r| r[0] == 1.).collect();
        let waves: Vec<&&Vec<f64>> = mine.iter().filter(|r| r[0] == 2.).collect();
        let last = printed.last().unwrap()[2] as usize;
        let dt = if index == 2 { 0.08 } else { 0.1 };
        let motion = [1., 1., 1., 1., 0.3, 0.2, 1.][index];
        for step in 0..=last {
            let t = step as f64 * dt;
            let here: Vec<&&&Vec<f64>> = printed.iter().filter(|r| r[2] as usize == step).collect();
            let states: Vec<BodyState> = if here.is_empty() {
                (0..m.bodies())
                    .map(|b| prescribed(&m, b, t, motion))
                    .collect()
            } else {
                here.iter().map(|r| state(r)).collect()
            };
            let forces = m.evaluate(&states, t).unwrap();
            for r in &here {
                assert_eq!(r[3], t);
                let f = forces[r[4] as usize];
                let expected = &r[18..24];
                let got = [
                    f.force.x, f.force.y, f.force.z, f.torque.x, f.torque.y, f.torque.z,
                ];
                let scale = expected.iter().fold(1f64, |a, v| a.max(v.abs()));
                for k in 0..6 {
                    worst_load = worst_load.max((got[k] - expected[k]).abs() / scale);
                    assert!(
                        (got[k] - expected[k]).abs() <= RELATIVE * scale,
                        "scene {index} step {step} body {} dof {k}: {} vs {}",
                        r[4],
                        got[k],
                        expected[k]
                    );
                }
                checked[1] += 1;
            }
            if let Some(w) = waves.iter().find(|r| r[2] as usize == step) {
                let at = Vec3::new(1.5, -2., -1.);
                let eta = m.wave().elevation(at, t);
                let u = m.wave().velocity(at, t);
                for (got, expected) in [eta, u.x, u.y, u.z].iter().zip(&w[4..8]) {
                    worst_wave = worst_wave.max((got - expected).abs());
                    assert!(
                        (got - expected).abs() <= KINEMATICS,
                        "scene {index} step {step}: {got} vs {expected}"
                    );
                }
                checked[2] += 1;
            }
        }
    }
    eprintln!("largest relative load error {worst_load:e}, largest wave error {worst_wave:e}, {checked:?}");
    assert_eq!(checked[0], 9);
    assert!(checked[1] > 400 && checked[2] > 250, "{checked:?}");
}

/// The prescribed motion of the generator for the steps that it does not print.
fn prescribed(m: &HydroModel, body: usize, t: f64, motion: f64) -> BodyState {
    let p = 0.7 * body as f64;
    let angles = Vec3::new(
        0.05 * motion * (0.9 * t + p).sin(),
        0.04 * motion * (0.6 * t + 0.2 + p).sin(),
        0.1 * motion * (0.3 * t).sin(),
    );
    let cg = m.equilibrium(body).unwrap();
    BodyState {
        position: cg
            + motion
                * Vec3::new(
                    0.3 * (0.7 * t + p).sin(),
                    0.2 * (0.5 * t + 0.3).sin(),
                    0.5 * (1.1 * t + p).sin(),
                ),
        rotation: Quat::from_cardan_xyz(angles).unwrap(),
        velocity: motion
            * Vec3::new(
                0.21 * (0.7 * t + p).cos(),
                0.1 * (0.5 * t + 0.3).cos(),
                0.55 * (1.1 * t + p).cos(),
            ),
        angular_velocity: motion
            * Vec3::new(
                0.045 * (0.9 * t + p).cos(),
                0.024 * (0.6 * t + 0.2 + p).cos(),
                0.03 * (0.3 * t).cos(),
            ),
    }
}

fn sphere() -> (BemioData, HydroOptions) {
    let (file, _, options) = scene(2);
    (BemioData::read(&bytes(file), 1).unwrap(), options)
}

fn still(m: &HydroModel, t: f64) -> BodyState {
    let mut s = BodyState {
        position: m.equilibrium(0).unwrap(),
        ..BodyState::default()
    };
    s.position.z += 0.3 * t.sin();
    s.velocity.z = 0.3 * t.cos();
    s.angular_velocity.y = 0.01;
    s
}

#[test]
fn rejected_evaluations_leave_the_model_unchanged() {
    let (data, options) = sphere();
    let mut a = HydroModel::new(&data, 1, &options).unwrap();
    let mut b = a.clone();
    let mut bad = still(&a, 0.);
    for t in [0., 0.1, 0.2] {
        assert_eq!(
            a.evaluate(&[still(&a, t)], t),
            b.evaluate(&[still(&b, t)], t)
        );
    }
    // Wrong body count, NaN inputs, a repeated or earlier time, an infinite time.
    assert!(b.evaluate(&[], 0.3).is_none());
    assert!(b.evaluate(&[still(&b, 0.3), still(&b, 0.3)], 0.3).is_none());
    bad.velocity.x = f64::NAN;
    assert!(b.evaluate(&[bad], 0.3).is_none());
    bad = still(&b, 0.3);
    bad.rotation.w = f64::INFINITY;
    assert!(b.evaluate(&[bad], 0.3).is_none());
    assert!(b.evaluate(&[still(&b, 0.2)], 0.2).is_none());
    assert!(b.evaluate(&[still(&b, 0.2)], 0.15).is_none());
    assert!(b.evaluate(&[still(&b, 0.3)], f64::INFINITY).is_none());
    for t in [0.3, 0.4] {
        let (x, y) = (
            a.evaluate(&[still(&a, t)], t).unwrap(),
            b.evaluate(&[still(&b, t)], t).unwrap(),
        );
        assert_eq!(x, y, "a rejection changed the model");
    }
}

#[test]
fn invalid_models_are_refused() {
    let (data, options) = sphere();
    let refuse = |o: &HydroOptions, bodies: usize| HydroModel::new(&data, bodies, o).unwrap_err();
    assert!(refuse(&options, 0).contains("bodies"));
    assert!(refuse(&options, 2).contains("bodies"));
    let mut o = options.clone();
    // The state space is ported (tdpf_state_space.rs); kernel smoothing with it is refused,
    // as HydroModelBuilder::Build throws.
    o.radiation.method = chrono_rs::mbs_yaml::tdpf::RadiationMethod::StateSpace;
    o.radiation.smoothing_type = "sg".into();
    assert!(refuse(&o, 1).contains("smoothing"));
    for n in [-1, chrono_rs::tdpf::waves::MAX_COMPONENTS as i32 + 1] {
        let mut o = options.clone();
        o.sea_state.n_omega = n;
        refuse(&o, 1);
    }
    // No frequency bin: zero components and no excitation, as in the C++.
    let mut o = options.clone();
    o.sea_state.n_omega = 0;
    let mut m = HydroModel::new(&data, 1, &o).unwrap();
    assert!(m.wave().components.is_empty());
    assert!(m.evaluate(&[still(&m, 0.)], 0.).is_some());
    let mut o = options.clone();
    o.sea_state.partitions[0].hs = 0.;
    assert!(refuse(&o, 1).contains("Hs"));
    o = options.clone();
    o.sea_state.partitions[0].spectrum = "bretschneider".into();
    assert!(refuse(&o, 1).contains("spectrum"));
    o = options.clone();
    o.sea_state.kind = "regular".into();
    o.sea_state.omega = 1.;
    assert!(refuse(&o, 1).contains("amplitude"));
    o.sea_state.eta_file_path = "eta.txt".into();
    o.sea_state.amplitude = 1.;
    assert!(refuse(&o, 1).contains("elevation record"));
    o.eta_record = Some(vec![[1., 0.5]]);
    assert!(refuse(&o, 1).contains("two samples"));
    assert!(chrono_rs::tdpf::waves::parse_eta("1 : 0.5\n2 ; 0.1\n")
        .unwrap_err()
        .contains("time : value"));
    assert!(chrono_rs::tdpf::waves::parse_eta("1 : x\n")
        .unwrap_err()
        .contains("malformed"));
    o = options.clone();
    o.gravity = Vec3::new(0., f64::NAN, -9.8);
    refuse(&o, 1);
}

/// The wave kinematics of the real ChFsiFluidSystemTDPF at (10, 0, -3) m and 0.7 s for a
/// regular wave (1 m, 1.3 rad/s, depth 2000 m): sphere_5.0/sphere.h5 (g = 9.81) and a copy
/// whose /simulation_parameters/g is 9.80665, for each sea state gravity. Rows: file
/// gravity, sea state gravity, elevation, velocity x, velocity z.
#[allow(clippy::excessive_precision)]
const COMPILED_GRAVITY: [[f64; 5]; 8] = [
    [
        9.81,
        0.,
        0.68751717780839749,
        0.4736217612331392,
        0.50024789539072478,
    ],
    [
        9.81,
        9.81,
        0.68751717780839749,
        0.4736217612331392,
        0.50024789539072478,
    ],
    [
        9.81,
        9.80665,
        0.68708971340995295,
        0.47325940264022964,
        0.50045474745281138,
    ],
    [
        9.81,
        9.5,
        0.64563074662264652,
        0.43889612752523283,
        0.51912477733901508,
    ],
    [
        9.80665,
        0.,
        0.68708971340995295,
        0.47325940264022964,
        0.50045474745281138,
    ],
    [
        9.80665,
        9.81,
        0.68708971340995295,
        0.47325940264022964,
        0.50045474745281138,
    ],
    [
        9.80665,
        9.80665,
        0.68708971340995295,
        0.47325940264022964,
        0.50045474745281138,
    ],
    [
        9.80665,
        9.5,
        0.68708971340995295,
        0.47325940264022964,
        0.50045474745281138,
    ],
];

/// Both kinds of file and the four sea state gravities: compiled_quirks matches the C++
/// above, the default uses a nonzero sea state gravity and else the gravity of the file.
#[test]
fn wave_gravity_matrix_matches_chrono() {
    const TOL: f64 = 1e-12;
    let (mut data, mut o) = sphere();
    for row in COMPILED_GRAVITY {
        let [file_g, sea_g, eta, u, w] = row;
        data.g = file_g;
        o.sea_state = chrono_rs::mbs_yaml::tdpf::SeaState {
            kind: "regular".into(),
            amplitude: 1.,
            omega: 1.3,
            depth: 2000.,
            g: sea_g,
            ..Default::default()
        };
        let p = Vec3::new(10., 0., -3.);
        for quirks in [true, false] {
            o.compiled_quirks = quirks;
            let m = HydroModel::new(&data, 1, &o).unwrap();
            let g = if quirks {
                // Checked against the C++ values above.
                let v = m.wave().velocity(p, 0.7);
                let e = m.wave().elevation(p, 0.7);
                for (x, y) in [(e, eta), (v.x, u), (v.z, w)] {
                    assert!((x - y).abs() <= TOL, "{row:?}: {x} vs {y}");
                }
                if file_g != 9.81 || sea_g == 0. || sea_g == 9.81 {
                    file_g
                } else {
                    sea_g
                }
            } else if sea_g == 0. {
                file_g
            } else {
                sea_g
            };
            let k = m.wave().components[0].k;
            assert_eq!(k, 1.3 * 1.3 / g, "{row:?} quirks {quirks}");
        }
    }
}

/// The gravity of the wave numbers: a nonzero sea state gravity as documented, the gravity
/// of the file as compiled when it differs from 9.81 m/s².
#[test]
fn wave_gravity_follows_the_documentation_unless_compiled() {
    let (mut data, mut o) = sphere();
    data.g = 9.80665;
    o.sea_state = chrono_rs::mbs_yaml::tdpf::SeaState {
        kind: "regular".into(),
        amplitude: 1.,
        omega: 1.3,
        depth: 2000.,
        ..Default::default()
    };
    let k = |o: &HydroOptions| HydroModel::new(&data, 1, o).unwrap().wave().components[0].k;
    for (g, quirks, expected) in [
        (0., false, 9.80665),
        (0., true, 9.80665),
        (9.5, false, 9.5),
        (9.5, true, 9.80665),
        (9.81, false, 9.81),
        (9.81, true, 9.80665),
    ] {
        o.sea_state.g = g;
        o.compiled_quirks = quirks;
        assert_eq!(k(&o), 1.3 * 1.3 / expected, "g {g} quirks {quirks}");
    }
}

/// Moving-average smoothing costs steps × window per kernel in the C++ and in the port; a
/// long kernel with a window as long is refused instead of running for minutes.
#[test]
fn long_moving_average_is_refused() {
    let (mut data, mut o) = sphere();
    let steps = 20_000;
    let b = &mut data.bodies[0];
    b.rirf_time = (0..steps).map(|i| 0.01 * i as f64).collect();
    b.rirf = chrono_rs::tdpf::bemio::Array {
        dims: [6, 6, steps],
        values: (0..36 * steps).map(|i| (i % 97) as f64).collect(),
    };
    o.radiation.smoothing_type = "moving_average".into();
    o.radiation.smoothing_window = 40_000;
    let e = HydroModel::new(&data, 1, &o).expect_err("refused");
    assert!(e.contains("moving-average"), "{e}");
    // The bound counts additions: 36 series × 20,000 steps × the odd window. A window of 277 (199,440,000
    // additions) is the largest accepted, 279 is refused.
    use chrono_rs::tdpf::hydro::MAX_SMOOTHING_WORK;
    assert!(36 * steps * 277 <= MAX_SMOOTHING_WORK && 36 * steps * 279 > MAX_SMOOTHING_WORK);
    o.radiation.smoothing_window = 277;
    assert!(HydroModel::new(&data, 1, &o).is_ok());
    o.radiation.smoothing_window = 279;
    assert!(HydroModel::new(&data, 1, &o).is_err());
    // A short window on the same kernel is accepted.
    o.radiation.smoothing_window = 5;
    assert!(HydroModel::new(&data, 1, &o).is_ok());
}

/// A negative heading wraps by one turn before the heading interpolation of a file with
/// several headings (OSWEC): -150° and 210° give the same loads.
#[test]
fn negative_headings_wrap_by_one_turn() {
    let (file, bodies, mut o) = scene(4);
    let data = BemioData::read(&bytes(file), bodies).unwrap();
    let loads = |deg: f64, o: &mut HydroOptions| {
        o.sea_state.direction_deg = deg;
        let mut m = HydroModel::new(&data, bodies, o).unwrap();
        let states: Vec<BodyState> = (0..bodies).map(|b| prescribed(&m, b, 1.3, 0.3)).collect();
        m.evaluate(&states, 1.3).unwrap()
    };
    let (a, b) = (loads(-150., &mut o), loads(210., &mut o));
    for (x, y) in a.iter().zip(&b) {
        for (p, q) in [(x.force, y.force), (x.torque, y.torque)] {
            assert!((p - q).norm() <= 1e-9 * q.norm().max(1.), "{p:?} vs {q:?}");
        }
    }
}

/// The frequency-domain transfer holds 2 × 6 × bodies × components values: 64 bodies and
/// 65,536 wave components would need 400 MiB and are refused like the other tables.
#[test]
fn large_frequency_domain_transfer_is_refused() {
    let (mut data, mut o) = sphere();
    let n = 64;
    let mut body = data.bodies[0].clone();
    body.rirf_time.truncate(1);
    body.rirf = chrono_rs::tdpf::bemio::Array {
        dims: [6, 6 * n, 1],
        values: vec![0.; 36 * n],
    };
    data.bodies = vec![body; n];
    o.sea_state.n_omega = 65_536;
    o.sea_state.n_theta = 1;
    o.excitation_method = ExcitationMethod::FrequencyDomain;
    let Err(e) = HydroModel::new(&data, n, &o) else {
        panic!("accepted")
    };
    assert!(e.contains("excitation"), "{e}");
    // One body with the same sea state stays within the limit.
    let mut one = data.clone();
    one.bodies.truncate(1);
    one.bodies[0].rirf.dims = [6, 6, 1];
    one.bodies[0].rirf.values.truncate(36);
    assert!(HydroModel::new(&one, 1, &o).is_ok());
}

/// A RIRF time before zero asks for a velocity after the newest sample, which
/// `InterpolateVelocity6D` refuses with an exception; the evaluation is refused and the
/// model keeps its history.
#[test]
fn unbracketed_radiation_query_is_refused() {
    let (mut data, mut o) = sphere();
    data.bodies[0].rirf_time[0] = -0.1;
    o.sea_state.kind = "none".into();
    let mut m = HydroModel::new(&data, 1, &o).unwrap();
    assert!(m.evaluate(&[still(&m, 0.)], 0.).is_some());
    assert!(m.evaluate(&[still(&m, 0.1)], 0.1).is_none());
}

/// An irregular sea of one JONSWAP partition between `low` and `high` rad/s.
fn irregular(spectrum: &str, n: i32, low: f64, high: f64) -> chrono_rs::mbs_yaml::tdpf::SeaState {
    chrono_rs::mbs_yaml::tdpf::SeaState {
        kind: "irregular".into(),
        n_omega: n,
        omega_min: low,
        omega_max: high,
        partitions: vec![Partition {
            spectrum: spectrum.into(),
            hs: 2.,
            tp: 12.,
            gamma: 3.3,
            spreading: "none".into(),
            ..Partition::default()
        }],
        ..Default::default()
    }
}

#[test]
fn frequency_grid_ends_at_omega_max() {
    use chrono_rs::tdpf::waves::sample;
    use std::f64::consts::TAU;
    // Eigen's LinSpaced sets the last frequency to `high` itself; low + (n - 1) step misses it
    // by rounding for this grid, which the loads cannot see.
    let (low, high, n) = (0.3, 1.1, 7);
    let (fl, fh) = (low / TAU, high / TAU);
    let step = (fh - fl) / (n - 1) as f64;
    assert_ne!(
        fl + (n - 1) as f64 * step,
        fh,
        "the grid must exercise the last-point branch"
    );
    let c = sample(&irregular("jonswap", n, low, high), 0., 9.81).unwrap();
    assert_eq!(c.len(), n as usize);
    assert_eq!(c.last().unwrap().omega, TAU * fh);
    assert_eq!(c[0].omega, TAU * fl);
    // Spectrum names are case-insensitive, as SEA-Stack lowercases them.
    let upper = sample(&irregular("JONSWAP", n, low, high), 0., 9.81).unwrap();
    assert_eq!(upper, c);
    assert!(sample(&irregular("bretschneider", n, low, high), 0., 9.81).is_err());
}

#[test]
fn elevation_records_stop_at_the_sample_limit() {
    use chrono_rs::tdpf::waves::{parse_eta, MAX_ETA_SAMPLES};
    let line = "0.5 : 0.25\n";
    let full = line.repeat(MAX_ETA_SAMPLES);
    assert_eq!(parse_eta(&full).unwrap().len(), MAX_ETA_SAMPLES);
    assert!(parse_eta(&(full + line)).is_err());
    assert_eq!(parse_eta("1 : 2\n3:4").unwrap(), vec![[1., 2.], [3., 4.]]);
    assert!(parse_eta("1 2").is_err());
}

#[test]
fn wave_acceleration_is_the_time_derivative_of_the_velocity() {
    use chrono_rs::tdpf::waves::{wave_number, WaveComponent, WaveField};
    // Deep water, where no stretching moves the point with the elevation: central differences
    // of the velocity to 1e-7 of the acceleration scale.
    for depth in [0.] {
        let field = WaveField {
            components: [(0.9, 0.7, 0.4, 0.3), (1.3, 0.3, -0.8, 1.1)]
                .iter()
                .map(|&(omega, amplitude, direction, phase)| WaveComponent {
                    omega,
                    k: wave_number(omega, depth, 9.81).unwrap(),
                    direction,
                    amplitude,
                    phase,
                })
                .collect(),
            depth,
        };
        let p = Vec3::new(1.5, -2., -6.);
        for t in [0.3, 1.7, 4.2] {
            let h = 1e-5;
            let a = field.acceleration(p, t);
            let (v1, v0) = (field.velocity(p, t + h), field.velocity(p, t - h));
            let fd = (v1 - v0) * (0.5 / h);
            let scale = a.norm().max(0.1);
            assert!(
                (fd - a).norm() <= 1e-7 * scale,
                "depth {depth} t {t}: {fd:?} vs {a:?}"
            );
        }
    }
}
