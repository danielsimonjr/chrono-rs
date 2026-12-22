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
        _ => {
            o.sea_state.kind = "irregular".into();
            o.sea_state.partitions = vec![partition("jonswap", 1.2, 9.)];
            o.sea_state.n_omega = 40;
            o.excitation_method = ExcitationMethod::FrequencyDomain;
            return ("oswec/oswec.h5", 2, o);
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
    for index in 0..6 {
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
        let motion = [1., 1., 1., 1., 0.3, 0.2][index];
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
    assert_eq!(checked[0], 8);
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
        rotation: chrono_rs::rotation::quat_from_angles(
            chrono_rs::rotation::AngleSequence::CardanXyz,
            angles,
        )
        .unwrap(),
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
