//! Replay rust/tests/tdpf-floating.csv: free bodies in the real ChFsiSystemTDPF
//! (ChSystemNSC, Barzilai-Borwein with the inverse of the mass matrix that carries the
//! added mass of ChLoadHydrodynamics, Euler implicit linearized): the 5 m sphere in free
//! decay with tilt and spin, the sphere in regular waves at 25° with its hydrodynamic
//! reference point off the center of mass, and the OSWEC flap and base with coupled added
//! mass and radiation.
//!
//! Tolerance: positions, quaternions and velocities to 1e-10 (m, m/s, rad/s) and the loads
//! to 1e-10 of the largest load of the body and step (largest seen: 1.6e-12 and 2.3e-12). Chrono inverts the mass matrix with
//! Eigen's LU and multiplies by the inverse; this port solves the same system by
//! Gaussian elimination, which differs in the last bits and accumulates over up to 1200
//! steps.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::tdpf::SeaState;
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::floating::{FloatingBody, FloatingSystem};
use chrono_rs::tdpf::hydro::{HydroModel, HydroOptions};
use std::f64::consts::TAU;

const STATE: f64 = 1e-10;
const LOAD: f64 = 1e-10;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tdpf-floating.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn inertia(xx: [f64; 3], xy: [f64; 3]) -> [[f64; 3]; 3] {
    [
        [xx[0], xy[0], xy[1]],
        [xy[0], xx[1], xy[2]],
        [xy[1], xy[2], xx[2]],
    ]
}

/// Scene `index` of src/tests/rust/tdpf-floating.sh from the bodies of its step-0 rows.
fn system(index: usize, start: &[&Vec<f64>]) -> (FloatingSystem, f64) {
    let mut o = HydroOptions {
        gravity: Vec3::new(0., 0., -9.81),
        ..HydroOptions::default()
    };
    let (file, masses, dt, refs) = match index {
        0 => (
            "sphere_5.0/sphere.h5",
            vec![(261.8e3, inertia([2.6e6, 2.8e6, 3.0e6], [1e4, -2e4, 5e3]))],
            0.015,
            vec![],
        ),
        1 => {
            o.sea_state = SeaState {
                kind: "regular".into(),
                amplitude: 1.5,
                omega: TAU / 5.,
                direction_deg: 25.,
                ..SeaState::default()
            };
            o.ramp_duration = 5.;
            (
                "sphere_5.0/sphere.h5",
                vec![(261.8e3, inertia([2.7e6, 2.7e6, 2.9e6], [0.; 3]))],
                0.02,
                vec![Vec3::new(0.4, -0.3, 0.5)],
            )
        }
        _ => {
            o.sea_state = SeaState {
                kind: "regular".into(),
                amplitude: 0.5,
                omega: TAU / 8.,
                ..SeaState::default()
            };
            let bodies = vec![
                (127e3, inertia([1.85e6, 1.9e6, 1.7e5], [0.; 3])),
                (999e3, inertia([1e7; 3], [0.; 3])),
            ];
            ("oswec/oswec.h5", bodies, 0.02, vec![])
        }
    };
    let bytes = std::fs::read(format!(
        "{}/../data/fsi-tdpf/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap();
    let n = masses.len();
    let data = BemioData::read(&bytes, n).unwrap();
    let model = HydroModel::new(&data, n, &o).unwrap();
    let bodies = start
        .iter()
        .zip(&masses)
        .map(|(r, &(mass, inertia))| FloatingBody {
            mass,
            inertia,
            position: Vec3::new(r[4], r[5], r[6]),
            rotation: Quat::new(r[7], r[8], r[9], r[10]),
            velocity: Vec3::new(r[11], r[12], r[13]),
            angular_velocity: Vec3::new(r[14], r[15], r[16]),
        })
        .collect();
    (
        FloatingSystem::new(model, bodies, o.gravity, &refs).unwrap(),
        dt,
    )
}

#[test]
fn floating_bodies_match_chrono() {
    let rows = rows();
    let (mut worst_state, mut worst_load, mut checked) = (0f64, 0f64, 0);
    for index in 0..3 {
        let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] as usize == index).collect();
        let start: Vec<&Vec<f64>> = mine.iter().copied().filter(|r| r[1] == 0.).collect();
        let (mut sys, dt) = system(index, &start);
        let last = mine.last().unwrap()[1] as usize;
        for step in 1..=last {
            let loads = sys.step(dt).unwrap();
            for r in mine.iter().filter(|r| r[1] as usize == step) {
                let i = r[3] as usize;
                let b = sys.bodies()[i];
                assert!((sys.time() - r[2]).abs() < 1e-12);
                let got = [
                    b.position.x,
                    b.position.y,
                    b.position.z,
                    b.rotation.w,
                    b.rotation.x,
                    b.rotation.y,
                    b.rotation.z,
                    b.velocity.x,
                    b.velocity.y,
                    b.velocity.z,
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ];
                for (k, (g, e)) in got.iter().zip(&r[4..17]).enumerate() {
                    worst_state = worst_state.max((g - e).abs());
                    assert!(
                        (g - e).abs() <= STATE,
                        "scene {index} step {step} body {i} value {k}: {g} vs {e}"
                    );
                }
                let f = loads[i];
                let load = [
                    f.force.x, f.force.y, f.force.z, f.torque.x, f.torque.y, f.torque.z,
                ];
                let scale = r[17..23].iter().fold(1f64, |a, v| a.max(v.abs()));
                for (k, (g, e)) in load.iter().zip(&r[17..23]).enumerate() {
                    worst_load = worst_load.max((g - e).abs() / scale);
                    assert!(
                        (g - e).abs() <= LOAD * scale,
                        "scene {index} step {step} body {i} load {k}: {g} vs {e}"
                    );
                }
                checked += 1;
            }
        }
    }
    eprintln!("largest state error {worst_state:e}, largest relative load error {worst_load:e}, {checked} samples");
    assert!(checked > 150);
}

#[test]
fn rejected_steps_leave_the_system_unchanged() {
    let rows = rows();
    let start: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 0. && r[1] == 0.).collect();
    let (mut a, dt) = system(0, &start);
    let mut b = a.clone();
    assert_eq!(a.step(dt), b.step(dt));
    for h in [0., -dt, f64::NAN, f64::INFINITY] {
        assert!(b.step(h).is_none());
    }
    for _ in 0..3 {
        let (x, y) = (a.step(dt).unwrap(), b.step(dt).unwrap());
        assert_eq!(x, y, "a rejection changed the system");
        assert_eq!(a.bodies(), b.bodies());
    }
    b.reset();
    assert_eq!(b.time(), 0.);
    let (mut c, _) = system(0, &start);
    assert_eq!(b.step(dt), c.step(dt));
}

#[test]
fn invalid_bodies_are_refused() {
    let rows = rows();
    let start: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 0. && r[1] == 0.).collect();
    let (sys, _) = system(0, &start);
    let model = sys.model().clone();
    let body = sys.bodies()[0];
    let g = Vec3::new(0., 0., -9.81);
    let make = |b: FloatingBody| FloatingSystem::new(model.clone(), vec![b], g, &[]);
    let refused = |r: Result<FloatingSystem, String>, word: &str| {
        let Err(e) = r else {
            panic!("{word:?} accepted")
        };
        assert!(e.contains(word), "{e:?} names {word:?}");
    };
    assert!(make(body).is_ok());
    refused(
        FloatingSystem::new(model.clone(), vec![body, body], g, &[]),
        "bodies",
    );
    refused(
        FloatingSystem::new(model.clone(), vec![body], g, &[Vec3::X, Vec3::Y]),
        "reference points",
    );
    refused(
        FloatingSystem::new(model.clone(), vec![body], Vec3::new(f64::NAN, 0., 0.), &[]),
        "gravity",
    );
    type Change = fn(&mut FloatingBody);
    let cases: [(Change, &str); 6] = [
        (|b: &mut FloatingBody| b.mass = 0., "mass"),
        (|b: &mut FloatingBody| b.mass = f64::NAN, "mass"),
        (|b: &mut FloatingBody| b.inertia[0][1] = 1., "inertia"),
        (|b: &mut FloatingBody| b.inertia[2][2] = -1., "inertia"),
        (|b: &mut FloatingBody| b.rotation.w = 2., "rotation"),
        (
            |b: &mut FloatingBody| b.velocity.y = f64::INFINITY,
            "finite",
        ),
    ];
    for (change, word) in cases {
        let mut b = body;
        change(&mut b);
        refused(make(b), word);
    }
}
