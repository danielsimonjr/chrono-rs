//! Replay rust/tests/tdpf-joints.csv: bodies with joints in the real ChFsiSystemTDPF
//! (ChSystemNSC, SparseLU on the KKT system that carries the added mass of
//! ChLoadHydrodynamics, Euler implicit linearized), 200 steps of 0.02 s each:
//! the OSWEC flap on a ChLinkLockRevolute to its base, the base on a ChLinkLockLock to
//! ground with an initial offset whose C / h exceeds the 0.6 m/s clamp; the RM3 float and
//! plate on a ChLinkLockPrismatic with a ChLinkTSDA power take-off; the 5 m sphere on a
//! ChLinkLockRevolute with ground as first body and a ChLinkTSDA mooring.
//!
//! Tolerance, declared before the comparison: positions, quaternions and velocities to
//! 1e-11 (m, m/s, rad/s) and the loads to 1e-11 of the largest load of the body and step
//! (largest seen: 1.6e-13 and 2.5e-14).
//! Chrono factors the sparse KKT matrix with SuperLU-style supernodal LU; this port solves
//! the Schur complement by Gaussian elimination. Both are exact to rounding, which
//! accumulates over 200 steps.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::mbs_yaml::tdpf::SeaState;
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::constraints::{FloatingLink, LockKind, MAX_LINKS};
use chrono_rs::tdpf::floating::{FloatingBody, FloatingSystem};
use chrono_rs::tdpf::hydro::{HydroModel, HydroOptions};
use std::f64::consts::TAU;

const STATE: f64 = 1e-11;
const LOAD: f64 = 1e-11;
const DT: f64 = 0.02;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tdpf-joints.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn diag(v: [f64; 3]) -> [[f64; 3]; 3] {
    [[v[0], 0., 0.], [0., v[1], 0.], [0., 0., v[2]]]
}

/// A frame as `ChFramed(pos, rot)` builds it: the rotation is not normalized.
fn frame(position: Vec3, rotation: Quat) -> Frame {
    Frame { position, rotation }
}

fn at(p: [f64; 3]) -> Frame {
    frame(Vec3::new(p[0], p[1], p[2]), Quat::IDENTITY)
}

/// BEMIO file, masses and inertias, links and options of a scene.
type Scene = (
    &'static str,
    Vec<(f64, [[f64; 3]; 3])>,
    Vec<FloatingLink>,
    HydroOptions,
);

/// Bodies, links and options of scene `index` of src/tests/rust/tdpf-joints.sh.
fn scene(index: usize) -> Scene {
    let mut o = HydroOptions {
        gravity: Vec3::new(0., 0., -9.81),
        ..HydroOptions::default()
    };
    match index {
        0 => {
            o.sea_state = SeaState {
                kind: "regular".into(),
                amplitude: 0.5,
                omega: TAU / 8.,
                ..SeaState::default()
            };
            let off = Quat::from_cardan_xyz(Vec3::new(0.01, 0., 0.02)).unwrap();
            let links = vec![
                FloatingLink::Lock {
                    kind: LockKind::Lock,
                    body1: Some(1),
                    body2: None,
                    frame1: Frame::default(),
                    frame2: frame(Vec3::new(0.02, -0.01, 0.015), off),
                },
                FloatingLink::Lock {
                    kind: LockKind::Revolute,
                    body1: Some(1),
                    body2: Some(0),
                    frame1: frame(Vec3::new(0., 0., -8.9), Quat::ROTATE_Y_TO_Z),
                    frame2: frame(Vec3::new(0., 0., -8.9), Quat::ROTATE_Y_TO_Z),
                },
            ];
            let bodies = vec![
                (1.27e5, diag([0.65e6, 1.85e6, 0.31e6])),
                (1e6, diag([1e6; 3])),
            ];
            ("oswec/oswec.h5", bodies, links, o)
        }
        1 => {
            o.sea_state = SeaState {
                kind: "regular".into(),
                amplitude: 0.8,
                omega: TAU / 6.,
                direction_deg: 20.,
                ..SeaState::default()
            };
            let links = vec![
                FloatingLink::Lock {
                    kind: LockKind::Prismatic,
                    body1: Some(0),
                    body2: Some(1),
                    frame1: at([0., 0., -0.72]),
                    frame2: at([0., 0., -21.29]),
                },
                FloatingLink::Spring {
                    body1: Some(0),
                    body2: Some(1),
                    point1: Vec3::new(0., 0., -0.72),
                    point2: Vec3::new(0., 0., -21.29),
                    stiffness: 5e5,
                    damping: 1.2e6,
                },
            ];
            let bodies = vec![
                (725834., diag([20907301.0, 21306090.66, 37085481.11])),
                (886691., diag([94419614.57, 94407091.24, 28542224.82])),
            ];
            ("rm3/rm3.h5", bodies, links, o)
        }
        3 => {
            let links = vec![
                FloatingLink::Spring {
                    body1: None,
                    body2: Some(0),
                    point1: Vec3::new(0., 0., -30.),
                    point2: Vec3::new(1.0, 0.5, -2.0),
                    stiffness: 2e4,
                    damping: 5e3,
                },
                FloatingLink::Spring {
                    body1: Some(0),
                    body2: None,
                    point1: Vec3::new(-1.5, 0.8, -1.0),
                    point2: Vec3::new(10., -5., -30.),
                    stiffness: 3e4,
                    damping: 2e3,
                },
            ];
            (
                "sphere_5.0/sphere.h5",
                vec![(261.8e3, diag([2.6e6, 2.8e6, 3.0e6]))],
                links,
                o,
            )
        }
        _ => {
            let links = vec![
                FloatingLink::Lock {
                    kind: LockKind::Revolute,
                    body1: None,
                    body2: Some(0),
                    frame1: frame(Vec3::new(0., 4., -0.5), Quat::ROTATE_Z_TO_X),
                    frame2: frame(Vec3::new(0., 4., -0.5), Quat::ROTATE_Z_TO_X),
                },
                FloatingLink::Spring {
                    body1: None,
                    body2: Some(0),
                    point1: Vec3::new(0., 0., -30.),
                    point2: Vec3::new(1.0, 0.5, -2.0),
                    stiffness: 2e4,
                    damping: 5e3,
                },
            ];
            (
                "sphere_5.0/sphere.h5",
                vec![(261.8e3, diag([2.6e6, 2.8e6, 3.0e6]))],
                links,
                o,
            )
        }
    }
}

fn model(file: &str, n: usize, o: &HydroOptions) -> HydroModel {
    let bytes = std::fs::read(format!(
        "{}/../data/fsi-tdpf/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap();
    let data = BemioData::read(&bytes, n).unwrap();
    HydroModel::new(&data, n, o).unwrap()
}

fn system(index: usize, start: &[&Vec<f64>]) -> FloatingSystem {
    let (file, masses, links, o) = scene(index);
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
    let mut sys =
        FloatingSystem::new(model(file, masses.len(), &o), bodies, o.gravity, &[]).unwrap();
    sys.set_links(&links, 0.6).unwrap();
    sys
}

fn start(rows: &[Vec<f64>], index: usize) -> Vec<&Vec<f64>> {
    rows.iter()
        .filter(|r| r[0] as usize == index && r[1] == 0.)
        .collect()
}

fn state(b: &FloatingBody) -> [f64; 13] {
    [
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
    ]
}

/// Largest state and load errors of a replay of scene `index`, or the first value beyond
/// the tolerance.
fn replay(
    rows: &[Vec<f64>],
    index: usize,
    mut sys: FloatingSystem,
) -> Result<(f64, f64, usize), String> {
    let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] as usize == index).collect();
    let (mut worst_state, mut worst_load, mut checked) = (0f64, 0f64, 0);
    for step in 1..=200 {
        let loads = sys.step(DT).ok_or(format!("step {step} refused"))?;
        for r in mine.iter().filter(|r| r[1] as usize == step) {
            let i = r[3] as usize;
            if (sys.time() - r[2]).abs() > 1e-12 {
                return Err(format!("time {} vs {}", sys.time(), r[2]));
            }
            for (k, (g, e)) in state(&sys.bodies()[i]).iter().zip(&r[4..17]).enumerate() {
                worst_state = worst_state.max((g - e).abs());
                if (g - e).abs() > STATE {
                    return Err(format!(
                        "scene {index} step {step} body {i} value {k}: {g} vs {e}"
                    ));
                }
            }
            let f = loads[i];
            let load = [
                f.force.x, f.force.y, f.force.z, f.torque.x, f.torque.y, f.torque.z,
            ];
            let scale = r[17..23].iter().fold(1f64, |a, v| a.max(v.abs()));
            for (k, (g, e)) in load.iter().zip(&r[17..23]).enumerate() {
                worst_load = worst_load.max((g - e).abs() / scale);
                if (g - e).abs() > LOAD * scale {
                    return Err(format!(
                        "scene {index} step {step} body {i} load {k}: {g} vs {e}"
                    ));
                }
            }
            checked += 1;
        }
    }
    Ok((worst_state, worst_load, checked))
}

#[test]
fn jointed_bodies_match_chrono() {
    let rows = rows();
    let mut total = 0;
    for index in 0..4 {
        let (s, l, n) = replay(&rows, index, system(index, &start(&rows, index))).unwrap();
        println!("scene {index}: {n} samples, state {s:.1e}, load {l:.1e}");
        total += n;
    }
    assert_eq!(total, rows.len() - 6);
}

#[test]
fn the_clamp_and_the_joints_change_the_motion() {
    let rows = rows();
    // Without the clamp of C / h, the weld offset of scene 0 is corrected at once.
    let mut sys = system(0, &start(&rows, 0));
    let (_, _, links, _) = scene(0);
    sys.set_links(&links, 1e3).unwrap();
    assert!(replay(&rows, 0, sys).is_err());
    // Each scene without its links leaves the reference.
    for index in 0..4 {
        let mut sys = system(index, &start(&rows, index));
        sys.set_links(&[], 0.6).unwrap();
        assert!(replay(&rows, index, sys).is_err(), "scene {index}");
    }
    // Scene 1 without the spring (prismatic only) leaves the reference.
    let mut sys = system(1, &start(&rows, 1));
    let (_, _, links, _) = scene(1);
    sys.set_links(&links[..1], 0.6).unwrap();
    assert!(replay(&rows, 1, sys).is_err());
}

#[test]
fn invalid_links_are_refused_with_the_system_unchanged() {
    let rows = rows();
    let mut sys = system(0, &start(&rows, 0));
    let good = scene(0).2;
    let lock = |body1, body2, rotation: Quat| FloatingLink::Lock {
        kind: LockKind::Revolute,
        body1,
        body2,
        frame1: Frame::default(),
        frame2: frame(Vec3::ZERO, rotation),
    };
    let spring = |p2: Vec3, k: f64| FloatingLink::Spring {
        body1: Some(0),
        body2: None,
        point1: Vec3::ZERO,
        point2: p2,
        stiffness: k,
        damping: 0.,
    };
    let bad = [
        vec![lock(Some(2), None, Quat::IDENTITY)],
        vec![lock(None, None, Quat::IDENTITY)],
        vec![lock(Some(1), Some(1), Quat::IDENTITY)],
        vec![lock(Some(1), None, Quat::new(1., 0.1, 0., 0.))],
        vec![lock(Some(1), None, Quat::new(f64::NAN, 0., 0., 0.))],
        vec![spring(Vec3::ZERO, 1.)],
        vec![spring(Vec3::X, f64::INFINITY)],
        vec![spring(Vec3::X, 1.); MAX_LINKS + 1],
    ];
    let reference = sys.clone();
    for links in &bad {
        assert!(sys.set_links(links, 0.6).is_err());
    }
    for recovery in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(sys.set_links(&good, recovery).is_err());
    }
    // The links of before the rejections still give the reference.
    assert!(replay(&rows, 0, sys.clone()).is_ok());
    assert!(sys
        .set_links(&vec![spring(Vec3::X, 1.); MAX_LINKS], 0.6)
        .is_ok());
    sys.set_links(&good, 0.6).unwrap();
    let before = format!("{:?}", reference.bodies());
    assert_eq!(before, format!("{:?}", sys.bodies()));
    // After the first step the links are fixed; a reset reopens them.
    sys.step(DT).unwrap();
    assert!(sys.set_links(&[], 0.6).is_err());
    sys.reset();
    assert!(sys.set_links(&good, 0.6).is_ok());
    assert!(replay(&rows, 0, sys).is_ok());
}
