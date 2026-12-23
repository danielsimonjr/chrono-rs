//! Replay rust/tests/tdpf-added-mass.csv: ChFsiSystemTDPF::SetBodyAddedMassBlocks after
//! initialization in the real ChFsiSystemTDPF (Euler implicit linearized). The free 5 m
//! sphere with an offset reference point (Barzilai-Borwein) gets new blocks after step 60 of
//! 120; the OSWEC flap on its hinge to a welded base (SparseLU) gets blocks with cross-body
//! terms after step 100 of 200 (the welded base hides the cross-body terms). The new blocks
//! enter unshifted.
//!
//! Tolerance, declared before the comparison: positions, quaternions and velocities to 1e-11
//! (m, m/s, rad/s) and the loads to 1e-11 of the largest load of the body and step (largest
//! seen: 1.8e-13 and 4.5e-15). Chrono multiplies by the LU inverse of the mass matrix or
//! factors the KKT matrix; this port solves the same systems by elimination.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::mbs_yaml::tdpf::SeaState;
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::constraints::{FloatingLink, LockKind};
use chrono_rs::tdpf::floating::{FloatingBody, FloatingSystem};
use chrono_rs::tdpf::hydro::{HydroModel, HydroOptions};
use std::f64::consts::TAU;

const STATE: f64 = 1e-11;
const LOAD: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tdpf-added-mass.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn diag(v: [f64; 3]) -> [[f64; 3]; 3] {
    [[v[0], 0., 0.], [0., v[1], 0.], [0., 0., v[2]]]
}

/// The blocks of the generator: `d_i (1 + 0.15 r)` on the diagonal, `s_i` at (0,4), (1,3),
/// (2,5) and their transposes in the own block, `x` on the diagonals of the cross-body blocks.
fn blocks(d: &[f64], s: &[f64], x: f64) -> Vec<Vec<f64>> {
    let n = d.len();
    (0..n)
        .map(|i| {
            let mut b = vec![0.; 36 * n];
            for r in 0..6 {
                b[r * 6 * n + 6 * i + r] = d[i] * (1. + 0.15 * r as f64);
                b[r * 6 * n + 6 * i + [4, 3, 5, 1, 0, 2][r]] = s[i];
                for j in (0..n).filter(|&j| j != i) {
                    b[r * 6 * n + 6 * j + r] = x;
                }
            }
            b
        })
        .collect()
}

/// System of scene `index`, its step, step count, step of the change and new blocks.
fn system(index: usize, start: &[&Vec<f64>]) -> (FloatingSystem, f64, usize, usize, Vec<Vec<f64>>) {
    let mut o = HydroOptions {
        gravity: Vec3::new(0., 0., -9.81),
        ..HydroOptions::default()
    };
    let (file, masses, refs) = if index == 0 {
        (
            "sphere_5.0/sphere.h5",
            vec![(261.8e3, diag([2.6e6, 2.8e6, 3.0e6]))],
            vec![Vec3::new(0.4, -0.3, 0.5)],
        )
    } else {
        o.sea_state = SeaState {
            kind: "regular".into(),
            amplitude: 0.5,
            omega: TAU / 8.,
            ..SeaState::default()
        };
        (
            "oswec/oswec.h5",
            vec![
                (1.27e5, diag([0.65e6, 1.85e6, 0.31e6])),
                (1e6, diag([1e6; 3])),
            ],
            vec![],
        )
    };
    let bytes = std::fs::read(format!(
        "{}/../data/fsi-tdpf/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap();
    let n = masses.len();
    let model = HydroModel::new(&BemioData::read(&bytes, n).unwrap(), n, &o).unwrap();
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
    let mut sys = FloatingSystem::new(model, bodies, o.gravity, &refs).unwrap();
    if index == 0 {
        return (sys, 0.015, 120, 60, blocks(&[1.5e5], &[1e4], 0.));
    }
    let hinge = Frame {
        position: Vec3::new(0., 0., -8.9),
        rotation: Quat::ROTATE_Y_TO_Z,
    };
    let links = [
        FloatingLink::Lock {
            kind: LockKind::Lock,
            body1: Some(1),
            body2: None,
            frame1: Frame::IDENTITY,
            frame2: Frame::IDENTITY,
        },
        FloatingLink::Lock {
            kind: LockKind::Revolute,
            body1: Some(1),
            body2: Some(0),
            frame1: hinge,
            frame2: hinge,
        },
    ];
    sys.set_links(&links, 0.6).unwrap();
    (sys, 0.02, 200, 100, blocks(&[6e4, 2e5], &[5e3, 1e4], -8e3))
}

fn start(rows: &[Vec<f64>], index: usize) -> Vec<&Vec<f64>> {
    rows.iter()
        .filter(|r| r[0] as usize == index && r[1] == 0.)
        .collect()
}

/// Largest errors of scene `index` with the blocks `next` set after step `change`, or the first
/// value beyond the tolerance.
fn replay(
    rows: &[Vec<f64>],
    index: usize,
    next: Option<&[Vec<f64>]>,
) -> Result<(f64, f64, usize), String> {
    let (mut sys, dt, steps, change, blocks) = system(index, &start(rows, index));
    let next = next.unwrap_or(&blocks);
    let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] as usize == index).collect();
    let (mut worst_state, mut worst_load, mut checked) = (0f64, 0f64, 0);
    for step in 1..=steps {
        let loads = sys.step(dt).ok_or(format!("step {step} refused"))?;
        if step == change {
            sys.set_added_mass_blocks(next)?;
        }
        for r in mine.iter().filter(|r| r[1] as usize == step) {
            let i = r[3] as usize;
            let b = sys.bodies()[i];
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
            for (g, e) in load.iter().zip(&r[17..23]) {
                worst_load = worst_load.max((g - e).abs() / scale);
                if (g - e).abs() > LOAD * scale {
                    return Err(format!(
                        "scene {index} step {step} body {i} load: {g} vs {e}"
                    ));
                }
            }
            checked += 1;
        }
    }
    Ok((worst_state, worst_load, checked))
}

#[test]
fn replaced_added_mass_matches_chrono() {
    let rows = rows();
    let mut total = 0;
    for index in 0..2 {
        let (s, l, n) = replay(&rows, index, None).unwrap();
        println!("scene {index}: {n} samples, state {s:.1e}, load {l:.1e}");
        total += n;
    }
    assert_eq!(total, rows.len() - 3);
}

#[test]
fn other_blocks_leave_the_reference() {
    let rows = rows();
    // Another diagonal, a sign change of the coupling and the unchanged file blocks each fail.
    // The cross-body terms of scene 1 do not show: the base is welded, its velocity is zero
    // and its rows are taken by the weld reactions.
    assert!(replay(&rows, 0, Some(&blocks(&[1.4e5], &[1e4], 0.))).is_err());
    assert!(replay(&rows, 0, Some(&blocks(&[1.5e5], &[-1e4], 0.))).is_err());
    assert!(replay(&rows, 1, Some(&blocks(&[6e4, 2e5], &[-5e3, 1e4], -8e3))).is_err());
    assert!(replay(&rows, 1, Some(&blocks(&[6e4, 2e5], &[5e3, 1e4], 0.))).is_ok());
    let (sys, ..) = system(1, &start(&rows, 1));
    let mut unchanged = sys.clone();
    let file_blocks: Vec<Vec<f64>> = (0..2)
        .map(|i| sys.model().added_mass_row(i).unwrap().to_vec())
        .collect();
    unchanged.set_added_mass_blocks(&file_blocks).unwrap();
    assert_eq!(
        format!("{:?}", unchanged.mass_matrix()),
        format!("{:?}", sys.mass_matrix())
    );
    assert!(replay(&rows, 1, Some(&file_blocks)).is_err());
}

#[test]
fn invalid_blocks_are_refused_with_the_added_mass_kept() {
    let rows = rows();
    let (mut sys, ..) = system(1, &start(&rows, 1));
    let before = sys.mass_matrix();
    let good = blocks(&[6e4, 2e5], &[5e3, 1e4], -8e3);
    let mut nan = good.clone();
    nan[1][7] = f64::NAN;
    let mut short = good.clone();
    short[0].pop();
    for bad in [good[..1].to_vec(), vec![good[0].clone(); 3], nan, short] {
        assert!(sys.set_added_mass_blocks(&bad).is_err());
        assert_eq!(sys.mass_matrix(), before);
    }
    sys.set_added_mass_blocks(&good).unwrap();
    assert_ne!(sys.mass_matrix(), before);
    // A reset keeps the replaced blocks.
    let after = sys.mass_matrix();
    sys.step(0.02).unwrap();
    sys.reset();
    assert_eq!(sys.mass_matrix(), after);
}
