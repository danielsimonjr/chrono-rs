//! Replay of `fea-ancf-3813-*.csv`, written by `src/tests/rust/fea-ancf-3813.sh` from the compiled Chrono class
//! `ChElementHexaANCF_3813` (eight nodes, enhanced assumed strain, linear elastic and Mooney-Rivlin laws).
//!
//! Tolerances, declared before the comparison. Every record is compared as a whole and passes when
//! `max|got - want| <= tol * max(1, max|want|, scale)`; for internal forces `scale` is the largest internal force of the
//! case over its states. The linear elastic cases use `tol = 1e-11`. The Mooney-Rivlin tangent of Chrono is a forward
//! difference with the step `1e-6`, so the rounding of two stress evaluations (about ten rounding units, `1.1e-16`
//! each) divided by the step bounds its relative error at `1e-9`: the stiffness and damping matrices of those cases
//! use `1e-9`, and so does the internal force after the Newton iteration that uses this tangent. The mesh solves
//! (dense LU against Chrono's sparse QR on an ill-conditioned system) use `1e-8` in both laws.
use chrono_rs::hexa_ancf_3813::{Error, Hexa3813, Law, Material, Mesh};

#[path = "common/replay.rs"]
mod replay;
use replay::{close, mat_vec, parse, Report};

const TOL: f64 = 1e-11;
const TOL_RUBBER: f64 = 1e-9;
const MESH_TOL: f64 = 1e-8;

/// A record 1: `case, law, E, nu, rho, beta, c1, c2`.
fn material(r: &[f64]) -> (Material, Law) {
    let material = Material::new(r[2], r[3], r[4])
        .and_then(|m| {
            m.with_damping(chrono_rs::tetra::Rayleigh {
                alpha: 0.,
                beta: r[5],
            })
        })
        .expect("material");
    let law = if r[1] == 0. {
        Law::LinearElastic
    } else {
        Law::MooneyRivlin { c1: r[6], c2: r[7] }
    };
    (material, law)
}

fn probe(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| (0.7 * i as f64 + 0.3).sin() + 0.2 * (1.3 * i as f64).cos())
        .collect()
}

#[test]
fn element_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3813-element.csv"));
    let mut scale = std::collections::BTreeMap::new();
    for (_, r) in rows.iter().filter(|(c, _)| *c == 3) {
        let top = scale.entry(r[0] as u32).or_insert(0f64);
        *top = r[26..50].iter().fold(*top, |m, v| m.max(v.abs()));
    }
    let mut specs = std::collections::BTreeMap::new();
    let mut elements = std::collections::BTreeMap::new();
    let (mut linear, mut rubber) = (Report::default(), Report::default());
    let mut counts = [0usize; 14];
    let w = probe(24);
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        let id = r[0] as u32;
        let (worst, tangent_tol) = match specs.get(&id) {
            Some((_, Law::MooneyRivlin { .. })) => (&mut rubber, TOL_RUBBER),
            _ => (&mut linear, TOL),
        };
        match code {
            1 => {
                specs.insert(id, material(r));
            }
            2 => {
                let (m, law) = &specs[&id];
                let e = Hexa3813::new(&r[1..25], [r[25], r[26], r[27]], m, *law).unwrap();
                close("density", &[e.density()], &r[28..29], 0., TOL, &mut linear);
                elements.insert(id, e);
            }
            10 => {
                // The mass matrix is available before the first force evaluation.
                let e = elements.get_mut(&id).unwrap();
                close(
                    &format!("case {id} M"),
                    &e.krm(0., 0., 1.).unwrap(),
                    &r[1..],
                    0.,
                    TOL,
                    worst,
                );
                assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
            }
            8 => {
                let e = elements.get_mut(&id).unwrap();
                close(
                    &format!("case {id} gravity"),
                    &e.gravity_forces([r[1], r[2], r[3]]),
                    &r[4..28],
                    0.,
                    TOL,
                    worst,
                );
            }
            3 => {
                let e = elements.get_mut(&id).unwrap();
                let label = format!("case {id} state {}", r[1]);
                let f = e.internal_forces(&r[2..26], &[0.; 24]).unwrap();
                close(
                    &format!("{label} Fi"),
                    &f,
                    &r[26..50],
                    scale[&id],
                    tangent_tol,
                    worst,
                );
                let k = e.krm(1., 0., 0.).unwrap();
                close(
                    &format!("{label} K"),
                    &k,
                    &r[50..626],
                    0.,
                    tangent_tol,
                    worst,
                );
                let d = e.krm(0., 1., 0.).unwrap();
                close(
                    &format!("{label} R"),
                    &d,
                    &r[626..1202],
                    0.,
                    tangent_tol,
                    worst,
                );
                let eas = e.eas_parameters();
                close(
                    &format!("{label} alpha"),
                    &eas,
                    &r[1202..1211],
                    0.,
                    tangent_tol,
                    worst,
                );
                // The matrix-vector products are what the solver uses: compare them too, and the combination.
                close(
                    &format!("{label} Kw"),
                    &mat_vec(&k, &w),
                    &mat_vec(&r[50..626], &w),
                    0.,
                    tangent_tol,
                    worst,
                );
                let combined: Vec<f64> = (0..576)
                    .map(|i| 0.7 * r[50 + i] + 1.3 * r[626 + i])
                    .collect();
                close(
                    &format!("{label} krm"),
                    &e.krm(0.7, 1.3, 0.).unwrap(),
                    &combined,
                    0.,
                    tangent_tol,
                    worst,
                );
            }
            13 => {
                let e = elements.get_mut(&id).unwrap();
                let f: [f64; 6] = r[4..10].try_into().unwrap();
                let (q, det) = e.load([r[1], r[2], r[3]], &f).unwrap();
                close(&format!("case {id} NF"), &q, &r[10..34], 0., TOL, worst);
                close(
                    &format!("case {id} detJ"),
                    &[det],
                    &r[34..35],
                    0.,
                    TOL,
                    worst,
                );
            }
            4 => {
                let e = elements.get_mut(&id).unwrap();
                let (n, nx, ny, nz) = e.shape([r[1], r[2], r[3]]).unwrap();
                let got: Vec<f64> = [n, nx, ny, nz].concat();
                close(&format!("case {id} shape"), &got, &r[4..36], 0., TOL, worst);
            }
            _ => panic!("record {code}"),
        }
    }
    linear.finish();
    rubber.finish();
    assert_eq!(
        (counts[1], counts[2], counts[3], counts[4], counts[8], counts[10], counts[13]),
        (4, 4, 24, 20, 4, 4, 20)
    );
    println!(
        "element: worst relative error {:e} (linear) and {:e} (Mooney-Rivlin) over {} records",
        linear.max,
        rubber.max,
        counts.iter().sum::<usize>()
    );
}

#[test]
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3813-mesh.csv"));
    let spec = |law: f64| -> (Material, Law) {
        if law == 0. {
            material(&[0., 0., 3.0e7, 0.3, 1500., 0.002, 0., 0.])
        } else {
            material(&[0., 1., 1.0e7, 0.3, 1100., 0.002, 5.5e5, 1.4e5])
        }
    };
    // Records 10: id, x[3], fixed, force[3]; 11: id, nodes[8].
    let build = |law: f64| {
        let (m, l) = spec(law);
        let mut mesh = Mesh::new(3, [0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh.add_node(&r[1..4], &[0.; 3], r[4] == 1.).unwrap();
            mesh.set_force(id, [r[5], r[6], r[7]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids: Vec<usize> = r[1..9].iter().map(|&v| v as usize).collect();
            let reference = mesh.gather(&ids).unwrap();
            let e = Hexa3813::new(&reference, [0.25, 0.3, 0.2], &m, l).unwrap();
            mesh.add_element(&ids, e).unwrap();
        }
        mesh
    };
    let free: Vec<usize> = rows
        .iter()
        .filter(|(c, r)| *c == 10 && r[4] == 0.)
        .map(|(_, r)| r[0] as usize)
        .collect();
    let mut worst = Report::default();
    let (mut statics, mut steps) = (0, 0);
    for law in [0., 1.] {
        let mut mesh = build(law);
        mesh.solve_static_linear().unwrap();
        for (_, r) in rows.iter().filter(|(c, r)| *c == 12 && r[0] == law) {
            let (x, _) = mesh.node(r[1] as usize).unwrap();
            let label = format!("static law {law} node {}", r[1]);
            close(&label, x, &r[2..5], 0., MESH_TOL, &mut worst);
            statics += 1;
        }
        let mut mesh = build(law);
        for &i in &free {
            mesh.set_velocity(i, &[0., 0.05 * i as f64, 0.1]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, r)| *c == 13 && r[0] == law) {
            mesh.step_chrono_implicit(0.002).unwrap();
            close(
                &format!("time {}", r[1]),
                &[mesh.time()],
                &r[2..3],
                0.,
                MESH_TOL,
                &mut worst,
            );
            for i in 0..mesh.node_count() {
                let (x, v) = mesh.node(i).unwrap();
                let got: Vec<f64> = x.iter().chain(v).copied().collect();
                let want = &r[3 + 6 * i..9 + 6 * i];
                let label = format!("law {law} step {} node {i}", r[1]);
                close(&label, &got, want, 0., MESH_TOL, &mut worst);
            }
            steps += 1;
        }
    }
    assert_eq!((statics, steps), (24, 20));
    worst.finish();
    println!("mesh: worst relative error {:e}", worst.max);
}

#[test]
fn bad_input_is_rejected_and_state_is_kept() {
    let (material, law) = material(&[0., 1., 1e7, 0.3, 1000., 0., 5.5e5, 1.4e5]);
    let x: Vec<f64> = [
        [0., 0., 0.],
        [0.4, 0., 0.],
        [0.4, 0.2, 0.],
        [0., 0.2, 0.],
        [0., 0., 0.1],
        [0.4, 0., 0.1],
        [0.4, 0.2, 0.1],
        [0., 0.2, 0.1],
    ]
    .concat();
    let l = [0.4, 0.2, 0.1];
    let make = |x: &[f64], l: [f64; 3]| Hexa3813::new(x, l, &material, law).err();
    assert_eq!(make(&x[..23], l), Some(Error::InvalidGeometry));
    let mut nan = x.clone();
    nan[7] = f64::NAN;
    assert_eq!(make(&nan, l), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0., 0.2, 0.1]), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0.4, -0.2, 0.1]), Some(Error::InvalidGeometry));
    assert!(Material::new(1000., -1., 0.3).is_err());
    let mut e = Hexa3813::new(&x, l, &material, law).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let mut bad = x.clone();
    bad[5] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &[0.; 24]), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    assert!(e.set_eas_parameters([f64::NAN; 9]).is_err());
    // A flat element has a singular Mooney-Rivlin state: Chrono loops for ever, the port returns an error and
    // keeps the stored parameters.
    let flat: Vec<f64> = x
        .iter()
        .enumerate()
        .map(|(k, v)| if k % 3 == 2 { 0. } else { *v })
        .collect();
    let before = e.eas_parameters();
    assert_eq!(
        e.internal_forces(&flat, &[0.; 24]),
        Err(Error::NumericalFailure)
    );
    assert_eq!(e.eas_parameters(), before);
    let f = e.internal_forces(&x, &[0.; 24]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-6));
    assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
    assert!(e.krm(1., 0., 1.).is_ok());
    assert!(e.load([0.; 3], &[f64::NAN; 6]).is_err());
    let mut mesh = Mesh::new(3, [0.; 3]).unwrap();
    assert!(mesh.add_node(&x[..2], &[0.; 3], false).is_err());
    assert!(Mesh::new(3, [f64::NAN, 0., 0.]).is_err());
    assert!(Mesh::new(12, [0.; 3]).is_ok());
    let mut empty = Mesh::new(3, [0.; 3]).unwrap();
    assert!(empty.solve_static_linear().is_err());
}
