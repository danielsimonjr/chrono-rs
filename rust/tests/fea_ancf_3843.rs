//! Replay of `fea-ancf-3843-*.csv`, written by `src/tests/rust/fea-ancf-3843.sh` from the compiled
//! Chrono classes `ChMaterialHexaANCF` and `ChElementHexaANCF_3843`, for both internal force methods.
//! The element records are replayed by `common/solid_replay.rs`.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`. For internal forces `scale` is the largest
//! internal force of the case over all its states, so that rounding noise of a stress-free state is
//! judged against the load of the case. The mesh solves (dense LU against Chrono's sparse QR on an
//! ill-conditioned system) use `1e-8`. The static solution of a mesh may amplify rounding of the
//! Jacobian: the static comparison allows twice the difference that Chrono's own two internal force
//! styles show in the fixture when that difference is larger than `1e-8`. The fixture is not changed.
use chrono_rs::hexa_ancf_3843::{new, Error, MaterialHexaAncf, Mesh, Method};

#[path = "common/replay.rs"]
mod replay;
#[path = "common/solid_replay.rs"]
mod solid_replay;
use replay::{close, parse, Report};
use solid_replay::{method, replay_elements, Class};

const MESH_TOL: f64 = 1e-8;

/// The material of a record 1: `case, layer, kind, rho, E[3], nu[3], G[3]`.
fn material(r: &[f64]) -> MaterialHexaAncf {
    if r[2] == 0. {
        MaterialHexaAncf::isotropic(r[3], r[4], r[7]).expect("isotropic")
    } else {
        MaterialHexaAncf::orthotropic(
            r[3],
            [r[4], r[5], r[6]],
            [r[7], r[8], r[9]],
            [r[10], r[11], r[12]],
        )
        .expect("orthotropic")
    }
}

#[test]
fn element_matches_chrono() {
    // Record 2 after the case number: x0[96], lenX, lenY, lenZ, alpha, density.
    let build = |h: &[f64], records: &[Vec<f64>], m: Method| {
        new(
            &h[..96],
            [h[96], h[97], h[98]],
            &material(&records[0]),
            h[99],
            m,
        )
    };
    let matrix = |records: &[Vec<f64>], _layer: usize| {
        material(&records[0])
            .stiffness()
            .iter()
            .flatten()
            .copied()
            .collect()
    };
    let class = Class {
        n: 96,
        density_index: 100,
        build: &build,
        matrix: &matrix,
    };
    let mut worst = Report::default();
    let counts = replay_elements(
        include_str!("fea-ancf-3843-element.csv"),
        &class,
        &mut worst,
    );
    worst.finish();
    assert_eq!(counts[2], 4);
    assert_eq!(counts[3], 48);
    assert_eq!(counts[4], 24);
    assert_eq!(counts[6], 4);
    assert_eq!(counts[7], 16);
    assert_eq!(counts[9], 4);
    assert_eq!(counts[13], 20);
    assert_eq!(counts[14], 20);
    println!(
        "element: worst relative error {:e} over {} records",
        worst.max,
        counts.iter().sum::<usize>()
    );
}

#[test]
fn both_methods_agree_on_the_reference_cases() {
    // The two internal force styles sum over the same points: the forces of one state agree.
    let forces = solid_replay::method_forces(include_str!("fea-ancf-3843-element.csv"), 96);
    let mut scale = std::collections::BTreeMap::new();
    for ((case, _), [a, b]) in &forces {
        let top = scale.entry(*case).or_insert(0f64);
        *top = a.iter().chain(b).fold(*top, |m, v| m.max(v.abs()));
    }
    for ((case, state), [a, b]) in &forces {
        let mut rep = Report::default();
        close(
            &format!("case {case} state {state}"),
            a,
            b,
            scale[case],
            1e-10,
            &mut rep,
        );
        rep.finish();
    }
}

#[test]
fn damping_below_the_threshold_matches_chrono_in_both_styles() {
    // Case 3 has alpha = 5e-11: the forces and the continuous-integration damping are zero, the
    // pre-integration damping matrix is not (Chrono keeps the coefficient in that Jacobian).
    let rows = parse(include_str!("fea-ancf-3843-element.csv"));
    let rw = |method: f64| -> f64 {
        rows.iter()
            .filter(|(c, r)| *c == 3 && r[0] == 3. && r[1] == method && r[2] == 3.)
            .map(|(_, r)| {
                r[3 + 4 * 96..3 + 5 * 96]
                    .iter()
                    .fold(0f64, |m, v| m.max(v.abs()))
            })
            .fold(0f64, f64::max)
    };
    assert_eq!(rw(0.), 0.);
    assert!(rw(1.) > 1e-7, "pre-integration R w is {:e}", rw(1.));
}

#[test]
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3843-mesh.csv"));
    let steel = MaterialHexaAncf::orthotropic(
        1500.,
        [3.0e7, 1.0e7, 1.0e7],
        [0.3, 0.25, 0.2],
        [4.0e6, 3.0e6, 2.5e6],
    )
    .unwrap();
    // Records 10: id, x[12], fixed, force[3]; 11: id, nodes[8].
    let build = |m: f64| {
        let mut mesh = Mesh::new(12, [0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh.add_node(&r[1..13], &[0.; 12], r[13] == 1.).unwrap();
            mesh.set_force(id, [r[14], r[15], r[16]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids: Vec<usize> = r[1..9].iter().map(|&v| v as usize).collect();
            let reference = mesh.gather(&ids).unwrap();
            let e = new(&reference, [0.25, 0.3, 0.2], &steel, 0.01, method(m)).unwrap();
            mesh.add_element(&ids, e).unwrap();
        }
        mesh
    };
    // The sensitivity of the static solve: the difference of the two methods of Chrono in the fixture.
    let statics: Vec<&Vec<f64>> = rows
        .iter()
        .filter(|(c, _)| *c == 12)
        .map(|(_, r)| r)
        .collect();
    let gap = statics
        .iter()
        .filter(|a| a[0] == 0.)
        .filter_map(|a| {
            statics
                .iter()
                .find(|b| b[0] == 1. && b[1] == a[1])
                .map(|b| (a, b))
        })
        .map(|(a, b)| {
            let err = (2..14).fold(0f64, |m, k| m.max((a[k] - b[k]).abs()));
            err / (2..14).fold(1f64, |m, k| m.max(a[k].abs()))
        })
        .fold(0f64, f64::max);
    let static_tol = MESH_TOL.max(2. * gap);
    println!("static tolerance {static_tol:e} (difference of the methods of Chrono {gap:e})");
    let free: Vec<usize> = rows
        .iter()
        .filter(|(c, r)| *c == 10 && r[13] == 0.)
        .map(|(_, r)| r[0] as usize)
        .collect();
    let mut worst = Report::default();
    let mut statics = 0;
    for m in [0., 1.] {
        let mut mesh = build(m);
        mesh.solve_static_linear().unwrap();
        for (_, r) in rows.iter().filter(|(c, r)| *c == 12 && r[0] == m) {
            let (x, _) = mesh.node(r[1] as usize).unwrap();
            let label = format!("static method {m} node {}", r[1]);
            close(&label, x, &r[2..14], 0., static_tol, &mut worst);
            statics += 1;
        }
        let mut mesh = build(m);
        for &i in &free {
            let a = i as f64;
            let v = [
                0.,
                0.05 * a,
                0.1,
                0.02 * a,
                0.01,
                0.,
                0.01,
                0.,
                0.02 * a,
                0.,
                0.02,
                0.01 * a,
            ];
            mesh.set_velocity(i, &v).unwrap();
        }
        let mut steps = 0;
        for (_, r) in rows.iter().filter(|(c, r)| *c == 13 && r[0] == m) {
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
                let want = &r[3 + 24 * i..27 + 24 * i];
                let label = format!("method {m} step {} node {i}", r[1]);
                close(&label, &got, want, 0., MESH_TOL, &mut worst);
            }
            steps += 1;
        }
        assert_eq!(steps, 10);
    }
    assert_eq!(statics, 24);
    worst.finish();
    println!("mesh: worst relative error {:e}", worst.max);
}

#[test]
fn bad_input_is_rejected_and_state_is_kept() {
    let material = MaterialHexaAncf::isotropic(1000., 1e7, 0.3).unwrap();
    let corners = [
        [0., 0., 0.],
        [0.4, 0., 0.],
        [0.4, 0.2, 0.],
        [0., 0.2, 0.],
        [0., 0., 0.1],
        [0.4, 0., 0.1],
        [0.4, 0.2, 0.1],
        [0., 0.2, 0.1],
    ];
    let mut x = vec![0.; 96];
    for (n, p) in corners.iter().enumerate() {
        x[12 * n..12 * n + 3].copy_from_slice(p);
        x[12 * n + 3] = 1.;
        x[12 * n + 7] = 1.;
        x[12 * n + 11] = 1.;
    }
    let l = [0.4, 0.2, 0.1];
    let make = |x: &[f64], l: [f64; 3], a: f64| new(x, l, &material, a, Method::ContInt).err();
    assert_eq!(make(&x[..95], l, 0.), Some(Error::InvalidGeometry));
    let mut nan = x.clone();
    nan[7] = f64::NAN;
    assert_eq!(make(&nan, l, 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0., 0.2, 0.1], 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0.4, -0.2, 0.1], 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, l, -1e-3), Some(Error::InvalidMaterial));
    assert_eq!(make(&x, l, f64::NAN), Some(Error::InvalidMaterial));
    assert!(MaterialHexaAncf::isotropic(1000., -1., 0.3).is_err());
    let mut e = new(&x, l, &material, 0.01, Method::PreInt).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let mut bad = x.clone();
    bad[5] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &[0.; 96]), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let f = e.internal_forces(&x, &[0.; 96]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-6));
    assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
    assert!(e.krm(1., 0., 1.).is_ok());
    assert!(e.von_mises(&x, &[0.; 96], 1, [0.; 3]).is_err());
    assert!(e.load(&x[..12], [0.; 3], &[0.; 6], false).is_err());
    let mut mesh = Mesh::new(12, [0.; 3]).unwrap();
    assert!(mesh.add_node(&x[..8], &[0.; 12], false).is_err());
    assert!(Mesh::new(12, [f64::NAN, 0., 0.]).is_err());
}
