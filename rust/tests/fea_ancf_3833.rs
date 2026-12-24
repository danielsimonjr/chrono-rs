//! Replay of `fea-ancf-3833-*.csv`, written by `src/tests/rust/fea-ancf-3833.sh` from the compiled
//! Chrono classes `ChMaterialShellANCF` and `ChElementShellANCF_3833`, for both internal force
//! methods. The element records are replayed by `common/solid_replay.rs`.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`. For internal forces `scale` is the largest
//! internal force of the case over all its states, so that rounding noise of a stress-free state is
//! judged against the load of the case. The mesh solves (dense LU against Chrono's sparse QR on an
//! ill-conditioned system) use `1e-8`. The static solution of this mesh amplifies rounding of the Jacobian:
//! Chrono's own two internal force styles, equal in exact arithmetic, differ by 1.1e-8 (relative to
//! `max(1, |x|)`). The static comparison therefore allows twice that measured difference when it is larger
//! than `1e-8`; the fixture is not changed and the dynamic steps keep `1e-8`.
use chrono_rs::shell_ancf_3833::{new, rotated_matrix, Error, Layer, Material, Mesh, Method};

#[path = "common/replay.rs"]
mod replay;
#[path = "common/solid_replay.rs"]
mod solid_replay;
use replay::{close, parse, Report};
use solid_replay::{method, replay_elements, Class};

const MESH_TOL: f64 = 1e-8;

fn material(kind: f64, rho: f64, e: &[f64], nu: &[f64], g: &[f64]) -> Material {
    if kind == 0. {
        Material::isotropic(rho, e[0], nu[0]).expect("isotropic")
    } else {
        Material::orthotropic(
            rho,
            [e[0], e[1], e[2]],
            [nu[0], nu[1], nu[2]],
            [g[0], g[1], g[2]],
        )
        .expect("orthotropic")
    }
}

/// The layers of a case from its records 1: `layer, kind, thickness, angle, rho, E[3], nu[3], G[3]`
/// after the case number.
fn layers_of(records: &[Vec<f64>]) -> Vec<Layer> {
    records
        .iter()
        .map(|r| Layer {
            thickness: r[3],
            angle: r[4],
            material: material(r[2], r[5], &r[6..9], &r[9..12], &r[12..15]),
        })
        .collect()
}

#[test]
fn element_matches_chrono() {
    // Record 2 after the case number: x0[72], lenX, lenY, alpha, offset, density, thickness.
    let build = |h: &[f64], records: &[Vec<f64>], m: Method| {
        new(&h[..72], &layers_of(records), h[74], h[75], m)
    };
    let matrix = |records: &[Vec<f64>], layer: usize| {
        let ls = layers_of(records);
        let l = &ls[layer];
        rotated_matrix(l.material.matrix(), l.angle)
            .iter()
            .flatten()
            .copied()
            .collect()
    };
    let class = Class {
        n: 72,
        density_index: 76,
        build: &build,
        matrix: &matrix,
    };
    let mut worst = Report::default();
    let counts = replay_elements(
        include_str!("fea-ancf-3833-element.csv"),
        &class,
        &mut worst,
    );
    worst.finish();
    assert_eq!(counts[2], 5);
    assert_eq!(counts[3], 60);
    assert_eq!(counts[9], 2);
    println!(
        "element: worst relative error {:e} over {} records",
        worst.max,
        counts.iter().sum::<usize>()
    );
}

#[test]
fn both_methods_agree_on_the_reference_cases() {
    // The two internal force styles sum over the same points: the forces of one state agree.
    let forces = solid_replay::method_forces(include_str!("fea-ancf-3833-element.csv"), 72);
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
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3833-mesh.csv"));
    let layers = vec![
        Layer {
            thickness: 0.01,
            angle: 0.,
            material: Material::isotropic(1000., 2.0e7, 0.3).unwrap(),
        },
        Layer {
            thickness: 0.01,
            angle: 0.5,
            material: Material::orthotropic(
                1500.,
                [3.0e7, 1.0e7, 1.0e7],
                [0.3, 0.25, 0.2],
                [4.0e6, 3.0e6, 2.5e6],
            )
            .unwrap(),
        },
    ];
    // Records 10: id, x[9], fixed, force[3]; 11: id, nodes[8].
    let build = |m: f64| {
        let mut mesh = Mesh::new(9, [0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh.add_node(&r[1..10], &[0.; 9], r[10] == 1.).unwrap();
            mesh.set_force(id, [r[11], r[12], r[13]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids: Vec<usize> = r[1..9].iter().map(|&v| v as usize).collect();
            let reference = mesh.gather(&ids).unwrap();
            let e = new(&reference, &layers, 0.01, 0., method(m)).unwrap();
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
            let err = (2..11).fold(0f64, |m, k| m.max((a[k] - b[k]).abs()));
            err / (2..11).fold(1f64, |m, k| m.max(a[k].abs()))
        })
        .fold(0f64, f64::max);
    let static_tol = MESH_TOL.max(2. * gap);
    println!("static tolerance {static_tol:e} (difference of the methods of Chrono {gap:e})");
    let free: Vec<usize> = rows
        .iter()
        .filter(|(c, r)| *c == 10 && r[10] == 0.)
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
            close(&label, x, &r[2..11], 0., static_tol, &mut worst);
            statics += 1;
        }
        let mut mesh = build(m);
        for &i in &free {
            let a = i as f64;
            let v = [0., 0.05 * a, 0.1, 0.02 * a, 0.01, 0., 0.01, 0., 0.02 * a];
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
                let want = &r[3 + 18 * i..21 + 18 * i];
                let label = format!("method {m} step {} node {i}", r[1]);
                close(&label, &got, want, 0., MESH_TOL, &mut worst);
            }
            steps += 1;
        }
        assert_eq!(steps, 10);
    }
    assert_eq!(statics, 26);
    worst.finish();
    println!("mesh: worst relative error {:e}", worst.max);
}

#[test]
fn bad_input_is_rejected_and_state_is_kept() {
    let layer = Layer {
        thickness: 0.02,
        angle: 0.,
        material: Material::isotropic(1000., 1e7, 0.3).unwrap(),
    };
    // Corners A, B, C, D and the mid-edge nodes E, F, G, H of a flat plate with a vertical gradient.
    let corner = [(0., 0.), (0.4, 0.), (0.4, 0.2), (0., 0.2)];
    let mut points = corner.to_vec();
    for k in 0..4 {
        let (u, v) = (corner[k], corner[(k + 1) % 4]);
        points.push((0.5 * (u.0 + v.0), 0.5 * (u.1 + v.1)));
    }
    let mut x = vec![0.; 72];
    for (n, (px, py)) in points.into_iter().enumerate() {
        x[9 * n] = px;
        x[9 * n + 1] = py;
        x[9 * n + 5] = 1.;
    }
    let make = |l: &[Layer], a: f64| new(&x, l, a, 0., Method::ContInt).err();
    assert_eq!(make(&[], 0.), Some(Error::InvalidLayer));
    assert_eq!(make(&[layer], -1e-3), Some(Error::InvalidLayer));
    assert_eq!(make(&[layer], f64::NAN), Some(Error::InvalidLayer));
    let thin = Layer {
        thickness: 0.,
        ..layer
    };
    assert_eq!(make(&[thin], 0.), Some(Error::InvalidLayer));
    let short = new(&x[..71], &[layer], 0., 0., Method::PreInt);
    assert_eq!(short.err(), Some(Error::InvalidGeometry));
    let mut nan = x.clone();
    nan[7] = f64::NAN;
    assert_eq!(
        new(&nan, &[layer], 0., 0., Method::PreInt).err(),
        Some(Error::InvalidGeometry)
    );
    let mut e = new(&x, &[layer], 0.01, 0., Method::PreInt).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let mut bad = x.clone();
    bad[5] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &[0.; 72]), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let f = e.internal_forces(&x, &[0.; 72]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-6));
    assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
    assert!(e.krm(1., 0., 1.).is_ok());
    assert!(e.von_mises(&x, &[0.; 72], 3, [0.; 3]).is_err());
    assert!(e.load(&x[..12], [0.; 3], &[0.; 6], true).is_err());
    let mut mesh = Mesh::new(9, [0.; 3]).unwrap();
    assert!(mesh.add_node(&x[..8], &[0.; 9], false).is_err());
    assert!(Mesh::new(9, [f64::NAN, 0., 0.]).is_err());
}
