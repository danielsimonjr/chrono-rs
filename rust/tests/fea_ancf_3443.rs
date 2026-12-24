//! Replay of `fea-ancf-3443-*.csv`, written by `src/tests/rust/fea-ancf-3443.sh` from the compiled
//! Chrono classes `ChMaterialShellANCF` and `ChElementShellANCF_3443`, for both internal force
//! methods. The element records are replayed by `common/solid_replay.rs`.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`. For internal forces `scale` is the largest
//! internal force of the case over all its states, so that rounding noise of a stress-free state is
//! judged against the load of the case. The mesh solves (dense LU against Chrono's sparse QR on an
//! ill-conditioned system) use `1e-8`.
use chrono_rs::shell_ancf_3443::{new, rotated_matrix, Error, Layer, Material, Mesh, Method};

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

/// The layers of a case from its records 1: `case, layer, kind, thickness, angle, rho, E[3], nu[3], G[3]`.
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
    let build = |h: &[f64], records: &[Vec<f64>], m: Method| {
        new(&h[..48], h[48], h[49], &layers_of(records), h[50], h[51], m)
    };
    let matrix = |records: &[Vec<f64>], layer: usize| {
        let l = layers_of(records)[layer];
        rotated_matrix(l.material.matrix(), l.angle)
            .iter()
            .flatten()
            .copied()
            .collect()
    };
    let class = Class {
        n: 48,
        density_index: 52,
        build: &build,
        matrix: &matrix,
    };
    let mut worst = Report::default();
    let counts = replay_elements(
        include_str!("fea-ancf-3443-element.csv"),
        &class,
        &mut worst,
    );
    worst.finish();
    assert_eq!(counts[2], 5);
    assert_eq!(counts[3], 60);
    assert_eq!(counts[9], 6);
    println!(
        "element: worst relative error {:e} over {} records",
        worst.max,
        counts.iter().sum::<usize>()
    );
}

#[test]
fn both_methods_agree_on_the_reference_cases() {
    // The two internal force styles sum over the same points: the forces of one state agree.
    for ((case, state), [a, b]) in
        &solid_replay::method_forces(include_str!("fea-ancf-3443-element.csv"), 48)
    {
        let mut rep = Report::default();
        close(
            &format!("case {case} state {state}"),
            a,
            b,
            4.2e4,
            1e-10,
            &mut rep,
        );
        rep.finish();
    }
}

#[test]
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3443-mesh.csv"));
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
    let build = |m: f64| {
        let mut mesh = Mesh::new(12, [0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh.add_node(&r[1..13], &[0.; 12], r[13] == 1.).unwrap();
            mesh.set_force(id, [r[14], r[15], r[16]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids = [r[1] as usize, r[2] as usize, r[3] as usize, r[4] as usize];
            let reference = mesh.gather(&ids).unwrap();
            let e = new(&reference, 0.5, 0.3, &layers, 0.01, 0., method(m)).unwrap();
            mesh.add_element(&ids, e).unwrap();
        }
        mesh
    };
    let mut worst = Report::default();
    let mut statics = 0;
    for m in [0., 1.] {
        let mut mesh = build(m);
        mesh.solve_static_linear().unwrap();
        for (_, r) in rows.iter().filter(|(c, r)| *c == 12 && r[0] == m) {
            let (x, _) = mesh.node(r[1] as usize).unwrap();
            close(
                &format!("static method {m} node {}", r[1]),
                x,
                &r[2..14],
                0.,
                MESH_TOL,
                &mut worst,
            );
            statics += 1;
        }
        let mut mesh = build(m);
        let free: Vec<usize> = (0..mesh.node_count())
            .filter(|&i| {
                rows.iter()
                    .any(|(c, r)| *c == 10 && r[0] as usize == i && r[13] == 0.)
            })
            .collect();
        for &i in &free {
            let a = i as f64;
            let v = [
                0.,
                0.05 * a,
                0.1,
                0.02 * a,
                0.01,
                0.,
                0.,
                0.,
                0.,
                0.01,
                0.,
                0.02 * a,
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
                close(
                    &format!("method {m} step {} node {i}", r[1]),
                    &got,
                    want,
                    0.,
                    MESH_TOL,
                    &mut worst,
                );
            }
            steps += 1;
        }
        assert_eq!(steps, 10);
    }
    assert_eq!(statics, 12);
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
    let mut x = vec![0.; 48];
    for (n, (px, py)) in [(0., 0.), (0.4, 0.), (0.4, 0.2), (0., 0.2)]
        .into_iter()
        .enumerate()
    {
        x[12 * n] = px;
        x[12 * n + 1] = py;
        x[12 * n + 3] = 1.;
        x[12 * n + 7] = 1.;
        x[12 * n + 11] = 1.;
    }
    let ok = |len: f64, l: &[Layer], a: f64| new(&x, len, 0.2, l, a, 0., Method::ContInt).err();
    assert_eq!(ok(0., &[layer], 0.), Some(Error::InvalidGeometry));
    assert_eq!(ok(f64::NAN, &[layer], 0.), Some(Error::InvalidGeometry));
    assert_eq!(ok(0.4, &[], 0.), Some(Error::InvalidLayer));
    assert_eq!(ok(0.4, &[layer], -1e-3), Some(Error::InvalidLayer));
    let short = new(&x[..47], 0.4, 0.2, &[layer], 0., 0., Method::PreInt);
    assert_eq!(short.err(), Some(Error::InvalidGeometry));
    let mut e = new(&x, 0.4, 0.2, &[layer], 0.01, 0., Method::PreInt).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let mut bad = x.clone();
    bad[5] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &[0.; 48]), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let f = e.internal_forces(&x, &[0.; 48]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-6));
    assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
    assert!(e.krm(1., 0., 1.).is_ok());
    assert!(e.von_mises(&x, &[0.; 48], 3, [0.; 3]).is_err());
    assert!(e.load(&x[..12], [0.; 3], &[0.; 6], true).is_err());
    let mut mesh = Mesh::new(12, [0.; 3]).unwrap();
    assert!(mesh.add_node(&x[..11], &[0.; 12], false).is_err());
    assert!(Mesh::new(12, [f64::NAN, 0., 0.]).is_err());
}
