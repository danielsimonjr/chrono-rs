//! Replay of `fea-ancf-3813-9-*.csv`, written by `src/tests/rust/fea-ancf-3813-9.sh` from the compiled Chrono class
//! `ChElementHexaANCF_3813_9` with the Green-Lagrange strain formulation.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`; for internal forces `scale` is the largest internal force of the
//! case over its states. The mesh solves (dense LU against Chrono's sparse QR on a system whose element has a
//! curvature node with nine coordinates) use `1e-8`.
use chrono_rs::ancf_core::Element;
use chrono_rs::hexa_ancf_3813_9::{Error, Hexa3813x9, Material, Mesh};

#[path = "common/replay.rs"]
mod replay;
use replay::{close, parse, Report};

const TOL: f64 = 1e-11;
const MESH_TOL: f64 = 1e-8;

#[test]
fn element_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3813-9-element.csv"));
    let mut scale = std::collections::BTreeMap::new();
    for (_, r) in rows.iter().filter(|(c, _)| *c == 3) {
        let top = scale.entry(r[0] as u32).or_insert(0f64);
        *top = r[68..101].iter().fold(*top, |m, v| m.max(v.abs()));
    }
    let mut specs = std::collections::BTreeMap::new();
    let mut elements = std::collections::BTreeMap::new();
    let mut worst = Report::default();
    let mut counts = [0usize; 14];
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        let id = r[0] as u32;
        match code {
            1 => {
                specs.insert(id, (Material::new(r[1], r[2], r[3]).unwrap(), r[4]));
            }
            2 => {
                let (m, alpha) = &specs[&id];
                let e = Hexa3813x9::new(&r[1..34], [r[34], r[35], r[36]], m, *alpha).unwrap();
                close("density", &[e.density()], &r[37..38], 0., TOL, &mut worst);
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
                    &mut worst,
                );
                assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
            }
            8 => {
                let e = elements.get_mut(&id).unwrap();
                let g = e.gravity_forces([r[1], r[2], r[3]]);
                close(
                    &format!("case {id} gravity"),
                    &g,
                    &r[4..37],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            3 => {
                let e = elements.get_mut(&id).unwrap();
                let label = format!("case {id} state {}", r[1]);
                let f = e.internal_forces(&r[2..35], &r[35..68]).unwrap();
                close(
                    &format!("{label} Fi"),
                    &f,
                    &r[68..101],
                    scale[&id],
                    TOL,
                    &mut worst,
                );
                close(
                    &format!("{label} K"),
                    &e.krm(1., 0., 0.).unwrap(),
                    &r[101..1190],
                    0.,
                    TOL,
                    &mut worst,
                );
                close(
                    &format!("{label} R"),
                    &e.krm(0., 1., 0.).unwrap(),
                    &r[1190..2279],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            13 => {
                let e = elements.get_mut(&id).unwrap();
                let f: [f64; 6] = r[4..10].try_into().unwrap();
                let (q, det) = e.load([r[1], r[2], r[3]], &f).unwrap();
                close(
                    &format!("case {id} NF"),
                    &q,
                    &r[10..43],
                    0.,
                    TOL,
                    &mut worst,
                );
                close(
                    &format!("case {id} detJ"),
                    &[det],
                    &r[43..44],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            4 => {
                let e = elements.get_mut(&id).unwrap();
                let (n, nx, ny, nz) = e.shape([r[1], r[2], r[3]]).unwrap();
                let got: Vec<f64> = [n, nx, ny, nz].concat();
                close(
                    &format!("case {id} shape"),
                    &got,
                    &r[4..48],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            _ => panic!("record {code}"),
        }
    }
    worst.finish();
    assert_eq!(
        (counts[1], counts[2], counts[3], counts[4], counts[8], counts[10], counts[13]),
        (3, 3, 18, 15, 3, 3, 15)
    );
    println!(
        "element: worst relative error {:e} over {} records",
        worst.max,
        counts.iter().sum::<usize>()
    );
}

#[test]
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3813-9-mesh.csv"));
    let material = Material::new(3.0e7, 0.3, 1500.).unwrap();
    // Records 10: id, x[3], fixed, force[3]; 9: id, curvature[9]; 11: id, nodes[9].
    let build = || {
        let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh.add_node(&r[1..4], &[0.; 3], r[4] == 1.).unwrap();
            mesh.set_force(id, [r[5], r[6], r[7]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 9) {
            let id = mesh.add_node(&r[1..10], &[0.; 9], false).unwrap();
            assert_eq!(id, r[0] as usize);
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids: Vec<usize> = r[1..10].iter().map(|&v| v as usize).collect();
            let reference = mesh.gather(&ids).unwrap();
            let e = Hexa3813x9::new(&reference, [0.25, 0.3, 0.2], &material, 0.002).unwrap();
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
    let mut mesh = build();
    mesh.solve_static_linear().unwrap();
    let mut statics = 0;
    for (_, r) in rows.iter().filter(|(c, _)| *c == 12) {
        let (x, _) = mesh.node(r[0] as usize).unwrap();
        close(
            &format!("static node {}", r[0]),
            x,
            &r[1..],
            0.,
            MESH_TOL,
            &mut worst,
        );
        statics += 1;
    }
    let mut mesh = build();
    for &i in &free {
        mesh.set_velocity(i, &[0., 0.05 * i as f64, 0.1]).unwrap();
    }
    let mut steps = 0;
    for (_, r) in rows.iter().filter(|(c, _)| *c == 13) {
        mesh.step_chrono_implicit(0.002).unwrap();
        close(
            &format!("time {}", r[0]),
            &[mesh.time()],
            &r[1..2],
            0.,
            MESH_TOL,
            &mut worst,
        );
        let mut at = 2;
        for i in 0..mesh.node_count() {
            let (x, v) = mesh.node(i).unwrap();
            let got: Vec<f64> = x.iter().chain(v).copied().collect();
            close(
                &format!("step {} node {i}", r[0]),
                &got,
                &r[at..at + got.len()],
                0.,
                MESH_TOL,
                &mut worst,
            );
            at += got.len();
        }
        assert_eq!(at, r.len());
        steps += 1;
    }
    assert_eq!((statics, steps), (14, 10));
    worst.finish();
    println!("mesh: worst relative error {:e}", worst.max);
}

#[test]
fn bad_input_is_rejected_and_state_is_kept() {
    let material = Material::new(1e7, 0.3, 1000.).unwrap();
    let mut x: Vec<f64> = [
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
    x.extend([0.; 9]);
    let l = [0.4, 0.2, 0.1];
    let make = |x: &[f64], l: [f64; 3], a: f64| Hexa3813x9::new(x, l, &material, a).err();
    assert_eq!(make(&x[..32], l, 0.), Some(Error::InvalidGeometry));
    let mut nan = x.clone();
    nan[7] = f64::NAN;
    assert_eq!(make(&nan, l, 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0., 0.2, 0.1], 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, [0.4, -0.2, 0.1], 0.), Some(Error::InvalidGeometry));
    assert_eq!(make(&x, l, -1e-3), Some(Error::InvalidMaterial));
    assert_eq!(make(&x, l, f64::NAN), Some(Error::InvalidMaterial));
    let mut flipped = x.clone();
    for p in flipped.chunks_mut(3).take(8) {
        p[2] = -p[2];
    }
    assert_eq!(make(&flipped, l, 0.), Some(Error::InvalidGeometry));
    assert!(Material::new(1000., -1., 0.3).is_err());
    let mut e = Hexa3813x9::new(&x, l, &material, 0.01).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    assert!(e.krm(0., 0., 1.).is_ok());
    let mut bad = x.clone();
    bad[5] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &[0.; 33]), Err(Error::InvalidInput));
    assert_eq!(
        e.internal_forces(&x[..32], &[0.; 32]),
        Err(Error::InvalidInput)
    );
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let f = e.internal_forces(&x, &[0.; 33]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-6));
    assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
    assert!(e.krm(1., 0.5, 1.).is_ok());
    assert!(e.load([0.; 3], &[f64::NAN; 6]).is_err());
    assert!(e.shape([f64::NAN, 0., 0.]).is_err());
    // Mesh: a corner node takes three coordinates, a central node nine, and a uniform mesh refuses the mixture.
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    assert!(mesh.add_node(&x[..2], &[0.; 2], false).is_err());
    assert!(mesh.add_node(&x[..3], &[0.; 9], false).is_err());
    assert!(Mesh::new_mixed([f64::NAN, 0., 0.]).is_err());
    let mut uniform = Mesh::new(3, [0.; 3]).unwrap();
    for p in x.chunks(3).take(8) {
        uniform.add_node(p, &[0.; 3], false).unwrap();
    }
    assert!(uniform.add_node(&x[24..33], &[0.; 9], false).is_err());
    let ninth = uniform.add_node(&x[24..27], &[0.; 3], false).unwrap();
    let ids: Vec<usize> = (0..8).chain([ninth]).collect();
    let reference = uniform.gather(&ids).unwrap();
    assert!(reference.len() == 27);
    let mut empty = Mesh::new_mixed([0.; 3]).unwrap();
    assert!(empty.solve_static_linear().is_err());
    for p in x.chunks(3).take(8) {
        empty.add_node(p, &[0.; 3], false).unwrap();
    }
    // The ninth node of the element must have nine coordinates: a corner-sized node is refused.
    let short = empty.add_node(&x[24..27], &[0.; 3], false).unwrap();
    let ids: Vec<usize> = (0..8).chain([short]).collect();
    assert!(empty.add_element(&ids, e.clone()).is_err());
    let central = empty.add_node(&x[24..33], &[0.; 9], false).unwrap();
    let ids: Vec<usize> = (0..8).chain([central]).collect();
    assert!(empty.add_element(&ids, e).is_ok());
}
