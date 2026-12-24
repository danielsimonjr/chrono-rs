//! Replay of `fea-ancf-beam-*.csv`, written by `src/tests/rust/fea-ancf-beam.sh` from the compiled Chrono
//! classes `ChMaterialBeamANCF`, `ChElementBeamANCF_3243` and `ChElementBeamANCF_3333`, for both internal force
//! methods.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`. For internal forces `scale` is the largest internal
//! force of the case over all its states, so that rounding noise of a stress-free state is judged against the
//! load of the case. The mesh solves (dense LU against Chrono's sparse QR) use `1e-8`; the static solution
//! of a mesh may amplify rounding of the Jacobian, so the static comparison allows twice the difference that
//! the two methods of Chrono show in the fixture when it is larger than `1e-8`.
//!
//! Chrono pairs the shear correction factors with the shear moduli of `D0` the other way round than its
//! documentation and its own `Calc_E_eps` (see `chrono_rs::beam_ancf`). The material records with different factors
//! prove the difference: Chrono's `D0` follows `(.., G_xz k1, G_xy k2)`, the documented pairing (the default of
//! this port) `(.., G_xz k2, G_xy k1)`. The element fixtures replay the compiled class, so they build their materials
//! with `ShearPairing::Chrono`; their case 4 has different factors, so that the pairing decides the result. Analytic
//! tests apply a pure Green-Lagrange shear to a straight beam and compare the stress with the documented pairing.
use chrono_rs::ancf_core::solid::Solid;
use chrono_rs::beam_ancf::{Error, MaterialBeamAncf, Method, ShearPairing};
use chrono_rs::beam_ancf_3243 as b3243;
use chrono_rs::beam_ancf_3333 as b3333;
use std::collections::BTreeMap;

#[path = "common/replay.rs"]
mod replay;
use replay::{close, mat_vec, parse, Report};

const TOL: f64 = 1e-11;
const MESH_TOL: f64 = 1e-8;

fn method(code: f64) -> Method {
    if code == 0. {
        Method::ContInt
    } else {
        Method::PreInt
    }
}

/// Material from the numbers of a record after the case number: `kind, rho, E[3], nu[3], G[3], k1, k2`.
fn material(r: &[f64], pairing: ShearPairing) -> MaterialBeamAncf {
    let m = if r[0] == 0. {
        MaterialBeamAncf::isotropic(r[1], r[2], r[5], r[11], r[12]).expect("isotropic")
    } else {
        MaterialBeamAncf::orthotropic(
            r[1],
            [r[2], r[3], r[4]],
            [r[5], r[6], r[7]],
            [r[8], r[9], r[10]],
            r[11],
            r[12],
        )
        .expect("orthotropic")
    };
    m.with_shear_pairing(pairing)
}

/// Builds the element of a mesh from its reference coordinates.
type Make<'a> = dyn Fn(&[f64], Method) -> Result<Solid, Error> + 'a;
/// Coordinates and velocities of a state.
type State = (Vec<f64>, Vec<f64>);
type Build = dyn Fn(&[f64], &[f64], &MaterialBeamAncf, f64, Method) -> Result<Solid, Error>;

/// What one class contributes: coordinates `n`, shape functions `n / 3`, nodes with `dofs` coordinates, and
/// the constructor from the reference coordinates, the three dimensions (length, thickness y and z), the
/// material, the damping coefficient and the method.
struct Class<'a> {
    n: usize,
    dofs: usize,
    build: &'a Build,
}

fn probe(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| (0.7 * i as f64 + 0.3).sin() + 0.2 * (1.3 * i as f64).cos())
        .collect()
}

fn replay_elements(text: &str, class: &Class, worst: &mut Report) -> usize {
    let (n, s) = (class.n, class.n / 3);
    let rows = parse(text);
    let mut scale: BTreeMap<u32, f64> = BTreeMap::new();
    let mut states: BTreeMap<(u32, u32, u32), State> = BTreeMap::new();
    let mut materials: BTreeMap<u32, MaterialBeamAncf> = BTreeMap::new();
    for (code, r) in &rows {
        if *code == 3 {
            let m = scale.entry(r[0] as u32).or_insert(0.);
            *m = r[3 + 2 * n..3 + 3 * n]
                .iter()
                .fold(*m, |a, v| a.max(v.abs()));
            states.insert(
                (r[0] as u32, r[1] as u32, r[2] as u32),
                (r[3..3 + n].to_vec(), r[3 + n..3 + 2 * n].to_vec()),
            );
        }
        if *code == 1 {
            materials.insert(r[0] as u32, material(&r[1..], ShearPairing::Chrono));
        }
    }
    let w = probe(n);
    let mut cases: BTreeMap<u32, [Option<Solid>; 2]> = BTreeMap::new();
    for (code, r) in &rows {
        let id = r[0] as u32;
        let state_of = |case: u32, state: u32| states[&(case, 0, state)].clone();
        match code {
            1 => {}
            2 => {
                let m = &materials[&id];
                let dims = [r[1 + n], r[2 + n], r[3 + n]];
                let make = |mm: f64| {
                    (class.build)(&r[1..1 + n], &dims, m, r[4 + n], method(mm)).expect("element")
                };
                let e0 = make(0.);
                close(
                    &format!("case {id} density"),
                    &[e0.density()],
                    &[r[5 + n]],
                    0.,
                    TOL,
                    worst,
                );
                cases.insert(id, [Some(e0), Some(make(1.))]);
            }
            4 => {
                let e = cases[&id][0].as_ref().unwrap();
                let slab = chrono_rs::ancf_core::solid::Slab {
                    thickness: 0.,
                    zoffset: 0.,
                };
                let (sh, det) = e.shape_at(r[1], r[2], r[3], slab);
                let mut got = sh.s.clone();
                for dir in 0..3 {
                    got.extend(sh.d.iter().map(|d| d[dir]));
                }
                got.push(det);
                close(
                    &format!("case {id} shape"),
                    &got,
                    &r[4..5 + 4 * s],
                    0.,
                    TOL,
                    worst,
                );
            }
            10 => {
                let e = cases[&id][0].as_ref().unwrap();
                close(
                    &format!("case {id} M"),
                    &e.mass_matrix(),
                    &r[1..1 + n * n],
                    0.,
                    TOL,
                    worst,
                );
            }
            8 => {
                let e = cases[&id][0].as_ref().unwrap();
                let got = e.gravity_forces([r[1], r[2], r[3]]);
                close(
                    &format!("case {id} gravity"),
                    &got,
                    &r[4..4 + n],
                    0.,
                    TOL,
                    worst,
                );
            }
            3 => {
                let m = r[1] as usize;
                let label = format!("case {id} method {m} state {}", r[2]);
                let e = cases.get_mut(&id).unwrap()[m].as_mut().unwrap();
                let f = e
                    .internal_forces(&r[3..3 + n], &r[3 + n..3 + 2 * n])
                    .expect("forces");
                close(
                    &format!("{label} Fi"),
                    &f,
                    &r[3 + 2 * n..3 + 3 * n],
                    scale[&id],
                    TOL,
                    worst,
                );
                let k = e.krm(1., 0., 0.).unwrap();
                let rr = e.krm(0., 1., 0.).unwrap();
                close(
                    &format!("{label} Kw"),
                    &mat_vec(&k, &w),
                    &r[3 + 3 * n..3 + 4 * n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("{label} Rw"),
                    &mat_vec(&rr, &w),
                    &r[3 + 4 * n..3 + 5 * n],
                    0.,
                    TOL,
                    worst,
                );
                let mass = e.mass_matrix();
                let want: Vec<f64> = (0..k.len())
                    .map(|i| 0.7 * k[i] + 1.3 * rr[i] + 2.1 * mass[i])
                    .collect();
                close(
                    &format!("{label} krm"),
                    &e.krm(0.7, 1.3, 2.1).unwrap(),
                    &want,
                    0.,
                    TOL,
                    worst,
                );
            }
            9 => {
                let m = r[1] as usize;
                let (x, v) = states[&(id, r[1] as u32, r[2] as u32)].clone();
                let e = cases.get_mut(&id).unwrap()[m].as_mut().unwrap();
                e.internal_forces(&x, &v).unwrap();
                let label = format!("case {id} method {m} state {}", r[2]);
                close(
                    &format!("{label} K"),
                    &e.krm(1., 0., 0.).unwrap(),
                    &r[3..3 + n * n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("{label} R"),
                    &e.krm(0., 1., 0.).unwrap(),
                    &r[3 + n * n..3 + 2 * n * n],
                    0.,
                    TOL,
                    worst,
                );
            }
            7 => {
                let (x, v) = state_of(id, 3);
                let e = cases[&id][0].as_ref().unwrap();
                let point = [r[1], r[2], r[3]];
                let label = format!("case {id} at {point:?}");
                let strain = e.green_lagrange(&x, point[0], point[1], point[2]).unwrap();
                close(
                    &format!("{label} strain"),
                    &strain,
                    &r[4..13],
                    0.,
                    TOL,
                    worst,
                );
                let (stress, _) = e.pk2_stress(&x, &v, 0, point).unwrap();
                close(
                    &format!("{label} stress"),
                    &stress,
                    &r[13..22],
                    0.,
                    TOL,
                    worst,
                );
                let vm = e.von_mises(&x, &v, 0, point).unwrap();
                close(
                    &format!("{label} von Mises"),
                    &[vm],
                    &r[22..23],
                    0.,
                    TOL,
                    worst,
                );
            }
            5 => {
                let (x, _) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let f: [f64; 6] = r[4..10].try_into().unwrap();
                let (ql, dl) = e.line_load(&x, r[1], &f).unwrap();
                let (qv, dv) = e.load(&x, [r[1], r[2], r[3]], &f, false).unwrap();
                close(
                    &format!("case {id} Qi line"),
                    &ql,
                    &r[10..10 + n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} detJ line"),
                    &[dl],
                    &r[10 + n..11 + n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} Qi volume"),
                    &qv,
                    &r[11 + n..11 + 2 * n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} detJ volume"),
                    &[dv],
                    &r[11 + 2 * n..12 + 2 * n],
                    0.,
                    TOL,
                    worst,
                );
            }
            12 => {
                let (x, v) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let p = e.point(&x, r[1], 0., 0.).unwrap();
                let vel = e.point(&v, r[1], 0., 0.).unwrap();
                let tan = e.tangent(&x, r[1]).unwrap();
                close(&format!("case {id} point"), &p, &r[2..5], 0., TOL, worst);
                close(
                    &format!("case {id} velocity"),
                    &vel,
                    &r[5..8],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} tangent"),
                    &tan,
                    &r[8..11],
                    0.,
                    TOL,
                    worst,
                );
            }
            _ => panic!("record {code}"),
        }
    }
    rows.len()
}

fn replay_mesh(text: &str, class: &Class, make: &Make<'_>) {
    let rows = parse(text);
    let d = class.dofs;
    let build = |m: f64| {
        let mut mesh = chrono_rs::ancf_core::solid::Mesh::new(d, [0., 0., -9.81]).unwrap();
        mesh.set_compiled_quirks(true);
        for (_, r) in rows.iter().filter(|(c, _)| *c == 10) {
            let id = mesh
                .add_node(&r[1..1 + d], &vec![0.; d], r[1 + d] == 1.)
                .unwrap();
            mesh.set_force(id, [r[2 + d], r[3 + d], r[4 + d]]).unwrap();
        }
        for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
            let ids: Vec<usize> = r[1..].iter().map(|&v| v as usize).collect();
            let reference = mesh.gather(&ids).unwrap();
            mesh.add_element(&ids, make(&reference, method(m)).unwrap())
                .unwrap();
        }
        mesh
    };
    let free: Vec<usize> = rows
        .iter()
        .filter(|(c, r)| *c == 10 && r[1 + d] == 0.)
        .map(|(_, r)| r[0] as usize)
        .collect();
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
            let err = (2..2 + d).fold(0f64, |m, k| m.max((a[k] - b[k]).abs()));
            err / (2..2 + d).fold(1f64, |m, k| m.max(a[k].abs()))
        })
        .fold(0f64, f64::max);
    let static_tol = MESH_TOL.max(2. * gap);
    println!("static tolerance {static_tol:e} (difference of the methods of Chrono {gap:e})");
    let mut worst = Report::default();
    let mut compared = 0;
    for m in [0., 1.] {
        let mut mesh = build(m);
        mesh.solve_static_linear().unwrap();
        for (_, r) in rows.iter().filter(|(c, r)| *c == 12 && r[0] == m) {
            let (x, _) = mesh.node(r[1] as usize).unwrap();
            let label = format!("static method {m} node {}", r[1]);
            close(&label, x, &r[2..2 + d], 0., static_tol, &mut worst);
            compared += 1;
        }
        let mut mesh = build(m);
        for &i in &free {
            let v: Vec<f64> = (0..d / 3)
                .flat_map(|s| {
                    let s = s as f64;
                    [0.01 * s, 0.05 * i as f64, 0.1 + 0.02 * s]
                })
                .collect();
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
                let want = &r[3 + 2 * d * i..3 + 2 * d * (i + 1)];
                let label = format!("method {m} step {} node {i}", r[1]);
                close(&label, &got, want, 0., MESH_TOL, &mut worst);
            }
            steps += 1;
        }
        assert_eq!(steps, 10);
    }
    assert!(compared > 0);
    worst.finish();
    println!("mesh: worst relative error {:e}", worst.max);
}

#[test]
fn material_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-beam-material.csv"));
    let mut worst = Report::default();
    let mut different = 0;
    let mut checked = 0;
    for (code, r) in &rows {
        if *code == 2 {
            // Chrono divides by zero for nu = 0.5 (k = 0); this port refuses the material.
            assert_eq!(r[1], 0., "Chrono gives a finite Dv for nu = 0.5");
            assert_eq!(
                MaterialBeamAncf::isotropic(1000., 2.0e7, r[0], 0.83, 0.83),
                Err(Error::InvalidMaterial)
            );
            continue;
        }
        let m = material(r, ShearPairing::Documented);
        let compiled_material = material(r, ShearPairing::Chrono);
        assert_eq!(m.shear_pairing(), ShearPairing::Documented);
        assert_eq!(compiled_material.shear_pairing(), ShearPairing::Chrono);
        close(
            "D0 with the Chrono pairing",
            compiled_material.d0(),
            &r[13..19],
            0.,
            TOL,
            &mut worst,
        );
        assert_eq!(compiled_material.dv(), m.dv());
        assert_eq!(compiled_material.e_eps(), m.e_eps());
        checked += 1;
        let (g, k1, k2) = ([r[8], r[9], r[10]], r[11], r[12]);
        // D0 as compiled in Chrono: (E_x, E_y, E_z, G_yz, G_xz k1, G_xy k2).
        let compiled = [r[2], r[3], r[4], g[2], g[1] * k1, g[0] * k2];
        close("D0 as compiled", &r[13..19], &compiled, 0., TOL, &mut worst);
        // D0 as documented: (E_x, E_y, E_z, G_yz, G_xz k2, G_xy k1).
        let documented = [r[2], r[3], r[4], g[2], g[1] * k2, g[0] * k1];
        close("D0", m.d0(), &documented, 0., TOL, &mut worst);
        if k1 != k2 {
            different += 1;
            assert_ne!(m.d0()[4], r[17], "the pairing differs for k1 != k2");
        } else {
            close("D0 equals Chrono", m.d0(), &r[13..19], 0., TOL, &mut worst);
        }
        let dv: Vec<f64> = m.dv().iter().flatten().copied().collect();
        close("Dv", &dv, &r[19..28], 0., TOL, &mut worst);
        let flat = |a: &[[f64; 6]; 6]| a.iter().flatten().copied().collect::<Vec<f64>>();
        close("E_eps", &flat(m.e_eps()), &r[28..64], 0., TOL, &mut worst);
        close(
            "E_eps_Nu",
            &flat(m.e_eps_nu()),
            &r[64..100],
            0.,
            TOL,
            &mut worst,
        );
        let full: Vec<f64> = m.d().iter().flatten().copied().collect();
        let mut want = vec![0.; 36];
        for i in 0..6 {
            want[7 * i] += m.d0()[i];
        }
        for i in 0..3 {
            for j in 0..3 {
                want[6 * i + j] += m.dv()[i][j];
            }
        }
        close("D", &full, &want, 0., TOL, &mut worst);
    }
    worst.finish();
    assert_eq!(checked, 5);
    assert_eq!(different, 2);
    println!("material: worst relative error {:e}", worst.max);
}

#[test]
fn material_rejects_bad_input() {
    let bad = |e: Result<MaterialBeamAncf, Error>| assert_eq!(e, Err(Error::InvalidMaterial));
    bad(MaterialBeamAncf::isotropic(0., 1e7, 0.3, 0.8, 0.8));
    bad(MaterialBeamAncf::isotropic(1., -1e7, 0.3, 0.8, 0.8));
    bad(MaterialBeamAncf::isotropic(1., 1e7, -1., 0.8, 0.8));
    bad(MaterialBeamAncf::isotropic(1., 1e7, 0.3, 0., 0.8));
    bad(MaterialBeamAncf::isotropic(1., 1e7, 0.3, 0.8, f64::NAN));
    bad(MaterialBeamAncf::isotropic(1., 1e7, 0.5, 0.8, 0.8));
    bad(MaterialBeamAncf::orthotropic(
        1.,
        [1e7; 3],
        [0.3; 3],
        [0., 1., 1.],
        0.8,
        0.8,
    ));
}

#[test]
fn documented_shear_pairing_is_analytic() {
    // D0 = (E_x, E_y, E_z, G_yz, k2 G_xz, k1 G_xy): the factor k1 acts along y and scales G_xy.
    let m = MaterialBeamAncf::orthotropic(1., [3., 2., 1.], [0.1; 3], [5., 7., 11.], 0.5, 0.25)
        .unwrap();
    assert_eq!(m.d0(), &[3., 2., 1., 11., 1.75, 2.5]);
    assert_eq!(m.e_eps()[2][2], 2.5);
    assert_eq!(m.e_eps()[4][4], 1.75);
}

#[test]
fn elements_match_chrono() {
    let c3243 = Class {
        n: 24,
        dofs: 12,
        build: &|x, d, m, a, mt| b3243::new(x, [d[0], d[1], d[2]], m, a, mt),
    };
    let c3333 = Class {
        n: 27,
        dofs: 9,
        build: &|x, d, m, a, mt| b3333::new(x, [d[1], d[2]], m, a, mt),
    };
    let mut worst = Report::default();
    let a = replay_elements(
        include_str!("fea-ancf-beam-3243-element.csv"),
        &c3243,
        &mut worst,
    );
    let b = replay_elements(
        include_str!("fea-ancf-beam-3333-element.csv"),
        &c3333,
        &mut worst,
    );
    worst.finish();
    println!(
        "elements: worst relative error {:e} over {} records",
        worst.max,
        a + b
    );
}

#[test]
fn meshes_match_chrono() {
    let mat = MaterialBeamAncf::orthotropic(
        1500.,
        [3.0e7, 1.0e7, 1.0e7],
        [0.3, 0.25, 0.2],
        [4.0e6, 3.0e6, 2.5e6],
        0.7,
        0.7,
    )
    .unwrap();
    let c3243 = Class {
        n: 24,
        dofs: 12,
        build: &|x, d, m, a, mt| b3243::new(x, [d[0], d[1], d[2]], m, a, mt),
    };
    let c3333 = Class {
        n: 27,
        dofs: 9,
        build: &|x, d, m, a, mt| b3333::new(x, [d[1], d[2]], m, a, mt),
    };
    replay_mesh(
        include_str!("fea-ancf-beam-3243-mesh.csv"),
        &c3243,
        &|x, mt| (c3243.build)(x, &[0.5, 0.05, 0.03], &mat, 0.01, mt),
    );
    replay_mesh(
        include_str!("fea-ancf-beam-3333-mesh.csv"),
        &c3333,
        &|x, mt| (c3333.build)(x, &[0.5, 0.05, 0.03], &mat, 0.01, mt),
    );
}

#[test]
fn both_methods_agree_on_the_reference_cases() {
    for (text, n) in [
        (include_str!("fea-ancf-beam-3243-element.csv"), 24),
        (include_str!("fea-ancf-beam-3333-element.csv"), 27),
    ] {
        let mut forces: BTreeMap<(u32, u32), [Vec<f64>; 2]> = BTreeMap::new();
        for (_, r) in parse(text).iter().filter(|(c, _)| *c == 3) {
            forces.entry((r[0] as u32, r[2] as u32)).or_default()[r[1] as usize] =
                r[3 + 2 * n..3 + 3 * n].to_vec();
        }
        let mut scale: BTreeMap<u32, f64> = BTreeMap::new();
        for ((case, _), [a, b]) in &forces {
            let top = scale.entry(*case).or_insert(0.);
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
}

/// The coordinates of a straight beam after the affine map `f`: positions `f p`, slopes the columns of `f`
/// (the gradient along x only when the class has it).
fn affine(nodes: &[[f64; 3]], gradient_x: bool, f: &[[f64; 3]; 3]) -> Vec<f64> {
    let column = |c: usize| [f[0][c], f[1][c], f[2][c]];
    let mut x = Vec::new();
    for p in nodes {
        x.extend((0..3).map(|r| (0..3).map(|c| f[r][c] * p[c]).sum::<f64>()));
        if gradient_x {
            x.extend(column(0));
        }
        x.extend(column(1));
        x.extend(column(2));
    }
    x
}

/// The symmetric stretch whose Green-Lagrange strain has only the shear component `e` in the plane of the
/// axes `i` and `j`: `F^T F = I + 2 E` with eigenvalues `1 +- 2 e` along the diagonals of that plane.
fn pure_shear(i: usize, j: usize, e: f64) -> [[f64; 3]; 3] {
    let (u1, u2) = ((1. + 2. * e).sqrt(), (1. - 2. * e).sqrt());
    let (a, b) = (0.5 * (u1 + u2), 0.5 * (u1 - u2));
    let mut f = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    f[i][i] = a;
    f[j][j] = a;
    f[i][j] = b;
    f[j][i] = b;
    f
}

#[test]
fn pure_shear_stress_follows_the_selected_pairing() {
    // Voigt strain (E_xx, E_yy, E_zz, 2 E_yz, 2 E_xz, 2 E_xy) times D0 = (.., G_yz, G_xz k2, G_xy k1): a pure
    // 2 E_xy gives S_xy = 2 G_xy k1 E_xy as documented, and 2 G_xy k2 E_xy as the compiled Chrono computes it.
    let (g, k1, k2, e) = ([5.0e6, 3.0e6, 2.0e6], 0.6, 0.9, 0.01);
    let documented =
        MaterialBeamAncf::orthotropic(1500., [3.0e7, 1.0e7, 1.0e7], [0.3, 0.25, 0.2], g, k1, k2)
            .unwrap();
    let compiled = documented.with_shear_pairing(ShearPairing::Chrono);
    let identity = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    // (plane, index of the stress component, documented factor, compiled factor)
    let planes = [
        ((0, 1), 1, g[0] * k1, g[0] * k2),
        ((0, 2), 2, g[1] * k2, g[1] * k1),
        ((1, 2), 5, g[2], g[2]),
    ];
    let beams: [(&str, Vec<[f64; 3]>, bool); 2] = [
        ("3243", vec![[0., 0., 0.], [0.8, 0., 0.]], true),
        (
            "3333",
            vec![[0., 0., 0.], [0.8, 0., 0.], [0.4, 0., 0.]],
            false,
        ),
    ];
    for (name, nodes, gradient_x) in &beams {
        for (material, choose) in [(documented, 0), (compiled, 1)] {
            let build = |x: &[f64]| {
                if *gradient_x {
                    b3243::new(x, [0.8, 0.05, 0.03], &material, 0., Method::ContInt)
                } else {
                    b3333::new(x, [0.05, 0.03], &material, 0., Method::PreInt)
                }
                .expect("element")
            };
            let element = build(&affine(nodes, *gradient_x, &identity));
            for ((i, j), index, doc, comp) in planes {
                let state = affine(nodes, *gradient_x, &pure_shear(i, j, e));
                let zero = vec![0.; state.len()];
                // The state really is a pure shear: the Green-Lagrange strain has only the (i, j) pair.
                let strain = element.green_lagrange(&state, 0.1, -0.2, 0.3).unwrap();
                for (k, v) in strain.iter().enumerate() {
                    let want = if k == 3 * i + j || k == 3 * j + i {
                        e
                    } else {
                        0.
                    };
                    assert!(
                        (v - want).abs() < 1e-12,
                        "{name} plane {i}{j} strain {k}: {v}"
                    );
                }
                let (s, _) = element
                    .pk2_stress(&state, &zero, 0, [0.1, -0.2, 0.3])
                    .unwrap();
                let factor = if choose == 0 { doc } else { comp };
                let want = 2. * factor * e;
                assert!(
                    (s[index] - want).abs() < 1e-9 * want,
                    "{name} plane {i}{j} pairing {choose}: {} against {want}",
                    s[index]
                );
                for (k, v) in s.iter().enumerate() {
                    if k != 3 * i + j && k != 3 * j + i {
                        assert!(v.abs() < 1e-6, "{name} plane {i}{j} component {k}: {v}");
                    }
                }
            }
        }
    }
}

#[test]
fn the_pairing_changes_the_element_where_the_factors_differ() {
    // Case 4 of the fixture has k1 != k2: the internal force of the compiled class is the one of the Chrono
    // pairing, and the documented pairing gives a different force.
    let rows = parse(include_str!("fea-ancf-beam-3243-element.csv"));
    let record_1 = rows.iter().find(|(c, r)| *c == 1 && r[0] == 4.).unwrap();
    let record_2 = rows.iter().find(|(c, r)| *c == 2 && r[0] == 4.).unwrap();
    let state = rows
        .iter()
        .find(|(c, r)| *c == 3 && r[0] == 4. && r[1] == 0. && r[2] == 3.)
        .unwrap();
    assert_ne!(
        record_1.1[12], record_1.1[13],
        "case 4 has different factors"
    );
    let (r, s) = (&record_2.1, &state.1);
    let force = |pairing: ShearPairing| {
        let m = material(&record_1.1[1..], pairing);
        let mut e =
            b3243::new(&r[1..25], [r[25], r[26], r[27]], &m, r[28], Method::ContInt).unwrap();
        e.internal_forces(&s[3..27], &s[27..51]).unwrap()
    };
    let want = &s[51..75];
    let scale = want.iter().fold(1f64, |m, v| m.max(v.abs()));
    let gap = |got: &[f64]| {
        got.iter()
            .zip(want)
            .fold(0f64, |m, (a, b)| m.max((a - b).abs()))
            / scale
    };
    let (compiled, documented) = (
        gap(&force(ShearPairing::Chrono)),
        gap(&force(ShearPairing::Documented)),
    );
    assert!(compiled < 1e-11, "Chrono pairing: {compiled:e}");
    assert!(documented > 1e-6, "documented pairing: {documented:e}");
    println!("force gap of the documented pairing at case 4: {documented:e}");
}
