//! Replay of the element records of the compact-shape ANCF fixtures (`fea-ancf-<class>-element.csv`),
//! written by the generators `src/tests/rust/fea-ancf-<class>.sh`. The record layouts are the same for
//! every class, with `n` coordinates per element:
//!
//! - `1 case, ...` material or layer data of the class, `6 case, layer, D[36]` the matrix of a layer;
//! - `2 case, x0[n], ..., density, ...` the element; `4 case, pair, xi, eta, zeta, thickness, zoffset, S, Sxi, Seta, Szeta, detJ0`;
//! - `10 case, M[n*n]`; `8 case, g[3], Fg[n]`; `3 case, method, state, x[n], v[n], Fi[n], K w[n], R w[n]`;
//! - `9 case, method, state, K[n*n], R[n*n]`; `7 case, section, xi, eta, zeta, E[9], S[9], vonMises`;
//! - `5 case, xi, eta, zeta, F[6], Qi[n], detJ2, Qi3[n], detJ3`; `12 case, xi, eta, point[3], velnorm[3], normal[3]`;
//! - `13 case, xi, eta, zeta, F[6], Qi[n], detJ` the volume load only (the bricks), `14 case, xi, eta, zeta, point[3], velocity[3]`.
//!
//! Tolerance: each record passes when `max|got - want| <= 1e-11 * max(1, max|want|, scale)`; for internal
//! forces `scale` is the largest internal force of the case over all its states.
#![allow(dead_code)]

use super::replay::{close, mat_vec, parse, Report};
use chrono_rs::ancf_core::solid::{Method, Slab, Solid};
use chrono_rs::ancf_core::Error;
use std::collections::BTreeMap;

pub const TOL: f64 = 1e-11;

/// Builds an element from the values of record 2 (after the case number), the records 1 of the case and the method.
pub type Builder<'a> = dyn Fn(&[f64], &[Vec<f64>], Method) -> Result<Solid, Error> + 'a;
/// The matrix of a layer (record 6) from the records 1 of the case.
pub type MatrixOf<'a> = dyn Fn(&[Vec<f64>], usize) -> Vec<f64> + 'a;
/// Coordinates and velocities of a state.
type State = (Vec<f64>, Vec<f64>);

/// What a class contributes to the replay.
pub struct Class<'a> {
    /// Coordinates of an element.
    pub n: usize,
    /// Index of the density within the values of record 2 that follow the case number.
    pub density_index: usize,
    /// Build an element from the values of record 2 (after the case number), the records 1 of the case and the method.
    pub build: &'a Builder<'a>,
    /// The matrix of a layer (record 6) from the records 1 of the case.
    pub matrix: &'a MatrixOf<'a>,
}

pub fn method(code: f64) -> Method {
    if code == 0. {
        Method::ContInt
    } else {
        Method::PreInt
    }
}

/// The probe vector of the generators.
pub fn probe(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| (0.7 * i as f64 + 0.3).sin() + 0.2 * (1.3 * i as f64).cos())
        .collect()
}

/// Replay the records of one element fixture; returns the number of records by code.
pub fn replay_elements(text: &str, class: &Class, worst: &mut Report) -> [usize; 15] {
    let n = class.n;
    let s = n / 3;
    let rows = parse(text);
    let mut scale: BTreeMap<u32, f64> = BTreeMap::new();
    let mut states: BTreeMap<(u32, u32, u32), State> = BTreeMap::new();
    let mut layers: BTreeMap<u32, Vec<Vec<f64>>> = BTreeMap::new();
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
            layers.entry(r[0] as u32).or_default().push(r.clone());
        }
    }
    let w = probe(n);
    let mut cases: BTreeMap<u32, [Option<Solid>; 2]> = BTreeMap::new();
    let mut counts = [0usize; 15];
    let state_of = |case: u32, state: u32| states[&(case, 0, state)].clone();
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        let id = r[0] as u32;
        match code {
            1 => {}
            6 => {
                let got = (class.matrix)(&layers[&id], r[1] as usize);
                close(&format!("case {id} D"), &got, &r[2..], 0., TOL, worst);
            }
            2 => {
                let build =
                    |m: f64| (class.build)(&r[1..], &layers[&id], method(m)).expect("element");
                let (e0, e1) = (build(0.), build(1.));
                let density = r[1 + class.density_index];
                close(
                    &format!("case {id} density"),
                    &[e0.density()],
                    &[density],
                    0.,
                    TOL,
                    worst,
                );
                cases.insert(id, [Some(e0), Some(e1)]);
            }
            4 => {
                let e = cases[&id][0].as_ref().unwrap();
                let slab = Slab {
                    thickness: r[5],
                    zoffset: r[6],
                };
                let (sh, det) = e.shape_at(r[2], r[3], r[4], slab);
                let mut got = sh.s.clone();
                for dir in 0..3 {
                    got.extend(sh.d.iter().map(|d| d[dir]));
                }
                got.push(det);
                close(
                    &format!("case {id} shape"),
                    &got,
                    &r[7..8 + 4 * s],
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
                let kw = &r[3 + 3 * n..3 + 4 * n];
                close(&format!("{label} Kw"), &mat_vec(&k, &w), kw, 0., TOL, worst);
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
                let k = e.krm(1., 0., 0.).unwrap();
                close(&format!("{label} K"), &k, &r[3..3 + n * n], 0., TOL, worst);
                let rr = e.krm(0., 1., 0.).unwrap();
                close(
                    &format!("{label} R"),
                    &rr,
                    &r[3 + n * n..3 + 2 * n * n],
                    0.,
                    TOL,
                    worst,
                );
            }
            7 => {
                let (x, v) = state_of(id, 3);
                let e = cases[&id][0].as_ref().unwrap();
                let point = [r[2], r[3], r[4]];
                let label = format!("case {id} section {} at {point:?}", r[1]);
                let strain = e.green_lagrange(&x, point[0], point[1], point[2]).unwrap();
                close(
                    &format!("{label} strain"),
                    &strain,
                    &r[5..14],
                    0.,
                    TOL,
                    worst,
                );
                let (stress, _) = e.pk2_stress(&x, &v, r[1] as usize, point).unwrap();
                close(
                    &format!("{label} stress"),
                    &stress,
                    &r[14..23],
                    0.,
                    TOL,
                    worst,
                );
                let vm = e.von_mises(&x, &v, r[1] as usize, point).unwrap();
                close(
                    &format!("{label} von Mises"),
                    &[vm],
                    &r[23..24],
                    0.,
                    TOL,
                    worst,
                );
            }
            5 => {
                let (x, _) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let f: [f64; 6] = r[4..10].try_into().unwrap();
                let (q2, d2) = e.load(&x, [r[1], r[2], 0.], &f, true).unwrap();
                let (q3, d3) = e.load(&x, [r[1], r[2], r[3]], &f, false).unwrap();
                close(
                    &format!("case {id} Qi surface"),
                    &q2,
                    &r[10..10 + n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} detJ surface"),
                    &[d2],
                    &r[10 + n..11 + n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} Qi volume"),
                    &q3,
                    &r[11 + n..11 + 2 * n],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} detJ volume"),
                    &[d3],
                    &r[11 + 2 * n..12 + 2 * n],
                    0.,
                    TOL,
                    worst,
                );
            }
            12 => {
                let (x, v) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let p = e.point(&x, r[1], r[2], 0.).unwrap();
                let vel = e.point(&v, r[1], r[2], 0.).unwrap();
                let nrm = e.normal(&x, r[1], r[2]).unwrap();
                close(&format!("case {id} point"), &p, &r[3..6], 0., TOL, worst);
                close(
                    &format!("case {id} velocity"),
                    &vel,
                    &r[6..9],
                    0.,
                    TOL,
                    worst,
                );
                close(
                    &format!("case {id} normal"),
                    &nrm,
                    &r[9..12],
                    0.,
                    TOL,
                    worst,
                );
            }
            13 => {
                let (x, _) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let f: [f64; 6] = r[4..10].try_into().unwrap();
                let (q, d) = e.load(&x, [r[1], r[2], r[3]], &f, false).unwrap();
                close(&format!("case {id} Qi"), &q, &r[10..10 + n], 0., TOL, worst);
                close(
                    &format!("case {id} detJ"),
                    &[d],
                    &r[10 + n..11 + n],
                    0.,
                    TOL,
                    worst,
                );
            }
            14 => {
                let (x, v) = state_of(id, 2);
                let e = cases[&id][0].as_ref().unwrap();
                let p = e.point(&x, r[1], r[2], r[3]).unwrap();
                let vel = e.point(&v, r[1], r[2], r[3]).unwrap();
                close(&format!("case {id} point"), &p, &r[4..7], 0., TOL, worst);
                close(
                    &format!("case {id} velocity"),
                    &vel,
                    &r[7..10],
                    0.,
                    TOL,
                    worst,
                );
            }
            _ => panic!("record {code}"),
        }
    }
    counts
}

/// The forces of both methods of every state, for the comparison of the two methods.
pub fn method_forces(text: &str, n: usize) -> BTreeMap<(u32, u32), [Vec<f64>; 2]> {
    let mut forces: BTreeMap<(u32, u32), [Vec<f64>; 2]> = BTreeMap::new();
    for (_, r) in parse(text).iter().filter(|(c, _)| *c == 3) {
        let slot = forces.entry((r[0] as u32, r[2] as u32)).or_default();
        slot[r[1] as usize] = r[3 + 2 * n..3 + 3 * n].to_vec();
    }
    forces
}
