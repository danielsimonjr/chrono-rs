//! Replay of `fea-ancf-3813-9-plastic.csv`, written by `src/tests/rust/fea-ancf-3813-9-plastic.sh` from the compiled
//! Chrono class `ChElementHexaANCF_3813_9` with the Hencky strain formulation: elastic, J2, Drucker-Prager of the three
//! cone types and Drucker-Prager with cap, along loaded, unloaded, reversed and reloaded paths.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= TOL * max(1, max|want|, scale)`, where `scale` is, for the forces, the larger of the largest
//! internal force of the case and the force of the yield stress on the face `lenY x lenZ` (a case that stops at its
//! stress-free state has only rounding noise in its forces); 1 for the plastic state and the largest entry for the
//! Jacobian. The Hencky branch goes through a symmetric
//! eigen-decomposition, logarithms and exponentials and a 3 x 3 inverse that are not the same instructions as Eigen's,
//! and the plastic state carries the rounding of every earlier step into the next return mapping.
use chrono_rs::ancf_core::Element;
use chrono_rs::hexa_ancf_3813_9::{
    Branch, ConeMatch, Error, Formulation, HardeningTable, HenckyPlasticity, Hexa3813x9, Law,
    Material, PlasticPoint,
};
use std::collections::{BTreeMap, BTreeSet};

#[path = "common/replay.rs"]
mod replay;
use replay::{close, parse, Report};

const TOL: f64 = 1e-11;
const N: usize = 33;

fn plasticity(r: &[f64]) -> Option<HenckyPlasticity> {
    let law = r[1] as u32;
    let (yield_stress, slope, iterations, tol) = (r[6], r[7], r[8] as usize, r[9]);
    let (friction, dilatancy) = (r[10], r[11]);
    let cone = match r[12] as u32 {
        1 => ConeMatch::Tension,
        2 => ConeMatch::Compression,
        _ => ConeMatch::Shear,
    };
    let n = r[14] as usize;
    let law = match law {
        0 => return None,
        1 => Law::J2,
        2 => Law::DruckerPrager {
            friction,
            dilatancy,
            cone,
        },
        _ => Law::DruckerPragerCap {
            friction,
            dilatancy,
            cone,
            cap_beta: r[13],
            table: HardeningTable::new(r[15..15 + n].to_vec(), r[15 + n..15 + 2 * n].to_vec())
                .unwrap(),
        },
    };
    Some(HenckyPlasticity::new(law, yield_stress, slope, iterations, tol).unwrap())
}

fn state_values(e: &Hexa3813x9) -> Vec<f64> {
    let s = e.plastic_state();
    s.iter()
        .map(|p| p.alpha)
        .chain(s.iter().flat_map(|p| p.ccp_inverse))
        .collect()
}

#[test]
fn hencky_plasticity_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-3813-9-plastic.csv"));
    let mut scale = BTreeMap::new();
    for (code, r) in rows.iter().filter(|(c, _)| *c == 3 || *c == 8) {
        let at = if *code == 3 { 68 } else { 67 };
        let top = scale.entry(r[0] as u32).or_insert(0f64);
        *top = r[at..at + N].iter().fold(*top, |m, v| m.max(v.abs()));
    }
    for (_, r) in rows.iter().filter(|(c, _)| *c == 1) {
        let id = r[0] as u32;
        let face = rows
            .iter()
            .find(|(c, q)| *c == 2 && q[0] as u32 == id)
            .map(|(_, q)| q[35] * q[36])
            .unwrap();
        let top = scale.entry(id).or_insert(0f64);
        *top = top.max(r[6] * face);
    }
    let mut settings = BTreeMap::new();
    let mut elements: BTreeMap<u32, Hexa3813x9> = BTreeMap::new();
    let mut worst = [Report::default(), Report::default(), Report::default()];
    let mut counts = [0usize; 10];
    // The returns taken, per law (0 elastic Hencky, 1 J2, 2 Drucker-Prager, 3 cap).
    let mut branches: BTreeMap<u32, BTreeSet<Branch>> = BTreeMap::new();
    let mut laws = BTreeMap::new();
    let material = |r: &[f64]| Material::new(r[2], r[3], r[4]).unwrap();
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        let id = r[0] as u32;
        match code {
            1 => {
                laws.insert(id, r[1] as u32);
                settings.insert(id, (material(r), r[5], plasticity(r)));
            }
            2 => {
                let (m, alpha, p) = settings[&id].clone();
                let e = Hexa3813x9::new(&r[1..34], [r[34], r[35], r[36]], &m, alpha)
                    .unwrap()
                    .with_formulation(Formulation::Hencky(p));
                elements.insert(id, e);
            }
            3 => {
                let e = elements.get_mut(&id).unwrap();
                let label = format!("case {id} step {}", r[1]);
                let f = e
                    .internal_forces(&r[2..35], &r[35..68])
                    .unwrap_or_else(|err| panic!("{label}: {err:?}"));
                branches
                    .entry(laws[&id])
                    .or_default()
                    .extend(e.branches().iter().copied());
                close(
                    &format!("{label} Fi"),
                    &f,
                    &r[68..101],
                    scale[&id],
                    TOL,
                    &mut worst[0],
                );
                close(
                    &format!("{label} state"),
                    &state_values(e),
                    &r[101..181],
                    0.,
                    TOL,
                    &mut worst[1],
                );
                close(
                    &format!("{label} H"),
                    &e.krm(1., 0.5, 0.).unwrap(),
                    &r[181..1270],
                    0.,
                    TOL,
                    &mut worst[2],
                );
            }
            6 => {
                let Some(Formulation::Hencky(Some(p))) =
                    elements.get(&id).map(|e| e.formulation().clone())
                else {
                    panic!("case {id}: no plasticity");
                };
                let Law::DruckerPragerCap { table, .. } = p.law() else {
                    panic!("case {id}: not a cap law");
                };
                let (value, slope) = table.evaluate(r[1]);
                close(
                    &format!("case {id} hardening at {}", r[1]),
                    &[value, slope],
                    &r[2..4],
                    0.,
                    TOL,
                    &mut worst[1],
                );
            }
            9 => {
                // Chrono throws; the port refuses and keeps the plastic state of the last step.
                let e = elements.get_mut(&id).unwrap();
                let before = state_values(e);
                assert_eq!(
                    e.internal_forces(&r[2..35], &r[35..68]),
                    Err(Error::NumericalFailure)
                );
                assert_eq!(state_values(e), before);
            }
            7 => {
                let e = &elements[&id];
                close(
                    &format!("case {id} checkpoint"),
                    &e.checkpoint(),
                    &r[1..],
                    0.,
                    TOL,
                    &mut worst[1],
                );
            }
            8 => {
                let (m, alpha, p) = settings[&id].clone();
                let saved = elements[&id].checkpoint();
                let reference: Vec<f64> = rows
                    .iter()
                    .find(|(c, q)| *c == 2 && q[0] as u32 == id)
                    .map(|(_, q)| q[1..34].to_vec())
                    .unwrap();
                let dims = rows
                    .iter()
                    .find(|(c, q)| *c == 2 && q[0] as u32 == id)
                    .map(|(_, q)| [q[34], q[35], q[36]])
                    .unwrap();
                let mut fresh = Hexa3813x9::new(&reference, dims, &m, alpha)
                    .unwrap()
                    .with_formulation(Formulation::Hencky(p));
                fresh.restore(&saved).unwrap();
                let f = fresh.internal_forces(&r[1..34], &r[34..67]).unwrap();
                close(
                    &format!("case {id} restored Fi"),
                    &f,
                    &r[67..100],
                    scale[&id],
                    TOL,
                    &mut worst[0],
                );
            }
            _ => panic!("record {code}"),
        }
    }
    for (name, w) in ["forces", "plastic state", "Jacobian"].iter().zip(&worst) {
        println!("{name}: worst relative error {:e}", w.max);
    }
    for w in &worst {
        w.finish();
    }
    assert_eq!(
        (counts[1], counts[2], counts[3], counts[6], counts[7], counts[8], counts[9]),
        (11, 11, 73, 21, 10, 10, 1)
    );
    // Every return of each law is exercised by the compiled reference.
    use Branch::*;
    let expected: BTreeMap<u32, BTreeSet<Branch>> = [
        (0, vec![Elastic]),
        (1, vec![Elastic, Radial]),
        (2, vec![Elastic, Face, Apex]),
        (3, vec![Elastic, Face, Apex, Cap, Transition]),
    ]
    .into_iter()
    .map(|(law, b)| (law, b.into_iter().collect()))
    .collect();
    assert_eq!(branches, expected);
}

#[test]
fn invalid_plastic_state_and_checkpoint_are_refused() {
    let m = Material::new(2.0e8, 0.3, 7800.).unwrap();
    let mut x = vec![];
    for p in [
        [0., 0., 0.],
        [0.2, 0., 0.],
        [0.2, 0.2, 0.],
        [0., 0.2, 0.],
        [0., 0., 0.2],
        [0.2, 0., 0.2],
        [0.2, 0.2, 0.2],
        [0., 0.2, 0.2],
    ] {
        x.extend(p);
    }
    x.extend([0.; 9]);
    let law = HenckyPlasticity::new(Law::J2, 1e5, 0., 1, 1e-8).unwrap();
    let mut e = Hexa3813x9::new(&x, [0.2; 3], &m, 0.)
        .unwrap()
        .with_formulation(Formulation::Hencky(Some(law)));
    let mut bad = [PlasticPoint::default(); 8];
    bad[3].ccp_inverse[4] = f64::NAN;
    assert_eq!(e.set_plastic_state(&bad), Err(Error::InvalidInput));
    assert_eq!(e.plastic_state(), &[PlasticPoint::default(); 8]);
    let mut c = e.checkpoint();
    assert_eq!(c.len(), 84);
    c[10] = 3.;
    assert_eq!(e.restore(&c), Err(Error::InvalidInput));
    assert_eq!(e.restore(&c[..83]), Err(Error::InvalidInput));
    // A flattened element has no logarithmic strain: refused, state unchanged.
    let mut flat = x.clone();
    for n in 4..8 {
        flat[3 * n + 2] = 0.;
    }
    assert_eq!(
        e.internal_forces(&flat, &[0.; 33]),
        Err(Error::NumericalFailure)
    );
    assert_eq!(e.plastic_state(), &[PlasticPoint::default(); 8]);
    // A non-finite hardening variable is refused as well.
    let mut bad = [PlasticPoint::default(); 8];
    bad[5].alpha = f64::INFINITY;
    assert_eq!(e.set_plastic_state(&bad), Err(Error::InvalidInput));
    assert_eq!(e.plastic_state(), &[PlasticPoint::default(); 8]);
    // A stretch of 1 % yields; selecting a formulation returns the state to the stress-free one.
    let stretched: Vec<f64> = x
        .iter()
        .enumerate()
        .map(|(k, v)| if k < 24 && k % 3 == 0 { v * 1.01 } else { *v })
        .collect();
    e.internal_forces(&stretched, &[0.; 33]).unwrap();
    assert_ne!(e.plastic_state(), &[PlasticPoint::default(); 8]);
    let formulation = e.formulation().clone();
    let e = e.with_formulation(formulation);
    assert_eq!(e.plastic_state(), &[PlasticPoint::default(); 8]);
}
