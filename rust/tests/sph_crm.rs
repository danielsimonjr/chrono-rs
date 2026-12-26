//! Replays sph-crm.csv, the host build of the upstream CRM code of chrono_fsi/sph:
//! CrmCalcDvDt_D, CrmCalcRHS_D, TauEulerStep and the rheology helpers of
//! SphGeneral.cuh (src/tests/rust/sph-crm.sh, 64-bit Real).
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-11 max(1, |reference|). The port keeps the operation order and the
//! single-precision constants of the C++ code, so the sums over neighbors, the
//! return mapping and its quadratic root agree to rounding. Only pow() can differ
//! in the last digit. Flags and counts are exact.
use chrono_rs::{
    math::Vec3,
    sph::crm::{self, FrictionLaw, Params, Rates, State, Stress},
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-11;
static REPLAY: Replay = Replay::new(TOLERANCE);

fn close(actual: f64, expected: f64, what: &str) {
    REPLAY.close(actual, expected, what);
}

fn rows() -> Vec<Vec<f64>> {
    replay::rows(include_str!("sph-crm.csv"))
}

#[derive(Default)]
struct Case {
    params: Option<Params>,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rho_pres_mu: Vec<[f64; 4]>,
    tau_diag: Vec<Vec3>,
    tau_off: Vec<Vec3>,
    pc_ev_sv: Vec<Vec3>,
    start: Vec<u32>,
    list: Vec<u32>,
    rates: Vec<Vec<f64>>,
}

fn params(v: &[f64]) -> Params {
    // The reference has no periodic axis: append the three zero periods.
    let mut flat = v.to_vec();
    flat.extend([0., 0., 0.]);
    Params::from_values(&flat).unwrap()
}

#[test]
fn replays_every_reference_row() {
    let mut cases: Vec<Case> = Vec::new();
    let mut counts = [0usize; 40];
    let all = rows();
    // First pass: the inputs of each configuration.
    for row in &all {
        let tag = row[0] as usize;
        counts[tag] += 1;
        match tag {
            19 => {
                cases.push(Case {
                    params: Some(params(&row[2..])),
                    ..Case::default()
                });
            }
            21 => {
                let c = &mut cases[row[1] as usize];
                assert_eq!(c.position.len(), row[2] as usize);
                c.position.push(vec3(&row[3..6]));
                c.velocity.push(vec3(&row[6..9]));
                c.rho_pres_mu.push([row[9], row[10], row[11], row[12]]);
                c.tau_diag.push(vec3(&row[13..16]));
                c.tau_off.push(vec3(&row[16..19]));
                c.pc_ev_sv.push(vec3(&row[19..22]));
            }
            20 => cases[row[1] as usize].rates.push(row.clone()),
            _ => {}
        }
    }
    // The neighbor list of a marker: the marker, then every other marker closer than the support radius.
    for c in &mut cases {
        let p = c.params.unwrap();
        let radius = p.h_multiplier * p.h;
        for i in 0..c.position.len() {
            c.start.push(c.list.len() as u32);
            c.list.push(i as u32);
            for j in (0..c.position.len()).filter(|&j| j != i) {
                let d = c.position[i] - c.position[j];
                if d.x * d.x + d.y * d.y + d.z * d.z < radius * radius {
                    c.list.push(j as u32);
                }
            }
        }
        c.start.push(c.list.len() as u32);
    }
    // Second pass: the kernels.
    for row in &all {
        let tag = row[0] as usize;
        let what = format!("{row:?}");
        match tag {
            20 => {
                let c = &cases[row[1] as usize];
                let i = row[2] as usize;
                let state = State {
                    position: &c.position,
                    velocity: &c.velocity,
                    rho_pres_mu: &c.rho_pres_mu,
                    tau_diag: &c.tau_diag,
                    tau_off: &c.tau_off,
                    pc_ev_sv: &c.pc_ev_sv,
                };
                let r: Rates = crm::rhs(c.params.as_ref().unwrap(), &state, &c.start, &c.list, i)
                    .expect(&what);
                let expected = &row[3..];
                let ev = r.volumetric_rate.unwrap_or(c.pc_ev_sv[i].y);
                let actual = [
                    r.deriv_vel_rho[0],
                    r.deriv_vel_rho[1],
                    r.deriv_vel_rho[2],
                    r.deriv_vel_rho[3],
                    r.d_tau_diag.x,
                    r.d_tau_diag.y,
                    r.d_tau_diag.z,
                    r.d_tau_off.x,
                    r.d_tau_off.y,
                    r.d_tau_off.z,
                    ev,
                ];
                for (a, b) in actual.iter().zip(expected) {
                    close(*a, *b, &what);
                }
                assert_eq!(
                    f64::from(u8::from(r.free_surface)),
                    expected[12 - 1],
                    "{what}"
                );
                close(r.nabla_r, expected[12], &what);
                close(r.courant_dt, expected[13], &what);
                close(r.acceleration_dt, expected[14], &what);
            }
            23 => {
                let c = &cases[row[1] as usize];
                let i = row[2] as usize;
                let rates = &c.rates[i];
                let state = Stress {
                    tau_diag: c.tau_diag[i],
                    tau_off: c.tau_off[i],
                    rho_pressure: [c.rho_pres_mu[i][0], c.rho_pres_mu[i][1]],
                    pc_ev_sv: Vec3::new(c.pc_ev_sv[i].x, rates[13], c.pc_ev_sv[i].z),
                };
                let (next, failed) = crm::tau_euler_step(
                    c.params.as_ref().unwrap(),
                    row[3],
                    vec3(&rates[7..10]),
                    vec3(&rates[10..13]),
                    rates[6],
                    row[4] != 0.,
                    state,
                )
                .expect(&what);
                assert_eq!(f64::from(u8::from(failed)), row[16], "{what}");
                let actual = [
                    next.tau_diag.x,
                    next.tau_diag.y,
                    next.tau_diag.z,
                    next.tau_off.x,
                    next.tau_off.y,
                    next.tau_off.z,
                    next.rho_pressure[0],
                    next.rho_pressure[1],
                    next.pc_ev_sv.x,
                    next.pc_ev_sv.y,
                    next.pc_ev_sv.z,
                ];
                for (a, b) in actual.iter().zip(&row[5..16]) {
                    close(*a, *b, &what);
                }
            }
            24 => {
                let c = &cases[row[1] as usize];
                let state = Stress {
                    tau_diag: vec3(&row[11..14]),
                    tau_off: vec3(&row[14..17]),
                    rho_pressure: [row[17], row[18]],
                    pc_ev_sv: vec3(&row[19..22]),
                };
                let (next, failed) = crm::tau_euler_step(
                    c.params.as_ref().unwrap(),
                    row[2],
                    vec3(&row[4..7]),
                    vec3(&row[7..10]),
                    row[10],
                    row[3] != 0.,
                    state,
                )
                .expect(&what);
                assert_eq!(f64::from(u8::from(failed)), row[33], "{what}");
                let actual = [
                    next.tau_diag.x,
                    next.tau_diag.y,
                    next.tau_diag.z,
                    next.tau_off.x,
                    next.tau_off.y,
                    next.tau_off.z,
                    next.rho_pressure[0],
                    next.rho_pressure[1],
                    next.pc_ev_sv.x,
                    next.pc_ev_sv.y,
                    next.pc_ev_sv.z,
                ];
                for (a, b) in actual.iter().zip(&row[22..33]) {
                    close(*a, *b, &what);
                }
            }
            26 => close(
                crm::strain_rate(vec3(&row[1..4]), vec3(&row[4..7]), vec3(&row[7..10])),
                row[10],
                &what,
            ),
            27 => close(
                crm::tensor_norm(row[1..10].try_into().unwrap()),
                row[10],
                &what,
            ),
            28 => close(
                crm::sym_tensor_norm(vec3(&row[1..4]), vec3(&row[4..7])),
                row[7],
                &what,
            ),
            29 => close(
                crm::inertia_number(row[1], row[2], row[3], row[4]),
                row[5],
                &what,
            ),
            30 => {
                let law = [
                    FrictionLaw::Constant,
                    FrictionLaw::Linear,
                    FrictionLaw::Nonlinear,
                ][row[1] as usize];
                close(
                    crm::mu_of_i(law, row[2], row[3], row[4], row[5], row[6]),
                    row[7],
                    &what,
                );
            }
            31 => close(
                crm::effective_viscosity_upstream(row[1], row[2], row[3], row[4]),
                row[5],
                &what,
            ),
            32 => close(
                crm::herschel_bulkley_stress(row[1], row[2], row[3], row[4]),
                row[5],
                &what,
            ),
            33 => close(
                crm::herschel_bulkley_mu_eff(row[1], row[2], row[3], row[4], row[5]),
                row[6],
                &what,
            ),
            _ => {}
        }
    }
    eprintln!(
        "largest error of {} rows: {:e}",
        all.len(),
        REPLAY.largest()
    );
    for tag in [19, 20, 21, 23, 24, 26, 27, 28, 29, 30, 31, 32, 33] {
        assert!(counts[tag] > 0, "no rows with tag {tag}");
    }
}

/// IsFinite of the error flag: a finite stress and rate whose sum overflows fail the step.
#[test]
fn an_overflowing_stress_sets_the_failure_flag() {
    let all = rows();
    let p = params(&all.iter().find(|r| r[0] == 19.).unwrap()[2..]);
    let step = |tau: Vec3, rate: Vec3| {
        let state = Stress {
            tau_diag: Vec3::splat(-1.),
            tau_off: tau,
            rho_pressure: [1700., 1.],
            pc_ev_sv: Vec3::new(1000., 0., 1.5),
        };
        let out = crm::tau_euler_step(&p, 1., Vec3::ZERO, rate, 0., false, state);
        out.map(|(_, failed)| failed)
    };
    assert_eq!(step(Vec3::ZERO, Vec3::ZERO), Some(false));
    let large = Vec3::new(0., 1.7e308, 0.);
    assert_eq!(step(large, large), Some(true));
    // A state that is not finite is no input.
    assert_eq!(step(Vec3::new(0., f64::INFINITY, 0.), Vec3::ZERO), None);
}

#[test]
fn reference_exercises_both_stress_models_and_both_surface_states() {
    let all = rows();
    let flagged = all.iter().filter(|r| r[0] == 20.0 && r[14] == 1.0).count();
    let interior = all.iter().filter(|r| r[0] == 20.0 && r[14] == 0.0).count();
    assert!(flagged > 0 && interior > 0, "{flagged} {interior}");
    let mcc = all.iter().filter(|r| r[0] == 19.0 && r[2] == 1.0).count();
    assert_eq!(mcc, 2);
    // Both the zeroed and the retained stress appear after the step.
    let steps: Vec<&Vec<f64>> = all.iter().filter(|r| r[0] == 24.0).collect();
    assert!(steps
        .iter()
        .any(|r| r[22] == 0.0 && r[23] == 0.0 && r[24] == 0.0));
    assert!(steps.iter().any(|r| r[22] != 0.0));
}
