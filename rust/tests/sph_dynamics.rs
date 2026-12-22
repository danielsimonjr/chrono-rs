//! Replays sph-dynamics.csv, the host build of the per-marker update kernels of
//! SphFluidDynamics.cu (src/tests/rust/sph-dynamics.sh, 64-bit Real):
//! UpdateActivityD with checkActivityD and inAABB (six active domains, one
//! inverted, before and after the free-flow time, with and without domains,
//! periodic axes), EulerStep_D and MidpointStep_D (Tait with and without a base
//! pressure, isothermal, active, asleep and outside markers), the inlet kernel
//! ApplyInletBoundaryX_D and the periodic kernels ApplyPeriodicBoundaryX/Y/Z_D.
//! The scene has fluid, ghost, wall and solid markers inside and outside the box,
//! one on a face and one on a box corner. The three inlet positions zero the
//! pressure everywhere, in half of the box and nowhere.
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-13 max(1, |reference|). The port keeps the operation order of the C++
//! kernels; only pow() inside the equation of state can differ in the last digit.
use chrono_rs::{
    math::Vec3,
    sph::{
        dynamics::{self, ActiveDomain, Bounds, Domain, Marker, State, Step},
        Eos,
    },
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-13;
static REPLAY: Replay = Replay::new(TOLERANCE);

fn close(actual: f64, expected: f64, what: &str) {
    REPLAY.close(actual, expected, what);
}

struct Case {
    eos: State,
    dt: f64,
    time: f64,
    has_ad: bool,
    domain: Domain,
    bounds: Bounds,
    markers: Vec<Marker>,
    xsph: Vec<Vec3>,
    deriv: Vec<[f64; 4]>,
    activity: Vec<i32>,
}

fn all(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    for (a, b) in actual.iter().zip(expected) {
        close(*a, *b, what);
    }
}

#[test]
fn replays_every_reference_row() {
    let rows = replay::rows(include_str!("sph-dynamics.csv"));
    let mut domains = Vec::new();
    let mut cases: Vec<Case> = Vec::new();
    for r in &rows {
        match r[0] as u32 {
            71 => domains.push(ActiveDomain {
                inverted: r[2] != 0.,
                active_min: vec3(&r[3..6]),
                active_max: vec3(&r[6..9]),
                extended_min: vec3(&r[9..12]),
                extended_max: vec3(&r[12..15]),
            }),
            70 => cases.push(Case {
                eos: State {
                    eos: [Eos::Tait, Eos::Isothermal][r[2] as usize],
                    rho0: r[3],
                    sound_speed: r[4],
                    base_pressure: r[5],
                },
                dt: r[6],
                time: r[8],
                has_ad: r[9] != 0.,
                domain: Domain {
                    origin: vec3(&r[13..16]),
                    dims: vec3(&r[16..19]),
                    periodic: [r[10] != 0., r[11] != 0., r[12] != 0.],
                    free_flow_duration: r[7],
                },
                bounds: Bounds {
                    min: vec3(&r[19..22]),
                    max: vec3(&r[22..25]),
                    delta_pressure: vec3(&r[25..28]),
                    inlet_velocity: r[28],
                    inlet_x: r[29],
                },
                markers: vec![],
                xsph: vec![],
                deriv: vec![],
                activity: vec![],
            }),
            72 => {
                let c = cases.last_mut().unwrap();
                c.markers.push(Marker {
                    position: vec3(&r[3..6]),
                    velocity: vec3(&r[6..9]),
                    rho_pres_mu: [r[9], r[10], r[11], r[12]],
                });
                c.xsph.push(vec3(&r[13..16]));
                c.deriv.push([r[16], r[17], r[18], r[19]]);
                c.activity.push(r[20] as i32);
            }
            _ => {}
        }
    }
    let mut seen = [0usize; 80];
    let (mut asleep, mut outside, mut moved) = (0, 0, 0);
    for r in &rows {
        let tag = r[0] as usize;
        seen[tag] += 1;
        if !(73..=79).contains(&tag) {
            continue;
        }
        let what = format!("{r:?}");
        let c = &cases[r[1] as usize];
        let i = r[2] as usize;
        let mut m = c.markers[i];
        match tag {
            73 => {
                let ad = c.has_ad.then_some(&domains[..]);
                let (a, e) = dynamics::update_activity(&mut m, &c.domain, ad, c.time);
                assert_eq!([f64::from(a), f64::from(e)], [r[3], r[4]], "{what}");
                asleep += usize::from(a == 0);
                outside += usize::from(a == -1);
                all(&[m.velocity.x, m.velocity.y, m.velocity.z], &r[5..8], &what);
            }
            74 | 75 => {
                let kind = if tag == 74 {
                    Step::Euler
                } else {
                    Step::Midpoint
                };
                let changed = dynamics::step(
                    &mut m,
                    kind,
                    &c.eos,
                    c.dt,
                    c.xsph[i],
                    c.deriv[i],
                    c.activity[i],
                )
                .unwrap();
                moved += usize::from(changed);
                let v = [
                    m.position.x,
                    m.position.y,
                    m.position.z,
                    m.velocity.x,
                    m.velocity.y,
                    m.velocity.z,
                ];
                all(&v, &r[3..9], &what);
                all(&m.rho_pres_mu[..2], &r[9..11], &what);
            }
            76 => {
                dynamics::apply_inlet_x(&mut m, &c.bounds);
                let v = [
                    m.position.x,
                    m.position.y,
                    m.position.z,
                    m.velocity.x,
                    m.velocity.y,
                    m.velocity.z,
                    m.rho_pres_mu[1],
                ];
                all(&v, &r[3..10], &what);
            }
            _ => {
                dynamics::apply_periodic(&mut m, &c.bounds, tag - 77);
                all(
                    &[m.position.x, m.position.y, m.position.z, m.rho_pres_mu[1]],
                    &r[3..7],
                    &what,
                );
            }
        }
    }
    eprintln!(
        "largest error of {} rows: {:e}",
        rows.len(),
        REPLAY.largest()
    );
    for (tag, count) in seen.iter().enumerate().skip(70) {
        assert!(*count > 0, "no rows with tag {tag}");
    }
    assert!(
        asleep > 0 && outside > 0 && moved > 0,
        "{asleep} asleep, {outside} outside, {moved} moved"
    );
}

#[test]
fn boxes_and_rejections() {
    let unit = (Vec3::ZERO, Vec3::new(1., 1., 1.));
    assert!(dynamics::in_aabb(Vec3::new(1., 0., 0.5), unit.0, unit.1));
    assert!(!dynamics::in_aabb(
        Vec3::new(1. + 1e-15, 0., 0.5),
        unit.0,
        unit.1
    ));
    let inverted = ActiveDomain {
        inverted: true,
        active_min: unit.0,
        active_max: unit.1,
        extended_min: unit.0,
        extended_max: unit.1,
    };
    assert_eq!(
        dynamics::check_activity(Vec3::new(0.5, 0.5, 0.5), &[inverted]),
        (false, false)
    );
    let eos = State {
        eos: Eos::Tait,
        rho0: 1000.,
        sound_speed: 10.,
        base_pressure: 0.,
    };
    let fluid = Marker {
        position: Vec3::ZERO,
        velocity: Vec3::X,
        rho_pres_mu: [1000., 0., 0., -1.],
    };
    // A non-finite result leaves the marker unchanged.
    let mut m = fluid;
    assert_eq!(
        dynamics::step(
            &mut m,
            Step::Euler,
            &eos,
            1.,
            Vec3::ZERO,
            [f64::INFINITY, 0., 0., 0.],
            1
        ),
        None
    );
    assert_eq!(m, fluid);
    // Asleep markers and walls do not move.
    assert_eq!(
        dynamics::step(
            &mut m,
            Step::Midpoint,
            &eos,
            1.,
            Vec3::ZERO,
            [1., 0., 0., 0.],
            0
        ),
        Some(false)
    );
    let mut wall = Marker {
        rho_pres_mu: [1000., 0., 0., 0.],
        ..fluid
    };
    assert_eq!(
        dynamics::step(
            &mut wall,
            Step::Euler,
            &eos,
            1.,
            Vec3::ZERO,
            [1., 0., 0., 0.],
            1
        ),
        Some(false)
    );
    // An invalid axis leaves the marker unchanged.
    let b = Bounds {
        min: unit.0,
        max: unit.1,
        delta_pressure: Vec3::new(1., 2., 3.),
        inlet_velocity: 0.,
        inlet_x: 0.,
    };
    let mut far = Marker {
        position: Vec3::new(5., 5., 5.),
        ..fluid
    };
    dynamics::apply_periodic(&mut far, &b, 3);
    assert_eq!(far.position, Vec3::new(5., 5., 5.));
}
