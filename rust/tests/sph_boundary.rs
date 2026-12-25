//! Replays sph-boundary.csv, the host build of the upstream boundary kernels of
//! SphForceWCSPH.cu (src/tests/rust/sph-boundary.sh, 64-bit Real): calcKernelSupport_D,
//! CfdAdamiBC_D, CrmAdamiBC_D, CfdHolmesBC_D and CrmHolmesBC_D on three configurations
//! (cubic and Tait, quintic and isothermal with a periodic x axis, Wendland and Tait with
//! a base pressure), each with fluid, wall and moving solid markers.
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-11 max(1, |reference|). The port keeps the operation order of the C++ kernels,
//! so only pow() inside the equation of state can differ in the last digit.
use chrono_rs::{
    math::Vec3,
    sph::{
        boundary::{self, Markers, Method, Params, Problem},
        grid::periodic_distance,
    },
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-11;
static REPLAY: Replay = Replay::new(TOLERANCE);

fn close(actual: f64, expected: f64, what: &str) {
    REPLAY.close(actual, expected, what);
}

#[derive(Default)]
struct Case {
    params: Option<Params>,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rho_pres_mu: Vec<[f64; 4]>,
    tau_diag: Vec<Vec3>,
    tau_off: Vec<Vec3>,
    acceleration: Vec<Vec3>,
    start: Vec<u32>,
    list: Vec<u32>,
}

#[test]
fn replays_every_reference_row() {
    let rows = replay::rows(include_str!("sph-boundary.csv"));
    let mut cases: Vec<Case> = Vec::new();
    for row in &rows {
        match row[0] as usize {
            40 => cases.push(Case {
                params: Some(Params::from_values(&row[2..16]).unwrap()),
                ..Case::default()
            }),
            41 => {
                let c = &mut cases[row[1] as usize];
                c.position.push(vec3(&row[3..6]));
                c.velocity.push(vec3(&row[6..9]));
                c.rho_pres_mu.push([row[9], row[10], row[11], row[12]]);
                c.tau_diag.push(vec3(&row[13..16]));
                c.tau_off.push(vec3(&row[16..19]));
                c.acceleration.push(vec3(&row[19..22]));
            }
            _ => {}
        }
    }
    // The neighbor list of a marker: the marker, then every other marker closer than the support
    // radius, measured with the periodic distance.
    for c in &mut cases {
        let p = c.params.unwrap();
        let radius = p.h_multiplier * p.h;
        let n = c.position.len();
        for i in 0..n {
            c.start.push(c.list.len() as u32);
            c.list.push(i as u32);
            for j in (0..n).filter(|&j| j != i) {
                let (d, _) =
                    periodic_distance(c.position[i], c.position[j], p.periods, p.eps_min_dis * p.h);
                if d.x * d.x + d.y * d.y + d.z * d.z < radius * radius {
                    c.list.push(j as u32);
                }
            }
        }
        c.start.push(c.list.len() as u32);
    }
    let run = |c: &Case, method, problem| {
        let m = Markers {
            position: &c.position,
            velocity: &c.velocity,
            rho_pres_mu: &c.rho_pres_mu,
            tau_diag: &c.tau_diag,
            tau_off: &c.tau_off,
            acceleration: &c.acceleration,
        };
        let p = c.params.as_ref().unwrap();
        let out = boundary::apply(p, method, problem, &m, &c.start, &c.list).unwrap();
        // One marker at a time gives the same state, and None for a fluid marker.
        let support: Vec<[f64; 2]> = (0..out.len())
            .map(|i| boundary::kernel_support(p, &m, &c.start, &c.list, i).unwrap())
            .collect();
        for (i, all) in out.iter().enumerate() {
            let one =
                boundary::apply_marker(p, method, problem, &m, &support, &c.start, &c.list, i);
            let fluid = c.rho_pres_mu[i][3] <= -0.5;
            assert_eq!(one.unwrap(), (!fluid).then_some(*all));
        }
        out
    };
    let outputs = [
        (43, Method::Adami, Problem::Cfd),
        (44, Method::Adami, Problem::Crm),
        (45, Method::Holmes, Problem::Cfd),
        (46, Method::Holmes, Problem::Crm),
    ]
    .map(|(tag, method, problem)| {
        let per_case: Vec<_> = cases.iter().map(|c| run(c, method, problem)).collect();
        (tag, problem, per_case)
    });
    let mut seen = [0usize; 47];
    for row in &rows {
        let tag = row[0] as usize;
        seen[tag] += 1;
        let what = format!("{row:?}");
        let (case, i) = (row[1] as usize, row[2] as usize);
        match tag {
            42 => {
                let c = &cases[case];
                let m = Markers {
                    position: &c.position,
                    velocity: &c.velocity,
                    rho_pres_mu: &c.rho_pres_mu,
                    tau_diag: &c.tau_diag,
                    tau_off: &c.tau_off,
                    acceleration: &c.acceleration,
                };
                let s =
                    boundary::kernel_support(c.params.as_ref().unwrap(), &m, &c.start, &c.list, i)
                        .unwrap();
                close(s[0], row[3], &what);
                close(s[1], row[4], &what);
            }
            43..=46 => {
                let (_, problem, per_case) = outputs.iter().find(|o| o.0 == tag).unwrap();
                let o = per_case[case][i];
                for (a, b) in [o.velocity.x, o.velocity.y, o.velocity.z]
                    .into_iter()
                    .zip(&row[3..6])
                {
                    close(a, *b, &what);
                }
                if *problem == Problem::Cfd {
                    close(o.density, row[6], &what);
                    close(o.pressure, row[7], &what);
                } else {
                    let tau = [
                        o.tau_diag.x,
                        o.tau_diag.y,
                        o.tau_diag.z,
                        o.tau_off.x,
                        o.tau_off.y,
                        o.tau_off.z,
                    ];
                    for (a, b) in tau.into_iter().zip(&row[6..12]) {
                        close(a, *b, &what);
                    }
                }
            }
            _ => {}
        }
    }
    eprintln!(
        "largest error of {} rows: {:e}",
        rows.len(),
        REPLAY.largest()
    );
    for tag in [40, 41, 42, 43, 44, 45, 46] {
        assert!(
            seen[tag] > 0 || tag == 40 || tag == 41,
            "no rows with tag {tag}"
        );
    }
}

#[test]
fn boundary_markers_without_fluid_neighbors_are_cleared() {
    let p = Params::from_values(&[
        1., 0.1, 2., 0.01, 0., 0., 0., 1., 1000., 10., 0., 0., 0., 0.,
    ])
    .unwrap();
    let position = [Vec3::ZERO, Vec3::new(5., 0., 0.)];
    let velocity = [Vec3::ZERO, Vec3::new(1., 2., 3.)];
    let rho = [[1000., 3., 0., 0.], [1000., 3., 0., 0.]];
    let zero = [Vec3::ZERO; 2];
    let m = Markers {
        position: &position,
        velocity: &velocity,
        rho_pres_mu: &rho,
        tau_diag: &zero,
        tau_off: &zero,
        acceleration: &zero,
    };
    // Two wall markers far apart: neither has a fluid neighbor, so both are cleared.
    for method in [Method::Adami, Method::Holmes] {
        let out = boundary::apply(&p, method, Problem::Cfd, &m, &[0, 1, 2], &[0, 1]).unwrap();
        assert_eq!(out[1].velocity, Vec3::ZERO);
        assert_eq!(out[1].pressure, 0.);
        assert_eq!(out[1].density, 1000.);
    }
}
