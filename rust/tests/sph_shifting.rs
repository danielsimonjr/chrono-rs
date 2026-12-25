//! Replays sph-shifting.csv, the host build of the upstream shifting and density
//! kernels of SphForceWCSPH.cu (src/tests/rust/sph-shifting.sh, 64-bit Real):
//! Calc_Shifting_D with ShiftingAccumulateNeighborContrib for PPST, XSPH,
//! PPST_XSPH, DIFFUSION and DIFFUSION_XSPH (four kernels, a periodic x axis,
//! limited and unlimited PPST shifts, a marker at rest, a divergence at the
//! lower taper anchor), and calcRho_kernel with the argument density_reinit 0
//! and 1, and ReCalcDensityD_F1 with the denominator that it drops. The scene has fluid, wall and solid markers, an isolated fluid marker,
//! two coincident fluid markers, a ghost and a helper marker.
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-14 max(1, |reference|). The port keeps the operation order of the C++
//! kernels and the single-precision literals, and calls no function of the
//! platform except the square root.
use chrono_rs::{
    math::Vec3,
    sph::{
        crm::Error,
        shifting::{self, Params, State},
    },
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-14;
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
    divergence: Vec<f64>,
    start: Vec<u32>,
    list: Vec<u32>,
}

impl Case {
    fn state(&self) -> State<'_> {
        State {
            position: &self.position,
            velocity: &self.velocity,
            rho_pres_mu: &self.rho_pres_mu,
        }
    }

    fn neighbors(&self, h_multiplier: f64) -> (Vec<u32>, Vec<u32>) {
        let p = self.params.unwrap();
        replay::neighbors(
            &self.position,
            p.periods,
            p.eps_min_dis * p.h,
            h_multiplier * p.h,
        )
    }

    fn density(&self, i: usize) -> Result<Option<f64>, Error> {
        let p = self.params.as_ref().unwrap();
        shifting::reinitialized_density(p, &self.state(), &self.start, &self.list, i)
    }
}

/// The parameter block of a row 60: the 14 values after the tag and the case, the periods and
/// the compiled-quirks flag, which the reference needs for DIFFUSION_XSPH.
fn params(row: &[f64]) -> Option<Params> {
    let values: Vec<f64> = row[2..16]
        .iter()
        .chain(&row[19..22])
        .chain(&[1.])
        .copied()
        .collect();
    Params::from_values(&values)
}

fn cases(rows: &[Vec<f64>]) -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();
    for row in rows {
        match row[0] as usize {
            60 => cases.push(Case {
                params: Some(params(row).unwrap()),
                ..Case::default()
            }),
            61 => {
                let c = &mut cases[row[1] as usize];
                c.position.push(vec3(&row[3..6]));
                c.velocity.push(vec3(&row[6..9]));
                c.rho_pres_mu.push([row[9], row[10], row[11], row[12]]);
                c.divergence.push(row[13]);
            }
            _ => {}
        }
    }
    for c in &mut cases {
        (c.start, c.list) = c.neighbors(c.params.unwrap().h_multiplier);
    }
    cases
}

#[test]
fn replays_every_reference_row() {
    let rows = replay::rows(include_str!("sph-shifting.csv"));
    let cases = cases(&rows);
    let mut seen = [0usize; 65];
    let (mut limited, mut unlimited) = (0, 0);
    for row in &rows {
        let tag = row[0] as usize;
        seen[tag] += 1;
        let what = format!("{row:?}");
        let (case, i) = (row[1] as usize, row[2] as usize);
        let c = &cases[case];
        match tag {
            62 => {
                let p = c.params.as_ref().unwrap();
                let v =
                    shifting::velocity(p, &c.state(), &c.divergence, &c.start, &c.list, i).unwrap();
                close(v.x, row[3], &what);
                close(v.y, row[4], &what);
                close(v.z, row[5], &what);
                if p.method == shifting::Method::Ppst && v != Vec3::ZERO {
                    // A limited PPST shift has the length 0.05 |v| (up to the 1e-9 offset).
                    let cap = f64::from(0.05_f32) * c.velocity[i].norm();
                    if (v.norm() - cap).abs() < 1e-3 * cap {
                        limited += 1;
                    } else {
                        unlimited += 1;
                    }
                }
            }
            63 => {
                // The argument 1 leaves the density unchanged.
                close(c.rho_pres_mu[i][0], row[4], &what);
                match c.density(i).unwrap() {
                    Some(rho) => close(rho, row[3], &what),
                    None => close(c.rho_pres_mu[i][0], row[3], &what),
                }
            }
            64 => {
                let p = c.params.as_ref().unwrap();
                let sums = shifting::density_sums(p, &c.state(), &c.start, &c.list, i);
                let (density, volume) = sums.unwrap();
                close(density, row[3], &what);
                close(volume, row[4], &what);
            }
            _ => {}
        }
    }
    eprintln!(
        "largest error of {} rows: {:e}",
        rows.len(),
        REPLAY.largest()
    );
    for tag in [60, 61, 62, 63, 64] {
        assert!(seen[tag] > 0, "no rows with tag {tag}");
    }
    assert!(limited > 0, "no limited PPST shift");
    // The PPST_XSPH configuration has small coefficients: its shifts stay below the limit.
    let c = &cases[2];
    let p = c.params.unwrap();
    let pp = Params {
        method: shifting::Method::Ppst,
        ..p
    };
    let any_free = (0..48).any(|i| {
        let v = shifting::velocity(&pp, &c.state(), &c.divergence, &c.start, &c.list, i).unwrap();
        let cap = f64::from(0.05_f32) * c.velocity[i].norm();
        v.norm() < 0.99 * cap
    });
    assert!(any_free || unlimited > 0, "no unlimited PPST shift");
    // The isolated fluid marker gets the density zero.
    assert_eq!(cases[0].density(128).unwrap(), Some(0.));
}

#[test]
fn diffusion_xsph_adds_the_xsph_velocity_unless_compiled_quirks() {
    let rows = replay::rows(include_str!("sph-shifting.csv"));
    let cases = cases(&rows);
    let c = &cases[4];
    let quirks = c.params.unwrap();
    assert_eq!(quirks.method, shifting::Method::DiffusionXsph);
    let documented = Params {
        compiled_quirks: false,
        ..quirks
    };
    let only = |method| Params {
        method,
        compiled_quirks: false,
        ..quirks
    };
    let run = |p: &Params, i| {
        shifting::velocity(p, &c.state(), &c.divergence, &c.start, &c.list, i).unwrap()
    };
    // The manual defines DIFFUSION_XSPH as the sum of both methods. The bottom layer (0 to 15) has wall
    // neighbors: they enter the diffusion sum and, as in XSPH and PPST_XSPH, not the velocity average.
    for i in 0..48 {
        let (sum, compiled) = (run(&documented, i), run(&quirks, i));
        assert_eq!(compiled, run(&only(shifting::Method::Diffusion), i));
        let xsph = run(&only(shifting::Method::Xsph), i);
        assert!(
            (sum - (xsph + compiled)).norm() <= 1e-15,
            "marker {i}: {sum:?} against {xsph:?} + {compiled:?}"
        );
        assert_ne!(sum, compiled);
    }
}

#[test]
fn neighbors_outside_the_support_do_not_count() {
    let rows = replay::rows(include_str!("sph-shifting.csv"));
    for c in cases(&rows) {
        let p = Params {
            h_multiplier: 1.2,
            ..c.params.unwrap()
        };
        let (start, list) = c.neighbors(1.2);
        assert!(list.len() < c.list.len());
        let run = |start, list, i| {
            (
                shifting::velocity(&p, &c.state(), &c.divergence, start, list, i),
                shifting::reinitialized_density(&p, &c.state(), start, list, i),
            )
        };
        for i in 0..c.position.len() {
            assert_eq!(run(&c.start, &c.list, i), run(&start, &list, i));
        }
    }
}

#[test]
fn taper_and_rejections() {
    assert_eq!(shifting::diffusion_taper(2., 2., 2.9), 0.);
    assert_eq!(shifting::diffusion_taper(3., 2., 2.9), 1.);
    assert!((shifting::diffusion_taper(2.45, 2., 2.9) - 0.5).abs() < 1e-15);
    assert_eq!(shifting::diffusion_taper(2., 2., 2.), 0.);
    assert_eq!(shifting::diffusion_taper(f64::NAN, 2., 2.9), 0.);
    let rows = replay::rows(include_str!("sph-shifting.csv"));
    let cases = cases(&rows);
    let c = &cases[0];
    let p = c.params.unwrap();
    let s = c.state();
    let n = c.position.len();
    assert_eq!(
        shifting::velocity(&p, &s, &c.divergence, &c.start, &c.list, n),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        shifting::velocity(&p, &s, &c.divergence[1..], &c.start, &c.list, 0),
        Err(Error::InvalidInput)
    );
    let mut bad = p;
    bad.dt = 0.;
    assert_eq!(
        shifting::velocity(&bad, &s, &c.divergence, &c.start, &c.list, 0),
        Err(Error::InvalidInput)
    );
    let mut row = rows.iter().find(|r| r[0] == 60.).unwrap().clone();
    for (k, x) in [
        (2, 0.),
        (2, 6.),
        (3, 4.),
        (4, -1.),
        (15, 0.),
        (11, f64::NAN),
    ] {
        row[k] = x;
        assert!(params(&row).is_none(), "value {k} = {x}");
        row = rows.iter().find(|r| r[0] == 60.).unwrap().clone();
    }
    let sums = |p: &Params, start: &[u32], i| shifting::density_sums(p, &s, start, &c.list, i);
    assert_eq!(sums(&p, &c.start, n), Err(Error::InvalidInput));
    assert_eq!(sums(&p, &c.start[1..], 0), Err(Error::InvalidInput));
    assert_eq!(sums(&bad, &c.start, 0), Err(Error::InvalidInput));
    let mut empty = s.rho_pres_mu.to_vec();
    empty[0][0] = 0.;
    let empty = State {
        rho_pres_mu: &empty,
        ..s
    };
    let refused = shifting::density_sums(&p, &empty, &c.start, &c.list, 0);
    assert_eq!(refused, Err(Error::NotFinite));
    // Walls and solids are not SPH markers: the kernel leaves their density alone.
    assert_eq!(c.density(48).unwrap(), None);
    assert_eq!(c.density(120).unwrap(), None);
}
