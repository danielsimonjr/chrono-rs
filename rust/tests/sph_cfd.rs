//! Replays sph-cfd.csv, the host build of the upstream fluid right-hand side of
//! SphForceWCSPH.cu (src/tests/rust/sph-cfd.sh, 64-bit Real): CfdCalcRHS_D with
//! CfdCalcDvDt_D on six configurations (four kernels, laminar and artificial
//! viscosity, delta-SPH, a periodic x axis, all four combinations of the
//! consistency flags, zero gravity), and the correction matrices of
//! calc_G_Matrix, calc_A_Matrix and calc_L_Matrix. The scene has fluid, wall and
//! solid markers, an isolated fluid marker without acceleration, two coincident
//! fluid markers, a ghost and a helper marker, six fluid markers with five
//! neighbors each, whose 6x6 system is singular, and a flat sheet without L.
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-12 max(1, |reference|). The port keeps the operation order of the C++
//! kernels. The inverse of G and the 6x6 solve for L use other but equivalent
//! formulas, and the corrected rates go through `float` copies of G and L.
use chrono_rs::{
    math::Vec3,
    sph::{
        cfd::{self, Params, State},
        crm::Error,
    },
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-12;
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
}

fn cases(rows: &[Vec<f64>]) -> Vec<Case> {
    let mut cases: Vec<Case> = Vec::new();
    for row in rows {
        match row[0] as usize {
            50 => cases.push(Case {
                params: Some(Params::from_values(&row[2..27]).unwrap()),
                ..Case::default()
            }),
            51 => {
                let c = &mut cases[row[1] as usize];
                c.position.push(vec3(&row[3..6]));
                c.velocity.push(vec3(&row[6..9]));
                c.rho_pres_mu.push([row[9], row[10], row[11], row[12]]);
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
    let rows = replay::rows(include_str!("sph-cfd.csv"));
    let cases = cases(&rows);
    let mut seen = [0usize; 54];
    let (mut singular, mut infinite) = (0, 0);
    for row in &rows {
        let tag = row[0] as usize;
        seen[tag] += 1;
        let what = format!("{row:?}");
        let (case, i) = (row[1] as usize, row[2] as usize);
        let c = &cases[case];
        let p = c.params.as_ref().unwrap();
        match tag {
            52 => {
                let r = cfd::rhs(p, &c.state(), &c.start, &c.list, i).unwrap();
                for (a, b) in r.deriv_vel_rho.iter().zip(&row[3..7]) {
                    close(*a, *b, &what);
                }
                assert_eq!(f64::from(u8::from(r.free_surface)), row[7], "{what}");
                close(r.nabla_r, row[8], &what);
                close(r.courant_dt, row[9], &what);
                // The generator writes -1 for the infinite step of a fluid marker without acceleration.
                if row[10] == -1. {
                    assert_eq!(r.acceleration_dt, f64::INFINITY, "{what}");
                    infinite += 1;
                } else {
                    close(r.acceleration_dt, row[10], &what);
                }
            }
            53 => {
                let (g, l) = cfd::correction_matrices(p, &c.state(), &c.start, &c.list, i).unwrap();
                for (a, b) in g.iter().zip(&row[3..12]) {
                    close(*a, *b, &what);
                }
                // The flag is 0 where the C++ L is NaN (a 6x6 system with a column of zeros).
                match l {
                    Some(l) => {
                        assert_eq!(row[12], 1., "{what}");
                        for (a, b) in l.iter().zip(&row[13..22]) {
                            close(*a, *b, &what);
                        }
                    }
                    None => {
                        assert_eq!(row[12], 0., "{what}");
                        singular += 1;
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
    for tag in [50, 51, 52, 53] {
        assert!(seen[tag] > 0, "no rows with tag {tag}");
    }
    assert_eq!(
        singular, 24,
        "the isolated and the coincident markers and the sheet have no L"
    );
    assert_eq!(
        infinite, 1,
        "the isolated marker without gravity has no acceleration"
    );
}

#[test]
fn corrected_rates_replace_the_pair_rates_inside_the_fluid() {
    let rows = replay::rows(include_str!("sph-cfd.csv"));
    let cases = cases(&rows);
    // Configuration 2 has both consistency flags. Without them the same marker gets the pair rates.
    let c = &cases[2];
    let p = c.params.unwrap();
    let q = Params {
        consistent_laplacian: false,
        ..p
    };
    let run = |p, i| cfd::rhs(p, &c.state(), &c.start, &c.list, i).unwrap();
    let (corrected, pair) = (run(&p, 6), run(&q, 6));
    assert_ne!(corrected.deriv_vel_rho, pair.deriv_vel_rho);
    assert_eq!(corrected.nabla_r, pair.nabla_r);
    // The middle of the flat sheet has a large kernel sum and no L.
    assert_eq!(run(&p, 143), run(&q, 143));
}

#[test]
fn a_determinant_of_g_below_its_limit_gives_the_pair_rates() {
    let rows = replay::rows(include_str!("sph-cfd.csv"));
    let cases = cases(&rows);
    // A larger marker volume makes G smaller. For some markers no other limit fails.
    let (mut only_g, mut corrected) = (0, 0);
    for c in &cases[2..4] {
        for factor in [1., 1.02, 1.04, 1.06, 1.1] {
            let mut p = c.params.unwrap();
            p.volume0 *= factor;
            let pair = Params {
                consistent_laplacian: false,
                ..p
            };
            for i in (0..c.position.len()).filter(|&i| c.rho_pres_mu[i][3] == -1.) {
                let run = |p| cfd::rhs(p, &c.state(), &c.start, &c.list, i).unwrap();
                let (g, l) =
                    cfd::correction_matrices(&p, &c.state(), &c.start, &c.list, i).unwrap();
                let inside = |m| (0.9..1.1).contains(&cfd::float_det(&m));
                let same = run(&p) == run(&pair);
                if cfd::float_det(&g) < 0.9 {
                    assert!(same, "marker {i}");
                    only_g += usize::from(l.is_some_and(inside));
                }
                corrected += usize::from(!same);
            }
        }
    }
    assert!(only_g > 0 && corrected > 0, "{only_g} {corrected}");
    println!("{only_g} markers with only det G below 0.9, {corrected} corrected");
}

#[test]
fn small_systems_and_determinants() {
    // The first pivot of a permutation is zero.
    let mut b = [[0.; 6]; 6];
    for (k, row) in b.iter_mut().enumerate() {
        row[[1, 0, 2, 3, 4, 5][k]] = 1.;
    }
    assert_eq!(cfd::inv6xdelta_mn(b), Some([0., -1., 0., -1., 0., -1.]));
    // The determinant is a float.
    let mut m = cfd::IDENTITY;
    m[0] = 1.1;
    assert_eq!(cfd::float_det(&m), f64::from(1.1_f32));
}

#[test]
fn neighbors_outside_the_support_and_boundary_pairs_do_not_count() {
    let rows = replay::rows(include_str!("sph-cfd.csv"));
    let cases = cases(&rows);
    // Lists of the full kernel support against lists of a smaller support multiple.
    let c = &cases[3];
    let p = Params {
        h_multiplier: 1.5,
        ..c.params.unwrap()
    };
    let (start, list) = c.neighbors(1.5);
    assert!(list.len() < c.list.len());
    for i in 0..c.position.len() {
        assert_eq!(
            cfd::rhs(&p, &c.state(), &c.start, &c.list, i),
            cfd::rhs(&p, &c.state(), &start, &list, i)
        );
        assert_eq!(
            cfd::correction_matrices(&p, &c.state(), &c.start, &c.list, i),
            cfd::correction_matrices(&p, &c.state(), &start, &list, i)
        );
    }
    // A wall marker keeps the identity, and two boundary markers have no rate.
    assert_eq!(
        cfd::correction_matrices(&p, &c.state(), &c.start, &c.list, 48),
        Ok((cfd::IDENTITY, Some(cfd::IDENTITY)))
    );
    let (r, solid, wall) = (
        Vec3::new(0.01, 0., 0.),
        [1000., 1., 0., 1.],
        [1000., 1., 0., 0.],
    );
    let grad = p.kernel.gradient(r, p.h);
    let mut speed = 0.;
    let mut rate = |b| cfd::pair_rate(&p, grad, r, 0.01, Vec3::X, Vec3::ZERO, solid, b, &mut speed);
    assert_eq!(rate(wall), [0.; 4]);
    assert_ne!(rate([1000., 1., 0., -1.]), [0.; 4]);
}

#[test]
fn rejects_invalid_input() {
    let rows = replay::rows(include_str!("sph-cfd.csv"));
    let cases = cases(&rows);
    let c = &cases[0];
    let p = c.params.unwrap();
    let s = c.state();
    let n = c.position.len();
    assert_eq!(
        cfd::rhs(&p, &s, &c.start, &c.list, n),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        cfd::rhs(&p, &s, &c.start[..n], &c.list, 0),
        Err(Error::InvalidInput)
    );
    let mut list = c.list.clone();
    list[1] = n as u32;
    assert_eq!(
        cfd::rhs(&p, &s, &c.start, &list, 0),
        Err(Error::InvalidInput)
    );
    let short = State {
        velocity: &c.velocity[1..],
        ..s
    };
    assert_eq!(
        cfd::rhs(&p, &short, &c.start, &c.list, 0),
        Err(Error::InvalidInput)
    );
    let mut bad = p;
    bad.h = 0.;
    assert_eq!(
        cfd::rhs(&bad, &s, &c.start, &c.list, 0),
        Err(Error::InvalidInput)
    );
    // A NaN density in a neighbor gives NotFinite.
    let mut rho = c.rho_pres_mu.clone();
    rho[1][0] = f64::NAN;
    let s = State {
        rho_pres_mu: &rho,
        ..s
    };
    assert_eq!(
        cfd::rhs(&p, &s, &c.start, &c.list, 0),
        Err(Error::NotFinite)
    );
    let mut v = [0.; 25];
    v[0] = 1.;
    v[5..12].copy_from_slice(&[0.024, 2., 8e-3, 8e-6, 1000., 0.5, 30.]);
    assert!(Params::from_values(&v).is_some());
    for (k, x) in [
        (1, 2.),
        (0, 4.),
        (2, 0.5),
        (5, -1.),
        (11, 0.),
        (16, f64::NAN),
    ] {
        let mut w = v;
        w[k] = x;
        assert!(Params::from_values(&w).is_none(), "value {k} = {x}");
    }
    assert!(Params::from_values(&v[..24]).is_none());
}
