//! Replays `multicore-solvers.csv` from `src/tests/rust/multicore-solvers.sh`:
//! one compiled ChSystemMulticoreNSC step builds the Schur problem of a
//! scene in the NORMAL, SLIDING and SPINNING layouts, and every
//! ChSolverMulticore* runs on it for 1, 10 and 100 iterations from zero.

use chrono_rs::collision::system::{ModelShape, Narrowphase, RigidContact, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::{orthogonalize, Body, RigidRigid};
use chrono_rs::multicore_contact::settings::{SolverSettings, SolverType};
use chrono_rs::multicore_contact::solver::{
    Outcome, SchurProblem, MAX_CONTACTS, MAX_ITERATIONS, MAX_ROW_WORK,
};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::{Contact, Mode};
use chrono_rs::physics::contact_material::ContactMaterialNsc;

/// Error bound relative to the largest impulse of a run, declared before
/// any comparison. The dense sums follow Eigen's packet order and the
/// sparse sums the storage order, so the replay is expected bit for bit;
/// the bound leaves room only for the last bits of `sqrt` and division.
const TOL: f64 = 1e-12;

const KINDS: [SolverType; 8] = [
    SolverType::Apgd,
    SolverType::ApgdRef,
    SolverType::Bb,
    SolverType::Spgqp,
    SolverType::Jacobi,
    SolverType::GaussSeidel,
    SolverType::ConjugateGradient,
    SolverType::MinRes,
];

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-solvers.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

struct Case {
    problem: SchurProblem,
    mode: Mode,
    r: Vec<f64>,
    tol_speed: f64,
    runs: Vec<Vec<f64>>,
    history: Vec<Vec<f64>>,
}

fn mode(code: f64) -> Mode {
    [Mode::Normal, Mode::Sliding, Mode::Spinning][code as usize]
}

fn cases() -> Vec<Case> {
    cases_in(&rows(), 3)
}

/// The first `count` problems of a table in the rows of multicore-solvers.csv.
fn cases_in(rows: &[Vec<f64>], count: usize) -> Vec<Case> {
    (0..count)
        .map(|p| {
            let mine = |tag: f64| rows.iter().filter(move |r| r[0] == tag && r[1] == p as f64);
            let head = mine(0.).next().unwrap();
            let m = mode(head[2]);
            let contacts: Vec<[f64; 4]> = mine(1.).map(|r| [r[3], r[4], r[5], r[6]]).collect();
            let triplets = |tag| {
                mine(tag)
                    .map(|r| (r[2] as usize, r[3] as usize, r[4]))
                    .collect::<Vec<_>>()
            };
            let e: Vec<f64> = mine(4.).map(|r| r[3]).collect();
            let r: Vec<f64> = mine(4.).map(|r| r[4]).collect();
            assert_eq!(contacts.len(), head[3] as usize);
            assert_eq!(e.len(), head[5] as usize);
            let problem = SchurProblem::new(
                m,
                &contacts,
                head[4] as usize,
                &triplets(2.),
                &triplets(3.),
                &e,
            )
            .unwrap();
            Case {
                problem,
                mode: m,
                r,
                tol_speed: head[6],
                runs: mine(5.).cloned().collect(),
                history: mine(6.).cloned().collect(),
            }
        })
        .collect()
}

// ChSystemMulticore::Setup sets tol_speed = step * tolerance.
fn settings(tol_speed: f64) -> SolverSettings {
    SolverSettings {
        tol_speed,
        ..SolverSettings::default()
    }
}

fn run(case: &Case, kind: SolverType, limit: usize) -> (Outcome, Vec<f64>) {
    let mut gamma = vec![0.; case.problem.size()];
    let out = case
        .problem
        .solve(
            kind,
            case.mode,
            limit,
            &case.r,
            &mut gamma,
            &settings(case.tol_speed),
        )
        .unwrap();
    (out, gamma)
}

#[test]
fn every_solver_matches_the_compiled_one() {
    let cases = cases();
    let mut worst = 0_f64;
    let mut count = 0;
    for (p, case) in cases.iter().enumerate() {
        for row in &case.runs {
            let kind = KINDS[row[2] as usize];
            let limit = row[3] as usize;
            let (out, gamma) = run(case, kind, limit);
            let expect = &row[7..];
            assert_eq!(gamma.len(), expect.len());
            let scale = expect.iter().fold(1e-30_f64, |m, v| m.max(v.abs()));
            let error = gamma
                .iter()
                .zip(expect)
                .fold(0_f64, |m, (a, b)| m.max((a - b).abs()))
                / scale;
            assert!(
                error <= TOL,
                "problem {p} {kind:?} limit {limit}: relative error {error:e}"
            );
            assert_eq!(
                out.iterations, row[4] as usize,
                "problem {p} {kind:?} limit {limit}"
            );
            let close = |a: f64, b: f64| (a - b).abs() <= TOL * b.abs().max(1e-300) || a == b;
            assert!(
                close(out.residual, row[5]),
                "{p} {kind:?} {limit}: residual {} vs {}",
                out.residual,
                row[5]
            );
            assert!(
                close(out.objective, row[6]),
                "{p} {kind:?} {limit}: objective {} vs {}",
                out.objective,
                row[6]
            );
            if limit == 100 {
                let hist: Vec<_> = case.history.iter().filter(|h| h[2] == row[2]).collect();
                assert_eq!(
                    out.maxd_hist.len(),
                    hist.len(),
                    "{p} {kind:?}: history length"
                );
                for (k, h) in hist.iter().enumerate() {
                    assert!(
                        close(out.maxd_hist[k], h[4]),
                        "{p} {kind:?} iteration {k}: {} vs {}",
                        out.maxd_hist[k],
                        h[4]
                    );
                    assert!(
                        close(out.maxdeltalambda_hist[k], h[5]),
                        "{p} {kind:?} iteration {k}"
                    );
                }
            }
            worst = worst.max(error);
            count += 1;
        }
    }
    assert_eq!(count, 72);
    println!("72 solves, largest relative error {worst:e}");
}

#[test]
fn the_runs_differ_so_the_replay_can_fail() {
    // Each solver moves between 1, 10 and 100 iterations on the sliding problem.
    let case = &cases()[0];
    for kind in KINDS {
        if kind == SolverType::ConjugateGradient {
            continue;
        }
        let (_, one) = run(case, kind, 1);
        let (_, ten) = run(case, kind, 10);
        assert_ne!(one, ten, "{kind:?}");
    }
    // The solvers differ from each other.
    let (_, apgd) = run(case, SolverType::Apgd, 10);
    let (_, bb) = run(case, SolverType::Bb, 10);
    assert_ne!(apgd, bb);
}

#[test]
fn rejected_input_leaves_gamma_unchanged() {
    let case = &cases()[0];
    let n = case.problem.size();
    let mut gamma = vec![0.25; n];
    let s = settings(case.tol_speed);
    let p = &case.problem;
    assert!(p
        .solve(
            SolverType::Apgd,
            Mode::Spinning,
            10,
            &case.r,
            &mut gamma,
            &s
        )
        .is_none());
    assert!(p
        .solve(
            SolverType::Apgd,
            Mode::Sliding,
            MAX_ITERATIONS + 1,
            &case.r,
            &mut gamma,
            &s
        )
        .is_none());
    assert!(p
        .solve(
            SolverType::Apgd,
            Mode::Sliding,
            10,
            &case.r[1..],
            &mut gamma,
            &s
        )
        .is_none());
    let mut bad = case.r.clone();
    bad[0] = f64::NAN;
    assert!(p
        .solve(SolverType::Bb, Mode::Sliding, 10, &bad, &mut gamma, &s)
        .is_none());
    assert!(gamma.iter().all(|&g| g == 0.25));
    assert!(p
        .solve(
            SolverType::Apgd,
            Mode::Sliding,
            MAX_ITERATIONS,
            &case.r,
            &mut gamma,
            &s
        )
        .is_some());
    assert!(p.stage_rhs(Mode::Spinning, &case.r).is_none());
}

#[test]
fn rejected_problems() {
    let e = vec![0.; 3];
    let ok = [[0.5, 0., 0., 0.]];
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[(0, 0, 1.)], &[(0, 0, 1.)], &e).is_some());
    // Wrong E length, negative friction, out-of-range and unsorted entries.
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[], &[], &e[1..]).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &[[-0.5, 0., 0., 0.]], 6, &[], &[], &e).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &[[0.5, 0., 0., -1.]], 6, &[], &[], &e).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[(3, 0, 1.)], &[], &e).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[(0, 6, 1.)], &[], &e).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[(0, 2, 1.), (0, 1, 1.)], &[], &e).is_none());
    assert!(SchurProblem::new(Mode::Sliding, &ok, 6, &[(0, 1, f64::INFINITY)], &[], &e).is_none());
    let many = vec![[0.; 4]; MAX_CONTACTS + 1];
    assert!(SchurProblem::new(
        Mode::Normal,
        &many,
        6,
        &[],
        &[],
        &vec![0.; MAX_CONTACTS + 1]
    )
    .is_none());
    let most = vec![[0.; 4]; MAX_CONTACTS];
    assert!(SchurProblem::new(Mode::Normal, &most, 6, &[], &[], &vec![0.; MAX_CONTACTS]).is_some());
}

#[test]
fn a_frictionless_pair_has_the_analytic_impulse() {
    // One normal row: N = 2 (two unit masses), r = 1. Every projected
    // solver converges to γ = 0.5; with r = −1 the clamp keeps γ = 0.
    let p = SchurProblem::new(
        Mode::Normal,
        &[[0., 0., 0., 0.]],
        2,
        &[(0, 0, 1.), (0, 1, -1.)],
        &[(0, 0, 1.), (1, 0, -1.)],
        &[0.],
    )
    .unwrap();
    for kind in [
        SolverType::Apgd,
        SolverType::ApgdRef,
        SolverType::Bb,
        SolverType::Spgqp,
        SolverType::Jacobi,
        SolverType::GaussSeidel,
    ] {
        for (r, expect) in [(1., 0.5), (-1., 0.)] {
            let mut gamma = [0.];
            p.solve(kind, Mode::Normal, 1000, &[r], &mut gamma, &settings(1e-10))
                .unwrap();
            assert!(
                (gamma[0] - expect).abs() < 1e-6,
                "{kind:?} r={r}: {}",
                gamma[0]
            );
        }
    }
    // MINRES and CG ignore the clamp: the free solution is −0.5.
    for kind in [SolverType::MinRes, SolverType::ConjugateGradient] {
        let mut gamma = [0.];
        p.solve(kind, Mode::Normal, 50, &[-1.], &mut gamma, &settings(1e-10))
            .unwrap();
        assert!((gamma[0] + 0.5).abs() < 1e-9, "{kind:?}: {}", gamma[0]);
    }
}

#[test]
fn the_row_work_limit_is_checked_before_jacobi_runs() {
    // Every normal row touches velocity 0, so N is dense: each row costs n
    // products and a scan of n marks.
    let build = |n: usize| {
        let contacts = vec![[0.; 4]; n];
        let d_t: Vec<_> = (0..n).map(|i| (i, 0, 1.)).collect();
        let m_inv_d: Vec<_> = (0..n).map(|i| (0, i, 1e-3)).collect();
        SchurProblem::new(Mode::Normal, &contacts, 1, &d_t, &m_inv_d, &vec![0.; n]).unwrap()
    };
    let s = settings(0.);
    // 2 * 4096² = 2^25 per pass: 128 passes reach the limit exactly.
    let n = 4096;
    let p = build(n);
    assert_eq!(p.row_work(), Some(2 * (n * n) as u64));
    assert_eq!(MAX_ROW_WORK, 128 * p.row_work().unwrap());
    let r = vec![1.; n];
    for kind in [SolverType::Jacobi, SolverType::GaussSeidel] {
        let mut gamma = vec![0.; n];
        assert!(p
            .solve(kind, Mode::Normal, 129, &r, &mut gamma, &s)
            .is_none());
        assert!(gamma.iter().all(|&g| g == 0.), "{kind:?}");
        assert!(p.solve(kind, Mode::Normal, 1, &r, &mut gamma, &s).is_some());
        assert!(gamma.iter().all(|&g| g > 0.), "{kind:?}");
    }
    // The operator-only solvers have no row work.
    let mut gamma = vec![0.; n];
    assert!(p
        .solve(SolverType::Apgd, Mode::Normal, 129, &r, &mut gamma, &s)
        .is_some());
}

#[test]
fn rows_of_n_are_applied_in_ascending_column_order() {
    // Row 0 of N is [1, 1e16, -1e16, 0...]: from the left 1 + 1e16 rounds
    // to 1e16 and the row times ones is 0, so Jacobi and Gauss-Seidel keep
    // gamma[0] = 1; any other order gives 1 and gamma[0] = 0.8. Three rows
    // take the scan of a dense row, ten the sort of a sparse one.
    for n in [3, 10] {
        let mut d_t: Vec<_> = (0..n).map(|i| (i, i, 1.)).collect();
        d_t[0] = (0, 0, 1.);
        let mut m_inv_d = vec![(0, 0, 1.), (0, 1, 1e16), (0, 2, -1e16)];
        m_inv_d.extend((1..n).map(|i| (i, i, 1.)));
        let p = SchurProblem::new(
            Mode::Normal,
            &vec![[0.; 4]; n],
            n,
            &d_t,
            &m_inv_d,
            &vec![0.; n],
        )
        .unwrap();
        for kind in [SolverType::Jacobi, SolverType::GaussSeidel] {
            let mut gamma = vec![1.; n];
            p.solve(
                kind,
                Mode::Normal,
                1,
                &vec![0.; n],
                &mut gamma,
                &settings(0.),
            )
            .unwrap();
            assert_eq!(gamma[0], 1., "{kind:?} {n}");
        }
    }
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

/// The contacts, bodies and settings of problem `p`, built into rows.
fn rigid_rigid(p: usize) -> (RigidRigid, Vec<Vec<f64>>) {
    let rows = rows();
    let mine = |tag: f64| rows.iter().filter(move |r| r[0] == tag && r[1] == p as f64);
    let head = mine(0.).next().unwrap();
    let frictions: Vec<_> = mine(1.).collect();
    let mut contacts = Vec::new();
    let mut materials = Vec::new();
    for (r, f) in mine(7.).zip(&frictions) {
        contacts.push(RigidContact {
            bodies: (r[3] as usize, r[4] as usize),
            point_a: v3(&r[5..]),
            point_b: v3(&r[8..]),
            normal: v3(&r[11..]),
            depth: r[14],
            effective_radius: r[15],
            ..RigidContact::default()
        });
        materials.push(Contact {
            friction: [f[3], f[4], f[5]],
            cohesion: f[6],
            compliance: [r[16], r[17], r[18], r[19]],
            ..Contact::default()
        });
    }
    let bodies: Vec<_> = mine(8.)
        .map(|r| Body {
            position: v3(&r[3..]),
            rotation: Quat::new(r[6], r[7], r[8], r[9]),
            active: r[10] == 1.,
            inverse_mass: r[11],
            inverse_inertia: [
                [r[12], r[13], r[14]],
                [r[15], r[16], r[17]],
                [r[18], r[19], r[20]],
            ],
        })
        .collect();
    let built = RigidRigid::new(
        mode(head[2]),
        &contacts,
        &materials,
        &bodies,
        head[7],
        head[8],
        head[9],
        true,
    )
    .unwrap();
    (built, mine(8.).cloned().collect())
}

#[test]
fn contact_rows_match_build_d_and_the_mass_terms() {
    let rows = rows();
    for p in 0..3 {
        let mine = |tag: f64| rows.iter().filter(move |r| r[0] == tag && r[1] == p as f64);
        let (built, bodies) = rigid_rigid(p);
        // D^T and M^-1 D: same structure, same bits.
        for (tag, got) in [(2., built.d_t()), (3., built.m_inv_d())] {
            let expect: Vec<_> = mine(tag)
                .map(|r| (r[2] as usize, r[3] as usize, r[4]))
                .collect();
            assert_eq!(got.len(), expect.len(), "problem {p} tag {tag}");
            for (a, b) in got.iter().zip(&expect) {
                assert_eq!((a.0, a.1), (b.0, b.1), "problem {p} tag {tag}");
                assert!(
                    (a.2 - b.2).abs() <= TOL * b.2.abs(),
                    "problem {p} tag {tag} {a:?} {b:?}"
                );
            }
        }
        // M_invk = v + M^-1 hf, R_full = -b - D^T M_invk, E and b.
        let v: Vec<f64> = bodies.iter().flat_map(|r| r[21..27].to_vec()).collect();
        let hf: Vec<f64> = bodies.iter().flat_map(|r| r[27..33].to_vec()).collect();
        let m_invk = built.free_velocity(&v, &hf).unwrap();
        let expect_k: Vec<f64> = bodies.iter().flat_map(|r| r[33..39].to_vec()).collect();
        let r_full = built.rhs(&m_invk).unwrap();
        let close = |a: &[f64], b: &[f64]| {
            a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= TOL * y.abs())
        };
        assert!(close(&m_invk, &expect_k), "problem {p}: M_invk");
        let col = |k: usize| mine(4.).map(|r| r[k]).collect::<Vec<f64>>();
        assert!(close(&r_full, &col(4)), "problem {p}: R_full");
        assert!(close(built.bias(), &col(5)), "problem {p}: b");
        // The rows give the same Schur problem: APGD after 10 iterations.
        let case = &cases()[p];
        let mut a = vec![0.; r_full.len()];
        let mut b = a.clone();
        let s = settings(case.tol_speed);
        built
            .problem()
            .solve(SolverType::Apgd, case.mode, 10, &r_full, &mut a, &s)
            .unwrap();
        case.problem
            .solve(SolverType::Apgd, case.mode, 10, &case.r, &mut b, &s)
            .unwrap();
        assert_eq!(a, b, "problem {p}");
        // ComputeImpulses: the free velocity plus M^-1 D γ.
        let vel = built.velocity(&m_invk, &a).unwrap();
        let mut expect = m_invk.clone();
        let mut sums = vec![0.; m_invk.len()];
        for &(j, k, v) in &built.m_inv_d() {
            sums[j] += v * a[k];
        }
        for (e, s) in expect.iter_mut().zip(&sums) {
            *e += s;
        }
        assert_eq!(vel, expect, "problem {p}: ComputeImpulses");
        assert!(vel != m_invk);
    }
}

#[test]
fn orthogonal_tangents_and_their_fallback() {
    let (v, w) = orthogonalize(Vec3::new(0., 0., 1.));
    assert_eq!((v, w), (Vec3::new(0., 1., 0.), Vec3::new(-1., 0., 0.)));
    // Along Y the cross product with Y vanishes and X is used instead.
    let (v, w) = orthogonalize(Vec3::new(0., 1., 0.));
    assert_eq!((v, w), (Vec3::new(1., 0., 0.), Vec3::new(0., 0., -1.)));
    let u = Vec3::new(0.6, 0., 0.8);
    let (v, w) = orthogonalize(u);
    assert!(u.dot(v).abs() < 1e-15 && u.dot(w).abs() < 1e-15 && v.dot(w).abs() < 1e-15);
}

#[test]
fn rejected_contact_rows() {
    let body = Body {
        position: Vec3::ZERO,
        rotation: Quat::new(1., 0., 0., 0.),
        active: true,
        inverse_mass: 1.,
        inverse_inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    };
    let contact = RigidContact {
        bodies: (0, 1),
        normal: Vec3::new(0., 0., 1.),
        ..RigidContact::default()
    };
    let m = [Contact::default()];
    let build = |c: RigidContact, bodies: &[Body]| {
        RigidRigid::new(Mode::Sliding, &[c], &m, bodies, 1e-3, 0., 0.6, true)
    };
    assert!(build(contact, &[body, body]).is_some());
    assert!(build(
        RigidContact {
            bodies: (0, 2),
            ..contact
        },
        &[body, body]
    )
    .is_none());
    assert!(build(
        RigidContact {
            bodies: (1, 1),
            ..contact
        },
        &[body, body]
    )
    .is_none());
    let tilted = Body {
        rotation: Quat::new(1., 1., 0., 0.),
        ..body
    };
    assert!(build(contact, &[body, tilted]).is_none());
    assert!(RigidRigid::new(
        Mode::Sliding,
        &[contact],
        &[],
        &[body, body],
        1e-3,
        0.,
        0.6,
        true
    )
    .is_none());
    assert!(RigidRigid::new(
        Mode::Sliding,
        &[contact],
        &m,
        &[body, body],
        0.,
        0.,
        0.6,
        true
    )
    .is_none());
}

#[test]
fn bb_falls_back_to_fixed_steps_without_curvature() {
    // N = 0: every step has s·y = 0, so BB takes the fallback steps 0.11
    // (after even iterations) and 0.12 (odd) after the initial 1e-4. A
    // pull of r = -1 against a cohesion of 0.15 moves γ down until the
    // clamp, with a smaller projected residual at every iteration.
    let p = SchurProblem::new(Mode::Normal, &[[0., 0., 0., 0.15]], 1, &[], &[], &[0.]).unwrap();
    for (limit, expect) in [(1, -1e-4), (2, -1e-4 - 0.11), (3, -0.15)] {
        let mut gamma = [0.];
        let out = p
            .solve(
                SolverType::Bb,
                Mode::Normal,
                limit,
                &[-1.],
                &mut gamma,
                &settings(0.),
            )
            .unwrap();
        // The run of 400 meets the tolerance first, past the restart.
        if limit < 400 {
            assert_eq!(out.performed, limit);
        } else {
            assert!(
                out.performed > 150 && out.performed < limit,
                "{}",
                out.performed
            );
        }
        assert!((gamma[0] - expect).abs() < 1e-15, "{limit}: {}", gamma[0]);
    }
}

#[test]
fn bb_takes_its_second_fallback_after_odd_iterations() {
    // As above with a cohesion of 1, which the three steps do not reach:
    // the third step uses the odd fallback 0.12.
    let p = SchurProblem::new(Mode::Normal, &[[0., 0., 0., 1.]], 1, &[], &[], &[0.]).unwrap();
    let mut gamma = [0.];
    let out = p
        .solve(
            SolverType::Bb,
            Mode::Normal,
            3,
            &[-1.],
            &mut gamma,
            &settings(0.),
        )
        .unwrap();
    assert_eq!(out.performed, 3);
    assert!(
        (gamma[0] - (-1e-4 - 0.11 - 0.12)).abs() < 1e-14,
        "{}",
        gamma[0]
    );
}

// One normal row with N = 1 and r = 1: the solution is γ = 1.
fn unit_row() -> SchurProblem {
    SchurProblem::new(
        Mode::Normal,
        &[[0.; 4]],
        1,
        &[(0, 0, 1.)],
        &[(0, 0, 1.)],
        &[0.],
    )
    .unwrap()
}

#[test]
fn apgdref_line_search_rejects_an_exact_step() {
    // From γ = 0 with L = 1 the trial γ = 1 makes obj1 = obj2 = -0.5. The
    // strict test of APGD keeps it; the non-strict test of APGDREF doubles
    // L and takes γ = 0.5.
    let p = unit_row();
    for (kind, expect) in [(SolverType::Apgd, 1.), (SolverType::ApgdRef, 0.5)] {
        let mut gamma = [0.];
        p.solve(kind, Mode::Normal, 1, &[1.], &mut gamma, &settings(0.))
            .unwrap();
        assert_eq!(gamma, [expect], "{kind:?}");
    }
}

#[test]
fn apgdref_returns_ones_without_iterations() {
    // gamma_hat starts at ones and no iteration replaces it, as the compiled
    // solver does with a limit of 0 on every problem of the table. The
    // others keep the start.
    let p = unit_row();
    for (kind, expect) in [
        (SolverType::ApgdRef, 1.),
        (SolverType::Apgd, 0.3),
        (SolverType::Bb, 0.3),
        (SolverType::Spgqp, 0.3),
    ] {
        let mut gamma = [0.3];
        let out = p
            .solve(kind, Mode::Normal, 0, &[1.], &mut gamma, &settings(0.))
            .unwrap();
        assert_eq!((gamma, out.residual), ([expect], 10e30), "{kind:?}");
    }
}

#[test]
fn test_objective_exits_on_the_objective() {
    // N = 2, r = 1: the first iterate of each solver has a negative
    // objective, so a tolerance of 0 ends the solve at iteration 0. APGDREF
    // and SPGQP test the residual only, as compiled. MINRES and CG ignore
    // the objective setting too.
    let p = SchurProblem::new(
        Mode::Normal,
        &[[0.; 4]],
        2,
        &[(0, 0, 1.), (0, 1, -1.)],
        &[(0, 0, 1.), (1, 0, -1.)],
        &[0.],
    )
    .unwrap();
    let s = SolverSettings {
        test_objective: true,
        tolerance_objective: 0.,
        ..settings(0.)
    };
    for kind in &KINDS[..6] {
        let kind = *kind;
        let mut gamma = [0.];
        let out = p
            .solve(kind, Mode::Normal, 5, &[1.], &mut gamma, &s)
            .unwrap();
        let objective_test = matches!(
            kind,
            SolverType::Apgd | SolverType::Bb | SolverType::Jacobi | SolverType::GaussSeidel
        );
        if objective_test {
            assert!(out.objective <= 0., "{kind:?}");
            assert_eq!((out.iterations, out.performed), (0, 1), "{kind:?}");
        } else {
            assert_eq!(out.performed, 5, "{kind:?}");
        }
    }
}

#[test]
fn minres_verifies_the_solution_before_reporting_convergence() {
    for a in [1., 1e200, 1e-200, 2., 107., 0.] {
        let p = SchurProblem::new(
            Mode::Normal,
            &[[0.; 4]],
            1,
            &[(0, 0, 1.)],
            &[(0, 0, a)],
            &[0.],
        )
        .unwrap();
        let mut gamma = [0.];
        // An exact solution terminates even with a zero tolerance.
        let tol = if a == 2. || a == 107. { 0. } else { TOL };
        let out = p
            .solve(
                SolverType::MinRes,
                Mode::Normal,
                5,
                &[1.],
                &mut gamma,
                &settings(tol),
            )
            .unwrap();
        let actual = (1. - a * gamma[0]).abs();
        assert!(gamma[0].is_finite());
        assert!((out.residual - actual).abs() <= TOL);
        assert_eq!(out.maxd_hist, [out.residual]);
        assert_eq!(out.performed, 1);
        if a == 0. {
            assert_eq!((out.iterations, gamma, actual), (5, [0.], 1.));
        } else if a == 107. {
            // The rotation reports zero, but the direct residual is nonzero.
            assert_eq!((out.iterations, out.residual), (5, actual));
            assert!(actual > 0.);
        } else {
            assert_eq!(out.iterations, 0);
            assert!(actual <= tol);
        }
    }
}

#[test]
fn minres_stabilization_retains_finite_multipliers_on_breakdown() {
    // Two identical rows. Opposing targets lie entirely in the nullspace.
    let p = SchurProblem::with_bilaterals(
        Mode::Normal,
        &[],
        2,
        1,
        &[(0, 0, 1.), (1, 0, 1.)],
        &[(0, 0, 1.), (0, 1, 1.)],
        &[0., 0.],
    )
    .unwrap();
    for initial in [0., 2.] {
        let mut gamma = [initial, -initial];
        let out = p
            .stabilize(5, &[1., -1.], &mut gamma, &settings(TOL))
            .unwrap();
        assert_eq!(gamma, [initial, -initial]);
        assert_eq!((out.iterations, out.performed, out.residual), (5, 1, 1.));
        assert_eq!(out.maxd_hist, [1.]);
        let solved = p
            .stabilize(5, &[1., 1.], &mut gamma, &settings(TOL))
            .unwrap();
        assert!(solved.residual < TOL);
        assert!((gamma[0] + gamma[1] - 1.).abs() < TOL);
    }
}

#[test]
fn a_contact_without_mass_is_rejected() {
    // Both bodies inactive: M^-1 D is zero, the diagonal of N is zero and
    // ComputeInverseDiagonal divides by it. Jacobi and Gauss-Seidel return
    // None and keep the impulses.
    let p = SchurProblem::new(
        Mode::Normal,
        &[[0.; 4]],
        1,
        &[(0, 0, 1.)],
        &[(0, 0, 0.)],
        &[0.],
    )
    .unwrap();
    for kind in [SolverType::Jacobi, SolverType::GaussSeidel] {
        let mut gamma = [0.25];
        assert!(p
            .solve(kind, Mode::Normal, 3, &[1.], &mut gamma, &settings(0.))
            .is_none());
        assert_eq!(gamma, [0.25], "{kind:?}");
    }
}

#[test]
fn orthogonalize_switches_axis_below_the_threshold() {
    // |U × Y| = 5e-5 is below 1e-4: the X axis is used.
    let (_, w) = orthogonalize(Vec3::new(5e-5, 1., 0.));
    assert_eq!(w, Vec3::new(0., 0., -1.));
    // |U × Y| = 2e-4 keeps Y.
    let (_, w) = orthogonalize(Vec3::new(2e-4, 1., 0.));
    assert_eq!(w, Vec3::new(0., 0., 1.));
}

#[test]
fn contact_forces_match_calculate_contact_forces() {
    let rows = rows();
    for p in 0..3 {
        let mine = |tag: f64| rows.iter().filter(move |r| r[0] == tag && r[1] == p as f64);
        let (built, _) = rigid_rigid(p);
        let head = mine(0.).next().unwrap();
        // The impulses of APGD after 100 iterations.
        let gamma = &mine(5.).find(|r| r[2] == 0. && r[3] == 100.).unwrap()[7..];
        let forces = built.contact_forces(gamma, head[7]).unwrap();
        let expect: Vec<f64> = mine(9.).flat_map(|r| r[3..9].to_vec()).collect();
        assert_eq!(forces.len(), expect.len());
        for (a, b) in forces.iter().zip(&expect) {
            assert!((a - b).abs() <= TOL * b.abs(), "problem {p}: {a} vs {b}");
        }
        // Newton's third law on the linear part: the bodies' sum is zero.
        let total: f64 = forces.chunks(6).map(|f| f[2]).sum();
        assert!(total.abs() < 1e-9 * expect.iter().fold(1_f64, |m, v| m.max(v.abs())));
        assert!(built.contact_forces(gamma, 0.).is_none());
        assert!(built.contact_forces(&gamma[1..], head[7]).is_none());
    }
}

#[test]
fn stages_below_the_layout_match_the_compiled_runs() {
    // SetR, the sub-block products of ChSchurProduct and the clearing of the
    // rows above the stage, from a start of 0.01 in every row.
    let rows = rows();
    let cases = cases();
    let mut count = 0;
    for row in rows.iter().filter(|r| r[0] == 10.) {
        let case = &cases[row[1] as usize];
        let kind = KINDS[row[2] as usize];
        let stage = mode(row[3]);
        let r = case.problem.stage_rhs(stage, &case.r).unwrap();
        let mut gamma = vec![0.01; case.problem.size()];
        let out = case
            .problem
            .solve(kind, stage, 10, &r, &mut gamma, &settings(case.tol_speed))
            .unwrap();
        let expect = &row[7..];
        let scale = expect.iter().fold(1e-30_f64, |m, v| m.max(v.abs()));
        for (a, b) in gamma.iter().zip(expect) {
            assert!(
                (a - b).abs() <= TOL * scale,
                "{:?} {kind:?} at {stage:?}: {a} vs {b}",
                case.mode
            );
        }
        assert_eq!(out.iterations, row[4] as usize, "{kind:?} at {stage:?}");
        let close = |a: f64, b: f64| a == b || (a - b).abs() <= TOL * b.abs();
        assert!(
            close(out.residual, row[5]) && close(out.objective, row[6]),
            "{kind:?} at {stage:?}"
        );
        count += 1;
    }
    assert_eq!(count, 24);
}

#[test]
fn stateful_settings_on_a_fresh_solver() {
    // A solve without kept state (SchurProblem::solve): the cached step
    // length is the initial 1 of the measures, the power iteration starts
    // from ones, and the stored N changes only the product order. UpdateR
    // needs R_full and M_invk, so APGD with update_rhs is refused; the
    // other solvers never read the flag.
    let case = &cases()[0];
    let solve = |kind: SolverType, s: &SolverSettings| {
        let mut gamma = vec![0.; case.problem.size()];
        case.problem
            .solve(kind, case.mode, 5, &case.r, &mut gamma, s)
            .map(|out| (out, gamma))
    };
    let plain = settings(0.);
    for kind in KINDS {
        let base = solve(kind, &plain).unwrap();
        for s in [
            SolverSettings {
                cache_step_length: true,
                ..plain
            },
            SolverSettings {
                use_power_iteration: true,
                ..plain
            },
            SolverSettings {
                compute_n: true,
                ..plain
            },
        ] {
            let (_, gamma) = solve(kind, &s).unwrap();
            assert!(gamma.iter().all(|g| g.is_finite()), "{kind:?}");
        }
        let cached = solve(
            kind,
            &SolverSettings {
                cache_step_length: true,
                ..plain
            },
        );
        if kind == SolverType::Apgd {
            // L starts at 1 either way.
            assert_eq!(cached, Some(base.clone()));
        }
        let update = SolverSettings {
            update_rhs: true,
            ..plain
        };
        if kind == SolverType::Apgd {
            assert!(solve(kind, &update).is_none());
        } else {
            assert_eq!(solve(kind, &update), Some(base), "{kind:?}");
        }
    }
}

/// The rows of multicore-cg-restart.csv: the header and one result per run.
fn cg_rows() -> Vec<Vec<f64>> {
    include_str!("multicore-cg-restart.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The scene of src/tests/rust/multicore-cg-restart.sh: a lattice of 100
/// touching spheres of alternating mass (1 and 10^4 kg) on a fixed floor
/// under tilted gravity, solved by ChSolverMulticoreCG in the SLIDING
/// layout for `limit` iterations from zero (the solve of the generator,
/// with `compiled_quirks` for the solver of ChangeSolverType and no update
/// of the right-hand side).
fn cg_scene(limit: u32, compute_n: bool) -> SystemNsc {
    let material = |mu: f32| {
        let mut m = ContactMaterialNsc::default();
        m.friction.set_friction(mu);
        m
    };
    let mut sys = SystemNsc::with_quirks(true);
    assert!(sys.set_gravity(Vec3::new(2.5, 0.4, -9.81)));
    sys.set_solver_settings(SolverSettings {
        solver_mode: Mode::Sliding,
        max_iteration_normal: 0,
        max_iteration_sliding: limit,
        max_iteration_spinning: 0,
        max_iteration_bilateral: 0,
        compute_n,
        ..SolverSettings::default()
    });
    sys.change_solver_type(SolverType::ConjugateGradient);
    let c = sys.collision_mut();
    c.set_envelope(0.005).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    let mut ground = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    ground.set_fixed(true);
    let floor = ShapeInstance {
        shape: ModelShape::Box {
            half: Vec3::new(2., 2., 0.1),
        },
        position: Vec3::new(0., 0., -0.1),
        rotation: Quat::IDENTITY,
    };
    sys.add_body(ground, &[(floor, material(0.6))]).unwrap();
    let r = 0.1;
    for k in 0..4 {
        for j in 0..5 {
            for i in 0..5 {
                let mass = if (i + j + k) % 2 == 1 { 1e4 } else { 1. };
                let position = Vec3::new(0.2 * i as f64, 0.2 * j as f64, 0.0995 + 0.199 * k as f64);
                let inertia = Vec3::new(1., 1., 1.) * (0.4 * mass * r * r);
                let mut b =
                    RigidBody::new(mass, inertia, Vec3::ZERO, position, Quat::IDENTITY).unwrap();
                assert!(b.set_velocity(Vec3::new(0., 0., -0.1 * k as f64)));
                assert!(b.set_angular_velocity_parent(Vec3::ZERO));
                let ball = ShapeInstance {
                    shape: ModelShape::Sphere { radius: r },
                    position: Vec3::ZERO,
                    rotation: Quat::IDENTITY,
                };
                sys.add_body(b, &[(ball, material(0.4))]).unwrap();
            }
        }
    }
    sys
}

#[test]
fn cg_restarts_every_100_iterations() {
    // ChSolverMulticoreCG for 100, 101, 150 and 400 iterations on the
    // problem of a SystemNsc step (multicore-cg-restart.csv): past 100
    // iterations the restart recomputes the residual and resets the search
    // direction.
    let rows = cg_rows();
    assert_eq!(rows.len(), 5);
    let head = &rows[0];
    let step = head[7];
    let mut worst: f64 = 0.;
    for row in &rows[1..] {
        assert_eq!(row[..3], [5., 0., 6.]);
        let limit = row[3] as u32;
        let mut sys = cg_scene(limit, false);
        let report = sys.step(step).unwrap();
        // The problem the step built is the compiled one.
        assert_eq!(report.contacts as f64, head[3]);
        let problem = sys.last_rows().unwrap().problem();
        assert_eq!(problem.size() as f64, head[5]);
        assert_eq!(problem.size() % 3, 0);
        assert_eq!(6. * sys.bodies().len() as f64, head[4]);
        assert_eq!(sys.solver_settings().tol_speed, head[6]);
        let gamma = sys.impulses();
        let expect = &row[7..];
        assert_eq!(gamma.len(), expect.len());
        let scale = expect.iter().fold(1e-30_f64, |m, v| m.max(v.abs()));
        for (a, b) in gamma.iter().zip(expect) {
            let e = (a - b).abs() / scale;
            worst = worst.max(e);
            assert!(e <= TOL, "CG {limit}: {a} vs {b}");
        }
        assert_eq!(report.residual, row[5], "CG {limit}");
        // The run of 400 meets the tolerance first, past the restart.
        if limit < 400 {
            assert_eq!(report.iterations, limit as usize);
        } else {
            assert!(
                report.iterations > 150 && report.iterations < 400,
                "{}",
                report.iterations
            );
        }
    }
    // Every run differs from the next, so the replay can fail.
    for pair in rows[1..].windows(2) {
        assert_ne!(pair[0][7..], pair[1][7..]);
    }
    eprintln!("multicore CG restart: 4 runs to 400 iterations, largest error {worst:e}");
}

#[test]
fn a_separating_contact_needs_no_impulse() {
    // r < 0 everywhere: the projected solvers stay at γ = 0 and finite,
    // including the APGDREF search that doubles L to overflow and the
    // 0/0 step length of SPGQP, which the best-residual candidate absorbs.
    let p = SchurProblem::new(
        Mode::Normal,
        &[[0.; 4]],
        2,
        &[(0, 0, 1.), (0, 1, -1.)],
        &[(0, 0, 1.), (1, 0, -1.)],
        &[0.],
    )
    .unwrap();
    for kind in [
        SolverType::Apgd,
        SolverType::ApgdRef,
        SolverType::Bb,
        SolverType::Spgqp,
        SolverType::Jacobi,
        SolverType::GaussSeidel,
    ] {
        let mut gamma = [0.];
        p.solve(kind, Mode::Normal, 20, &[-1.], &mut gamma, &settings(0.))
            .unwrap();
        assert_eq!(gamma, [0.], "{kind:?}");
    }
    // MINRES returns at once on a zero right-hand side.
    let mut gamma = [0.];
    let out = p
        .solve(
            SolverType::MinRes,
            Mode::Normal,
            20,
            &[0.],
            &mut gamma,
            &settings(0.),
        )
        .unwrap();
    assert_eq!((out.performed, gamma), (0, [0.]));
}

#[test]
fn a_stored_n_solve_has_the_row_work_bound() {
    // compute_N forms each row of N when it is applied, so a solve at the
    // stage of solver_mode takes the bound of Jacobi and Gauss-Seidel: on
    // the problem of the CG scene a step of one iteration more than the
    // bound is refused with the system unchanged.
    let step = cg_rows()[0][7];
    let mut probe = cg_scene(1, false);
    probe.step(step).unwrap();
    let work = probe.last_rows().unwrap().problem().row_work().unwrap();
    let most = (MAX_ROW_WORK / work) as u32;
    assert!(most < 10_000, "{most}");
    let mut sys = cg_scene(most + 1, true);
    sys.change_solver_type(SolverType::Apgd);
    let before: Vec<_> = sys.bodies().to_vec();
    assert!(sys.step(step).is_none());
    assert_eq!(sys.bodies(), before);
    assert!(sys.impulses().is_empty());
    let mut sys = cg_scene(1, true);
    sys.change_solver_type(SolverType::Apgd);
    assert_eq!(sys.step(step).unwrap().iterations, 1);
}
