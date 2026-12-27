//! `ChModalAnalysis`, `ChModalAnalysisUndamped` and `ChModalAnalysisDamped` as [ModalAnalysis]: the frequency spans
//! (GetNumRequestedModes, GetFrequencySpans, SetClipPositionCoords), LoadMatrices of a rigid system, and the Solve of
//! the spans, replayed on the 17 undamped requests of modal-krylov.csv with the declared tolerances of
//! [modal_support::replay_undamped], and on the 16 damped request sets of modal-damped.csv against the eigensolver.
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    modal_eigen::{
        KrylovSchurSolver, ModalAnalysis, ModalInput, ModalMatrices, ModeRequest, SparseMatrix,
        MAX_FREQUENCY_SPANS,
    },
    physics::{Body, System},
};

#[path = "common/modal.rs"]
mod modal_support;

#[test]
fn spans_count_their_modes() {
    let one = ModalAnalysis::new(6, 2.5, true).unwrap();
    assert_eq!(one.num_requested_modes(), 6);
    assert_eq!(
        one.frequency_spans(),
        &[ModeRequest {
            count: 6,
            frequency: 2.5
        }]
    );
    assert!(one.clip_position_coords() && one.scale_cq());
    let spans = vec![
        ModeRequest {
            count: 3,
            frequency: 0.,
        },
        ModeRequest {
            count: 4,
            frequency: 10.,
        },
    ];
    let mut many = ModalAnalysis::with_spans(spans.clone(), false).unwrap();
    assert_eq!(
        (many.num_requested_modes(), many.frequency_spans()),
        (7, &spans[..])
    );
    many.set_clip_position_coords(false);
    assert!(!many.clip_position_coords() && !many.scale_cq());
    // No span, too many spans, a frequency that is not finite.
    assert!(ModalAnalysis::with_spans(Vec::new(), true).is_none());
    assert!(ModalAnalysis::with_spans(vec![spans[0]; MAX_FREQUENCY_SPANS + 1], true).is_none());
    assert!(ModalAnalysis::new(1, f64::NAN, true).is_none());
}

#[test]
fn undamped_solve_of_the_spans_matches_chrono() {
    let (value, vector) = modal_support::replay_undamped(
        include_str!("modal-krylov.csv"),
        17,
        &|tolerance, m, k, cq, requests, scale, positions_only| {
            let mut analysis = ModalAnalysis::with_spans(requests.to_vec(), scale).unwrap();
            analysis.set_clip_position_coords(positions_only);
            let n = m.rows();
            let matrices = ModalMatrices {
                k: k.clone(),
                r: SparseMatrix::from_triplets(n, n, []).unwrap(),
                m: m.clone(),
                cq: cq.clone(),
            };
            analysis.solve_undamped(
                &KrylovSchurSolver {
                    tolerance,
                    max_iterations: 500,
                },
                &matrices,
            )
        },
    );
    eprintln!("worst eigenvalue difference {value:.3e} of its bound, worst subspace difference {vector:.3e} of its bound");
}

#[test]
fn load_matrices_of_a_rigid_system() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(2., Vec3::ZERO).unwrap());
    world.add_body(Body::new(3., Vec3::X).unwrap());
    let matrices = ModalAnalysis::load_matrices(&world).unwrap();
    let mass = world.mass_matrix().unwrap();
    assert_eq!(
        (matrices.m.rows(), matrices.m.cols()),
        (mass.rows, mass.cols)
    );
    for &(r, c, v) in &mass.entries {
        assert_eq!(matrices.m.get(r, c), v);
    }
    // The KRM stiffness and damping of rigid bodies are zero; no constraint.
    assert_eq!(
        (matrices.k.rows(), matrices.r.rows(), matrices.cq.rows()),
        (12, 12, 0)
    );
    assert!(
        (0..12).all(|i| (0..12).all(|j| matrices.k.get(i, j) == 0. && matrices.r.get(i, j) == 0.))
    );
    // ChModalAnalysisUndamped::Solve(assembly): LoadMatrices, then the spans. Free rigid bodies have only modes of
    // zero frequency.
    let mut analysis = ModalAnalysis::new(2, 1., true).unwrap();
    let modes = analysis
        .solve_undamped(&KrylovSchurSolver::default(), &matrices)
        .unwrap();
    assert_eq!(modes.eigenvalues.len(), 2);
    assert!(
        modes
            .eigenvalues
            .iter()
            .all(|l| l.re.abs() < 1e-9 && l.im.abs() < 1e-9),
        "{:?}",
        modes.eigenvalues
    );
}

/// The damped Solve of the spans is the Krylov-Schur quadratic eigensolver of the request set, which
/// modal_damped.rs replays against Chrono: the same eigenvalues and vectors on the 16 rows of modal-damped.csv.
#[test]
fn damped_solve_of_the_spans_is_the_quadratic_eigensolver() {
    use modal_support::Row;
    for line in include_str!("modal-damped.csv").lines() {
        let mut row = Row::new(line);
        let _id = row.count();
        let _system = row.count();
        let scale = row.next() != 0.;
        let positions_only = row.next() != 0.;
        let tolerance = row.next();
        let requests = row.requests();
        let (n, c) = (row.count(), row.count());
        let matrices = ModalMatrices {
            m: row.sparse(n, n),
            r: row.sparse(n, n),
            k: row.sparse(n, n),
            cq: row.sparse(c, n),
        };
        let solver = KrylovSchurSolver {
            tolerance,
            max_iterations: 500,
        };
        let mut analysis = ModalAnalysis::with_spans(requests.clone(), scale).unwrap();
        analysis.set_clip_position_coords(positions_only);
        let direct = solver.solve_quadratic(
            &matrices.m,
            &matrices.r,
            &matrices.k,
            &matrices.cq,
            &requests,
            scale,
            positions_only,
        );
        let through = analysis.solve_damped(&solver, &matrices);
        assert_eq!(format!("{direct:?}"), format!("{through:?}"));
    }
}

/// The chain of modal-analysis-verbose.sh, for its case `id`.
fn chain(id: usize) -> ModalMatrices {
    let n = 6;
    let mut k = Vec::new();
    for i in 0..n {
        let stiffness = 100. * (1. + i as f64 / 8.);
        if i > 0 {
            k.extend([
                (i - 1, i - 1, stiffness),
                (i, i - 1, -stiffness),
                (i - 1, i, -stiffness),
            ]);
        }
        if i > 0 || id != 1 {
            k.push((i, i, stiffness));
        }
    }
    let new = |rows, entries: Vec<_>| SparseMatrix::from_triplets(rows, n, entries).unwrap();
    ModalMatrices {
        r: new(n, k.iter().map(|&(i, j, v)| (i, j, 0.004 * v)).collect()),
        k: new(n, k),
        m: new(n, (0..n).map(|i| (i, i, 1. + i as f64 / 4.)).collect()),
        cq: if id == 1 {
            new(1, vec![(0, 1, 1.), (0, 4, -1.)])
        } else {
            new(0, Vec::new())
        },
    }
}

/// A clock that goes on by 1, 2, 3, ... ms from one reading to the next.
fn ticks() -> u64 {
    use std::cell::Cell;
    thread_local!(static N: Cell<u64> = const { Cell::new(0) });
    let n = N.get() + 1;
    N.set(n);
    n * (n + 1) / 2 * 1_000_000
}

/// The text that the compiled analyses print, character for character, and their timers.
#[test]
fn verbose_text_and_timers_match_chrono() {
    let file = include_str!("modal-analysis-verbose.txt");
    let cases: Vec<_> = file.split("case: ").skip(1).collect();
    assert_eq!(cases.len(), 5);
    let solver = KrylovSchurSolver::default();
    let span = |count, frequency| ModeRequest { count, frequency };
    for (id, case) in cases.iter().enumerate() {
        let (head, text) = case.split_once('\n').unwrap();
        // The flag of a C++ eigensolver, off before and after the solve but for case 3, has no counterpart: the
        // analysis decides.
        let guard = ["010", "010", "010", "111", "000"][id];
        assert_eq!(head, format!("{id} 011 {guard}"));
        let spans = if id == 2 {
            vec![span(3, 1.)]
        } else {
            vec![span(2, 0.5), span(2, 3.)]
        };
        let mut analysis = ModalAnalysis::with_spans(spans, true).unwrap();
        assert!(!analysis.verbose());
        analysis.set_verbose(guard.as_bytes()[1] == b'1');
        analysis.set_clock(Some(ticks));
        let matrices = chain(id);
        let start = ticks();
        let modes = if id == 2 {
            analysis.solve_damped(&solver, &matrices)
        } else {
            analysis.solve_undamped(&solver, &matrices)
        };
        assert_eq!(
            modes.unwrap().eigenvalues.len(),
            if id == 2 { 3 } else { 4 }
        );
        assert_eq!(analysis.report(), text, "case {id}");
        // Three readings: the matrices were given, and each interval is 1 ms longer than the one before.
        assert!(ticks() > start);
        let (assembly, solve, post) = (
            analysis.time_matrix_assembly(),
            analysis.time_eigen_solver(),
            analysis.time_solution_post_processing(),
        );
        assert_eq!(assembly, 0.);
        assert!(solve > 0. && (post - solve - 1e-3).abs() < 1e-15);
        // Quiet again: no text, and the times add up.
        analysis.set_verbose(false);
        analysis.solve_undamped(&solver, &matrices).unwrap();
        assert_eq!(analysis.report(), "");
        assert!(analysis.time_eigen_solver() > 2. * solve);
    }
    // Without a clock the timers stay at zero.
    let mut analysis = ModalAnalysis::new(2, 0.5, true).unwrap();
    analysis.solve_undamped(&solver, &chain(0)).unwrap();
    assert_eq!(analysis.time_eigen_solver(), 0.);
}

/// `Solve(assembly)` with each timer, and the same solve stopped at each reading of its clock.
#[test]
fn a_system_is_solved_with_its_timers() {
    let mut world = System::new(Vec3::ZERO);
    let a = world.add_body(Body::new(2., Vec3::ZERO).unwrap());
    let b = world.add_body(Body::new(3., Vec3::X).unwrap());
    world.joints.push(Joint::Distance {
        a,
        b,
        length: 1.,
        mode: Mode::Rod,
    });
    let mut analysis = ModalAnalysis::new(3, 0.5, true).unwrap();
    let solver = KrylovSchurSolver::default();
    analysis.set_clock(Some(ticks));
    let modes = analysis.solve_system(&world, &solver, false).unwrap();
    assert_eq!(
        (modes.frequencies.len(), modes.modes.eigenvalues.len()),
        (3, 3)
    );
    assert!(modes.frequencies.iter().all(|f| f.abs() < 1e-4));
    let (assembly, solve, post) = (
        analysis.time_matrix_assembly(),
        analysis.time_eigen_solver(),
        analysis.time_solution_post_processing(),
    );
    assert!(assembly > 0. && (solve - assembly - 1e-3).abs() < 1e-15);
    assert!((post - solve - 1e-3).abs() < 1e-15);

    let input = ModalInput::System(Box::new(world.clone()));
    let analysis = ModalAnalysis::new(3, 0.5, true).unwrap();
    let mut step = analysis.clone().timed_solve(input, solver, false);
    for now in [1_000, 3_000, 7_000] {
        assert!(step.resume(now).is_none());
    }
    let ((done, input), end) = step.resume(15_000).unwrap();
    assert_eq!(
        format!("{:?}", end.unwrap().unwrap().modes),
        format!("{:?}", modes.modes)
    );
    let times = [
        done.time_matrix_assembly(),
        done.time_eigen_solver(),
        done.time_solution_post_processing(),
    ];
    assert_eq!(times, [2e-6, 4e-6, 8e-6]);
    assert!(matches!(&input, ModalInput::System(w) if w.bodies().len() == 2));
    assert!(step.resume(16_000).is_none());
    // Cancelled at its second reading, it gives the input back.
    let mut step = analysis.timed_solve(input, solver, false);
    assert!(step.resume(0).is_none());
    let (_, input) = step.cancel().unwrap();
    assert!(matches!(input, ModalInput::System(w) if w.bodies().len() == 2));
}
