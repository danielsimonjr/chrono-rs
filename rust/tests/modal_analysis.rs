//! `ChModalAnalysis`, `ChModalAnalysisUndamped` and `ChModalAnalysisDamped` as [ModalAnalysis]: the frequency spans
//! (GetNumRequestedModes, GetFrequencySpans, SetClipPositionCoords), LoadMatrices of a rigid system, and the Solve of
//! the spans, replayed on the 17 undamped requests of modal-krylov.csv with the declared tolerances of
//! [modal_support::replay_undamped], and on the 16 damped request sets of modal-damped.csv against the eigensolver.
use chrono_rs::{
    math::Vec3,
    modal_eigen::{
        KrylovSchurSolver, ModalAnalysis, ModalMatrices, ModeRequest, SparseMatrix,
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
    let analysis = ModalAnalysis::new(2, 1., true).unwrap();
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
