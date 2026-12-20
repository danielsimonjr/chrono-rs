//! Projected Jacobi and PSOR with scalar constraints followed by sliding contacts.
#[path = "common/projected.rs"]
mod projected;
use chrono_rs::solver::{ChronoPsor, Constraint, PJacobi, SolveError};

const INV: [f64; 6] = [1., 0.5, 0.25, 0.5, 0.25, 1.];
const FREE: [f64; 6] = [-2., 1., -0.5, 0.5, -1., 0.25];
const SEED: [f64; 4] = [-0.25, 0.5, -0.125, 0.0625];

fn coupled_rows(bias: f64, cohesion: f64) -> [Constraint; 4] {
    let normal = vec![(0, 1.), (3, -1.)];
    let mut rows = [
        Constraint::bilateral(vec![(0, 1.), (4, 1.)], 0.25),
        if cohesion == 0. {
            Constraint::unilateral(normal, bias)
        } else {
            Constraint::bounded(normal, bias, -cohesion, f64::INFINITY)
        },
        Constraint::bilateral(vec![(1, 1.), (4, -1.)], 0.),
        Constraint::bilateral(vec![(2, 1.), (5, -1.)], 0.),
    ];
    for (index, row) in rows.iter_mut().enumerate() {
        row.compliance = [0.125, 0.125, 0.25, 0.0625][index];
        row.lambda = SEED[index];
    }
    rows
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-13, "{actual} vs {expected}");
}

#[test]
fn replays_chrono_joint_contact_and_final_sweep_diagnostics() {
    replay::<false>(include_str!("pjacobi-contact.csv"));
}

#[test]
fn psor_replays_chrono_contact_rows_and_diagnostics() {
    replay::<true>(include_str!("psor-contact.csv"));
}

fn replay<const SEQUENTIAL: bool>(csv: &str) {
    for (solver, row) in projected::cases::<SEQUENTIAL>(csv, 40, 21) {
        let mut constraints = coupled_rows(row[7], row[6]);
        let result = solver
            .solve_contacts(&INV, &FREE, &mut constraints, 1, &[row[5]])
            .unwrap();
        projected::compare(&row, 8, &result, &constraints);
        let lambda = constraints.map(|c| c.lambda);
        // PSOR applies the full impulse. Jacobi applies changes from each seed.
        let [joint, n, u, v] = std::array::from_fn(|i| {
            lambda[i]
                - if solver.warm_start && !SEQUENTIAL {
                    SEED[i]
                } else {
                    0.
                }
        });
        let impulse = [joint + n, u, v, -n, joint - u, -v];
        for i in 0..6 {
            near(result.velocity[i], FREE[i] + INV[i] * impulse[i]);
        }
    }
}

#[test]
fn psor_updates_velocity_between_contacts_only_after_the_full_triple() {
    let tangent = |i| Constraint::bilateral(vec![(i, 1.)], 0.);
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        tangent(0),
        tangent(1),
        Constraint::unilateral(vec![(0, -1.)], 0.),
        tangent(1),
        tangent(2),
    ];
    let solver = ChronoPsor {
        max_iterations: 1,
        ..ChronoPsor::default()
    };
    let result = solver
        .solve_contacts(&[1.; 3], &[-2., 0., 0.], &mut rows, 0, &[1.5, 0.5])
        .unwrap();
    // The first normal and tangent share a coordinate. Both see -2.
    // Applying the triple takes it to +2 before the opposite normal solves.
    assert_eq!(rows.map(|r| r.lambda), [2., 2., 0., 2., 0., 0.]);
    assert_eq!(result.velocity, [0.; 3]);
    assert_eq!((result.max_violation, result.max_delta), (2., 2.));
}

#[test]
fn two_contacts_share_the_free_velocity_and_project_before_smoothing() {
    let tangent = |i| Constraint::bilateral(vec![(i, 1.)], 0.);
    let mut rows = [
        Constraint::bilateral(vec![(1, 1.)], -2.),
        Constraint::unilateral(vec![(0, 1.)], 0.),
        tangent(1),
        tangent(2),
        Constraint::bounded(vec![(0, 1.)], 0., -0.25, f64::INFINITY),
        tangent(1),
        tangent(2),
    ];
    let solver = PJacobi {
        max_iterations: 1,
        omega: 1.,
        sharpness: 0.5,
        ..PJacobi::default()
    };
    let result = solver
        .solve_contacts(&[1., 2., 3.], &[-2., 3., 4.], &mut rows, 1, &[0., 0.5])
        .unwrap();
    // The three contact diagonals average to 2. Each trial is (1,-1.5,-2).
    // Projection gives (1,0,0) and (1.75,-0.6,-0.8), then sharpness halves them.
    for (row, expected) in rows.iter().zip([-0.25, 0.5, 0., 0., 0.875, -0.3, -0.4]) {
        near(row.lambda, expected);
    }
    for (v, expected) in result.velocity.iter().zip([-0.625, 1.9, 2.8]) {
        near(*v, expected);
    }
    assert_eq!(result.max_violation, 2.); // Tangential slip does not count.
    assert_eq!(result.max_delta, 0.875);
}

#[test]
fn separation_can_converge_while_transmitting_a_tensile_impulse() {
    let solver = PJacobi {
        omega: 1.,
        tolerance: 1e-9,
        ..PJacobi::default()
    };
    let mut rows = [
        Constraint::bounded(vec![(0, 1.)], 0., -0.25, f64::INFINITY),
        Constraint::bilateral(vec![(1, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
    ];
    let result = solver
        .solve_contacts(&[1.; 3], &[0.125, -0.25, 0.], &mut rows, 0, &[0.5])
        .unwrap();
    assert_eq!(
        (result.iterations, result.converged, result.max_violation),
        (1, true, 0.)
    );
    near(rows[0].lambda, -0.05);
    near(rows[1].lambda, 0.1);
    near(result.max_delta, 0.1);
    near(result.velocity[0], 0.075);
    near(result.velocity[1], -0.15);
}

#[test]
fn zero_tangent_diagonal_uses_the_contact_average() {
    let mut rows = [
        Constraint::bilateral(vec![(3, 1.)], 0.),
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
    ];
    let solver = PJacobi {
        max_iterations: 1,
        omega: 1.,
        ..PJacobi::default()
    };
    let free = [-1., 0.25, 0., 0.];
    let result = solver
        .solve_contacts(&[1., 0., 2., 1.], &free, &mut rows, 1, &[0.5])
        .unwrap();
    let impulses = rows.each_ref().map(|c| c.lambda);
    assert_eq!(impulses, [0., 1., -0.25, 0.]);
    assert_eq!(result.velocity, [0., 0.25, 0., 0.]);
    let error = solver
        .solve_contacts(&[0., 0., 0., 1.], &free, &mut rows, 1, &[0.5])
        .unwrap_err();
    assert_eq!(error, SolveError::SingularConstraint(1));
    assert_eq!(rows.map(|c| c.lambda), impulses);
}

#[test]
fn malformed_contact_blocks_and_projection_overflow_leave_seeds_unchanged() {
    use SolveError::{InvalidConstraint, InvalidSettings, NumericalOverflow};
    let reject =
        |mut rows: [Constraint; 4], joints: usize, friction: &[f64], free: &[f64], error| {
            let before = rows.each_ref().map(|r| r.lambda);
            let result = PJacobi::default().solve_contacts(&INV, free, &mut rows, joints, friction);
            assert_eq!(result.unwrap_err(), error);
            assert_eq!(rows.map(|r| r.lambda), before);
        };
    let rows = coupled_rows(0., 0.);
    for (joints, mu) in [
        (0, 0.5),
        (2, 0.5),
        (usize::MAX, 0.5),
        (1, -0.5),
        (1, f64::INFINITY),
        (1, f64::NAN),
    ] {
        reject(rows.clone(), joints, &[mu], &FREE, InvalidSettings);
    }
    reject(rows.clone(), 1, &[], &FREE, InvalidSettings);
    reject(rows.clone(), 1, &[0.5, 0.5], &FREE, InvalidSettings);
    for (i, invalid) in [
        (1, Constraint::bilateral(vec![(0, 1.)], 0.)),
        (
            1,
            Constraint::bounded(vec![(0, 1.)], 0., 0.1, f64::INFINITY),
        ),
        (1, Constraint::bounded(vec![(0, 1.)], 0., -0.2, 1.)),
        (2, Constraint::unilateral(vec![(1, 1.)], 0.)),
        (
            3,
            Constraint::bounded(vec![(2, 1.)], 0., f64::NEG_INFINITY, 1.),
        ),
    ] {
        let mut bad = rows.clone();
        bad[i] = invalid;
        reject(bad, 1, &[0.5], &FREE, InvalidConstraint(i));
    }
    let mut extreme = FREE;
    extreme[2] = 1e200;
    reject(rows, 1, &[0.5], &extreme, NumericalOverflow);
}
