//! Projected Jacobi and PSOR with sliding, rolling and spinning resistance.
#[path = "common/projected.rs"]
mod projected;
use chrono_rs::solver::{ChronoPsor, Constraint, PJacobi, SolveError};

const INV: [f64; 12] = [
    1., 0.5, 0.25, 0.25, 1., 0.5, 0.5, 0.25, 1., 0.125, 0.25, 0.125,
];
const FREE: [f64; 12] = [-2., 1., -0.5, -3., 2., -1., 0.5, -1., 0.25, 1., -1., 0.5];
const SEED: [f64; 6] = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125];

fn contact() -> [Constraint; 6] {
    std::array::from_fn(|i| {
        let jacobian = vec![(i, 1.), (i + 6, -1.)];
        let mut row = if i == 0 {
            Constraint::unilateral(jacobian, 0.)
        } else {
            Constraint::bilateral(jacobian, 0.)
        };
        row.compliance = [0.125, 0.25, 0.0625, 0.125, 0.25, 0.375][i];
        row.lambda = SEED[i];
        row
    })
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-13, "{actual} vs {expected}");
}

#[test]
fn replays_chrono_rolling_spinning_and_combined_contacts() {
    replay::<false>(include_str!("pjacobi-resistance.csv"));
}

#[test]
fn psor_replays_chrono_resistance_rows_and_diagnostics() {
    replay::<true>(include_str!("psor-resistance.csv"));
}

fn replay<const SEQUENTIAL: bool>(csv: &str) {
    for (solver, row) in projected::cases::<SEQUENTIAL>(csv, 30, 29) {
        let mut constraints = contact();
        let friction = [[row[5], row[6], row[7]]];
        let result = solver
            .solve_resistance(&INV, &FREE, &mut constraints, 0, &friction)
            .unwrap();
        projected::compare(&row, 8, &result, &constraints);
        let lambda = constraints.map(|c| c.lambda);
        let applied = |i: usize| (result.velocity[i] - FREE[i]) / INV[i];
        for i in 0..6 {
            near(applied(i), -applied(i + 6));
            if i != 0 {
                near(
                    applied(i),
                    lambda[i]
                        - if solver.warm_start && !SEQUENTIAL {
                            SEED[i]
                        } else {
                            0.
                        },
                );
            }
        }
        // The normal increment was recorded before the angular projection.
        if result.iterations == 1 && !solver.warm_start {
            let mu = row[5];
            let trial = solver.omega / 1.3125 * (2.5 + mu * 2_f64.hypot(0.75)) / (1. + mu * mu);
            near(applied(0), trial);
            assert!(lambda[0] > applied(0));
        }
    }
}

#[test]
fn psor_angular_projection_sees_the_applied_contact_force() {
    let axis = |i| Constraint::bilateral(vec![(i, 1.)], 0.);
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        axis(1),
        axis(2),
        axis(3),
        axis(1),
        axis(4),
    ];
    let solver = ChronoPsor {
        max_iterations: 1,
        ..ChronoPsor::default()
    };
    let result = solver
        .solve_resistance(
            &[1.; 5],
            &[-2., -1., 0., 0., 0.],
            &mut rows,
            0,
            &[[1., 0.5, 0.25]],
        )
        .unwrap();
    // The sliding impulse has already arrested the shared rolling coordinate.
    assert_eq!(rows.map(|r| r.lambda), [2., 1., 0., 0., 0., 0.]);
    assert_eq!(result.velocity, [0.; 5]);
}

#[test]
fn mixed_contact_sizes_keep_the_applied_and_stored_normals_distinct() {
    let axis = |i| Constraint::bilateral(vec![(i, 1.)], 0.);
    let mut rows = [
        axis(9),
        Constraint::unilateral(vec![(0, 1.)], 0.),
        axis(1),
        axis(2),
        Constraint::unilateral(vec![(3, 1.)], 0.),
        axis(4),
        axis(5),
        axis(6),
        axis(7),
        axis(8),
    ];
    let solver = PJacobi {
        max_iterations: 1,
        omega: 1.,
        ..PJacobi::default()
    };
    let free = [-0.25, 1., 0., -1., 0., 0., -2., -3., 0., 0.75];
    let result = solver
        .solve_resistance(&[1.; 10], &free, &mut rows, 1, &[[0.; 3], [0.5, 0.5, 0.25]])
        .unwrap();
    // Both angular projections use the original normal of 1. Spin projects
    // (1,2) to (24/17,6/17), then rolling projects (1,3,0) to (2,1,0).
    let expected = [-0.75, 0.25, 0., 0., 2., 0., 0., 6. / 17., 1., 0.];
    for (row, impulse) in rows.iter().zip(expected) {
        near(row.lambda, impulse);
    }
    let velocity = [0., 1., 0., 0., 0., 0., -2. + 6. / 17., -2., 0., 0.];
    for (v, expected) in result.velocity.into_iter().zip(velocity) {
        near(v, expected);
    }
    assert_eq!(result.max_delta, 1.);
    assert_eq!(result.max_violation, 2.); // Closing spin contributes to violation.
}

#[test]
fn invalid_layout_singular_torque_block_and_overflow_preserve_seeds() {
    use SolveError::{InvalidConstraint, InvalidSettings, NumericalOverflow, SingularConstraint};
    let reject = |mut rows: [Constraint; 6], mu, free: &[f64], error| {
        let before = rows.each_ref().map(|r| r.lambda);
        let result = PJacobi::default().solve_resistance(&INV, free, &mut rows, 0, &[mu]);
        assert_eq!(result.unwrap_err(), error);
        assert_eq!(rows.map(|r| r.lambda), before);
    };
    let valid = [0.5, 0.5, 0.25];
    for mu in [
        [0.5, 0., 0.],
        [0.5, -1., 0.25],
        [0.5, 0.5, f64::NAN],
        [0.5, f64::MAX, 0.],
    ] {
        reject(contact(), mu, &FREE, InvalidSettings);
    }
    for i in 3..6 {
        let mut rows = contact();
        rows[i] = Constraint::unilateral(vec![(i, 1.)], 0.);
        reject(rows, valid, &FREE, InvalidConstraint(i));
    }
    let mut singular = contact();
    for i in 3..6 {
        singular[i] = Constraint::bilateral(vec![(i, 0.)], 0.);
        singular[i].lambda = SEED[i];
    }
    reject(singular, valid, &FREE, SingularConstraint(3));
    let mut extreme = FREE;
    extreme[4] = 1e200;
    reject(contact(), valid, &extreme, NumericalOverflow);
}
