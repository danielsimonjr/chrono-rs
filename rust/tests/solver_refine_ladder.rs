//! The active-set correction of rust/src/solver/refine.rs on singular, badly scaled joint sets, against
//! solver-refine-ladder.sh: a spatial ladder of four-bar cells with parallel revolute axes (rank 17 of 20 rows for each
//! cell), with posts of mass 1 and rungs of mass `ratio`, solved in C++ by ChSolverSparseQR, ChSolverSparseLU and
//! ChSolverMINRES. The velocity of a consistent joint set is unique, so `refine` must reproduce the velocities of the C++
//! solve with the smallest residual, and its own largest residual is stated next to the C++ one.
use chrono_rs::solver::{refine, Constraint, REFINE_MAX_ROWS};

/// Inverse masses, free velocities and the rows of the ladder of solver-refine-ladder.sh.
fn ladder(cells: usize, ratio: f64) -> (Vec<f64>, Vec<f64>, Vec<Constraint>) {
    let mut centers = vec![];
    let mut inverse = vec![];
    for c in 0..cells {
        let y = c as f64;
        for (x, m) in [
            ([0., y + 0.5, 0.], 1.),
            ([2., y + 0.5, 0.], 1.),
            ([1., y + 1., 0.], ratio),
        ] {
            centers.push(x);
            inverse.extend([
                1. / m,
                1. / m,
                1. / m,
                1. / (m / 12.),
                1. / (m / 12.),
                1. / (m / 6.),
            ]);
        }
    }
    let mut rows = vec![];
    // Revolute about z: body `a` (or the ground) minus body `b` at the point `p`.
    let mut pin = |a: Option<usize>, b: usize, p: [f64; 3]| {
        for k in 0..5 {
            let mut jacobian = vec![];
            for (body, sign) in [(a, 1.), (Some(b), -1.)] {
                let Some(i) = body else { continue };
                let x: [f64; 3] = centers[i];
                let q = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
                jacobian.push((6 * i + k, sign));
                if k < 3 {
                    let w = [[0., q[2], -q[1]], [-q[2], 0., q[0]], [q[1], -q[0], 0.]][k];
                    for (j, v) in w.into_iter().enumerate() {
                        if v != 0. {
                            jacobian.push((6 * i + 3 + j, sign * v));
                        }
                    }
                }
            }
            rows.push(Constraint::bilateral(jacobian, 0.));
        }
    };
    for c in 0..cells {
        let y = c as f64;
        let below = c.checked_sub(1).map(|b| 3 * b + 2);
        pin(below, 3 * c, [0., y, 0.]);
        pin(below, 3 * c + 1, [2., y, 0.]);
        pin(Some(3 * c), 3 * c + 2, [0., y + 1., 0.]);
        pin(Some(3 * c + 1), 3 * c + 2, [2., y + 1., 0.]);
    }
    let free = (0..inverse.len()).map(|i| (1.7 * i as f64).sin()).collect();
    (inverse, free, rows)
}

fn residual(rows: &[Constraint], v: &[f64]) -> f64 {
    rows.iter()
        .map(|r| (r.jacobian().iter().map(|&(k, j)| j * v[k]).sum::<f64>() + r.bias).abs())
        .fold(0., f64::max)
}

struct Case {
    cells: usize,
    ratio: f64,
    method: usize,
    rows: usize,
    ok: bool,
    residual: f64,
    q: Vec<f64>,
}

fn table() -> Vec<Case> {
    include_str!("solver-refine-ladder.csv")
        .lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            Case {
                cells: v[0] as usize,
                ratio: v[1],
                method: v[2] as usize,
                rows: v[3] as usize,
                ok: v[4] == 1.,
                residual: v[5],
                q: v[6..].to_vec(),
            }
        })
        .collect()
}

#[test]
fn singular_ladders_match_the_best_cpp_solve() {
    let cases = table();
    assert_eq!(cases.len(), 12);
    for group in cases.chunks(3) {
        let (cells, ratio) = (group[0].cells, group[0].ratio);
        let (inverse, free, mut rows) = ladder(cells, ratio);
        assert_eq!(rows.len(), group[0].rows);
        assert_eq!(rows.len(), 20 * cells);
        // ChSolverSparseLU refuses every singular set; the C++ solve of least residual is the reference.
        assert!(group.iter().all(|c| c.cells == cells && c.ratio == ratio));
        assert!(!group[1].ok && group[1].residual == -1.);
        let best = group
            .iter()
            .filter(|c| c.ok)
            .min_by(|a, b| a.residual.total_cmp(&b.residual))
            .unwrap();
        let v = refine(&inverse, &free, &mut rows, 1e-10)
            .unwrap_or_else(|| panic!("{cells} cells at {ratio}"));
        let ours = residual(&rows, &v);
        // The heavy rung needs impulses of the order of its mass to hold its free velocity out of the plane, and each post
        // velocity is the free velocity plus such impulses of opposite sign: in double precision the velocity carries the
        // rounding error of the impulses, 16 ε max|λ| times the largest inverse mass (1 for a post). C++ solves for the
        // velocities themselves and has no such floor.
        let largest = rows.iter().map(|r| r.lambda.abs()).fold(0., f64::max);
        let tolerance = 16. * f64::EPSILON * largest + 1e-12;
        let error = v
            .iter()
            .zip(&best.q)
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max);
        println!(
            "{cells} cells, ratio {ratio:e}: refine residual {ours:.3e}, C++ {} residual {:.3e} (QR {:.3e}), velocity error {error:.3e}",
            ["SparseQR", "SparseLU", "MINRES"][best.method],
            best.residual,
            group[0].residual
        );
        assert!(
            error <= tolerance,
            "{cells} {ratio}: {error:e} > {tolerance:e}"
        );
        assert!(
            ours <= best.residual.max(1e-10).max(tolerance),
            "{cells} {ratio}: {ours:e}"
        );
        // The dependent rows share the impulse: the least-norm impulses are finite and the momentum balance holds.
        let mut balance = free.clone();
        for r in &rows {
            assert!(r.lambda.is_finite());
            for &(k, j) in r.jacobian() {
                balance[k] += inverse[k] * j * r.lambda;
            }
        }
        let drift = balance
            .iter()
            .zip(&v)
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max);
        assert!(drift <= 1e-12 * ratio.max(1.), "{drift:e}");
    }
}

#[test]
fn contradicting_rows_and_too_many_rows_leave_the_impulses() {
    let (inverse, free, mut rows) = ladder(3, 1e5);
    // Ask the second copy of a row for another speed: no velocity meets both.
    let mut copy = rows[0].clone();
    copy.bias = 1e-3;
    rows.push(copy);
    for r in &mut rows {
        r.lambda = 0.25;
    }
    assert!(refine(&inverse, &free, &mut rows, 1e-10).is_none());
    assert!(rows.iter().all(|r| r.lambda == 0.25));
    // REFINE_MAX_ROWS rows are accepted; one more is refused before any work.
    let cells = REFINE_MAX_ROWS / 20 + 1;
    let (inverse, free, rows) = ladder(cells, 1.);
    let mut accepted = rows[..REFINE_MAX_ROWS].to_vec();
    assert!(refine(&inverse, &free, &mut accepted, 1e-9).is_some());
    let mut refused = rows[..REFINE_MAX_ROWS + 1].to_vec();
    assert!(refine(&inverse, &free, &mut refused, 1e-9).is_none());
    assert!(refused.iter().all(|r| r.lambda == 0.));
    let (inverse, free, mut rows) = ladder(1, 1.);
    for bad in [-1., f64::NAN] {
        assert!(refine(&inverse, &free, &mut rows, bad).is_none());
    }
}
