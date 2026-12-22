//! Original ChSolverSparseQR saddle-point systems, including stored zeros.
//! The matrix columns are model coordinates, never fixture permutations.
use chrono_rs::linear::{solve_ordered_qr, LinearError};

#[test]
fn direct_descriptor_order_and_solution() {
    let rows = include_str!("hydraulic-qr.csv")
        .lines()
        .map(|line| {
            let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            assert_eq!(row.len(), 7);
            row
        })
        .collect::<Vec<_>>();
    let cases: Vec<_> = rows.chunk_by(|a, b| a[..2] == b[..2]).collect();
    assert_eq!(cases.len(), 20);
    for (id, case) in cases.into_iter().enumerate() {
        let n = [23, 23, 23, 14, 18][id / 4];
        assert_eq!(case[0][0], (id / 4) as f64);
        assert_eq!(case[0][1], [1., 2., 17., 40.][id % 4]);
        let (matrix, vectors) = case.split_at(case.len() - n);
        let mut entries = Vec::new();
        for row in matrix {
            assert!((0.0..n as f64).contains(&row[3]));
            entries.push((row[2] as usize, row[3] as usize, row[4]));
        }
        assert!(entries.iter().any(|e| e.2 == 0.));
        let mut rhs = Vec::new();
        for (i, row) in vectors.iter().enumerate() {
            assert_eq!(&row[2..4], &[i as f64, -1.]);
            rhs.push(row[4]);
        }
        // Entries can arrive out of order, including zeros inside the dense
        // rotational, constraint, ODE and compliance blocks.
        let answer = solve_ordered_qr(entries.iter().copied().rev(), &rhs).unwrap();
        assert_eq!(answer.x.len(), n);
        assert_eq!(answer.columns.len(), n);
        for (i, row) in vectors.iter().enumerate() {
            assert_eq!(answer.columns[i] as f64, row[6]);
            assert_eq!(answer.x[i], row[5], "case {id}, component {i}");
        }
        let mut residual = rhs;
        let mut scale = vec![1.; n];
        for (i, j, a) in entries {
            let term = a * answer.x[j];
            residual[i] -= term;
            scale[i] += term.abs();
        }
        for (r, s) in residual.into_iter().zip(scale) {
            assert!(r.abs() < 2e-8 * s, "case {id}, residual {r} scale {s}");
        }
    }
}

#[test]
fn full_rank_square_inputs_and_structural_zeros() {
    let result =
        solve_ordered_qr([(1, 0, 0.), (0, 0, 1.), (0, 0, 1.), (1, 1, 4.)], &[6., 8.]).unwrap();
    assert_eq!(result.x, [3., 2.]);
    assert_eq!(result.columns, [1, 0]);
    let diagonal = solve_ordered_qr([(0, 0, 2.), (1, 1, 4.)], &[6., 8.]).unwrap();
    assert_eq!(diagonal.columns, [0, 1]);
    assert_eq!(diagonal.x, result.x);
    let entries = (0..128).map(|i| (i, i, 1.));
    assert_eq!(solve_ordered_qr(entries, &[2.; 128]).unwrap().x, [2.; 128]);
    for (entries, rhs, error) in [
        (vec![], vec![], LinearError::InvalidInput),
        (vec![], vec![1.; 129], LinearError::InvalidInput),
        (vec![(0, 0, 1.)], vec![f64::NAN], LinearError::InvalidInput),
        (vec![(0, 1, 1.)], vec![1.], LinearError::InvalidEntry),
        (
            vec![(0, 0, f64::INFINITY)],
            vec![1.],
            LinearError::InvalidEntry,
        ),
        (
            vec![(0, 0, 1.), (0, 0, -1.)],
            vec![1.],
            LinearError::RankDeficient,
        ),
        (
            vec![(0, 0, 1.), (1, 1, 1e-20)],
            vec![1.; 2],
            LinearError::RankDeficient,
        ),
    ] {
        assert_eq!(solve_ordered_qr(entries, &rhs).unwrap_err(), error);
    }
}
