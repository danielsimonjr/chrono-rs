// Replay the original ChSolverBB rows without reconstructing the body pose.
// Run beside bb.csv from mesh-bb.sh, or pass the path as the first argument.
use chrono_rs::solver::{Bb, Constraint};

fn main() {
    let path = std::env::args().nth(1).unwrap_or_else(|| "bb.csv".into());
    let input = std::fs::read_to_string(path).unwrap();
    let solver = Bb {
        max_iterations: 300,
        tolerance: 1e-11,
        ..Bb::default()
    };
    let mut totals = [[0; 2]; 2];
    let mut seen = std::collections::BTreeSet::new();
    let mut iterations = 0;
    for line in input.lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert!(r.iter().all(|v| v.is_finite()));
        let mu = r[0];
        assert!(mu == 0.5 || mu == 1. / 32.);
        let (scene, step) = (r[1] as usize, r[2] as usize);
        assert!(scene < 8 && scene as f64 == r[1]);
        assert!(step < 256 && step as f64 == r[2]);
        assert!(seen.insert((mu == 0.5, scene, step)));
        let count = r[3] as usize;
        assert!(matches!(count, 1 | 2) && r[3] == count as f64);
        assert_eq!(r.len(), 17 + 24 * count);
        let end = r.len() - 6;
        let mut rows = Vec::new();
        for (i, row) in r[11..end].chunks_exact(8).enumerate() {
            let jac = row[1..7].iter().copied().enumerate().collect();
            rows.push(if i % 3 == 0 {
                Constraint::unilateral(jac, row[0])
            } else {
                Constraint::bilateral(jac, row[0])
            });
        }
        let result = solver
            .solve_contacts(
                &[0.5, 0.5, 0.5, 1., 1., 1.],
                &r[5..11],
                &mut rows,
                0,
                &vec![[mu, 0., 0.]; count],
            )
            .unwrap();
        assert_eq!(result.iterations as f64, r[4], "iterations {:?}", &r[..3]);
        for (row, expected) in rows.iter().zip(r[11..end].chunks_exact(8)) {
            assert_eq!(row.lambda, expected[7], "impulse {:?}", &r[..3]);
        }
        assert_eq!(result.velocity, &r[end..], "velocity {:?}", &r[..3]);
        iterations += result.iterations;
        let entry = &mut totals[usize::from(mu == 0.5)];
        entry[0] += 1;
        entry[1] += count;
    }
    assert_eq!(iterations, 129956);
    assert_eq!(totals, [[1282, 2350], [1414, 2478]]);
    println!("Native matched all 2,696 solves and 4,828 contacts.");
}
