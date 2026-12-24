//! Check the Wasm transport profile against independently assembled Rust systems.
use chrono_rs::linear::{CsrMatrix, KrylovMethod, KrylovOptions};
use std::{env, fs};

fn main() {
    let path = env::args_os().nth(1).expect("expected transport CSV path");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    for cells in [16usize, 32, 64, 128] {
        let n = cells - 1;
        let h = 1. / cells as f64;
        // Integrate fluxes over consecutive edges. The upstream fixed
        // concentration contributes to the first row of the load.
        let left = 0.2 / (h * h) + 0.5 / h;
        let right = 0.2 / (h * h) - 0.5 / h;
        let mut entries = Vec::new();
        for i in 0..n {
            entries.push((i, i, left + right));
            if i > 0 {
                entries.push((i, i - 1, -left));
                entries.push((i - 1, i, -right));
            }
        }
        let matrix = CsrMatrix::from_triplets(n, entries).unwrap();
        let mut rhs = vec![0.; n];
        rhs[0] = left;
        let guess: Vec<_> = (1..cells).map(|i| 1. - i as f64 * h).collect();
        let profiles =
            [KrylovMethod::Gmres { restart: 30 }, KrylovMethod::Bicgstab].map(|method| {
                let options = KrylovOptions {
                    method,
                    tolerance: 1e-11,
                    max_iterations: 4000,
                    precondition: true,
                    ..Default::default()
                };
                let report = matrix.solve_krylov(&rhs, Some(&guess), options).unwrap();
                assert!(report.relative_residual <= options.tolerance);
                println!(
                    "{cells} cells, {method:?}, {} iterations, residual {:.3e}",
                    report.iterations, report.relative_residual
                );
                report.x
            });
        for i in 0..=cells {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row[0], cells as f64);
            assert_eq!(row[1], i as f64 * h);
            if i > 0 && i < cells {
                for (profile, wasm) in profiles.iter().zip(&row[3..5]) {
                    assert!((profile[i - 1] - wasm).abs() < 1e-8);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}
