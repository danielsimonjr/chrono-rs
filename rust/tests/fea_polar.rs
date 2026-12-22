//! ChPolarDecomposition and PolarDecomposition against the compiled Chrono
//! classes (`fea-polar.sh`). The same scaled Newton operations run in the
//! same order, and the table matches bit for bit; each entry is compared
//! relative to the largest entry of its matrix with a few units in the last
//! place, `|a - b| <= 4 eps max|B|`, and the determinant relative to itself.
use chrono_rs::fea::polar::{polar_decomposition, Matrix3, Options, COMPILED_TOLERANCE};

const TOLERANCE: f64 = 4. * f64::EPSILON;

fn matrix(values: &[f64]) -> Matrix3 {
    std::array::from_fn(|i| std::array::from_fn(|j| values[3 * i + j]))
}

#[test]
fn polar_decomposition_matches_chrono() {
    let csv = include_str!("fea-polar.csv");
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 45);
    let (mut compared, mut worst, mut singular) = (0usize, 0f64, 0usize);
    for row in &rows {
        assert_eq!(row.len(), 30);
        let (entry, tolerance, m) = (row[0], row[1], matrix(&row[2..11]));
        let det = row[29];
        // The wrapper ignores its tolerance; the wrapped class honors it.
        // Both return the input for a singular iterate.
        let options = Options {
            tolerance,
            compiled_quirks: entry == 0.0 || det == 0.0,
        };
        if det == 0.0 {
            singular += 1;
            assert!(polar_decomposition(&m, Options::default()).is_none());
        }
        let p = polar_decomposition(&m, options).unwrap();
        for (actual, expected) in [(&p.q, &row[11..20]), (&p.s, &row[20..29])] {
            let scale = expected
                .iter()
                .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
            for (a, b) in actual.iter().flatten().zip(expected) {
                let error = (a - b).abs() / scale;
                compared += 1;
                worst = worst.max(error);
                assert!(error <= TOLERANCE, "{row:?}: {a} vs {b}");
            }
        }
        let error = (p.det - det).abs() / det.abs().max(f64::MIN_POSITIVE);
        compared += 1;
        worst = worst.max(error);
        assert!(error <= TOLERANCE, "det {} vs {det}", p.det);
    }
    assert_eq!(singular, 9);
    // The wrapper row equals the 1e-6 row of the wrapped class.
    for case in rows.chunks(3) {
        assert_eq!(case[0][2..], case[1][2..]);
        assert_eq!(case[1][1], COMPILED_TOLERANCE);
    }
    println!("polar: {compared} values compared, largest scaled error {worst:e}");
}
