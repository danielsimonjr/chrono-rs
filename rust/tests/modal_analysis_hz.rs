//! Modal requests in Hz against a compiled ChModalAnalysisUndamped (src/tests/rust/modal-analysis-hz.sh): the K, M and
//! Cq of a real assembly (three bodies, six stiff springs, a revolute and a spherical joint) from
//! ChModalAnalysis::LoadMatrices, solved by `KrylovSchurSolver::solve_undamped` with the spans {4 modes, 0.5 Hz} and
//! {3 modes, 9 Hz} that the C++ analysis was given. The same requests read as rad/s would select another set of modes.
//! Tolerances, declared before the comparison: the four elastic eigenvalues within 1e-12 relative (the solver tolerance of both codes leaves 3.5e-14), the three
//! mechanism eigenvalues (zero in exact arithmetic, |λ| < 2e-6 in both codes) within 1e-5 absolute.
use chrono_rs::modal_eigen::{KrylovSchurSolver, ModeRequest, SparseMatrix};

const CSV: &str = include_str!("modal-analysis-hz.csv");
const RELATIVE: f64 = 1e-12;
const ZERO: f64 = 1e-5;

fn table() -> (Vec<SparseMatrix>, Vec<f64>) {
    let mut matrices = Vec::new();
    let mut eigenvalues = Vec::new();
    for line in CSV.lines() {
        let mut fields = line.split(',');
        let name = fields.next().unwrap();
        let values: Vec<f64> = fields.map(|x| x.parse().unwrap()).collect();
        match name {
            "0" | "1" | "2" => {
                let (rows, cols) = (values[0] as usize, values[1] as usize);
                let data = &values[2..];
                assert_eq!(data.len(), rows * cols);
                let entries =
                    (0..rows).flat_map(|i| (0..cols).map(move |j| (i, j, data[i * cols + j])));
                let nonzero: Vec<_> = entries.filter(|e| e.2 != 0.).collect();
                matrices.push(SparseMatrix::from_triplets(rows, cols, nonzero).unwrap());
            }
            "3" => eigenvalues = values[1..].chunks(2).map(|c| c[0]).collect(),
            _ => {}
        }
    }
    (matrices, eigenvalues)
}

#[test]
fn hertz_requests_find_the_modes_of_the_compiled_analysis() {
    let (m, expected) = table();
    let (k, mass, cq) = (&m[0], &m[1], &m[2]);
    assert_eq!(expected.len(), 7);
    let requests = [
        ModeRequest {
            count: 4,
            frequency: 0.5,
        },
        ModeRequest {
            count: 3,
            frequency: 9.,
        },
    ];
    let solution = KrylovSchurSolver::default()
        .solve_undamped(mass, k, cq, &requests, true, true)
        .unwrap();
    let mut actual: Vec<f64> = solution.eigenvalues.iter().map(|z| z.re).collect();
    actual.sort_by(|a, b| b.total_cmp(a));
    let mut expected = expected;
    expected.sort_by(|a, b| b.total_cmp(a));
    assert_eq!(actual.len(), expected.len(), "{actual:?}");
    let mut worst = 0f64;
    for (a, e) in actual.iter().zip(&expected) {
        if e.abs() < 1e-3 {
            assert!((a - e).abs() < ZERO, "{a} vs {e}");
        } else {
            worst = worst.max((a - e).abs() / e.abs());
            assert!((a - e).abs() < RELATIVE * e.abs(), "{a} vs {e}");
        }
    }
    // As rad/s, the second request (9 rad/s, λ = -81) would take the 0.61 mode instead of the 706 one.
    let radians = [
        ModeRequest {
            count: 4,
            frequency: 0.5 / std::f64::consts::TAU,
        },
        ModeRequest {
            count: 3,
            frequency: 9. / std::f64::consts::TAU,
        },
    ];
    let other = KrylovSchurSolver::default()
        .solve_undamped(mass, k, cq, &radians, true, true)
        .unwrap();
    assert!(
        other.eigenvalues.iter().all(|z| z.re > -500.),
        "{:?}",
        other.eigenvalues
    );
    println!("modal-analysis-hz: 7 modes, elastic eigenvalues within {worst:e} relative");
}
