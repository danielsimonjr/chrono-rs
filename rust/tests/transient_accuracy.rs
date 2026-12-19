//! Cross-check the time and frequency solvers for the same forced structure.
use chrono_rs::{harmonic, newmark::Newmark};
use std::f64::consts::TAU;

#[test]
fn driven_motion_converges_quadratically_to_the_harmonic_solution() {
    // Start on the steady periodic orbit so there is no transient to discard.
    // The non-diagonal mass and stiffness give two coupled, damped modes.
    let k = [32., -8., -8., 12.];
    let m = [2., 0.25, 0.25, 1.];
    let (alpha, beta, hz) = (0.2, 0.003, 0.7);
    let w = TAU * hz;
    let load = |t: f64| [(w * t).cos(), -0.4 * (w * t).cos()];
    let solution = harmonic::solve(&k, &m, &load(0.), hz, alpha, beta).unwrap();
    let v0 = solution
        .imaginary
        .iter()
        .map(|x| -w * x)
        .collect::<Vec<_>>();
    for algorithm in [0., -0.15, -1. / 3.] {
        let error = |steps: usize| {
            let dt = 1. / (hz * steps as f64);
            let mut model =
                Newmark::with_hht(k.to_vec(), m.to_vec(), alpha, beta, dt, algorithm).unwrap();
            model.initialize(&solution.real, &v0, &load(0.)).unwrap();
            let mut worst = 0_f64;
            for step in 1..=steps {
                let t = step as f64 * dt;
                model.step(&load(t)).unwrap();
                let (s, c) = (w * t).sin_cos();
                for i in 0..2 {
                    let (a, b) = (solution.real[i], solution.imaginary[i]);
                    let dx = model.displacement()[i] - (a * c - b * s);
                    let dv = model.velocity()[i] / w + a * s + b * c;
                    worst = worst.max(dx.hypot(dv) / a.hypot(b));
                }
            }
            worst
        };
        let errors = [80, 160, 320].map(error);
        for pair in errors.windows(2) {
            let ratio = pair[0] / pair[1];
            assert!(
                (3.7..4.3).contains(&ratio),
                "HHT alpha {algorithm}, errors {errors:?}"
            );
        }
    }
}
