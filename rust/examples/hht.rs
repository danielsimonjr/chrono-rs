//! Check the Wasm beam energy CSV against independent scalar HHT recurrences.
//! Run with `cargo run --locked --example hht -- path/to/hht.csv`.
use std::{env, fs};

const DT: f64 = 0.02;
const STEPS: usize = 100;
const HEADER: &str = "time_s,newmark_axial_J,newmark_torsion_J,hht_axial_J,hht_torsion_J";

// A single clamped unit-length element has axial and torsional tip
// inertias of 3 / 3 = 1. Their stiffnesses EA/L and GJ/L are 100 and
// 10000, respectively. Neither mode couples to flexure.
fn energy(omega: f64, initial: f64, alpha: f64) -> [f64; STEPS + 1] {
    let h = omega * DT;
    let beta = (1. - alpha).powi(2) / 4.;
    let gamma = 0.5 - alpha;
    // Use scaled displacement u = omega q and acceleration a = q''/omega.
    // The initial acceleration satisfies the unweighted equation of motion.
    let mut u = omega * initial;
    let mut v = 0.;
    let mut a = -u;
    std::array::from_fn(|step| {
        if step != 0 {
            // Eliminate a_next from the displacement equation using
            // a_next + (1 + alpha) u_next - alpha u = 0.
            let next_u = ((1. + alpha * beta * h * h) * u + h * v + (0.5 - beta) * h * h * a)
                / (1. + (1. + alpha) * beta * h * h);
            let next_a = alpha * u - (1. + alpha) * next_u;
            v += h * ((1. - gamma) * a + gamma * next_a);
            u = next_u;
            a = next_a;
        }
        0.5 * (u * u + v * v)
    })
}

fn main() {
    let path = env::args_os().nth(1).expect("expected HHT CSV path");
    let csv = fs::read_to_string(path).expect("failed to read HHT CSV");
    let mut rows = csv.lines();
    assert_eq!(rows.next(), Some(HEADER), "unexpected CSV header");
    let profiles = [
        energy(10., 0.01, 0.),
        energy(100., 0.001, 0.),
        energy(10., 0.01, -0.25),
        energy(100., 0.001, -0.25),
    ];
    let mut worst = 0_f64;
    for step in 0..=STEPS {
        let mut fields = rows
            .next()
            .unwrap_or_else(|| panic!("missing step {step}"))
            .split(',');
        for (column, name) in HEADER.split(',').enumerate() {
            let actual = fields
                .next()
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or_else(|| panic!("invalid {name} at step {step}"));
            let expected = if column == 0 {
                step as f64 * DT
            } else {
                profiles[column - 1][step]
            };
            let error = (actual - expected).abs();
            assert!(
                error < 1e-12,
                "step {step}, {name}: Wasm {actual}, reference {expected}"
            );
            if column != 0 {
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none(), "extra column at step {step}");
    }
    assert!(rows.next().is_none(), "unexpected rows after step {STEPS}");
    println!(
        "Checked {} beam energy samples, maximum error {worst:.3e} J",
        profiles.len() * (STEPS + 1)
    );
}
