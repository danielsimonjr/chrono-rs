//! Replay the damping factor beta of the material-based DEM law against the
//! host build of the two C++ lines (`dem-restitution.sh`): the pair line of
//! `ChDemSMC.cuh` and the boundary line of `ChDemBoundaryConditions.cuh`,
//! both with float logarithms. The port repeats the float operations, so
//! the declared tolerance is one float ulp; the double formula
//! ln e / sqrt(ln² e + pi²) would be off by up to 8.5e-8 relative.
use chrono_rs::dem::restitution_beta;

fn ulps(a: f64, b: f64) -> u32 {
    assert_eq!(a as f32 as f64, a, "{a:e} is not a float");
    assert_eq!(b as f32 as f64, b, "{b:e} is not a float");
    ((a as f32).to_bits() as i64 - (b as f32).to_bits() as i64).unsigned_abs() as u32
}

#[test]
fn beta_matches_the_compiled_float_lines() {
    let text = include_str!("dem-restitution.csv");
    let (mut rows, mut largest) = (0, 0);
    let mut double_error: f64 = 0.;
    for line in text.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let [e, pair, wall] = [v[0], v[1], v[2]];
        let [p, w] = [restitution_beta(e, false), restitution_beta(e, true)];
        largest = largest.max(ulps(p, pair)).max(ulps(w, wall));
        assert!(
            ulps(p, pair) <= 1 && ulps(w, wall) <= 1,
            "{line}: {p:e} {w:e}"
        );
        let log = e.max(1e-7).ln();
        let exact = log / (log * log + std::f64::consts::PI.powi(2)).sqrt();
        if pair != 0. {
            double_error = double_error.max(((exact - pair) / pair).abs());
        }
        rows += 1;
    }
    assert_eq!(rows, 207);
    assert!(double_error > 5e-8, "{double_error:e}");
    println!("dem_restitution: {rows} rows, largest error {largest} float ulp");
}

#[test]
fn beta_clamps_low_restitution_and_vanishes_at_one() {
    assert_eq!(restitution_beta(1., false), 0.);
    assert_eq!(restitution_beta(1., true), 0.);
    for e in [0., 1e-12, 5e-8] {
        assert_eq!(restitution_beta(e, false), restitution_beta(1e-7, false));
    }
    assert!(restitution_beta(f64::NAN, true).is_nan());
}
