//! Every function of ChFluidKernels.h at 81 compiled points
//! (src/tests/rust/multicore-fluid-kernels.sh), replayed by
//! `multicore_contact::fluid_kernels`.
use chrono_rs::math::Vec3;
use chrono_rs::multicore_contact::fluid_kernels::*;

/// Largest difference relative to the largest magnitude of the same
/// function at the same smoothing length, declared before any comparison.
/// The functions written after the header agree to the last bit; the cubic
/// spline of the SPH module groups its products differently.
const TOL: f64 = 1e-14;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-fluid-kernels.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The 25 values of a row, with poly6 and grad_spiky as compiled or
/// documented.
fn values(row: &[f64], compiled: bool) -> Vec<f64> {
    let (h, d) = (row[0], row[1]);
    let x = Vec3::new(row[2], row[3], row[4]);
    let mut out = vec![mpm_weight(d, h).unwrap(), cubic_spline(d, h).unwrap()];
    out.extend(v3(grad_cubic_spline(x, h).unwrap()));
    out.push(poly6(d, h, compiled).unwrap());
    out.extend(v3(grad_poly6(x, d, h).unwrap()));
    out.push(spiky(d, h).unwrap());
    out.extend(v3(grad_spiky(x, d, h, compiled).unwrap()));
    out.push(unormalized_spiky(d, h).unwrap());
    out.extend(v3(unormalized_grad_spiky(x, d, h).unwrap()));
    out.extend(v3(viscosity(x, d, h).unwrap()));
    out.extend(v3(grad2_viscosity(x, d, h).unwrap()));
    out.push(kernel(d, h).unwrap());
    out.push(grad2_poly6(d, h).unwrap());
    out
}

#[test]
fn kernels_follow_the_compiled_header() {
    let rows = rows();
    assert_eq!(rows.len(), 81);
    // Largest magnitude of each output column at each smoothing length.
    let scale = |h: f64, j: usize| {
        rows.iter()
            .filter(|r| r[0] == h)
            .fold(f64::MIN_POSITIVE, |m, r| m.max(r[5 + j].abs()))
    };
    let (mut worst, mut worst_exact): (f64, f64) = (0., 0.);
    for row in &rows {
        let got = values(row, true);
        assert_eq!(got.len(), row.len() - 5);
        for (j, (a, b)) in got.iter().zip(&row[5..]).enumerate() {
            let e = (a - b).abs() / scale(row[0], j);
            assert!(e < TOL, "h {} d {} value {j}: {a} vs {b}", row[0], row[1]);
            if (1..5).contains(&j) {
                worst = worst.max(e);
            } else {
                worst_exact = worst_exact.max(e);
            }
        }
    }
    eprintln!("multicore fluid kernels: 81 points, largest error {worst_exact:e} (header), {worst:e} (SPH cubic spline)");
    assert_eq!(worst_exact, 0.);
}

#[test]
fn documented_poly6_and_grad_spiky() {
    // The compiled poly6 has no cutoff: past h it is the polynomial, which
    // the table records; the documented kernel is zero there and equal to
    // it inside.
    let mut outside = 0;
    for row in rows() {
        let (h, d) = (row[0], row[1]);
        let documented = poly6(d, h, false).unwrap();
        if d > h {
            assert_eq!(documented, 0.);
            assert_ne!(row[10], 0.);
            outside += 1;
        } else {
            assert_eq!(documented, row[10]);
        }
    }
    assert_eq!(outside, 36);
    // h = 1, d = 2: (1 - 4)^3 = -27 times 315 / (64 pi).
    let compiled = poly6(2., 1., true).unwrap();
    assert!((compiled + 27. * 315. / (64. * std::f64::consts::PI)).abs() < 1e-13);
}

#[test]
fn kernels_are_normalized_and_consistent() {
    // poly6, spiky and the cubic spline integrate to one over their
    // support (midpoint rule in r), and the gradients match finite
    // differences of the kernels.
    let h = 0.7;
    let integral = |f: &dyn Fn(f64) -> f64, support: f64| {
        let n = 20_000;
        let dr = support / n as f64;
        (0..n)
            .map(|i| {
                let r = (i as f64 + 0.5) * dr;
                4. * std::f64::consts::PI * r * r * f(r) * dr
            })
            .sum::<f64>()
    };
    assert!((integral(&|r| poly6(r, h, false).unwrap(), h) - 1.).abs() < 1e-7);
    assert!((integral(&|r| spiky(r, h).unwrap(), h) - 1.).abs() < 1e-7);
    assert!((integral(&|r| cubic_spline(r, h).unwrap(), 2. * h) - 1.).abs() < 1e-7);
    let u = Vec3::new(2. / 7., 3. / 7., 6. / 7.);
    for q in [0.2, 0.6, 0.9] {
        let d = q * h;
        let e = 1e-6;
        let fd = |f: &dyn Fn(f64) -> f64| (f(d + e) - f(d - e)) / (2. * e);
        let g = grad_poly6(u * d, d, h).unwrap();
        assert!((g.dot(u) - fd(&|r| poly6(r, h, false).unwrap())).abs() < 1e-5 * g.dot(g).sqrt());
        let g = grad_spiky(u * d, d, h, false).unwrap();
        assert!((g.dot(u) - fd(&|r| spiky(r, h).unwrap())).abs() < 1e-5 * g.dot(g).sqrt());
        // The compiled gradient is d times as large.
        let c = grad_spiky(u * d, d, h, true).unwrap();
        assert!((c.dot(u) - d * g.dot(u)).abs() < 1e-14 * c.dot(c).sqrt());
        let g = grad_cubic_spline(u * d, h).unwrap();
        assert!((g.dot(u) - fd(&|r| cubic_spline(r, h).unwrap())).abs() < 1e-5 * g.dot(g).sqrt());
    }
}
