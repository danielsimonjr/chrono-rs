//! Replay rust/tests/tdpf-state-space.csv: state-space radiation (`STATE_SPACE`) of the real
//! ChFsiFluidSystemTDPF with SEA-Stack's RadiationStateSpaceFitter: the order, R² and fitted
//! kernel `C exp(A t) B` at five times of every nonzero kernel of the 5 m sphere (default
//! options, then max_order 6, max_hankel_size 120 and r2_num_samples 30) and of the two-body
//! OSWEC, and the loads under prescribed six-axis motions (sphere in still water and in regular
//! waves, OSWEC in still water).
//!
//! Tolerances, declared before the comparison: R² to 1e-10, fitted kernels to 1e-10 of the
//! largest kernel of the pair, loads to 1e-11 of the largest load of the body and step
//! (largest seen: 3.5e-12, 3.6e-12 and 3.8e-13). The singular triplets come from a symmetric
//! eigensolver here and from Eigen's JacobiSVD in the C++, the matrix exponential from the
//! same Padé approximants; both agree to rounding, which the fit amplifies through the
//! inverse of the bilinear transform.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::tdpf::{Radiation, RadiationMethod, SeaState};
use chrono_rs::tdpf::bemio::BemioData;
use chrono_rs::tdpf::hydro::{BodyState, HydroModel, HydroOptions};
use chrono_rs::tdpf::state_space::fit_kernel;
use std::f64::consts::TAU;

const R2: f64 = 1e-10;
const KERNEL: f64 = 1e-10;
const LOAD: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tdpf-state-space.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// File, body count and options of scene `index` of src/tests/rust/tdpf-state-space.sh.
fn scene(index: usize, quirks: bool) -> (&'static str, usize, HydroOptions) {
    let mut o = HydroOptions {
        compiled_quirks: quirks,
        ..HydroOptions::default()
    };
    o.radiation.method = RadiationMethod::StateSpace;
    match index {
        0 => ("sphere_5.0/sphere.h5", 1, o),
        1 => {
            o.sea_state = SeaState {
                kind: "regular".into(),
                amplitude: 1.5,
                omega: TAU / 5.,
                ..SeaState::default()
            };
            o.radiation.max_order = 6;
            o.radiation.max_hankel_size = 120;
            o.radiation.r2_num_samples = 30;
            ("sphere_5.0/sphere.h5", 1, o)
        }
        _ => ("oswec/oswec.h5", 2, o),
    }
}

fn data(file: &str, n: usize) -> BemioData {
    let bytes = std::fs::read(format!(
        "{}/../data/fsi-tdpf/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap();
    BemioData::read(&bytes, n).unwrap()
}

/// Largest R² and relative kernel errors of the fits of scene `index`.
fn fits(rows: &[Vec<f64>], index: usize) -> (f64, f64, usize) {
    let (file, n, o) = scene(index, true);
    let d = data(file, n);
    let r: &Radiation = &o.radiation;
    let t = &d.bodies[0].rirf_time;
    let steps = t.len();
    let dt = (t[steps - 1] - t[0]) / (steps - 1) as f64;
    let (mut worst_r2, mut worst_k, mut count) = (0f64, 0f64, 0);
    for row in rows.iter().filter(|r| r[0] == 0. && r[1] as usize == index) {
        let (i, j) = (row[2] as usize, row[3] as usize);
        let k: Vec<f64> = (0..steps)
            .map(|s| d.bodies[i / 6].rirf.get([i % 6, j, s]).unwrap_or(0.) * d.rho)
            .collect();
        let fit = fit_kernel(
            &k,
            dt,
            r.max_order as usize,
            r.max_hankel_size as usize,
            r.r2_num_samples as usize,
        )
        .unwrap();
        assert_eq!(
            fit.order, row[4] as usize,
            "scene {index} pair {i} {j}: order"
        );
        worst_r2 = worst_r2.max((fit.r2 - row[5]).abs());
        assert!(
            (fit.r2 - row[5]).abs() <= R2,
            "scene {index} pair {i} {j}: r2 {} vs {}",
            fit.r2,
            row[5]
        );
        let scale = k.iter().fold(0f64, |m, v| m.max(v.abs()));
        for (time, expected) in [0., 0.3, 1., 2.5, 6.].iter().zip(&row[6..11]) {
            let got = fit.kernel(*time).unwrap();
            worst_k = worst_k.max((got - expected).abs() / scale);
            assert!(
                (got - expected).abs() <= KERNEL * scale,
                "scene {index} pair {i} {j} t {time}: {got} vs {expected}"
            );
        }
        count += 1;
    }
    (worst_r2, worst_k, count)
}

/// Largest relative load error of scene `index` against its load rows.
fn loads(rows: &[Vec<f64>], index: usize, quirks: bool) -> Result<(f64, usize), String> {
    let (file, n, o) = scene(index, quirks);
    let mut model = HydroModel::new(&data(file, n), n, &o).unwrap();
    let mine: Vec<&Vec<f64>> = rows
        .iter()
        .filter(|r| r[0] == 1. && r[1] as usize == index)
        .collect();
    let last = mine.last().unwrap()[2] as usize;
    let (mut worst, mut count) = (0f64, 0);
    for step in 0..=last {
        let at: Vec<&&Vec<f64>> = mine.iter().filter(|r| r[2] as usize == step).collect();
        let time = step as f64 * 0.1;
        let states: Vec<BodyState> = if at.len() == n {
            at.iter()
                .map(|r| BodyState {
                    position: Vec3::new(r[5], r[6], r[7]),
                    rotation: Quat::new(r[8], r[9], r[10], r[11]),
                    velocity: Vec3::new(r[12], r[13], r[14]),
                    angular_velocity: Vec3::new(r[15], r[16], r[17]),
                })
                .collect()
        } else {
            motion(&model, n, time)
        };
        let out = model.evaluate(&states, time).ok_or("evaluation refused")?;
        for r in &at {
            let b = r[4] as usize;
            let got = [
                out[b].force.x,
                out[b].force.y,
                out[b].force.z,
                out[b].torque.x,
                out[b].torque.y,
                out[b].torque.z,
            ];
            let scale = r[18..24].iter().fold(1f64, |m, v| m.max(v.abs()));
            for (k, (g, e)) in got.iter().zip(&r[18..24]).enumerate() {
                worst = worst.max((g - e).abs() / scale);
                if (g - e).abs() > LOAD * scale {
                    return Err(format!(
                        "scene {index} step {step} body {b} load {k}: {g} vs {e}"
                    ));
                }
            }
            count += 1;
        }
    }
    Ok((worst, count))
}

/// The prescribed motion of the generator at `time` for the steps without a row.
fn motion(model: &HydroModel, n: usize, t: f64) -> Vec<BodyState> {
    (0..n)
        .map(|b| {
            let p = 0.7 * b as f64;
            let cg = model.equilibrium(b).unwrap();
            let angles = Vec3::new(
                0.05 * (0.9 * t + p).sin(),
                0.04 * (0.6 * t + 0.2 + p).sin(),
                0.1 * (0.3 * t).sin(),
            );
            BodyState {
                position: cg
                    + Vec3::new(
                        0.3 * (0.7 * t + p).sin(),
                        0.2 * (0.5 * t + 0.3).sin(),
                        0.5 * (1.1 * t + p).sin(),
                    ),
                rotation: Quat::from_cardan_xyz(angles).unwrap(),
                velocity: Vec3::new(
                    0.21 * (0.7 * t + p).cos(),
                    0.1 * (0.5 * t + 0.3).cos(),
                    0.55 * (1.1 * t + p).cos(),
                ),
                angular_velocity: Vec3::new(
                    0.045 * (0.9 * t + p).cos(),
                    0.024 * (0.6 * t + 0.2 + p).cos(),
                    0.03 * (0.3 * t).cos(),
                ),
            }
        })
        .collect()
}

#[test]
fn state_space_fits_match_chrono() {
    let rows = rows();
    let mut total = 0;
    for index in 0..3 {
        let (r2, k, n) = fits(&rows, index);
        println!("scene {index}: {n} fits, r2 {r2:.1e}, kernel {k:.1e}");
        total += n;
    }
    assert_eq!(total, rows.iter().filter(|r| r[0] == 0.).count());
}

#[test]
fn state_space_loads_match_chrono() {
    let rows = rows();
    for index in 0..3 {
        let (worst, n) = loads(&rows, index, true).unwrap();
        println!("scene {index}: {n} load samples, {worst:.1e}");
    }
}

#[test]
fn documented_threshold_drops_poor_fits() {
    let rows = rows();
    // Compiled: every fit; documented default: the fits with R² below 0.95 are dropped.
    for index in 0..3 {
        let all = rows
            .iter()
            .filter(|r| r[0] == 0. && r[1] as usize == index)
            .count();
        let good = rows
            .iter()
            .filter(|r| r[0] == 0. && r[1] as usize == index && r[5] >= 0.95)
            .count();
        for (quirks, expected) in [(true, all), (false, good)] {
            let (file, n, o) = scene(index, quirks);
            let model = HydroModel::new(&data(file, n), n, &o).unwrap();
            assert_eq!(
                model.state_space().unwrap().pairs.len(),
                expected,
                "scene {index}"
            );
        }
    }
    // The sphere fits all pass 0.95, so the default replays the reference; the OSWEC default does not.
    assert!(loads(&rows, 0, false).is_ok());
    assert!(loads(&rows, 2, false).is_err());
    // A stricter threshold keeps the heave kernel (R² 0.998) and drops the others.
    let (file, n, mut o) = scene(0, false);
    o.radiation.r2_threshold = 0.997;
    let model = HydroModel::new(&data(file, n), n, &o).unwrap();
    let pairs: Vec<(usize, usize)> = model
        .state_space()
        .unwrap()
        .pairs
        .iter()
        .map(|p| (p.i, p.j))
        .collect();
    assert_eq!(pairs, vec![(2, 2)]);
    // A threshold of 1 drops every fit; the model then has no radiation force.
    let (file, n, mut o) = scene(0, false);
    o.radiation.r2_threshold = 1.;
    let model = HydroModel::new(&data(file, n), n, &o).unwrap();
    assert!(model.state_space().unwrap().pairs.is_empty());
    // Out-of-range thresholds and orders fall back to 0.95 and 10, as the fitter resets them.
    for (threshold, order) in [(0., 0), (1.5, -3)] {
        let (file, n, mut o) = scene(0, false);
        o.radiation.r2_threshold = threshold;
        o.radiation.max_order = order;
        let model = HydroModel::new(&data(file, n), n, &o).unwrap();
        assert_eq!(model.state_space().unwrap().pairs.len(), 10);
    }
}

#[test]
fn state_space_follows_the_convolution() {
    // The two radiation forms differ by the fit, not by rounding: the Hankel fits of the sphere
    // (R² 0.995 to 0.998, the same modes as the C++) have frequency responses 5 % (heave) to
    // 30 % (surge, pitch at 0.3 rad/s) away from the transform of the RIRF table at the
    // frequencies of this motion, and the discrete update lags the convolution by part of a
    // step. Seen: 10.7 % of the peak radiation force at a step of 0.1 s, 8.5 % at 0.02 s. The
    // bound of 12 % checks that the state space carries the radiation force of the right size
    // and phase (a sign or factor error gives a gap of 100 % or more), not that it equals the
    // convolution.
    let d = data("sphere_5.0/sphere.h5", 1);
    let (_, _, ss) = scene(0, true);
    let mut conv = ss.clone();
    conv.radiation.method = RadiationMethod::RirfConvolution;
    let (mut a, mut b) = (
        HydroModel::new(&d, 1, &ss).unwrap(),
        HydroModel::new(&d, 1, &conv).unwrap(),
    );
    let mut still = HydroModel::new(&d, 1, &conv).unwrap();
    let (mut peak, mut gap) = (0f64, 0f64);
    for step in 0..300 {
        let t = step as f64 * 0.1;
        let s = motion(&a, 1, t);
        let mut rest = s.clone();
        rest[0].velocity = Vec3::ZERO;
        rest[0].angular_velocity = Vec3::ZERO;
        let (fa, fb, f0) = (
            a.evaluate(&s, t).unwrap()[0],
            b.evaluate(&s, t).unwrap()[0],
            still.evaluate(&rest, t).unwrap()[0],
        );
        let rad = fb.force - f0.force;
        peak = peak.max(rad.norm());
        gap = gap.max((fa.force - fb.force).norm());
    }
    assert!(peak > 1e4, "{peak}");
    assert!(gap < 0.12 * peak, "{gap} vs {peak}");
    assert!(
        gap > 1e-6 * peak,
        "the two methods are not the same computation"
    );
}

#[test]
fn invalid_state_space_options_are_refused() {
    let d = data("sphere_5.0/sphere.h5", 1);
    let (_, _, base) = scene(0, false);
    let mut bad = Vec::new();
    for (order, hankel, samples) in [
        (33, 200, 50),
        (10, 0, 50),
        (10, -5, 50),
        (10, 200, 0),
        (10, 200, -1),
    ] {
        let mut o = base.clone();
        o.radiation.max_order = order;
        o.radiation.max_hankel_size = hankel;
        o.radiation.r2_num_samples = samples;
        bad.push(o);
    }
    let mut smooth = base.clone();
    smooth.radiation.smoothing_type = "sg".into();
    bad.push(smooth);
    let mut taper = base.clone();
    taper.radiation.taper_enabled = true;
    bad.push(taper);
    for o in &bad {
        assert!(HydroModel::new(&d, 1, o).is_err());
    }
    // The largest accepted order is fitted; the work limit refuses large Hankel sizes.
    let mut o = base.clone();
    o.radiation.max_order = 32;
    o.radiation.max_hankel_size = 80;
    assert!(HydroModel::new(&d, 1, &o).is_ok());
    let mut o = base.clone();
    o.radiation.max_hankel_size = 2000;
    assert!(HydroModel::new(&data("oswec/oswec.h5", 2), 2, &o).is_err());
    // A reset clears the mode states: the replay repeats.
    let (file, n, o) = scene(1, true);
    let mut model = HydroModel::new(&data(file, n), n, &o).unwrap();
    let s = motion(&model, n, 0.);
    let first = model.evaluate(&s, 0.).unwrap();
    let second = model.evaluate(&s, 0.1).unwrap();
    model.reset();
    assert_eq!(model.evaluate(&s, 0.).unwrap(), first);
    assert_eq!(model.evaluate(&s, 0.1).unwrap(), second);
    // A repeated time is refused with the mode states unchanged.
    assert!(model.evaluate(&s, 0.1).is_none());
    let third = model.evaluate(&s, 0.2).unwrap();
    model.reset();
    model.evaluate(&s, 0.).unwrap();
    model.evaluate(&s, 0.1).unwrap();
    assert_eq!(model.evaluate(&s, 0.2).unwrap(), third);
}

#[test]
fn modes_integrate_the_fitted_kernels() {
    // Independent of the C++: the force of the state space equals the convolution of the fitted
    // kernels K(t) = Σ e^{-αt} (h_c cos ωt + h_s sin ωt) with the velocity held over each step
    // at its value at the step end (the first step spans the 1 ms of the first evaluation).
    // The convolution is integrated by Simpson's rule on 64 panels per step; agreement to 1e-9
    // of the peak force checks the exact integration of every mode, real and oscillating.
    let (file, n, o) = scene(0, true);
    let model = HydroModel::new(&data(file, n), n, &o).unwrap();
    let mut ss = model.state_space().unwrap().clone();
    let velocity = |t: f64| -> Vec<f64> {
        (0..6)
            .map(|j| (0.2 + 0.1 * j as f64) * (1.1 * t + 0.3 * j as f64).cos())
            .collect()
    };
    let kernel = |pair: &chrono_rs::tdpf::state_space::Pair, t: f64| -> f64 {
        pair.modes
            .iter()
            .map(|m| {
                (-m.alpha * t).exp() * (m.h_c * (m.omega * t).cos() + m.h_s * (m.omega * t).sin())
            })
            .sum()
    };
    let dt = 0.1;
    // Step k covers [start(k), k dt] with the velocity of time k dt.
    let start = |k: usize| if k == 0 { -0.001 } else { (k as f64 - 1.) * dt };
    let (mut peak, mut worst) = (0f64, 0f64);
    for k in 0..60 {
        let t = k as f64 * dt;
        let (forces, states) = ss.compute(t, &velocity(t));
        ss.commit(t, states);
        let mut expected = [0.; 6];
        for pair in &ss.pairs {
            let mut sum = 0.;
            for step in 0..=k {
                let (a, b) = (start(step), step as f64 * dt);
                let v = velocity(b)[pair.j];
                let panels = 64;
                let h = (b - a) / panels as f64;
                let f = |s: f64| kernel(pair, t - s);
                let mut s = f(a) + f(b);
                for p in 1..panels {
                    s += f(a + p as f64 * h) * if p % 2 == 1 { 4. } else { 2. };
                }
                sum += v * s * h / 3.;
            }
            // compute returns Σ h z; the hydrodynamic model subtracts it from the loads.
            expected[pair.i] += sum;
        }
        for i in 0..6 {
            peak = peak.max(expected[i].abs());
            worst = worst.max((forces[i] - expected[i]).abs());
        }
    }
    assert!(peak > 1e3, "{peak}");
    assert!(worst <= 1e-9 * peak, "{worst} vs {peak}");
}
