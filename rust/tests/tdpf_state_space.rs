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
        2 => ("oswec/oswec.h5", 2, o),
        _ => {
            o.radiation.max_hankel_size = 500;
            o.radiation.r2_num_samples = 800;
            ("sphere_5.0/sphere.h5", 1, o)
        }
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
    for index in 0..4 {
        let (r2, k, n) = fits(&rows, index);
        println!("scene {index}: {n} fits, r2 {r2:.1e}, kernel {k:.1e}");
        total += n;
    }
    assert_eq!(total, rows.iter().filter(|r| r[0] == 0.).count());
}

#[test]
fn state_space_loads_match_chrono() {
    let rows = rows();
    for index in 0..4 {
        let (worst, n) = loads(&rows, index, true).unwrap();
        println!("scene {index}: {n} load samples, {worst:.1e}");
    }
}

/// The synthetic kernels of the generator (event 2): case = 3 kernel + option.
fn synthetic(case: usize) -> (Vec<f64>, usize, usize) {
    let k: Vec<f64> = (0..301)
        .map(|i| {
            let t = i as f64 * 0.05;
            match case / 3 {
                0 => 3. * (-0.8 * t).exp(),
                1 => (-0.3 * t).exp() * (1.7 * t).cos(),
                _ => {
                    (-0.5 * t).exp() * ((2.3 * t).cos() + 0.4 * (2.3 * t).sin())
                        + 0.7 * (-0.2 * t).exp() * (0.6 * t).cos()
                        - 0.2 * (-2. * t).exp()
                }
            }
        })
        .collect();
    let (hankel, samples) = [(120, 50), (500, 1000), (40, 7)][case % 3];
    (k, hankel, samples)
}

/// RadiationStateSpaceFitter::FitKernel on synthetic kernels: the singular-value cutoff, a
/// Hankel size above the sample count and R² subsamples above it (clamped to the 301 samples)
/// and below it (every 43rd sample).
#[test]
fn synthetic_fits_match_chrono() {
    let rows = rows();
    let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 2.).collect();
    assert_eq!(mine.len(), 9);
    let mut worst = (0f64, 0f64);
    for row in mine {
        let case = row[1] as usize;
        let (k, hankel, samples) = synthetic(case);
        let fit = fit_kernel(&k, 0.05, 10, hankel, samples).unwrap();
        assert_eq!(fit.order, row[2] as usize, "case {case}: order");
        worst.0 = worst.0.max((fit.r2 - row[3]).abs());
        assert!(
            (fit.r2 - row[3]).abs() <= R2,
            "case {case}: r2 {} vs {}",
            fit.r2,
            row[3]
        );
        let scale = k.iter().fold(0f64, |m, v| m.max(v.abs()));
        for (time, expected) in [0., 0.3, 1., 2.5, 6.].iter().zip(&row[4..9]) {
            let got = fit.kernel(*time).unwrap();
            worst.1 = worst.1.max((got - expected).abs() / scale);
            assert!(
                (got - expected).abs() <= KERNEL * scale,
                "case {case} t {time}: {got} vs {expected}"
            );
        }
    }
    println!("synthetic fits: r2 {:.1e}, kernel {:.1e}", worst.0, worst.1);
}

#[test]
fn threshold_keeps_every_fit() {
    // ChTdpfStateSpaceOptions::r2_threshold (radiation_types.h:103) is documented as the minimum
    // R² for acceptance, but the same comment says the fitter keeps the best R² of all orders,
    // and the fitter only validates the value. A dropped pair would carry no radiation load at
    // all, which is worse than a poor fit, so the threshold never drops a pair, as compiled.
    let rows = rows();
    for index in 0..3 {
        let all = rows
            .iter()
            .filter(|r| r[0] == 0. && r[1] as usize == index)
            .count();
        for quirks in [false, true] {
            let (file, n, o) = scene(index, quirks);
            let model = HydroModel::new(&data(file, n), n, &o).unwrap();
            assert_eq!(
                model.state_space().unwrap().pairs.len(),
                all,
                "scene {index}"
            );
        }
    }
    // The OSWEC has fits below 0.95; the default still replays the reference.
    assert!(rows.iter().any(|r| r[0] == 0. && r[1] == 2. && r[5] < 0.95));
    for index in 0..3 {
        let (err, count) = loads(&rows, index, false).unwrap();
        assert!(count > 0 && err <= LOAD, "scene {index}: {err}");
    }
    // A threshold of 1 or outside (0, 1] changes nothing.
    for (threshold, order) in [(1., 10), (0., 0), (1.5, -3)] {
        let (file, n, mut o) = scene(0, false);
        o.radiation.r2_threshold = threshold;
        o.radiation.max_order = order;
        let model = HydroModel::new(&data(file, n), n, &o).unwrap();
        assert_eq!(model.state_space().unwrap().pairs.len(), 10);
    }
}

/// The radiation load of the first state-space evaluation after a reset, integrated in closed
/// form over `h` for the velocity held at `v` from zero mode states.
fn first_radiation(model: &HydroModel, v: &[f64], h: f64) -> Vec<f64> {
    let mut f = vec![0.; v.len()];
    for p in &model.state_space().unwrap().pairs {
        for m in &p.modes {
            let decay = (-m.alpha * h).exp();
            if m.omega == 0. {
                f[p.i] -= m.h_c * (1. - decay) / m.alpha * v[p.j];
            } else {
                let (c, s) = ((m.omega * h).cos(), (m.omega * h).sin());
                let d = m.alpha * m.alpha + m.omega * m.omega;
                let int_cos = (m.alpha - decay * (m.alpha * c - m.omega * s)) / d;
                let int_sin = (m.omega - decay * (m.omega * c + m.alpha * s)) / d;
                f[p.i] -= (m.h_c * int_cos + m.h_s * int_sin) * v[p.j];
            }
        }
    }
    f
}

#[test]
fn first_evaluation_integrates_over_the_step() {
    // Declared before the comparison: 1e-12 of the largest radiation load (closed form, the
    // same operations in another order).
    const TOL: f64 = 1e-12;
    let d = data("sphere_5.0/sphere.h5", 1);
    let v = [0.3, -0.2, 0.5, 0.04, -0.03, 0.02];
    for (quirks, h, expected_dt) in [(false, 0.1, 0.1), (false, 0.02, 0.02), (true, 0.1, 0.001)] {
        let (_, _, o) = scene(0, quirks);
        let mut model = HydroModel::new(&d, 1, &o).unwrap();
        let mut still = model.clone();
        let cg = model.equilibrium(0).unwrap();
        let state = |v: &[f64]| BodyState {
            position: cg,
            rotation: Quat::IDENTITY,
            velocity: Vec3::new(v[0], v[1], v[2]),
            angular_velocity: Vec3::new(v[3], v[4], v[5]),
        };
        assert!(model.set_step(h) && still.set_step(h));
        let with = model.evaluate(&[state(&v)], 0.).unwrap()[0];
        let without = still.evaluate(&[state(&[0.; 6])], 0.).unwrap()[0];
        let got = [
            with.force.x - without.force.x,
            with.force.y - without.force.y,
            with.force.z - without.force.z,
            with.torque.x - without.torque.x,
            with.torque.y - without.torque.y,
            with.torque.z - without.torque.z,
        ];
        let want = first_radiation(&model, &v, expected_dt);
        let scale = want.iter().fold(0f64, |m, x| m.max(x.abs()));
        assert!(scale > 1., "{scale}");
        for (g, w) in got.iter().zip(&want) {
            assert!(
                (g - w).abs() <= TOL * scale,
                "quirks {quirks} h {h}: {g} vs {w}"
            );
        }
        // After a reset the given step still applies; an invalid step is refused unchanged.
        assert!(!model.set_step(0.) && !model.set_step(f64::NAN) && !model.set_step(-1.));
        model.reset();
        still.reset();
        let again = model.evaluate(&[state(&v)], 0.).unwrap()[0];
        assert_eq!(again, with);
    }
}

/// Largest gap between the state-space and the convolution radiation force of the 5 m sphere
/// under the prescribed motion, over 30 s at step `dt`, relative to the peak radiation force.
fn gap_to_convolution(max_hankel_size: i32, dt: f64) -> f64 {
    let d = data("sphere_5.0/sphere.h5", 1);
    let (_, _, mut ss) = scene(0, true);
    ss.radiation.max_hankel_size = max_hankel_size;
    let mut conv = ss.clone();
    conv.radiation.method = RadiationMethod::RirfConvolution;
    let (mut a, mut b) = (
        HydroModel::new(&d, 1, &ss).unwrap(),
        HydroModel::new(&d, 1, &conv).unwrap(),
    );
    let mut still = HydroModel::new(&d, 1, &conv).unwrap();
    let (mut peak, mut gap) = (0f64, 0f64);
    for step in 0..(30. / dt).round() as usize {
        let t = step as f64 * dt;
        let s = motion(&a, 1, t);
        let mut rest = s.clone();
        rest[0].velocity = Vec3::ZERO;
        rest[0].angular_velocity = Vec3::ZERO;
        let (fa, fb, f0) = (
            a.evaluate(&s, t).unwrap()[0],
            b.evaluate(&s, t).unwrap()[0],
            still.evaluate(&rest, t).unwrap()[0],
        );
        peak = peak.max((fb.force - f0.force).norm());
        gap = gap.max((fa.force - fb.force).norm());
    }
    assert!(peak > 1e4, "{peak}");
    gap / peak
}

#[test]
fn state_space_follows_the_convolution() {
    // The gap has two parts. The fit: the default max_hankel_size of 200 uses only the first
    // 400 of the 1001 RIRF samples (6 of 15 s), and the fitted kernels then miss the tail. The
    // step: each update holds the velocity of the end of the step over the whole step. Measured
    // gaps (fraction of the peak radiation force), against which the bounds are set:
    //   max_hankel_size 200: 0.1067 at dt 0.1 s, 0.0848 at dt 0.02 s (max_order 10 to 32 and
    //                        r2_num_samples 50 or 1001 change the third digit only);
    //   max_hankel_size 400: 0.0516 at dt 0.1 s, 0.0107 at dt 0.02 s (500 and 700: the same).
    // A sign or factor error gives a gap of 100 % or more.
    let gaps = [
        (200, 0.1, 0.11),
        (200, 0.02, 0.09),
        (400, 0.1, 0.055),
        (400, 0.02, 0.012),
    ];
    for (hankel, dt, bound) in gaps {
        let gap = gap_to_convolution(hankel, dt);
        assert!(gap < bound, "hankel {hankel} dt {dt}: {gap}");
        assert!(gap > 1e-4, "the two methods are not the same computation");
    }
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
    // Each kernel is bounded on its own: max_hankel_size 500 (the SEA-Stack guide) passes for
    // the hundred OSWEC kernels as for the ten of the sphere (scene 3, and the Wasm replay
    // fits the OSWEC), while order 32 on a Hankel matrix of 500 with 200 R² samples is refused before any fit.
    // The OSWEC kernels have 1001 samples, the sphere's 501.
    use chrono_rs::tdpf::state_space::{fit_work, MAX_KERNEL_FIT_WORK};
    let oswec = data("oswec/oswec.h5", 2);
    let steps = oswec.bodies[0].rirf_time.len();
    assert_eq!(steps, 1001);
    assert!(fit_work(steps, 10, 500, 50) <= MAX_KERNEL_FIT_WORK);
    assert!(fit_work(steps, 10, 500, 800) <= MAX_KERNEL_FIT_WORK);
    assert!(fit_work(steps, 32, 500, 200) > MAX_KERNEL_FIT_WORK);
    // The whole 1000 × 1000 Hankel matrix is above the bound.
    assert!(fit_work(steps, 10, 2000, 50) > MAX_KERNEL_FIT_WORK);
    assert_eq!(
        fit_work(steps, 10, 120, 50),
        3. * 120f64.powi(3) + 10. * 50. * 30. * 1000.
    );
    // All fits together are bounded too: a Hankel matrix of 700 is within the bound of one
    // kernel but not for the 144 OSWEC kernels; the 10 sphere kernels pass.
    use chrono_rs::tdpf::state_space::MAX_FIT_WORK;
    assert!(fit_work(steps, 10, 700, 50) <= MAX_KERNEL_FIT_WORK);
    assert!(144. * fit_work(steps, 10, 700, 50) > MAX_FIT_WORK);
    assert!(144. * fit_work(steps, 10, 500, 50) <= MAX_FIT_WORK);
    let mut o = base.clone();
    o.radiation.max_hankel_size = 700;
    let err = HydroModel::new(&oswec, 2, &o).unwrap_err();
    assert!(err.contains("144 kernels"), "{err}");
    for file in [("sphere_5.0/sphere.h5", 1), ("oswec/oswec.h5", 2)] {
        let mut o = base.clone();
        o.radiation.max_order = 32;
        o.radiation.max_hankel_size = 500;
        o.radiation.r2_num_samples = 200;
        let err = HydroModel::new(&data(file.0, file.1), file.1, &o).unwrap_err();
        assert!(err.contains("one kernel"), "{err}");
    }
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
        let (forces, states) = ss.compute(t, &velocity(t), 0.001);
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

#[test]
fn fast_poles_keep_their_modes() {
    // Eigen's real EigenSolver returns exact conjugate pairs and exactly real eigenvalues, so
    // the compiled model keeps every stable pole. A fit of a short RIRF spacing has poles of
    // large magnitude; each must stay a mode here too, with the kernel of the realization.
    use chrono_rs::tdpf::state_space::{modes, Fit};
    let c = 0.6f64.cos();
    let s = 0.6f64.sin();
    // Orthogonal similarity: rotation about (1, 1, 1) / √3 by 0.6 rad.
    let k = 1. / 3f64.sqrt();
    let u = [k, k, k];
    let mut q = [[0.; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let cross = match (i, j) {
                (0, 1) => -u[2],
                (0, 2) => u[1],
                (1, 0) => u[2],
                (1, 2) => -u[0],
                (2, 0) => -u[1],
                (2, 1) => u[0],
                _ => 0.,
            };
            q[i][j] = c * f64::from(i == j) + (1. - c) * u[i] * u[j] + s * cross;
        }
    }
    for scale in [1., 1e3, 1e5, 1e7] {
        let d = [[-0.8, 3.1, 0.], [-3.1, -0.8, 0.], [0., 0., -1.7]];
        let mut a = vec![0.; 9];
        for i in 0..3 {
            for j in 0..3 {
                a[i * 3 + j] = scale
                    * (0..3)
                        .flat_map(|l| (0..3).map(move |m| (l, m)))
                        .map(|(l, m)| q[i][l] * d[l][m] * q[j][m])
                        .sum::<f64>();
            }
        }
        let fit = Fit {
            order: 3,
            r2: 1.,
            a,
            b: vec![0.7, -0.2, 1.1],
            c: vec![0.4, 0.9, -0.3],
            d: 0.,
        };
        let m = modes(&fit).unwrap();
        assert_eq!(m.len(), 2, "scale {scale}: {m:?}");
        assert_eq!(
            m.iter().filter(|x| x.omega == 0.).count(),
            1,
            "scale {scale}"
        );
        for t in [0., 0.2 / scale, 1. / scale] {
            let from_modes: f64 = m
                .iter()
                .map(|x| {
                    (-x.alpha * t).exp()
                        * (x.h_c * (x.omega * t).cos() + x.h_s * (x.omega * t).sin())
                })
                .sum();
            let want = fit.kernel(t).unwrap();
            assert!(
                (from_modes - want).abs() <= 1e-9 * want.abs().max(1.),
                "scale {scale} t {t}: {from_modes} vs {want}"
            );
        }
    }
}
