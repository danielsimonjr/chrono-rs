//! Single-axis replay of the original SEA-Stack kernels and Chrono_core.
//! Regenerate the reference with src/tests/rust/tdpf-heave.sh.
use chrono_rs::tdpf::{Heave, HeaveConfig, HeaveModel};
use std::f64::consts::{PI, TAU};

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} vs {expected} (tolerance {tolerance})"
    );
}

#[test]
fn guided_waves_free_decay_and_ramped_excitation() {
    let mut rows = include_str!("tdpf-heave.csv").lines().map(|line| {
        line.split(',')
            .map(|v| v.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    });
    let cases = [
        HeaveConfig::default(),
        HeaveConfig {
            amplitude: 0.,
            damping: 0.,
            position: -1.,
            ..Default::default()
        },
        HeaveConfig {
            amplitude: 1.15,
            period: 7.3,
            phase: 0.37,
            ramp_duration: 1.25,
            velocity: -0.12,
            ..Default::default()
        },
    ];
    for (scene, config) in cases.into_iter().enumerate() {
        let mut body = Heave::new(HeaveModel::sphere_5m(), config).unwrap();
        near(body.model().added_mass, 130876.8, 1e-9);
        let (steps, dt) = if scene == 2 {
            (750usize, 0.024)
        } else {
            (6667, 0.015)
        };
        let (mut mean, mut cosine, mut sine) = (0., 0., 0.);
        for i in 1..=steps {
            let previous = body.state();
            let step = body.step(dt).unwrap();
            assert_eq!(step.start, previous);
            assert_eq!(step.end, body.state());
            let z = step.end.position;
            if scene == 0 && i > steps - 1000 {
                let theta = TAU / config.period * step.end.time;
                mean += z;
                cosine += z * theta.cos();
                sine += z * theta.sin();
            }
            if i > 8 && !i.is_multiple_of(50) && i != steps {
                continue;
            }
            let row = rows.next().unwrap();
            let harmonics = scene == 0 && i == steps;
            assert_eq!(row.len(), if harmonics { 14 } else { 11 });
            assert_eq!(row[..2], [scene as f64, i as f64]);
            near(step.end.time, row[2], 1e-11);
            near(z, row[3], 1e-11);
            near(step.end.velocity, row[4], 1e-11);
            near(step.elevation, row[5], 1e-11);
            near(step.hydrostatic, row[6], 1e-6);
            near(step.radiation, row[7], 1e-6);
            near(step.excitation, row[8], 1e-6);
            near(step.damping, row[9], 1e-6);
            near(step.acceleration, row[10], 1e-11);
            if harmonics {
                let prediction = body.regular_response(dt).unwrap();
                near(prediction.mean, row[11], 1e-10);
                near(prediction.amplitude, row[12], 1e-10);
                near(prediction.lag, row[13], 1e-10);
                near(mean / 1000., row[11], 1e-11);
                near(cosine.hypot(sine) / 500., row[12], 1e-11);
                near(sine.atan2(cosine), row[13], 1e-11);
            }
        }
    }
    assert!(rows.next().is_none());
}

fn simple_model() -> HeaveModel {
    HeaveModel {
        buoyancy: 0.,
        stiffness: 0.,
        reference_z: 0.,
        added_mass: 1.,
        excitation: vec![[1., 2., PI - 0.1], [3., 2., -PI + 0.1]],
        radiation: vec![[0., 4.], [0.5, 2.], [2., -1.]],
    }
}

#[test]
fn wrapped_phase_and_interpolated_velocity_history() {
    let model = simple_model();
    // Cartesian interpolation across the phase cut must keep the sign.
    let [re, im] = model.excitation_transfer(2.).unwrap();
    near(re, -2. * 0.1f64.cos(), 1e-14);
    near(im, 0., 1e-14);
    assert_eq!(model.excitation_transfer(0.), model.excitation_transfer(1.));
    assert_eq!(
        model.excitation_transfer(35.),
        model.excitation_transfer(3.)
    );
    let mut body = Heave::new(
        model,
        HeaveConfig {
            mass: 1.,
            gravity: 2.,
            velocity: 1.,
            damping: 0.,
            amplitude: 0.,
            position: 0.,
            ..Default::default()
        },
    )
    .unwrap();
    let first = body.step(1.).unwrap();
    assert_eq!(first.radiation, 0.);
    assert_eq!(first.end.velocity, 2.);
    let mut clean = body.clone();
    for dt in [-1., 0., f64::NAN, f64::INFINITY, f64::MAX] {
        assert!(body.step(dt).is_none());
        assert_eq!(body.state(), first.end);
    }
    // At t=1 velocities for lags 0 and 0.5 are 2 and 1.5. Lag 2 has
    // no history yet. Trapezoid widths 0.25, 1 and 0.75 stay unchanged.
    let second = body.step(1.).unwrap();
    assert_eq!(second, clean.step(1.).unwrap());
    assert_eq!(second.radiation, -5.);
    assert_eq!(second.end.velocity, 0.5);
    assert_eq!(body.step(0.25).unwrap().radiation, -2.25);
    body.reset();
    assert_eq!(first, body.step(1.).unwrap());
}

#[test]
fn reject_nonphysical_inputs_before_advancing() {
    for config in [
        HeaveConfig {
            mass: 0.,
            ..Default::default()
        },
        HeaveConfig {
            amplitude: -1.,
            ..Default::default()
        },
        HeaveConfig {
            period: 0.,
            ..Default::default()
        },
        HeaveConfig {
            position: f64::NAN,
            ..Default::default()
        },
        HeaveConfig {
            phase: f64::INFINITY,
            ..Default::default()
        },
        HeaveConfig {
            ramp_duration: -0.5,
            ..Default::default()
        },
    ] {
        assert!(Heave::new(simple_model(), config).is_none());
    }
    for model in [
        HeaveModel {
            added_mass: -1.,
            ..simple_model()
        },
        HeaveModel {
            excitation: vec![],
            ..simple_model()
        },
        HeaveModel {
            excitation: vec![[2., 1., 0.], [2., 1., 1.]],
            ..simple_model()
        },
        HeaveModel {
            radiation: vec![[0., 1.]],
            ..simple_model()
        },
        HeaveModel {
            radiation: vec![[1., 1.], [2., 1.]],
            ..simple_model()
        },
        HeaveModel {
            radiation: vec![[0., 1.], [0., -1.]],
            ..simple_model()
        },
        HeaveModel {
            radiation: vec![[0., 1.], [2., f64::NAN]],
            ..simple_model()
        },
    ] {
        assert!(Heave::new(model, HeaveConfig::default()).is_none());
    }
}

#[test]
fn quarter_cycle_response_includes_velocity_discretization() {
    // At four samples per cycle the discrete acceleration multiplier is
    // -2 and the velocity multiplier 1-i. Dynamic stiffness is 10-i.
    let model = HeaveModel {
        reference_z: 1.,
        buoyancy: 30.,
        stiffness: 15.,
        added_mass: 1.,
        excitation: vec![[1., 4., 0.]],
        radiation: vec![],
    };
    let config = HeaveConfig {
        mass: 2.,
        gravity: 0.,
        damping: 1.,
        amplitude: 2.,
        period: 4.,
        ..Default::default()
    };
    let body = Heave::new(model, config).unwrap();
    let response = body.regular_response(1.).unwrap();
    near(response.mean, 3., 1e-14);
    near(response.amplitude, 8. / 101f64.sqrt(), 1e-14);
    near(response.lag, 0.1f64.atan(), 1e-14);
    assert!(body.regular_response(2.).is_none());
    assert!(body.regular_response(f64::NAN).is_none());
}

#[test]
fn harmonic_solver_observes_sampling_and_history_bounds() {
    let body = Heave::new(
        HeaveModel::sphere_5m(),
        HeaveConfig {
            period: 0.33,
            ..Default::default()
        },
    )
    .unwrap();
    // omega * 0.165 rounds below pi even though there are only two samples.
    assert!(body.regular_response(0.165).is_none());
    assert!(body.regular_response(0.164).is_some());
    // The 15 s radiation kernel needs the current sample plus one previous
    // sample for each delay interval, including a partial last interval.
    assert!(body.regular_response(15. / 99_999.).is_some());
    assert!(body.regular_response(15. / 99_999.5).is_none());
}
