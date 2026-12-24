//! Independent ParticipantCFD + Chrono_core HHT replay.
//! Regenerate with src/tests/rust/coupling-buoyancy.sh.
use chrono_rs::coupling::{Buoyancy, SphereDrop, SphereDropConfig};

fn near(actual: f64, reference: f64) {
    assert!(
        (actual - reference).abs() < 1e-12,
        "{actual} vs {reference}"
    );
}

#[test]
fn serial_explicit_loads_are_applied_in_the_same_window() {
    let mut rows = include_str!("coupling-buoyancy.csv").lines();
    for (id, config) in [
        SphereDropConfig::default(),
        SphereDropConfig {
            windows: 80,
            window_size: 0.0025,
            height: -0.2,
            velocity: 0.4,
            ..Default::default()
        },
    ]
    .into_iter()
    .enumerate()
    {
        let mut model = SphereDrop::new(config).unwrap();
        for window in 1..=config.windows {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            let initial = model.state();
            let sample = model
                .fluid()
                .sample(initial.height, initial.velocity)
                .unwrap();
            let exchange = model.trial().unwrap();
            assert_eq!(model.state(), initial);
            if window == 112 || window == 51 {
                // Reject and replay with both a replacement force and the
                // original fluid. No state or HHT history may leak through.
                assert!(model.reject());
                let alternate = model.trial_with_force(-20.).unwrap();
                assert_eq!(alternate.start, initial);
                assert_ne!(alternate.end, exchange.end);
                assert!(model.reject());
                assert_eq!(model.state(), initial);
                assert_eq!(model.trial(), Some(exchange));
            }
            assert_eq!(model.accept(), Some(exchange));
            let end = model.state();
            assert_eq!(exchange.start, initial);
            assert_eq!(exchange.end, end);
            assert_eq!(end.window, window);
            assert_eq!(exchange.force, sample.force);
            assert_eq!(exchange.solid_impulse, -exchange.fluid_impulse);
            let actual = [
                id as f64,
                window as f64,
                exchange.substeps as f64,
                initial.time,
                end.time,
                initial.height,
                initial.velocity,
                initial.acceleration,
                exchange.depth,
                exchange.force,
                exchange.solid_impulse,
                end.height,
                end.velocity,
                end.acceleration,
            ];
            assert_eq!(actual.len(), row.len());
            for (value, reference) in actual.into_iter().zip(row) {
                near(value, reference);
            }
            // The first HHT substep weights the old acceleration by 0.3.
            let history = 0.3
                * config.mass
                * config.solid_step.min(config.window_size)
                * (initial.acceleration - end.acceleration);
            let weight = config.mass * config.gravity * config.window_size;
            near(
                config.mass * (end.velocity - initial.velocity),
                weight + exchange.solid_impulse + history,
            );
        }
        let final_state = model.state();
        assert!(model.step().is_none());
        assert!(model.trial_with_force(0.).is_none());
        assert_eq!(model.state(), final_state);
    }
    assert!(rows.next().is_none());
}

#[test]
fn dry_partial_and_fully_submerged_forces() {
    let fluid = Buoyancy::default();
    let dry = fluid.sample(0.2, -2.).unwrap();
    near(dry.depth, -0.08);
    assert_eq!(dry.force, 0.);
    assert_eq!(fluid.sample(0.12, 3.).unwrap().force, 0.);
    let full = fluid.sample(-1., 0.).unwrap();
    near(full.depth, 0.24);
    near(
        full.force,
        1000. * 9.81 * (4. / 3.) * std::f64::consts::PI * 0.12_f64.powi(3),
    );
    let rising = fluid.sample(0., 2.).unwrap();
    let falling = fluid.sample(0., -2.).unwrap();
    near(rising.buoyancy, full.force / 2.);
    near(
        rising.drag,
        -0.5 * 0.47 * 1000. * 4. * std::f64::consts::PI * 0.12 * 0.12,
    );
    assert_eq!(falling.drag, -rising.drag);
    near(rising.force + falling.force, full.force);
}

#[test]
fn invalid_trials_and_settings_do_not_advance_the_clock() {
    for invalid in [
        SphereDropConfig {
            windows: 0,
            ..Default::default()
        },
        SphereDropConfig {
            window_size: 0.011,
            ..Default::default()
        },
        SphereDropConfig {
            solid_step: 1e-20,
            ..Default::default()
        },
        SphereDropConfig {
            mass: 0.,
            ..Default::default()
        },
        SphereDropConfig {
            fluid: Buoyancy {
                density: f64::NAN,
                ..Default::default()
            },
            ..Default::default()
        },
    ] {
        assert!(SphereDrop::new(invalid).is_none());
    }
    let mut model = SphereDrop::new(SphereDropConfig {
        mass: 0.5,
        ..Default::default()
    })
    .unwrap();
    let start = model.state();
    assert!(model.accept().is_none());
    assert!(!model.reject());
    assert!(model.trial_with_force(f64::NAN).is_none());
    assert!(model.trial_with_force(f64::MAX).is_none());
    let trial = model.trial().unwrap();
    assert!(model.step().is_none());
    assert!(model.trial_with_force(0.).is_none());
    assert_eq!(model.state(), start);
    assert_eq!(model.accept(), Some(trial));
    assert!(model.step().is_some());
}
