use chrono_rs::linear::LinearError;
use chrono_rs::nonlinear::{Network, Options, Spring, StepControl};

fn oscillator(alpha: f64) -> Network {
    let mut network = Network::new(
        vec![1.],
        vec![Spring {
            a: 0,
            b: None,
            stiffness: 30.,
            cubic: 1e5,
            damping: 0.5,
        }],
        Options {
            hht_alpha: alpha,
            tolerance: 1e-10,
            max_iterations: 4,
        },
    )
    .unwrap();
    network.initialize(&[0.], &[2.], &[0.]).unwrap();
    network
}

#[test]
fn hardening_spring_rejects_and_recovers_like_chrono() {
    let mut rows = include_str!("step-control.csv").lines();
    for alpha in [0., -0.2] {
        let mut net = oscillator(alpha);
        let mut control = StepControl {
            relative_tolerance: 1e-6,
            ..Default::default()
        };
        let mut reduced = false;
        let mut recovered = false;
        for _ in 0..64 {
            let expected: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(expected.len(), 8);
            let report = net.step_controlled(0.0625, &[0.], &mut control).unwrap();
            reduced |= report.rejected > 0;
            recovered |= reduced && report.accepted == 1;
            let s = net.state();
            assert_eq!(
                [
                    alpha,
                    s.time,
                    control.step_size,
                    control.successful_steps as f64,
                    report.iterations as f64
                ],
                [
                    expected[0],
                    expected[1],
                    expected[5],
                    expected[6],
                    expected[7]
                ]
            );
            for (&x, &y) in [s.displacement[0], s.velocity[0], s.acceleration[0]]
                .iter()
                .zip(&expected[2..5])
            {
                assert!((x - y).abs() < 1e-9, "at {}: {} vs {}", s.time, x, y);
            }
        }
        assert!(reduced && recovered);
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_interval_preserves_control_and_every_substep() {
    let mut net = oscillator(-0.2);
    let initial = net.state().clone();
    for mut control in [
        StepControl {
            max_attempts: 2,
            ..Default::default()
        },
        StepControl {
            min_step: 0.05,
            ..Default::default()
        },
    ] {
        let before = control;
        assert_eq!(
            net.step_controlled(0.0625, &[0.], &mut control),
            Err(LinearError::NoConvergence)
        );
        assert_eq!(net.state(), &initial);
        assert_eq!(control, before);
    }
    // A 20 ms proposal leaves a 5 ms tail in the first case, so the
    // controller splits the interval evenly. The longer tail in the
    // second case keeps the full first step. Check both load ramps.
    for (dt, first, load) in [(0.025, 0.0125, 0.5), (0.03125, 0.02, 0.64)] {
        let mut control = StepControl {
            step_size: 0.01,
            successful_steps: 5,
            ..Default::default()
        };
        let mut trial = net.clone();
        let report = trial.step_controlled(dt, &[1.], &mut control).unwrap();
        assert_eq!((report.accepted, report.rejected), (2, 0));
        assert_eq!(control.step_size, 0.02);
        assert_eq!(trial.state().time, dt);
        let mut manual = oscillator(-0.2);
        manual.step(first, &[load]).unwrap();
        manual.step(dt - first, &[1.]).unwrap();
        assert!((manual.state().displacement[0] - trial.state().displacement[0]).abs() < 1e-10);
    }
}

#[test]
fn integration_uses_elapsed_time_even_when_the_absolute_clock_rounds() {
    let mut net = Network::new(vec![1.], vec![], Options::default()).unwrap();
    let start = 2_f64.powi(52);
    net.step(start, &[0.]).unwrap();
    for h in [0., 0.35] {
        let mut trial = net.clone();
        let mut control = StepControl {
            step_size: h,
            ..Default::default()
        };
        let report = trial.step_controlled(1.4, &[1.], &mut control).unwrap();
        assert_eq!(report.accepted, if h == 0. { 1 } else { 4 });
        assert_eq!(trial.state().time, start + 1.);
        assert!((trial.state().velocity[0] - 0.7).abs() < 1e-14);
    }
}
