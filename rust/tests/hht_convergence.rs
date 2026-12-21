//! Generate with step-control.sh, slider-control.sh and slider-assembly.sh
//! in src/tests/rust, passing --convergence after the output directory.
use chrono_rs::{
    constrained_hht::{
        AdaptiveHht, Convergence, JacobianUpdate, SliderAssembly, SliderJoint, SliderPendulum,
    },
    nonlinear::{Network, Options, Spring, StepControl, StepPolicy},
};

fn check(model: &str, line: &str) {
    let columns: Vec<_> = line.split('\t').collect();
    assert_eq!(columns.len(), 13);
    let r: Vec<f64> = columns[..11].iter().map(|v| v.parse().unwrap()).collect();
    let id = r[0];
    let dt = r[1];
    let max_iterations = r[2] as usize;
    let policy = StepPolicy {
        enabled: r[3] != 0.,
        ..Default::default()
    };
    let mut control = StepControl {
        relative_tolerance: if max_iterations == 11 { 0.1 } else { 1e-5 },
        ..Default::default()
    };
    let settings = AdaptiveHht {
        alpha: if model == "assembly" { -0.2 } else { id },
        state_tolerance: 1e-8,
        multiplier_tolerance: if model == "assembly" { 1e-8 } else { 1e-6 },
        max_iterations,
    };
    let (work, check) = match model {
        "network" => {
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
                    hht_alpha: id,
                    tolerance: if policy.enabled { 1e-3 } else { 1e-10 },
                    max_iterations,
                },
            )
            .unwrap();
            network.initialize(&[0.], &[2.], &[0.]).unwrap();
            assert!(network.state().convergence.is_none());
            let report = network
                .step_with_policy(dt, &[0.], &mut control, policy)
                .unwrap();
            if dt == 0.25 && max_iterations == 7 {
                assert!(report.rejected > 0 && report.accepted > 1);
            }
            let final_check = network.state().convergence.unwrap();
            assert!(network.step_controlled(-1., &[0.], &mut control).is_err());
            assert_eq!(network.state().convergence, Some(final_check));
            network.initialize(&[0.], &[0.], &[0.]).unwrap();
            assert!(network.state().convergence.is_none());
            (report, final_check)
        }
        "slider" => {
            let model = SliderPendulum::default();
            let mut s = model.initial(0., 0.).unwrap();
            let trace = s
                .step_with_policy(
                    &model,
                    dt,
                    settings,
                    &mut control,
                    JacobianUpdate::EveryIteration,
                    policy,
                )
                .unwrap();
            (trace.report, trace.convergence)
        }
        "assembly" => {
            let joint = if id == 0. {
                SliderJoint::Lock
            } else {
                SliderJoint::Mate
            };
            let mut assembly =
                SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true)
                    .unwrap();
            assert!(assembly.convergence().is_none());
            let trace = assembly
                .step_with_policy(dt, 10., settings, &mut control, policy)
                .unwrap();
            assert!(assembly
                .step_controlled(dt, -1., settings, &mut control)
                .is_err());
            assert_eq!(assembly.convergence(), Some(trace.convergence));
            (trace.report, trace.convergence)
        }
        _ => unreachable!(),
    };
    assert_eq!([work.iterations as f64, work.terminated as f64], r[4..6]);
    assert_eq!(check.converged(), work.terminated == 0);
    let expected = Convergence {
        dynamics_residual: r[6],
        constraint_violation: r[7],
        state_wrms: r[8],
        multiplier_wrms: r[9],
        estimated_rate: Some(r[10]),
        absolute_tolerance: check.absolute_tolerance,
    };
    assert_eq!(check.residual_passed(), expected.residual_passed());
    assert_eq!(check.update_passed(), expected.update_passed());
    // Check both reports with the exact C++ inputs, including rounding.
    assert_eq!(expected.residual_test_report(), columns[11]);
    assert_eq!(expected.convergence_report(), columns[12]);
    for (i, (x, y)) in [
        check.dynamics_residual,
        check.constraint_violation,
        check.state_wrms,
        check.multiplier_wrms,
        check.estimated_rate.unwrap(),
    ]
    .into_iter()
    .zip(&r[6..11])
    .enumerate()
    {
        let tolerance = if i == 1 {
            1e-14
        } else {
            2e-9 * y.abs().max(1.)
        };
        assert!(
            (x - y).abs() < tolerance,
            "{model} {id} {dt} {max_iterations} field {i}: {x} vs {y}"
        );
    }
    // A constraint norm at the roundoff floor can be exactly zero for
    // one solver. Compare its absolute error above and all other text here.
    let rendered = if r[7] > 0. && r[7] < 1e-15 {
        Convergence {
            constraint_violation: r[7],
            ..check
        }
    } else {
        check
    };
    assert_eq!(rendered.residual_test_report(), columns[11]);
    assert_eq!(rendered.convergence_report(), columns[12]);
}

#[test]
fn cpp_norms_rates_and_reports() {
    for (model, text, n) in [
        ("network", include_str!("step-control-convergence.txt"), 36),
        ("slider", include_str!("slider-control-convergence.txt"), 16),
        (
            "assembly",
            include_str!("slider-assembly-convergence.txt"),
            8,
        ),
    ] {
        assert_eq!(text.lines().count(), n);
        for line in text.lines() {
            check(model, line);
        }
    }
}
