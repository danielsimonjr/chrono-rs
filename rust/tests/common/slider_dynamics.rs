use chrono_rs::{
    constrained_hht::{
        DynamicsMethod, ImplicitMethod, ImplicitSettings, NewmarkSettings, SliderAssembly,
        SliderJoint, SliderPendulum,
    },
    solver::ChronoPsor,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper, Projection},
};

pub fn method(id: usize) -> DynamicsMethod {
    let explicit = |method| ExplicitStepper {
        method,
        ..Default::default()
    };
    let implicit = ImplicitSettings {
        max_iterations: 8,
        relative_tolerance: 1e-5,
        state_tolerance: 1e-8,
        multiplier_tolerance: 2e-8,
        ..Default::default()
    };
    match id {
        0..=5 => DynamicsMethod::Explicit(explicit(
            [
                ExplicitMethod::EulerI,
                ExplicitMethod::EulerII,
                ExplicitMethod::SemiImplicitEuler,
                ExplicitMethod::RungeKutta,
                ExplicitMethod::Heun,
                ExplicitMethod::Leapfrog,
            ][id],
        )),
        6..=10 => DynamicsMethod::Implicit(
            [
                ImplicitMethod::Euler,
                ImplicitMethod::EulerLinearized,
                ImplicitMethod::EulerProjected,
                ImplicitMethod::Trapezoidal,
                ImplicitMethod::TrapezoidalLinearized,
            ][id - 6],
            implicit,
        ),
        11 => DynamicsMethod::Newmark(NewmarkSettings {
            gamma: 0.55,
            beta: 0.275,
            max_iterations: 8,
            relative_tolerance: 1e-5,
            state_tolerance: 1e-8,
            multiplier_tolerance: 2e-8,
            accept_terminated: true,
        }),
        12 => DynamicsMethod::Explicit(ExplicitStepper {
            method: ExplicitMethod::Heun,
            penalty: Some(ConstraintPenalty {
                damping: 3.5,
                ..Default::default()
            }),
        }),
        _ => DynamicsMethod::Projected(
            explicit(ExplicitMethod::RungeKutta),
            Projection {
                stabilization: 0.75,
                max_recovery_speed: 0.5,
                solver: ChronoPsor {
                    max_iterations: 6,
                    ..Default::default()
                },
            },
        ),
    }
}

pub fn setup(joint: SliderJoint) -> SliderAssembly {
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}
