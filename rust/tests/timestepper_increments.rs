//! The order of the state increments and of the end scatters of the Newton timesteppers, on a system whose positions are
//! not additive: ChState applies `X + V h + A c` as increments in turn (ChTimestepperImplicit.cpp:1004, :1075,
//! ChTimestepperHHT.cpp:99, :157), and ChTimestepperEulerImplicit and ChTimestepperTrapezoidal scatter the acceleration
//! before the end state (ChTimestepperImplicit.cpp:499-506, :830-837).
use chrono_rs::{
    linear::LinearError,
    timestepper::{Correction, Integrable, Timestepper, TimestepperKind},
};

/// One coordinate with the increment `x ⊕ d = x + d + x d`, a mass of 2 kg and a constant force of 3 N. The calls that
/// end a step are logged.
#[derive(Default)]
struct Multiplicative {
    x: f64,
    v: f64,
    a: f64,
    t: f64,
    log: Vec<&'static str>,
    multiplier_guesses: Option<Vec<f64>>,
}

fn increment(x: f64, d: f64) -> f64 {
    x + d + x * d
}

impl Integrable for Multiplicative {
    fn num_positions(&self) -> usize {
        1
    }
    fn num_velocities(&self) -> usize {
        1
    }
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        (x[0], v[0]) = (self.x, self.v);
        self.t
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, full: bool) {
        (self.x, self.v, self.t) = (x[0], v[0], time);
        self.log.push(if full { "state" } else { "trial" });
    }
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        a[0] = self.a;
    }
    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        self.a = a[0];
        self.log.push("acceleration");
    }
    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        r[0] += 3. * c;
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        r[0] += 2. * w[0] * c;
    }
    fn num_constraints(&self) -> usize {
        usize::from(self.multiplier_guesses.is_some())
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        // In the callback probe, leave the velocity residual for a second Newton solve.
        if let Some(guesses) = &mut self.multiplier_guesses {
            guesses.push(l[0]);
            if guesses.len() % 2 == 1 {
                l[0] = 0.25;
                dv[0] = 0.;
                return Ok(());
            }
            l[0] = 0.;
        }
        dv[0] = system.residual[0] / (2. * system.factors[0]);
        Ok(())
    }
    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        x_new[0] = increment(x[0], dx[0]);
    }
}

fn system() -> Multiplicative {
    Multiplicative {
        x: 0.3,
        v: 0.7,
        a: 1.5,
        ..Default::default()
    }
}

#[test]
fn newmark_and_hht_apply_the_increments_in_turn() {
    let h = 0.1;
    for kind in [
        TimestepperKind::Newmark {
            gamma: 0.6,
            beta: 0.3,
        },
        TimestepperKind::Hht { alpha: -0.2 },
    ] {
        let (gamma, beta) = match kind {
            TimestepperKind::Hht { alpha } => {
                ((1. - 2. * alpha) / 2., (1. - alpha) * (1. - alpha) / 4.)
            }
            _ => (0.6, 0.3),
        };
        let mut stepper = Timestepper::new(kind, system()).unwrap();
        stepper.advance(h).unwrap();
        let end = stepper.integrable();
        // The constant force gives the converged acceleration 3 / 2.
        assert!((end.a - 1.5).abs() < 1e-12, "{kind:?}: {}", end.a);
        let chained = increment(
            increment(increment(0.3, 0.7 * h), 1.5 * (h * h * (0.5 - beta))),
            end.a * (h * h * beta),
        );
        let summed = increment(
            0.3,
            0.7 * h + 1.5 * (h * h * (0.5 - beta)) + end.a * (h * h * beta),
        );
        assert!((chained - summed).abs() > 1e-6);
        assert!(
            (end.x - chained).abs() < 1e-15,
            "{kind:?}: {} vs {chained}",
            end.x
        );
        assert!((end.v - (0.7 + 1.5 * h * (1. - gamma) + end.a * h * gamma)).abs() < 1e-15);
    }
}

#[test]
fn euler_and_trapezoidal_scatter_the_acceleration_first() {
    for (kind, first) in [
        (TimestepperKind::EulerImplicit, true),
        (TimestepperKind::Trapezoidal, true),
        (
            TimestepperKind::Newmark {
                gamma: 0.6,
                beta: 0.3,
            },
            false,
        ),
        (TimestepperKind::EulerImplicitLinearized, false),
        (TimestepperKind::TrapezoidalLinearized, false),
        (TimestepperKind::Hht { alpha: -0.2 }, false),
    ] {
        let mut stepper = Timestepper::new(kind, system()).unwrap();
        stepper.advance(0.1).unwrap();
        let log = &stepper.integrable().log;
        let end: Vec<_> = log.iter().copied().filter(|&c| c != "trial").collect();
        let expected = if first {
            ["acceleration", "state"]
        } else {
            ["state", "acceleration"]
        };
        assert_eq!(end[end.len() - 2..], expected, "{kind:?}: {log:?}");
    }
}

#[test]
fn implicit_euler_seeds_newton_with_impulses_and_reports_forces() {
    let mut probe = system();
    probe.multiplier_guesses = Some(Vec::new());
    let mut stepper = Timestepper::new(TimestepperKind::EulerImplicit, probe).unwrap();
    stepper.advance(0.125).unwrap();
    assert_eq!(stepper.lagrange_multipliers(), [2.]);
    stepper.advance(0.0625).unwrap();
    assert_eq!(stepper.lagrange_multipliers(), [4.]);
    // The probe returns 0.25 followed by zero on each step. Only the
    // accumulated reaction should depend on the step size.
    assert_eq!(
        stepper.integrable().multiplier_guesses.as_deref().unwrap(),
        [0., 0.25, 0., 0.25]
    );
}

#[test]
fn hht_seeds_substeps_but_resets_the_next_outer_step() {
    let mut probe = system();
    probe.multiplier_guesses = Some(Vec::new());
    let mut stepper = Timestepper::new(TimestepperKind::Hht { alpha: -0.2 }, probe).unwrap();
    // The mass and force balance at a = 1.5. Each substep accepts one
    // correction. The probe alternates nonzero and zero multipliers.
    stepper.set_internal_state(0.0625, 0).unwrap();
    stepper.advance(0.125).unwrap();
    stepper.advance(0.0625).unwrap();
    stepper.advance(0.0625).unwrap();
    assert_eq!(
        stepper.integrable().multiplier_guesses.as_deref().unwrap(),
        [0., 0.25, 0., 0.]
    );
}

#[test]
fn hht_retries_keep_the_correction_only_within_one_advance() {
    let mut probe = system();
    probe.a = 0.;
    probe.multiplier_guesses = Some(Vec::new());
    let mut stepper = Timestepper::new(TimestepperKind::Hht { alpha: -0.2 }, probe).unwrap();
    let mut controls = *stepper.controls();
    controls.max_iterations = 1;
    controls.max_trials = 2;
    stepper.set_controls(controls).unwrap();
    // The first residual does not balance. A single correction is
    // insufficient, so HHT retries at half the step before rolling back.
    for _ in 0..2 {
        assert!(matches!(
            stepper.advance(0.125),
            Err(chrono_rs::timestepper::StepError::MinimumStep(_))
        ));
        let state = stepper.integrable();
        assert_eq!((state.x, state.v, state.a, state.t), (0.3, 0.7, 0., 0.));
    }
    assert_eq!(
        stepper.integrable().multiplier_guesses.as_deref().unwrap(),
        [0., 0.25, 0., 0.25]
    );
}
