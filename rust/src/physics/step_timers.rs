//! The timers of `ChSystem` (`GetTimerStep` and its siblings, `GetRTF`), in s.
//!
//! A native caller gives the clock with [`System::set_clock`]. Where no function pointer can read one, as in Wasm,
//! [`System::timed_step`] stops at each reading. A reading changes nothing else in the step.
use super::{ContactManifold, Error, Hit, System};
use crate::timer::{run_now, Clock, TimedStep};
use crate::timestepper::Type;

/// The cumulative times of the last step, s. The parts are those of C++ as far as the steps agree: `setup` checks the
/// system and copies the state; `update` applies the loads (C++ skips this part, and leaves 0, where the end of the last
/// step has done it: without NSC contacts); `collision` holds the detection and the contact laws; and `advance` everything
/// after them: the rows of the problem (`jacobian`), its reduction by the stiff loads (`ls_setup`), the solve (`ls_solve`)
/// and the state of the end.
///
/// Another timestepper than the default one, and a system with shafts under [`System::timed_step`], have only `step` and
/// `advance`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepTimers {
    /// `GetTimerStep`.
    pub step: f64,
    /// `GetTimerAdvance`.
    pub advance: f64,
    /// `GetTimerLSsolve`.
    pub ls_solve: f64,
    /// `GetTimerLSsetup`.
    pub ls_setup: f64,
    /// `GetTimerJacobian`.
    pub jacobian: f64,
    /// `GetTimerCollision`.
    pub collision: f64,
    /// `GetTimerSetup`.
    pub setup: f64,
    /// `GetTimerUpdate`.
    pub update: f64,
}

/// The clock and the results of a [`System`].
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct StepTiming {
    clock: Option<fn() -> u64>,
    last: Phases,
    rtf: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum Phase {
    Setup,
    Loads,
    Collision,
    Jacobian,
    LsSetup,
    LsSolve,
    /// The reactions and the state of the end, a part of the advance without a timer of its own.
    Scatter,
    /// A whole step that is not timed in parts.
    Advance,
}

/// The time of each [`Phase`] of one step, ns.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Phases([u64; 8]);

impl Phases {
    fn timers(&self) -> StepTimers {
        let sum = |phases: &[Phase]| {
            let ns: u64 = phases.iter().map(|&p| self.0[p as usize]).sum();
            ns as f64 * 1e-9
        };
        use Phase::*;
        StepTimers {
            step: sum(&[
                Setup, Loads, Collision, Jacobian, LsSetup, LsSolve, Scatter, Advance,
            ]),
            advance: sum(&[Jacobian, LsSetup, LsSolve, Scatter, Advance]),
            ls_solve: sum(&[LsSolve]),
            ls_setup: sum(&[LsSetup]),
            jacobian: sum(&[Jacobian]),
            collision: sum(&[Collision]),
            setup: sum(&[Setup]),
            update: sum(&[Loads]),
        }
    }
}

/// The caller of a [`TimedStep`] ended it.
pub(crate) struct Cancelled;

impl From<Cancelled> for Error {
    // Not seen by a caller: a cancelled step gives no result.
    fn from(_: Cancelled) -> Self {
        Self::InvalidStep
    }
}

impl From<Cancelled> for super::StepFailure {
    fn from(_: Cancelled) -> Self {
        Self::NotFinite
    }
}

/// The stopwatch of one step.
#[derive(Default)]
pub(crate) struct Laps {
    clock: Clock,
    last: u64,
    phases: Phases,
}

impl Laps {
    /// Without a clock.
    pub(crate) fn off() -> Self {
        Self::default()
    }

    pub(super) async fn start(mut clock: Clock) -> Result<Self, Cancelled> {
        let last = clock.now().await.ok_or(Cancelled)?;
        Ok(Self {
            clock,
            last,
            phases: Phases::default(),
        })
    }

    /// End a part of `phase`; the next one begins.
    pub(crate) async fn lap(&mut self, phase: Phase) -> Result<(), Cancelled> {
        let now = self.clock.now().await.ok_or(Cancelled)?;
        // The clock of a step does not go back.
        self.phases.0[phase as usize] += now - self.last;
        self.last = now;
        Ok(())
    }
}

impl System {
    /// The clock of the timers of a step and of [`Self::collision_timers`], in ns from a fixed instant. Without one, as at
    /// the start, the timers of a step are 0.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.timing.clock = clock;
        self.set_collision_clock(clock);
    }

    /// The timers of the last accepted step.
    pub fn step_timers(&self) -> StepTimers {
        self.timing.last.timers()
    }

    /// `ChSystem::GetRTF`: the time that the last step took over its size.
    pub fn rtf(&self) -> f64 {
        self.timing.rtf
    }

    /// `ChSystem::SetRTF`, until the next step. False, with nothing changed, unless finite and not negative.
    pub fn set_rtf(&mut self, rtf: f64) -> bool {
        let valid = rtf.is_finite() && rtf >= 0.;
        if valid {
            self.timing.rtf = rtf;
        }
        valid
    }

    /// `ChSystem::ResetTimers`: zero for the timers of the step and of the collision system; the real-time factor stays.
    /// Each step does it first.
    pub fn reset_timers(&mut self) {
        self.timing.last = Phases::default();
        self.reset_collision_timers();
    }

    /// The timing of a copy: ChSystem copies neither the timers nor the factor.
    pub(super) fn clear_timing(&mut self) {
        self.timing = StepTiming {
            clock: self.timing.clock,
            ..StepTiming::default()
        };
    }

    /// The end of an accepted step of `dt`.
    pub(super) fn store_laps(&mut self, laps: &Laps, dt: f64) {
        self.timing.last = laps.phases;
        self.timing.rtf = laps.phases.timers().step / dt;
    }

    /// [`Self::step`] with the clock of the caller: see [`TimedStep`]. The system comes back at the end, with the result.
    pub fn timed_step(self, dt: f64) -> TimedStep<Self, Result<(), Error>> {
        let callbacks = self.callbacks.clone();
        self.timed_step_selected(dt, move |hits, slots, children| {
            callbacks.apply(hits, slots, children)
        })
    }

    /// [`Self::timed_step`] with another selection of the contacts, for the default timestepper.
    pub(crate) fn timed_step_selected(
        mut self,
        dt: f64,
        select: impl FnOnce(&mut Vec<Hit>, &[ContactManifold], &mut Vec<u64>) -> Result<(), Error>
            + 'static,
    ) -> TimedStep<Self, Result<(), Error>> {
        TimedStep::new(|time| async move {
            // A step in one part changes the system before its last reading.
            let backup = (!self.steps_in_phases()).then(|| Box::new(self.clone()));
            let failure = self.step_failure;
            let result = self.step_clocked(dt, select, Clock::manual(&time)).await;
            if let (Err(Stop::Cancelled), Some(backup)) = (&result, backup) {
                self = *backup;
            }
            let report = match result {
                Ok(()) => Some(Ok(())),
                Err(Stop::Failed(e)) => Some(Err(e)),
                Err(Stop::Cancelled) => {
                    self.step_failure = failure;
                    None
                }
            };
            (self, report)
        })
    }

    pub(super) fn step_now(&mut self, dt: f64) -> Result<(), Error> {
        let callbacks = self.callbacks.clone();
        let clock = Clock::native(self.timing.clock);
        let select = |hits: &mut Vec<Hit>, slots: &[ContactManifold], children: &mut Vec<u64>| {
            callbacks.apply(hits, slots, children)
        };
        // A native clock is always ready and never cancels.
        run_now(async { Some(self.step_clocked(dt, select, clock).await) })
            .unwrap_or(Err(Stop::Cancelled))
            .map_err(|stop| match stop {
                Stop::Failed(e) => e,
                Stop::Cancelled => Error::InvalidStep,
            })
    }

    /// The laps of a step that runs without stops.
    pub(super) fn native_laps(&self) -> Laps {
        run_now(async { Laps::start(Clock::native(self.timing.clock)).await.ok() })
            .unwrap_or_default()
    }

    // Whether the parts of a step are timed from here.
    fn steps_in_phases(&self) -> bool {
        self.timestepper == Type::EulerImplicitLinearized && self.shafts.is_none()
    }

    async fn step_clocked(
        &mut self,
        dt: f64,
        select: impl FnOnce(&mut Vec<Hit>, &[ContactManifold], &mut Vec<u64>) -> Result<(), Error>,
        clock: Clock,
    ) -> Result<(), Stop> {
        let mut laps = Laps::start(clock).await?;
        let gears = self.place_gears()?;
        let hooks = match self.begin_step_hooks() {
            Ok(hooks) => hooks,
            Err(e) => {
                self.restore_joints(gears);
                return Err(e.into());
            }
        };
        // Before the step uses up the loads.
        let problem = if self.steps_in_phases() {
            self.matrix_problem(dt)
        } else {
            let unsupported = |_| Err(Error::ConstraintFailure);
            self.solver_matrix_write().map(unsupported)
        };
        let result = if self.steps_in_phases() {
            self.step_phases(dt, |_| {}, None, select, &mut laps).await
        } else {
            let last = std::mem::take(&mut self.timing.last);
            let result = self.step_updated(dt);
            if result.is_err() {
                self.timing.last = last;
            }
            result
        };
        // Before the callback at the end of the step, which can step too.
        let mut cancelled = laps.clock.cancelled();
        if result.is_ok() && !self.steps_in_phases() {
            // A train steps in a copy of the system, whose native clock has timed the parts.
            laps.phases = self.timing.last;
            let inner: u64 = laps.phases.0.iter().sum();
            let start = laps.last;
            cancelled = laps.lap(Phase::Advance).await.is_err();
            if !cancelled {
                laps.phases.0[Phase::Advance as usize] = self.timing.last.0
                    [Phase::Advance as usize]
                    + (laps.last - start).saturating_sub(inner);
                self.store_laps(&laps, dt);
            }
        }
        if result.is_ok() && !cancelled {
            self.finish_matrix_write(problem, dt);
        } else {
            self.restore_joints(gears);
        }
        let result = self.end_step_hooks(hooks, result, cancelled);
        if cancelled {
            return Err(Stop::Cancelled);
        }
        Ok(result?)
    }
}

enum Stop {
    Failed(Error),
    Cancelled,
}

impl From<Cancelled> for Stop {
    fn from(_: Cancelled) -> Self {
        Self::Cancelled
    }
}

impl From<Error> for Stop {
    fn from(e: Error) -> Self {
        Self::Failed(e)
    }
}
