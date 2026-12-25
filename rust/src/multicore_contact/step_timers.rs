// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The times of the phases of a step (`system_timer` of the data manager,
//! `GetTimerStep` and its siblings, `PrintStepStats`) and the thread counts
//! of `ChSystemMulticore` (`SetNumThreads`, `EnableThreadTuning`,
//! `RecomputeThreads`).
//!
//! The crate has no clock of its own. A native caller gives one with
//! [`RunControl::set_clock`]. Where no function pointer can read a clock, as
//! in Wasm, a [`TimedStep`] runs the same step and stops at each reading
//! until [`TimedStep::resume`] brings the time. Without a clock the phases
//! count their runs and their times are zero.
//!
//! Times in s, clock readings in ns. Every step runs on one thread, so the
//! thread counts are kept and tuned but change no result.

use super::timers::TimerSet;
use crate::cxx_text::stream;
use std::cell::Cell;
use std::future::{poll_fn, Future};
use std::pin::{pin, Pin};
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

pub(super) const STEP: &str = "step";
pub(super) const UPDATE: &str = "update";
pub(super) const ADVANCE: &str = "advance";
pub(super) const COLLISION: &str = "collision";
pub(super) const BROAD: &str = "collision_broad";
pub(super) const NARROW: &str = "collision_narrow";
pub(super) const SOLVE: &str = "ChIterativeSolverMulticore_Solve";
pub(super) const SETUP: &str = "ChIterativeSolverMulticore_Setup";
pub(super) const MATRICES: &str = "ChIterativeSolverMulticore_Matrices";
pub(super) const STAB: &str = "ChIterativeSolverMulticore_Stab";
pub(super) const PROCESS_CONTACT: &str = "ChIterativeSolverMulticoreSMC_ProcessContact";

/// The names that both systems add.
const BASE: [&str; 10] = [
    STEP, UPDATE, ADVANCE, COLLISION, BROAD, NARROW, SOLVE, SETUP, MATRICES, STAB,
];
/// The names that `ChSystemMulticoreNSC` adds. A step does not time these
/// parts of the matrices and of the solver, so they stay at zero.
const NSC: [&str; 14] = [
    "ChSolverMulticore_solverA",
    "ChSolverMulticore_solverB",
    "ChSolverMulticore_solverC",
    "ChSolverMulticore_solverD",
    "ChSolverMulticore_solverE",
    "ChSolverMulticore_solverF",
    "ChSolverMulticore_solverG",
    "ChSolverMulticore_Project",
    "ChSolverMulticore_Solve",
    "SchurProduct",
    "ChIterativeSolverMulticore_D",
    "ChIterativeSolverMulticore_E",
    "ChIterativeSolverMulticore_R",
    "ChIterativeSolverMulticore_N",
];

/// `RecomputeThreads`: the search for the thread count between two limits
/// from the mean time of the last ten steps. After 50 steps it tries two
/// threads more, and ten steps later goes back if the mean has grown.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadTuner {
    current: i32,
    detecting: bool,
    frame: u32,
    old: f64,
    // Newest first.
    times: [f64; 10],
}

impl Default for ThreadTuner {
    fn default() -> Self {
        Self {
            current: 2,
            detecting: false,
            frame: 0,
            old: 0.,
            times: [0.; 10],
        }
    }
}

impl ThreadTuner {
    /// `current_threads`, 2 at first.
    pub fn current_threads(&self) -> i32 {
        self.current
    }

    /// `RecomputeThreads` after a step of `seconds` with the limits `min`
    /// and `max`. Returns the count that it hands to
    /// `omp_set_num_threads`, `None` where it leaves the count as it is.
    pub fn recompute(&mut self, seconds: f64, min: i32, max: i32) -> Option<i32> {
        self.times.rotate_right(1);
        self.times[0] = seconds;
        let mean = self.times.iter().fold(0., |a, t| a + t) / 10.;
        let mut set = None;
        if self.frame == 50 && !self.detecting {
            self.frame = 0;
            if self.current.saturating_add(2) < max {
                self.detecting = true;
                self.old = mean;
                self.current += 2;
            } else {
                self.current = max;
            }
            set = Some(self.current);
        } else if self.frame == 10 && self.detecting {
            self.detecting = false;
            self.frame = 0;
            if self.old < mean {
                self.current -= 2;
                set = Some(self.current);
            }
        }
        if self.current < min {
            self.current = min;
            set = Some(min);
        }
        self.frame = self.frame.wrapping_add(1);
        set
    }
}

/// The timers, the clock and the thread counts of one system.
#[derive(Clone, Debug)]
pub struct RunControl {
    timers: TimerSet,
    clock: Option<fn() -> u64>,
    // GetNumThreadsChrono, -Collision and -Eigen.
    threads: [u32; 3],
    // omp_get_max_threads.
    team: i32,
    // perform_thread_tuning, min_threads and max_threads.
    tuning: Option<[i32; 2]>,
    tuner: ThreadTuner,
}

impl RunControl {
    pub(super) fn new(smooth: bool) -> Self {
        let mut timers = TimerSet::default();
        let own: &[&str] = if smooth { &[PROCESS_CONTACT] } else { &NSC };
        for name in BASE.iter().chain(own) {
            timers.add_timer(name);
        }
        Self {
            timers,
            clock: None,
            threads: [1; 3],
            team: 1,
            tuning: None,
            tuner: ThreadTuner::default(),
        }
    }

    /// The clock that the next steps read, in ns; `None` stops the timing.
    /// The times of the last step stay.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.clock = clock;
    }

    /// `system_timer` after the last step.
    pub fn timers(&self) -> &TimerSet {
        &self.timers
    }

    // No timer runs between two steps, so the time of reading is unused.
    fn seconds(&self, name: &str) -> f64 {
        self.timers.time(name, u64::MAX).unwrap_or(0.)
    }

    /// `GetTimerStep`: the whole step.
    pub fn timer_step(&self) -> f64 {
        self.seconds(STEP)
    }
    /// `GetTimerAdvance`: the solver with its setup and matrices.
    pub fn timer_advance(&self) -> f64 {
        self.seconds(ADVANCE)
    }
    /// `GetTimerLSsolve`; zero for a smooth-contact system, which never
    /// starts this timer.
    pub fn timer_ls_solve(&self) -> f64 {
        self.seconds(SOLVE)
    }
    /// `GetTimerLSsetup`.
    pub fn timer_ls_setup(&self) -> f64 {
        self.seconds(SETUP)
    }
    /// `GetTimerJacobian`: the rows and their right-hand sides.
    pub fn timer_jacobian(&self) -> f64 {
        self.seconds(MATRICES)
    }
    /// `GetTimerCollision`: both phases and the report of the contacts.
    pub fn timer_collision(&self) -> f64 {
        self.seconds(COLLISION)
    }
    /// `GetTimerCollisionBroad`.
    pub fn timer_collision_broad(&self) -> f64 {
        self.seconds(BROAD)
    }
    /// `GetTimerCollisionNarrow`.
    pub fn timer_collision_narrow(&self) -> f64 {
        self.seconds(NARROW)
    }
    /// `GetTimerSetup`, always 0.
    pub fn timer_setup(&self) -> f64 {
        0.
    }
    /// `GetTimerUpdate`: loading the states before the collision detection
    /// and storing them after the solver.
    pub fn timer_update(&self) -> f64 {
        self.seconds(UPDATE)
    }
    /// The stabilization (`ChIterativeSolverMulticore_Stab`).
    pub fn timer_stabilization(&self) -> f64 {
        self.seconds(STAB)
    }
    /// `GetTimerProcessContact`: the contact forces of a smooth-contact
    /// system, zero for the other.
    pub fn timer_process_contact(&self) -> f64 {
        self.seconds(PROCESS_CONTACT)
    }

    /// `PrintStepStats` of `ChSystemMulticore`: the text of `PrintReport`.
    pub(super) fn report(&self) -> String {
        self.timers.report(u64::MAX).unwrap_or_default()
    }

    /// `PrintStepStats` of `ChSystemMulticoreSMC` for the numbers of bodies,
    /// contacts and bilateral rows.
    pub(super) fn smooth_report(&self, counts: [usize; 3]) -> String {
        let mut out = String::from("\nSystem Information\n------------------\n");
        for (name, n) in ["bodies     ", "contacts   ", "bilaterals "]
            .iter()
            .zip(counts)
        {
            out += &format!("  Number of {name}{n}\n");
        }
        out += "\nTiming Information\n------------------\n";
        for (name, seconds) in [
            ("Simulation time        ", self.timer_step()),
            ("  Collision detection  ", self.timer_collision()),
            ("    broad phase        ", self.timer_collision_broad()),
            ("    narrow phase       ", self.timer_collision_narrow()),
            ("  Update               ", self.timer_update()),
            ("  Advance              ", self.timer_advance()),
            ("    contact force calc ", self.timer_process_contact()),
            ("    LS setup           ", self.timer_ls_setup()),
            ("    LS solve           ", self.timer_ls_solve()),
            ("    stabilization      ", self.timer_stabilization()),
        ] {
            out += &format!("{name}{}\n", stream(seconds));
        }
        out + "\n"
    }

    /// `SetNumThreads`: the counts of `ChSystem::SetNumThreads` with the
    /// Chrono count, at least 1, for the collision detection too (the
    /// second argument is ignored); an Eigen count of 0 or less takes the
    /// Chrono count.
    pub(super) fn set_num_threads(&mut self, chrono: i32, _collision: i32, eigen: i32) {
        self.threads = crate::physics::settings::thread_counts(chrono, chrono, eigen, false);
        self.team = chrono.max(1);
    }

    /// `GetNumThreadsChrono`, `GetNumThreadsCollision` and
    /// `GetNumThreadsEigen`, 1 until set.
    pub fn num_threads(&self) -> [u32; 3] {
        self.threads
    }

    /// The threads of the next parallel loop (`omp_get_max_threads`): the
    /// last of `SetNumThreads`, [`Self::enable_thread_tuning`] and
    /// the tuning.
    pub fn team(&self) -> i32 {
        self.team
    }

    /// `EnableThreadTuning(min_threads, max_threads)`: tune the count after
    /// each step. False, with nothing changed, for a lower limit below 1 or
    /// above the upper one.
    pub fn enable_thread_tuning(&mut self, min: i32, max: i32) -> bool {
        let ok = min >= 1 && min <= max;
        if ok {
            self.tuning = Some([min, max]);
            self.team = min;
        }
        ok
    }

    /// `min_threads` and `max_threads` of the settings while
    /// `perform_thread_tuning` is on.
    pub fn thread_tuning(&self) -> Option<[i32; 2]> {
        self.tuning
    }

    /// `current_threads`.
    pub fn current_threads(&self) -> i32 {
        self.tuner.current_threads()
    }

    /// `RecomputeThreads` as after a step of `seconds`. False, with nothing
    /// changed, without [`Self::enable_thread_tuning`] or for a time that is
    /// negative or not finite.
    pub fn recompute_threads(&mut self, seconds: f64) -> bool {
        let Some([min, max]) = self.tuning.filter(|_| seconds.is_finite() && seconds >= 0.) else {
            return false;
        };
        if let Some(n) = self.tuner.recompute(seconds, min, max) {
            self.team = n;
        }
        true
    }

    // The end of a step: its times and, for a step that advances the system
    // (`SolveSystem` does not), the tuning.
    pub(super) fn finish(&mut self, phases: Phases, tune: bool) {
        self.timers = phases.timers;
        if tune {
            self.recompute_threads(self.timer_step());
        }
    }

    pub(super) fn phases(&self) -> Phases {
        Phases::new(
            &self.timers,
            self.clock.map_or(Source::Off, Source::Function),
        )
    }

    pub(super) fn manual_phases(&self, time: &Time) -> Phases {
        Phases::new(&self.timers, Source::Manual(Rc::clone(time)))
    }
}

/// What a [`TimedStep`] tells its step: the time, ns, or its end.
#[derive(Clone, Copy)]
pub(super) enum Reading {
    At(u64),
    Cancel,
}

pub(super) type Time = Rc<Cell<Option<Reading>>>;

enum Source {
    Off,
    Function(fn() -> u64),
    Manual(Time),
}

// The timers of the step under way. They replace those of the system when
// the step succeeds.
pub(super) struct Phases {
    timers: TimerSet,
    source: Source,
    last: u64,
}

impl Phases {
    fn new(timers: &TimerSet, source: Source) -> Self {
        let mut timers = timers.clone();
        timers.reset();
        Self {
            timers,
            source,
            last: 0,
        }
    }

    // The time, never before the last one: a clock that goes back gives an
    // empty interval. None ends the step before it changes the system.
    async fn now(&mut self) -> Option<u64> {
        let now = match &self.source {
            Source::Off => 0,
            Source::Function(clock) => clock(),
            Source::Manual(time) => {
                match poll_fn(|_| time.take().map_or(Poll::Pending, Poll::Ready)).await {
                    Reading::At(now) => now,
                    Reading::Cancel => return None,
                }
            }
        };
        self.last = self.last.max(now);
        Some(self.last)
    }

    pub(super) async fn start(&mut self, name: &str) -> Option<()> {
        let now = self.now().await?;
        self.timers.start(name, now);
        Some(())
    }

    pub(super) async fn stop(&mut self, name: &str) -> Option<()> {
        let now = self.now().await?;
        self.timers.stop(name, now);
        Some(())
    }
}

// Run a step whose clock is always ready.
pub(super) fn run_now<T>(step: impl Future<Output = Option<T>>) -> Option<T> {
    match pin!(step).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(out) => out,
        Poll::Pending => None,
    }
}

// Gives the system and the report of the step, None for a refused step,
// which leaves the system as it was.
type StepFuture<S, R> = dyn Future<Output = (S, Option<R>)>;

/// A step that stops at each reading of its clock. It holds the system, not
/// a copy, and gives it back at its end.
pub struct TimedStep<S, R> {
    step: Pin<Box<StepFuture<S, R>>>,
    time: Time,
    done: bool,
}

impl<S, R> TimedStep<S, R> {
    pub(super) fn new<F>(step: impl FnOnce(Time) -> F) -> Self
    where
        F: Future<Output = (S, Option<R>)> + 'static,
    {
        let time = Time::default();
        Self {
            step: Box::pin(step(Rc::clone(&time))),
            time,
            done: false,
        }
    }

    fn go_on(&mut self, reading: Reading) -> Option<(S, Option<R>)> {
        if self.done {
            return None;
        }
        self.time.set(Some(reading));
        let context = &mut Context::from_waker(Waker::noop());
        match self.step.as_mut().poll(context) {
            Poll::Ready(end) => {
                self.done = true;
                Some(end)
            }
            Poll::Pending => None,
        }
    }

    /// Go on with the time `now`, ns. None while the step reads its clock
    /// again; at its end the system and the report of the step, or, where
    /// the step is refused, the system as before it and no report. None on
    /// every call after the end.
    pub fn resume(&mut self, now: u64) -> Option<(S, Option<R>)> {
        self.go_on(Reading::At(now))
    }

    /// End the step before its end: the system as before it. None after
    /// the end.
    pub fn cancel(mut self) -> Option<S> {
        // The first poll of a step runs to its first reading, which sees
        // the end too.
        Some(self.go_on(Reading::Cancel)?.0)
    }
}
