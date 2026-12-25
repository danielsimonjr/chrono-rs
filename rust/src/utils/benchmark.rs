//! `src/chrono/utils/ChBenchmark.h`: a model that is stepped in batches, with
//! the times of the phases of a step summed over each batch.
//!
//! The Google benchmark library chooses the number of iterations from the
//! measured time and prints the statistics; here the caller gives the number
//! of iterations and gets the counters of each repetition.

/// Most steps, iterations times steps, of one call.
pub const MAX_STEPS: usize = 1 << 24;
/// Most repetitions of one call.
pub const MAX_REPETITIONS: usize = 1 << 12;

/// The times of one step or their sums over a batch, in s: the members
/// `m_timer_*` of ChBenchmarkTest.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhaseTimers {
    /// The whole step.
    pub step: f64,
    /// Time integration.
    pub advance: f64,
    /// Evaluation of the Jacobians.
    pub jacobian: f64,
    /// Setup of the linear solver.
    pub ls_setup: f64,
    /// Linear solver without its setup.
    pub ls_solve: f64,
    pub collision: f64,
    pub collision_broad: f64,
    pub collision_narrow: f64,
    /// Setup of the system.
    pub setup: f64,
    /// Update of auxiliary data.
    pub update: f64,
}

impl PhaseTimers {
    /// The names of the counters of `Report`, with the spelling of C++.
    pub const COUNTERS: [&'static str; 10] = [
        "Step_Total",
        "Step_Advance",
        "Step Setup",
        "Step_Update",
        "LS_Jacobian",
        "LS_Setup",
        "LS_Solve",
        "CD_Total",
        "CD_Broad",
        "CD_Narrow",
    ];

    /// The times in the order of the fields.
    pub fn from_values(v: [f64; 10]) -> Self {
        Self {
            step: v[0],
            advance: v[1],
            jacobian: v[2],
            ls_setup: v[3],
            ls_solve: v[4],
            collision: v[5],
            collision_broad: v[6],
            collision_narrow: v[7],
            setup: v[8],
            update: v[9],
        }
    }

    pub fn values(&self) -> [f64; 10] {
        [
            self.step,
            self.advance,
            self.jacobian,
            self.ls_setup,
            self.ls_solve,
            self.collision,
            self.collision_broad,
            self.collision_narrow,
            self.setup,
            self.update,
        ]
    }

    /// `ResetTimers`.
    pub fn reset_timers(&mut self) {
        *self = Self::default();
    }

    /// `UpdateTimers`: add the times of a step. None, unchanged, for a time
    /// that is negative or not finite.
    pub fn update_timers(&mut self, step: &Self) -> Option<()> {
        let (mut sums, times) = (self.values(), step.values());
        if !times.iter().all(|t| t.is_finite() && *t >= 0.) {
            return None;
        }
        for (sum, t) in sums.iter_mut().zip(times) {
            *sum += t;
        }
        *self = Self::from_values(sums);
        Some(())
    }

    /// `Report`: the counters in ms, in the order of [Self::COUNTERS].
    pub fn report(&self) -> [f64; 10] {
        [
            self.step,
            self.advance,
            self.setup,
            self.update,
            self.jacobian,
            self.ls_setup,
            self.ls_solve,
            self.collision,
            self.collision_broad,
            self.collision_narrow,
        ]
        .map(|t| t * 1e3)
    }
}

/// `ChBenchmarkTest`: a model and its step.
pub trait BenchmarkTest {
    /// `ExecuteStep`: advance the model by one step. None ends the batch.
    fn execute_step(&mut self) -> Option<()>;

    /// The times of the last step, which C++ asks from `GetSystem()`. A
    /// [crate::physics::System] has no clock: measure its step for `step` and
    /// leave the phases at zero.
    fn system_timers(&self) -> PhaseTimers;
}

/// `ChBenchmarkFixture<TEST, SKIP>`: a test, which `make` creates, and the
/// timers of its last batch.
pub struct Benchmark<T, F> {
    make: F,
    test: T,
    timers: PhaseTimers,
}

impl<T: BenchmarkTest, F: FnMut() -> T> Benchmark<T, F> {
    /// The fixture with a hot start of `skip` steps. C++ makes no test for
    /// `skip` 0, and the loop of `CH_BM_SIMULATION_LOOP` then reads a null
    /// pointer; here the test always exists. None when a step fails.
    pub fn new(mut make: F, skip: usize) -> Option<Self> {
        let test = make();
        let mut fixture = Self {
            make,
            test,
            timers: PhaseTimers::default(),
        };
        fixture.simulate(skip)?;
        Some(fixture)
    }

    pub fn test(&self) -> &T {
        &self.test
    }

    /// The sums of the last batch.
    pub fn timers(&self) -> &PhaseTimers {
        &self.timers
    }

    /// `Simulate`: reset the timers, then take `num_steps` steps and add up
    /// their times. None, with nothing done, for more than [MAX_STEPS] steps,
    /// and when a step fails, which ends the batch after the steps before it.
    pub fn simulate(&mut self, num_steps: usize) -> Option<()> {
        if num_steps > MAX_STEPS {
            return None;
        }
        self.timers.reset_timers();
        for _ in 0..num_steps {
            self.test.execute_step()?;
            self.timers.update_timers(&self.test.system_timers())?;
        }
        Some(())
    }

    /// `Reset`: a new test with a hot start of `num_init_steps` steps.
    pub fn reset(&mut self, num_init_steps: usize) -> Option<()> {
        if num_init_steps > MAX_STEPS {
            return None;
        }
        self.test = (self.make)();
        self.simulate(num_init_steps)
    }

    /// `SimulateLoop` of `CH_BM_SIMULATION_LOOP`: batches of `num_steps` steps
    /// that all continue the same test. Returns the counters of the last batch
    /// of each repetition.
    pub fn simulate_loop(
        &mut self,
        num_steps: usize,
        iterations: usize,
        repetitions: usize,
    ) -> Option<Vec<[f64; 10]>> {
        allowed(num_steps, iterations.max(1), repetitions)?;
        let mut run = || {
            for _ in 0..iterations {
                self.simulate(num_steps)?;
            }
            Some(self.timers.report())
        };
        (0..repetitions).map(|_| run()).collect()
    }

    /// `SimulateOnce` of `CH_BM_SIMULATION_ONCE`: for each repetition a new
    /// test, a hot start of `skip` steps and one batch of `num_steps` steps.
    /// Returns the counters of each batch.
    pub fn simulate_once(
        &mut self,
        skip: usize,
        num_steps: usize,
        repetitions: usize,
    ) -> Option<Vec<[f64; 10]>> {
        allowed(skip.checked_add(num_steps)?, 1, repetitions)?;
        let mut run = || {
            self.reset(skip)?;
            self.simulate(num_steps)?;
            Some(self.timers.report())
        };
        (0..repetitions).map(|_| run()).collect()
    }
}

fn allowed(steps: usize, iterations: usize, repetitions: usize) -> Option<()> {
    let all = steps.checked_mul(iterations)?.checked_mul(repetitions)?;
    let ok = all <= MAX_STEPS && iterations <= MAX_STEPS && repetitions <= MAX_REPETITIONS;
    ok.then_some(())
}
