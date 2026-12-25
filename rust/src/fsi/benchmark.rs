//! `ChFsiBenchmarkTest` and `ChFsiBenchmarkFixture` (`src/chrono_fsi/ChFsiBenchmark.h`): the
//! timers of a coupled model summed over batches of steps.
//!
//! The loops, repetitions and statistics of the Google benchmark library stay with the caller
//! (`cargo bench`, or a loop of [Benchmark::simulate]). The timers need a clock
//! ([FsiSystem::set_clock]); without one they stay zero.
use super::{Error, FluidPhase, FsiSystem};
use crate::physics::System;

/// Most steps of one batch.
pub const MAX_STEPS: usize = 1 << 20;

/// `ChFsiBenchmarkTest`: a complete coupled model and its step.
pub trait BenchmarkTest {
    type Fluid: FluidPhase;

    /// `ExecuteStep`: advance the model by one step.
    fn execute_step(&mut self) -> Result<(), Error>;

    /// `GetFsiSystem`.
    fn fsi_system(&self) -> &FsiSystem<Self::Fluid>;

    /// `GetSystem`: the multibody system of the coupling.
    fn system(&self) -> &System;
}

/// The sums of a batch (s): `m_timer_step`, `m_timer_CFD` and `m_timer_MBS`.
///
/// `m_timer_step` is "time for performing simulation", and `ChFsiBenchmarkTest::ResetTimers`
/// says "overwrite with timer for MBS+CFD". The C++ makes that change in `ResetTimers` only
/// (ChFsiBenchmark.h:53): the sum of a batch holds the coupling step before the batch and then the
/// `GetTimerStep` of the multibody system alone. By default [Self::step] sums `GetTimerStep` of the
/// coupling; `compiled_quirks` gives the compiled sum.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BenchmarkTimers {
    pub step: f64,
    pub cfd: f64,
    pub mbs: f64,
    pub compiled_quirks: bool,
}

impl BenchmarkTimers {
    /// `ResetTimers`, before a batch of steps of `fsi`.
    pub fn reset<F: FluidPhase>(&mut self, fsi: &FsiSystem<F>) {
        let quirks = self.compiled_quirks;
        *self = Self {
            step: if quirks { fsi.timers().step } else { 0. },
            compiled_quirks: quirks,
            ..Self::default()
        };
    }

    /// `UpdateTimers`, after each step of `fsi`.
    pub fn update<F: FluidPhase>(&mut self, fsi: &FsiSystem<F>) {
        let t = fsi.timers();
        self.step += if self.compiled_quirks { t.mbd } else { t.step };
        self.cfd += t.cfd;
        self.mbs += t.mbd;
    }

    /// The counters of `ChFsiBenchmarkFixture::Report` (ms). Those of the phases of the multibody
    /// step (`ChBenchmarkFixture::Report`) are left out: that step has no timers.
    pub fn report(&self) -> [(&'static str, f64); 3] {
        [
            ("Step_Total", self.step * 1e3),
            ("CFD_Total", self.cfd * 1e3),
            ("MBS_Total", self.mbs * 1e3),
        ]
    }
}

/// `ChFsiBenchmarkFixture<TEST, SKIP>`: a test and the timers of its last batch.
#[derive(Clone, Debug)]
pub struct Benchmark<T> {
    test: T,
    timers: BenchmarkTimers,
}

impl<T: BenchmarkTest> Benchmark<T> {
    /// The fixture with its hot start of `skip` steps, which `Reset(num_init_steps)` repeats on a
    /// new model: make a new fixture for that.
    pub fn new(test: T, skip: usize, compiled_quirks: bool) -> Result<Self, Error> {
        let timers = BenchmarkTimers {
            compiled_quirks,
            ..Default::default()
        };
        let mut fixture = Self { test, timers };
        if skip > 0 {
            fixture.simulate(skip)?;
        }
        Ok(fixture)
    }

    /// `Simulate`: reset the timers, take `steps` steps and add up their timers. More than
    /// [MAX_STEPS] steps are refused; a failed step ends the batch, whose earlier steps stay.
    pub fn simulate(&mut self, steps: usize) -> Result<(), Error> {
        if steps > MAX_STEPS {
            return Err(Error::InvalidInput);
        }
        self.timers.reset(self.test.fsi_system());
        for _ in 0..steps {
            self.test.execute_step()?;
            self.timers.update(self.test.fsi_system());
        }
        Ok(())
    }

    pub fn test(&self) -> &T {
        &self.test
    }

    /// The timers of the last batch; `report` of them is `Report`.
    pub fn timers(&self) -> BenchmarkTimers {
        self.timers
    }
}
