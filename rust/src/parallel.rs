//! Caller-owned parallel regions corresponding to Chrono's ChOMP queries.
//! Native threads are scoped to a call. The WebAssembly target follows
//! ChOMP compiled without OpenMP, even when a caller requests more threads.

use std::ops::Range;

/// One worker's position in a region. Numbering starts at zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Worker {
    index: usize,
    count: usize,
}

impl Worker {
    pub fn thread_num(self) -> usize {
        self.index
    }
    pub fn num_threads(self) -> usize {
        self.count
    }
    /// Contiguous, disjoint partition of `0..len`. Boundaries use floor
    /// division so the last group also receives a share of the remainder.
    pub fn partition(self, len: usize) -> Range<usize> {
        let boundary = |i| len / self.count * i + (len % self.count) * i / self.count;
        boundary(self.index)..boundary(self.index + 1)
    }
}

/// Native regions use at most eight threads, matching the bound on
/// the portable contact and matrix operations. A region can explicitly
/// override the default without affecting the next call or another team.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThreadTeam {
    processors: usize,
    limit: usize,
    serial: bool,
}

impl Default for ThreadTeam {
    fn default() -> Self {
        #[cfg(target_family = "wasm")]
        {
            Self::serial()
        }
        #[cfg(not(target_family = "wasm"))]
        {
            let processors = std::thread::available_parallelism().map_or(1, usize::from);
            Self {
                processors,
                limit: processors.min(8),
                serial: false,
            }
        }
    }
}

impl ThreadTeam {
    pub const fn serial() -> Self {
        Self {
            processors: 1,
            limit: 1,
            serial: true,
        }
    }
    pub fn num_procs(self) -> usize {
        self.processors
    }
    pub fn max_threads(self) -> usize {
        self.limit
    }
    /// Outside a parallel region Chrono reports one thread with id zero.
    pub fn caller(self) -> Worker {
        Worker { index: 0, count: 1 }
    }
    fn size(self, requested: usize) -> Option<usize> {
        (1..=8)
            .contains(&requested)
            .then_some(if self.serial { 1 } else { requested })
    }
    pub fn set_num_threads(&mut self, requested: usize) -> Option<()> {
        self.limit = self.size(requested)?;
        Some(())
    }
    /// Run a closure once per worker, returning results in worker order.
    /// A failed spawn joins any previously started workers and returns
    /// None. As with scoped threads, a panic in a worker is propagated.
    pub fn map<T: Send>(
        self,
        override_count: Option<usize>,
        run: impl Fn(Worker) -> T + Sync,
    ) -> Option<Vec<T>> {
        let count = self.size(override_count.unwrap_or(self.limit))?;
        if count == 1 {
            return Some(vec![run(self.caller())]);
        }
        #[cfg(not(target_family = "wasm"))]
        {
            std::thread::scope(|scope| {
                let run = &run;
                let mut jobs = Vec::with_capacity(count - 1);
                for index in 1..count {
                    jobs.push(
                        std::thread::Builder::new()
                            .spawn_scoped(scope, move || run(Worker { index, count }))
                            .ok()?,
                    );
                }
                let mut results = Vec::with_capacity(count);
                results.push(run(Worker { index: 0, count }));
                for job in jobs {
                    match job.join() {
                        Ok(value) => results.push(value),
                        Err(e) => std::panic::resume_unwind(e),
                    }
                }
                Some(results)
            })
        }
        #[cfg(target_family = "wasm")]
        {
            unreachable!("WebAssembly teams are serial")
        }
    }
}
