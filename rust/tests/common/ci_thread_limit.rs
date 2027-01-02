//! CI thread limit for the models_*wrapper* test binaries.
//!
//! The native CI containers set RAYON_NUM_THREADS and OMP_NUM_THREADS (5 on the A10 runners), and the A10
//! run-heavy.sh also sets RUST_TEST_THREADS. These tests use neither rayon nor OpenMP: libtest runs one test per
//! thread, up to the available parallelism, and some of them start scoped threads of their own. Both ignored the CI
//! limit, so one binary reached about 130 threads.
//!
//! When RAYON_NUM_THREADS or OMP_NUM_THREADS is set and RUST_TEST_THREADS is not, a constructor that runs before
//! main copies the CI limit into RUST_TEST_THREADS, so libtest starts at most that many test threads. While a limit
//! is in effect, the tests run their independent windows on the calling thread instead of starting scoped threads.
//! Each window keeps its own vehicle and inputs, so the results are the same as with threads.

#![allow(dead_code)]

/// The positive thread count in an environment variable, if it has one.
fn count(name: &str) -> Option<usize> {
    std::env::var(name)
        .ok()?
        .trim()
        .parse::<usize>()
        .ok()
        .filter(|&n| n > 0)
}

/// The CI thread limit: RAYON_NUM_THREADS, or else OMP_NUM_THREADS.
fn ci_limit() -> Option<usize> {
    count("RAYON_NUM_THREADS").or_else(|| count("OMP_NUM_THREADS"))
}

/// The thread limit of this run: RUST_TEST_THREADS, or else the CI limit.
pub fn limit() -> Option<usize> {
    count("RUST_TEST_THREADS").or_else(ci_limit)
}

/// Whether a thread limit applies to this run.
pub fn limited() -> bool {
    limit().is_some()
}

#[cfg(target_os = "linux")]
extern "C" fn apply_ci_limit() {
    if std::env::var_os("RUST_TEST_THREADS").is_none() {
        if let Some(limit) = ci_limit() {
            std::env::set_var("RUST_TEST_THREADS", limit.to_string());
        }
    }
}

// Runs before main, so libtest reads the limit when it chooses its thread count.
#[cfg(target_os = "linux")]
#[used]
#[link_section = ".init_array"]
static APPLY_CI_LIMIT: extern "C" fn() = apply_ci_limit;
