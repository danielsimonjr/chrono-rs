//! A computation that stops at each reading of its clock.
//!
//! The crate has no clock of its own. A native caller gives a function that reads one. Where no function pointer can, as in
//! Wasm, a [TimedStep] runs the same computation and stops at each reading until [TimedStep::resume] brings the time.
//! Times in ns.
use std::cell::Cell;
use std::future::{poll_fn, Future};
use std::pin::{pin, Pin};
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

/// What a [`TimedStep`] tells its step: the time, ns, or its end.
#[derive(Clone, Copy)]
pub(crate) enum Reading {
    At(u64),
    Cancel,
}

pub(crate) type Time = Rc<Cell<Option<Reading>>>;

#[derive(Default)]
enum Source {
    #[default]
    Off,
    Function(fn() -> u64),
    Manual(Time),
}

/// The clock of a computation: none, whose readings are all 0, a function of a native caller, or the caller of a
/// [TimedStep].
#[derive(Default)]
pub(crate) struct Clock {
    source: Source,
    last: u64,
    cancelled: bool,
}

impl Clock {
    /// The function `clock`, or no clock.
    pub(crate) fn native(clock: Option<fn() -> u64>) -> Self {
        Self {
            source: clock.map_or(Source::Off, Source::Function),
            ..Self::default()
        }
    }

    /// The caller of the [TimedStep] of `time`.
    pub(crate) fn manual(time: &Time) -> Self {
        Self {
            source: Source::Manual(Rc::clone(time)),
            ..Self::default()
        }
    }

    // The time, never before the last one: a clock that goes back gives an
    // empty interval. None ends the step before it changes the system.
    pub(crate) async fn now(&mut self) -> Option<u64> {
        let now = match &self.source {
            Source::Off => 0,
            Source::Function(clock) => clock(),
            Source::Manual(time) => {
                match poll_fn(|_| time.take().map_or(Poll::Pending, Poll::Ready)).await {
                    Reading::At(now) => now,
                    Reading::Cancel => {
                        self.cancelled = true;
                        return None;
                    }
                }
            }
        };
        self.last = self.last.max(now);
        Some(self.last)
    }

    /// Whether the caller has ended the computation.
    pub(crate) fn cancelled(&self) -> bool {
        self.cancelled
    }
}

// Run a step whose clock is always ready.
pub(crate) fn run_now<T>(step: impl Future<Output = Option<T>>) -> Option<T> {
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
    pub(crate) fn new<F>(step: impl FnOnce(Time) -> F) -> Self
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
