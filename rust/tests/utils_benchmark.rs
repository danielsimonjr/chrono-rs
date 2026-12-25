//! ChBenchmark.h from src/tests/rust/utils-benchmark.sh: the sums of batches,
//! the counters of Report and the two loops, equal to the bit.
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, System};
use chrono_rs::utils::benchmark::{
    Benchmark, BenchmarkTest, PhaseTimers, MAX_REPETITIONS, MAX_STEPS,
};
use std::cell::Cell;

fn rows() -> Vec<Vec<f64>> {
    include_str!("utils-benchmark.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// A model with the times of the reference for each step.
struct Model<'a> {
    times: &'a [[f64; 10]],
    steps: usize,
}

impl BenchmarkTest for Model<'_> {
    fn execute_step(&mut self) -> Option<()> {
        (self.steps < self.times.len()).then(|| self.steps += 1)
    }

    fn system_timers(&self) -> PhaseTimers {
        PhaseTimers::from_values(self.times[self.steps - 1])
    }
}

fn times(rows: &[Vec<f64>]) -> Vec<[f64; 10]> {
    let steps = rows.iter().filter(|r| r[0] == 0.);
    steps.map(|r| r[2..].try_into().unwrap()).collect()
}

#[test]
fn batches_and_loops_match_chrono() {
    let rows = rows();
    let times = times(&rows);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let name: String = r[2..].iter().map(|&c| char::from(c as u8)).collect();
        assert_eq!(PhaseTimers::COUNTERS[r[1] as usize], name);
    }
    let mut compared = 0;
    for case in rows.iter().filter(|r| r[0] == 2.) {
        let [skip, steps, iterations, repetitions] = [3, 4, 5, 6].map(|i| case[i] as usize);
        let made = Cell::new(0);
        let make = || {
            made.set(made.get() + 1);
            Model {
                times: &times,
                steps: 0,
            }
        };
        let own = rows.iter().filter(|r| r[0] == 3. && r[1] == case[1]);
        let expected: Vec<_> = own.collect();
        let reports = if case[2] == 0. {
            let mut fixture = Benchmark::new(make, skip).unwrap();
            let reports = fixture.simulate_loop(steps, iterations, repetitions);
            let end = expected.last().unwrap();
            assert_eq!(fixture.test().steps as f64, end[3]);
            assert_eq!(f64::from(made.get()), end[4]);
            reports.unwrap()
        } else {
            let mut fixture = Benchmark::new(make, 0).unwrap();
            made.set(0);
            let reports = fixture.simulate_once(skip, steps, repetitions);
            let end = expected.last().unwrap();
            assert_eq!(fixture.test().steps as f64, end[3]);
            assert_eq!(f64::from(made.get()), end[4]);
            reports.unwrap()
        };
        assert_eq!(reports.len(), expected.len());
        for (report, r) in reports.iter().zip(expected) {
            assert_eq!(report[..], r[5..]);
            compared += 1;
        }
    }
    assert_eq!(compared, 6);

    let make = || Model {
        times: &times,
        steps: 0,
    };
    let mut fixture = Benchmark::new(make, 0).unwrap();
    let mut sums = PhaseTimers::default();
    for r in rows.iter().filter(|r| r[0] == 4.) {
        match r[1] as u8 {
            1 => fixture.simulate(3).unwrap(),
            2 => fixture.simulate(2).unwrap(),
            3 => {
                sums = *fixture.timers();
                sums.update_timers(&fixture.test().system_timers()).unwrap();
            }
            4 => sums.reset_timers(),
            _ => (),
        }
        let sums = if r[1] < 3. { fixture.timers() } else { &sums };
        assert_eq!(fixture.test().steps as f64, r[2]);
        assert_eq!(sums.values()[..], r[3..]);
    }
}

#[test]
fn refused_batches_and_failed_steps() {
    let rows = rows();
    let times = times(&rows);
    let make = || Model {
        times: &times,
        steps: 0,
    };
    // The model ends after 40 steps.
    assert!(Benchmark::new(make, 41).is_none());
    // A loop without a hot start, where C++ has no test.
    let mut fixture = Benchmark::new(make, 0).unwrap();
    assert_eq!(fixture.simulate_loop(2, 1, 1).unwrap().len(), 1);
    let before = *fixture.timers();
    assert!(fixture.simulate(MAX_STEPS + 1).is_none());
    assert!(fixture.reset(MAX_STEPS + 1).is_none());
    assert!(fixture.simulate_loop(MAX_STEPS, 2, 1).is_none());
    assert!(fixture.simulate_loop(0, MAX_STEPS + 1, 1).is_none());
    assert!(fixture.simulate_loop(0, 1, MAX_REPETITIONS + 1).is_none());
    assert!(fixture.simulate_once(MAX_STEPS, 1, 1).is_none());
    assert!(fixture.simulate_once(usize::MAX, 1, 1).is_none());
    assert_eq!((*fixture.timers(), fixture.test().steps), (before, 2));
    // The largest accepted number of repetitions, for batches without a step.
    let reports = fixture.simulate_loop(0, 1, MAX_REPETITIONS).unwrap();
    assert_eq!((reports.len(), fixture.test().steps), (MAX_REPETITIONS, 2));
    // The steps before a failure stay in the sums.
    assert!(fixture.simulate(39).is_none());
    assert_eq!(fixture.test().steps, 40);
    let sum: f64 = times[2..].iter().fold(0., |sum, t| sum + t[0]);
    assert_eq!(fixture.timers().step, sum);

    let mut sums = before;
    for bad in [-1., f64::NAN, f64::INFINITY] {
        let step = PhaseTimers {
            update: bad,
            ..before
        };
        assert!(sums.update_timers(&step).is_none());
    }
    assert_eq!(sums, before);
}

/// The step of a system, measured by the test.
struct Falling {
    system: System,
    step: f64,
}

impl BenchmarkTest for Falling {
    fn execute_step(&mut self) -> Option<()> {
        let start = std::time::Instant::now();
        self.system.step(0.01).ok()?;
        self.step = start.elapsed().as_secs_f64();
        Some(())
    }

    fn system_timers(&self) -> PhaseTimers {
        PhaseTimers {
            step: self.step,
            ..PhaseTimers::default()
        }
    }
}

#[test]
fn system_step_is_measured() {
    let make = || {
        let mut system = System::new(Vec3::new(0., 0., -9.81));
        system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        Falling { system, step: 0. }
    };
    let mut fixture = Benchmark::new(make, 5).unwrap();
    let reports = fixture.simulate_loop(10, 2, 3).unwrap();
    assert!(reports.iter().all(|r| r[0] > 0. && r[1..] == [0.; 9]));
    assert!((fixture.test().system.time() - 0.65).abs() < 1e-12);
}
