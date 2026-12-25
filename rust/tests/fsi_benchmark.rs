//! Replays fsi-benchmark.csv: the real ChFsiBenchmarkTest and ChFsiBenchmarkFixture on the real ChFsiSystem with a
//! scripted clock. The same lengths of the exchanges and sub-steps give the timers of each step and the sums of each
//! batch. Tolerance, declared before the comparison: 1e-15 s for a step, 1e-14 s for a sum (the C++ holds seconds as
//! doubles, the port converts integer nanoseconds), 1e-11 ms for a counter.
use chrono_rs::{
    fsi::{
        benchmark::{Benchmark, BenchmarkTest, BenchmarkTimers, MAX_STEPS},
        CouplingScheme, Error, FsiSystem, SpringFluid,
    },
    math::Vec3,
    physics::{Body, System},
};
use std::cell::Cell;

#[allow(dead_code)]
#[path = "common/sph_replay.rs"]
mod common;

thread_local!(static NOW: Cell<u64> = const { Cell::new(0) });

/// The coupled model whose step `k` lasts the scripted lengths of row `k`: states, fluid, forces, multibody (ns).
struct Scripted {
    system: System,
    fsi: FsiSystem<SpringFluid>,
    rows: Vec<Vec<f64>>,
    calls: usize,
}

impl Scripted {
    fn new(rows: &[Vec<f64>]) -> Self {
        let mut system = System::new(Vec3::new(0., 0., -9.81));
        system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let fluid = SpringFluid::new(vec![Vec3::ZERO], [0.; 5], Vec3::X).unwrap();
        let mut fsi = FsiSystem::new(fluid, &mut system, &[0], 1e-3).unwrap();
        fsi.set_coupling_scheme(CouplingScheme::Sequential);
        fsi.set_clock(Some(|| NOW.get()));
        Self {
            system,
            fsi,
            rows: rows.to_vec(),
            calls: 0,
        }
    }
}

impl BenchmarkTest for Scripted {
    type Fluid = SpringFluid;

    fn execute_step(&mut self) -> Result<(), Error> {
        let r = self.rows.get(self.calls).ok_or(Error::InvalidInput)?;
        let mut step = self.fsi.begin_step(&self.system, 1e-3)?;
        let mut lengths = r[..4].iter();
        while step.advance()? {
            let length = *lengths.next().unwrap() as u64;
            NOW.set(NOW.get() + length);
        }
        assert!(lengths.next().is_none() && step.finish(&mut self.fsi, &mut self.system));
        let t = self.fsi.timers();
        for (a, b) in [t.step, t.cfd, t.mbd, t.fsi].iter().zip(&r[4..]) {
            assert!((a - b).abs() < 1e-15, "step {}: {a} {b}", self.calls);
        }
        self.calls += 1;
        Ok(())
    }

    fn fsi_system(&self) -> &FsiSystem<SpringFluid> {
        &self.fsi
    }

    fn system(&self) -> &System {
        &self.system
    }
}

#[test]
fn batches_match_the_compiled_fixture() {
    let all = common::rows(include_str!("fsi-benchmark.csv"));
    let of = |tag: f64, case: f64| -> Vec<Vec<f64>> {
        let rows = all.iter().filter(|r| r[0] == tag && r[1] == case);
        rows.map(|r| r[2..].to_vec()).collect()
    };
    for case in [0., 1., 2.] {
        let steps: Vec<_> = of(1., case).iter().map(|r| r[1..].to_vec()).collect();
        for quirks in [true, false] {
            let batches = of(2., case);
            let hot = batches.iter().find(|r| r[0] == -1.).map_or(0., |r| r[1]) as usize;
            let mut b = Benchmark::new(Scripted::new(&steps), hot, quirks).unwrap();
            for r in &batches {
                let first = b.test().calls;
                if r[0] >= 0. {
                    b.simulate(r[1] as usize - first).unwrap();
                }
                assert_eq!(b.test().calls, r[1] as usize);
                assert!((b.test().system().time() - r[1] * 1e-3).abs() < 1e-12);
                let t = b.timers();
                let batch = if r[0] >= 0. { first } else { 0 };
                // Documented: the sum of GetTimerStep of the coupling over the batch.
                let sum: f64 = steps[batch..r[1] as usize].iter().map(|s| s[4]).sum();
                let step = if quirks { r[2] } else { sum };
                for (a, e) in [(t.step, step), (t.cfd, r[3]), (t.mbs, r[4])] {
                    assert!((a - e).abs() < 1e-14, "case {case} batch {}: {a} {e}", r[0]);
                }
                assert!(quirks || t.step > t.cfd + t.mbs);
            }
            let r = &of(3., case)[0];
            let report = b.timers().report();
            assert_eq!(
                report.map(|c| c.0),
                ["Step_Total", "CFD_Total", "MBS_Total"]
            );
            for ((_, a), e) in report.iter().zip(r).skip(usize::from(!quirks)) {
                assert!((a - e).abs() < 1e-11, "case {case}: {a} {e}");
            }
        }
    }
}

#[test]
fn rejected_batches() {
    let steps = [vec![1e5, 2e6, 3e5, 5e5, 2.9e-3, 2e-3, 5e-4, 4e-4]];
    let mut b = Benchmark::new(Scripted::new(&steps), 0, false).unwrap();
    assert_eq!(b.timers(), BenchmarkTimers::default());
    assert_eq!(b.simulate(MAX_STEPS + 1), Err(Error::InvalidInput));
    assert_eq!((b.test().calls, b.timers().step), (0, 0.));
    // The script ends after one step: the second fails and the first stays.
    assert_eq!(b.simulate(2), Err(Error::InvalidInput));
    assert_eq!(b.test().calls, 1);
    assert!((b.timers().step - 2.9e-3).abs() < 1e-15);
    // UpdateTimers adds one step, ResetTimers starts from zero, or with the compiled quirks from the last coupling step.
    let fsi = b.test().fsi_system();
    for quirks in [false, true] {
        let mut t = BenchmarkTimers {
            compiled_quirks: quirks,
            ..Default::default()
        };
        t.update(fsi);
        t.update(fsi);
        let step = if quirks { 5e-4 } else { 2.9e-3 };
        for (a, e) in [(t.step, step), (t.cfd, 2e-3), (t.mbs, 5e-4)] {
            assert!((a - 2. * e).abs() < 1e-14, "{a} {e}");
        }
        t.reset(fsi);
        let first = if quirks { 2.9e-3 } else { 0. };
        assert!((t.step - first).abs() < 1e-15 && t.cfd == 0. && t.mbs == 0.);
    }
    b.simulate(0).unwrap();
    assert_eq!(b.timers(), BenchmarkTimers::default());
}
