//! What ChSystemMulticore keeps about its run (src/tests/rust/multicore-run.sh):
//! the timers of a step, the thread counts and the contact container, in
//! ChSystemMulticoreNSC and ChSystemMulticoreSMC. Counts and texts must be
//! equal; a time is a sum of integer milliseconds.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::contacts::{AddContactCallback, ContactContainer};
use chrono_rs::multicore_contact::settings::LoggingLevel;
use chrono_rs::multicore_contact::shafts::{Shaft, ShaftLink};
use chrono_rs::multicore_contact::step_timers::{RunControl, ThreadTuner, TimedStep};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};
use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

/// Largest absolute difference of a time, s, declared before any comparison.
const TOL: f64 = 1e-15;
const MS: u64 = 1_000_000;

thread_local! {
    static READINGS: Cell<u64> = const { Cell::new(0) };
}

// k^2 ms at reading k.
fn clock() -> u64 {
    let k = READINGS.get() + 1;
    READINGS.set(k);
    k * k * MS
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("multicore-run.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn bodies(contact: bool) -> [(RigidBody, ShapeInstance); 2] {
    let instance = |shape, z| ShapeInstance {
        shape,
        position: Vec3::new(0., 0., z),
        rotation: Quat::IDENTITY,
    };
    let body = |z| {
        let at = Vec3::new(0., 0., z);
        RigidBody::new(1., Vec3::new(1., 1., 1.), Vec3::ZERO, at, Quat::IDENTITY).unwrap()
    };
    let mut floor = body(0.);
    floor.set_fixed(true);
    let half = Vec3::new(2., 2., 0.1);
    let ball = body(if contact { 0.0999 } else { 1. });
    [
        (floor, instance(ModelShape::Box { half }, -0.1)),
        (ball, instance(ModelShape::Sphere { radius: 0.1 }, 0.)),
    ]
}

fn shafts() -> [Shaft; 2] {
    [Shaft::default(); 2]
}

fn nsc(contact: bool, gear: bool) -> SystemNsc {
    let mut sys = SystemNsc::new();
    for (body, shape) in bodies(contact) {
        sys.add_body(body, &[(shape, ContactMaterialNsc::default())])
            .unwrap();
    }
    if gear {
        for s in shafts() {
            sys.add_shaft(s).unwrap();
        }
        sys.add_shaft_link(ShaftLink::gear(0, 1, 2.).unwrap())
            .unwrap();
    }
    sys
}

fn smc(contact: bool, gear: bool) -> SystemSmc {
    let mut sys = SystemSmc::new();
    for (body, shape) in bodies(contact) {
        sys.add_body(body, &[(shape, ContactMaterialSmc::default())])
            .unwrap();
    }
    if gear {
        for s in shafts() {
            sys.add_shaft(s).unwrap();
        }
        sys.add_shaft_link(ShaftLink::gear(0, 1, 2.).unwrap())
            .unwrap();
    }
    sys
}

fn runs(c: &RunControl) -> Vec<f64> {
    [
        "step",
        "update",
        "collision",
        "advance",
        "ChIterativeSolverMulticore_Setup",
        "ChIterativeSolverMulticore_Matrices",
        "ChIterativeSolverMulticore_Solve",
        "ChIterativeSolverMulticore_Stab",
        "ChIterativeSolverMulticoreSMC_ProcessContact",
    ]
    .iter()
    .map(|n| f64::from(c.timers().runs(n)))
    .collect()
}

#[test]
fn logging_level_has_the_compiled_values() {
    let expected = &rows(0.)[0][1..];
    let levels = [
        LoggingLevel::None,
        LoggingLevel::Info,
        LoggingLevel::Trace,
        LoggingLevel::Warning,
        LoggingLevel::Error,
    ];
    assert_eq!(LoggingLevel::ALL, levels);
    assert_eq!(levels.map(|l| f64::from(l as i32)), expected);
}

#[test]
fn a_step_runs_the_timers_of_the_compiled_step() {
    let reference = rows(1.);
    assert_eq!(reference.len(), 12);
    for scene in 0..6 {
        let of_scene: Vec<_> = reference
            .iter()
            .filter(|r| r[1] == f64::from(scene))
            .collect();
        let (contact, gear) = match scene {
            0 | 3 => (false, false),
            4 => (true, false),
            _ => (true, true),
        };
        let mut n = nsc(contact, gear);
        let mut s = smc(contact, gear);
        if scene == 2 {
            n.step(1e-3).unwrap();
        }
        for row in of_scene {
            let (contacts, control, bilaterals) = if scene < 3 {
                let r = if scene == 2 {
                    n.solve_system(1e-3)
                } else {
                    n.step(1e-3)
                };
                let rows = n.last_rows().unwrap().problem().bilaterals();
                (r.unwrap().contacts, n.control(), rows)
            } else {
                let r = s.step(1e-4).unwrap();
                (r.contacts, s.control(), s.bilateral_impulses().len())
            };
            assert_eq!(runs(control), row[3..12], "scene {scene}");
            assert_eq!(contacts as f64, row[12]);
            assert_eq!(bilaterals as f64, row[13]);
            assert_eq!(control.timer_setup(), row[14]);
            // Without a clock every time is zero.
            assert_eq!(control.timer_step(), 0.);
        }
    }
}

#[test]
fn step_stats_give_the_compiled_text() {
    let (smooth, plain) = include_str!("multicore-run.txt")
        .split_once("==========\n")
        .unwrap();
    let mut n = nsc(true, true);
    n.control_mut().set_clock(Some(clock));
    READINGS.set(0);
    n.step(1e-3).unwrap();
    assert_eq!(n.step_stats(), plain);
    let mut s = smc(true, true);
    s.control_mut().set_clock(Some(clock));
    READINGS.set(0);
    s.step(1e-4).unwrap();
    assert_eq!(s.step_stats(), smooth);
}

// step, update, collision, broad, narrow, advance, setup, jacobian, solve,
// stabilization, contact forces; ms.
fn times(c: &RunControl) -> [f64; 11] {
    [
        c.timer_step(),
        c.timer_update(),
        c.timer_collision(),
        c.timer_collision_broad(),
        c.timer_collision_narrow(),
        c.timer_advance(),
        c.timer_ls_setup(),
        c.timer_jacobian(),
        c.timer_ls_solve(),
        c.timer_stabilization(),
        c.timer_process_contact(),
    ]
}

fn assert_times(c: &RunControl, ms: [f64; 11]) {
    for (got, want) in times(c).iter().zip(ms) {
        assert!((got - want * 1e-3).abs() <= TOL, "{got} {want}");
    }
}

#[test]
fn each_timer_reads_its_own_phase() {
    let mut n = nsc(true, true);
    n.control_mut().set_clock(Some(clock));
    READINGS.set(0);
    n.step(1e-3).unwrap();
    // Readings 1 to 22 of k^2 ms, in the order of the C++ step.
    let expected = [483., 46., 65., 11., 15., 261., 23., 27., 99., 33., 0.];
    assert_times(n.control(), expected);
    // Each step starts from zero.
    READINGS.set(0);
    n.step(1e-3).unwrap();
    assert_times(n.control(), expected);
    // SolveSystem has no second update.
    READINGS.set(0);
    n.solve_system(1e-3).unwrap();
    assert_times(
        n.control(),
        [399., 5., 65., 11., 15., 261., 23., 27., 99., 33., 0.],
    );
    let mut s = smc(true, true);
    s.control_mut().set_clock(Some(clock));
    READINGS.set(0);
    s.step(1e-4).unwrap();
    assert_times(
        s.control(),
        [483., 46., 65., 11., 15., 261., 27., 31., 0., 35., 23.],
    );
}

fn finish<S, R>(mut step: TimedStep<S, R>) -> (S, Option<R>) {
    READINGS.set(0);
    loop {
        if let Some(out) = step.resume(clock()) {
            assert!(step.resume(0).is_none());
            assert!(step.cancel().is_none());
            return out;
        }
    }
}

#[test]
fn a_timed_step_is_the_step() {
    let mut n = nsc(true, true);
    n.control_mut().set_clock(Some(clock));
    let mut s = smc(true, true);
    s.control_mut().set_clock(Some(clock));
    for _ in 0..3 {
        let (tn, rn) = finish(n.clone().timed_step(1e-3));
        let (ts, rs) = finish(s.clone().timed_step(1e-4));
        READINGS.set(0);
        assert_eq!(n.step(1e-3), rn);
        READINGS.set(0);
        assert_eq!(s.step(1e-4), rs);
        assert_eq!(n.time(), tn.time());
        assert_eq!(n.velocities(), tn.velocities());
        assert_eq!(times(n.control()), times(tn.control()));
        assert_eq!(times(s.control()), times(ts.control()));
        for (a, b) in [(n.bodies(), tn.bodies()), (s.bodies(), ts.bodies())] {
            for (a, b) in a.iter().zip(b) {
                assert_eq!(a.position(), b.position());
                assert_eq!(a.velocity(), b.velocity());
            }
        }
    }
    let (solved, _) = finish(n.clone().timed_solve_system(1e-3));
    assert_eq!(solved.time(), n.time());
    n.solve_system(1e-3).unwrap();
    assert_eq!(solved.velocities(), n.velocities());
}

#[test]
fn a_cancelled_step_gives_the_system_back() {
    // Every reading of a step can be its last.
    for readings in 0..22 {
        let (n, s) = (nsc(true, true), smc(true, true));
        let mut tn = n.clone().timed_step(1e-3);
        let mut ts = s.clone().timed_step(1e-4);
        for k in 0..readings {
            assert!(tn.resume(k).is_none() && ts.resume(k).is_none());
        }
        let (mut tn, mut ts) = (tn.cancel().unwrap(), ts.cancel().unwrap());
        assert_eq!((tn.time(), ts.time()), (0., 0.));
        assert_eq!(times(tn.control()), [0.; 11]);
        assert_eq!(runs(tn.control()), [0.; 9]);
        assert_eq!(runs(ts.control()), [0.; 9]);
        // The next step is that of the system itself.
        let (mut n, mut s) = (n, s);
        assert_eq!(tn.step(1e-3), n.step(1e-3));
        assert_eq!(ts.step(1e-4), s.step(1e-4));
        assert_eq!(tn.velocities(), n.velocities());
        assert_eq!(ts.bilateral_impulses(), s.bilateral_impulses());
        assert_eq!(ts.bodies()[1].velocity(), s.bodies()[1].velocity());
    }
}

#[test]
fn a_refused_step_keeps_the_times() {
    let mut n = nsc(true, true);
    n.control_mut().set_clock(Some(clock));
    READINGS.set(0);
    n.step(1e-3).unwrap();
    let before = times(n.control());
    assert!(n.step(f64::NAN).is_none());
    let (kept, report) = finish(n.clone().timed_step(-1.));
    assert_eq!(report, None);
    assert_eq!(times(kept.control()), before);
    assert_eq!(times(n.control()), before);
    // A clock that goes back gives empty intervals.
    fn back() -> u64 {
        1_000_000 - clock() / MS
    }
    n.control_mut().set_clock(Some(back));
    READINGS.set(0);
    n.step(1e-3).unwrap();
    assert_eq!(times(n.control()), [0.; 11]);
}

#[test]
fn recompute_threads_follows_the_compiled_search() {
    let reference = rows(2.);
    assert_eq!(reference.len(), 4 * 260);
    for run in reference.chunks(260) {
        let limits = [run[0][1] as i32, run[0][2] as i32];
        let mut n = nsc(false, false);
        let mut s = smc(false, false);
        assert!(!n.control_mut().recompute_threads(1.));
        assert_eq!(n.control().current_threads(), 2);
        assert!(n.control_mut().enable_thread_tuning(limits[0], limits[1]));
        assert!(s.control_mut().enable_thread_tuning(limits[0], limits[1]));
        assert_eq!(n.control().thread_tuning(), Some(limits));
        let mut tuner = ThreadTuner::default();
        for row in run {
            for c in [n.control_mut(), s.control_mut()] {
                assert!(c.recompute_threads(row[4]));
                let got = [c.current_threads(), c.team()].map(f64::from);
                assert_eq!(got, row[5..7], "call {}", row[3]);
            }
            tuner.recompute(row[4], limits[0], limits[1]);
            assert_eq!(f64::from(tuner.current_threads()), row[5]);
        }
    }
}

#[test]
fn a_step_tunes_the_threads_and_solve_system_does_not() {
    let mut n = nsc(false, false);
    assert!(n.control_mut().enable_thread_tuning(1, 8));
    for _ in 0..50 {
        n.step(1e-3).unwrap();
        n.solve_system(1e-3).unwrap();
    }
    assert_eq!(n.control().current_threads(), 2);
    n.step(1e-3).unwrap();
    assert_eq!(n.control().current_threads(), 4);
    // Ten steps later the mean time is the same, not longer: the two more
    // threads stay (ChSystemMulticore.cpp:603).
    for _ in 0..10 {
        n.step(1e-3).unwrap();
    }
    assert_eq!(n.control().current_threads(), 4);
    // EnableThreadTuning sets the team at once (ChSystemMulticore.cpp:709).
    let mut other = nsc(false, false);
    assert_eq!(other.control().team(), 1);
    assert!(other.control_mut().enable_thread_tuning(2, 8));
    assert_eq!(other.control().team(), 2);
    for limits in [[0, 4], [5, 4], [-1, -1]] {
        assert!(!n.control_mut().enable_thread_tuning(limits[0], limits[1]));
        assert_eq!(n.control().thread_tuning(), Some([1, 8]));
    }
    for seconds in [-1., f64::NAN, f64::INFINITY] {
        assert!(!n.control_mut().recompute_threads(seconds));
    }
}

#[test]
fn set_num_threads_gives_the_compiled_counts() {
    let reference = rows(3.);
    assert_eq!(reference.len(), 4);
    for row in reference {
        let [a, b, c] = [1, 2, 3].map(|k| row[k] as i32);
        let mut n = nsc(false, false);
        let mut s = smc(false, false);
        n.set_num_threads(a, b, c);
        s.set_num_threads(a, b, c);
        for control in [n.control(), s.control()] {
            assert_eq!(control.num_threads().map(f64::from), row[4..7]);
            assert_eq!(f64::from(control.team()), row[7]);
        }
    }
}

#[test]
fn set_contact_container_replaces_the_callback() {
    let reference = rows(4.);
    assert_eq!(reference.len(), 10);
    for (row, quirks) in reference.iter().flat_map(|r| [(r, false), (r, true)]) {
        let calls = [(); 2].map(|()| Arc::new(AtomicUsize::new(0)));
        let count = |k: usize| {
            let calls = Arc::clone(&calls[k]);
            move || {
                calls.fetch_add(1, Ordering::Relaxed);
            }
        };
        let container = |k: usize, smooth: bool| {
            let count = count(k);
            if smooth {
                ContactContainer::Smc(Some(AddContactCallback::new(move |_, _| count())))
            } else {
                ContactContainer::Nsc(Some(AddContactCallback::new(move |_, _| count())))
            }
        };
        let smooth = row[1] == 1.;
        let mut n = SystemNsc::with_quirks(quirks);
        let mut s = SystemSmc::with_quirks(quirks);
        for (body, shape) in bodies(true) {
            n.add_body(
                body.clone(),
                &[(shape.clone(), ContactMaterialNsc::default())],
            )
            .unwrap();
            s.add_body(body, &[(shape, ContactMaterialSmc::default())])
                .unwrap();
        }
        let mut set = |c: ContactContainer| {
            if smooth {
                s.set_contact_container(c)
            } else {
                n.set_contact_container(c)
            }
        };
        assert!(set(container(0, smooth)));
        match row[2] as i32 {
            1 => assert!(set(container(1, smooth))),
            2 => assert!(!set(container(1, !smooth))),
            3 | 4 if smooth == (row[2] == 3.) => {
                assert_eq!(set(ContactContainer::Smc(None)), smooth);
            }
            3 | 4 => assert_eq!(set(ContactContainer::Nsc(None)), !smooth),
            _ => {}
        }
        if smooth {
            s.step(1e-3).unwrap();
        } else {
            n.step(1e-3).unwrap();
        }
        let got = calls.map(|c| c.load(Ordering::Relaxed) as f64);
        // Every C++ container registers its callback in the system
        // (ChContactContainerMulticore.h:44). By default the callback comes
        // from the container in use: an ignored one changes nothing and one
        // without a callback has none.
        let documented = [[1., 0.], [0., 1.], [1., 0.], [0., 0.], [1., 0.]][row[2] as usize];
        let expected = if quirks { &row[3..5] } else { &documented };
        assert_eq!(got, expected, "case {} quirks {quirks}", row[2]);
    }
}
