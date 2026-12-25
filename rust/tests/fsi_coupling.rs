//! Replays fsi-coupling.csv: steps of `ChFsiSystem::DoStepDynamics` compiled from the REAL
//! ChFsiSystem.cpp, ChFsiInterface.cpp and ChFsiFluidSystem.cpp on the host
//! (src/tests/rust/fsi-coupling.sh) with two free bodies of a ChSystemNSC under gravity and a stub
//! fluid, against `fsi::FsiSystem` with the same stub (`fsi::SpringFluid`) and two bodies of a `physics::System`. The
//! stub computes, at the end of each fluid step, from the last body states that it received,
//! the force -(k r + c v + m_a a)(1 + t) and the torque -(k_r w + m_r alpha) + t r x (0.3, -0.2,
//! 0.1) in absolute axes, so the replay checks which body state each fluid step sees (the
//! exchange order of the CONCURRENT and SEQUENTIAL schemes, the frames of the angular
//! quantities), which load each multibody step applies (the force accumulator of
//! `LoadSolidForces`), and the sub-steps of `AdvanceCFD` and `AdvanceMBS`: cases 0 and 1 take one
//! step of each phase per coupling step, cases 2 and 3 cut steps of 4e-4 s (fluid) and 3e-4 s
//! (multibody) at the end of a coupling step of 1e-3 s, and case 3 takes one coupling step of
//! 2e-10 s, below 1e-6 of both step sizes, in which neither phase advances; case 4 takes one of
//! 3.5e-10 s with a fluid step of 3e-4 s and a multibody step of 4e-4 s, in which only the fluid
//! advances. Case 5 has a fluid step of 5e-7 s, below the smallest step of `AdvanceCFD` (1e-6 s),
//! so the fluid takes 100 steps per coupling step of 1e-4 s. Case 6 sets the gravity (0.5, -0.3,
//! -9) (`FsiSystem::set_gravity`) and the frame acceleration 2 sin(2 pi 3 t + 0.4) + 0.5 along
//! (1, 1, 0) (`FrameAcceleration`, `FsiSystem::set_frame_acceleration`), so each coupling step at
//! time t hands both systems g - a(t) (1, 1, 0) / sqrt 2 (`ApplyFrameAcceleration`); case 7
//! advances the multibody phase with one step of the whole coupling step through
//! `FsiSystem::set_mbd_callback` (`MBDCallback::Advance`), under a frame acceleration whose base
//! is the multibody gravity. The gravity that the stub fluid last received is compared too.
//!
//! Tolerance, declared before the comparison: |value - reference| at most 1e-11 max(1,
//! |reference|) for the body states, accelerations, accumulated loads and the fluid clock; the
//! fluid step counts are exact. The multibody step of the port follows the Euler implicit
//! linearized step of ChSystemNSC, whose free-body update rounds differently (measured largest
//! difference printed).
use chrono_rs::{
    fsi::{CouplingScheme, Error, FrameAcceleration, FsiSystem, MbdAdvance, SpringFluid},
    functions,
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::rc::Rc;

const TOLERANCE: f64 = 1e-11;

fn read() -> Vec<Vec<f64>> {
    let text = include_str!("fsi-coupling.csv");
    text.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

struct Check {
    largest: f64,
}

impl Check {
    fn close(&mut self, got: f64, expected: f64, what: &str) {
        let error = (got - expected).abs();
        assert!(
            error <= TOLERANCE * expected.abs().max(1.),
            "{what}: {got} against {expected}"
        );
        self.largest = self.largest.max(error);
    }

    fn close3(&mut self, got: Vec3, expected: &[f64], what: &str) {
        for (k, (g, e)) in [got.x, got.y, got.z].iter().zip(expected).enumerate() {
            self.close(*g, *e, &format!("{what}[{k}]"));
        }
    }
}

/// The cases of fsi-coupling.sh: scheme, fluid step, multibody step, coupling step, steps and
/// the short step in place of step 5.
const CASES: [(CouplingScheme, f64, f64, f64, usize, f64); 9] = [
    (CouplingScheme::Concurrent, 1e-3, 1e-3, 1e-3, 20, 0.),
    (CouplingScheme::Sequential, 1e-3, 1e-3, 1e-3, 20, 0.),
    (CouplingScheme::Concurrent, 4e-4, 3e-4, 1e-3, 20, 0.),
    (CouplingScheme::Sequential, 4e-4, 3e-4, 1e-3, 20, 2e-10),
    (CouplingScheme::Sequential, 3e-4, 4e-4, 1e-3, 20, 3.5e-10),
    (CouplingScheme::Concurrent, 5e-7, 1e-4, 1e-4, 20, 0.),
    (CouplingScheme::Sequential, 1e-3, 1e-3, 1e-3, 20, 0.),
    (CouplingScheme::Concurrent, 4e-4, 3e-4, 1e-3, 20, 0.),
    (CouplingScheme::Concurrent, 4e-4, 3e-4, 1e-3, 20, 0.),
];

/// The frame acceleration of cases 6 and 7: ChFunctionSine(2, 3, 0.4, 0.5) along (1, 1, 0).
fn frame() -> FrameAcceleration {
    let sine = |t: f64| functions::sine(t, 2., 3., 0.4, 0.5)[0];
    FrameAcceleration::new(Vec3::new(1., 1., 0.), Rc::new(sine)).unwrap()
}

fn replay(case: usize) -> f64 {
    let rows: Vec<Vec<f64>> = read().into_iter().filter(|r| r[0] == case as f64).collect();
    let (scheme, step_cfd, step_mbd, h, steps, short) = CASES[case];
    assert_eq!(rows.len(), 2 * (steps + 1), "rows of case {case}");
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    let masses = [2., 3.5];
    let inertia = [Vec3::new(0.02, 0.03, 0.04), Vec3::new(0.05, 0.04, 0.06)];
    for i in 0..2 {
        let r = &rows[i];
        let mut b = Body::new(masses[i], v3(&r[4..7])).unwrap();
        b.inertia = inertia[i];
        b.orientation = Quat::new(r[7], r[8], r[9], r[10]);
        b.velocity = v3(&r[11..14]);
        b.angular_velocity = v3(&r[14..17]);
        system.add_body(b);
    }
    let stub = SpringFluid::new(
        vec![Vec3::new(0.1, -0.2, 0.25), Vec3::new(-0.3, 0.1, 0.5)],
        [50., 3., 0.2, 0.07, 0.002],
        Vec3::new(0.3, -0.2, 0.1),
    )
    .unwrap();
    let mut fsi = FsiSystem::new(stub, &mut system, &[0, 1], step_cfd).unwrap();
    fsi.set_coupling_scheme(scheme);
    if case == 6 {
        assert!(fsi.set_gravity(&mut system, Vec3::new(0.5, -0.3, -9.)));
        assert_eq!(fsi.gravity(), Some(Vec3::new(0.5, -0.3, -9.)));
        // SetGravitationalAcceleration sets the multibody system at once, before any step.
        assert_eq!(system.gravity, Vec3::new(0.5, -0.3, -9.));
    }
    if case >= 6 {
        fsi.set_frame_acceleration(Some(frame()));
    }
    if case == 8 {
        // The C++ defect that case 8 keeps (compiled_quirks): ChBody::UpdateForces caches the
        // gravity force at the last ChSystem::Update, so the first multibody sub-step of every
        // coupling step after the first uses the gravity of the previous one.
        assert!(!fsi.compiled_quirks());
        fsi.set_compiled_quirks(true);
    }
    if case == 7 {
        let one: Rc<MbdAdvance> = Rc::new(|s: &mut System, step: f64, _threshold: f64| {
            s.step(step).map_err(Error::Rigid)
        });
        fsi.set_mbd_callback(Some(one));
    }
    assert!(fsi.set_step_size_mbd(step_mbd));
    let mut check = Check { largest: 0. };
    for (k, pair) in rows.chunks(2).enumerate() {
        if k > 0 {
            let dt = if short > 0. && k == 5 { short } else { h };
            fsi.step(&mut system, dt).unwrap();
        }
        for (i, r) in pair.iter().enumerate() {
            assert_eq!((r[1], r[2]), (k as f64, i as f64));
            let what = format!("case {case} step {k} body {i}");
            let b = system.body(i).unwrap();
            check.close(fsi.time(), r[3], &format!("{what} time"));
            check.close3(b.position, &r[4..7], &format!("{what} position"));
            let q = b.orientation;
            for (n, (g, e)) in [q.w, q.x, q.y, q.z].iter().zip(&r[7..11]).enumerate() {
                check.close(*g, *e, &format!("{what} rotation[{n}]"));
            }
            check.close3(b.velocity, &r[11..14], &format!("{what} velocity"));
            check.close3(
                b.angular_velocity,
                &r[14..17],
                &format!("{what} angular velocity"),
            );
            check.close3(b.acceleration, &r[17..20], &format!("{what} acceleration"));
            check.close3(
                b.angular_acceleration,
                &r[20..23],
                &format!("{what} angular acceleration"),
            );
            let acc = b.accumulator(0).unwrap();
            check.close3(acc.force, &r[23..26], &format!("{what} force"));
            check.close3(acc.torque, &r[26..29], &format!("{what} torque"));
            check.close(fsi.fluid().clock().0, r[29], &format!("{what} fluid time"));
            assert_eq!(fsi.fluid().clock().1 as f64, r[30], "{what} fluid steps");
            check.close3(
                fsi.fluid().gravity(),
                &r[31..34],
                &format!("{what} fluid gravity"),
            );
        }
    }
    println!("case {case}: largest difference {}", check.largest);
    check.largest
}

#[test]
fn concurrent_coupling_matches_the_reference() {
    replay(0);
}

#[test]
fn sequential_coupling_matches_the_reference() {
    replay(1);
}

#[test]
fn concurrent_substeps_match_the_reference() {
    replay(2);
}

#[test]
fn sequential_substeps_and_a_short_step_match_the_reference() {
    replay(3);
}

#[test]
fn a_step_that_only_the_fluid_takes_matches_the_reference() {
    replay(4);
}

#[test]
fn a_fluid_step_below_the_smallest_step_is_raised() {
    replay(5);
}

#[test]
fn the_stale_gravity_of_the_compiled_multibody_sub_steps_is_reproduced() {
    replay(8);
}

/// The documented coupling hands each multibody sub-step the gravity of its coupling step;
/// `compiled_quirks` gives the first sub-step of every coupling step after the first the gravity
/// of the previous one. A free body (a stub without stiffness or damping) with three sub-steps of
/// 1/3 s per coupling step of 1 s under the gravity (0, 0, -t - 1) at the start time t of each
/// step: by default the velocity after two steps is -(1 + 2) = -3 m/s; with the quirk the first
/// sub-step of the second step still takes -1, so the velocity is -(1 + (1 + 2 + 2) / 3) m/s.
#[test]
fn the_compiled_gravity_delay_differs_from_the_documented_coupling() {
    let speed = |quirks: bool| {
        let mut system = System::new(Vec3::ZERO);
        system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let stub = SpringFluid::new(vec![Vec3::ZERO], [0.; 5], Vec3::X).unwrap();
        let mut fsi = FsiSystem::new(stub, &mut system, &[0], 1. / 3.).unwrap();
        fsi.set_compiled_quirks(quirks);
        assert_eq!(fsi.compiled_quirks(), quirks);
        fsi.set_frame_acceleration(Some(
            FrameAcceleration::new(Vec3::Z, Rc::new(|t: f64| t + 1.)).unwrap(),
        ));
        for _ in 0..2 {
            fsi.step(&mut system, 1.).unwrap();
        }
        system.body(0).unwrap().velocity.z
    };
    let (documented, compiled) = (speed(false), speed(true));
    assert!((documented + 3.).abs() < 1e-12, "{documented}");
    assert!((compiled + 1. + 5. / 3.).abs() < 1e-12, "{compiled}");
}

#[test]
fn gravity_and_a_frame_acceleration_match_the_reference() {
    replay(6);
}

#[test]
fn a_multibody_callback_and_the_base_gravity_match_the_reference() {
    replay(7);
}

/// The setters of `ChFsiSystem` without a reference value: the verbose flag, the real-time
/// factors and timers under a deterministic clock (1 ms per reading), the replaced fluid, and
/// rejected input that leaves the coupling unchanged.
#[test]
fn timers_flags_and_rejections() {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NOW: AtomicU64 = AtomicU64::new(0);
    fn clock() -> u64 {
        NOW.fetch_add(1_000_000, Ordering::Relaxed)
    }
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    system.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let stub = SpringFluid::new(vec![Vec3::ZERO], [1., 0., 0., 0., 0.], Vec3::X).unwrap();
    let mut fsi = FsiSystem::new(stub.clone(), &mut system, &[0], 1e-3).unwrap();
    assert!(fsi.verbose());
    fsi.set_verbose(false);
    assert!(!fsi.verbose());
    assert_eq!((fsi.rtf(), fsi.ratio_mbd()), (-1., -1.));
    fsi.step(&mut system, 1e-3).unwrap();
    // Without a clock the timers stay zero and the factors keep their values.
    assert_eq!(fsi.timers().step, 0.);
    assert_eq!(fsi.rtf(), -1.);
    fsi.set_clock(Some(clock));
    fsi.step(&mut system, 1e-3).unwrap();
    // CONCURRENT: the multibody sub-step and the fluid sub-step take 1 ms each; the step timer
    // spans both phases with their timer reads (5 ms), not the exchanges, which take 1 ms.
    let close = |a: f64, b: f64| (a - b).abs() < 1e-15;
    let t = fsi.timers();
    assert!(
        close(t.mbd, 1e-3) && close(t.cfd, 1e-3) && close(t.fsi, 1e-3) && close(t.step, 5e-3),
        "{t:?}"
    );
    assert!(close(fsi.rtf(), 5.) && close(fsi.ratio_mbd(), 1.));
    let (rtf_cfd, rtf_mbd) = fsi.rtf_phases();
    assert!(close(rtf_cfd, 1.) && close(rtf_mbd, 1.));
    // SEQUENTIAL with two multibody sub-steps of 0.5 ms: the phase timers keep the last sub-step
    // (GetTimerStep of each system), the step timer spans the two exchanges too (11 ms).
    fsi.set_coupling_scheme(CouplingScheme::Sequential);
    assert!(fsi.set_step_size_mbd(5e-4));
    fsi.step(&mut system, 1e-3).unwrap();
    let t = fsi.timers();
    assert!(
        close(t.mbd, 1e-3) && close(t.cfd, 1e-3) && close(t.fsi, 2e-3) && close(t.step, 11e-3),
        "{t:?}"
    );
    assert!(close(fsi.rtf(), 11.));
    let (rtf_cfd, rtf_mbd) = fsi.rtf_phases();
    assert!(close(rtf_cfd, 1.) && close(rtf_mbd, 2.));
    // SetStepSizeCFD after construction: 0.25 ms gives four fluid sub-steps per 1 ms; a step
    // that is not positive is refused, unchanged.
    let frames = fsi.fluid().clock().1;
    for bad in [0., -1., f64::NAN] {
        assert!(!fsi.set_step_size_cfd(bad));
    }
    assert!(fsi.set_step_size_cfd(2.5e-4));
    assert_eq!(fsi.step_sizes().0, 2.5e-4);
    fsi.step(&mut system, 1e-3).unwrap();
    assert_eq!(fsi.fluid().clock().1, frames + 4);
    fsi.set_rtf(0.5);
    assert_eq!(fsi.rtf(), 0.5);
    // A step in stages: two multibody sub-steps, four fluid sub-steps and the two exchanges, each
    // its own stage; nothing changes before the end, and the result is that of one call.
    let (mut one, mut one_system) = (fsi.clone(), system.clone());
    one.step(&mut one_system, 1e-3).unwrap();
    let (untouched, untouched_system) = (fsi.clone(), system.clone());
    let seen = |s: &System| {
        let b = s.body(0).unwrap();
        (s.time(), b.position, b.velocity, b.accumulator_count())
    };
    let mut staged = fsi.begin_step(&system, 1e-3).unwrap();
    let mut stages = 0;
    while staged.advance().unwrap() {
        stages += 1;
        assert!(!staged.clone().finish(&mut fsi, &mut system));
        assert!(fsi == untouched && seen(&system) == seen(&untouched_system));
    }
    assert_eq!(stages, 8);
    assert!(staged.finish(&mut fsi, &mut system));
    assert_eq!((fsi.fluid(), fsi.time()), (one.fluid(), one.time()));
    assert_eq!(seen(&system), seen(&one_system));
    assert!(close(fsi.rtf(), one.rtf()));
    fsi.set_rtf(0.5);
    // AttachMultibodySystem: as many bodies as before, each known, once, with a free accumulator.
    let mut other = System::new(Vec3::ZERO);
    other.add_body(Body::new(3., Vec3::X).unwrap());
    let (kept, empty) = (fsi.clone(), other.clone());
    for bad in [&[][..], &[1], &[0, 0]] {
        assert!(!fsi.attach_multibody_system(&mut other, bad));
        assert!(fsi == kept && seen(&other) == seen(&empty));
    }
    let mut attached = fsi.clone();
    assert!(attached.attach_multibody_system(&mut other, &[0]));
    assert_eq!(attached.time(), fsi.time());
    attached.step(&mut other, 1e-3).unwrap();
    // The spring pulls the body of the new system, 1 m from its anchor, back.
    assert!(attached.body_load(0).unwrap().0.x < -0.9);
    assert!(other.body(0).unwrap().velocity.x < 0.);
    // Another system starts without loads, and with compiled_quirks its first sub-step takes its
    // own gravity, not the one that the system before it left.
    assert!(attached.attach_multibody_system(&mut other, &[0]));
    assert_eq!(attached.body_load(0).unwrap().0, Vec3::ZERO);
    let (mut quirks, mut falling) = (fsi.clone(), system.clone());
    quirks.set_compiled_quirks(true);
    quirks.step(&mut falling, 1e-3).unwrap();
    let mut still = empty.clone();
    assert!(quirks.attach_multibody_system(&mut still, &[0]));
    quirks.step(&mut still, 1e-3).unwrap();
    assert_eq!(still.body(0).unwrap().velocity.z, 0.);
    // GetRatioMBD is the multibody timer over the fluid timer: a callback that reads the clock
    // twice takes 3 ms against the 1 ms of the fluid.
    let mut slow = fsi.clone();
    slow.set_mbd_callback(Some(Rc::new(|_: &mut System, _: f64, _: f64| {
        clock();
        clock();
        Ok(())
    })));
    slow.step(&mut system.clone(), 1e-3).unwrap();
    assert!(close(slow.timers().mbd, 3e-3) && (slow.ratio_mbd() - 3.).abs() < 1e-12);
    // A fluid with another body count is refused; one with the same count replaces the fluid.
    let two = SpringFluid::new(vec![Vec3::ZERO; 2], [1., 0., 0., 0., 0.], Vec3::X).unwrap();
    assert!(!fsi.attach_fluid_system(two, &system));
    assert!(fsi.attach_fluid_system(stub, &system));
    assert_eq!(fsi.fluid().clock(), (0., 0));
    fsi.fluid_mut();
    // A non-finite gravity and a zero frame direction are refused, unchanged.
    let before = fsi.clone();
    let g = system.gravity;
    assert!(!fsi.set_gravity(&mut system, Vec3::new(f64::NAN, 0., 0.)));
    assert!(fsi == before && system.gravity == g);
    assert!(FrameAcceleration::new(Vec3::ZERO, Rc::new(|_t: f64| 1.)).is_none());
    // A frame acceleration that turns the gravity non-finite refuses the step, unchanged.
    fsi.set_frame_acceleration(Some(
        FrameAcceleration::new(Vec3::Z, Rc::new(|_t: f64| f64::INFINITY)).unwrap(),
    ));
    let before = fsi.clone();
    assert_eq!(fsi.step(&mut system, 1e-3), Err(Error::InvalidInput));
    assert!(fsi == before && system.gravity == g);
    assert_eq!(fsi.frame_acceleration().unwrap().direction(), Vec3::Z);
}
