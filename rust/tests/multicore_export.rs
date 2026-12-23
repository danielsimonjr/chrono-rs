//! Replay of multicore-export.csv (src/tests/rust/multicore-export.sh): the
//! text of OutputEigenVector, OutputEigenMatrix, PrintMatrix and
//! PrintReport, with ExportCurrentSystem and the named timers of
//! ChTimerMulticore against values computed by hand.

use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::export::{
    export_current_system, output_matrix, output_vector, print_matrix, MAX_PRINTED_VALUES,
};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::timers::{TimerData, TimerSet, MAX_TIMERS};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

const TABLE: &str = include_str!("multicore-export.csv");

fn text(kind: usize) -> String {
    let mut out = String::new();
    for line in TABLE.lines() {
        let bytes: Vec<u8> = line.split(',').map(|v| v.parse().unwrap()).collect();
        if usize::from(bytes[0]) == kind {
            out += std::str::from_utf8(&bytes[1..]).unwrap();
            out.push('\n');
        }
    }
    out
}

fn scene() -> SystemNsc {
    scene_with(false)
}

fn scene_with(compiled_quirks: bool) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(compiled_quirks);
    sys.set_solver_settings(SolverSettings {
        max_iteration_sliding: 20,
        ..SolverSettings::default()
    });
    sys.collision_mut().set_envelope(0.005).unwrap();
    let mut material = ContactMaterialNsc::default();
    material.friction.set_friction(0.4);
    for k in 0..3 {
        let at = Vec3::new(0.5 * k as f64, 0.25, 0.1496);
        let mut b = RigidBody::new(
            0.4,
            Vec3::new(0.004, 0.005, 0.006),
            Vec3::ZERO,
            if k == 0 { Vec3::ZERO } else { at },
            Quat::IDENTITY,
        )
        .unwrap();
        b.set_fixed(k == 0);
        let half = Vec3::new(2., 2., 0.1);
        let (shape, z) = if k == 0 {
            (ModelShape::Box { half }, -0.1)
        } else {
            assert!(b.set_velocity(Vec3::new(0.5, -0.25 * k as f64, 0.)));
            (ModelShape::Sphere { radius: 0.15 }, 0.)
        };
        let instance = ShapeInstance {
            shape,
            position: Vec3::new(0., 0., z),
            rotation: Quat::IDENTITY,
        };
        sys.add_body(b, &[(instance, material)]).unwrap();
    }
    sys
}

#[test]
fn the_export_writes_the_compiled_text() {
    let mut sys = scene();
    assert!(export_current_system(&sys).is_none());
    assert!(sys.stage_rhs().is_empty() && sys.last_mode().is_none());
    for _ in 0..3 {
        sys.step(0.002).unwrap();
    }
    let out = export_current_system(&sys).unwrap();
    assert_eq!(out.r, text(0));
    assert_eq!(out.b, text(1));
    assert_eq!(out.d_t, text(2));
    assert_eq!(out.m_inv, text(3));
    let m_inv = sys.last_rows().unwrap().m_inv();
    assert_eq!(print_matrix(18, 18, &m_inv).unwrap(), text(4));
    // The friction of each contact, then -1 for its two sliding rows.
    let mu = output_vector(&[f64::from(0.4f32), -1., -1.]);
    assert_eq!(out.friction, mu.repeat(2));
    assert_eq!(sys.last_mode(), Some(Mode::Sliding));
}

#[test]
fn text_helpers_check_their_input() {
    assert_eq!(output_vector(&[]), "");
    assert_eq!(output_matrix(2, 3, &[]), "2 3\n");
    assert_eq!(
        output_matrix(2, 3, &[(1, 2, -1234.5)]),
        "2 3\n1 2 -1.2345000000000000e+03\n"
    );
    let printed = print_matrix(2, 2, &[(0, 1, 1. / 3.), (1, 0, 2e-7)]).unwrap();
    assert_eq!(printed, "2 2\n0 0 0.333333 \n1 2e-07 0 \n");
    assert!(print_matrix(2, 2, &[(2, 0, 1.)]).is_none());
    assert!(print_matrix(2, 2, &[(0, 2, 1.)]).is_none());
    assert!(print_matrix(1, MAX_PRINTED_VALUES, &[]).is_some());
    assert!(print_matrix(1, MAX_PRINTED_VALUES + 1, &[]).is_none());
    assert!(print_matrix(usize::MAX, 2, &[]).is_none());
}

#[test]
fn timers_count_runs_and_intervals() {
    let mut set = TimerSet::default();
    for name in ["step", "advance", "collision"] {
        assert!(set.add_timer(name));
    }
    assert_eq!(set.report(0).unwrap(), text(5));
    assert_eq!(set.total_timers(), 3);
    assert!(set.start("step", 1_000_000_000));
    // While running: the current interval; the others stay.
    assert_eq!(set.time("step", 1_250_000_000), Some(0.25));
    assert!(set.stop("step", 1_500_000_000));
    assert!(set.start("step", 5_000_000_000) && set.stop("step", 6_000_000_000));
    assert_eq!((set.time("step", 0), set.runs("step")), (Some(1.5), 2));
    let step: &TimerData = set.timer("step").unwrap();
    assert_eq!(step.seconds(0), Some(1.5));
    assert_eq!((step.milliseconds(0), step.runs()), (Some(1500.), 2));
    // An unknown name throws in C++ for start and stop and reads as zero.
    assert!(!set.start("none", 0) && !set.stop("none", 0));
    assert_eq!((set.time("none", 0), set.runs("none")), (Some(0.), 0));
    assert!(set.timer("none").is_none());
    // A clock that runs back changes nothing.
    assert!(set.start("advance", 100));
    assert!(!set.stop("advance", 99));
    assert_eq!(set.time("advance", 99), None);
    assert_eq!(set.report(99), None);
    assert!(set.stop("advance", 100));
    let report = set.report(0).unwrap();
    assert!(report.contains("Name:\tstep\t1.5\n"), "{report}");
    // Adding a name again replaces the timer and still counts.
    assert!(set.add_timer("step"));
    assert_eq!((set.total_timers(), set.runs("step")), (4, 0));
    assert!(set.start("collision", 0) && set.stop("collision", 2_000_000_000));
    set.reset();
    let kept = (set.time("collision", 0), set.runs("collision"));
    assert_eq!(kept, (Some(0.), 0));
    let mut timer = TimerData::default();
    timer.start(5);
    assert!(!timer.stop(4) && timer.stop(1_000_000_005));
    timer.reset();
    assert_eq!((timer.seconds(0), timer.runs()), (Some(0.), 0));
    // The limit counts names; a known name still fits.
    let mut full = TimerSet::default();
    assert!((0..MAX_TIMERS).all(|i| full.add_timer(&i.to_string())));
    assert!(!full.add_timer("more"));
    assert!(full.add_timer("0"));
    assert_eq!(full.total_timers(), MAX_TIMERS + 1);
}

#[test]
fn the_compiled_export_is_refused() {
    // ExportCurrentSystem throws std::bad_alloc before it writes a file:
    // `VectorType fric(num_constraints, -2)` (ChDataManager.cpp:85) is a
    // size of n by -2. With `compiled_quirks` the call is refused and the
    // system keeps its state; without it the friction file holds the
    // values that the comment asks for.
    let mut sys = scene_with(true);
    for _ in 0..3 {
        sys.step(0.002).unwrap();
    }
    let before = sys.bodies().to_vec();
    assert!(export_current_system(&sys).is_none());
    assert_eq!(sys.bodies(), &before[..]);
    let mut documented = scene_with(false);
    documented.step(0.002).unwrap();
    assert!(export_current_system(&documented).is_some());
}
