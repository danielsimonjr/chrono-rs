//! Settings of ChSystem that hold a value (SetName, GetName, SetChTime, SetGravityX, SetGravityY, SetGravityZ,
//! GetGravitationalAcceleration, SetNumThreads and its getters), replayed against `core-system-settings.csv`
//! (src/tests/rust/core-system-settings.sh).
use chrono_rs::{
    math::Vec3,
    physics::{object::MAX_NAME, Body, CompiledQuirks, System},
};

/// Absolute tolerance, declared before the comparison: the getters copy values; the one step of a free body
/// multiplies the preset gravity by the step twice.
const TOLERANCE: f64 = 1e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-system-settings.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn check(rows: &[Vec<f64>], case: usize, got: [f64; 3]) {
    let row = &rows[case];
    assert_eq!(row[0] as usize, case);
    for (g, e) in got.iter().zip(&row[1..]) {
        assert!(
            (g - e).abs() <= TOLERANCE,
            "case {case}: {got:?} vs {row:?}"
        );
    }
}

fn threads(sys: &System) -> [f64; 3] {
    [
        sys.num_threads_chrono(),
        sys.num_threads_collision(),
        sys.num_threads_eigen(),
    ]
    .map(f64::from)
}

#[test]
fn settings_replay_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), 16);
    let mut sys = System::default();
    let g = sys.gravity;
    check(&rows, 0, [g.x, g.y, g.z]);
    check(&rows, 1, threads(&sys));
    // The compiled thread counts: a non-positive collision or Eigen count takes the unclamped Chrono count.
    sys.set_compiled_quirks(CompiledQuirks {
        raw_thread_counts: true,
        ..Default::default()
    });
    for (k, counts) in [[4, 0, 0], [0, 0, 0], [-2, 3, 0], [3, 2, 5], [2, -1, 7]]
        .iter()
        .enumerate()
    {
        sys.set_num_threads(counts[0], counts[1], counts[2]);
        check(&rows, 2 + k, threads(&sys));
    }
    for (case, set) in [
        (7, System::set_gravity_x as fn(&mut System)),
        (8, System::set_gravity_y),
        (9, System::set_gravity_z),
    ] {
        set(&mut sys);
        check(&rows, case, [sys.gravity.x, sys.gravity.y, sys.gravity.z]);
    }
    assert!(sys.set_time(2.5));
    check(&rows, 10, [sys.time(), 0., 0.]);
    for (case, start) in [(11, 2.5), (12, -1.25)] {
        let mut sys = System::default();
        sys.set_gravity_y();
        let id = sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
        assert!(sys.set_time(start));
        sys.step(0.01).unwrap();
        let body = sys.body(id).unwrap();
        check(&rows, case, [sys.time(), body.position.y, body.velocity.y]);
    }
    let mut sys = System::default();
    let before = sys.name().len() as f64;
    assert!(sys.set_name("rig"));
    check(&rows, 13, [before, sys.name().len() as f64, 0.]);
    // The compiled ChSystem::GetNumShaftsSleeping counts the sleeping bodies.
    sys.set_compiled_quirks(CompiledQuirks {
        shaft_sleep_counts_bodies: true,
        ..Default::default()
    });
    sys.set_sleeping_allowed(true);
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    sys.add_body(fixed);
    let asleep = sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    sys.body_mut(asleep).unwrap().sleep.asleep = true;
    let (shafts, bodies) = (sys.shaft_counts(), sys.body_counts());
    check(
        &rows,
        14,
        [shafts.shafts, shafts.sleeping, shafts.fixed].map(|n| n as f64),
    );
    check(
        &rows,
        15,
        [shafts.total, bodies.sleeping, bodies.fixed].map(|n| n as f64),
    );
    // The rigid world holds no shaft: by default every shaft count is 0.
    sys.set_compiled_quirks(CompiledQuirks::default());
    assert_eq!(sys.shaft_counts(), Default::default());
}

#[test]
fn thread_counts_take_the_clamped_chrono_count_by_default() {
    let mut sys = System::default();
    sys.set_num_threads(0, 0, 0);
    assert_eq!(threads(&sys), [1.; 3]);
    sys.set_num_threads(-2, 3, 0);
    assert_eq!(threads(&sys), [1., 3., 1.]);
    sys.set_num_threads(2, -1, 7);
    assert_eq!(threads(&sys), [2., 2., 7.]);
}

#[test]
fn refused_settings_change_nothing() {
    let mut sys = System::default();
    assert!(sys.set_name("rig"));
    assert!(!sys.set_name(&"x".repeat(MAX_NAME + 1)));
    assert_eq!(sys.name(), "rig");
    assert!(sys.set_name(""));
    assert_eq!(sys.name(), "");
    assert!(sys.set_time(1.5));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!sys.set_time(bad));
    }
    assert_eq!(sys.time(), 1.5);
}

#[test]
fn name_limit_and_compiled_shaft_count() {
    // The largest accepted name and one byte above it.
    let mut sys = System::default();
    assert!(sys.set_name(&"x".repeat(MAX_NAME)));
    assert_eq!(sys.name().len(), MAX_NAME);
    assert!(!sys.set_name(&"y".repeat(MAX_NAME + 1)));
    assert_eq!(sys.name().len(), MAX_NAME);
    // ChSystem::GetNumShaftsSleeping returns assembly.GetNumBodiesSleeping() (ChSystem.h:496): one sleeping body
    // beside two active ones and a fixed one gives 1.
    sys.set_compiled_quirks(CompiledQuirks {
        shaft_sleep_counts_bodies: true,
        ..Default::default()
    });
    sys.set_sleeping_allowed(true);
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    sys.add_body(fixed);
    let asleep = sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    sys.add_body(Body::new(1., Vec3::X).unwrap());
    sys.add_body(Body::new(1., Vec3::Y).unwrap());
    sys.body_mut(asleep).unwrap().sleep.asleep = true;
    assert_eq!(sys.shaft_counts().sleeping, 1);
    assert_eq!(sys.body_counts().active, 2);
}
