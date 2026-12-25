//! The solved ChTrackTestRig with a locked arm (src/tests/rust/track-rig-locked.sh): the M113
//! single-pin left assembly with "Lock Arm" on its third suspension (track-rig-locked.json), whose
//! arm `ChTranslationalDamperSuspension::Construct` holds with a `ChLinkLockLock` at the chassis
//! pin in place of the revolute, advanced three steps of 2 ms in a row with the contacts of each
//! C++ step.
//!
//! Tolerances, per step (position in m, velocity in m/s, angular velocity in rad/s). The compiled
//! rig moves by 1.1e-11, 4.6e-12 and 2.4e-11 m/s in steps 0 to 2 when one arm moves by one unit in
//! the last place (PERTURB=2 of track-rig-dynamics.sh). Step 0 was declared at the 1e-13, 1e-11 and
//! 1e-10 of track_rig_moving.rs first, which is below that sensitivity; the Wasm replay failed at
//! 1.1e-11 m/s. Step 0 now holds ten times the sensitivity, position dt times the velocity: 2e-13,
//! 1e-10 and 1e-9. Steps 1 and 2 were declared as those of track_rig_moving.rs: 4e-10, 2e-7 and 4e-6,
//! then 2e-8, 1e-5 and 2e-4.
//!
//! Tightened to about three to five times the largest native or Wasm error with the arm springs
//! in the convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see
//! TrackAssembly::install) and shoe 0 on Joint::lock_spherical: step 1 6.3e-11, step 2 9.6e-11
//! m/s. With the angle in the plane of rotation instead, step 1 differs by 6e-9 m/s, because the
//! arm revolutes tilt by the error that the solver leaves. Per step: step 1 1e-12, 4e-10, 3e-9,
//! step 2 2e-12, 6e-10, 4e-9.
use chrono_rs::{
    driveline::track::{
        RigCommand, RigDynamics, TrackAssemblyDescription, TrackAssemblyParts, TrackTestRig,
    },
    geometry::Contact,
    math::{Quat, Vec3},
    physics::Hit,
};

/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [2e-13, 1e-10, 1e-9],
    [1e-12, 4e-10, 3e-9],
    [2e-12, 6e-10, 4e-9],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-locked.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn parts() -> TrackAssemblyParts {
    TrackAssemblyDescription::from_json(include_str!("track-rig-locked.json"))
        .unwrap()
        .load(data)
        .unwrap()
}

fn build() -> RigDynamics {
    build_from(&parts())
}

fn build_from(parts: &TrackAssemblyParts) -> RigDynamics {
    let mut rig = TrackTestRig::new(parts, true).unwrap();
    rig.compiled_quirks = true;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.02).unwrap();
    rig.set_max_torque(5000.).unwrap();
    RigDynamics::new(parts, rig, true).unwrap()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn contacts(rows: &[Vec<f64>], step: f64) -> Vec<Hit> {
    rows.iter()
        .filter(|r| r[0] == 3. && r[1] == step)
        .map(|r| Hit {
            a: r[2] as usize,
            b: r[3] as usize,
            contact: Contact {
                point_a: v3(&r[4..7]),
                point_b: v3(&r[7..10]),
                normal: v3(&r[10..13]),
                depth: r[19],
                effective_radius: r[20],
            },
        })
        .collect()
}

fn command(r: &[f64]) -> RigCommand {
    let posts = (r.len() - 12) / 3;
    RigCommand {
        setpoint: (0..posts).map(|i| r[12 + 3 * i]).collect(),
        setpoint_speed: (0..posts).map(|i| r[13 + 3 * i]).collect(),
        displacement: vec![0.; posts],
        throttle: r[3],
        axle_load: r[4],
    }
}

// The locked arm (body 6) keeps its pose: the ChLinkLockLock holds it, and the compiled solver,
// which stops at 150 iterations, leaves it turning at less than 1e-3 rad/s after step 0.
#[test]
fn construction_matches_the_real_rig() {
    let rows = rows();
    let rig = build();
    assert_eq!(rig.assembly.arms[2], 6);
    // "Lock Arm" is read into SuspensionRef::lock_arm of the third suspension only.
    let locked: Vec<bool> = parts()
        .description
        .suspensions
        .iter()
        .map(|s| s.lock_arm)
        .collect();
    assert_eq!(locked, [false, false, true, false, false]);
    let bodies: Vec<_> = rows.iter().filter(|r| r[0] == 1. && r[1] == -1.).collect();
    assert_eq!(bodies.len(), rig.world.bodies().len());
    for r in bodies {
        let b = rig.world.body(r[2] as usize).unwrap();
        if r[10] == 1. {
            assert!(b.fixed);
            continue;
        }
        assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
        let q = Quat::new(r[16], r[17], r[18], r[19]);
        let e = (b.position - v3(&r[13..16]))
            .norm()
            .max((b.orientation - q).norm().min((b.orientation + q).norm()));
        assert!(e < 1e-12, "body {}: {e}", r[2]);
    }
}

// The lock takes part: with the arm on its revolute the first step differs.
#[test]
fn the_lock_takes_part() {
    let rows = rows();
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == 0.).unwrap();
    let mut parts = parts();
    parts.description.suspensions[2].lock_arm = false;
    let mut rig = build_from(&parts);
    rig.advance(2e-3, &command(info), &contacts(&rows, 0.))
        .unwrap();
    let r = rows
        .iter()
        .find(|r| r[0] == 1. && r[1] == 0. && r[2] == 6.)
        .unwrap();
    let w = rig.world.body(6).unwrap().angular_velocity;
    assert!((w - v3(&r[23..26])).norm() > 1e3 * TOLERANCE[0][2], "{w:?}");
}

/// Advance the rig through the steps of the table; per step the largest errors.
fn replay(rig: &mut RigDynamics, rows: &[Vec<f64>]) -> Vec<[f64; 3]> {
    (0..TOLERANCE.len())
        .map(|step| {
            let s = step as f64;
            let info = rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
            let hits = contacts(rows, s);
            assert_eq!(hits.len() as f64, info[11]);
            rig.advance(2e-3, &command(info), &hits).unwrap();
            let mut e = [0f64; 3];
            for r in rows.iter().filter(|r| r[0] == 1. && r[1] == s) {
                let b = rig.world.body(r[2] as usize).unwrap();
                e[0] = e[0].max((b.position - v3(&r[13..16])).norm());
                e[1] = e[1].max((b.velocity - v3(&r[20..23])).norm());
                e[2] = e[2].max((b.angular_velocity - v3(&r[23..26])).norm());
            }
            let t = rig
                .world
                .spring_state(rig.assembly.tensioner.spring().unwrap())
                .unwrap();
            e[1] = e[1]
                .max((t.velocity - info[7]).abs())
                .max((rig.train.shafts[0].speed - info[5]).abs());
            e
        })
        .collect()
}

#[test]
fn three_steps_with_a_locked_arm_match_the_real_rig() {
    let rows = rows();
    let mut rig = build();
    let errors = replay(&mut rig, &rows);
    for (step, (e, tol)) in errors.iter().zip(TOLERANCE).enumerate() {
        eprintln!(
            "step {step}: dp {:e} m, dv {:e} m/s, dw {:e} rad/s",
            e[0], e[1], e[2]
        );
        assert!(
            e.iter().zip(tol).all(|(e, t)| *e <= t),
            "step {step}: {e:?} above {tol:?}"
        );
    }
}

// ChTrackSuspension(name, has_shock, lock_arm): the Has Shock flag of each station
// (SuspensionRef::has_shock) builds a shock there and none elsewhere.
#[test]
fn has_shock_flags_build_shocks_on_their_stations() {
    let parts = parts();
    let flags: Vec<bool> = parts
        .description
        .suspensions
        .iter()
        .map(|s| s.has_shock)
        .collect();
    assert_eq!(flags, [true, true, false, false, true]);
    let rig = build_from(&parts);
    let built: Vec<bool> = rig.assembly.shocks.iter().map(Option::is_some).collect();
    assert_eq!(built, flags);
}
