//! The solved ChTrackTestRig on a moving state (src/tests/rust/track-rig-moving.sh): the rig of
//! track_rig_dynamics.rs advanced four steps of 2 ms in a row, each with the contacts that the
//! C++ solver used in it. Steps 1 and 2 start from motion: the sprocket, the wheels, the idler
//! carrier and the shoes move, the posts follow the ride-height ramp and shoes bounce on the
//! wheels, so the damping, restitution and gyroscopic terms and the reference body of each joint
//! take part.
//!
//! Tolerances, declared before the comparison, per step (position in m, velocity in m/s, angular
//! velocity in rad/s): step 0 as track_rig_dynamics.rs (1e-13, 1e-11, 1e-10); step 1 4e-10, 2e-7
//! and 4e-6; step 2 2e-8, 1e-5 and 2e-4. ChSolverBB stops at 150 iterations far from
//! convergence (its error is 5 to 7), so a small difference in one row moves the whole iterate.
//! Step 3: 2e-7, 1e-4 and 2e-3 (the position tolerance is the step times the velocity tolerance,
//! as for steps 1 and 2).
//!
//! With shoe 0 on a world-axis spherical joint (rows without the -omega_B x C term of
//! ChLinkLockSpherical), steps 1 to 3 measured 4.1e-8, 1.9e-6 and 3.4e-5 m/s, largest on shoe 1.
//! With `Joint::lock_spherical`, as ChTrackShoeSinglePin::Connect builds it, they measure: step 1
//! 1.3e-11, 6.4e-9 and 4.9e-8; step 2 7.7e-11, 3.2e-8 and 2.9e-7; step 3 8.4e-10, 4.4e-7 and
//! 5.2e-6 in a row and 5.8e-11, 2.9e-8 and 9.9e-8 from the exact C++ state after step 2. The
//! largest errors of step 1 are now on the last arm and road wheel and on shoes 53 to 55, still
//! above the sensitivity of the compiled rig (4.6e-13 m/s in step 1); their cause is open.
//!
//! In step 3 shoes hit the idler wheel slower than the minimum bounce speed over the
//! restitution. The generator sets the 0.15 m/s that ChSystemNSC::SetMinBounceSpeed documents:
//! the compiled ChContactContainerNSC leaves the member uninitialized (0 in the reference
//! build), and with 0 the C++ step 3 itself moves by 0.0995 m/s. A rig with 0 differs from the
//! table by 0.12 m/s in step 3, which the test checks.
//!
//! Tightened after the measurement with `Joint::lock_spherical` to about three times the larger of
//! the native and Wasm errors (position dt times velocity): step 1 4e-11, 2e-8, 2e-7, step 2 2e-10,
//! 1e-7, 1e-6, step 3 4e-9, 2e-6, 2e-5.
use chrono_rs::{
    driveline::track::{RigCommand, RigDynamics, TrackAssemblyDescription, TrackTestRig},
    geometry::Contact,
    math::{Quat, Vec3},
    physics::Hit,
};

const FILE: &str = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";
/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 4] = [
    [1e-13, 1e-11, 1e-10],
    [4e-11, 2e-8, 2e-7],
    [2e-10, 1e-7, 1e-6],
    [4e-9, 2e-6, 2e-5],
];
const STEPS: usize = TOLERANCE.len();

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-moving.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn build() -> RigDynamics {
    let parts = TrackAssemblyDescription::from_json(&data(FILE).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let mut rig = TrackTestRig::new(&parts, true).unwrap();
    rig.compiled_quirks = true;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.02).unwrap();
    rig.set_max_torque(5000.).unwrap();
    RigDynamics::new(&parts, rig, true).unwrap()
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

/// Put every body and the axle shaft of `rig` in the C++ state after step `s`.
fn set_state(rig: &mut RigDynamics, rows: &[Vec<f64>], s: f64) {
    for r in rows.iter().filter(|r| r[0] == 1. && r[1] == s) {
        let b = rig.world.body_mut(r[2] as usize).unwrap();
        b.position = v3(&r[13..16]);
        b.orientation = Quat::new(r[16], r[17], r[18], r[19]);
        b.velocity = v3(&r[20..23]);
        b.angular_velocity = v3(&r[23..26]);
    }
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
    rig.train.shafts[0].speed = info[5];
}

/// Advance the rig through the steps of the table and return per step the largest
/// position, velocity and angular velocity errors.
fn replay(rig: &mut RigDynamics, rows: &[Vec<f64>]) -> Vec<[f64; 3]> {
    (0..STEPS).map(|step| one_step(rig, rows, step)).collect()
}

/// Advance the rig through step `step` of the table and return its errors.
fn one_step(rig: &mut RigDynamics, rows: &[Vec<f64>], step: usize) -> [f64; 3] {
    {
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
        // The tensioner rate and the axle speed after the step.
        let t = rig
            .world
            .spring_state(rig.assembly.tensioner.spring().unwrap())
            .unwrap();
        e[1] = e[1]
            .max((t.velocity - info[7]).abs())
            .max((rig.train.shafts[0].speed - info[5]).abs());
        e
    }
}

#[test]
fn four_steps_from_rest_match_the_real_rig() {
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
    // The shoes bounce on the wheels in steps 1 and 2: with zero restitution the rig differs.
    let mut still = build();
    for i in 0..still.world.bodies().len() {
        if let Some(m) = still.world.body_mut(i).map(|b| &mut b.material) {
            m.restitution = m.restitution.map(|_| 0.);
        }
    }
    let errors = replay(&mut still, &rows);
    assert!(errors[1][1] > 100. * TOLERANCE[1][1], "{errors:?}");
}

// Step 3 from the exact C++ state after step 2 matches with the documented minimum bounce
// speed, and differs by 0.12 m/s with the 0 that the compiled container reads.
#[test]
fn step_three_from_the_cpp_state_needs_the_bounce_speed() {
    let rows = rows();
    let from_cpp = |bounce: f64| {
        let mut rig = build();
        assert_eq!(rig.min_bounce_speed(), 0.15);
        rig.set_min_bounce_speed(bounce).unwrap();
        assert_eq!(rig.min_bounce_speed(), bounce);
        for step in 0..3 {
            one_step(&mut rig, &rows, step);
        }
        set_state(&mut rig, &rows, 2.);
        one_step(&mut rig, &rows, 3)
    };
    let e = from_cpp(0.15);
    eprintln!("step 3 from the C++ state: {e:?}");
    assert!(e.iter().zip(TOLERANCE[3]).all(|(e, t)| *e <= t), "{e:?}");
    let e = from_cpp(0.);
    assert!(e[1] > 0.1 && e[1] < 0.14, "{e:?}");
}

// A negative or non-finite bounce speed is refused with the rig unchanged.
#[test]
fn bad_bounce_speeds_are_refused() {
    let mut rig = build();
    rig.set_min_bounce_speed(0.25).unwrap();
    for bad in [-1e-12, -1., f64::NAN, f64::INFINITY] {
        assert!(rig.set_min_bounce_speed(bad).is_none());
        assert_eq!(rig.min_bounce_speed(), 0.25);
    }
    rig.set_min_bounce_speed(0.).unwrap();
    assert_eq!(rig.min_bounce_speed(), 0.);
}

// The axle shaft turns the gear about the gear's -Y axis (ChShaftBodyRotation with direction
// -Y in ChSprocket): an axle that spins forward turns the gear backward about +Y, and the
// coupling holds the two speeds equal after a step. The C++ table cannot show the sign: the
// throttle is zero during the delay, so the axle of the C++ rig is still at rest.
#[test]
fn the_axle_turns_the_gear_about_minus_y() {
    let rows = rows();
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == 0.).unwrap();
    let mut rig = build();
    rig.train.shafts[0].speed = 2.;
    rig.advance(2e-3, &command(info), &[]).unwrap();
    let speed = rig.train.shafts[0].speed;
    let gear = rig
        .world
        .body(rig.assembly.sprocket)
        .unwrap()
        .angular_velocity;
    assert!(speed > 0.1, "{speed}");
    assert!(
        (gear.dot(-Vec3::Y) - speed).abs() <= 1e-6 * speed,
        "{gear:?} {speed}"
    );
    assert!(gear.x.abs().max(gear.z.abs()) <= 1e-6 * speed, "{gear:?}");
}

// GetActuatorForce, GetActuatorMarkerDist and GetMass of the rig (record 4 of the table) after each
// step: the motor force and the rise of each post. The compiled rig reports a mass of 0
// (ChTrackTestRig.cpp:342 never initializes the inertia properties), which compiled_quirks keeps;
// without it the mass is that of the assembly bodies. Tolerance: 1e-12 m for the marker
// distances, 1e-9 relative to the force (the force is a solver multiplier over the step).
#[test]
fn actuators_and_mass_match_the_real_rig() {
    let rows = rows();
    let mut rig = build();
    let check = |rig: &RigDynamics, step: f64| {
        let r = rows.iter().find(|r| r[0] == 4. && r[1] == step).unwrap();
        assert_eq!(rig.mass(), r[2]);
        for i in 0..rig.posts.len() {
            let dist = rig.actuator_marker_dist(i).unwrap();
            assert!(
                (dist - r[3 + 2 * i]).abs() <= 1e-12,
                "step {step} post {i}: {dist}"
            );
            if step >= 0. {
                let force = rig.actuator_force(i).unwrap();
                let want = r[4 + 2 * i];
                assert!(
                    (force - want).abs() <= 1e-9 * want.abs().max(1.),
                    "step {step} post {i}: {force} {want}"
                );
            }
        }
        assert!(rig.actuator_force(rig.posts.len()).is_none());
        assert!(rig.actuator_marker_dist(rig.posts.len()).is_none());
    };
    check(&rig, -1.);
    for step in 0..STEPS {
        one_step(&mut rig, &rows, step);
        check(&rig, step as f64);
    }
    // The posts rise during the steps: a distance that ignored the motion would stay 0.
    let r = rows
        .iter()
        .find(|r| r[0] == 4. && r[1] == (STEPS - 1) as f64)
        .unwrap();
    assert!(r[3].abs() > 1e-6, "{}", r[3]);
    rig.rig.compiled_quirks = false;
    let bodies = rig.world.bodies();
    let expected: f64 = bodies[1..bodies.len() - rig.posts.len()]
        .iter()
        .map(|b| b.mass())
        .sum();
    assert!(
        (rig.mass() - expected).abs() <= 1e-9 * expected,
        "{} {expected}",
        rig.mass()
    );
}
