//! The solved ChTrackTestRig on a moving state (src/tests/rust/track-rig-moving.sh): the rig of
//! track_rig_dynamics.rs advanced three steps of 2 ms in a row, each with the contacts that the
//! C++ solver used in it. Steps 1 and 2 start from motion: the sprocket, the wheels, the idler
//! carrier and the shoes move, the posts follow the ride-height ramp and shoes bounce on the
//! wheels, so the damping, restitution and gyroscopic terms and the reference body of each joint
//! take part.
//!
//! Tolerances, declared before the comparison, per step (position in m, velocity in m/s, angular
//! velocity in rad/s): step 0 as track_rig_dynamics.rs (1e-13, 1e-11, 1e-10); step 1 4e-10, 2e-7
//! and 4e-6; step 2 2e-8, 1e-5 and 2e-4. Measured: step 1 8.3e-11, 4.1e-8 and 7.0e-7; step 2
//! 3.9e-9, 1.9e-6 and 2.9e-5. ChSolverBB stops at 150 iterations far from convergence (its error
//! is 5 to 7), so a small difference in one row moves the whole iterate. The largest errors of
//! steps 1 and 2 are on shoes 0 and 1, the shoes of the spherical and universal joints; the
//! ChLinkLockSpherical of shoe 0 is built in world axes without the -omega_2 x C term of
//! ChLinkLock, which is a candidate cause that no test has confirmed. The table stops before
//! step 3, which does not match (0.12 m/s; see PARITY.md).
use chrono_rs::{
    driveline::track::{RigCommand, RigDynamics, TrackAssemblyDescription, TrackTestRig},
    geometry::Contact,
    math::Vec3,
    physics::Hit,
};

const FILE: &str = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";
/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [1e-13, 1e-11, 1e-10],
    [4e-10, 2e-7, 4e-6],
    [2e-8, 1e-5, 2e-4],
];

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

/// Advance the rig through the three steps of the table and return per step the largest
/// position, velocity and angular velocity errors.
fn replay(rig: &mut RigDynamics, rows: &[Vec<f64>]) -> Vec<[f64; 3]> {
    let mut errors = Vec::new();
    for step in 0..3 {
        let s = f64::from(step);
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
        let t = rig.world.spring_state(rig.assembly.tensioner).unwrap();
        e[1] = e[1]
            .max((t.velocity - info[7]).abs())
            .max((rig.train.shafts[0].speed - info[5]).abs());
        errors.push(e);
    }
    errors
}

#[test]
fn three_steps_from_rest_match_the_real_rig() {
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
