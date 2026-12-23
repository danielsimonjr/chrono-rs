//! The solved ChTrackTestRig of the Marder (src/tests/rust/track-rig-marder.sh): 77 single-pin
//! shoes, six suspensions, three rollers and a ChTrackBrakeShafts, three steps of 2 ms in a row with
//! the contacts of each C++ step.
//!
//! Both solvers take 30 iterations. At the 150 of ChVehicle the chain, which starts with its last road
//! wheel 7.8 cm inside a shoe, gives a step that means nothing: one unit in the last place of one
//! position moves the compiled step 2 by 0.58 m/s. At 30 it moves steps 0 to 2 by 1.5e-13,
//! 1.4e-13 and 3.8e-11 m/s.
//!
//! Tolerances per step (m, m/s, rad/s): 4e-14, 2e-11, 2e-10; 1e-13, 5e-11, 5e-10; 8e-12, 4e-9, 4e-8. They were
//! set after the first comparison, which measured 7.4e-13, 1.1e-11 and 7.6e-10 m/s.
use chrono_rs::{
    driveline::track::{
        RigCommand, RigDynamics, TrackAssemblyDescription, TrackAssemblyParts, TrackBrake,
        TrackTestRig,
    },
    geometry::Contact,
    math::Vec3,
    physics::Hit,
};

const FILE: &str = "Marder/track_assembly/assembly_sp_joints_shafts_0.json";
/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [4e-14, 2e-11, 2e-10],
    [1e-13, 5e-11, 5e-10],
    [8e-12, 4e-9, 4e-8],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-marder.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn parts() -> TrackAssemblyParts {
    TrackAssemblyDescription::from_json(&data(FILE).unwrap())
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
    let mut rig = RigDynamics::new(parts, rig, true).unwrap();
    rig.set_max_iterations(30).unwrap();
    rig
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

#[test]
fn construction_matches_the_real_rig() {
    let rows = rows();
    let rig = build();
    let bodies: Vec<_> = rows.iter().filter(|r| r[0] == 1. && r[1] == -1.).collect();
    assert_eq!(bodies.len(), rig.world.bodies().len());
    for r in bodies.into_iter().filter(|r| r[10] == 0.) {
        let b = rig.world.body(r[2] as usize).unwrap();
        assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
        assert!((b.position - v3(&r[13..16])).norm() < 1e-12, "{}", r[2]);
    }
    assert_eq!(
        (rig.assembly.arms.len(), rig.assembly.rollers.len()),
        (6, 3)
    );
    // The brake: a shaft of 0.4 kg m^2 and an open clutch of 30 kN m to the axle.
    let brake = rig.brake.unwrap();
    assert_eq!(rig.train.shafts[brake.shaft].inertia, 0.4);
    assert_eq!(brake.limit(&rig.train), Some(0.));
    let mut train = rig.train.clone();
    assert!(brake.set(&mut train, 0.5));
    assert_eq!(brake.limit(&train), Some(1.5e4));
}

// The rows of the open clutch and of the brake shaft carry no torque, but they change the iterates of
// the truncated solver: with the simple brake of the M113 step 0 differs by 1.3e-4 m/s.
#[test]
fn the_shafts_brake_takes_part() {
    let rows = rows();
    let mut parts = parts();
    let simple = data("M113/brake/M113_TrackBrakeSimple.json").unwrap();
    parts.brake = TrackBrake::from_json(&simple).unwrap();
    let mut rig = build_from(&parts);
    assert!(rig.brake.is_none());
    let e = replay(&mut rig, &rows)[0][1];
    assert!(e > 1e-5 && e < 1e-3, "{e}");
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
fn three_steps_of_the_marder_track_match_the_real_rig() {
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
