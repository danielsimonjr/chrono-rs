//! The solved ChTrackTestRig of case 0 of track-test-rig.sh (src/tests/rust/track-rig-dynamics.sh):
//! the M113 single-pin left assembly with its 63 shoes on a fixed chassis, five posts with
//! position motors, the data driver and the ChSolverBB settings of a Chrono vehicle.
//!
//! * Construction: every body of the rig (mass, inertia, pose) against the real rig after
//!   `Initialize`.
//! * One step from the same state: the first step of the rig, from rest, with the 209 contacts
//!   (shoes on the road wheels, the idler wheel and the sprocket, wheels with each other)
//!   that the C++ solver used in it, compares every body after the step.
//!
//! Tolerances, declared before the comparison: the construction is exact up to the
//! quaternion products of the placement, 1e-12. After the step: 1e-13 m in position,
//! 1e-11 m/s in velocity and 1e-10 rad/s in angular velocity (largest measured 1.2e-15 m,
//! 6.6e-13 m/s and 4.2e-12 rad/s). ChSolverBB stops at 150 iterations far from
//! convergence (its error is 2.5): the iterates carry the rounding of each product
//! through the line search, so equal algorithms with sums in another order differ by a
//! few hundred ulps of the largest velocity (about 5 m/s).
use chrono_rs::{
    driveline::track::{RigCommand, RigDynamics, TrackAssemblyDescription, TrackTestRig},
    geometry::Contact,
    math::{Quat, Vec3},
    physics::Hit,
};

const FILE: &str = "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json";

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-dynamics.csv")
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

fn bodies_at(rows: &[Vec<f64>], step: f64) -> Vec<&Vec<f64>> {
    rows.iter().filter(|r| r[0] == 1. && r[1] == step).collect()
}

#[test]
fn construction_matches_the_real_rig() {
    let rows = rows();
    let rig = build();
    let bodies = bodies_at(&rows, -1.);
    assert_eq!(bodies.len(), rig.world.bodies().len());
    let mut worst = 0f64;
    for r in bodies {
        let b = rig.world.body(r[2] as usize).unwrap();
        if r[10] == 1. {
            assert!(b.fixed);
            continue;
        }
        assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
        assert_eq!(b.inertia, v3(&r[4..7]), "inertia of body {}", r[2]);
        assert_eq!(&r[7..10], &[0.; 3]);
        let q = Quat::new(r[16], r[17], r[18], r[19]);
        let e = (b.position - v3(&r[13..16]))
            .norm()
            .max((b.orientation - q).norm().min((b.orientation + q).norm()));
        worst = worst.max(e);
        assert!(e < 1e-12, "body {}: {e}", r[2]);
    }
    eprintln!("construction: worst {worst:e}");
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

const POSITION: f64 = 1e-13;
const VELOCITY: f64 = 1e-11;
const SPIN: f64 = 1e-10;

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
fn first_step_matches_the_real_rig() {
    let rows = rows();
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == 0.).unwrap();
    let mut rig = build();
    let hits = contacts(&rows, 0.);
    assert_eq!(hits.len() as f64, info[11]);
    rig.advance(2e-3, &command(info), &hits).unwrap();
    let (mut dp, mut dv, mut dw) = (0f64, 0f64, 0f64);
    for r in bodies_at(&rows, 0.) {
        let b = rig.world.body(r[2] as usize).unwrap();
        dp = dp.max((b.position - v3(&r[13..16])).norm());
        dv = dv.max((b.velocity - v3(&r[20..23])).norm());
        dw = dw.max((b.angular_velocity - v3(&r[23..26])).norm());
    }
    eprintln!("first step: dp {dp:e} m, dv {dv:e} m/s, dw {dw:e} rad/s");
    assert!(dp <= POSITION && dv <= VELOCITY && dw <= SPIN);
    // The tensioner after the step: length, rate and force.
    let t = rig
        .world
        .spring_state(rig.assembly.tensioner.spring().unwrap())
        .unwrap();
    for (got, want) in [
        (t.length, info[6]),
        (t.velocity, info[7]),
        (t.force, info[8]),
    ] {
        assert!(
            (got - want).abs() <= 1e-11 * want.abs().max(1.),
            "{got} vs {want}"
        );
    }
    assert_eq!(rig.train.shafts[0].speed, info[5]);
    assert_eq!(rig.world.time(), 2e-3);
}

#[test]
fn rejected_steps_keep_the_rig() {
    let rows = rows();
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == 0.).unwrap();
    let mut rig = build();
    let hits = contacts(&rows, 0.);
    let before = rig.shoe_frames();
    let good = command(info);
    let mut short = good.clone();
    short.setpoint.pop();
    let mut load = good.clone();
    load.axle_load = f64::NAN;
    let mut wrong = hits.clone();
    wrong[0].b = rig.world.bodies().len();
    for (c, h) in [(&short, &hits), (&load, &hits), (&good, &wrong)] {
        assert!(rig.advance(2e-3, c, h).is_none());
        assert_eq!(rig.shoe_frames(), before);
        assert_eq!(rig.world.time(), 0.);
        assert!(rig.world.custom_contacts().is_empty());
    }
    assert!(rig.advance(0., &good, &hits).is_none());
    assert_eq!(rig.shoe_frames(), before);
    rig.advance(2e-3, &good, &hits).unwrap();
}
