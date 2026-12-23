//! The solved ChTrackTestRig with the axle load and the post setpoints acting from the first
//! steps on (src/tests/rust/track-rig-throttle.sh): the M113 single-pin left assembly without the
//! displacement delay, with the driver table track-rig-throttle.dat (throttle 0.6 and 0.7 in steps
//! 1 and 2, an axle load of -3000 and -3500 N·m, moving posts), advanced three steps of 2 ms in a
//! row with the contacts of each C++ step. The other rig tables keep the delay of 0.02 s, so their
//! throttle and axle load stay zero in every replayed step.
//!
//! Tolerances, declared before the comparison, per step (position in m, velocity in m/s, angular
//! velocity in rad/s): step 0 1e-13, 1e-11 and 1e-10 (the state of track_rig_moving.rs: the throttle
//! is zero at time 0); steps 1 and 2 those that track_rig_moving.rs declared before its measurement
//! with `Joint::lock_spherical`: 4e-10, 2e-7 and 4e-6, then 2e-8, 1e-5 and 2e-4. The axle speed
//! enters the velocity error.
//! Tightened to about five times the largest native or Wasm error once the arm springs had the angle of
//! ChLinkRSDA::CalcAngle (track_rig_moving.rs): step 1 2e-12, 1e-9, 5e-9, step 2 1e-9, 5e-7, 5e-6.
use chrono_rs::{
    driveline::track::{RigCommand, RigDynamics, TrackAssemblyDescription, TrackTestRig},
    geometry::Contact,
    math::Vec3,
    physics::Hit,
};

/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [1e-13, 1e-11, 1e-10],
    [2e-12, 1e-9, 5e-9],
    [1e-9, 5e-7, 5e-6],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-throttle.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn build() -> RigDynamics {
    let parts = TrackAssemblyDescription::from_json(
        &data("M113/track_assembly/M113_TrackAssemblySinglePin_Left.json").unwrap(),
    )
    .unwrap()
    .load(data)
    .unwrap();
    let mut rig = TrackTestRig::new(&parts, true).unwrap();
    rig.compiled_quirks = true;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.).unwrap();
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

/// Advance the rig through the steps of the table, with the axle load scaled by `load`; per step
/// the largest errors.
fn replay(rig: &mut RigDynamics, rows: &[Vec<f64>], load: f64) -> Vec<[f64; 3]> {
    (0..TOLERANCE.len())
        .map(|step| {
            let s = step as f64;
            let info = rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
            let hits = contacts(rows, s);
            assert_eq!(hits.len() as f64, info[11]);
            let mut c = command(info);
            c.axle_load *= load;
            rig.advance(2e-3, &c, &hits).unwrap();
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
fn three_steps_under_throttle_match_the_real_rig() {
    let rows = rows();
    // The table drives the axle and the posts.
    let info = |s: f64| rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
    assert!(info(1.)[4] < -1e3 && info(2.)[4] < -1e3);
    assert!(info(2.)[5].abs() > 1.);
    let mut rig = build();
    let errors = replay(&mut rig, &rows, 1.);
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
    // Without the axle load the axle speed of step 1 is far from the table.
    let errors = replay(&mut build(), &rows, 0.);
    assert!(errors[1][1] > 1e3 * TOLERANCE[1][1], "{errors:?}");
}
