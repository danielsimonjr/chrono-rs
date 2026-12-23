//! The solved ChTrackTestRig with rollers (src/tests/rust/track-rig-rollers.sh): the M113
//! single-pin left assembly with two Marder rollers (track-rig-rollers.json; ChTrackAssembly.h:57,
//! :81, :138), which `ChTrackAssembly::Initialize` turns on revolutes to the chassis, 2 mm into
//! the upper run, advanced three steps of 2 ms in a row with the contacts of each C++ step. The
//! rollers carry 3 to 4 kN in every step.
//!
//! Tolerances, per step (position in m, velocity in m/s, angular velocity in rad/s): step 0
//! 1e-13, 4e-11 and 1e-10; step 1 4e-10, 2e-7 and 4e-6; step 2 2e-8, 1e-5 and 2e-4, those of
//! track_rig_moving.rs except the velocity of step 0. That one was declared as 1e-11 first and
//! failed at 1.4e-11 on the idler wheel, which moves at 3.8 m/s after the step (relative error
//! 3.7e-12). It is now 1e-11 times the largest body speed (3.9 m/s). The compiled rig moves by
//! 5.3e-12 m/s in step 0 when one arm moves by one unit in the last place (PERTURB=2 of
//! track-rig-dynamics.sh): the error is of the size of the rounding that ChSolverBB amplifies
//! (it stops at 150 iterations with an error of 2.5). The rollers
//! themselves match to 6e-14 m/s.
//!
//! Tightened to about three to five times the largest native or Wasm error with the arm springs
//! in the convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see
//! TrackAssembly::install) and shoe 0 on Joint::lock_spherical: step 1 1.1e-9, step 2 1.1e-7 m/s.
//! With the angle in the plane of rotation instead, step 1 differs by 6e-9 m/s, because the arm
//! revolutes tilt by the error that the solver leaves. Per step: step 1 1e-11, 5e-9, 2e-8, step 2
//! 1e-9, 5e-7, 4e-6.
use chrono_rs::{
    driveline::track::{
        RigCommand, RigDynamics, TrackAssembly, TrackAssemblyDescription, TrackTestRig,
    },
    geometry::Contact,
    math::{Frame, Quat, Vec3},
    physics::{Body, Hit, System},
};

/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [1e-13, 4e-11, 1e-10],
    [1e-11, 5e-9, 2e-8],
    [1e-9, 5e-7, 4e-6],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-rollers.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn build() -> RigDynamics {
    let parts = TrackAssemblyDescription::from_json(include_str!("track-rig-rollers.json"))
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

// The rollers are bodies 14 and 15, after the idler wheel and before the shoes, each a
// 10.56 kg wheel at its location on the chassis.
#[test]
fn construction_places_the_rollers() {
    let rows = rows();
    let rig = build();
    assert_eq!(rig.assembly.rollers, vec![14, 15]);
    assert_eq!(rig.assembly.shoes.first(), Some(&16));
    let bodies: Vec<_> = rows.iter().filter(|r| r[0] == 1. && r[1] == -1.).collect();
    assert_eq!(bodies.len(), rig.world.bodies().len());
    for r in bodies {
        let b = rig.world.body(r[2] as usize).unwrap();
        if r[10] == 1. {
            assert!(b.fixed);
            continue;
        }
        assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
        assert_eq!(b.inertia, v3(&r[4..7]), "inertia of body {}", r[2]);
        let q = Quat::new(r[16], r[17], r[18], r[19]);
        let e = (b.position - v3(&r[13..16]))
            .norm()
            .max((b.orientation - q).norm().min((b.orientation + q).norm()));
        assert!(e < 1e-12, "body {}: {e}", r[2]);
    }
}

// On a moved and turned chassis, at an offset in the chassis frame, each roller sits at the
// chassis transform of the offset plus its location, with the chassis orientation, and its
// revolute holds it to the chassis: a roller keeps its place while the chassis is fixed.
#[test]
fn rollers_follow_the_assembly_location() {
    let parts = TrackAssemblyDescription::from_json(include_str!("track-rig-rollers.json"))
        .unwrap()
        .load(data)
        .unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(1., Vec3::new(1., 2., 3.)).unwrap();
    chassis.orientation = Quat::from_axis_angle(Vec3::Z, 0.3);
    chassis.fixed = true;
    let frame = Frame::new(chassis.position, chassis.orientation);
    let chassis = world.add_body(chassis);
    let offset = Vec3::new(0.5, 0.7, 0.1);
    let a = TrackAssembly::install(&mut world, &parts, chassis, offset, false, 0).unwrap();
    assert_eq!(a.rollers.len(), 2);
    assert!(a.shoes.is_empty());
    for (&r, d) in a.rollers.iter().zip(&parts.description.rollers) {
        let b = world.body(r).unwrap();
        let want = frame.transform_point(offset + d.location);
        assert!(
            (b.position - want).norm() < 1e-14,
            "{:?} {want:?}",
            b.position
        );
        assert!((b.orientation - frame.rotation).norm() < 1e-15);
    }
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
fn three_steps_with_rollers_match_the_real_rig() {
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

// The roller contacts carry load: a step without them differs.
#[test]
fn the_rollers_take_part() {
    let rows = rows();
    let info = rows.iter().find(|r| r[0] == 2. && r[1] == 0.).unwrap();
    let all = contacts(&rows, 0.);
    let roller = |h: &Hit| (14..=15).contains(&h.a) || (14..=15).contains(&h.b);
    assert!(all.iter().any(roller));
    let rest: Vec<Hit> = all.iter().copied().filter(|h| !roller(h)).collect();
    let mut rig = build();
    rig.advance(2e-3, &command(info), &rest).unwrap();
    let mut worst = 0f64;
    for r in rows.iter().filter(|r| r[0] == 1. && r[1] == 0.) {
        let b = rig.world.body(r[2] as usize).unwrap();
        worst = worst.max((b.velocity - v3(&r[20..23])).norm());
    }
    assert!(worst > 1e3 * TOLERANCE[0][1], "{worst}");
}
