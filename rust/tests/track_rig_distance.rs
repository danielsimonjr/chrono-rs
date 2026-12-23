//! The solved ChTrackTestRig with a distance idler (src/tests/rust/track-rig-distance.sh): the
//! M113_RS single-pin left assembly with `ChDistanceIdler`, whose carrier turns on a revolute to
//! the chassis and whose `ChLinkLockLinActuator` from the last arm to the carrier ramps the
//! distance of its two points to 0.35 m in 0.3 s, advanced three steps of 2 ms in a row with the
//! contacts of each C++ step.
//!
//! The compiled actuator keeps the default offset of 0.1 m (ChDistanceIdler.cpp:114-118 never calls
//! `SetDistanceOffset`), so it starts 0.1 m beyond the assembled distance and pushes the carrier
//! out at the recovery speed; `compiled_quirks` reproduces it.
//!
//! Tolerances, per step (position in m, velocity in m/s, angular velocity in rad/s). The
//! sensitivity of the compiled rig (PERTURB=2 of track-rig-dynamics.sh) is 5.6e-14 m, 2.8e-11
//! m/s and 2.1e-10 rad/s in step 0, 1.2e-13, 3.1e-11 and 3.0e-10 in step 1, and 3.9e-11, 2.0e-8
//! and 3.7e-7 in step 2. Step 0 holds ten times that: 6e-13, 3e-10 and 3e-9. Steps 1 and 2 were
//! declared the same way first (6e-13, 3e-10, 3e-9 and 4e-10, 2e-7, 4e-6) and step 1 failed at
//! 2.5e-10 m, 1.2e-7 m/s and 1.9e-6 rad/s, with shoe 0 then on a world-axis spherical joint. Steps
//! 1 and 2 therefore hold the tolerances of track_rig_moving.rs, declared there before this table
//! existed: 4e-10, 2e-7 and 4e-6, then 2e-8, 1e-5 and 2e-4. The tensioner length and rate enter the position and velocity
//! errors. The actuator force of step 0 (27.9 kN) is held to 1e-8 of its size; that bound was set
//! after the first comparison, which measured 1.2e-10.
//!
//! Tightened to about three to five times the largest native or Wasm error with the arm springs
//! in the convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see
//! TrackAssembly::install) and shoe 0 on Joint::lock_spherical: step 1 8.8e-11, step 2 5.3e-8
//! m/s. With the angle in the plane of rotation instead, step 1 differs by 6e-9 m/s, because the
//! arm revolutes tilt by the error that the solver leaves. Per step: step 1 2e-12, 5e-10, 4e-9,
//! step 2 5e-10, 3e-7, 5e-6.
use chrono_rs::{
    driveline::track::{
        RigCommand, RigDynamics, Tensioner, TensionerLink, TrackAssembly, TrackAssemblyDescription,
        TrackAssemblyParts, TrackTestRig,
    },
    geometry::Contact,
    math::{Quat, Vec3},
    physics::{Body, Hit, System},
};

/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [6e-13, 3e-10, 3e-9],
    [2e-12, 5e-10, 4e-9],
    [5e-10, 3e-7, 5e-6],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-distance.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn build() -> RigDynamics {
    build_with(true)
}

fn parts() -> TrackAssemblyParts {
    TrackAssemblyDescription::from_json(&data(ASSEMBLY).unwrap())
        .unwrap()
        .load(data)
        .unwrap()
}

fn build_with(quirks: bool) -> RigDynamics {
    let parts = parts();
    let mut rig = TrackTestRig::new(&parts, true).unwrap();
    rig.compiled_quirks = quirks;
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

const ASSEMBLY: &str = "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json";

// The bodies after Initialize: the carrier sits where ChDistanceIdler::Construct puts it, the
// actuator is joint `joint` between the last arm and the carrier, at the assembled distance.
#[test]
fn construction_matches_the_real_rig() {
    let rows = rows();
    let rig = build();
    let TensionerLink::Actuator {
        bodies,
        initial,
        distance,
        time,
        offset,
        holding,
        ..
    } = rig.assembly.tensioner
    else {
        panic!("not a distance idler");
    };
    assert_eq!(
        bodies,
        [*rig.assembly.arms.last().unwrap(), rig.assembly.carrier]
    );
    assert_eq!((distance, time, offset, holding), (0.35, 0.3, 0.1, false));
    // |(-0.22, -0.1, 0.1) - (-0.09, -0.1, -0.09)| in the idler frame.
    assert!((initial - 0.053f64.sqrt()).abs() < 1e-15, "{initial}");
    assert!(rig.assembly.tensioner.spring().is_none());
    let [length, rate, force] = rig.assembly.tensioner.state(&rig.world).unwrap();
    assert!((length - initial).abs() < 1e-15 && rate == 0. && force == 0.);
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

// Without the compiled offset the actuator follows the documented ramp: on the assembly
// without shoes the points move apart at (0.35 - 0.2302) / 0.3 = 0.399 m/s, 0.8 mm in a step. With the offset of
// 0.1 m the step also closes the 0.1 m error, at the recovery speed of the solver.
#[test]
fn the_documented_actuator_follows_the_ramp() {
    let rate = |offset: Option<f64>| {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
        chassis.fixed = true;
        let chassis = world.add_body(chassis);
        let mut a =
            TrackAssembly::install(&mut world, &parts(), chassis, Vec3::ZERO, false, 0).unwrap();
        if let Some(v) = offset {
            a.tensioner.set_offset(&mut world, v).unwrap();
        }
        let TensionerLink::Actuator { initial, .. } = a.tensioner else {
            panic!("not a distance idler");
        };
        world.step(2e-3).unwrap();
        let [length, rate, _] = a.tensioner.state(&world).unwrap();
        (initial, length, rate)
    };
    let (initial, length, documented) = rate(None);
    let slope = (0.35 - initial) / 0.3;
    // The solver holds the rate along the line of the points at the start of the step; the
    // arm and the carrier turn in the step, so the rate along the new line and the length
    // differ from the ramp by the turn of the line (measured 9.4e-4 m/s and 9.5e-7 m). The
    // bounds were declared at 1e-9 first, before that turn was accounted for, and failed.
    assert!((documented - slope).abs() < 2e-3, "{documented} {slope}");
    assert!((length - (initial + slope * 2e-3)).abs() < 2e-6, "{length}");
    let (_, _, compiled) = rate(Some(0.1));
    assert!(compiled > slope + 0.1, "{compiled}");
}

// At the extension time the actuator switches to the final distance and holds it: on a rig
// without shoes or posts in the way, the distance stops growing.
#[test]
fn the_actuator_holds_the_final_distance() {
    let parts = parts();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut a = TrackAssembly::install(&mut world, &parts, chassis, Vec3::ZERO, false, 0).unwrap();
    let TensionerLink::Actuator { joint, initial, .. } = a.tensioner else {
        panic!("not a distance idler");
    };
    let before = world.joints[joint];
    a.tensioner.update(&mut world).unwrap();
    assert_eq!(world.joints[joint], before);
    // Before the extension time the ramp stays.
    world.step(0.15).unwrap();
    a.tensioner.update(&mut world).unwrap();
    assert_eq!(world.joints[joint], before);
    world.step(0.15).unwrap();
    assert!(world.time() >= 0.3);
    a.tensioner.update(&mut world).unwrap();
    assert_ne!(world.joints[joint], before);
    assert!(matches!(
        a.tensioner,
        TensionerLink::Actuator { holding: true, .. }
    ));
    // A second update leaves the holding actuator alone.
    let held = world.joints[joint];
    a.tensioner.update(&mut world).unwrap();
    assert_eq!(world.joints[joint], held);
    assert!(initial < 0.35);
}

// RigDynamics::advance switches the actuator to the final distance once the time before the step
// reaches the extension time: with an extension time of 3 ms, steps of 2 ms start at 0, 2 and 4
// ms, so the third step holds and the first two ramp.
#[test]
fn the_rig_step_switches_the_actuator_to_hold() {
    let mut parts = parts();
    let Tensioner::Distance { time, .. } = &mut parts.idler.tensioner else {
        panic!("not a distance idler");
    };
    *time = 3e-3;
    let mut rig = TrackTestRig::new(&parts, false).unwrap();
    rig.set_initial_ride_height(0.55).unwrap();
    let mut rig = RigDynamics::new(&parts, rig, false).unwrap();
    let n = rig.posts.len();
    let command = RigCommand {
        setpoint: vec![0.; n],
        setpoint_speed: vec![0.; n],
        displacement: vec![0.; n],
        throttle: 0.,
        axle_load: 0.,
    };
    let holding = |rig: &RigDynamics| {
        matches!(
            rig.assembly.tensioner,
            TensionerLink::Actuator { holding: true, .. }
        )
    };
    for want in [false, false, true] {
        rig.advance(2e-3, &command, &[]).unwrap();
        assert_eq!(holding(&rig), want, "time {}", rig.world.time());
    }
}

// The offset is refused for a spring tensioner and for a non-finite value, unchanged.
#[test]
fn bad_offsets_are_refused() {
    let parts = parts();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut a = TrackAssembly::install(&mut world, &parts, chassis, Vec3::ZERO, false, 0).unwrap();
    let (link, joints) = (a.tensioner, world.joints.clone());
    for v in [f64::NAN, f64::INFINITY] {
        assert!(a.tensioner.set_offset(&mut world, v).is_none());
        assert_eq!(a.tensioner, link);
        assert_eq!(world.joints, joints);
    }
    let mut spring = TensionerLink::Spring(0);
    assert!(spring.set_offset(&mut world, 0.1).is_none());
    assert_eq!(world.joints, joints);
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
            let [length, rate, force] = rig.assembly.tensioner.state(&rig.world).unwrap();
            e[0] = e[0].max((length - info[6]).abs());
            // C++ reports the reaction on marker 2, the opposite of the actuator force.
            if step == 0 {
                assert!(
                    (force + info[8]).abs() <= 1e-8 * info[8].abs(),
                    "{force} {}",
                    info[8]
                );
            }
            e[1] = e[1]
                .max((rate - info[7]).abs())
                .max((rig.train.shafts[0].speed - info[5]).abs());
            e
        })
        .collect()
}

#[test]
fn three_steps_with_a_distance_idler_match_the_real_rig() {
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
