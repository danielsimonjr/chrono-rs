//! The solved ChTrackTestRig with rotational damper suspensions (src/tests/rust/track-rig-rotational.sh):
//! the M113 single-pin left assembly with its five suspensions replaced by
//! `ChRotationalDamperSuspension` (track-rig-rotational.json and
//! track-rig-rotational-suspension.json: the M113 arm, a torsion spring of 2.5e4 N·m/rad with a
//! preload of -1e4 N·m and no damping, and on the three suspensions with a shock a `ChLinkRSDA`
//! damper of 5e3 N·m·s/rad about the arm axis), advanced three steps of 2 ms in a row with the
//! contacts of each C++ step.
//!
//! Tolerances, per step (position in m, velocity in m/s, angular velocity in rad/s), those of
//! track_rig_moving.rs, declared before this table was compared: step 0 1e-13, 1e-11 and 1e-10;
//! step 1 4e-10, 2e-7 and 4e-6; step 2 2e-8, 1e-5 and 2e-4. The compiled rig moves by 3.7e-13
//! m/s, 4.7e-13 m/s and 1.7e-11 m/s in steps 0 to 2 when one arm moves by one unit in the last
//! place (PERTURB=2 of track-rig-dynamics.sh).
//!
//! Tightened to about three to five times the largest native or Wasm error with the arm springs
//! in the convention of ChLinkRSDA::CalcAngle (the arc sine in the spring frame, see
//! TrackAssembly::install) and shoe 0 on Joint::lock_spherical: step 1 4.4e-13, step 2 2.2e-11
//! m/s. With the angle in the plane of rotation instead, step 1 differs by 6e-9 m/s, because the
//! arm revolutes tilt by the error that the solver leaves. Per step: step 1 1e-14, 3e-12, 3e-11,
//! step 2 2e-13, 1e-10, 6e-10.
use chrono_rs::{
    driveline::track::{
        RateLaw, RigCommand, RigDynamics, Shock, ShockLink, TrackAssembly,
        TrackAssemblyDescription, TrackAssemblyParts, TrackTestRig,
    },
    geometry::Contact,
    math::{Quat, Vec3},
    physics::{Body, Hit, System},
};

/// Per step: position, velocity and angular velocity tolerances.
const TOLERANCE: [[f64; 3]; 3] = [
    [1e-13, 1e-11, 1e-10],
    [1e-14, 3e-12, 3e-11],
    [2e-13, 1e-10, 6e-10],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-rotational.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn parts() -> TrackAssemblyParts {
    TrackAssemblyDescription::from_json(include_str!("track-rig-rotational.json"))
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

// Each arm adds its torsion spring and then, with "Has Shock", its shock, as
// ChRotationalDamperSuspension::Construct: the shocks are torsions 1, 3 and 7 of eight.
#[test]
fn construction_matches_the_real_rig() {
    let rows = rows();
    let rig = build();
    let want = [Some(1), Some(3), None, None, Some(7)].map(|i| i.map(ShockLink::Torsion));
    assert_eq!(rig.assembly.shocks, want);
    // The shocks follow the "Has Shock" flags of the assembly file (SuspensionRef::has_shock).
    let has: Vec<bool> = parts()
        .description
        .suspensions
        .iter()
        .map(|s| s.has_shock)
        .collect();
    assert_eq!(has, [true, true, false, false, true]);
    assert_eq!(rig.world.torsion_count(), 8);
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

// The rotational shocks take part. The damping torque of a ChLinkRSDA comes from the speeds at
// the start of the step, zero in step 0, so the shocks act from step 1 on: without their
// damping (5e3 N·m·s/rad on arms turning at 3.3 rad/s) step 1 differs.
#[test]
fn the_shocks_take_part() {
    let rows = rows();
    let mut parts = parts();
    for s in &mut parts.suspensions {
        s.suspension.shock = Shock::Rotational(RateLaw::Linear(0.));
    }
    let mut rig = build_from(&parts);
    for step in [0., 1.] {
        let info = rows.iter().find(|r| r[0] == 2. && r[1] == step).unwrap();
        rig.advance(2e-3, &command(info), &contacts(&rows, step))
            .unwrap();
    }
    let mut worst = 0f64;
    for r in rows.iter().filter(|r| r[0] == 1. && r[1] == 1.) {
        let b = rig.world.body(r[2] as usize).unwrap();
        worst = worst.max((b.angular_velocity - v3(&r[23..26])).norm());
    }
    assert!(worst > 1e3 * TOLERANCE[1][2], "{worst}");
}

// A curve damper law is not built (a locked arm is); a translational suspension without the
// damping of its spring is refused, a rotational one is built with or without it.
#[test]
fn unsupported_suspensions_are_refused() {
    let base = parts();
    let install = |parts: &TrackAssemblyParts| {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
        chassis.fixed = true;
        let chassis = world.add_body(chassis);
        TrackAssembly::install(&mut world, parts, chassis, Vec3::ZERO, false, 0)
    };
    assert!(install(&base).is_some());
    let mut curve = base.clone();
    curve.suspensions[0].suspension.shock =
        Shock::Rotational(RateLaw::Curve(vec![[0., 0.], [1., 1.]]));
    assert!(install(&curve).is_none());
    let mut locked = base.clone();
    locked.description.suspensions[0].lock_arm = true;
    assert!(install(&locked).is_some());
    let mut damped = base.clone();
    damped.suspensions[0].suspension.spring_damper = Some(500.);
    assert!(install(&damped).is_some());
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
fn three_steps_with_rotational_dampers_match_the_real_rig() {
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
