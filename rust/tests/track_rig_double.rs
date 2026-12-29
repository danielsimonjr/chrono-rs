//! The solved ChTrackTestRig with double-pin shoes (ChTrackAssemblyDoublePin, ChTrackShoeDoublePin).
//!
//! src/tests/rust/track-rig-double.sh: the M113 double-pin left assembly, 63 shoes with one
//! connector each, a ChLinkRSDA at every pin, three steps of 2 ms in a row with the contacts of
//! each C++ step (sprocket against connectors, shoes against wheels and posts).
//! src/tests/rust/track-rig-double-two.sh: the same assembly with two connectors per shoe and a
//! ChLoadBodyBodyBushingGeneric at every pin, four steps without contacts, solved in C++ by
//! ChSolverSparseLU because ChSolverBB throws for the matrices of bushings.
//!
//! Tolerances, declared before the comparison unless stated, per step (m, m/s, rad/s).
//!
//! One connector: step 0 2e-13, 1e-10, 1e-9 (as track_rig_locked.rs); step 1 2e-12, 1e-9, 1e-8; step 2
//! 4e-9, 2e-6, 2e-5, about a hundred times the change of the compiled steps when one body moves
//! by one unit in the last place (1.9e-13, 8.2e-12 and 2.4e-8 m/s). The solver takes 60 iterations
//! on both sides. At its default of 150 the comparison of step 1 says nothing: there a change of
//! 1e-12 of the bending stiffness moves the Rust step by 0.03 m/s, and one unit in the last place
//! of one position moves the compiled step 2 by 9.9e-3 m/s.
//!
//! Two connectors: step 0 1e-8, 5e-6, 2e-5; steps 1 to 3 1e-6, 4e-4, 1.5e-3. ChLoadCustomMultiple takes
//! the stiffness and damping matrices by differences of 1e-8, which magnify rounding: changes of one
//! unit in the last place of the positions and quaternions of the shoes move the compiled steps
//! by 8.6e-7, 2.0e-5, 2.4e-5 and 5.9e-5 m/s. Step 0 was first declared at 1e-10, 5e-8, 2e-7 from a change
//! of one position alone (4.6e-9 m/s) and failed at 1.07e-6 m/s; it is now about five times the
//! compiled rounding.
//!
//! Without a collision system the compiled post motors of step k still hold the setpoint of step
//! k - 1 (the table: no post moves in step 1, whose setpoint is 0.023 m), so the replay of the
//! second table gives each step the setpoints of the row before.
use chrono_rs::{
    driveline::track::{
        DoublePinTopology, PartInertia, PinLink, RigCommand, RigDynamics, TrackAssemblyDescription,
        TrackAssemblyParts, TrackShoe, TrackTestRig,
    },
    geometry::Contact,
    joints::{Joint, Rotation, Solver},
    math::{Quat, Vec3},
    physics::Hit,
};

const ONE: [[f64; 3]; 3] = [
    [2e-13, 1e-10, 1e-9],
    [2e-12, 1e-9, 1e-8],
    [4e-9, 2e-6, 2e-5],
];
const TWO: [[f64; 3]; 4] = [
    [1e-8, 5e-6, 2e-5],
    [1e-6, 4e-4, 1.5e-3],
    [1e-6, 4e-4, 1.5e-3],
    [1e-6, 4e-4, 1.5e-3],
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows(two: bool) -> Vec<Vec<f64>> {
    let text = if two {
        include_str!("track-rig-double-two.csv")
    } else {
        include_str!("track-rig-double.csv")
    };
    text.lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn parts(two: bool) -> TrackAssemblyParts {
    let text = if two {
        include_str!("track-rig-double-two.json").to_owned()
    } else {
        data("M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json").unwrap()
    };
    let parts = TrackAssemblyDescription::from_json(&text)
        .unwrap()
        .load(data);
    parts.unwrap()
}

fn build(parts: &TrackAssemblyParts, compiled_quirks: bool) -> Option<RigDynamics> {
    let mut rig = TrackTestRig::new(parts, true).unwrap();
    rig.compiled_quirks = compiled_quirks;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.02).unwrap();
    rig.set_max_torque(5000.).unwrap();
    RigDynamics::new(parts, rig, true)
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

/// The rig of a table as its C++ solver steps it.
fn rig(two: bool) -> RigDynamics {
    let mut rig = build(&parts(two), true).unwrap();
    if two {
        rig.world.joint_solver = Solver::default();
    } else {
        for bad in [0, 4097] {
            assert!(rig.set_max_iterations(bad).is_none());
        }
        rig.set_max_iterations(60).unwrap();
    }
    rig
}

/// Advance the rig through the steps of the table; per step the largest errors.
fn replay(rig: &mut RigDynamics, rows: &[Vec<f64>], steps: usize) -> Vec<[f64; 3]> {
    replay_from(rig, rows, 0..steps)
}

fn replay_from(
    rig: &mut RigDynamics,
    rows: &[Vec<f64>],
    mut steps: std::ops::Range<usize>,
) -> Vec<[f64; 3]> {
    steps
        .by_ref()
        .map(|step| {
            let s = step as f64;
            let info = rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
            let hits = contacts(rows, s);
            assert_eq!(hits.len() as f64, info[11]);
            let mut command = command(info);
            if hits.is_empty() {
                let before = rows.iter().find(|r| r[0] == 2. && r[1] == s - 1.);
                let posts = command.setpoint.len();
                command.setpoint = before.map_or(vec![0.; posts], |r| self::command(r).setpoint);
            }
            rig.advance(2e-3, &command, &hits).unwrap();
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

fn check(errors: &[[f64; 3]], tolerance: &[[f64; 3]]) {
    for (step, e) in errors.iter().enumerate() {
        eprintln!(
            "step {step}: dp {:e} m, dv {:e} m/s, dw {:e} rad/s",
            e[0], e[1], e[2]
        );
    }
    for (step, (e, tol)) in errors.iter().zip(tolerance).enumerate() {
        assert!(
            e.iter().zip(tol).all(|(e, t)| e <= t),
            "step {step}: {e:?} above {tol:?}"
        );
    }
}

// Bodies in the order of Chrono, with their mass, inertia and pose: each shoe body is followed by its
// connector, or its left and right connectors.
#[test]
fn construction_matches_the_real_rig() {
    for two in [false, true] {
        let (rows, rig) = (rows(two), rig(two));
        let bodies: Vec<_> = rows.iter().filter(|r| r[0] == 1. && r[1] == -1.).collect();
        assert_eq!(bodies.len(), rig.world.bodies().len());
        let a = &rig.assembly;
        assert_eq!((a.shoes.len(), a.connectors.len()), (63, 63));
        let width = if two { 2 } else { 1 };
        for (i, (&s, c)) in a.shoes.iter().zip(&a.connectors).enumerate() {
            assert_eq!(s, a.shoes[0] + i * (1 + width));
            assert_eq!(*c, (s + 1..=s + width).collect::<Vec<_>>());
        }
        for r in bodies {
            let b = rig.world.body(r[2] as usize).unwrap();
            if r[10] == 1. {
                assert!(b.fixed);
                continue;
            }
            assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
            assert!((b.inertia - v3(&r[4..7])).norm() <= 1e-15, "body {}", r[2]);
            let q = Quat::new(r[16], r[17], r[18], r[19]);
            let e = (b.position - v3(&r[13..16]))
                .norm()
                .max((b.orientation - q).norm().min((b.orientation + q).norm()));
            assert!(e < 1e-12, "body {}: {e}", r[2]);
        }
    }
}

#[test]
fn steps_with_one_connector_match_the_real_rig() {
    let rows = rows(false);
    check(&replay(&mut rig(false), &rows, ONE.len()), &ONE);
}

// The tension of every shoe (ChTrackShoeDoublePin::GetTension, the sum of the forces of its two pin
// bushings on the shoe) after each step. Tolerances: the bushing stiffness of 2e5 N/m and damping of
// 100 N s/m times the position and velocity tolerances, on two pins: 5e-3 N after step 0 and
// 0.5 N after the others, on forces up to 1.7e3 N.
#[test]
fn steps_with_two_connectors_match_the_real_rig() {
    let rows = rows(true);
    let mut rig = rig(true);
    let mut errors = Vec::new();
    for step in 0..TWO.len() {
        errors.extend(replay_from(&mut rig, &rows, step..step + 1));
        let (mut worst, mut largest) = (0f64, 0f64);
        let list: Vec<_> = rows
            .iter()
            .filter(|r| r[0] == 6. && r[1] == step as f64)
            .collect();
        assert_eq!(list.len(), 63);
        for r in list {
            let got = rig.tension(r[2] as usize).unwrap();
            worst = worst.max((got - v3(&r[3..6])).norm());
            largest = largest.max(got.norm());
        }
        eprintln!("step {step}: tension within {worst:e} N of {largest:e} N");
        assert!(largest > 100.);
        assert!(worst <= if step == 0 { 5e-3 } else { 0.5 }, "{worst}");
    }
    check(&errors, &TWO);
    assert!(rig.tension(63).is_none());
    // A chain with joints does not report its pin forces.
    assert!(self::rig(false).tension(0).is_none());
}

// GetMass, GetCOMFrame and GetInertia of every shoe (kind 7) and of the assembly (kind 8), with the
// connectors. Tolerances as track_rig_inertia.rs: 1e-12 relative to the part, and the compiled
// assembly inertia 1e-12 relative to its largest entry.
#[test]
fn inertia_properties_match_the_real_rig() {
    for two in [false, true] {
        let (rows, rig) = (rows(two), rig(two));
        let mut count = 0;
        for r in rows.iter().filter(|r| r[0] == 5. && r[2] >= 7.) {
            let p: PartInertia = if r[2] == 7. {
                rig.assembly.shoe_inertia(&rig.world, r[3] as usize)
            } else {
                rig.assembly.inertia(&rig.world, true)
            }
            .unwrap();
            count += 1;
            assert!((p.mass - r[4]).abs() <= 1e-12 * r[4], "{} {}", p.mass, r[4]);
            assert!((p.transform.position - v3(&r[5..8])).norm() <= 1e-12);
            assert!((p.com.position - v3(&r[12..15])).norm() <= 1e-12);
            let scale = r[19..28].iter().fold(1f64, |m, v| m.max(v.abs()));
            for (a, b) in p.inertia.as_flattened().iter().zip(&r[19..28]) {
                assert!((a - b).abs() <= 1e-12 * scale, "{two} {r:?}: {a} {b}");
            }
        }
        assert_eq!(count, 64);
    }
}

// The one connector body stands for two bodies of mass m at -w/2 and w/2 along its Y axis. The
// parallel-axis theorem adds 2 m (w/2)^2 to its moments about X and Z. The archived ChTrackShoeDoublePin
// adds it to the moment about Y, which the offset does not change.
#[test]
fn the_connector_offset_enters_the_transverse_moments() {
    let parts = parts(false);
    let TrackShoe::DoublePin(shoe) = &parts.shoe else {
        panic!()
    };
    assert_eq!(shoe.shoe.topology, DoublePinTopology::OneConnector);
    let (m, w) = (shoe.connector_mass, shoe.shoe.width);
    let offset = 2. * m * (w / 2.) * (w / 2.);
    let j = 2. * shoe.connector_inertia;
    let (mass, inertia) = shoe.connector_body(false);
    assert_eq!(mass, 2. * m);
    let exact = Vec3::new(j.x + offset, j.y, j.z + offset);
    assert!((inertia - exact).norm() < 1e-15);
    let (_, compiled) = shoe.connector_body(true);
    assert!((compiled - Vec3::new(j.x, j.y + offset, j.z)).norm() < 1e-15);
    // The rig uses the exact moments unless it follows the archived code.
    let rig = build(&parts, false).unwrap();
    let c = rig.assembly.connectors[0][0];
    assert_eq!(rig.world.body(c).unwrap().inertia, inertia);
}

// Joints and bushings of the pins, by the shoe index and the topology.
#[test]
fn pins_have_the_joints_of_connect() {
    let one = rig(false);
    let kinds: Vec<_> = one.assembly.pins[..2]
        .iter()
        .map(|p| match p[..] {
            [PinLink::Joint(j)] => one.world.joints[j],
            _ => panic!("{p:?}"),
        })
        .collect();
    let rotation = |j: &Joint| match j {
        Joint::Anchored { rotation, .. } => *rotation,
        _ => panic!("{j:?}"),
    };
    assert!(matches!(
        rotation(&kinds[0]),
        Rotation::LockSpherical { .. }
    ));
    assert!(matches!(rotation(&kinds[1]), Rotation::LockRevolute { .. }));
    // Two RSDA per shoe beside the five suspension springs.
    assert_eq!(one.world.torsion_count(), 5 + 2 * 63);
    let two = rig(true);
    assert_eq!(two.world.torsion_count(), 5 + 4 * 63);
    assert!(two.assembly.pins.iter().all(|p| p.len() == 2));
    assert!(two.world.bushing(4 * 63 - 1).is_some() && two.world.bushing(4 * 63).is_none());
    // Two connectors without bushings: C++ asserts, the installer refuses.
    let mut parts = parts(true);
    parts.description.shoes.bushing = None;
    assert!(build(&parts, true).is_none());
}

// ChTrackShoeDoublePin::Construct, Connect, Connect1 and Connect2 through TrackAssembly::install
// on a bare chassis: one or two connector bodies follow each shoe, as in the rig, and the rig
// gives the connector bodies GetSprocketContactMaterial (DoublePinShoeSpec::connector_material,
// stored at f32 friction and restitution as ChContactMaterialData::CreateMaterial does).
#[test]
fn installed_connectors_and_their_material() {
    use chrono_rs::{
        driveline::track::TrackAssembly,
        physics::{Body, System},
    };
    for two in [false, true] {
        let parts = parts(two);
        let TrackShoe::DoublePin(shoe) = &parts.shoe else {
            panic!()
        };
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
        chassis.fixed = true;
        let chassis = world.add_body(chassis);
        let a = TrackAssembly::install(&mut world, &parts, chassis, Vec3::ZERO, true, 0).unwrap();
        assert_eq!(shoe.shoe.topology == DoublePinTopology::TwoConnectors, two);
        let width = if two { 2 } else { 1 };
        assert_eq!(a.shoes.len(), 63);
        assert!(a.connectors.iter().all(|c| c.len() == width));
        let rig = rig(two);
        let f = |v: Option<f64>| v.map(|v| f64::from(v as f32));
        for &c in rig.assembly.connectors.iter().flatten() {
            let m = rig.world.body(c).unwrap().material;
            assert_eq!(m.friction, f(shoe.connector_material.friction));
            assert_eq!(m.restitution, f(shoe.connector_material.restitution));
        }
        let count = world.bodies().len();
        let nan = Vec3::new(f64::NAN, 0., 0.);
        assert!(TrackAssembly::install(&mut world, &parts, chassis, nan, true, 0).is_none());
        assert_eq!(world.bodies().len(), count);
    }
}
