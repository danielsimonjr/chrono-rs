//! Replay core-system-shafts.csv: the shafts of a compiled ChSystemNSC (AddShaft, a ChShaftsGear and a
//! ChShaftBodyRotation that `Add` takes, RemoveShaft, RemoveAllShafts, SearchShaft, GetShafts and the shaft counts)
//! stepped in one solve with a free body. The C++ solves with SPARSE_QR and the port with Chrono PSOR run to
//! convergence on the same rows; the tolerance is 1e-12 absolute, declared before the comparison (largest
//! measured 2.1e-14).
use chrono_rs::{
    coupled::Coupling,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, System, MAX_SHAFT_ITEMS},
    shaft::{Link, Shaft},
};

const TOLERANCE: f64 = 1e-12;
const DT: f64 = 1. / 128.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-system-shafts.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn shaft(inertia: f64, angle: f64, speed: f64, fixed: bool) -> Shaft {
    Shaft {
        inertia,
        angle,
        speed,
        fixed,
        ..Shaft::default()
    }
}

/// The scene of the generator: the body, then the shafts input, output, spare and ground, the gear and the
/// rotation constraint.
fn scene() -> (System, [usize; 4]) {
    let mut world = System::new(-Vec3::Z);
    world.joint_solver = Solver::ChronoPsor;
    let mut body = Body::new(3., Vec3::new(1., -0.5, 2.)).unwrap();
    body.inertia = Vec3::new(2., 3., 4.);
    body.orientation = Quat::from_axis_angle(Vec3::X, 0.3);
    body.velocity = Vec3::new(0.5, 0.25, -0.5);
    body.angular_velocity = Vec3::new(0.25, -0.125, 0.5);
    world.add_body(body);
    let mut ids = [0; 4];
    for (k, (name, s)) in [
        ("input", shaft(2., 0.5, 0.25, false)),
        ("output", shaft(0.5, -1., -0.5, false)),
        ("spare", shaft(1.5, 0., 2., false)),
        ("ground", shaft(1., 0., 0., true)),
    ]
    .into_iter()
    .enumerate()
    {
        ids[k] = world.add_shaft(s).unwrap();
        assert!(world.set_shaft_name(ids[k], name));
    }
    world
        .add_shaft_link(Link::Gear {
            a: ids[0],
            b: ids[1],
            ratio: -2.,
        })
        .unwrap();
    world
        .add_shaft_coupling(Coupling::Rotation {
            shaft: ids[0],
            body: 0,
            axis: Vec3::Z,
        })
        .unwrap();
    (world, ids)
}

/// The values of one row after step and time, in the order of the CSV.
fn observe(world: &System) -> Vec<f64> {
    let c = world.shaft_counts();
    let mut out = vec![
        c.shafts as f64,
        c.sleeping as f64,
        c.fixed as f64,
        c.total as f64,
        world.shaft_ids().len() as f64,
    ];
    for name in ["input", "output"] {
        let s = world.search_shaft(name).and_then(|i| world.shaft(i));
        out.extend([s.map_or(0., |s| s.angle), s.map_or(0., |s| s.speed)]);
    }
    out.push(f64::from(u8::from(world.search_shaft("spare").is_some())));
    let b = world.body(0).unwrap();
    let w = b.direction_to_local(b.angular_velocity);
    let q = b.orientation;
    out.extend([b.position.x, b.position.y, b.position.z]);
    out.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
    out.extend([q.w, q.x, q.y, q.z, w.x, w.y, w.z]);
    out
}

#[test]
fn system_shafts_match_the_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), 48);
    let (mut world, ids) = scene();
    let mut worst: f64 = 0.;
    for r in &rows {
        let n = r[0] as usize;
        if n == 17 {
            assert!(world.remove_shaft(ids[2]));
        }
        if n == 33 {
            assert_eq!(world.remove_all_shafts(), 3);
        }
        if let Some(input) = world.shaft(ids[0]).copied() {
            let torque = if n <= 24 { 3. } else { -1. };
            assert!(world.set_shaft(ids[0], Shaft { torque, ..input }));
        }
        world.step(DT).unwrap();
        assert!((world.time() - r[1]).abs() < 1e-15);
        let actual = observe(&world);
        assert_eq!(actual.len() + 2, r.len());
        for (k, (a, e)) in actual.iter().zip(&r[2..]).enumerate() {
            worst = worst.max((a - e).abs());
            assert!((a - e).abs() <= TOLERANCE, "step {n} value {k}: {a} vs {e}");
        }
    }
    println!("largest error {worst:e}");
}

#[test]
fn the_gear_and_the_body_share_one_solve() {
    // Without the rotation constraint the body spin about z does not follow the input shaft.
    let (mut joined, _) = scene();
    let mut world = System::new(-Vec3::Z);
    world.joint_solver = Solver::ChronoPsor;
    world.add_body(joined.body(0).unwrap().clone());
    joined.step(DT).unwrap();
    world.step(DT).unwrap();
    let wz = |w: &System| {
        let b = w.body(0).unwrap();
        b.direction_to_local(b.angular_velocity).z
    };
    let input = joined.shaft(0).unwrap().speed;
    assert!((wz(&joined) - input).abs() < 1e-10);
    assert!((wz(&world) - wz(&joined)).abs() > 1e-3);
}

#[test]
fn refused_shaft_calls_leave_the_system_unchanged() {
    let (mut world, ids) = scene();
    let before = format!(
        "{:?}",
        (
            world.shaft_ids(),
            world.shaft_counts(),
            world.shaft_train().map(|t| t.links.len())
        )
    );
    // An invalid shaft, a link to a missing shaft, a coupling to a missing body.
    assert!(world.add_shaft(shaft(0., 0., 0., false)).is_none());
    assert!(world.add_shaft(shaft(1., f64::NAN, 0., false)).is_none());
    assert!(world
        .add_shaft_link(Link::Gear {
            a: ids[0],
            b: 99,
            ratio: 1.
        })
        .is_none());
    assert!(world
        .add_shaft_link(Link::Gear {
            a: ids[0],
            b: ids[1],
            ratio: 0.
        })
        .is_none());
    assert!(world
        .add_shaft_coupling(Coupling::Rotation {
            shaft: ids[2],
            body: 5,
            axis: Vec3::Z
        })
        .is_none());
    // A shaft that the gear or the rotation constraint uses, and a body that a constraint uses, stay.
    assert!(!world.remove_shaft(ids[0]));
    assert!(!world.remove_shaft(ids[1]));
    assert!(!world.remove_body(0));
    assert!(!world.set_shaft(ids[0], shaft(-1., 0., 0., false)));
    assert!(!world.set_shaft_name(
        ids[0],
        &"x".repeat(chrono_rs::physics::object::MAX_NAME + 1)
    ));
    assert_eq!(world.shaft_info(ids[0]).unwrap().name(), "input");
    let after = format!(
        "{:?}",
        (
            world.shaft_ids(),
            world.shaft_counts(),
            world.shaft_train().map(|t| t.links.len())
        )
    );
    assert_eq!(before, after);
    // A removed shaft keeps its index, leaves the search and refuses a second removal and new links.
    assert!(world.remove_shaft(ids[2]));
    assert!(!world.remove_shaft(ids[2]));
    assert!(world.shaft(ids[2]).is_none());
    assert!(world
        .add_shaft_link(Link::Gear {
            a: ids[0],
            b: ids[2],
            ratio: 1.
        })
        .is_none());
    assert!(world
        .add_shaft_coupling(Coupling::Rotation {
            shaft: ids[2],
            body: 0,
            axis: Vec3::Z
        })
        .is_none());
    assert_eq!(world.add_shaft(shaft(1., 0., 0., false)), Some(4));
    // A system with shafts refuses an implicit timestepper.
    world
        .set_timestepper_type(chrono_rs::timestepper::Type::Hht)
        .unwrap();
    let time = world.time();
    assert!(world.step(DT).is_err());
    assert_eq!(world.time(), time);
}

#[test]
fn the_shaft_items_have_a_limit() {
    let mut world = System::new(Vec3::ZERO);
    for _ in 0..MAX_SHAFT_ITEMS {
        assert!(world.add_shaft(Shaft::default()).is_some());
    }
    assert!(world.add_shaft(Shaft::default()).is_none());
    assert_eq!(world.shaft_counts().total, MAX_SHAFT_ITEMS);
    assert_eq!(world.remove_all_shafts(), MAX_SHAFT_ITEMS);
    assert_eq!(world.shaft_counts().total, 0);
    assert!(world.shaft_train().is_none());
}

#[test]
fn force_to_rest_all_stops_the_bodies_and_the_shafts() {
    // ChAssembly::ForceToRest: ChBody::ForceToRest on each body and ChShaft::ForceToRest on each shaft.
    let (mut world, ids) = scene();
    world.step(DT).unwrap();
    let before = world.body(0).unwrap().position;
    world.force_to_rest_all();
    let b = world.body(0).unwrap();
    assert_eq!(
        (b.velocity, b.angular_velocity, b.position),
        (Vec3::ZERO, Vec3::ZERO, before)
    );
    assert!(ids.iter().all(|&i| world.shaft(i).unwrap().speed == 0.));
}

#[test]
fn a_removed_shaft_rests_and_a_removed_body_takes_no_constraint() {
    let (mut world, ids) = scene();
    let body = world.add_body(Body::new(1., Vec3::X).unwrap());
    assert!(world.remove_shaft(ids[2]) && world.remove_body(body));
    let spare = world.shaft_train().unwrap().shafts[ids[2]];
    assert!(spare.fixed && spare.speed == 0. && spare.torque == 0.);
    let link = Coupling::Rotation {
        shaft: ids[0],
        body,
        axis: Vec3::Z,
    };
    assert!(world.add_shaft_coupling(link).is_none());
}

#[test]
fn a_shaft_that_overflows_fails_the_step_and_keeps_the_system() {
    let (mut world, _) = scene();
    world.step(DT).unwrap();
    world
        .add_shaft(shaft(1., f64::MAX, f64::MAX, false))
        .unwrap();
    let before = (bits(&world), world.time());
    for _ in 0..2 {
        assert!(world.step(1e3).is_err());
        assert!(world.shaft_step_error().is_some());
        assert_eq!(before, (bits(&world), world.time()));
    }
}

/// The bits of the bodies, shafts and reactions, with the shaft names and counts.
fn bits(w: &System) -> (Vec<u64>, Vec<String>, Vec<usize>) {
    let mut out: Vec<f64> = observe(w);
    let train = w.shaft_train().unwrap();
    for s in &train.shafts {
        out.extend([s.inertia, s.angle, s.speed, s.torque]);
    }
    out.extend(&train.reactions);
    out.extend(&w.shaft_couplings().unwrap().reactions);
    let ids = w.shaft_ids();
    let name = |&i: &usize| w.shaft_info(i).unwrap().name().to_string();
    (
        out.into_iter().map(f64::to_bits).collect(),
        ids.iter().map(name).collect(),
        ids,
    )
}

#[test]
fn a_checkpoint_holds_the_train_and_restarts_bit_for_bit() {
    let (mut world, ids) = scene();
    for n in 0..20 {
        if n == 9 {
            assert!(world.remove_shaft(ids[2]));
        }
        let input = *world.shaft(ids[0]).unwrap();
        assert!(world.set_shaft(
            ids[0],
            Shaft {
                torque: 3.,
                ..input
            }
        ));
        world.step(DT).unwrap();
    }
    let reaction = world.shaft_couplings().unwrap().reactions[0];
    assert!(reaction.abs() > 1e-2, "the constraint carries {reaction}");
    let bytes = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(bits(&world), bits(&restored));
    assert_eq!(restored.checkpoint().unwrap(), bytes);
    assert!(restored.shaft(ids[2]).is_none() && !restored.remove_shaft(ids[2]));
    for _ in 0..20 {
        world.step(DT).unwrap();
        restored.step(DT).unwrap();
        assert_eq!(bits(&world), bits(&restored));
    }
    // A cut record is refused at every length, and a system without shafts writes no section.
    for end in 0..bytes.len() {
        assert!(System::from_checkpoint(&bytes[..end]).is_none());
    }
    let section = |b: &[u8]| b.windows(4).any(|w| w == b"SH01");
    assert!(section(&bytes));
    world.remove_all_shafts();
    assert!(!section(&world.checkpoint().unwrap()));
}

#[test]
fn a_checkpoint_holds_the_most_shaft_items() {
    let mut world = System::new(Vec3::ZERO);
    for _ in 0..MAX_SHAFT_ITEMS {
        world.add_shaft(Shaft::default()).unwrap();
    }
    let bytes = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.shaft_counts().total, MAX_SHAFT_ITEMS);
    assert!(restored.add_shaft(Shaft::default()).is_none());
}
