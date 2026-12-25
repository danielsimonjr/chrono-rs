//! Settings of `ChCollisionSystemBullet` against compiled C++
//! (src/tests/rust/bullet-settings.sh): the contact breaking threshold, the
//! timers of both phases, `SetNumThreads`, `Add`, `Remove` and `Clear`, for
//! a sphere that rests on a box.
use chrono_rs::{
    collision::query::CollisionTimers,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System, VIS_AABB},
};
use std::cell::Cell;

/// Absolute tolerance of the contact, declared before the comparison: the
/// scalar path repeats the single-precision steps of Bullet.
const TOLERANCE: f64 = 2.2e-15;

fn ball() -> Body {
    let mut b = Body::new(1., Vec3::new(0.1, 0.2, 0.5)).unwrap();
    b.radius = 0.25;
    b
}

fn world() -> System {
    let mut w = System::new(Vec3::ZERO);
    w.mesh_contact_mode = MeshContactMode::Scalar;
    w.joint_solver = Solver::ChronoPsor;
    assert!(w.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., Vec3::ZERO, Vec3::new(2., 2., 0.5)).unwrap();
    floor.fixed = true;
    w.add_body(floor);
    w.add_body(ball());
    w
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("bullet-settings.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == kind)
        .collect()
}

#[test]
fn breaking_threshold_widens_only_the_drawn_boxes() {
    let mut w = world();
    let (lines, contacts) = (rows(0.), rows(1.));
    assert_eq!((lines.len(), contacts.len()), (96, 4));
    assert_eq!(w.contact_breaking_threshold(), 0.004);
    for (expected, contact) in lines.chunks(24).zip(&contacts) {
        w.set_contact_breaking_threshold(contact[1]).unwrap();
        assert_eq!(w.contact_breaking_threshold(), contact[1]);
        let drawn = w.collision_lines(VIS_AABB, 1.).unwrap();
        assert_eq!(drawn.len(), 24);
        for (line, row) in drawn.iter().zip(expected) {
            let actual: Vec<f64> = [line.from, line.to, line.color]
                .iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .collect();
            assert_eq!(row[1], contact[1]);
            assert_eq!(actual, row[2..]);
        }
        let hits = w.contacts().unwrap();
        assert_eq!(hits.len() as f64, contact[2]);
        let (c, sphere_first) = (hits[0].contact, hits[0].a == 1);
        let (on_box, on_ball) = if sphere_first {
            (c.point_b, c.point_a)
        } else {
            (c.point_a, c.point_b)
        };
        let expected = [&contact[3..6], &contact[6..9]].map(|v| Vec3::new(v[0], v[1], v[2]));
        let forward = (on_box - expected[0])
            .norm()
            .max((on_ball - expected[1]).norm());
        let backward = (on_box - expected[1])
            .norm()
            .max((on_ball - expected[0]).norm());
        assert!(
            forward.min(backward) <= TOLERANCE,
            "{on_box:?} {on_ball:?} {contact:?}"
        );
        assert!((c.depth - contact[9]).abs() <= TOLERANCE);
    }
    for bad in [-1e-9, f64::NAN, f64::INFINITY, 1e39] {
        assert!(w.set_contact_breaking_threshold(bad).is_err());
        assert_eq!(w.contact_breaking_threshold(), 1.);
    }
    // ChSystem::Clear keeps the setting.
    w.clear();
    assert_eq!(w.contact_breaking_threshold(), 1.);
}

thread_local! {
    static READS: Cell<u64> = const { Cell::new(0) };
}

// Reads n = 0, 1, 2, ... give n^2 microseconds.
fn clock() -> u64 {
    let n = READS.get();
    READS.set(n + 1);
    n * n * 1000
}

#[test]
fn collision_timers_add_up_until_reset() {
    let mut w = world();
    let zero = CollisionTimers::default();
    w.contacts().unwrap();
    assert_eq!(w.collision_timers(), zero);
    w.set_collision_clock(Some(clock));
    let near = |t: CollisionTimers, broad: f64, narrow: f64| {
        assert!((t.broad - broad * 1e-6).abs() < 1e-18, "{t:?}");
        assert!((t.narrow - narrow * 1e-6).abs() < 1e-18, "{t:?}");
    };
    // Reads 0, 1 around the broadphase and 2, 3 around the narrow phase.
    w.contacts().unwrap();
    near(w.collision_timers(), 1., 5.);
    // ComputeCollisions resets nothing: 4..5 adds 9, 6..7 adds 13.
    w.contacts().unwrap();
    near(w.collision_timers(), 10., 18.);
    // A step resets both first: 8..9 and 10..11.
    w.step(1e-3).unwrap();
    near(w.collision_timers(), 17., 21.);
    w.reset_collision_timers();
    let compiled = &rows(2.)[0];
    assert_eq!(w.collision_timers(), zero);
    assert_eq!(compiled[1..], [zero.broad, zero.narrow, 1.]);
    w.contacts().unwrap();
    w.set_collision_clock(None);
    let kept = w.collision_timers();
    w.contacts().unwrap();
    assert_eq!(w.collision_timers(), kept);
}

#[test]
fn threads_removal_and_clear_match_cpp() {
    let mut w = world();
    w.set_num_threads(1, 2, 1);
    assert_eq!(w.num_threads_collision(), 2);
    assert_eq!(w.contacts().unwrap().len() as f64, rows(3.)[0][1]);
    let count = &rows(4.)[0];
    assert!(w.remove_body(1));
    assert_eq!(w.contacts().unwrap().len() as f64, count[1]);
    w.add_body(ball());
    assert_eq!(w.contacts().unwrap().len() as f64, count[2]);
    assert!(w.remove_all_bodies());
    assert_eq!(w.contacts().unwrap().len() as f64, count[3]);
    w.clear();
    assert!(w.contacts().unwrap().is_empty());
}

#[test]
fn staged_contacts_are_those_of_one_run() {
    let mut w = world();
    let hits = |w: &mut System| format!("{:?}", w.contacts().unwrap());
    let plain = hits(&mut w);
    assert!(w.staged_contacts().is_err());
    w.stage_contacts().unwrap();
    assert_eq!(format!("{:?}", w.staged_contacts().unwrap()), plain);
    assert!(w.staged_contacts().is_err());
    // Another query, a step and Clear drop the pairs.
    w.stage_contacts().unwrap();
    assert_eq!(hits(&mut w), plain);
    assert!(w.staged_contacts().is_err());
    w.stage_contacts().unwrap();
    w.step(1e-3).unwrap();
    assert!(w.staged_contacts().is_err());
    // A body that is not valid refuses the first phase and drops the pairs,
    // also where the bounds of the broadphase do not show it.
    w.stage_contacts().unwrap();
    w.body_mut(0).unwrap().velocity.x = f64::NAN;
    assert!(w.stage_contacts().is_err());
    assert!(w.staged_contacts().is_err());
    w.body_mut(0).unwrap().velocity.x = 0.;
    // So does a body that comes or goes: the hits would name other bodies.
    w.stage_contacts().unwrap();
    w.add_body(ball());
    assert!(w.staged_contacts().is_err());
    w.stage_contacts().unwrap();
    assert!(w.remove_body(1));
    assert!(w.staged_contacts().is_err());
    w.stage_contacts().unwrap();
    w.clear();
    assert!(w.staged_contacts().is_err());
}
