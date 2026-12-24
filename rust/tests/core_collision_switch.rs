//! ChBody::EnableCollision during a simulation. Reference: src/tests/rust/core-collision-switch.sh, which writes
//! rust/tests/core-collision-switch.csv and describes the scenes: a sphere on a box on a fixed floor and a second
//! sphere on the floor, where the floor, the upper sphere and the box are disabled and enabled in turn (0
//! ChSystemNSC, 1 ChSystemSMC), an NSC scene whose upper sphere starts disabled (2) and one where three bodies are enabled in one
//! gap between steps, not in the order of their IDs (3). Columns: scene, step, body,
//! enabled, contacts of the system, body hit by a vertical ray (-1 none, 3 floor) at the poses before the step, z of the
//! hit, position, rotation
//! (w, x, y, z), velocity and angular velocity in world axes. SI units.
//!
//! Tolerance: the flags, the contact count and the body of the ray exactly, every other value 1e-11 absolute. From
//! step 108 of scene 0 and step 36 of scene 3 it is 4e-8: Bullet computes distances in single precision, and there one
//! distance of the box rounds to the neighbouring value, up to 6.2e-11 m away. Divided by the step of 2e-3 s this is
//! 3.1e-8 m/s for one step. Another order of the contacts in scene 3 gives an error of 9.6e-6 before step 65. At step 65
//! the box of scene 3 lands again: its four distances then round differently, which the 50 sweeps of PSOR turn into
//! 6.6e-7 for one step, so the bound is 1e-6 from there.
use chrono_rs::{
    math::Vec3,
    physics::{Body, RayFilter, Smc, System},
};

const DT: f64 = 2e-3;
const STEPS: usize = 130;
const TABLE: &str = include_str!("core-collision-switch.csv");

fn sphere(position: Vec3) -> Body {
    let mut body = Body::new(1., position).unwrap();
    body.radius = 0.2;
    body.inertia = Vec3::new(0.016, 0.016, 0.016);
    body
}

/// The bodies of one scene: 0 floor, 1 box, 2 upper sphere, 3 lower sphere.
fn scene(id: usize) -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    if id == 1 {
        assert!(world.set_smc(Some(Smc::default())));
    }
    let mut floor = Body::cuboid(1., -0.1 * Vec3::Z, Vec3::new(4., 4., 0.2)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    let mut cube = Body::cuboid(2., 0.2 * Vec3::Z, Vec3::new(0.4, 0.4, 0.4)).unwrap();
    cube.inertia = Vec3::new(0.05, 0.05, 0.05);
    world.add_body(cube);
    let mut upper = sphere(Vec3::new(0.05, 0.02, if id == 2 { 0.59 } else { 0.6 }));
    upper.collide = id != 2;
    world.add_body(upper);
    let mut lower = sphere(Vec3::new(0.7, 0., 0.2));
    lower.velocity = Vec3::new(0.5, 0.1, 0.);
    world.add_body(lower);
    world
}

/// Step, body and state of each switch, made before the step.
fn plan(id: usize) -> &'static [(usize, usize, bool)] {
    match id {
        0 => &[
            (31, 0, false),
            (46, 0, true),
            (71, 2, false),
            (81, 2, true),
            (101, 1, false),
            (106, 1, true),
        ],
        1 => &[
            (31, 0, false),
            (36, 0, true),
            (71, 2, false),
            (76, 2, true),
            (101, 1, false),
            (104, 1, true),
        ],
        2 => &[(11, 2, true)],
        _ => &[
            (31, 1, false),
            (31, 2, false),
            (31, 3, false),
            (36, 2, true),
            (36, 3, true),
            (36, 1, true),
        ],
    }
}

fn switch(world: &mut System, id: usize, step: usize) {
    for &(at, body, state) in plan(id) {
        if at == step {
            assert!(world.set_collision_enabled(body, state));
        }
    }
}

fn tolerance(id: usize, step: usize) -> f64 {
    match (id, step) {
        (0, 108..) | (3, 36..=64) => 4e-8,
        (3, 65..) => 1e-6,
        _ => 1e-11,
    }
}

/// Compare every row and return the largest error of the continuous columns.
fn replay(id: usize, restore_at: Option<usize>) -> f64 {
    let mut world = scene(id);
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|row: &Vec<f64>| row[0] == id as f64)
        .collect();
    assert_eq!(rows.len(), 3 * STEPS);
    let mut worst = 0f64;
    for step in 1..=STEPS {
        switch(&mut world, id, step);
        // A checkpoint between the switch and the step keeps the switch and its place in the call order.
        if restore_at == Some(step) {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        }
        // ChCollisionSystemBullet::RayHit reads the poses of the last detection, which are those before the step.
        let ray = world
            .ray_hit(
                Vec3::new(0.05, 0.02, 2.),
                Vec3::new(0.05, 0.02, -1.),
                RayFilter::default(),
            )
            .unwrap();
        world.step(DT).unwrap();
        for i in 0..3 {
            let row = &rows[3 * (step - 1) + i];
            let b = world.body(i + 1).unwrap();
            let hit = ray.map_or(-1., |h| if h.body == 0 { 3. } else { h.body as f64 - 1. });
            let flags = [
                step as f64,
                i as f64,
                f64::from(u8::from(b.collide)),
                world.contact_reports().len() as f64,
                hit,
            ];
            assert_eq!(flags, row[1..6], "scene {id}, step {step}, body {i}");
            let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            let z = ray.map_or(0., |h| h.point.z);
            let values = [
                z, p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ];
            for (value, expected) in values.iter().zip(&row[6..]) {
                let error = (value - expected).abs();
                assert!(
                    error <= tolerance(id, step),
                    "scene {id}, step {step}, body {i}: {error:e}"
                );
                worst = worst.max(error);
            }
        }
    }
    worst
}

#[test]
fn switched_bodies_match_chrono() {
    for id in 0..4 {
        println!("scene {id}: largest error {:e}", replay(id, None));
    }
}

#[test]
fn a_checkpoint_keeps_the_switch() {
    // Restores right after a body is disabled and right after it is enabled, before the step sees the change.
    for (id, step) in [
        (0, 31),
        (0, 46),
        (0, 75),
        (1, 36),
        (1, 101),
        (2, 5),
        (2, 11),
        (3, 36),
    ] {
        replay(id, Some(step));
    }
}

#[test]
fn the_switch_keeps_shape_and_filter() {
    let mut world = scene(0);
    assert!(world.set_collision_filter(2, 3, 0x00ff));
    let bounds = world.model_bounds(2, false).unwrap();
    assert!(bounds.is_some());
    assert!(world.set_collision_enabled(2, false));
    // A filter set while the body is disabled acts when it is enabled again.
    assert!(world.set_collision_filter(2, 4, 0x0fff));
    let body = world.body(2).unwrap();
    assert_eq!(
        (body.collide, body.family, body.mask, body.radius),
        (false, 4, 0x0fff, 0.2)
    );
    assert_eq!(world.model_bounds(2, false).unwrap(), None);
    assert!(world
        .contacts()
        .unwrap()
        .iter()
        .all(|h| h.a != 2 && h.b != 2));
    assert!(world.set_collision_enabled(2, true));
    assert_eq!(world.model_bounds(2, false).unwrap(), bounds);
    assert!(world
        .contacts()
        .unwrap()
        .iter()
        .any(|h| h.a == 2 || h.b == 2));
    // The copy of a disabled body stays disabled.
    assert!(world.set_collision_enabled(2, false));
    assert!(!world.body(2).unwrap().clone().collide);
}

#[test]
fn an_invalid_body_or_a_full_queue_changes_nothing() {
    let mut world = scene(0);
    world.step(DT).unwrap();
    let before = world.checkpoint().unwrap();
    assert!(!world.set_collision_enabled(4, false));
    assert!(!world.set_collision_enabled(usize::MAX, false));
    // An unchanged state queues nothing.
    assert!(world.set_collision_enabled(2, true));
    assert_eq!(world.checkpoint().unwrap(), before);
    for _ in 0..1 << 16 {
        assert!(world.set_collision_filter(2, 0, u16::MAX));
    }
    assert!(!world.set_collision_enabled(2, false));
    assert!(world.body(2).unwrap().collide);
    world.step(DT).unwrap();
    assert!(world.set_collision_enabled(2, false));
}
