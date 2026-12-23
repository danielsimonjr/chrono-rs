//! Restitution of ChContactNSC::ContIntLoadConstraint_C in the NSC step of `physics::System`. Reference:
//! src/tests/rust/core-nsc-restitution.sh, which writes rust/tests/core-nsc-restitution.csv. A sphere of the default
//! restitution 0.4f drops on, rests on and approaches a fixed floor within the envelope, with the minimum bounce
//! speed of ChSystemNSC::SetMinBounceSpeed at 0.15 m/s and at 0. Columns: scene, step, position, rotation (w, x, y,
//! z), velocity and angular velocity in world axes.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, Material, MeshContactMode, Nsc, System},
};

const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-nsc-restitution.csv");

/// Minimum bounce speed, start height and vertical speed of each scene.
const SCENES: [(f64, f64, f64); 5] = [
    (0.15, 0.6, 0.),
    (0., 0.6, 0.),
    (0.15, 0.5 - 1. / 2048., 0.),
    (0., 0.5 - 1. / 2048., 0.),
    (0.15, 0.505, -2.),
];

fn scene(id: usize) -> System {
    let (bounce, z, vz) = SCENES[id];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::ChronoPsor;
    // The generator replaces the Bullet point by the exact sphere-plane point in double precision.
    world.mesh_contact_mode = MeshContactMode::Auto;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.4,
        bounce_threshold: bounce,
        ..Nsc::default()
    })));
    let surface = Material {
        friction: Some(0.4),
        ..Material::default()
    };
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    floor.material = surface;
    floor.collision_envelope = 0.01;
    assert!(floor.set_safe_margin(0.));
    world.add_body(floor);
    let mut sphere = Body::new(1., Vec3::new(0., 0., z)).unwrap();
    sphere.radius = 0.5;
    sphere.inertia = Vec3::new(0.1, 0.1, 0.1);
    sphere.collision_envelope = 0.01;
    sphere.material = surface;
    sphere.velocity = Vec3::new(0.2, 0., vz);
    world.add_body(sphere);
    world
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

/// Largest error of one scene against its rows.
fn replay(id: usize, rows: &[&Vec<f64>]) -> f64 {
    let mut world = scene(id);
    assert_eq!(rows.len(), 300);
    let mut worst = 0f64;
    for (step, row) in rows.iter().enumerate() {
        world.step(DT).unwrap();
        assert_eq!([row[0], row[1]], [id as f64, step as f64]);
        for (k, (&x, &y)) in state(world.body(1).unwrap())
            .iter()
            .zip(&row[2..])
            .enumerate()
        {
            let error = (x - y).abs();
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "scene {id} step {step} column {k}: {x} vs {y}"
            );
        }
    }
    worst
}

#[test]
fn nsc_restitution_matches_chsystemnsc() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 1500);
    for id in 0..SCENES.len() {
        let scene: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == id as f64).collect();
        let worst = replay(id, &scene);
        println!("scene {id}: largest error {worst:e}");
    }
}

#[test]
fn the_bounce_step_sets_the_rebound_of_the_incoming_speed() {
    // ChContactNSC.cpp:131-137: the bounce step asks the normal speed to be at least -e vn, with vn the normal speed
    // at the start of the step, and the bounce replaces the settle term. Scene 0 bounces at about 1.39 m/s and again
    // at 0.56 m/s, whose rebound 0.22 m/s is still above 0.15 m/s; the third rebound would be below it.
    let e = f64::from(0.4f32);
    let mut world = scene(0);
    let mut bounces = Vec::new();
    for _ in 0..300 {
        let before = world.body(1).unwrap().velocity.z;
        world.step(DT).unwrap();
        let after = world.body(1).unwrap().velocity.z;
        if before < 0. && after > 0. {
            bounces.push((before, after));
        }
    }
    assert_eq!(bounces.len(), 2, "{bounces:?}");
    assert!(bounces[0].0 < -1.);
    for (before, after) in bounces {
        // PSOR stops at its sweep budget with the friction rows of the sliding sphere: 1.2e-10 m/s from the bound
        // in the first bounce, as in the C++ table.
        assert!((after + e * before).abs() < 1e-9, "{before} {after}");
        assert!(after > 0.15);
    }
}

#[test]
fn a_gap_within_the_envelope_bounces_only_when_it_closes_at_the_rebound_speed() {
    // Scene 4: gap 0.005 m closing at about 2 m/s. The rebound e |vn| h is 0.8 mm per step, so the steps with a
    // larger gap settle (the speed may close the gap, -gap / h) and the sphere reaches the floor before it bounces.
    let mut world = scene(4);
    let mut first = None;
    for step in 0..20 {
        let before = world.body(1).unwrap();
        let (gap, speed) = (before.position.z - 0.5, before.velocity.z);
        world.step(DT).unwrap();
        let after = world.body(1).unwrap().velocity.z;
        if after > 0. && first.is_none() {
            first = Some(step);
            let rebound = -f64::from(0.4f32) * speed;
            assert!(gap < rebound * DT, "step {step}: gap {gap}");
        } else if first.is_none() {
            assert!(after < 0.);
        }
    }
    assert!(first.is_some_and(|s| s > 0));
}

#[test]
fn a_negative_or_infinite_bounce_speed_is_rejected() {
    let mut world = scene(0);
    let before = world.nsc();
    for bounce_threshold in [-0.1, f64::NAN, f64::INFINITY] {
        assert!(!world.set_nsc(Some(Nsc {
            bounce_threshold,
            ..Nsc::default()
        })));
        assert_eq!(world.nsc(), before);
    }
}
