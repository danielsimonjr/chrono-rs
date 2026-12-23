//! Check that the rigid solver commits load history atomically with body state.
use chrono_rs::{
    joints::Joint,
    loads::{BodyLoad, Bushing, Modulation},
    math::{Frame, Vec3},
    physics::{Body, Error, System},
};

/// One mass on a damper: Chrono takes the momentum of the damper at the start and at the end velocity, a consistent damper only
/// at the end velocity.
#[test]
fn a_consistent_damper_acts_once() {
    let (mass, c, k, dt) = (2., 300., 5e4, 1e-3);
    for once in [false, true] {
        let mut world = System::default();
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        world.add_body(base);
        let mut body = Body::new(mass, Vec3::X).unwrap();
        body.velocity = Vec3::X * 0.5;
        world.add_body(body);
        let (mut stiffness, mut damping) = ([[0.; 6]; 6], [[0.; 6]; 6]);
        (stiffness[0][0], damping[0][0]) = (k, c);
        let frame = Frame::new(Vec3::X, chrono_rs::math::Quat::IDENTITY);
        let mut mount = Bushing::new(1, 0, frame, stiffness, damping, world.bodies()).unwrap();
        mount.consistent_damping = once;
        world.add_bushing(mount).unwrap();
        let (mut x, mut v) = (0., 0.5);
        for _ in 0..50 {
            let start = if once { 0. } else { c * v };
            v = (mass * v - dt * (k * x + start)) / (mass + dt * c + dt * dt * k);
            x += dt * v;
            world.step(dt).unwrap();
            let body = world.body(1).unwrap();
            assert!((body.velocity.x - v).abs() < 1e-7, "{once}");
            assert!((body.position.x - 1. - x).abs() < 1e-9, "{once}");
        }
    }
}

/// A step sets the velocity of a fixed body to zero. The damper terms must use the same zero as the damper force.
#[test]
fn a_velocity_stored_in_a_fixed_body_moves_nothing() {
    for once in [false, true] {
        let mut world = System::default();
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        (base.fixed, base.velocity) = (true, Vec3::X * 10.);
        world.add_body(base);
        world.add_body(Body::new(1., Vec3::X).unwrap());
        let mut damping = [[0.; 6]; 6];
        damping[0][0] = 100.;
        let frame = Frame::new(Vec3::X, chrono_rs::math::Quat::IDENTITY);
        let mut mount = Bushing::new(1, 0, frame, damping, damping, world.bodies()).unwrap();
        mount.consistent_damping = once;
        world.add_bushing(mount).unwrap();
        world.step(1e-3).unwrap();
        assert_eq!(world.body(1).unwrap().velocity, Vec3::ZERO, "{once}");
    }
}

#[test]
fn failed_projection_does_not_commit_yield_or_consume_pending_force() {
    let mut world = System::default();
    let a = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let b = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.body_mut(b).unwrap().fixed = true;
    let mut stiffness = [[0.; 6]; 6];
    for (i, row) in stiffness.iter_mut().enumerate().take(3) {
        row[i] = 100.;
    }
    let mut mount = Bushing::new(
        a,
        b,
        Frame::IDENTITY,
        stiffness,
        [[0.; 6]; 6],
        world.bodies(),
    )
    .unwrap();
    mount.yield_force = Some(Vec3::new(5., 5., 5.));
    let id = world.add_bushing(mount).unwrap();
    let body = world.body_mut(a).unwrap();
    body.position = Vec3::X * 0.2;
    body.apply_force(Vec3::X);
    world
        .add_load(BodyLoad {
            body: a,
            vector: Vec3::X,
            local: false,
            point: Some(Vec3::ZERO),
            point_local: true,
            reaction: None,
            modulation: Modulation::Ramp {
                intercept: 2.,
                slope: 100.,
            },
            compiled_frame: None,
        })
        .unwrap();
    let before = world.checkpoint().unwrap();
    world.joints.push(Joint::Guide {
        body: a,
        origin: Vec3::ZERO,
        axis: Vec3::ZERO,
    });
    assert_eq!(world.step(0.01), Err(Error::ConstraintFailure));
    world.joints.clear();
    assert_eq!(world.checkpoint().unwrap(), before);
    world.step(0.01).unwrap();
    assert!((world.bushing(id).unwrap().plastic.x - 0.15).abs() < 1e-12);
    assert!((world.body(a).unwrap().velocity.x + 0.02).abs() < 1e-12);
    let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for _ in 0..30 {
        world.step(0.01).unwrap();
        copy.step(0.01).unwrap();
    }
    assert_eq!(world.checkpoint().unwrap(), copy.checkpoint().unwrap());
}
