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

/// A fixed body keeps the velocity it stores, and the damper reads it (ChLoadable::LoadableGetStateBlockVelLevel), as
/// core_inactive_load.rs replays against C++. The matrix terms keep the free body only:
/// `(m + dt c + dt² k) v = m v0 + dt c (v_fixed - v0)`. The consistent damper, which adds `dt R v0` over both bodies,
/// takes the damper at the end velocities only, where the solve holds the fixed body at rest: v stays 0.
#[test]
fn a_velocity_stored_in_a_fixed_body_drives_the_damper() {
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
        let (dt, c) = (1e-3, 100.);
        let expected = if once {
            0.
        } else {
            dt * c * 10. / (1. + dt * c + dt * dt * c)
        };
        let v = world.body(1).unwrap().velocity;
        // The damping matrix is a difference quotient of the force (1000 N) over 1e-8: a few roundings of it,
        // 4 eps 1000 / 1e-8, times dt and 10 m/s give 9e-7 (measured: 1.0e-7 with the consistent damper).
        assert!(
            (v.x - expected).abs() < 1e-6 && v.y == 0. && v.z == 0.,
            "{once}: {v:?}"
        );
        assert_eq!(world.body(0).unwrap().velocity, Vec3::X * 10.);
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
