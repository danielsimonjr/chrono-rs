//! Check that the rigid solver commits load history atomically with body state.
use chrono_rs::{
    joints::Joint,
    loads::{BodyLoad, Bushing, Modulation},
    math::{Frame, Vec3},
    physics::{Body, Error, System},
};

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
