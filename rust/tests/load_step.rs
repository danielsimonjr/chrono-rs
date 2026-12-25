//! Custom loads in the rigid step (System::add_custom_load), replayed against a ChLoadContainer of a ChSystemNSC with
//! EULER_IMPLICIT_LINEARIZED and ChSolverSparseLU (scenes and row layout: src/tests/rust/load-step.sh): the added mass,
//! gyroscopic damping and inertial stiffness of ChLoadBodyInertia, and stiff ChLoadCustom / ChLoadCustomMultiple loads
//! with finite-difference Jacobians, in the system matrix of each step.
use chrono_rs::{
    loads::{
        BodyInertiaLoad, BodyLoadable, CenterSpringLoad, LoadCustom, LoadModel, PairSpringLoad,
    },
    math::{Quat, Vec3},
    physics::{Body, System},
    quaternion_rate::QuaternionRate,
};

const TABLE: &str = include_str!("load-step.csv");
const DT: f64 = 0.01;
/// One step from the compiled state of the row before, relative above 1. The inertia load alone (variant 1, analytic
/// Jacobians) matches to 9.2e-14. The springs of variants 0 and 2 take forward differences of 1e-8 with the
/// compiled Q left at the last one; the angular velocity of body 1 then differs by up to 1e-9 rad/s (2.5e-12 m in a
/// position), and the accelerations, velocity differences over 0.01 s, by up to 1.03e-7 (body 1, step 17).
const TOLERANCE: [f64; 3] = [2.5e-7, 2.5e-13, 2.5e-7];

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Set a body to the 19 values of a row: position, quaternion, velocity, angular velocity, acceleration and angular
/// acceleration (world axes).
fn set_state(body: &mut Body, s: &[f64]) {
    body.position = v3(s);
    body.orientation = Quat::new(s[3], s[4], s[5], s[6]);
    body.velocity = v3(&s[7..]);
    body.angular_velocity = v3(&s[10..]);
    body.acceleration = v3(&s[13..]);
    body.angular_acceleration = v3(&s[16..]);
}

fn state(body: &Body) -> Vec<f64> {
    let (p, q, v, w, a, al) = (
        body.position,
        body.orientation,
        body.velocity,
        body.angular_velocity,
        body.acceleration,
        body.angular_acceleration,
    );
    vec![
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, al.x, al.y,
        al.z,
    ]
}

fn custom(world: &System, ids: &[usize], model: Box<dyn LoadModel>, quirks: bool) -> LoadCustom {
    let loadables = ids
        .iter()
        .enumerate()
        .map(|(k, &id)| BodyLoadable::from_body(&world.bodies()[id], 6 * k).unwrap())
        .collect();
    let mut load = LoadCustom::new(loadables, model).unwrap();
    // The compiled ChLoadCustom::ComputeJacobian leaves Q at its last forward difference.
    load.set_compiled_quirks(quirks);
    load
}

fn scene(variant: usize, start: &[f64]) -> System {
    let mut world = System::new(Vec3::Z * -9.81);
    let mut b0 = Body::new(2., Vec3::ZERO).unwrap();
    b0.inertia = Vec3::new(0.1, 0.2, 0.3);
    set_state(&mut b0, &start[3..22]);
    let mut b1 = Body::new(1.5, Vec3::ZERO).unwrap();
    b1.inertia = Vec3::new(0.05, 0.06, 0.07);
    set_state(&mut b1, &start[22..41]);
    let mut b2 = Body::new(1., Vec3::X).unwrap();
    b2.fixed = true;
    world.add_body(b0);
    world.add_body(b1);
    world.add_body(b2);
    if variant != 2 {
        let inertia = BodyInertiaLoad::new(
            Vec3::new(0.05, -0.1, 0.2),
            0.7,
            Vec3::new(0.02, 0.03, 0.04),
            Vec3::new(0.002, -0.001, 0.003),
        )
        .unwrap();
        let load = custom(&world, &[0], Box::new(inertia), false);
        assert_eq!(world.add_custom_load(&[0], load), Some(0));
    }
    if variant == 0 {
        let fixed =
            BodyInertiaLoad::new(Vec3::X * 0.1, 3., Vec3::new(1., 1., 1.), Vec3::ZERO).unwrap();
        let load = custom(&world, &[2], Box::new(fixed), false);
        world.add_custom_load(&[2], load).unwrap();
    }
    if variant != 1 {
        let spring = CenterSpringLoad {
            rest: Vec3::new(0.3, -0.1, 0.05),
            stiffness: 40.,
            cubic: 900.,
            damping: 3.,
            rotational_stiffness: 5.,
            rotational_damping: 0.2,
        };
        let load = custom(&world, &[1], Box::new(spring), true);
        world.add_custom_load(&[1], load).unwrap();
        let pair = PairSpringLoad {
            rest: Vec3::new(0.2, 0., 0.),
            stiffness: 25.,
            damping: 1.5,
        };
        let load = custom(&world, &[0, 1], Box::new(pair), true);
        world.add_custom_load(&[0, 1], load).unwrap();
    }
    world
}

/// The largest error of each variant, relative above 1, over the steps that restart from the row before.
fn replay(variant: usize) -> f64 {
    let rows: Vec<_> = rows()
        .into_iter()
        .filter(|r| r[0] == variant as f64)
        .collect();
    assert_eq!(rows.len(), 41);
    let mut world = scene(variant, &rows[0]);
    let mut worst: f64 = 0.;
    for (n, pair) in rows.windows(2).enumerate() {
        let (before, after) = (&pair[0], &pair[1]);
        // The compiled step updates the loads (and the inertial stiffness K, which reads the body accelerations) in
        // StateScatter, before StateScatterAcceleration (ChTimestepperImplicit.cpp:593-594): K holds the accelerations
        // of the step before the last one. The port reads the accelerations that the body holds, so each step gets
        // those of the row before the row it starts from (zero at the first two steps).
        let lagged = &rows[n.saturating_sub(1)];
        for k in 0..2 {
            let body = world.body_mut(k).unwrap();
            set_state(body, &before[3 + 19 * k..22 + 19 * k]);
            body.acceleration = v3(&lagged[16 + 19 * k..]);
            // ChFrameMoving keeps the second derivative of the quaternion, which the step leaves from the lagged row;
            // GetAngAccLocal reads it with the new quaternion: 2 (q* q'') (ChFrameMoving.h:199-201).
            let at = &lagged[3 + 19 * k..];
            let rotation = Quat::new(at[3], at[4], at[5], at[6]);
            // Before the first step the compiled body holds a zero second derivative (SetAngVelParent sets only the
            // first one).
            let qddot = if n < 2 {
                Quat::new(0., 0., 0., 0.)
            } else {
                QuaternionRate::from_parent(rotation, v3(&at[10..]), v3(&at[16..]))
                    .unwrap()
                    .dt2()
            };
            let local = (body.orientation.conjugate() * qddot).vector() * 2.;
            body.angular_acceleration = body.orientation.rotate(local);
        }
        world.step(DT).unwrap();
        assert!((world.time() - after[2]).abs() < 1e-15);
        for k in 0..2 {
            let got = state(&world.bodies()[k]);
            for (i, (g, w)) in got.iter().zip(&after[3 + 19 * k..22 + 19 * k]).enumerate() {
                let error = (g - w).abs() / w.abs().max(1.);
                assert!(
                    error <= TOLERANCE[variant],
                    "variant {variant} step {} body {k} [{i}]: {g} vs {w}",
                    after[1]
                );
                worst = worst.max(error);
            }
        }
    }
    worst
}

#[test]
fn custom_loads_step_as_the_compiled_load_container() {
    for variant in 0..3 {
        let worst = replay(variant);
        eprintln!("variant {variant}: largest error {worst:e}");
    }
}

/// Without the custom loads the motion departs from the compiled one: the replay measures the loads.
#[test]
fn the_replay_fails_without_the_loads() {
    let rows = rows();
    let mut world = scene(1, &rows[41]);
    let mut bare = System::new(Vec3::Z * -9.81);
    for b in world.bodies() {
        bare.add_body(b.clone());
    }
    world.step(DT).unwrap();
    bare.step(DT).unwrap();
    let gap = (world.bodies()[0].velocity - bare.bodies()[0].velocity).norm();
    assert!(gap > 1e-3, "{gap}");
    let reference = v3(&rows[42][10..]);
    assert!((world.bodies()[0].velocity - reference).norm() < 1e-9);
}

#[test]
fn custom_loads_are_refused_with_the_system_unchanged() {
    let rows = rows();
    let mut world = scene(1, &rows[41]);
    let inertia = BodyInertiaLoad::new(Vec3::ZERO, 1., Vec3::ZERO, Vec3::ZERO).unwrap();
    let one = custom(&world, &[0], Box::new(inertia), false);
    let pair = PairSpringLoad {
        rest: Vec3::ZERO,
        stiffness: 1.,
        damping: 0.,
    };
    let two = custom(&world, &[0, 1], Box::new(pair), false);
    assert_eq!(
        world.add_custom_load(&[0, 1], one.clone()),
        None,
        "count of loadables"
    );
    assert_eq!(
        world.add_custom_load(&[7], one.clone()),
        None,
        "unknown body"
    );
    assert_eq!(world.add_custom_load(&[], one.clone()), None);
    assert_eq!(
        world.add_custom_load(&[1, 1], two.clone()),
        None,
        "the same body twice"
    );
    assert_eq!(world.add_custom_load(&[0, 1, 2], two), None);
    assert!(world.custom_load(1).is_none());
    assert_eq!(world.custom_load_bodies(0), Some(&[0usize][..]));
    // The stored load updates at the body state: Q of the inertia load is the centrifugal force and gyroscopic torque.
    let load = world.custom_load(0).unwrap();
    assert!(load.jacobians().is_some() && load.q().iter().any(|q| *q != 0.));
    // A system with a custom load has no checkpoint: its model is code.
    assert!(world.checkpoint().is_none());
    // A body that a custom load uses stays in the system, as for the other loads.
    assert!(!world.remove_body(0));
    assert!(world.body(0).is_some());
}
