//! Joint projection of a rigid world and a one-dimensional shaft train.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::{
        checkpoint::{save_train, Train},
        Link, MotorMode, Shaft,
    },
};
use std::f64::consts::FRAC_PI_2;

const DT: f64 = 0.125;
fn shaft(inertia: f64) -> Shaft {
    Shaft {
        inertia,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}

#[test]
fn shaft_motor_accelerates_a_hinged_rotor_through_a_reversing_gear() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    let mut rotor = Body::new(2., Vec3::ZERO).unwrap();
    rotor.orientation = Quat::from_axis_angle(Vec3::Y, -FRAC_PI_2);
    rotor.inertia = Vec3::new(3., 4., 5.);
    world.add_body(rotor);
    let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, world.bodies()).unwrap();
    world.joints.push(hinge);

    let mut train = Train {
        shafts: vec![shaft(1.), shaft(2.), shaft(1.)],
        ..Train::default()
    };
    train.shafts[2].fixed = true;
    let motor = Link::motor(0, 2, MotorMode::Speed, 1., None, &train.shafts).unwrap();
    train.links = vec![
        motor,
        Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.,
        },
    ];
    let mut coupling = Couplings::default();
    let id = coupling
        .add(
            Coupling::Rotation {
                shaft: 1,
                body: 1,
                axis: Vec3::X,
            },
            &world,
            &train,
        )
        .unwrap();
    // A transverse torque tests the hinge independently of the local X
    // rotation, which coincides with world Z.
    world.body_mut(1).unwrap().apply_torque(4. * Vec3::X);
    coupling.step(&mut world, &mut train, DT).unwrap();
    close(world.time(), DT);
    close(train.shafts[0].speed, 1.);
    close(train.shafts[1].speed, -2.);
    near(world.body(1).unwrap().angular_velocity, -2. * Vec3::Z);
    // Effective input inertia = 1 + 2²*(2+3) = 21. The rotor requires
    // -48 Nm, so its reaction on the output shaft is +48 Nm.
    close(train.reactions[0], 168.);
    close(train.reactions[1], 80.);
    close(coupling.reactions[id], 48.);
    coupling.step(&mut world, &mut train, DT).unwrap();
    close(train.reactions[0], 0.);
    close(coupling.reactions[id], 0.);
    close(train.shafts[1].angle, -4. * DT);
}

#[test]
fn local_translation_at_an_offset_exchanges_linear_and_angular_impulses() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut body = Body::new(2., Vec3::new(3., -2., 1.)).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    body.inertia = Vec3::new(2., 3., 4.);
    world.add_body(body);
    let mut train = Train {
        shafts: vec![shaft(1.)],
        ..Train::default()
    };
    train.shafts[0].speed = 7.;
    let mut coupling = Couplings::default();
    let id = coupling
        .add(
            Coupling::Translation {
                shaft: 0,
                body: 0,
                axis: Vec3::X,
                point: Vec3::Y,
            },
            &world,
            &train,
        )
        .unwrap();
    coupling.step(&mut world, &mut train, DT).unwrap();
    // World direction +Y and arm -X. The total inverse mass
    // 1 + 1/2 + 1/4 converts the relative speed 7 into impulse 4.
    let b = world.body(0).unwrap();
    near(b.velocity, 2. * Vec3::Y);
    near(b.angular_velocity, -Vec3::Z);
    close(train.shafts[0].speed, 3.);
    close(train.shafts[0].angle, 3. * DT);
    close(coupling.reactions[id], -4. / DT);
}

#[test]
fn nsc_restitution_transmits_the_impact_to_the_attached_shaft() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 0.,
        restitution: 0.5,
        ..Nsc::default()
    })));
    let mut stop = Body::new(1., Vec3::ZERO).unwrap();
    stop.fixed = true;
    stop.radius = 1.;
    world.add_body(stop);
    let mut ball = Body::new(2., 1.9 * Vec3::X).unwrap();
    ball.radius = 1.;
    ball.velocity = -Vec3::X;
    world.add_body(ball);
    let mut train = Train {
        shafts: vec![shaft(1.)],
        ..Train::default()
    };
    train.shafts[0].speed = -1.;
    let mut coupling = Couplings::default();
    let id = coupling
        .add(
            Coupling::Translation {
                shaft: 0,
                body: 1,
                axis: Vec3::X,
                point: Vec3::ZERO,
            },
            &world,
            &train,
        )
        .unwrap();
    coupling.step(&mut world, &mut train, DT).unwrap();
    near(world.body(1).unwrap().velocity, 0.5 * Vec3::X);
    close(train.shafts[0].speed, 0.5);
    close(coupling.reactions[id], 1.5 / DT);
    // The stop changes momentum of the ball and the attached shaft.
    // Its contact row follows the shaft coupling row in the mixed solve.
    let force = 3. * (1.5 / DT) * Vec3::X;
    near(world.contact_load(0).unwrap().force, -force);
    near(world.contact_load(1).unwrap().force, force);
    near(world.contact_load(1).unwrap().torque, Vec3::ZERO);
}

#[test]
fn failed_commit_preserves_both_models_prior_reactions_and_pending_loads() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.add_body(Body::new(2., Vec3::ZERO).unwrap());
    let mut train = Train {
        shafts: vec![shaft(1.)],
        ..Train::default()
    };
    train.shafts[0].torque = 8.;
    let mut coupling = Couplings::default();
    coupling
        .add(
            Coupling::Rotation {
                shaft: 0,
                body: 0,
                axis: Vec3::Z,
            },
            &world,
            &train,
        )
        .unwrap();
    coupling.step(&mut world, &mut train, DT).unwrap();
    close(coupling.reactions[0], -4.);
    world.body_mut(0).unwrap().apply_torque(4. * Vec3::Z);
    train.shafts.push(Shaft {
        angle: f64::MAX,
        speed: f64::MAX,
        ..shaft(1.)
    });
    let before_world = world.checkpoint().unwrap();
    let before_train = save_train(&train).unwrap();
    let reactions = coupling.reactions.clone();
    assert!(coupling.step(&mut world, &mut train, DT).is_err());
    assert_eq!(world.checkpoint().unwrap(), before_world);
    assert_eq!(save_train(&train).unwrap(), before_train);
    assert_eq!(coupling.reactions, reactions);
    train.shafts.pop();
    coupling.step(&mut world, &mut train, DT).unwrap();
    close(world.time(), 2. * DT);
    close(train.shafts[0].speed, 1.25);
    near(world.body(0).unwrap().angular_velocity, 1.25 * Vec3::Z);
    close(coupling.reactions[0], -2.);
}

#[test]
fn offset_hinge_adds_parallel_axis_inertia_and_replays_a_joint_checkpoint() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    world.add_body(fixed);
    world.add_body(Body::new(2., Vec3::X).unwrap());
    let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, world.bodies()).unwrap();
    world.joints.push(hinge);
    let mut train = Train {
        shafts: vec![shaft(1.)],
        ..Train::default()
    };
    train.shafts[0].torque = 16.;
    let mut coupling = Couplings::default();
    coupling
        .add(
            Coupling::Rotation {
                shaft: 0,
                body: 1,
                axis: Vec3::Z,
            },
            &world,
            &train,
        )
        .unwrap();
    // Effective inertia about the pivot is 1 (shaft) + 1 (body) + 2*1².
    coupling.step(&mut world, &mut train, DT).unwrap();
    close(train.shafts[0].speed, 0.5);
    near(world.body(1).unwrap().velocity, 0.5 * Vec3::Y);
    near(world.body(1).unwrap().angular_velocity, 0.5 * Vec3::Z);
    close(coupling.reactions[0], -12.);
    let bytes = coupling.checkpoint(&world, &train).unwrap();
    let (mut replay, mut restored, mut shafts) = Couplings::restore(&bytes).unwrap();
    for _ in 0..3 {
        coupling.step(&mut world, &mut train, DT).unwrap();
        replay.step(&mut restored, &mut shafts, DT).unwrap();
        close(train.shafts[0].speed, shafts.shafts[0].speed);
        near(
            world.body(1).unwrap().position,
            restored.body(1).unwrap().position,
        );
        close(coupling.reactions[0], replay.reactions[0]);
    }
}

#[test]
fn coupled_steps_call_the_callbacks_of_the_system() {
    use chrono_rs::{geometry::Contact, physics::Hit};
    use std::sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    };
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    // It moves into the base, and only the callback knows.
    let mut mover = Body::new(1., Vec3::Z).unwrap();
    mover.velocity = -Vec3::Z;
    world.add_body(mover);
    let offset = Arc::new(AtomicUsize::new(0));
    let bad = offset.clone();
    let hits = move |_: &System| {
        let point = if bad.load(Ordering::Relaxed) == 0 {
            Vec3::ZERO
        } else {
            Vec3::new(f64::NAN, 0., 0.)
        };
        let contact = Contact {
            point_a: point,
            point_b: point,
            normal: Vec3::Z,
            depth: 0.,
            effective_radius: 0.1,
        };
        vec![Hit {
            a: 0,
            b: 1,
            contact,
        }]
    };
    world
        .register_custom_collision_callback(Arc::new(hits))
        .unwrap();
    let ends = Arc::new(AtomicUsize::new(0));
    let count = ends.clone();
    world.set_end_of_step_callback(Some(Arc::new(move |_: &mut System| {
        count.fetch_add(1, Ordering::Relaxed);
    })));
    let mut train = Train {
        shafts: vec![shaft(1.)],
        ..Train::default()
    };
    let mut couplings = Couplings::default();
    let link = Coupling::Rotation {
        shaft: 0,
        body: 1,
        axis: Vec3::X,
    };
    couplings.add(link, &world, &train).unwrap();
    couplings.step(&mut world, &mut train, DT).unwrap();
    assert_eq!(world.contact_reports().len(), 1);
    // The default coefficient of restitution of a body is 0.4.
    near(world.bodies()[1].velocity, 0.4 * Vec3::Z);
    assert_eq!(ends.load(Ordering::Relaxed), 1);
    // A step that a callback makes impossible leaves everything as it was.
    offset.store(1, Ordering::Relaxed);
    let time = world.time();
    assert!(couplings.step(&mut world, &mut train, DT).is_err());
    assert_eq!((world.time(), ends.load(Ordering::Relaxed)), (time, 1));
}
