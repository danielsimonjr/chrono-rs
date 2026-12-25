//! The getters of the ChLinkLock subclasses with a law (ChLinkLockScrew, ChLinkLockLinActuator,
//! ChLinkLockTrajectory, ChLinkLockPointSpline, ChLinkLockPulley, ChLinkLockClearance, ChLinkLockGear) read back
//! through `Joint::link_parameters`: each returns the value its setter stored, and the shaft getters transform the
//! stored body frames to world axes as `GetPosShaft1/2` and `GetDirShaft1/2` do.
use chrono_rs::{
    joints::{GearSpec, Joint, LineSegment, LinkParameters},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::MotorFunction,
};
use std::f64::consts::{FRAC_PI_2, TAU};

const TOL: f64 = 1e-14;

fn close(a: Vec3, b: Vec3) -> bool {
    (a - b).norm() <= TOL
}

/// Body 0 fixed at the origin; body 1 at (1, 0.5, 0) turned a quarter turn about Z.
fn world() -> System {
    world_with_gravity(Vec3::ZERO)
}

fn world_with_gravity(gravity: Vec3) -> System {
    let mut world = System::new(gravity);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let mut body = Body::new(1., Vec3::new(1., 0.5, 0.)).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    world.add_body(body);
    world
}

#[test]
fn link_parameters_read_back_every_lock_joint_with_a_law() {
    let w = world();
    let bodies = w.bodies();
    let p = |j: Option<Joint>| j.unwrap().link_parameters(bodies).unwrap();

    // ChLinkLockScrew: GetThread and GetTransmissionRatio = thread / 2π.
    let screw = p(Joint::screw(
        0,
        1,
        Vec3::new(1., 0.5, 0.),
        Vec3::Z,
        -0.4,
        bodies,
    ));
    assert_eq!(
        screw,
        LinkParameters::Screw {
            thread: -0.4,
            transmission_ratio: -0.4 / TAU
        }
    );

    // ChLinkLockLinActuator: GetActuatorFunction and GetDistanceOffset.
    let law = MotorFunction::Sine {
        amplitude: 0.1,
        frequency_hz: 2.,
        phase: 0.3,
        shift: 0.05,
    };
    let actuator = p(Joint::lin_actuator(
        0,
        1,
        Vec3::ZERO,
        Vec3::new(1., 0.5, 0.),
        law,
        0.8,
        bodies,
    ));
    assert_eq!(actuator, LinkParameters::LinActuator { law, offset: 0.8 });

    // ChLinkLockTrajectory: GetTrajectory and GetTimeLaw, with the modulation flag.
    let line = LineSegment {
        a: Vec3::new(-0.5, 0., 0.),
        b: Vec3::new(0.5, 0.2, 0.),
    };
    let ramp = MotorFunction::Ramp {
        intercept: 0.1,
        slope: 0.5,
    };
    let trajectory = p(Joint::trajectory(
        0,
        1,
        Vec3::ZERO,
        line,
        ramp,
        true,
        bodies,
    ));
    assert_eq!(
        trajectory,
        LinkParameters::Trajectory {
            line,
            law: ramp,
            modulo: true
        }
    );

    // ChLinkLockPointSpline: GetTrajectory and the tolerance.
    let spline = p(Joint::point_spline(
        0,
        1,
        Vec3::new(0.5, 0.5, 0.),
        line,
        1e-7,
        bodies,
    ));
    assert_eq!(
        spline,
        LinkParameters::PointSpline {
            line,
            tolerance: 1e-7
        }
    );

    // ChLinkLockPulley: radii, ratio r1 / r2, shaft points and directions back in world axes.
    let (shaft_a, shaft_b) = (Vec3::new(0., 0., 0.2), Vec3::new(1., 0.5, 0.2));
    let LinkParameters::Pulley {
        radii,
        transmission_ratio,
        positions,
        directions,
    } = p(Joint::pulley(
        0,
        1,
        shaft_a,
        Vec3::Z,
        shaft_b,
        Vec3::Z,
        0.3,
        0.1,
        bodies,
    ))
    else {
        panic!("not a pulley");
    };
    assert_eq!(radii, [0.3, 0.1]);
    assert_eq!(transmission_ratio, 0.3 / 0.1);
    assert!(close(positions[0], shaft_a) && close(positions[1], shaft_b));
    assert!(close(directions[0], Vec3::Z) && close(directions[1], Vec3::Z));

    // ChLinkLockClearance: GetClearance.
    let pin = Frame::new(Vec3::new(1., 0.5, 0.), Quat::IDENTITY);
    let clearance = p(Joint::clearance(0, 1, pin, pin, 0.05, bodies));
    assert_eq!(clearance, LinkParameters::Clearance { clearance: 0.05 });

    // ChLinkLockGear: the options, GetFrameShaft1/2 in the body axes and the shafts in world axes.
    let spec = GearSpec {
        ratio: 2.,
        pressure_angle: 0.35,
        helix_angle: 0.1,
        epicyclic: false,
        enforce_phase: true,
        phase: 0.2,
        automatic_phase: false,
    };
    let frame_b = Frame::new(Vec3::new(1., 0.5, 0.), Quat::IDENTITY);
    let LinkParameters::Gear {
        spec: read,
        frames,
        positions,
        directions,
    } = p(Joint::lock_gear(
        0,
        1,
        Frame::new(Vec3::ZERO, Quat::IDENTITY),
        frame_b,
        spec,
        bodies,
    ))
    else {
        panic!("not a gear");
    };
    assert_eq!(read, spec);
    assert!(close(frames[0].position, Vec3::ZERO));
    // Shaft 2 at the origin of body 1, its Z axis unchanged by the turn about Z.
    assert!(close(frames[1].position, Vec3::ZERO));
    assert!(close(frames[1].rotation.rotate(Vec3::Z), Vec3::Z));
    assert!(close(positions[0], Vec3::ZERO) && close(positions[1], frame_b.position));
    assert!(close(directions[0], Vec3::Z) && close(directions[1], Vec3::Z));
}

#[test]
fn link_parameters_is_none_for_other_joints() {
    let w = world();
    let bodies = w.bodies();
    let hinge = Joint::lock_revolute(1, 0, Frame::new(Vec3::ZERO, Quat::IDENTITY), bodies).unwrap();
    assert!(hinge.link_parameters(bodies).is_none());
    // A body index out of range.
    let screw = Joint::screw(0, 1, Vec3::ZERO, Vec3::Z, 0.4, bodies).unwrap();
    let actuator = Joint::lin_actuator(
        0,
        1,
        Vec3::ZERO,
        Vec3::X,
        MotorFunction::Constant(0.),
        0.1,
        bodies,
    )
    .unwrap();
    assert!(screw.link_parameters(&bodies[..1]).is_some());
    assert!(actuator.link_parameters(&bodies[..1]).is_none());
}

/// One world for each joint kind (ArchiveOut and ArchiveIn of the C++ classes): `System::checkpoint` and
/// `System::from_checkpoint` keep the settings, and the restored world steps as the original, bit for bit.
#[test]
fn checkpoint_and_from_checkpoint_keep_each_lock_joint_with_a_law() {
    let law = MotorFunction::Sine {
        amplitude: 0.1,
        frequency_hz: 2.,
        phase: 0.3,
        shift: 0.05,
    };
    let line = LineSegment {
        a: Vec3::new(-0.5, 0., 0.),
        b: Vec3::new(0.5, 0.2, 0.),
    };
    let pin = Frame::new(Vec3::new(1., 0.5, 0.), Quat::IDENTITY);
    let spec = GearSpec {
        ratio: 2.,
        pressure_angle: 0.35,
        ..GearSpec::default()
    };
    type Make = fn(&[Body], MotorFunction, LineSegment, Frame, GearSpec) -> Option<Joint>;
    let makers: [Make; 7] = [
        |b, _, _, _, _| Joint::screw(0, 1, Vec3::new(1., 0.5, 0.), Vec3::Z, 0.4, b),
        |b, law, _, _, _| {
            Joint::lin_actuator(0, 1, Vec3::ZERO, Vec3::new(1., 0.5, 0.), law, 0.8, b)
        },
        |b, law, line, _, _| Joint::trajectory(0, 1, Vec3::ZERO, line, law, false, b),
        |b, _, line, _, _| Joint::point_spline(0, 1, Vec3::new(0.5, 0.5, 0.), line, 1e-7, b),
        |b, _, _, _, _| {
            Joint::pulley(
                0,
                1,
                Vec3::ZERO,
                Vec3::Z,
                Vec3::new(1., 0.5, 0.),
                Vec3::Z,
                0.3,
                0.1,
                b,
            )
        },
        |b, _, _, pin, _| Joint::clearance(0, 1, pin, pin, 0.05, b),
        |b, _, _, _, spec| {
            Joint::lock_gear(
                0,
                1,
                Frame::new(Vec3::ZERO, Quat::IDENTITY),
                Frame::new(Vec3::new(1., 0.5, 0.), Quat::IDENTITY),
                spec,
                b,
            )
        },
    ];
    for make in makers {
        let mut w = world_with_gravity(Vec3::new(0., -9.81, 0.));
        let joint = make(w.bodies(), law, line, pin, spec).unwrap();
        w.joints.push(joint);
        for _ in 0..5 {
            w.step(1e-3).unwrap();
        }
        let mut restored = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
        assert_eq!(
            restored.joints[0].link_parameters(restored.bodies()),
            w.joints[0].link_parameters(w.bodies())
        );
        for _ in 0..5 {
            w.step(1e-3).unwrap();
            restored.step(1e-3).unwrap();
        }
        let pose = |s: &System| (s.bodies()[1].position, s.bodies()[1].orientation);
        assert_eq!(pose(&restored), pose(&w));
    }
}

#[test]
fn shaft_getters_transform_points_and_axes_off_the_axes_of_turned_bodies() {
    // Body 0 turned about X and body 1 about Y, with shafts off both axes of rotation: a transform with the wrong
    // rotation, its inverse or no offset changes every value.
    let mut world = System::new(Vec3::ZERO);
    for (position, axis, angle) in [
        (Vec3::new(0.2, -0.1, 0.3), Vec3::X, 1.1),
        (Vec3::new(1., 0.5, 0.), Vec3::Y, -0.7),
    ] {
        let mut body = Body::new(1., position).unwrap();
        body.orientation = Quat::from_axis_angle(axis, angle);
        world.add_body(body);
    }
    let bodies = world.bodies();
    let (a, b) = (Vec3::new(0.1, 0.2, -0.4), Vec3::new(1.5, 0.1, 0.6));
    let (za, zb) = (Vec3::new(0.48, 0.6, 0.64), Vec3::new(-0.6, 0.48, 0.64));
    let pulley = Joint::pulley(0, 1, a, za, b, zb, 0.3, 0.1, bodies).unwrap();
    let Some(LinkParameters::Pulley {
        positions,
        directions,
        ..
    }) = pulley.link_parameters(bodies)
    else {
        panic!("not a pulley");
    };
    assert!(close(positions[0], a) && close(positions[1], b));
    assert!(close(directions[0], za) && close(directions[1], zb));

    // The gear moves the shaft origins along the shafts into one plane; these two are in one plane already.
    let tilt = Quat::from_axis_angle(za, 0.4);
    let (fa, fb) = (
        Frame::new(a, tilt),
        Frame::new(a + tilt.rotate(Vec3::new(1.2, 0.5, 0.)), tilt),
    );
    let gear = Joint::lock_gear(0, 1, fa, fb, GearSpec::default(), bodies).unwrap();
    let Some(LinkParameters::Gear {
        frames,
        positions,
        directions,
        ..
    }) = gear.link_parameters(bodies)
    else {
        panic!("not a gear");
    };
    for (i, f) in [fa, fb].into_iter().enumerate() {
        assert!(close(positions[i], f.position));
        assert!(close(directions[i], f.rotation.rotate(Vec3::Z)));
        // GetFrameShaft: the same frame in the axes of the body.
        let body = &bodies[i];
        assert!(close(
            body.position + body.orientation.rotate(frames[i].position),
            f.position
        ));
        assert!(close(
            (body.orientation * frames[i].rotation).rotate(Vec3::X),
            f.rotation.rotate(Vec3::X)
        ));
    }
}
