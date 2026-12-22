//! ChLinkMotionImposed against the C++ link: three position laws and three angle laws, six rows
//! each, with a start error, free and fixed second bodies and the Cardan XYZ and Euler ZXZ
//! sequences. The table holds the six multipliers read through IntStateGatherReactions and the
//! loads that follow from the momentum change.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    rotation::AngleSequence,
    shaft::MotorFunction,
    solver::ChronoPsor,
};

#[path = "common/link_replay.rs"]
mod link_replay;
use link_replay::{DT, G};

struct Scene {
    sequence: AngleSequence,
    position: [MotorFunction; 3],
    angles: [MotorFunction; 3],
    frame: [Frame; 2],
    q: [Quat; 2],
    x: [Vec3; 2],
    fixed_second: bool,
    velocity: [Vec3; 2],
    spin: [Vec3; 2],
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn about(x: f64, y: f64, z: f64, angle: f64) -> Quat {
    Quat::from_axis_angle(v(x, y, z).normalized(), angle)
}

fn ramp(intercept: f64, slope: f64) -> MotorFunction {
    MotorFunction::Ramp { intercept, slope }
}

fn sine(amplitude: f64, frequency_hz: f64, phase: f64, shift: f64) -> MotorFunction {
    MotorFunction::Sine {
        amplitude,
        frequency_hz,
        phase,
        shift,
    }
}

fn frame(position: Vec3, rotation: Quat) -> Frame {
    Frame { position, rotation }
}

fn scenes() -> [Scene; 3] {
    let id = Quat::new(1., 0., 0., 0.);
    let c = MotorFunction::Constant;
    let at = v(0.1, 0.2, 0.3);
    let at2 = v(0.2, -0.1, 0.4);
    [
        Scene {
            sequence: AngleSequence::CardanXyz,
            position: [ramp(0., 0.5), sine(0.1, 1.5, 0., 0.), c(0.05)],
            angles: [ramp(0., 0.4), sine(0.1, 0.8, 0., 0.), c(0.)],
            frame: [frame(at, about(0., 1., 0., 0.3)); 2],
            q: [about(0., 1., 0., 0.3); 2],
            x: [at; 2],
            fixed_second: true,
            velocity: [v(0., 0., 0.1), Vec3::ZERO],
            spin: [v(0.1, 0., 0.2), Vec3::ZERO],
        },
        Scene {
            sequence: AngleSequence::CardanXyz,
            position: [sine(0.2, 1., 0.3, 0.1), ramp(0.05, -0.3), c(-0.02)],
            angles: [
                sine(0.3, 0.7, 0., 0.1),
                ramp(0.1, 0.2),
                sine(0.2, 1.2, 0.4, 0.),
            ],
            frame: [
                frame(Vec3::ZERO, about(1., 0., 0., 0.2)),
                frame(v(0.05, -0.02, 0.), about(0., 0., 1., 0.4)),
            ],
            q: [about(1., 0., 0., 0.2), about(1., 1., 0., 0.5)],
            x: [Vec3::ZERO, v(0.05, -0.02, 0.)],
            fixed_second: false,
            velocity: [v(0., 0.1, 0.), v(0.05, 0., 0.)],
            spin: [v(0.2, 0., 0.1), v(0., 0.1, 0.1)],
        },
        Scene {
            sequence: AngleSequence::EulerZxz,
            position: [ramp(0.02, 0.1), c(0.), sine(0.05, 2., 0., 0.)],
            angles: [ramp(0.3, 0.2), c(0.5), ramp(0., 0.3)],
            frame: [frame(at2, id); 2],
            q: [id; 2],
            x: [at2; 2],
            fixed_second: true,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::ZERO; 2],
        },
    ]
}

fn build(s: &Scene, gravity: f64) -> System {
    let mut world = System::new(Vec3::new(0., 0., gravity));
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 300,
        tolerance: DT * 1e-4,
        ..Default::default()
    }));
    for i in 0..2 {
        let mut body = Body::new([2., 1.][i], s.x[i]).unwrap();
        let inertia = [0.15, 0.08][i];
        body.orientation = s.q[i];
        body.inertia = v(inertia, inertia, inertia);
        body.fixed = i == 1 && s.fixed_second;
        if !body.fixed {
            body.velocity = s.velocity[i];
            body.angular_velocity = s.spin[i];
        }
        world.add_body(body);
    }
    let joint = Joint::motion_imposed(
        0,
        1,
        s.frame[0],
        s.frame[1],
        s.position,
        s.angles,
        s.sequence,
        world.bodies(),
    )
    .unwrap();
    world.joints.push(joint);
    world
}

#[test]
fn replays_the_cpp_motion_and_its_reactions() {
    link_replay::replay(
        &link_replay::Spec {
            name: "joint_motion_imposed",
            csv: include_str!("joint-motion-imposed.csv"),
            steps: 300,
            restart: 150,
            stride: 6,
            multipliers: &[6],
            state_tolerance: 1e-11,
        },
        scenes().iter().map(|s| build(s, G)),
    );
}

/// A ramp in x and a ramp in the third Cardan angle drive body A at 0.5 m/s along X with the
/// second body fixed and no gravity. The core-angles replay fixes the C++ convention that a
/// Cardan XYZ angle c turns the frame by -c about Z, so the body spins at -0.3 rad/s.
#[test]
fn the_body_follows_the_laws() {
    let id = Quat::new(1., 0., 0., 0.);
    let zero = MotorFunction::Constant(0.);
    let s = Scene {
        sequence: AngleSequence::CardanXyz,
        position: [ramp(0., 0.5), zero, zero],
        angles: [zero, zero, ramp(0., 0.3)],
        frame: [frame(Vec3::ZERO, id); 2],
        q: [id; 2],
        x: [Vec3::ZERO; 2],
        fixed_second: true,
        velocity: [Vec3::ZERO; 2],
        spin: [Vec3::ZERO; 2],
    };
    let mut world = build(&s, 0.);
    for _ in 0..40 {
        world.step(DT).unwrap();
    }
    let body = world.body(0).unwrap();
    assert!(
        (body.velocity - v(0.5, 0., 0.)).norm() < 1e-6,
        "{:?}",
        body.velocity
    );
    assert!(
        (body.angular_velocity - v(0., 0., -0.3)).norm() < 1e-6,
        "{:?}",
        body.angular_velocity
    );
    assert!((body.position.x - 0.5 * world.time()).abs() < 1e-3);
}

#[test]
fn rejects_invalid_definitions() {
    let all = scenes();
    let s = &all[0];
    let world = build(s, G);
    let bodies = world.bodies();
    let make = |a, b, f: Frame, law: MotorFunction| {
        Joint::motion_imposed(a, b, f, s.frame[1], [law; 3], s.angles, s.sequence, bodies)
    };
    let (f, ok) = (s.frame[0], ramp(0., 1.));
    assert!(make(0, 1, f, ok).is_some());
    assert!(make(0, 0, f, ok).is_none());
    assert!(make(0, 2, f, ok).is_none());
    assert!(make(0, 1, frame(v(f64::NAN, 0., 0.), f.rotation), ok).is_none());
    assert!(make(0, 1, f, MotorFunction::Constant(f64::NAN)).is_none());
}
