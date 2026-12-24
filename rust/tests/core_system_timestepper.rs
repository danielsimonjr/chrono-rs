//! ChSystem::SetTimestepperType on the rigid world, replayed against `core-system-timestepper.csv`
//! (src/tests/rust/core-system-timestepper.sh): a free spinning body, a rod pendulum and a spring, 20 steps of 0.01 s
//! for each type that the world connects.
use chrono_rs::{
    joints::{Joint, Mode},
    math::{Quat, Vec3},
    physics::{Body, Error, System},
    timestepper::Type,
    tsda::{ForceLaw, Response},
};

/// Absolute tolerance. The explicit stages are closed-form arithmetic on the same state; the rod scene solves a
/// 7x7 saddle system by sparse LU where C++ uses sparse QR, which costs a few units in the last place per step.
const TOLERANCE: f64 = 1e-11;

fn scene(kind: usize, timestepper: Type) -> System {
    let mut sys = System::new(Vec3::new(0., -9.81, 0.));
    sys.set_timestepper_type(timestepper).unwrap();
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    sys.add_body(ground);
    let (mass, inertia, position) = match kind {
        0 => (2., Vec3::new(0.4, 0.7, 1.1), Vec3::new(1., 0.5, 0.)),
        1 => (1.5, Vec3::new(0.2, 0.3, 0.4), Vec3::new(1., 0.5, 0.)),
        _ => (1.5, Vec3::new(0.2, 0.3, 0.4), Vec3::new(0., -1., 0.)),
    };
    let mut body = Body::new(mass, position).unwrap();
    body.inertia = inertia;
    body.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.3);
    body.velocity = if kind == 0 {
        Vec3::new(1., 0.5, 0.)
    } else {
        Vec3::new(0., 0., 0.5)
    };
    body.angular_velocity = Vec3::new(1.5, -2., 3.);
    let anchor = position + body.orientation.rotate(Vec3::new(-0.2, 0.1, 0.));
    sys.add_body(body);
    match kind {
        1 => sys.joints.push(Joint::DistanceAt {
            a: 0,
            b: 1,
            local_a: Vec3::ZERO,
            local_b: Vec3::new(-0.2, 0.1, 0.),
            length: anchor.norm(),
            mode: Mode::Rod,
        }),
        2 => {
            let law = ForceLaw {
                rest_length: 0.8,
                spring: Response::Linear(50.),
                damper: Response::Linear(0.5),
                stops: None,
                preload: 0.,
                stop_curves: None,
            };
            sys.add_tsda(0, 1, Vec3::ZERO, Vec3::new(0.1, 0., 0.05), law)
                .unwrap();
        }
        _ => {}
    }
    sys
}

fn row(body: &Body, time: f64) -> [f64; 20] {
    let (p, q, v, w, a, b) = (
        body.position,
        body.orientation,
        body.velocity,
        body.angular_velocity,
        body.acceleration,
        body.angular_acceleration,
    );
    [
        time, p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, b.x,
        b.y, b.z,
    ]
}

#[test]
fn types_replay_compiled_system() {
    let rows: Vec<Vec<f64>> = include_str!("core-system-timestepper.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 280);
    let mut peak = 0f64;
    let mut current: Option<(usize, usize, System)> = None;
    for row_values in &rows {
        let (kind, id, step) = (
            row_values[0] as usize,
            row_values[1] as usize,
            row_values[2] as usize,
        );
        if current
            .as_ref()
            .is_none_or(|(k, i, _)| (*k, *i) != (kind, id))
        {
            assert_eq!(step, 1);
            current = Some((kind, id, scene(kind, Type::from_id(id).unwrap())));
        }
        let sys = &mut current.as_mut().unwrap().2;
        sys.step(0.01).unwrap();
        let got = row(&sys.bodies()[1], sys.time());
        for (column, (g, e)) in got.iter().zip(&row_values[3..]).enumerate() {
            let error = (g - e).abs();
            peak = peak.max(error);
            assert!(
                error <= TOLERANCE,
                "scene {kind} type {id} step {step} column {column}: {g} vs {e}"
            );
        }
    }
    println!("largest error {peak:e}");
}

#[test]
fn setter_follows_the_compiled_switch() {
    let mut sys = scene(0, Type::Heun);
    assert_eq!(sys.timestepper_type(), Type::Heun);
    // CUSTOM keeps the current type; the explicit first-order and semi-implicit types throw in C++.
    sys.set_timestepper_type(Type::Custom).unwrap();
    assert_eq!(sys.timestepper_type(), Type::Heun);
    for refused in [Type::EulerExplicitI, Type::EulerSemiImplicit] {
        assert_eq!(sys.set_timestepper_type(refused), Err(Error::InvalidStep));
        assert_eq!(sys.timestepper_type(), Type::Heun);
    }
    assert_eq!(
        System::default().timestepper_type(),
        Type::EulerImplicitLinearized
    );
    for kind in Type::ALL {
        assert_eq!(Type::from_id(kind.id()), Some(kind));
    }
    assert_eq!(Type::from_id(14), None);
    assert_eq!(Type::Hht.name(), "HHT");
}

#[test]
fn unsupported_content_and_types_leave_the_state() {
    // An explicit type serves no contact pair: two spheres are refused with the state unchanged.
    let mut sys = scene(0, Type::RungeKutta);
    let mut ball = Body::new(1., Vec3::new(1., 0.5, 0.)).unwrap();
    ball.radius = 0.5;
    sys.add_body(ball);
    sys.body_mut(1).unwrap().radius = 0.5;
    let before = sys.clone().checkpoint().unwrap();
    assert_eq!(sys.step(0.01), Err(Error::ConstraintFailure));
    assert_eq!(sys.checkpoint().unwrap(), before);
    // The implicit types serve the same content as the explicit ones and refuse contacts alike
    // (core_system_implicit.rs replays them).
    for kind in [
        Type::EulerImplicit,
        Type::EulerImplicitProjected,
        Type::Trapezoidal,
        Type::TrapezoidalLinearized,
        Type::Newmark,
        Type::Hht,
    ] {
        let mut sys = scene(0, kind);
        let mut ball = Body::new(1., Vec3::new(1., 0.5, 0.)).unwrap();
        ball.radius = 0.5;
        sys.add_body(ball);
        sys.body_mut(1).unwrap().radius = 0.5;
        let before = sys.checkpoint().unwrap();
        assert_eq!(sys.step(0.01), Err(Error::ConstraintFailure));
        assert_eq!(sys.checkpoint().unwrap(), before);
    }
}

#[test]
fn linearized_entry_points_refuse_another_type() {
    // step_filtered (and the coupled steps of other modules) are EULER_IMPLICIT_LINEARIZED steps.
    let mut sys = scene(0, Type::Heun);
    let before = sys.checkpoint().unwrap();
    assert_eq!(
        sys.step_filtered(0.01, |_, _| true, |_| true),
        Err(Error::InvalidEnvironment)
    );
    assert_eq!(sys.checkpoint().unwrap(), before);
    sys.set_timestepper_type(Type::EulerImplicitLinearized)
        .unwrap();
    sys.step_filtered(0.01, |_, _| true, |_| true).unwrap();
}

#[test]
fn checkpoint_keeps_the_type() {
    let sys = scene(2, Type::Leapfrog);
    let bytes = sys.checkpoint().unwrap();
    assert_eq!(
        System::from_checkpoint(&bytes).unwrap().timestepper_type(),
        Type::Leapfrog
    );
    // The default is stored by omission: an explicit TT01 section with the default value is not canonical.
    let plain = scene(2, Type::EulerImplicitLinearized)
        .checkpoint()
        .unwrap();
    assert!(plain.windows(4).all(|w| w != b"TT01"));
    assert!(bytes.windows(4).any(|w| w == b"TT01"));
}
