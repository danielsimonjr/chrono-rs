//! Moving ChParticleEmitter and ChParticleEventFlowInRectangle, with jitter off.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    particle::{
        event::Trigger,
        flow::{Flow, Rate},
        random::{Alignment, Position, Velocity},
        shape::{Family, Shape},
        Config, Emitter, SourceMotion,
    },
};

fn config(mass_flow: bool) -> Config {
    Config {
        gravity: Vec3::ZERO,
        frame: Frame::new(Vec3::new(0.25, -0.125, 0.0625), Quat::IDENTITY),
        position: Position::Point,
        velocity: Velocity::Constant(Vec3::new(0.125, -0.25, -2.)),
        angular_velocity: Velocity::Constant(Vec3::new(0.25, 0.375, -0.125)),
        alignment: Alignment::Fixed(Quat::IDENTITY),
        jitter: false,
        flow: if mass_flow {
            Flow::chrono(Rate::Mass(6.), Some(8), Some(2.625))
        } else {
            Flow::chrono(Rate::Count(8.), Some(6), Some(5.))
        }
        .unwrap(),
        trigger: Some(Trigger::Rectangle {
            frame: Frame::IDENTITY,
            width: 4.,
            height: 4.,
        }),
        remove: false,
        families: vec![Family {
            shape: Shape::Box(Vec3::new(1., 1., 1.) / 32.),
            density: 16384.,
            weight: 1.,
            min_scale: 1.,
            max_scale: 1.,
        }],
        owner_velocity: Vec3::ZERO,
        owner_angular_velocity: Vec3::ZERO,
    }
}

#[test]
fn moving_outlet_matches_chrono() {
    let mut lines = include_str!("moving-emitter.csv").lines();
    for case in 0..4 {
        let mut emitter = Emitter::new(config(case % 2 == 1), 1).unwrap();
        for step in 1..=20 {
            let r: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(r[..2], [f64::from(case), f64::from(step)]);
            let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
            emitter
                .step_moving(
                    1. / 16.,
                    SourceMotion {
                        frame: Frame::new(v(2), Quat::new(r[5], r[6], r[7], r[8])),
                        velocity: v(9),
                        angular_velocity: v(12),
                        inherit_speed: case < 2,
                    },
                )
                .unwrap();
            assert_eq!(emitter.time(), f64::from(step) / 16.);
            assert_eq!(f64::from(emitter.flow().count()), r[15]);
            assert_eq!(emitter.flow().mass(), r[16]);
            assert_eq!(f64::from(emitter.events().count), r[17]);
            assert_eq!(emitter.events().mass, 0.5 * r[17]);
            assert_eq!(emitter.bodies().len(), emitter.flow().count() as usize);
            assert_eq!(r.len(), 18 + 13 * emitter.bodies().len());
            for (b, expected) in emitter.bodies().iter().zip(r[18..].as_chunks::<13>().0) {
                let (p, v, q, w) = (b.position, b.velocity, b.orientation, b.angular_velocity);
                assert_eq!(b.mass(), 0.5);
                for (actual, &want) in [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ]
                .into_iter()
                .zip(expected)
                {
                    assert!(
                        (actual - want).abs() < 1e-12,
                        "case {case} step {step}: {actual} vs {want}"
                    );
                }
            }
        }
        assert_eq!(emitter.flow().count(), 6);
        assert_eq!(emitter.events().count, 6);
    }
    assert!(lines.next().is_none());
}

#[test]
fn failed_birth_does_not_consume_random_draws_or_credit() {
    let mut cfg = config(false);
    cfg.alignment = Alignment::Uniform;
    cfg.position = Position::Disk(0.125);
    cfg.jitter = true;
    cfg.flow = Flow::chrono(Rate::Mass(1.), Some(1), None).unwrap();
    let mut emitter = Emitter::new(cfg, 123).unwrap();
    let mut control = emitter.clone();
    let mut source = SourceMotion {
        frame: Frame::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::Z,
        inherit_speed: true,
    };
    source.angular_velocity.z = f64::MAX;
    assert!(emitter.step_moving(2., source).is_none());
    assert_eq!(emitter.time(), 0.);
    assert_eq!(emitter.flow().count(), 0);
    assert_eq!(emitter.flow().mass(), 0.);
    assert!(emitter.bodies().is_empty());
    source.angular_velocity = Vec3::Z;
    for model in [&mut control, &mut emitter] {
        model.step_moving(0.125, source).unwrap();
    }
    let a = &emitter.bodies()[0];
    let b = &control.bodies()[0];
    assert_eq!(a.position, b.position);
    assert_eq!(a.orientation, b.orientation);
    assert_eq!(a.velocity, b.velocity);
    source.frame.rotation = Quat::new(0., 0., 0., 0.);
    assert!(emitter.step_moving(0.125, source).is_none());
    assert_eq!(emitter.time(), 0.125);
}

#[test]
fn inclusive_quota_is_opt_in() {
    for rate in [Rate::Count(0.), Rate::Mass(0.)] {
        let mut legacy = Flow::new(rate, None, None).unwrap();
        let mut chrono = Flow::chrono(rate, None, None).unwrap();
        assert!(!chrono.due());
        legacy.advance(1.).unwrap();
        chrono.advance(1.).unwrap();
        assert!(!legacy.due());
        chrono.record(1.).unwrap();
        chrono.advance(1.).unwrap();
        assert!(!chrono.due());
    }
}

#[test]
fn inherited_point_speed_includes_rotated_random_outlet() {
    let mut cfg = config(false);
    cfg.position = Position::Disk(0.25);
    cfg.frame.rotation = Quat::from_axis_angle(Vec3::X, 0.35);
    let frame = Frame::new(Vec3::new(2., -3., 4.), Quat::from_axis_angle(Vec3::Y, -0.7));
    let owner = SourceMotion {
        frame,
        velocity: Vec3::new(1., 2., 3.),
        angular_velocity: Vec3::new(0.5, -1., 3.),
        inherit_speed: true,
    };
    let dt = 1. / 16.;
    let mut e = Emitter::new(cfg.clone(), 34).unwrap();
    e.step_moving(dt, owner).unwrap();
    let b = &e.bodies()[0];
    let birth = b.position - b.velocity * dt;
    let outlet = frame * cfg.frame;
    let local = outlet.inverse_transform_point(birth);
    assert!(local.z.abs() < 1e-12 && local.norm() <= 0.25);
    let expected = owner.velocity
        + owner.angular_velocity.cross(birth - frame.position)
        + outlet.rotation.rotate(Vec3::new(0.125, -0.25, -2.));
    assert!((b.velocity - expected).norm() < 1e-12);
}
