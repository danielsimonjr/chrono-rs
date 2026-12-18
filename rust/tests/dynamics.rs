use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, System},
};

#[test]
fn inclined_slider() {
    // src/tests/unit_tests/physics/utest_CH_prismatic_spring.cpp
    let mut sys = System::new(Vec3::Z * -10.0);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    let a = sys.add_body(ground);
    let origin = Vec3::Z * -3.;
    let b = sys.add_body(Body::new(1., origin).unwrap());
    let axis = (Vec3::Z - Vec3::X).normalized();
    sys.joints.push(Joint::Guide {
        body: b,
        origin,
        axis,
    });
    sys.add_spring(a, b, 1.5, 50., 2.).unwrap();
    // Independent scalar equation along the guide.
    let (mut x, mut v) = (0., 0.);
    let dt = 0.001;
    for _ in 0..1000 {
        let p = origin + axis * x;
        let projection = p.normalized().dot(axis);
        let force = -50. * (p.norm() - 1.5) - 2. * v * projection;
        v += dt * (force * projection - 10. * axis.z);
        x += v * dt;
        sys.step(dt).unwrap();
        assert!((sys.body(b).unwrap().position - origin - axis * x).norm() < 1e-10);
    }
}

#[test]
fn distance_limits_and_failed_step_rollback() {
    for (mode, speed, expected) in [
        (Mode::Rod, -1., 0.),
        (Mode::MinDistance, -1., 0.),
        (Mode::MaxDistance, -1., -1.),
        (Mode::MaxDistance, 1., 0.),
    ] {
        let mut sys = System::default();
        let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
        anchor.fixed = true;
        let a = sys.add_body(anchor);
        let b = sys.add_body(Body::new(1., Vec3::X).unwrap());
        sys.body_mut(b).unwrap().velocity = Vec3::X * speed;
        sys.joints.push(Joint::Distance {
            a,
            b,
            length: 1.,
            mode,
        });
        sys.step(0.01).unwrap();
        assert_eq!(sys.body(b).unwrap().velocity.x, expected);
        let before = sys.body(b).unwrap().position;
        sys.joints.push(Joint::Distance {
            a,
            b: 42,
            length: 1.,
            mode,
        });
        assert!(sys.step(0.01).is_err());
        assert_eq!(sys.body(b).unwrap().position, before);
        assert_eq!(sys.time(), 0.01);
    }
}
