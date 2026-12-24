use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, System},
};

pub fn fixture(model: usize) -> System {
    let mut sys = System::default();
    for i in 0..3 {
        let id = f64::from(i);
        let mut body = Body::new(1.25 + id, Vec3::ZERO).unwrap();
        body.fixed = i == 1;
        body.inertia = Vec3::new(0.75 + id, 1.5 + id, 2.25 + id);
        sys.add_body(body);
    }
    let modes = [Mode::Rod, Mode::MaxDistance, Mode::MinDistance];
    sys.joints.push(Joint::DistanceAt {
        a: 0,
        b: 1,
        local_a: Vec3::new(0.25, -0.125, 0.375),
        local_b: Vec3::new(0.75, 0.25, 0.),
        length: 1.5,
        mode: modes[model],
    });
    sys.joints.push(Joint::DistanceAt {
        a: 0,
        b: 2,
        local_a: Vec3::new(-0.5, 0.25, 0.125),
        local_b: Vec3::new(0.125, 0.5, 0.25),
        length: 2.125,
        mode: modes[(3 - model) % 3],
    });
    sys.joints.push(Joint::Distance {
        a: 2,
        b: 1,
        length: 2.25,
        mode: Mode::Rod,
    });
    sys
}

pub fn near(got: &[f64], expected: &[f64], tol: f64) -> f64 {
    assert_eq!(got.len(), expected.len());
    let mut peak = 0f64;
    for (a, b) in got.iter().zip(expected) {
        peak = peak.max((a - b).abs());
        assert!((a - b).abs() < tol, "{a} vs {b}");
    }
    peak
}
