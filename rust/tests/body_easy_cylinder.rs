//! Replay of src/tests/rust/body-easy-cylinder.sh: `Body::easy_cylinder` along each `ShapeAxis` (`ChAxis`) against
//! compiled ChBodyEasyCylinder bodies.
use chrono_rs::{
    geometry::ShapeAxis,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

/// Relative to the larger of 1 and the value. Measured: 6.3e-15.
const TOL: f64 = 1e-14;
/// The distance of a contact, which Bullet computes in single precision. Measured: 0.
const CONTACT: f64 = 1e-15;
const RADIUS: f64 = 0.3;
const HEIGHT: f64 = 1.25;
const BALL: f64 = 0.25;

fn pose() -> Frame {
    let about = |axis: Vec3, angle: f64| {
        let (s, c) = (angle / 2.).sin_cos();
        Quat::from_scalar_vector(c, axis * s)
    };
    Frame::new(
        Vec3::new(1., -0.5, 0.25),
        about(Vec3::Y, 0.375) * about(Vec3::X, 0.25),
    )
}

#[test]
fn easy_cylinders_match_chrono() {
    let (mut worst, mut worst_contact, mut samples) = (0_f64, 0_f64, 0);
    let axes = [ShapeAxis::X, ShapeAxis::Y, ShapeAxis::Z];
    for (n, line) in include_str!("body-easy-cylinder.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (a, id) = (n / 4, n % 4);
        assert_eq!((row.len(), row[0], row[1]), (22, a as f64, id as f64));
        let contact = id < 3;
        let mut body =
            Body::easy_cylinder(axes[a], RADIUS, HEIGHT, 1000., contact, pose()).unwrap();
        assert_eq!(body.cylinder.is_some(), contact);
        body.fixed = contact;
        if !contact {
            body.velocity = Vec3::new(0.5, 0.25, -0.125);
            body.angular_velocity = Vec3::new(0.75, -1.25, 0.5);
        }
        let i = body.inertia;
        let mut got = vec![body.mass(), i.x, i.y, i.z];
        let mut world = System::new(Vec3::new(0.25, -0.5, -2.));
        let index = world.add_body(body);
        if contact {
            let extent = if id == a { HEIGHT / 2. } else { RADIUS };
            let at = [Vec3::X, Vec3::Y, Vec3::Z][id] * (extent + BALL - 0.01);
            let mass = 1000. * 4. / 3. * std::f64::consts::PI * BALL.powi(3);
            let mut ball = Body::new(mass, pose().transform_point(at)).unwrap();
            ball.radius = BALL;
            ball.inertia = Vec3::new(1., 1., 1.) * (0.4 * mass * BALL * BALL);
            world.add_body(ball);
        }
        let contacts = world.contacts().unwrap();
        assert_eq!(contacts.len() as f64, row[6]);
        let distance: f64 = contacts.iter().map(|c| c.contact.depth).sum();
        worst_contact = worst_contact.max((distance - row[7]).abs());
        for _ in 0..16 {
            world.step(1. / 1024.).unwrap();
        }
        let f = world.bodies()[index].moving_frame();
        let (p, q, v, w) = (
            f.frame.position,
            f.frame.rotation,
            f.velocity,
            f.angular_velocity,
        );
        got.push(world.time());
        got.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
        let expected = row[2..6].iter().chain(&row[8..]);
        assert_eq!(got.len(), expected.clone().count());
        for (k, (g, r)) in got.iter().zip(expected).enumerate() {
            let error = (g - r).abs() / r.abs().max(1.);
            assert!(error <= TOL, "axis {a}, case {id}, value {k}: {g} for {r}");
            worst = worst.max(error);
        }
        samples += got.len() + 2;
    }
    assert_eq!(samples, 12 * 20);
    println!("{samples} samples, largest error {worst:e}, contact distance {worst_contact:e}");
    assert!(worst_contact <= CONTACT, "{worst_contact:e}");
}

#[test]
fn wrong_cylinders_are_refused() {
    let new = |radius, height, density, pose| {
        Body::easy_cylinder(ShapeAxis::X, radius, height, density, true, pose)
    };
    assert!(new(0.5, 1., 1000., Frame::IDENTITY).is_ok());
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(new(bad, 1., 1000., Frame::IDENTITY).is_err());
        assert!(new(0.5, bad, 1000., Frame::IDENTITY).is_err());
        assert!(new(0.5, 1., bad, Frame::IDENTITY).is_err());
    }
    assert!(new(1e200, 1e200, 1000., Frame::IDENTITY).is_err());
    let lost = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    assert!(new(0.5, 1., 1000., lost).is_err());
    // The axis of the shape in the body.
    let turned = ShapeAxis::Y.rotation().rotate(Vec3::Z);
    assert!((turned + Vec3::Y).norm() < 1e-15);
    assert_eq!(ShapeAxis::X.moments(1., 2.), Vec3::new(1., 2., 2.));
}
