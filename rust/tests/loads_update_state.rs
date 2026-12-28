//! Historical load update order at C++ revision 47d2a9b0d1.
//! `Bushing::compiled_quirks`: `ChLoadBase::Update` (ChLoad.cpp:45-51) ends with the last forward difference of
//! `ChLoadCustomMultiple::ComputeJacobian` (ChLoad.cpp:449-457), a `ComputeQ` at the angular velocity of B about its own z
//! axis plus 1e-8 rad/s, and the step applies that `Q`. Analytic checks: the wrench with the option equals the wrench
//! without it at that moved state, the Jacobians are those of the state (R but for rounding), and a damper about z between a fixed body and a
//! body at rest turns the body in one step by `-dt c 1e-8 / (I + dt c)` (linearized implicit Euler with `R = c`), where
//! the documented default leaves it at rest.
use chrono_rs::{
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

const DELTA: f64 = 1e-8;

fn damper_about_z(c: f64, bodies: &[Body]) -> Bushing {
    let mut damping = [[0.; 6]; 6];
    damping[5][5] = c;
    Bushing::new(
        0,
        1,
        Frame::new(bodies[1].position, Quat::IDENTITY),
        [[0.; 6]; 6],
        damping,
        bodies,
    )
    .unwrap()
}

/// Two moving, turned bodies on a generic bushing with coupled matrices.
fn moving_pair() -> (Vec<Body>, Bushing) {
    let mut a = Body::new(2., Vec3::new(0.1, -0.2, 0.3)).unwrap();
    a.orientation = Quat::from_axis_angle(Vec3::new(1., 2., -1.).normalized(), 0.4);
    a.velocity = Vec3::new(0.3, -0.1, 0.2);
    a.angular_velocity = Vec3::new(-0.5, 0.2, 0.7);
    let mut b = Body::new(1.5, Vec3::new(0.4, 0.1, 0.2)).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::new(-1., 0.5, 2.).normalized(), 0.9);
    b.velocity = Vec3::new(-0.2, 0.4, 0.1);
    b.angular_velocity = Vec3::new(0.3, -0.6, 0.4);
    let bodies = vec![a, b];
    let (mut k, mut c) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..6 {
        for j in 0..6 {
            k[i][j] = if i == j {
                1e4 * (1. + i as f64)
            } else {
                30. * (i + 2 * j) as f64
            };
            c[i][j] = if i == j {
                50. + 7. * i as f64
            } else {
                0.5 * (2 * i + j) as f64
            };
        }
    }
    let frame = Frame::new(
        Vec3::new(0.25, 0., 0.25),
        Quat::from_axis_angle(Vec3::Y, 0.3),
    );
    let mount = Bushing::new(0, 1, frame, k, c, &bodies).unwrap();
    (bodies, mount)
}

#[test]
fn the_wrench_is_that_of_the_last_jacobian_evaluation() {
    let (bodies, plain) = moving_pair();
    let quirks = Bushing {
        compiled_quirks: true,
        ..plain.clone()
    };
    let mut moved = bodies.clone();
    let axis = moved[1].orientation.rotate(Vec3::Z);
    moved[1].angular_velocity += axis * DELTA;
    let (at_update, at_moved) = (
        quirks.response(&bodies).unwrap(),
        plain.response(&moved).unwrap(),
    );
    assert_eq!(at_update, at_moved);
    let at_state = plain.response(&bodies).unwrap();
    assert_ne!(at_update.wrench, at_state.wrench);
    // The Jacobians differentiate about the state either way: the same Q and K. The compiled R loop adds and subtracts
    // 1e-8 on each velocity (ChLoad.cpp:449-457), so R differs by a rounding of the force over 1e-8 at most.
    let (a, b) = (
        quirks.jacobians(&bodies).unwrap(),
        plain.jacobians(&bodies).unwrap(),
    );
    assert_eq!((a.q, a.stiffness), (b.q, b.stiffness));
    let force = a.q.iter().fold(0f64, |m, v| m.max(v.abs()));
    let bound = 64. * f64::EPSILON * force / DELTA;
    for (x, y) in a.damping.iter().flatten().zip(b.damping.iter().flatten()) {
        assert!((x - y).abs() <= bound, "{x} vs {y}, bound {bound}");
    }
    // The change of the wrench is the damping times the change of the rate, about 1e-8 relative here.
    for i in 0..6 {
        let change = at_update.wrench[i] - at_state.wrench[i];
        let rate = at_update.rate[i] - at_state.rate[i];
        assert!(rate.abs() <= DELTA * (1. + 1e-6));
        assert!(change.abs() <= 100. * DELTA * (1. + 1e-6), "{i}: {change}");
    }
}

#[test]
fn a_damper_turns_a_body_at_rest_by_the_offset() {
    let (c, inertia, dt) = (40., 0.25, 1e-3);
    for compiled_quirks in [false, true] {
        let mut world = System::new(Vec3::ZERO);
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        let mut wheel = Body::new(1., Vec3::X).unwrap();
        wheel.inertia = Vec3::new(1., 1., inertia);
        world.add_body(base);
        world.add_body(wheel);
        let mount = Bushing {
            compiled_quirks,
            ..damper_about_z(c, world.bodies())
        };
        world.add_bushing(mount).unwrap();
        world.step(dt).unwrap();
        let spin = world.bodies()[1].angular_velocity;
        if compiled_quirks {
            let expected = -dt * c * DELTA / (inertia + dt * c);
            assert!(
                (spin.z - expected).abs() <= 1e-12 * expected.abs(),
                "{} vs {expected}",
                spin.z
            );
            assert_eq!((spin.x, spin.y), (0., 0.));
        } else {
            assert_eq!(spin, Vec3::ZERO);
        }
    }
}
