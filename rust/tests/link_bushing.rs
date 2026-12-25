//! ChLinkBushing replayed against the compiled C++ class (src/tests/rust/link-bushing.sh): `GetForce`, `GetTorque`,
//! the accumulated force and torque of `ChLinkLock::UpdateForces` and `IntLoadResidual_F` of the Mount and
//! Spherical types, with coupling terms in the matrices (only the diagonal acts) and at rest.
//! Tolerance: 1e-11 absolute; the values are products of rotations and speeds of order one with stiffness up to 300.
use chrono_rs::{
    joints::{BushingType, LinkBushing, LockBodyState, LockType},
    math::{Frame, Quat, Vec3},
    rotation::quat_from_angle_axis,
};

const TOL: f64 = 1e-11;

fn quat(angle: f64, axis: Vec3) -> Quat {
    quat_from_angle_axis(angle, axis.normalized()).unwrap()
}

fn state(position: Vec3, rotation: Quat) -> LockBodyState {
    LockBodyState {
        position,
        rotation,
        velocity: Vec3::new(0.4, -0.1, 0.25),
        angular_velocity: Vec3::new(0.3, -0.5, 0.8),
        acceleration: Vec3::new(0.2, 0.1, -0.3),
        angular_acceleration: Vec3::new(-0.4, 0.6, 0.2),
    }
}

fn matrices(coupled: bool) -> ([[f64; 6]; 6], [[f64; 6]; 6]) {
    let (mut k, mut r) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    let (kd, rd) = (
        [100., 200., 300., 10., 20., 30.],
        [3., 4., 5., 0.3, 0.4, 0.5],
    );
    for i in 0..6 {
        k[i][i] = kd[i];
        r[i][i] = rd[i];
    }
    if coupled {
        k[0][1] = 50.;
        k[4][2] = -7.;
        r[5][3] = 0.9;
    }
    (k, r)
}

/// Case `c` of the generator, updated at t = 0.37: the bushing and the two body states of the update.
fn case(c: usize) -> (LinkBushing, [LockBodyState; 2]) {
    let rest = c >= 3;
    let kind = if c == 1 || c == 4 {
        BushingType::Spherical
    } else {
        BushingType::Mount
    };
    let mut bushing = LinkBushing::new(kind);
    let (k, r) = matrices(c == 2);
    let (b1, b2, frame) = if rest {
        let b = LockBodyState::at_rest(Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY));
        (b, b, Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY))
    } else {
        let b2 = LockBodyState {
            velocity: Vec3::new(-0.2, 0.3, 0.1),
            angular_velocity: Vec3::new(-0.6, 0.2, 0.4),
            acceleration: Vec3::new(0.05, -0.2, 0.15),
            angular_acceleration: Vec3::new(0.3, -0.1, 0.5),
            ..state(
                Vec3::new(1.1, 0.4, -0.3),
                quat(1.1, Vec3::new(-2., 1., 0.5)),
            )
        };
        let b1 = state(Vec3::new(0.3, -0.2, 0.5), quat(0.7, Vec3::new(1., 2., 3.)));
        (
            b1,
            b2,
            Frame::new(Vec3::new(0.7, 0.1, 0.2), quat(0.4, Vec3::new(0., 0.6, 0.8))),
        )
    };
    assert!(bushing.initialize(&b1, &b2, frame, &k, &r));
    // Body 1 moves after Initialize, so that the markers separate and turn.
    let b1 = if rest {
        b1
    } else {
        state(
            Vec3::new(0.35, -0.15, 0.42),
            quat(0.75, Vec3::new(1., 2.2, 3.)),
        )
    };
    bushing.update(0.37, &b1, &b2).unwrap();
    (bushing, [b1, b2])
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("link-bushing.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The values of a row in the column order of the generator.
fn evaluate(bushing: &LinkBushing, [b1, b2]: &[LockBodyState; 2]) -> Vec<f64> {
    let s = bushing.link().lock_state();
    let mut v = Vec::new();
    for x in [bushing.force(), bushing.torque(), s.c_force, s.c_torque] {
        v.extend([x.x, x.y, x.z]);
    }
    v.push(bushing.link().num_constraints() as f64);
    v.extend(
        bushing
            .link()
            .int_load_residual_f(1.5, b1, b2)
            .into_iter()
            .flatten(),
    );
    v
}

#[test]
fn force_and_torque_match_the_compiled_bushing() {
    let rows = rows();
    assert_eq!(rows.len(), 5);
    let mut worst = 0f64;
    for row in &rows {
        let c = row[0] as usize;
        let (bushing, bodies) = case(c);
        let kind = if row[1] == 1. {
            BushingType::Spherical
        } else {
            BushingType::Mount
        };
        assert_eq!(bushing.bushing_type(), kind);
        assert_eq!(bushing.link().lock_type(), LockType::Free);
        let got = evaluate(&bushing, &bodies);
        assert_eq!(got.len(), row.len() - 2);
        for (i, (g, w)) in got.iter().zip(&row[2..]).enumerate() {
            let e = (g - w).abs();
            assert!(e <= TOL, "case {c} column {}: {g} against {w}", i + 2);
            worst = worst.max(e);
        }
    }
    println!("link-bushing worst {worst:e}");
}

#[test]
fn rejected_input_leaves_the_bushing_unchanged() {
    let (mut bushing, [b1, b2]) = case(0);
    let before = bushing.clone();
    let (mut k, r) = matrices(false);
    k[2][2] = f64::NAN;
    let frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
    assert!(!bushing.initialize(&b1, &b2, frame, &k, &r));
    assert_eq!(bushing, before);
    let bad_frame = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    assert!(!bushing.initialize(&b1, &b2, bad_frame, &matrices(false).0, &r));
    assert_eq!(bushing, before);
    let mut bad_body = b1;
    bad_body.velocity.x = f64::INFINITY;
    assert!(bushing.update(0.5, &bad_body, &b2).is_none());
    assert_eq!(bushing, before);
    // The coupling terms of the matrices are ignored: entries off the diagonal may be anything finite or not.
    let (mut k, r) = matrices(false);
    k[0][5] = f64::NAN;
    assert!(bushing.initialize(&b1, &b2, frame, &k, &r));
}

#[test]
fn write_archive_and_read_archive_restore_the_bushing() {
    for c in 0..5 {
        let (bushing, bodies) = case(c);
        let bytes = bushing.write_archive();
        let mut restored = LinkBushing::read_archive(&bytes).unwrap();
        assert_eq!(restored.bushing_type(), bushing.bushing_type());
        restored.update(0.37, &bodies[0], &bodies[1]).unwrap();
        assert_eq!(evaluate(&restored, &bodies), evaluate(&bushing, &bodies));
        // Every changed byte is refused, the one of the bushing type included.
        for i in 0..bytes.len() {
            let mut bad = bytes.clone();
            bad[i] ^= 1;
            assert!(LinkBushing::read_archive(&bad).is_none(), "byte {i}");
        }
        assert!(LinkBushing::read_archive(&bytes[..bytes.len() - 1]).is_none());
    }
}
