//! Replay `ChLoadCustomMultiple::ComputeJacobian` of the stiff ChLoadsBody classes (`Bushing::jacobians`) against
//! src/tests/rust/loads-body-jacobian.sh: ChLoadBodyBodyBushingSpherical, ChLoadBodyBodyBushingMate,
//! ChLoadBodyBodyBushingGeneric (coupled matrices, neutral force, torque and displacement) and
//! ChLoadBodyBodyBushingPlastic inside its limits, in one displaced, rotated and moving state.
//!
//! Tolerances, declared before the comparison. `Q` agrees to 1e-11 relative to the larger of one and its largest
//! entry. `K` and `R` are difference quotients over 1e-8 of two implementations whose `Q` differ by rounding: the
//! relative displacement comes from coordinates of size `L` = 1 m, so `Q` carries rounding of about `eps S L`, with `S`
//! the largest stiffness of the scene, and a quotient carries `eps S L / 1e-8`. The bound is 64 times that,
//! `64 eps S L / 1e-8`, about 1.4e-2 for `S` = 1e4 N/m (1.4e-6 of the matrix scale), for every entry of `K` and `R`.
use chrono_rs::{
    loads::{Bushing, BushingJacobians},
    math::{Frame, Quat, Vec3},
    physics::Body,
};

const CSV: &str = include_str!("loads-body-jacobian.csv");
const Q_TOLERANCE: f64 = 1e-11;
const DELTA: f64 = 1e-8;
const LENGTH: f64 = 1.;

fn rotation(angle: f64, axis: Vec3) -> Quat {
    Quat::from_axis_angle(axis.normalized(), angle)
}

fn body(mass: f64, position: Vec3, angle: f64, axis: Vec3) -> Body {
    let mut b = Body::new(mass, position).unwrap();
    b.orientation = rotation(angle, axis);
    b
}

/// The bushing of a scene and the bodies at the compared state, with the largest stiffness coefficient.
fn scene(index: usize) -> (Bushing, Vec<Body>, f64) {
    let mut bodies = vec![
        body(2., Vec3::new(0.1, 0.2, 0.3), 0.3, Vec3::new(1., 2., 3.)),
        body(3., Vec3::new(0.15, 0.18, 0.35), -0.5, Vec3::new(0., 1., 1.)),
    ];
    let mount = Frame::new(
        Vec3::new(0.12, 0.2, 0.33),
        rotation(0.7, Vec3::new(1., 0., 1.)),
    );
    let (mut k, mut r) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..3 {
        (k[i][i], r[i][i]) = ([1e4, 2e4, 3e4][i], [10., 20., 30.][i]);
    }
    if index == 1 {
        for i in 0..3 {
            (k[i + 3][i + 3], r[i + 3][i + 3]) = ([300., 400., 500.][i], [1., 2., 3.][i]);
        }
    } else if index == 2 {
        for i in 0..6 {
            for j in 0..6 {
                let (fi, fj) = (i as f64, j as f64);
                k[i][j] = if i == j {
                    1e4 * (fi + 1.)
                } else {
                    100. * (fi + 1.) - 50. * fj
                };
                r[i][j] = if i == j {
                    10. * (fi + 1.)
                } else {
                    0.5 * (fi - fj)
                };
            }
        }
    }
    let mut bushing = Bushing::new(0, 1, mount, k, r, &bodies).unwrap();
    if index == 2 {
        bushing.preload = [1., -2., 3., 0.4, 0.5, -0.6];
        bushing.neutral = Frame::new(Vec3::new(0.001, -0.002, 0.003), rotation(0.01, Vec3::Z));
    } else if index == 3 {
        bushing.yield_force = Some(Vec3::new(1e3, 1e3, 1e3));
    }
    assert!(bushing.valid(&bodies));
    let b = &mut bodies[1];
    b.position += Vec3::new(0.002, -0.001, 0.003);
    b.orientation = rotation(0.02, Vec3::new(1., 1., 0.)) * b.orientation;
    bodies[0].velocity = Vec3::new(0.1, -0.2, 0.3);
    bodies[0].angular_velocity = Vec3::new(0.5, 0.1, -0.2);
    bodies[1].velocity = Vec3::new(-0.3, 0.2, 0.1);
    bodies[1].angular_velocity = Vec3::new(-0.1, 0.4, 0.3);
    let stiffness = k.iter().flatten().fold(0f64, |m, v| m.max(v.abs()));
    (bushing, bodies, stiffness)
}

#[test]
fn bushing_jacobians_match_compute_jacobian() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 100);
    let mut worst = [0f64; 2];
    for index in 0..4 {
        let (bushing, bodies, stiffness) = scene(index);
        let tolerance = 64. * f64::EPSILON * stiffness * LENGTH / DELTA;
        let BushingJacobians {
            q,
            stiffness: k,
            damping: r,
        } = bushing.jacobians(&bodies).unwrap();
        for v in rows.iter().filter(|v| v[0] as usize == index) {
            let (kind, row) = (v[1] as usize, v[2] as usize);
            let actual = match kind {
                0 => q,
                1 => k[row],
                _ => r[row],
            };
            let scale = if kind == 0 {
                v[3..].iter().fold(1f64, |m, x| m.max(x.abs()))
            } else {
                1.
            };
            for (j, (a, e)) in actual.iter().zip(&v[3..]).enumerate() {
                let error = (a - e).abs() / scale;
                let at = usize::from(kind != 0);
                worst[at] = worst[at].max(if kind == 0 { error } else { error / tolerance });
                let bound = if kind == 0 { Q_TOLERANCE } else { tolerance };
                assert!(
                    error < bound,
                    "scene {index} kind {kind} row {row} column {j}: {a} vs {e}"
                );
            }
        }
    }
    println!(
        "loads-body-jacobian: 4 bushings, Q within {:e} relative, K and R within {:.3} of the bound",
        worst[0], worst[1]
    );
}

#[test]
fn damped_yield_uses_the_history_before_the_step() {
    let mut bodies = vec![
        Body::new(1., Vec3::ZERO).unwrap(),
        Body::new(1., Vec3::ZERO).unwrap(),
    ];
    let mut law = [[0.; 6]; 6];
    for (i, row) in law.iter_mut().take(3).enumerate() {
        row[i] = 1.;
    }
    let mut spring = Bushing::new(0, 1, Frame::IDENTITY, law, law, &bodies).unwrap();
    spring.yield_force = Some(Vec3::new(1., 1., 1.));
    bodies[0].position = Vec3::X * 2.;
    bodies[0].velocity = Vec3::X * -0.5;
    let first = spring.jacobians(&bodies).unwrap();
    assert_eq!((first.q[0], first.q[6]), (-1., 1.));
    assert_eq!((first.stiffness[0][0], first.damping[0][0]), (0., 0.));
    assert_eq!(spring.plastic, Vec3::ZERO);
    spring.plastic = Vec3::X;
    let next = spring.jacobians(&bodies).unwrap();
    assert_eq!((next.q[0], next.q[6]), (-0.5, 0.5));
}

#[test]
fn centered_translational_damper_ignores_spin_at_any_origin() {
    let mut damping = [[0.; 6]; 6];
    for (i, row) in damping.iter_mut().take(3).enumerate() {
        row[i] = 3.5e6;
    }
    for scale in [0., 1., 10., 1000.] {
        let p = Vec3::new(5., 1.0795, 0.64) * scale;
        for speed in [0., 1., 100.] {
            let a = Body::new(1., p).unwrap();
            let mut b = body(1., p, 0.7, Vec3::Y);
            b.angular_velocity = b.orientation.rotate(Vec3::new(0.3, -0.6, 0.5) * speed);
            let mount = Frame::new(p, b.orientation);
            let bodies = [a, b];
            let load = Bushing::new(0, 1, mount, [[0.; 6]; 6], damping, &bodies).unwrap();
            let j = load.jacobians(&bodies).unwrap();
            // Both attachment arms vanish. Spin cannot move either attachment,
            // but a relative linear velocity must still engage the damper.
            assert_eq!(j.q, [0.; 12], "scale={scale} speed={speed}");
            for (i, row) in j.damping.iter().take(3).enumerate() {
                assert_eq!(row[9..12], [0.; 3], "scale={scale} speed={speed} row={i}");
                assert!((row[i] - 3.5e6).abs() < 1e-8);
            }
        }
    }
}
