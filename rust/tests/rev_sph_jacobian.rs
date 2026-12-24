//! The constraint rows of ChLinkRevoluteSpherical against the compiled class (src/tests/rust/rev-sph-jacobian.sh,
//! rev-sph-jacobian.csv): five poses, each the joint initialized with Initialize(body1, body2, csys, distance) and both
//! bodies then moved and turned.
//!
//! The compiled plane row turns body 1 with `Vcross(m_dir1, m_pos1) - Vcross(u12_loc1, m_pos1)`
//! (ChLinkRevoluteSpherical.cpp:225), which is not the derivative of the constraint the class documents,
//! `dot(dir1_abs, pos2_abs - pos1_abs) = 0` (ChLinkRevoluteSpherical.cpp:222). [Joint::revolute_spherical_rows]
//! gives the derivative by default and the compiled row with `compiled`; [CompiledQuirks::revolute_spherical_jacobian]
//! loads the compiled row in the steps of a system.
//!
//! Tolerances, declared before the comparison: every compiled value 1e-12 absolute (the entries are of order 1); the
//! documented rotation of body 1 within 1e-7 of a central difference of the plane violation with a turn of 1e-5 rad.
use chrono_rs::{
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, CompiledQuirks, System},
};

const COMPILED: f64 = 1e-12;
const DIFFERENCE: f64 = 1e-7;

struct Case {
    joint: Joint,
    bodies: Vec<Body>,
    cpp: [[f64; 13]; 2],
}

fn v(r: &[f64], i: usize) -> Vec3 {
    Vec3::new(r[i], r[i + 1], r[i + 2])
}

fn q(r: &[f64], i: usize) -> Quat {
    Quat::new(r[i], r[i + 1], r[i + 2], r[i + 3])
}

fn cases() -> Vec<Case> {
    include_str!("rev-sph-jacobian.csv")
        .lines()
        .map(|line| {
            let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(r.len(), 63);
            let mut world = System::new(Vec3::ZERO);
            for (p, o) in [(1, 4), (8, 11)] {
                let mut body = Body::new(1., v(&r, p)).unwrap();
                body.orientation = q(&r, o);
                world.add_body(body);
            }
            // Initialize(body1, body2, csys, distance): the pivot at the frame origin, the axis along its Z, the
            // ball at the distance along its X.
            let frame = q(&r, 18);
            let pivot = v(&r, 15);
            let ball = pivot + r[22] * frame.rotate(Vec3::X);
            let joint =
                Joint::revolute_spherical(0, 1, pivot, frame.rotate(Vec3::Z), ball, world.bodies())
                    .unwrap();
            for (id, (p, o)) in [(23, 26), (30, 33)].into_iter().enumerate() {
                let body = world.body_mut(id).unwrap();
                body.position = v(&r, p);
                body.orientation = q(&r, o);
            }
            let mut cpp = [[0.; 13]; 2];
            cpp[0].copy_from_slice(&r[37..50]);
            cpp[1].copy_from_slice(&r[50..63]);
            Case {
                joint,
                bodies: world.bodies().to_vec(),
                cpp,
            }
        })
        .collect()
}

#[test]
fn the_compiled_rows_match_the_compiled_class() {
    let cases = cases();
    assert_eq!(cases.len(), 5);
    let mut worst = 0f64;
    for (k, c) in cases.iter().enumerate() {
        let rows = c.joint.revolute_spherical_rows(&c.bodies, true).unwrap();
        for (row, cpp) in rows.iter().zip(&c.cpp) {
            for (j, (x, y)) in row.iter().zip(cpp).enumerate() {
                let error = (x - y).abs();
                worst = worst.max(error);
                assert!(error <= COMPILED, "case {k} entry {j}: {x} vs {y}");
            }
        }
    }
    eprintln!("compiled rows: largest error {worst:e}");
}

/// The plane violation with body 1 turned by `angle` about its local `axis`.
fn plane(c: &Case, axis: Vec3, angle: f64) -> f64 {
    let mut bodies = c.bodies.clone();
    bodies[0].orientation = bodies[0].orientation * Quat::from_axis_angle(axis, angle);
    c.joint.revolute_spherical_rows(&bodies, false).unwrap()[1][0]
}

#[test]
fn the_default_plane_row_is_the_derivative_of_the_documented_constraint() {
    let mut differs = 0f64;
    for (k, c) in cases().iter().enumerate() {
        let rows = c.joint.revolute_spherical_rows(&c.bodies, false).unwrap();
        // The length row and every part of the plane row but the rotation of body 1 are the compiled ones.
        for (j, (x, y)) in rows[0].iter().zip(&c.cpp[0]).enumerate() {
            assert!((x - y).abs() <= COMPILED, "case {k} length entry {j}");
        }
        for j in (0..4).chain(7..13) {
            assert!(
                (rows[1][j] - c.cpp[1][j]).abs() <= COMPILED,
                "case {k} plane entry {j}"
            );
        }
        let h = 1e-5;
        for (i, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let slope = (plane(c, axis, h) - plane(c, axis, -h)) / (2. * h);
            assert!(
                (rows[1][4 + i] - slope).abs() <= DIFFERENCE,
                "case {k} axis {i}: {} vs {slope}",
                rows[1][4 + i]
            );
            differs = differs.max((c.cpp[1][4 + i] - slope).abs());
        }
    }
    // The compiled row is not the derivative: it is off by more than 0.1 in some pose.
    assert!(differs > 0.1, "{differs}");
}

#[test]
fn the_quirk_switches_the_row_of_a_system_step() {
    let c = &cases()[1];
    let step = |compiled: bool| {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        for body in &c.bodies {
            let mut b = Body::new(1., body.position).unwrap();
            b.orientation = body.orientation;
            b.angular_velocity = Vec3::new(0.3, -0.2, 0.5);
            world.add_body(b);
        }
        world.joints.push(c.joint);
        world.set_compiled_quirks(CompiledQuirks {
            revolute_spherical_jacobian: compiled,
            ..Default::default()
        });
        assert_eq!(
            world.compiled_quirks().revolute_spherical_jacobian,
            compiled
        );
        world.step(1e-3).unwrap();
        world.bodies()[0].velocity
    };
    let (documented, compiled) = (step(false), step(true));
    assert!(
        (documented - compiled).norm() > 1e-6,
        "{documented:?} {compiled:?}"
    );
    // The quirk keeps the checkpoint refusal of every compiled quirk.
    let mut world = System::new(Vec3::ZERO);
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    assert!(world.checkpoint().is_none());
}

#[test]
fn rows_of_another_joint_or_of_missing_bodies_are_refused() {
    let c = &cases()[0];
    assert!(c
        .joint
        .revolute_spherical_rows(&c.bodies[..1], false)
        .is_none());
    let other = Joint::spherical(0, 1, Vec3::ZERO, &c.bodies).unwrap();
    assert!(other.revolute_spherical_rows(&c.bodies, true).is_none());
    // A ball on the pivot has no connector direction.
    let mut bodies = c.bodies.clone();
    bodies[1].position = bodies[0].position;
    bodies[1].orientation = Quat::IDENTITY;
    bodies[0].orientation = Quat::IDENTITY;
    assert!(c.joint.revolute_spherical_rows(&bodies, false).is_none());
}
