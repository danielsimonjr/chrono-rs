//! ChLoadBodyMesh: output a body mesh, replace the vertex forces each step, integrate.
//! Tolerance: 1e-13 absolute, the same as the prismatic fixtures.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
};
const DT: f64 = 1. / 128.;

fn cube() -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let vertices = (0..8)
        .map(|i| {
            let s = |bit: usize| if i & bit != 0 { 0.25 } else { -0.25 };
            Vec3::new(s(1), s(2), s(4))
        })
        .collect();
    let faces = [
        [0, 1, 3],
        [0, 3, 2],
        [4, 6, 7],
        [4, 7, 5],
        [0, 4, 5],
        [0, 5, 1],
        [2, 3, 7],
        [2, 7, 6],
        [0, 2, 6],
        [0, 6, 4],
        [1, 5, 7],
        [1, 7, 3],
    ];
    (vertices, faces.to_vec())
}

fn setup() -> (System, usize) {
    let mut w = System::new(-10. * Vec3::Y);
    assert!(w.set_nsc(Some(Nsc::default())));
    let mut body = Body::new(3., Vec3::new(0.1, 0.2, -0.3)).unwrap();
    body.inertia = Vec3::new(0.5, 0.7, 0.9);
    body.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.4);
    body.velocity = Vec3::new(0.3, -0.2, 0.1);
    body.angular_velocity = Vec3::new(0.5, -0.25, 0.75);
    w.add_body(body);
    let (vertices, triangles) = cube();
    let id = w.add_body_mesh(0, vertices, triangles).unwrap();
    (w, id)
}

fn indices(step: usize) -> Vec<usize> {
    match step {
        1..=6 => vec![0, 3, 5],
        7..=12 => vec![1, 2],
        13..=15 => vec![],
        _ => vec![7, 4, 6],
    }
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn vertex_forces_replace_each_other_and_match_chrono() {
    let (mut w, id) = setup();
    let mut worst = 0f64;
    let (rest, _) = w.mesh_state(id).unwrap();
    for (n, line) in include_str!("body-mesh-load.csv").lines().enumerate() {
        let step = n + 1;
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 21);
        let which = indices(step);
        let (positions, velocities) = w.mesh_state(id).unwrap();
        let forces: Vec<Vec3> = which
            .iter()
            .map(|&i| -40. * (positions[i] - rest[i]) - 2. * velocities[i] + Vec3::new(0., 0., 1.5))
            .collect();
        if step == 3 || step == 17 {
            // A restart in the middle of a force set keeps the set.
            assert!(w.set_mesh_forces(id, &forces, &which));
            let saved = w.checkpoint().unwrap();
            w = System::from_checkpoint(&saved).unwrap();
        }
        assert!(w.set_mesh_forces(id, &forces, &which));
        w.step(DT).unwrap();
        let (positions, velocities) = w.mesh_state(id).unwrap();
        let body = w.body(0).unwrap();
        let mut values = vec![step as f64, step as f64 * DT, which.len() as f64];
        for v in [body.position, body.velocity, body.angular_velocity] {
            values.extend(xyz(v));
        }
        values.extend(xyz(positions[0]));
        values.extend(xyz(positions[6]));
        values.extend(xyz(velocities[7]));
        assert_eq!(values.len(), row.len());
        for (i, (value, expected)) in values.iter().zip(&row).enumerate() {
            worst = worst.max((value - expected).abs());
            assert!(
                (value - expected).abs() <= 1e-13,
                "step {step}, column {i}: {value} vs {expected}"
            );
        }
    }
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("body-mesh-load native worst error {worst:e}");
    }
}

#[test]
fn a_uniform_vertex_force_is_a_force_through_the_vertex() {
    // Analytic: F at vertex r gives dv = F dt / m and a torque r x F about the centre.
    let mut w = System::new(Vec3::ZERO);
    let mut body = Body::new(2., Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(1., 1., 1.);
    w.add_body(body);
    let (vertices, triangles) = cube();
    let id = w.add_body_mesh(0, vertices.clone(), triangles).unwrap();
    assert!(w.set_mesh_forces(id, &[Vec3::new(0., 0., 4.)], &[1]));
    w.step(DT).unwrap();
    let body = w.body(0).unwrap();
    assert!((body.velocity - Vec3::new(0., 0., 2. * DT)).norm() < 1e-14);
    let torque = vertices[1].cross(Vec3::new(0., 0., 4.));
    let expected = torque * (DT / 1.);
    assert!((body.angular_velocity - expected).norm() < 1e-12);
}

#[test]
fn invalid_forces_are_rejected_without_changing_the_load() {
    let (mut w, id) = setup();
    assert!(w.set_mesh_forces(id, &[Vec3::X, Vec3::Y], &[0, 1]));
    let saved = w.checkpoint().unwrap();
    assert!(!w.set_mesh_forces(id, &[Vec3::X], &[0, 1]));
    assert!(!w.set_mesh_forces(id, &[Vec3::X], &[8]));
    assert!(!w.set_mesh_forces(id, &[Vec3::new(f64::NAN, 0., 0.)], &[0]));
    assert!(!w.set_mesh_forces(id + 1, &[], &[]));
    assert!(w.add_body_mesh(3, vec![Vec3::ZERO], vec![]).is_none());
    assert!(w
        .add_body_mesh(0, vec![Vec3::ZERO], vec![[0, 0, 1]])
        .is_none());
    assert!(w.mesh_state(id + 1).is_none());
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert!(w.set_mesh_forces(id, &[], &[]));
    w.step(DT).unwrap();
}
