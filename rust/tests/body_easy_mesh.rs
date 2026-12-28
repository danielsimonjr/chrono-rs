//! Replay of src/tests/rust/body-easy-mesh.sh: `Body::easy_mesh` against compiled ChBodyEasyMesh bodies.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    surface::{ConnectedAsset, TriangleMesh},
};

/// Relative to the larger of 1 and the value. Measured: 1.6e-14.
const TOL: f64 = 1.5e-13;
/// The distance of a contact. Measured: 0.
const CONTACT: f64 = 1e-15;

fn tetrahedron() -> TriangleMesh {
    let v = [[0., 0., 0.], [1., 0., 0.], [0., 0.5, 0.], [0., 0., 0.75]];
    let vertices = v.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
    TriangleMesh::new(vertices, vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]).unwrap()
}

/// The tetrahedron away from the origin without its face on x.
fn open() -> TriangleMesh {
    let solid = tetrahedron();
    let shift = Vec3::new(0.25, 0.125, 0.25);
    let vertices = solid.vertices().iter().map(|&p| p + shift).collect();
    TriangleMesh::new(vertices, vec![[0, 2, 1], [0, 1, 3], [1, 2, 3]]).unwrap()
}

fn reference() -> Frame {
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
fn easy_mesh_bodies_match_chrono() {
    let file = ConnectedAsset::from_obj(include_str!("body-easy-mesh.obj"), true, true).unwrap();
    let (mut worst, mut worst_contact, mut samples) = (0_f64, 0_f64, 0);
    for (id, line) in include_str!("body-easy-mesh.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!((row.len(), row[0]), (27, id as f64));
        let sweep = Some(Body::EASY_MESH_SWEEP);
        let (mesh, density, sweep) = match id {
            0 => (tetrahedron(), Some(1000.), None),
            1 => (tetrahedron(), Some(1000.), sweep),
            2 => (tetrahedron(), Some(1000.), Some(0.05)),
            3 => (tetrahedron(), None, None),
            4 => (open(), Some(1000.), None),
            5 => (file.mesh.clone(), Some(500.), None),
            _ => (file.mesh.clone(), Some(500.), sweep),
        };
        let mut body = Body::easy_mesh(&mesh, density, sweep, reference()).unwrap();
        assert_eq!(
            (body.mesh.is_some(), body.mesh_sweep_radius),
            (sweep.is_some(), sweep.unwrap_or(0.))
        );
        let contact = id == 1 || id == 2;
        body.fixed = contact;
        if !contact {
            body.velocity = Vec3::new(0.5, 0.25, -0.125);
            body.angular_velocity = Vec3::new(0.75, -1.25, 0.5);
        }
        // The center of mass and the inertia in the axes of the reference frame.
        let local = body.reference_moving_frame().frame.inverse() * body.moving_frame().frame;
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| local.rotation.rotate(e));
        let moment = |a: fn(Vec3) -> f64, b: fn(Vec3) -> f64| {
            let i = body.inertia;
            i.x * a(axes[0]) * b(axes[0])
                + i.y * a(axes[1]) * b(axes[1])
                + i.z * a(axes[2]) * b(axes[2])
        };
        let [x, y, z]: [fn(Vec3) -> f64; 3] = [|v| v.x, |v| v.y, |v| v.z];
        let p = local.position;
        let mut got = vec![body.mass(), p.x, p.y, p.z];
        got.extend([(x, x), (y, y), (z, z), (x, y), (x, z), (y, z)].map(|(a, b)| moment(a, b)));
        let mut world = System::new(Vec3::new(0.25, -0.5, -2.));
        let index = world.add_body(body);
        if contact {
            let at = reference().transform_point(Vec3::new(0.25, -0.31, 0.25));
            let mass = 1000. * 4. / 3. * std::f64::consts::PI * 0.25_f64.powi(3);
            let mut ball = Body::new(mass, at).unwrap();
            ball.radius = 0.25;
            ball.inertia = Vec3::new(1., 1., 1.) * (0.4 * mass * 0.25 * 0.25);
            world.add_body(ball);
        }
        // Those of the first step, which starts from here.
        let contacts = world.contacts().unwrap();
        assert_eq!(contacts.len() as f64, row[11]);
        let distance: f64 = contacts.iter().map(|c| c.contact.depth).sum();
        worst_contact = worst_contact.max((distance - row[12]).abs());
        for _ in 0..16 {
            world.step(1. / 1024.).unwrap();
        }
        let f = world.bodies()[index].reference_moving_frame();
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
        let expected = row[1..11].iter().chain(&row[13..]);
        assert_eq!(got.len(), expected.clone().count());
        for (k, (g, r)) in got.iter().zip(expected).enumerate() {
            let error = (g - r).abs() / r.abs().max(1.);
            assert!(error <= TOL, "case {id}, value {k}: {g} for {r}");
            worst = worst.max(error);
        }
        samples += got.len() + 2;
    }
    assert!(worst_contact <= CONTACT, "{worst_contact:e}");
    println!("{samples} samples, largest error {worst:e}, contact distance {worst_contact:e}");
}

#[test]
fn easy_mesh_refuses_invalid_values() {
    let mesh = tetrahedron();
    let easy = |mesh, density, sweep| Body::easy_mesh(mesh, density, sweep, reference());
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(easy(&mesh, Some(bad), None).is_err());
    }
    for bad in [-1e-3, f64::NAN, f64::INFINITY] {
        assert!(easy(&mesh, Some(1.), Some(bad)).is_err());
    }
    let far = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    assert!(Body::easy_mesh(&mesh, Some(1.), None, far).is_err());
    assert!(Body::easy_mesh(&mesh, None, None, far).is_err());
    // Faces wound inwards enclose a negative volume.
    let inwards = mesh.faces().iter().map(|&[a, b, c]| [a, c, b]).collect();
    let inwards = TriangleMesh::new(mesh.vertices().to_vec(), inwards).unwrap();
    assert!(easy(&inwards, Some(1.), None).is_err());
    assert!(easy(&inwards, None, None).is_ok());
}

#[test]
fn translated_simplex_preserves_principal_moments() {
    let t = Vec3::new(1e5, 1e5, 1e5);
    let mesh = TriangleMesh::new(
        vec![t, t + Vec3::X, t + Vec3::Y, t + Vec3::Z],
        vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
    .unwrap();
    let body = Body::easy_mesh(&mesh, Some(6.), None, Frame::IDENTITY).unwrap();
    assert!((body.mass() - 1.).abs() < 1e-14);
    let i = body.inertia;
    let mut principal = [i.x, i.y, i.z];
    principal.sort_by(f64::total_cmp);
    for (got, expected) in principal.into_iter().zip([6. / 96., 6. / 96., 6. / 60.]) {
        assert!((got - expected).abs() < 1e-13);
    }
}
