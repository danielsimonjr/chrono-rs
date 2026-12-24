//! Both triangle meshes can translate and rotate. C++ reference and CSV
//! layout in src/tests/rust/mesh-free-slide.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const SWEEP: f64 = 1. / 32.;

fn scene(nsc: bool, reverse: bool, seam: bool) -> (System, [usize; 2]) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    if nsc {
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc {
            friction: 1. / 16.,
            restitution: 0.,
            recovery: 1.,
            max_recovery_speed: 0.01,
            ..Nsc::default()
        })));
    } else {
        assert!(world.set_hertz(true));
    }
    for lower in [!reverse, reverse] {
        let mut body = Body::new(if lower { 5. } else { 3. }, Vec3::ZERO).unwrap();
        // mesh-free-slide.sh uses no envelope.
        body.collision_envelope = 0.;
        let vertices = if lower {
            body.velocity = Vec3::new(-0.25, 0.125, 0.);
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(-2., 2., 0.),
                Vec3::new(2., 2., 0.),
            ]
        } else {
            body.position = Vec3::new(
                0.,
                if seam { -1. / 16. } else { -17. / 256. },
                2. * SWEEP - 1. / 1024.,
            );
            body.velocity = Vec3::new(1.25, -0.25, -0.125);
            vec![
                Vec3::new(0.0625, 0., 0.),
                Vec3::new(-0.2, 0.2, 0.25),
                Vec3::new(0.2, 0.2, 0.25),
                Vec3::new(0., 0.375, 0.375),
            ]
        };
        let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 3, 2]]).unwrap();
        body.mesh = Some(CollisionMesh::new(mesh).unwrap());
        body.mesh_sweep_radius = SWEEP;
        world.add_body(body);
    }
    (world, if reverse { [0, 1] } else { [1, 0] })
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn loaded_crossing_and_separation() {
    replay(include_str!("mesh-free-slide.csv"), false);
}

#[test]
fn both_faces_report_the_same_witness_at_the_seam() {
    replay(include_str!("mesh-free-seam.csv"), true);
}

fn replay(csv: &str, seam: bool) {
    let mut rows = csv.lines();
    let last_smc = if seam { 29 } else { 30 };
    for nsc in [false, true] {
        for reverse in [false, true] {
            let (mut world, ids) = scene(nsc, reverse, seam);
            let [tip, plate] = ids;
            for step in 1..=32 {
                let force = Vec3::Z * if step <= 12 { 64. } else { -128. };
                let before = ids.map(|id| {
                    let body = world.body_mut(id).unwrap();
                    body.apply_force(if id == plate { force } else { -force });
                    (body.velocity, body.angular_velocity)
                });
                let hits = world.contacts().unwrap().to_vec();
                let duplicate = seam && step == 1;
                let last = if nsc { 10 } else { last_smc };
                assert_eq!(
                    hits.len(),
                    usize::from(step <= last) + usize::from(duplicate)
                );
                if duplicate {
                    assert_eq!(hits[0].contact, hits[1].contact);
                }
                let mut geometry = Vec::new();
                for hit in &hits {
                    let c = hit.contact;
                    let (n, p, q) = if hit.a == plate {
                        (c.normal, c.point_a, c.point_b)
                    } else {
                        (-c.normal, c.point_b, c.point_a)
                    };
                    geometry.push(c.depth);
                    geometry.extend(xyz(n));
                    geometry.extend(xyz(p));
                    geometry.extend(xyz(q));
                    // The plate's shared edge is x+y=0 in its incoming frame.
                    let body = world.body(plate).unwrap();
                    let local = body.orientation.conjugate().rotate(p - body.position);
                    let side = local.x + local.y;
                    if duplicate {
                        assert_eq!(side, 0.);
                    } else if !seam && step <= 4 {
                        assert!(side < -0.0004);
                    } else {
                        assert!(side > 0.0004);
                    }
                }
                world.step(DT).unwrap();
                let mut actual = vec![
                    f64::from(nsc),
                    f64::from(reverse),
                    step as f64,
                    world.time(),
                    hits.len() as f64,
                ];
                for (id, (v, w)) in ids.into_iter().zip(before) {
                    let body = world.body(id).unwrap();
                    let q = body.orientation;
                    let load = world.contact_load_at(id, body.position).unwrap();
                    actual.extend(xyz(body.position));
                    actual.extend([q.w, q.x, q.y, q.z]);
                    actual.extend(xyz(body.velocity));
                    actual.extend(xyz(body.angular_velocity));
                    actual.extend(xyz(load.force));
                    actual.extend(xyz(load.torque));

                    // The applied load is central. Angular impulse uses the
                    // starting COM and unit isotropic inertia, unlike the CSV.
                    let (mass, external) = if id == plate {
                        (5., force)
                    } else {
                        (3., -force)
                    };
                    assert!(
                        ((body.velocity - v) * mass - (load.force + external) * DT).norm() < 1e-12
                    );
                    let torque = world.contact_load(id).unwrap().torque;
                    assert!((body.angular_velocity - w - torque * DT).norm() < 1e-12);
                }
                actual.extend(geometry);
                let upper = world.contact_load(tip).unwrap().force;
                assert!((upper + world.contact_load(plate).unwrap().force).norm() < 1e-12);
                assert_eq!(upper.z > 0., step <= if nsc { 10 } else { 22 });
                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(actual.len(), expected.len());
                assert_eq!(actual[..5], expected[..5]);
                for k in 5..actual.len() {
                    let tol = if matches!(k, 18..=23 | 37..=42) {
                        1e-10
                    } else {
                        1e-12
                    };
                    assert!(
                        (actual[k] - expected[k]).abs() < tol,
                        "case {:?} field {k}: {} vs {}",
                        &actual[..3],
                        actual[k],
                        expected[k]
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
}
