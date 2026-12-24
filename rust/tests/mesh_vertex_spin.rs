//! Both triangle meshes can translate and rotate. C++ reference and CSV
//! layout in src/tests/rust/mesh-vertex-spin.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactResistance, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const SWEEP: f64 = 1. / 32.;

fn scene(nsc: bool, reverse: bool, flat: bool, resistance: bool) -> (System, [usize; 2]) {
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
        // mesh-vertex-spin.sh uses no envelope.
        body.collision_envelope = 0.;
        let vertices = if lower {
            body.velocity = Vec3::new(-0.25, 0.125, 0.);
            body.angular_velocity = Vec3::new(-0.125, 0.25, -0.5);
            let h = if flat { 0. } else { 0.5 };
            vec![
                Vec3::ZERO,
                Vec3::new(-2., -2., h),
                Vec3::new(2., -2., h),
                Vec3::new(0., 2., h),
            ]
        } else {
            body.position = Vec3::new(-0.0625, 0., 2. * SWEEP - DT);
            body.angular_velocity = Vec3::new(0.5, 1., 2.);
            body.velocity = Vec3::new(1.25, -0.25, -0.125);
            vec![
                Vec3::new(0.0625, 0., 0.),
                Vec3::new(-0.2, 0.2, 0.25),
                Vec3::new(0.2, 0.2, 0.25),
                Vec3::new(0., 0.375, 0.375),
            ]
        };
        let mesh = TriangleMesh::new(
            vertices,
            if lower {
                vec![[0, 1, 2], [0, 2, 3], [0, 3, 1]]
            } else {
                vec![[0, 1, 2], [1, 3, 2]]
            },
        )
        .unwrap();
        body.mesh = Some(CollisionMesh::new(mesh).unwrap());
        body.mesh_sweep_radius = SWEEP;
        if resistance {
            body.resistance = ContactResistance {
                rolling: 1. / 32.,
                spinning: 1. / 64.,
            };
        }
        world.add_body(body);
    }
    (world, if reverse { [0, 1] } else { [1, 0] })
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn spinning_tip_in_a_three_face_socket() {
    replay(include_str!("mesh-vertex-spin.csv"), false, false);
}

#[test]
fn three_distinct_reaction_slots_for_one_flat_vertex() {
    replay(include_str!("mesh-vertex-flat.csv"), true, false);
}

#[test]
fn direct_couples_on_both_shared_vertex_profiles() {
    replay(include_str!("mesh-vertex-resistance.csv"), false, true);
    replay(include_str!("mesh-vertex-flat-resistance.csv"), true, true);
}

fn replay(csv: &str, flat: bool, resistance: bool) {
    let mut rows = csv.lines();
    let modes: &[bool] = if resistance { &[true] } else { &[false, true] };
    for &nsc in modes {
        for reverse in [false, true] {
            let (mut world, ids) = scene(nsc, reverse, flat, resistance);
            let mut counts = [0usize; 3];
            let [tip, plate] = ids;
            for step in 1..=32 {
                let force = Vec3::Z * if step <= 12 { 64. } else { -512. };
                let before = ids.map(|id| {
                    let body = world.body_mut(id).unwrap();
                    body.apply_force(if id == plate { force } else { -force });
                    (body.velocity, body.angular_velocity)
                });
                if step == 4 {
                    let data = if let Some(dir) = std::env::var_os("CHRONO_RIGID_RESUME") {
                        let shape = match (flat, resistance) {
                            (false, false) => "spin",
                            (true, false) => "flat",
                            (false, true) => "resistance",
                            (true, true) => "flat-resistance",
                        };
                        let file = format!(
                            "mesh-vertex-{shape}.csv-{}-{}.wasm",
                            u8::from(nsc),
                            u8::from(reverse)
                        );
                        std::fs::read(std::path::PathBuf::from(dir).join(file)).unwrap()
                    } else {
                        world.checkpoint().unwrap()
                    };
                    world = System::from_checkpoint(&data).unwrap();
                    assert_eq!(world.checkpoint().unwrap(), data);
                    assert!(world.contact_reports().is_empty());
                }
                let previous = world.contact_reports().to_vec();
                let preview = world.contacts().unwrap().to_vec();
                assert_eq!(world.contact_reports(), previous);
                if step == 1 {
                    assert!(previous.is_empty());
                }
                world.step(DT).unwrap();
                let hits = world.contact_reports();
                assert_eq!(hits.len(), preview.len());
                let mut geometry = Vec::new();
                let mut total = Vec3::ZERO;
                let tip_center = world.body(tip).unwrap().position;
                let plate_center = world.body(plate).unwrap().position;
                let mut tip_torque = Vec3::ZERO;
                let mut plate_torque = Vec3::ZERO;
                for (r, expected) in hits.iter().zip(preview) {
                    assert_eq!(r.hit, expected);
                    let c = r.hit.contact;
                    let (n, p, q, f, t) = if r.hit.a == plate {
                        (c.normal, c.point_a, c.point_b, r.force, r.torque)
                    } else {
                        (-c.normal, c.point_b, c.point_a, -r.force, -r.torque)
                    };
                    geometry.push(c.depth);
                    geometry.extend(xyz(n));
                    geometry.extend(xyz(p));
                    geometry.extend(xyz(q));
                    geometry.push(c.effective_radius);
                    geometry.extend(xyz(f));
                    geometry.extend(xyz(t));
                    total += f;
                    // The CSV adds signed ReportAllContacts couples to Chrono's
                    // force moments. Reconstruct both totals independently.
                    tip_torque += (q - tip_center).cross(f) + t;
                    plate_torque -= (p - plate_center).cross(f) + t;
                    counts[0] += 1;
                    counts[1] += usize::from(t.dot(n).abs() > 1e-12);
                    counts[2] += usize::from(t.cross(n).norm() > 1e-12);
                }
                assert!((total - world.contact_load(tip).unwrap().force).norm() < 1e-12);
                if flat && step == 1 {
                    assert_eq!(hits.len(), 3);
                    assert!(hits.iter().all(|r| r.hit == hits[0].hit));
                }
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
                    let summed = if id == tip { tip_torque } else { plate_torque };
                    assert!((load.torque - summed).norm() < 1e-12);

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

                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(actual.len(), expected.len());
                assert_eq!(actual[..5], expected[..5]);
                for k in 5..actual.len() {
                    let tol = if matches!(k, 18..=23 | 37..=42) || (k >= 43 && (k - 43) % 17 >= 11)
                    {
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
            if resistance {
                assert_eq!(counts, if flat { [23, 16, 16] } else { [61, 29, 29] });
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejected_step_preserves_last_reports() {
    let (mut world, [tip, _]) = scene(false, false, false, false);
    world.step(DT).unwrap();
    let reports = world.contact_reports().to_vec();
    assert_eq!(reports.len(), 3);
    world.body_mut(tip).unwrap().apply_force(Vec3::X * f64::MAX);
    assert!(world.step(10.).is_err());
    assert_eq!(world.contact_reports(), reports);
}
