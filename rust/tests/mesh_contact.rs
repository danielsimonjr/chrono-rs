//! Rigid triangle surfaces, following demo_MBS_collision_trimesh.cpp.
//! Open sheets have explicit mass and inertia and no collision margin.
use chrono_rs::{
    geometry::{CollisionMesh, Contact},
    math::{Frame, Quat, Vec3},
    physics::{Body, ContactLoad, Error, Nsc, System},
    surface::TriangleMesh,
};

const SHEET: &str = "v -4 -4 0\nv 4 -4 0\nv 4 4 0\nv -4 4 0\nf 1 2 3 4";
const FACE: &str = "v -8 -8 0\nv 8 -8 0\nv 0 8 0\nf 1 2 3";

fn surface(obj: &str) -> Body {
    let mut body = Body::new(4., Vec3::ZERO).unwrap();
    // This scene uses no envelope unless a case sets one.
    body.collision_envelope = 0.;
    body.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(obj).unwrap()).unwrap());
    body.inertia = Vec3::new(2., 3., 4.);
    body.fixed = true;
    body
}

fn sphere(center: Vec3) -> Body {
    let mut body = Body::new(2., center).unwrap();
    // This scene uses no envelope unless a case sets one.
    body.collision_envelope = 0.;
    body.radius = 0.5;
    body.inertia = Vec3::new(0.2, 0.2, 0.2);
    body
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-8,
        "{actual:?} vs {expected:?}"
    );
}

fn witness(hit: Contact, point: Vec3, normal: Vec3, depth: f64) {
    assert!(
        hit.depth < 0. && (hit.depth - depth).abs() < 1e-9,
        "{hit:?}"
    );
    assert!((hit.normal.norm() - 1.).abs() < 1e-10);
    near(hit.normal, normal);
    near(hit.point_a, point);
    near(hit.point_b, point + depth * normal);
}

#[test]
fn rotated_sheet_has_one_sphere_witness_on_either_side_of_the_diagonal() {
    let mut sheet = surface(SHEET);
    sheet.position = Vec3::new(6., -3., 2.);
    sheet.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.87);
    let pose = Frame::new(sheet.position, sheet.orientation);
    let mesh = sheet.mesh.as_ref().unwrap();
    let bounds = mesh.bounds(pose).unwrap();
    near(bounds.center(), sheet.position);
    for &v in mesh.vertices() {
        let p = pose.transform_point(v);
        assert!(bounds.inflate(1e-9 * Vec3::new(1., 1., 1.)).contains(p));
    }
    for side in [-1., 1.] {
        let normal = side * pose.rotation.rotate(Vec3::Z);
        for offset in [-0.125, 0., 0.125] {
            // The sphere overlaps both triangles, even away from the seam.
            let point = pose.transform_point(Vec3::new(2., 2. + offset, 0.));
            let ball = sphere(point + 0.375 * normal);
            for reverse in [false, true] {
                let mut world = System::default();
                world.set_spring_damper();
                world.joint_solver = chrono_rs::joints::Solver::Psor;
                // This test checks the analytic contact path, not the Bullet default.
                world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
                let (a, b) = if reverse {
                    let b = world.add_body(ball.clone());
                    (world.add_body(sheet.clone()), b)
                } else {
                    (world.add_body(sheet.clone()), world.add_body(ball.clone()))
                };
                let hits = world.contacts().unwrap();
                assert_eq!(hits.len(), 1, "{hits:?}");
                assert_eq!((hits[0].a, hits[0].b), (a, b));
                witness(hits[0].contact, point, normal, -0.125);
            }
        }
    }
}

#[test]
fn exterior_edge_and_corner_are_finite_and_masks_apply_in_both_directions() {
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    let sheet = world.add_body(surface(SHEET));
    let ball = world.add_body(sphere(0.5 * Vec3::Z));
    assert!(world.contacts().unwrap().is_empty()); // Exact tangency.
    world.body_mut(ball).unwrap().position = Vec3::new(4.4, 4.4, 0.1);
    assert!(world.contacts().unwrap().is_empty()); // Overlapping AABBs only.
    for (point, delta) in [
        (Vec3::new(4., 0., 0.), Vec3::new(0.24, 0., 0.32)),
        (Vec3::new(4., 4., 0.), Vec3::new(0.12, 0.16, -0.15)),
    ] {
        world.body_mut(ball).unwrap().position = point + delta;
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 1, "{hits:?}");
        witness(
            hits[0].contact,
            point,
            delta.normalized(),
            delta.norm() - 0.5,
        );
    }
    world.body_mut(sheet).unwrap().family = 13;
    world.body_mut(ball).unwrap().family = 7;
    for (a, b, count) in [(1, 1 << 13, 0), (1 << 7, 1, 0), (1 << 7, 1 << 13, 1)] {
        world.body_mut(sheet).unwrap().mask = a;
        world.body_mut(ball).unwrap().mask = b;
        assert_eq!(world.contacts().unwrap().len(), count);
    }
    world.body_mut(ball).unwrap().fixed = true;
    assert!(world.contacts().unwrap().is_empty());
}

#[test]
fn small_box_on_a_wide_face_or_across_a_diagonal_has_four_distinct_corners() {
    let q = Quat::from_axis_angle(Vec3::Z, 0.37);
    for obj in [FACE, SHEET] {
        for side in [-1., 1.] {
            let normal = side * Vec3::Z;
            let center = Vec3::new(0.25, 0.25, 0.);
            let mut block =
                Body::cuboid(2., center + normal * 0.5, Vec3::new(1., 0.5, 1.)).unwrap();
            // A sharp box: no Bullet rounding.
            block.mesh_box_margin = 0.;
            block.orientation = q;
            let mut world = System::default();
            world.set_spring_damper();
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            world.contact_stiffness = 800.;
            let b = world.add_body(block);
            let a = world.add_body(surface(obj));
            assert!(world.contacts().unwrap().is_empty());
            world.body_mut(b).unwrap().position = center + normal * 0.375;
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 4, "{hits:?}");
            for x in [-0.5, 0.5] {
                for y in [-0.25, 0.25] {
                    let corner = center + q.rotate(Vec3::new(x, y, 0.));
                    let hit = hits
                        .iter()
                        .find(|h| (h.contact.point_a - corner).norm() < 1e-8)
                        .unwrap();
                    assert_eq!((hit.a, hit.b), (a, b));
                    witness(hit.contact, corner, normal, -0.125);
                }
            }
            // Four 100 N springs support the box without a spurious couple.
            world.step(0.001).unwrap();
            let load = world.contact_load(b).unwrap();
            near(load.force, 400. * normal);
            near(load.torque, Vec3::ZERO);
            near(
                world.contact_load(a).unwrap().torque,
                center.cross(-load.force),
            );
        }
    }
}

#[test]
fn lateral_contacts_follow_the_rotating_sheet_at_both_ends() {
    let center = Vec3::new(2., -3., 5.);
    let q = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.87);
    let axis = q.rotate(Vec3::X);
    let spin = q.rotate(Vec3::Y);
    let horizontal = q * Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
    for side in [-1., 1.] {
        let normal = side * q.rotate(Vec3::Z);
        let position = center + 0.375 * normal;
        for mut roller in [
            Body::capsule(2., position, 0.5, 1.).unwrap(),
            Body::cylinder(2., position, 0.5, 1.).unwrap(),
        ] {
            let mut world = System::default();
            world.set_spring_damper();
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            world.contact_stiffness = 800.;
            world.contact_damping = 20.;
            let mut plate = surface(SHEET);
            plate.fixed = false;
            plate.position = center;
            plate.orientation = q;
            plate.velocity = 0.5 * normal;
            plate.angular_velocity = spin;
            // A sharp cylinder: no Bullet rounding.
            roller.mesh_cylinder_margin = 0.;
            roller.orientation = horizontal;
            roller.velocity = -0.5 * normal;
            let b = world.add_body(roller);
            let a = world.add_body(plate);
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 2, "{hits:?}");
            for x in [-0.5, 0.5] {
                let point = center + x * axis;
                let hit = hits
                    .iter()
                    .find(|h| (h.contact.point_a - point).norm() < 1e-8)
                    .unwrap();
                assert_eq!((hit.a, hit.b), (a, b));
                witness(hit.contact, point, normal, -0.125);
            }
            // Both springs contribute 100 N. Rotation gives approach speeds
            // of 0.5 and 1.5 m/s, so damping contributes 10 and 30 N.
            world.step(0.001).unwrap();
            let top = world.contact_load(b).unwrap();
            let base = world.contact_load(a).unwrap();
            near(top.force, 240. * normal);
            near(top.torque, 10. * spin);
            near(base.force, -top.force);
            near(base.torque, -top.torque);
            near(world.body(a).unwrap().velocity, 0.44 * normal);
            near(world.body(b).unwrap().velocity, -0.38 * normal);
        }
    }
}

#[test]
fn cylinder_end_and_zero_length_capsule_rebound_from_a_moving_mesh() {
    let dt = 0.001;
    for side in [-1., 1.] {
        let normal = side * Vec3::Z;
        let center = 0.5 * normal;
        for (mut body, count) in [
            (Body::cylinder(2., center, 0.5, 1.).unwrap(), 4),
            (Body::capsule(2., center, 0.5, 0.).unwrap(), 1),
        ] {
            let mut world = System::default();
            world.set_spring_damper();
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            assert!(world.set_nsc(Some(Nsc {
                recovery: 0.,
                friction: 0.,
                restitution: 0.5,
                ..Nsc::default()
            })));
            let mut plate = surface(SHEET);
            plate.fixed = false;
            plate.velocity = normal;
            // A sharp cylinder without envelope.
            (body.mesh_cylinder_margin, body.collision_envelope) = (0., 0.);
            body.velocity = -2. * normal;
            let a = world.add_body(plate);
            let b = world.add_body(body);
            assert!(world.contacts().unwrap().is_empty());
            world.body_mut(b).unwrap().position = 0.375 * normal;
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), count, "{hits:?}");
            let mut sum = Vec3::ZERO;
            for (i, hit) in hits.iter().enumerate() {
                assert_eq!((hit.a, hit.b), (a, b));
                let p = hit.contact.point_a;
                assert!(p.z.abs() < 1e-10);
                let radius = if count == 1 { 0. } else { 0.5 };
                assert!((p.norm() - radius).abs() < 1e-9);
                assert!(hits[..i]
                    .iter()
                    .all(|h| (p - h.contact.point_a).norm() > 1e-8));
                witness(hit.contact, p, normal, -0.125);
                sum += p;
            }
            near(sum, Vec3::ZERO);
            let saved = world.checkpoint().unwrap();
            let mut copy = System::from_checkpoint(&saved).unwrap();
            for sim in [&mut world, &mut copy] {
                sim.step(dt).unwrap();
                // A 6 N·s impulse reverses half the 3 m/s closing speed
                // between the 2 kg body and the 4 kg sheet.
                let impulse = dt * sim.contact_load(b).unwrap().force;
                assert!((impulse - 6. * normal).norm() < 1e-6);
                assert!((sim.body(a).unwrap().velocity + 0.5 * normal).norm() < 1e-6);
                assert!((sim.body(b).unwrap().velocity - normal).norm() < 1e-6);
                assert!(sim.body(b).unwrap().angular_velocity.norm() < 1e-6);
            }
            assert_eq!(world.checkpoint().unwrap(), copy.checkpoint().unwrap());
        }
    }
}

#[test]
fn sliding_impact_on_the_diagonal_has_one_normal_load_and_a_friction_moment() {
    for nsc in [false, true] {
        let mut world = System::default();
        world.set_spring_damper();
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        world.contact_stiffness = 800.;
        world.contact_damping = 0.;
        assert!(world.set_friction(0.2, 0.1));
        assert!(world.set_nsc(nsc.then_some(Nsc {
            friction: 0.2,
            recovery: 0.,
            restitution: 0.,
            ..Nsc::default()
        })));
        let sheet = world.add_body(surface(SHEET));
        let center = Vec3::new(1., 1., 0.375);
        let mut impact = sphere(center);
        impact.velocity = 10. * Vec3::X - Vec3::Z;
        let ball = world.add_body(impact);
        world.step(0.01).unwrap();
        // NSC arrests the 2 kg sphere in 10 ms at the witness midpoint.
        // The penalty spring acts at each surface with 0.125 m compression.
        let force = if nsc { 200. } else { 100. } * (Vec3::Z - 0.2 * Vec3::X);
        let top = world.contact_load(ball).unwrap();
        let base = world.contact_load(sheet).unwrap();
        near(top.force, force);
        near(base.force, -force);
        let arm = if nsc { -0.4375 } else { -0.5 };
        near(top.torque, (arm * Vec3::Z).cross(force));
        let point = Vec3::new(1., 1., if nsc { -0.0625 } else { 0. });
        near(base.torque, point.cross(-force));
    }
}

#[test]
fn moving_mesh_uses_explicit_mass_and_inertia_and_replays_after_impact() {
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.contact_stiffness = 800.;
    let mut sheet = surface(SHEET);
    sheet.fixed = false;
    let id = world.add_body(sheet);
    let mut ball = sphere(Vec3::new(0.75, 0., 0.375));
    ball.fixed = true;
    world.add_body(ball);
    world.step(0.01).unwrap();
    // A downward 100 N force at x = 0.75 produces +75 N m about Y.
    let body = world.body(id).unwrap();
    near(body.velocity, -0.25 * Vec3::Z);
    near(body.angular_velocity, 0.25 * Vec3::Y);
    world.body_mut(id).unwrap().apply_force(12. * Vec3::X);
    let bytes = world.checkpoint().unwrap();
    let mut resumed = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(resumed.checkpoint().unwrap(), bytes);
    assert_eq!(resumed.contact_load(id), Some(ContactLoad::default()));
    let mesh = resumed.body(id).unwrap().mesh.as_ref().unwrap();
    assert_eq!((mesh.vertices().len(), mesh.faces().len()), (4, 2));
    for _ in 0..12 {
        world.step(0.001).unwrap();
        resumed.step(0.001).unwrap();
        assert_eq!(world.contact_load(id), resumed.contact_load(id));
        assert_eq!(world.checkpoint(), resumed.checkpoint());
    }
}

fn rejected(world: &mut System) {
    let time = world.time();
    let prior = world.contact_load(0);
    assert!(matches!(world.contacts(), Err(Error::InvalidBody)));
    assert_eq!(world.step(0.01), Err(Error::InvalidBody));
    assert_eq!(world.time(), time);
    assert_eq!(world.contact_load(0), prior);
}

#[test]
fn mesh_cannot_coexist_with_a_primitive_on_one_body() {
    for primitive in [
        sphere(Vec3::ZERO),
        Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 1., 1.)).unwrap(),
        Body::capsule(1., Vec3::ZERO, 0.5, 1.).unwrap(),
        Body::cylinder(1., Vec3::ZERO, 0.5, 1.).unwrap(),
    ] {
        let mut world = System::default();
        world.set_spring_damper();
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        let id = world.add_body(primitive);
        world.body_mut(id).unwrap().apply_force(Vec3::X);
        let before = world.checkpoint().unwrap();
        world.body_mut(id).unwrap().mesh = surface(SHEET).mesh;
        assert!(world.checkpoint().is_none());
        rejected(&mut world);
        world.body_mut(id).unwrap().mesh = None;
        assert_eq!(world.checkpoint().unwrap(), before);
    }
}

#[test]
fn unswept_mesh_pairs_do_not_block_stepping() {
    for orientation in [
        Quat::IDENTITY,
        Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2),
    ] {
        let mut partner = surface(SHEET);
        partner.fixed = false;
        partner.orientation = orientation;
        let mut world = System::default();
        world.set_spring_damper();
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        let sheet = world.add_body(surface(SHEET));
        world.body_mut(sheet).unwrap().family = 9;
        world.add_body(sphere(0.375 * Vec3::Z));
        let id = world.add_body(partner);
        world.body_mut(id).unwrap().position = 20. * Vec3::X;
        world.step(0.001).unwrap();
        assert!(world.contact_load(sheet).unwrap().force.z < 0.);
        let body = world.body_mut(id).unwrap();
        body.position = Vec3::ZERO;
        body.mask = 0;
        body.apply_force(Vec3::Y);
        let before = world.checkpoint().unwrap();
        world.body_mut(id).unwrap().mask = 1 << 9;
        assert!(world
            .contacts()
            .unwrap()
            .iter()
            .all(|h| h.a != id && h.b != id));
        world.body_mut(id).unwrap().mask = 0;
        assert_eq!(world.checkpoint().unwrap(), before);
        world.step(0.001).unwrap();
        assert!(world.body(id).unwrap().velocity.y > 0.);
    }
}

#[test]
fn swept_vertex_face_reaction_is_independent_of_body_order() {
    // Only the lowest vertex lies within the swept band. Its line of
    // action passes through the center of mass of the moving triangle.
    const TIP: &str = "v 0 0 0\nv 0 1 1\nv 1 0 1\nf 1 2 3";
    for reverse in [false, true] {
        for nsc in [false, true] {
            let mut world = System::default();
            world.set_spring_damper();
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
            world.contact_stiffness = 800.;
            world.contact_damping = 0.;
            assert!(world.set_nsc(nsc.then_some(Nsc {
                recovery: 0.,
                friction: 0.5,
                restitution: 0.,
                ..Nsc::default()
            })));
            let mut floor = surface(FACE);
            floor.mesh_sweep_radius = 0.125;
            let mut probe = surface(TIP);
            probe.mesh_sweep_radius = 0.0625;
            probe.fixed = false;
            probe.position = 0.15625 * Vec3::Z;
            probe.velocity = -Vec3::Z;
            let (base, top) = if reverse {
                let id = world.add_body(probe);
                (world.add_body(floor), id)
            } else {
                (world.add_body(floor), world.add_body(probe))
            };
            world.body_mut(top).unwrap().mask = 0;
            assert!(world.contacts().unwrap().is_empty());
            world.body_mut(top).unwrap().mask = u16::MAX;
            let contacts = world.contacts().unwrap();
            assert_eq!(contacts.len(), 1);
            assert!((contacts[0].contact.depth + 0.03125).abs() < 1e-12);
            let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            world.step(0.01).unwrap();
            replay.step(0.01).unwrap();
            let force = if nsc { 400. } else { 25. } * Vec3::Z;
            near(world.contact_load(top).unwrap().force, force);
            near(world.contact_load(base).unwrap().force, -force);
            near(world.contact_load(top).unwrap().torque, Vec3::ZERO);
            assert_eq!(world.checkpoint(), replay.checkpoint());
        }
    }
}

#[test]
fn excessive_triangle_pair_work_rejects_without_consuming_pending_loads() {
    // 65,536² overflows a 32-bit usize. No face-pair array should be allocated.
    let mesh = CollisionMesh::new(
        TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]; 65536]).unwrap(),
    )
    .unwrap();
    let mut fixed = surface(FACE);
    fixed.mesh = Some(mesh);
    fixed.mesh_sweep_radius = 0.125;
    let mut free = fixed.clone();
    free.fixed = false;
    free.position = 0.1 * Vec3::Z;
    free.apply_force(Vec3::X);
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.add_body(fixed);
    let moving = world.add_body(free);
    let before = world.checkpoint().unwrap();
    rejected(&mut world);
    assert_eq!(world.checkpoint().unwrap(), before);
    world.body_mut(moving).unwrap().mask = 0;
    world.step(0.01).unwrap();
    assert!(world.body(moving).unwrap().velocity.x > 0.);
}
