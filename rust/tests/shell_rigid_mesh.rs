//! A swept rigid triangle slides and rotates against a deformable BST shell.
use chrono_rs::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{Body, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;
const INERTIA: f64 = 0.025;

fn panel(mesh: &mut Mesh, vertices: [Vec3; 3]) {
    let ids = vertices.map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

fn scene() -> (Mesh, System, SelfContact) {
    let settings = SelfContact {
        sweep_radius: D,
        friction: 0.5,
        smc: Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Smc::default()
        },
        coefficients: SmcMaterial {
            kn: 128.,
            kt: 4096.,
            gn: 2.,
            gt: 1.,
            ..SmcMaterial::default()
        },
        ..SelfContact::default()
    };
    let mut mesh = Mesh::default();
    panel(&mut mesh, [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]);
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(settings.smc)));
    let vertices = vec![
        Vec3::new(0.125, 0.125, -0.25),
        Vec3::new(-0.125, 0.125, 0.25),
        Vec3::new(0.125, -0.125, 0.25),
    ];
    let surface = TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
    let mut body = Body::new(1., Vec3::new(-0.5, -0.375, 0.25 + D)).unwrap();
    body.mesh = Some(CollisionMesh::new(surface).unwrap());
    body.mesh_sweep_radius = D;
    body.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    body.velocity = Vec3::new(0.25, 0., -0.125);
    body.material.friction = Some(settings.friction);
    body.smc_material = settings.coefficients;
    world.add_body(body);
    (mesh, world, settings)
}

fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let node = mesh.node(i).unwrap();
        p + node.velocity * node.mass
    })
}

#[test]
fn sliding_tip_matches_chrono_and_transfers_linear_and_angular_impulses() {
    let (mut mesh, mut world, settings) = scene();
    let csv = include_str!("shell-rigid-mesh.csv");
    assert_eq!(csv.lines().count(), 256);
    let mut active = 0;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 36);
        assert_eq!(row[0], step as f64);
        let p = momentum(&mesh);
        let body = world.body(0).unwrap();
        let (velocity, spin) = (body.velocity, body.angular_velocity);
        let hits = mesh.rigid_mesh_contacts(&world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for hit in &hits {
            let c = hit.contact;
            assert_eq!((hit.body, c.faces), (0, [0, 0]));
            assert_eq!(c.effective_radius, 0.1);
            assert!((c.normal.norm() - 1.).abs() < 1e-12);
            let gap = (c.point_b - c.point_a).dot(c.normal);
            assert!(c.depth < 0. && (gap - c.depth).abs() < 1e-12);
            force += c.force;
            torque += (c.point_b - body.position).cross(c.force);
        }
        if step == 0 {
            let c = hits[0].contact;
            assert_eq!(c.point_a, Vec3::new(-0.375, -0.25, D));
            assert_eq!(c.point_b, Vec3::new(-0.375, -0.25, 0.));
            assert_eq!(c.normal, Vec3::Z);
            assert_eq!(c.depth, -D);
            // The force acts at the swept witness, D below the rigid vertex.
            assert_eq!(force, Vec3::new(-1.125, 0., 4.125));
            assert_eq!(torque, Vec3::new(0.515625, -0.19921875, 0.140625));
        }
        let count = mesh
            .step_with_rigid_meshes(&mut world, DT, settings, false)
            .unwrap();
        assert_eq!(count, hits.len());
        active += count;
        assert_eq!(mesh.time(), (step + 1) as f64 * DT);
        assert_eq!(world.time(), mesh.time());
        let body = world.body(0).unwrap();
        assert!((momentum(&mesh) - p + force * DT).norm() < 1e-12);
        assert!((body.velocity - velocity - force * DT).norm() < 1e-12);
        assert!(((body.angular_velocity - spin) * INERTIA - torque * DT).norm() < 1e-12);

        let mut column = 2;
        let mut compare = |v: Vec3, tolerance| {
            for actual in [v.x, v.y, v.z] {
                let expected = row[column];
                assert!(
                    (actual - expected).abs() <= tolerance,
                    "step {step}, field {column}, {actual} vs {expected}"
                );
                column += 1;
            }
        };
        for i in 0..3 {
            let n = mesh.node(i).unwrap();
            compare(n.position, 1e-8);
            compare(n.velocity, 1e-7);
        }
        compare(body.position, 1e-8);
        compare(body.velocity, 1e-7);
        compare(body.angular_velocity, 2e-7);
        let q = body.orientation;
        for (actual, expected) in [q.w, q.x, q.y, q.z].iter().zip(&row[29..33]) {
            assert!(
                (actual - expected).abs() < 1e-8,
                "orientation at step {step}"
            );
        }
        for (actual, expected) in [force.x, force.y, force.z].iter().zip(&row[33..]) {
            assert!((actual - expected).abs() < 1e-5, "force at step {step}");
        }
    }
    assert_eq!(active, 130);
}

#[test]
fn masks_and_reference_pose_select_only_rigid_mesh_contacts() {
    let (mut mesh, mut world, settings) = scene();
    let mut sphere = Body::new(1., Vec3::new(0.375, -0.25, 0.25)).unwrap();
    sphere.radius = 0.25;
    world.add_body(sphere);
    mesh.set_collision_filter(1, 0x7fff).unwrap();
    world.body_mut(0).unwrap().family = 15;
    assert!(mesh
        .rigid_mesh_contacts(&world, DT, settings)
        .unwrap()
        .is_empty());
    mesh.set_collision_filter(1, u16::MAX).unwrap();
    world.body_mut(0).unwrap().mask = 0xfffd;
    let v = world.body(0).unwrap().velocity;
    assert_eq!(
        mesh.step_with_rigid_meshes(&mut world, DT, settings, false)
            .unwrap(),
        0
    );
    assert_eq!(world.body(0).unwrap().velocity, v);
    world.body_mut(0).unwrap().mask = 1 << 1;
    assert_eq!(
        mesh.rigid_mesh_contacts(&world, DT, settings)
            .unwrap()
            .len(),
        1
    );
    world.body_mut(0).unwrap().reference_to_com.position = Vec3::Z;
    assert!(mesh
        .rigid_mesh_contacts(&world, DT, settings)
        .unwrap()
        .is_empty());
}

#[test]
fn optional_self_contacts_and_rigid_contacts_act_in_the_same_step() {
    for enabled in [false, true] {
        let (mut mesh, mut world, settings) = scene();
        panel(
            &mut mesh,
            [
                Vec3::new(0.375, -0.25, D),
                Vec3::new(0.625, -0.25, D + 0.5),
                Vec3::new(0.375, 0., D + 0.5),
            ],
        );
        assert_eq!(mesh.self_contacts(DT, settings).unwrap().len(), 1);
        let n = mesh
            .step_with_rigid_meshes(&mut world, DT, settings, enabled)
            .unwrap();
        assert_eq!(n, 1 + usize::from(enabled));
        let tip = (3..6).fold(Vec3::ZERO, |p, i| {
            let node = mesh.node(i).unwrap();
            p + node.velocity * node.mass
        });
        let expected = if enabled {
            Vec3::Z * (4. * DT)
        } else {
            Vec3::ZERO
        };
        assert!((tip - expected).norm() < 1e-12);
    }
}

#[test]
fn massless_node_does_not_commit_loads_or_motion() {
    let (mut mesh, mut world, settings) = scene();
    mesh.add_node(Vec3::Z, false).unwrap();
    mesh.set_load(1, Vec3::X).unwrap();
    world.body_mut(0).unwrap().apply_force(Vec3::Y);
    let prior = mesh.clone();
    let checkpoint = world.checkpoint().unwrap();
    assert_eq!(
        mesh.rigid_mesh_contacts(&world, DT, settings)
            .unwrap()
            .len(),
        1
    );
    assert_eq!(
        mesh.step_with_rigid_meshes(&mut world, DT, settings, true),
        Err(Error::MasslessNode)
    );
    assert_eq!(world.checkpoint().unwrap(), checkpoint);
    assert_eq!(mesh.time(), prior.time());
    for i in 0..mesh.node_count() {
        let (a, b) = (mesh.node(i).unwrap(), prior.node(i).unwrap());
        assert_eq!(a.position, b.position);
        assert_eq!(a.velocity, b.velocity);
        assert_eq!(a.load, b.load);
    }
}

#[test]
fn disconnected_faces_keep_local_ids_after_rigid_transform() {
    let (mut shell, mut world, settings) = scene();
    let offset = Vec3::X * 4.;
    panel(
        &mut shell,
        [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y].map(|v| v + offset),
    );
    let body = world.body_mut(0).unwrap();
    let original = body.mesh.as_ref().unwrap().vertices().to_vec();
    let mut vertices: Vec<_> = original.iter().map(|v| *v + offset).collect();
    vertices.extend(original);
    let surface = TriangleMesh::new(vertices, vec![[0, 1, 2], [3, 4, 5]]).unwrap();
    body.mesh = Some(CollisionMesh::new(surface).unwrap());
    body.fixed = true;
    let hits = shell.rigid_mesh_contacts(&world, DT, settings).unwrap();
    let mut faces: Vec<_> = hits.iter().map(|h| h.contact.faces).collect();
    faces.sort_unstable();
    assert_eq!(faces, [[0, 1], [1, 0]]);
    for hit in hits {
        assert_eq!(hit.contact.force, Vec3::Z * 4.);
        assert_eq!(
            hit.contact.point_b,
            Vec3::new(-0.375, -0.25, 0.) + offset * hit.contact.faces[0] as f64
        );
    }
    assert_eq!(
        shell
            .step_with_rigid_meshes(&mut world, DT, settings, false)
            .unwrap(),
        2
    );
    assert!((momentum(&shell) + Vec3::Z * (8. * DT)).norm() < 1e-12);
}
