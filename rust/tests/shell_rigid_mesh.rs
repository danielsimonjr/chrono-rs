//! Swept rigid triangles sliding and rotating against deformable BST shells.
#[path = "common/shell_panel.rs"]
pub mod shell_panel;
#[path = "common/shell_primitive.rs"]
pub mod shell_primitive;
use chrono_rs::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{Body, MeshContactMode, System},
    shell::{BendingModel, Error, Mesh, SelfContact, ShellContact, SphereContact},
    shell_material::Material,
    surface::TriangleMesh,
};

use shell_primitive::{momentum, rigid_world, DT, INERTIA, SWEEP as D};

fn panel(mesh: &mut Mesh, vertices: [Vec3; 3]) {
    let ids = vertices.map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

const TIP: [Vec3; 3] = [
    Vec3::new(0.125, 0.125, -0.25),
    Vec3::new(-0.125, 0.125, 0.25),
    Vec3::new(0.125, -0.125, 0.25),
];

fn mesh_body(surface: TriangleMesh, center: Vec3) -> Body {
    let mut body = Body::new(1., center).unwrap();
    body.mesh = Some(CollisionMesh::new(surface).unwrap());
    body.mesh_sweep_radius = D;
    body
}

fn scene() -> (Mesh, System, SelfContact) {
    let mut mesh = Mesh::default();
    panel(&mut mesh, [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]);
    let surface = TriangleMesh::new(TIP.to_vec(), vec![[0, 1, 2]]).unwrap();
    let (world, settings) = rigid_world(mesh_body(surface, Vec3::new(-0.5, -0.375, 0.25 + D)));
    (mesh, world, settings)
}

// Scalar mode mirrors Bullet's f32 rounding. In geometric mode the f64
// witnesses change the lever arms and the differences accumulate in the spin.
fn reference_tolerance(mode: MeshContactMode, geometric: f64) -> f64 {
    if mode == MeshContactMode::Scalar {
        1e-11
    } else {
        geometric
    }
}

fn check_contact(mode: MeshContactMode, c: ShellContact) {
    assert_eq!(c.effective_radius, 0.1);
    assert!((c.normal.norm() - 1.).abs() < 1e-12);
    // The scalar depth and the two world-space witnesses round independently.
    let tolerance = if mode == MeshContactMode::Scalar {
        3e-9
    } else {
        1e-12
    };
    let gap = (c.point_b - c.point_a).dot(c.normal);
    assert!(c.depth < 0. && (gap - c.depth).abs() < tolerance);
}

#[test]
fn sliding_tip_matches_chrono_and_transfers_linear_and_angular_impulses() {
    replay_sliding_tip(MeshContactMode::Auto);
}

#[test]
fn scalar_sliding_tip_matches_chrono() {
    replay_sliding_tip(MeshContactMode::Scalar);
}

fn replay_sliding_tip(mode: MeshContactMode) {
    let (mut mesh, mut world, settings) = scene();
    world.mesh_contact_mode = mode;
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
            check_contact(mode, c);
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
        let mut compare = |v: Vec3, geometric| {
            let tolerance = reference_tolerance(mode, geometric);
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
                (actual - expected).abs() < reference_tolerance(mode, 1e-8),
                "orientation at step {step}"
            );
        }
        for (actual, expected) in [force.x, force.y, force.z].iter().zip(&row[33..]) {
            assert!(
                (actual - expected).abs() < reference_tolerance(mode, 1e-5),
                "force at step {step}"
            );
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

#[test]
fn both_rigid_tips_load_the_bending_panel_independently_of_face_order() {
    check_face_order(MeshContactMode::Auto);
}

#[test]
fn scalar_two_tips_match_chrono_in_both_face_orders() {
    check_face_order(MeshContactMode::Scalar);
}

fn check_face_order(mode: MeshContactMode) {
    let original = replay_two_tips(mode, false);
    let reversed = replay_two_tips(mode, true);
    assert_eq!(original, reversed);
}

fn replay_two_tips(mode: MeshContactMode, reverse: bool) -> Vec<[Vec3; 2]> {
    let mut mesh = Mesh::default();
    mesh.set_bending_model(BendingModel::Chrono);
    let [a, b, c, d] = [
        -Vec3::X - Vec3::Y,
        Vec3::X - Vec3::Y,
        Vec3::X + Vec3::Y,
        Vec3::Y - Vec3::X,
    ]
    .map(|p| mesh.add_node(p, false).unwrap());
    for face in [[a, b, c], [a, c, d]] {
        mesh.add_triangle(face, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
    }
    let first = TIP.map(|p| p + Vec3::new(0.125, -0.375, 0.));
    let second = first.map(|p| Vec3::new(-p.x, -p.y, p.z));
    let mut faces = vec![[0, 1, 2], [3, 4, 5]];
    if reverse {
        faces.reverse();
    }
    let surface = TriangleMesh::new([first, second].concat(), faces).unwrap();
    let (mut world, settings) = rigid_world(mesh_body(surface, Vec3::Z * (0.25 + D)));
    world.mesh_contact_mode = mode;
    // Reconstruct the rigid vertex in f64 even when Bullet transforms it in f32.
    let tip_tolerance = if mode == MeshContactMode::Scalar {
        1e-7
    } else {
        1e-12
    };
    let initial_momentum = world.body(0).unwrap().velocity;
    let mut loads = Vec::new();
    let csv = include_str!("shell-mesh-seam.csv");
    assert_eq!(csv.lines().count(), 256);
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 52);
        assert_eq!(row[0], step as f64);
        let hits = mesh.rigid_mesh_contacts(&world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let body = world.body(0).unwrap();
        let (v, w) = (body.velocity, body.angular_velocity);
        let p = momentum(&mesh);
        let mut mask = 0u8;
        let mut force = [Vec3::ZERO; 2];
        let mut point = [Vec3::ZERO; 2];
        let mut torque = Vec3::ZERO;
        for hit in &hits {
            let c = hit.contact;
            let [face, rigid] = c.faces;
            assert_eq!(hit.body, 0);
            assert!(face < 2);
            assert_eq!(rigid, if reverse { 1 - face } else { face });
            assert_eq!(mask & (1 << face), 0);
            mask |= 1 << face;
            check_contact(mode, c);
            let tip = body.position + body.orientation.rotate([first[0], second[0]][face]);
            assert!((tip - c.normal * D - c.point_b).norm() < tip_tolerance);
            assert_eq!(c.force == Vec3::ZERO, step >= [115, 101][face]);
            if step == 0 {
                assert_eq!(c.force, Vec3::new(-1.125, 0., 4.125));
            }
            force[face] = c.force;
            point[face] = c.point_b;
            torque += (c.point_b - body.position).cross(c.force);
        }
        // Each pair keeps a zero-force witness for eight steps after unloading.
        assert_eq!(
            mask,
            match step {
                0..=108 => 3,
                109..=122 => 1,
                _ => 0,
            }
        );
        assert_eq!(f64::from(mask), row[39]);
        loads.push(force);
        let count = mesh
            .step_with_rigid_meshes(&mut world, DT, settings, false)
            .unwrap();
        assert_eq!(count, hits.len());
        assert_eq!(world.time(), mesh.time());
        let body = world.body(0).unwrap();
        let impulse = DT * (force[0] + force[1]);
        let shell_momentum = momentum(&mesh);
        assert!((shell_momentum - p + impulse).norm() < 1e-12);
        assert!((body.velocity - v - impulse).norm() < 1e-12);
        assert!((shell_momentum + body.velocity - initial_momentum).norm() < 1e-12);
        assert!((INERTIA * (body.angular_velocity - w) - DT * torque).norm() < 1e-12);
        let check = |column: usize, value: f64, tolerance: f64| {
            let expected = row[column];
            assert!(
                (value - expected).abs() < reference_tolerance(mode, tolerance),
                "step {step} field {column}, {value} vs {expected}"
            );
        };
        let vector = |column, value: Vec3, tolerance| {
            for (i, x) in [value.x, value.y, value.z].into_iter().enumerate() {
                check(column + i, x, tolerance);
            }
        };
        for i in 0..4 {
            let node = mesh.node(i).unwrap();
            vector(2 + i * 6, node.position, 1e-8);
            vector(5 + i * 6, node.velocity, 1e-7);
        }
        vector(26, body.position, 1e-8);
        vector(29, body.velocity, 1e-7);
        vector(32, body.angular_velocity, 3e-7);
        let q = body.orientation;
        for (i, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
            check(35 + i, x, 1e-8);
        }
        for i in 0..2 {
            vector(40 + i * 6, force[i], 1e-5);
            vector(43 + i * 6, point[i], 1e-7);
        }
    }
    loads
}

fn impact_surface(side: f64) -> TriangleMesh {
    let tip = [
        Vec3::new(side * 0.25, -side * 0.25, -0.25),
        Vec3::new(side * 0.125, -side * 0.25, 0.25),
        Vec3::new(side * 0.25, -side * 0.5, 0.25),
    ];
    // These vertical triangles face one another above the shared panel.
    let wall = if side < 0. {
        [
            Vec3::new(0., -0.25, 0.),
            Vec3::new(0., 0.25, 0.),
            Vec3::Z * 0.375,
        ]
    } else {
        [
            Vec3::new(0., -0.0625, 0.0625),
            Vec3::Z * 0.1875,
            Vec3::new(0., 0.0625, 0.0625),
        ]
    };
    TriangleMesh::new([tip, wall].concat(), vec![[0, 1, 2], [3, 4, 5]]).unwrap()
}

fn impact_tips(
    mesh: &Mesh,
    world: &System,
    dt: f64,
    settings: SelfContact,
) -> Result<Vec<SphereContact>, Error> {
    Ok(mesh
        .rigid_mesh_contacts(world, dt, settings)?
        .into_iter()
        .map(|hit| {
            let c = hit.contact;
            check_contact(world.mesh_contact_mode, c);
            // Face 0 is the downward tip on each rigid body.
            assert_eq!(c.faces, [1 - hit.body, 0]);
            SphereContact {
                body: hit.body,
                face: c.faces[0],
                point_a: c.point_a,
                point_b: c.point_b,
                normal: c.normal,
                depth: c.depth,
                effective_radius: c.effective_radius,
                force: c.force,
            }
        })
        .collect())
}

#[test]
fn colliding_meshes_exchange_impulses_while_loading_the_panel() {
    let x = 5. / 128.;
    let left = mesh_body(impact_surface(-1.), Vec3::new(-x, 0., 9. / 32.));
    let (mut world, settings) = rigid_world(left);
    let mut right = world.body(0).unwrap().clone();
    right.position.x = x;
    right.velocity.x = -0.25;
    right.mesh = Some(CollisionMesh::new(impact_surface(1.)).unwrap());
    assert_eq!(world.add_body(right), 1);
    let counts = shell_panel::replay_world(
        include_str!("shell-mesh-impact.csv"),
        world,
        settings,
        [[0, 135], [153, 0]],
        true,
        impact_tips,
    );
    assert_eq!(counts, (304, 290));
}
