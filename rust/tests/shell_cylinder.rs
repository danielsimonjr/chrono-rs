//! Motion and contact impulses of cylinders and capsules on a swept BST shell.
#[path = "common/shell_primitive.rs"]
mod shell_primitive;
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode},
    shell::Mesh,
};
use shell_primitive::{filtered_group, replay, replay_with_witnesses, rollback, MARGIN, SWEEP};

const CORE: f64 = 0.125 - MARGIN;

fn cylinder(margin: f64) -> Body {
    // Axis (4/5, 0, 3/5). Both core dimensions shrink by the rim radius.
    let z = (0.125 - margin) * (7. / 5.) + margin;
    let mut body = Body::cylinder(1., Vec3::Z * z, 0.125, 0.25).unwrap();
    body.mesh_cylinder_margin = margin;
    body.orientation = Quat::new(2., 0., 1., 0.).normalized();
    body
}

fn aligned_cylinder(orientation: Quat) -> Body {
    let mut body = cylinder(MARGIN);
    body.position.z = 0.125;
    body.orientation = orientation;
    body
}

#[test]
fn tilted_cylinder_matches_chrono_and_transfers_both_impulses() {
    let body = cylinder(MARGIN);
    let (orientation, center) = (body.orientation, body.position);
    let hit = replay(
        body,
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder.csv"),
        154..162,
    );
    // Bullet's witness lies on a chord across the rounded lower rim.
    let local = orientation.conjugate().rotate(hit.point_b - center);
    let radial = local.x.hypot(local.y) - CORE;
    let axial = -local.z - CORE;
    assert!(radial > 0. && axial > 0. && radial.hypot(axial) < MARGIN);
    assert!(hit.normal.z > 0.999 && hit.force.z > 4.);
}

#[test]
fn upright_cylinder_keeps_the_witness_on_the_bottom_cap() {
    replay_with_witnesses(
        aligned_cylinder(Quat::IDENTITY),
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-cap.csv"),
        160..168,
        6e-9,
        |step, p| {
            let radius = p.x.hypot(p.y);
            assert!((p.z + 0.125).abs() < 3e-8 && radius < CORE, "step {step}");
            // The support point moves out and back without reaching the rim.
            match step {
                8 | 11 => assert!(radius < 0.03),
                9 | 10 => assert!(radius > 0.1),
                _ => {}
            }
        },
    );
}

#[test]
fn tipping_cylinder_crosses_the_cap_and_reaches_the_opposite_rim() {
    let mut body = aligned_cylinder(Quat::IDENTITY);
    body.angular_velocity = Vec3::Y;
    replay_with_witnesses(
        body,
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-tip.csv"),
        154..162,
        6e-9,
        |step, p| {
            // The first rim carries load. The opposite rim is reached after unloading.
            let rim = matches!(step, 4..=133 | 156..=159);
            assert!(p.z < -CORE, "step {step}");
            assert_eq!(p.x.hypot(p.y) > CORE, rim, "step {step}");
            assert_eq!(p.x < 0., step >= 145, "step {step}");
        },
    );
}

#[test]
fn horizontal_cylinder_alternates_between_the_barrel_and_both_rims() {
    let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
    replay_with_witnesses(
        aligned_cylinder(rotation),
        Mesh::cylinder_contacts,
        include_str!("shell-cylinder-side.csv"),
        160..168,
        6e-9,
        |step, p| {
            assert!((p.x.hypot(p.y) - 0.125).abs() < 3.2e-5, "step {step}");
            // The last unloaded witness is on the opposite rim.
            let lower = matches!(
                step,
                12 | 14 | 29..=30 | 42..=43 | 59..=61 | 84..=86 | 109..=110
            );
            assert_eq!(p.z < -CORE, lower, "step {step}");
            assert_eq!(p.z > CORE, step == 167, "step {step}");
        },
    );
}

#[test]
fn sharp_rim_preserves_face_and_body_ids_through_filtering() {
    let hit = filtered_group(cylinder(MARGIN), cylinder(0.), Mesh::cylinder_contacts);
    let foot = Vec3::X * (4. - 1. / 40.);
    assert!((hit.point_b - foot).norm() < 1e-10);
    assert!((hit.depth + SWEEP).abs() < 1e-10);
}

#[test]
fn last_shell_failure_rolls_back_the_cylinder() {
    rollback(cylinder(MARGIN));
}

fn replay_bending_panel<const N: usize>(
    csv: &str,
    body: Body,
    starts: [(f64, f64, f64); N],
    unloaded: [[usize; 2]; N],
) -> usize {
    use chrono_rs::{shell::BendingModel, shell_material::Material};
    use shell_primitive::{momentum, rigid_world, DT, INERTIA};
    let capsule = body.capsule.is_some();
    let (mut world, settings) = rigid_world(body);
    let query = if capsule {
        // Use Bullet's per-face witnesses for the cap near the shared edge.
        world.mesh_contact_mode = MeshContactMode::Scalar;
        Mesh::capsule_contacts
    } else {
        Mesh::cylinder_contacts
    };
    for (id, (x, y, speed)) in starts.into_iter().enumerate() {
        if id != 0 {
            assert_eq!(world.add_body(world.body(0).unwrap().clone()), id);
        }
        let body = world.body_mut(id).unwrap();
        body.position.x = x;
        body.position.y = y;
        body.velocity.x = speed;
    }
    let initial_momentum = world
        .bodies()
        .iter()
        .fold(Vec3::ZERO, |p, b| p + b.velocity);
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
    assert_eq!(csv.lines().count(), 256);
    let mut total = 0;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 26 + 26 * N);
        assert_eq!(row[0], step as f64);
        let hits = query(&mesh, &world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let before: [_; N] = std::array::from_fn(|id| {
            let b = world.body(id).unwrap();
            (b.velocity, b.angular_velocity)
        });
        let p = momentum(&mesh);
        let mut mask = [0u8; N];
        let mut force = [Vec3::ZERO; N];
        let mut torque = [Vec3::ZERO; N];
        let mut faces = [[[Vec3::ZERO; 2]; 2]; N];
        for hit in &hits {
            let (id, face) = (hit.body, hit.face);
            assert!(id < N && face < 2);
            assert_eq!(hit.force == Vec3::ZERO, step >= unloaded[id][face]);
            let gap = (hit.point_b - hit.point_a).dot(hit.normal);
            // Two f32 spacings at the 1/32 m sweep radius.
            assert!(
                hit.depth < 0. && (gap - hit.depth).abs() < f64::from(f32::EPSILON) * SWEEP * 2.
            );
            assert_eq!(mask[id] & (1 << face), 0);
            mask[id] |= 1 << face;
            faces[id][face] = [hit.force, hit.point_b];
            force[id] += hit.force;
            let arm = hit.point_b - world.body(id).unwrap().position;
            torque[id] += arm.cross(hit.force);
        }
        let count = mesh
            .step_with_rigid_bodies(&mut world, DT, settings, false)
            .unwrap();
        assert_eq!(count, hits.len());
        total += count;
        let shell_momentum = momentum(&mesh);
        let net = force.iter().fold(Vec3::ZERO, |sum, f| sum + *f);
        assert!((shell_momentum - p + net * DT).norm() < 1e-12);
        let compare = |column: usize, value: Vec3| {
            for (i, x) in [value.x, value.y, value.z].into_iter().enumerate() {
                let expected = row[column + i];
                assert!(
                    (x - expected).abs() < 1e-10,
                    "step {step}, field {}, {x} vs {expected}",
                    column + i
                );
            }
        };
        for i in 0..4 {
            let node = mesh.node(i).unwrap();
            compare(2 + 6 * i, node.position);
            compare(5 + 6 * i, node.velocity);
        }
        // After the four nodes, each body has a 26-column state and face block.
        let mut combined = shell_momentum;
        for (id, body) in world.bodies().iter().enumerate() {
            let (v, w) = before[id];
            assert!((body.velocity - v - force[id] * DT).norm() < 1e-12);
            assert!(((body.angular_velocity - w) * INERTIA - torque[id] * DT).norm() < 1e-12);
            combined += body.velocity; // Unit masses.
            let base = 26 + 26 * id;
            compare(base, body.position);
            if capsule {
                // The center crosses the diagonal while both faces still carry load.
                assert_eq!(body.position.x >= body.position.y, step >= 81);
            }
            compare(base + 3, body.velocity);
            compare(base + 6, body.angular_velocity);
            let q = body.orientation;
            for (i, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
                assert!((x - row[base + 9 + i]).abs() < 1e-10);
            }
            assert_eq!(
                f64::from(mask[id]),
                row[base + 13],
                "step {step}, body {id}"
            );
            for (i, [load, point]) in faces[id].into_iter().enumerate() {
                compare(base + 14 + 6 * i, load);
                compare(base + 17 + 6 * i, point);
            }
        }
        assert!((combined - initial_momentum).norm() < 1e-12);
    }
    total
}

fn horizontal_cylinder() -> Body {
    aligned_cylinder(Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2))
}

#[test]
fn upright_capsule_crosses_the_shared_edge_of_a_bending_panel() {
    let count = replay_bending_panel(
        include_str!("shell-capsule-seam.csv"),
        Body::capsule(1., Vec3::Z * 0.25, 0.125, 0.25).unwrap(),
        [(-1. / 64., 0., 0.25)],
        [[108, 108]],
    );
    // Both faces retain unloaded witnesses for eight more steps.
    assert_eq!(count, 2 * 116);
}

#[test]
fn horizontal_cylinder_loads_both_faces_of_a_bending_panel() {
    let count = replay_bending_panel(
        include_str!("shell-cylinder-pair.csv"),
        horizontal_cylinder(),
        [(0., 0., 0.25)],
        [[109, 108]],
    );
    assert_eq!(count, 233);
}

#[test]
fn two_cylinders_transfer_impulses_to_both_faces_of_one_panel() {
    let count = replay_bending_panel(
        include_str!("shell-cylinder-two.csv"),
        horizontal_cylinder(),
        [(-0.25, -0.25, 0.25), (0.25, 0.25, -0.25)],
        [[106, 105], [105, 106]],
    );
    assert_eq!(count, 454);
}
