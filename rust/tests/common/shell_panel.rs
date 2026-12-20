//! Two-face bending panel fixtures from src/tests/rust/shell-cylinder-pair.sh.
use super::shell_primitive::{momentum, rigid_world, DT, INERTIA, SWEEP};
use chrono_rs::{
    math::Vec3,
    physics::{Body, MeshContactMode},
    shell::{BendingModel, Mesh},
    shell_material::Material,
};

/// Each start supplies a horizontal position (x, y) and a signed X velocity.
/// Unloading steps are indexed by body and then panel face.
pub fn replay_bending_panel<const N: usize>(
    csv: &str,
    body: Body,
    starts: [(f64, f64, f64); N],
    unloaded: [[usize; 2]; N],
) -> usize {
    let (mut world, settings) = rigid_world(body);
    let primitive = world.body(0).unwrap();
    let query = if primitive.capsule.is_some() {
        // Use Bullet's per-face witnesses for the cap near the shared edge.
        world.mesh_contact_mode = MeshContactMode::Scalar;
        Mesh::capsule_contacts
    } else if primitive.cuboid.is_some() {
        Mesh::box_contacts
    } else {
        assert!(primitive.cylinder.is_some());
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
            if body.capsule.is_some() {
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
