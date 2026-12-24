//! Two-face bending panel fixtures from src/tests/rust/shell-cylinder-pair.sh.
use super::shell_primitive::{momentum, rigid_world, DT, INERTIA, SWEEP};
use chrono_rs::{
    math::Vec3,
    physics::{Body, MeshContactMode, System},
    shell::{BendingModel, Error, Mesh, SelfContact, SphereContact},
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
    let (shell, rigid) = replay_panel(csv, body, starts, unloaded, false);
    assert_eq!(rigid, 0);
    shell
}

/// The impact fixture appends direct rigid contact counts and loads to each row.
pub fn replay_panel<const N: usize>(
    csv: &str,
    body: Body,
    starts: [(f64, f64, f64); N],
    unloaded: [[usize; 2]; N],
    impact: bool,
) -> (usize, usize) {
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
    replay_world(csv, world, settings, unloaded, impact, query)
}

type Query = fn(&Mesh, &System, f64, SelfContact) -> Result<Vec<SphereContact>, Error>;

/// Replay a configured world with one witness per body on each shell face.
pub fn replay_world<const N: usize>(
    csv: &str,
    mut world: System,
    settings: SelfContact,
    unloaded: [[usize; 2]; N],
    impact: bool,
    query: Query,
) -> (usize, usize) {
    assert_eq!(world.bodies().len(), N);
    if impact {
        world.mesh_contact_mode = MeshContactMode::Scalar;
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
    let mut rigid_total = 0;
    let rigid_start = 26 + 26 * N;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), rigid_start + if impact { 1 + 6 * N } else { 0 });
        assert_eq!(row[0], step as f64);
        if impact && step == 80 {
            // Resume with the same panel and an active multi-point manifold.
            assert!(row[rigid_start] > 1.);
            let saved = world.checkpoint().unwrap();
            world = chrono_rs::physics::System::from_checkpoint(&saved).unwrap();
            assert_eq!(world.checkpoint().unwrap(), saved);
        }
        let hits = query(&mesh, &world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let rigid = world.contacts().unwrap();
        let expected = if impact { row[rigid_start] } else { 0. };
        assert_eq!(
            rigid.len() as f64,
            expected,
            "rigid contacts at step {step}"
        );
        assert!(rigid.iter().all(|hit| hit.contact.depth < 0.));
        rigid_total += rigid.len();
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
            assert_eq!(
                hit.force == Vec3::ZERO,
                step >= unloaded[id][face],
                "step {step}, body {id}, face {face}"
            );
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
        let tolerance = if impact { 1e-11 } else { 1e-10 };
        let compare = |column: usize, value: Vec3| {
            for (i, x) in [value.x, value.y, value.z].into_iter().enumerate() {
                let expected = row[column + i];
                assert!(
                    (x - expected).abs() < tolerance,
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
            if impact {
                // The SMC load excludes the shell forces already applied at
                // the two face witnesses. Both torques use the pre-step COM.
                let load = world.contact_load(id).unwrap();
                let base = rigid_start + 1 + 6 * id;
                compare(base, load.force);
                compare(base + 3, load.torque);
                if row[base..base + 6].iter().all(|x| *x == 0.) {
                    assert_eq!(load.force, Vec3::ZERO);
                    assert_eq!(load.torque, Vec3::ZERO);
                }
                force[id] += load.force;
                torque[id] += load.torque;
            }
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
                assert!((x - row[base + 9 + i]).abs() < tolerance);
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
    (total, rigid_total)
}
