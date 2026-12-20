//! Two separately suspended XYZ faces on a free two-triangle floor.
//! Reference from src/tests/rust/fea-bullet-mobile-patches.sh.
use chrono_rs::{
    fea::{Mesh, Projection, RigidHistory, RigidMesh},
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 2] = [[0, 1, 2], [3, 4, 5]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];
const ENVELOPES: [f64; 2] = [1. / 64., 1. / 128.];
const LOAD_TOLERANCE: f64 = 4e-12;

fn scene() -> (Mesh, RigidMesh) {
    let floor = RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.),
            Vec3::new(1.125, -1., 0.),
            Vec3::new(-1., 1.125, 0.),
            Vec3::new(1.125, 1.125, 0.),
        ],
        faces: vec![[0, 1, 2], [1, 3, 2]],
        mass: 8.,
        inertia: Vec3::new(2., 2., 2.),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
    let mut mesh = Mesh::new(Vec3::ZERO);
    for start in [
        Vec3::new(-0.375, 0.375, 0.125),
        Vec3::new(0.375, -0.375, 0.125 + 1. / 32.),
    ] {
        for offset in [Vec3::ZERO, Vec3::X / 4., Vec3::Y / 4.] {
            mesh.add_node(start + offset, false).unwrap();
        }
    }
    for id in 0..6 {
        let point = mesh.node(id).unwrap().position;
        let fixed = mesh.add_node(point + Vec3::Z, true).unwrap();
        mesh.add_bar(id, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    (mesh, floor)
}

fn settings() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

#[test]
fn both_patches_match_chrono_callback_order_and_coupled_motion() {
    let mut rows = include_str!("fea-bullet-mobile-patches.csv").lines();
    for mu in [0., 0.5] {
        let (mut mesh, mut floor) = scene();
        let mut history = RigidHistory::default();
        let mut contacts = 0;
        let mut loaded = 0;
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row[..3], [mu, step as f64, step as f64 * DT]);
            let check = |column: usize, value: f64, tolerance| {
                let expected = row[column];
                assert!(
                    (value - expected).abs() < tolerance,
                    "friction {mu}, step {step}, column {column}, {value} vs {expected}"
                );
            };
            let vector = |column: usize, v: Vec3, tolerance| {
                for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    check(column + i, x, tolerance);
                }
            };
            let lift = match step {
                1..=4 => -8.,
                5..=17 => 24.,
                _ => -20.,
            };
            for id in 0..6 {
                let z = if id < 3 { lift } else { -12. };
                mesh.set_load(id, Vec3::new(1., 0., z)).unwrap();
            }
            let incoming = floor.clone();
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let hits = mesh
                .step_rigid_mesh_tracked(
                    DT,
                    &mut floor,
                    &FACES,
                    RADII,
                    ENVELOPES,
                    mu,
                    0.,
                    0.1,
                    settings(),
                    &mut history,
                )
                .unwrap();
            assert_eq!(mesh.time(), row[2]);
            assert_eq!(hits.len() as f64, row[39], "friction {mu}, step {step}");
            contacts += hits.len();
            let end = 40 + hits.len() * 14;
            assert_eq!(row.len(), end + 19);
            let mut loads = [Vec3::ZERO; 2];
            let mut torque = Vec3::ZERO;
            let mut incoming_torque = Vec3::ZERO;
            for (i, hit) in hits.iter().enumerate() {
                let base = 40 + 14 * i;
                let side = FACES.iter().position(|&f| f == hit.face).unwrap();
                assert_eq!(
                    side as f64, row[base],
                    "friction {mu}, step {step}, hit {i}"
                );
                // After patch 0 lifts and returns, patch 1 gets the first
                // three constraint blocks. Both patches carry load on step 45.
                if step == 14 {
                    assert_eq!(side, i / 3);
                } else if step == 45 {
                    assert_eq!(side, 1 - i / 3);
                }
                let arm = hit.point_a - incoming.position;
                let local = incoming.rotation.conjugate().rotate(arm);
                assert_eq!(hit.rigid_face, usize::from(local.x + local.y > 0.125));
                vector(base + 8, hit.point_a, 1e-13);
                vector(base + 11, hit.point_b, 1e-13);
                check(base + 4, hit.distance, 1e-13);
                vector(base + 5, hit.normal, 1e-13);
                vector(base + 1, hit.force, LOAD_TOLERANCE);
                let normal = hit.force.dot(hit.normal);
                assert!(normal >= 0.);
                assert_eq!(
                    normal > 0.,
                    row[base + 1..base + 4].iter().any(|&x| x != 0.)
                );
                loaded += usize::from(normal > 0.);
                assert!((hit.force - hit.normal * normal).norm() <= mu * normal + 1e-12);
                loads[side] += hit.force;
                // Reported torque uses the updated COM. The solver uses
                // the incoming lever arm and body-local angular velocity.
                torque -= (hit.point_a - floor.position).cross(hit.force);
                incoming_torque -= arm.cross(hit.force);
            }
            if step == 45 {
                assert!(loads.iter().all(|f| f.z > 0.));
            }
            let mut nodal_impulse = [Vec3::ZERO; 2];
            for id in 0..6 {
                let node = mesh.node(id).unwrap();
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
                nodal_impulse[id / 3] +=
                    (node.velocity - free.node(id).unwrap().velocity) * node.mass;
            }
            for (impulse, load) in nodal_impulse.into_iter().zip(loads) {
                assert!((impulse - load * DT).norm() < 1e-13);
            }
            let force = -loads[0] - loads[1];
            vector(end, force, LOAD_TOLERANCE);
            vector(end + 3, torque, LOAD_TOLERANCE);
            vector(end + 6, floor.position, 1e-13);
            check(end + 9, floor.rotation.w, 1e-13);
            vector(end + 10, floor.rotation.vector(), 1e-13);
            vector(end + 13, floor.velocity, 1e-13);
            vector(end + 16, floor.angular_velocity, 1e-13);
            let dp = (floor.velocity - incoming.velocity) * floor.mass;
            let dl = (floor.angular_velocity - incoming.angular_velocity) * 2.;
            let local = incoming.rotation.conjugate().rotate(incoming_torque);
            assert!((dp - force * DT).norm() < 1e-13);
            assert!((dl - local * DT).norm() < 1e-13);
        }
        assert_eq!(
            (contacts, loaded),
            if mu == 0. { (268, 95) } else { (266, 100) }
        );
    }
    assert!(rows.next().is_none());
}
