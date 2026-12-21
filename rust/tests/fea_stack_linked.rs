//! ChLinkNodeNode and moving rigid contacts share the same four PSOR sweeps.
//! References from fea-bullet-stack.sh --linked, --resistance-linked, --point-mass and --live-mass.
use chrono_rs::{
    fea::{
        Mesh, Projection, RigidMesh, RigidTriangleHistory, SurfaceCompliance, SurfaceMaterial,
        SurfaceResistance,
    },
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;

#[derive(Clone, Copy, PartialEq)]
enum Case {
    Linked,
    Resistance,
    PointMass,
    LiveMass,
}

fn scene(case: Case) -> (Mesh, [RigidMesh; 2]) {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let origin = Vec3::Z * 0.125;
    for offset in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25] {
        mesh.add_node(origin + offset, false).unwrap();
    }
    for id in [0, 1, 2, 6] {
        if id == 6 {
            if matches!(case, Case::PointMass | Case::LiveMass) {
                assert_eq!(mesh.add_node_with_mass(origin, false, 2.).unwrap(), id);
                continue;
            }
            // Same initial state and bar as node 0, but no direct load or contact.
            assert_eq!(mesh.add_node(origin, false).unwrap(), id);
        }
        let point = mesh.node(id).unwrap().position;
        let anchor = mesh.add_node(point + Vec3::Z, true).unwrap();
        mesh.add_bar(id, anchor, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    let support = |scale: f64, z: f64, mass: f64, inertia: f64| RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.) * scale,
            Vec3::new(2., -1., 0.) * scale,
            Vec3::new(-1., 2., 0.) * scale,
        ],
        faces: vec![[0, 1, 2]],
        mass,
        inertia: Vec3::new(inertia, inertia, inertia),
        position: Vec3::Z * z,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
    (
        mesh,
        [support(2., -3. / 16., 8., 2.), support(1., 0., 12., 4.)],
    )
}

#[test]
fn linked_patch_matches_chrono_motion_contacts_and_reactions() {
    replay(include_str!("fea-bullet-stack-linked.csv"), Case::Linked);
}

#[test]
fn linked_patch_matches_chrono_with_rolling_and_spinning_contacts() {
    replay(
        include_str!("fea-bullet-stack-resistance-linked.csv"),
        Case::Resistance,
    );
}

#[test]
fn linked_point_mass_matches_chrono_without_a_supporting_bar() {
    replay(
        include_str!("fea-bullet-stack-point-mass.csv"),
        Case::PointMass,
    );
}

#[test]
fn linked_mass_changes_preserve_velocity_and_match_chrono_reactions() {
    replay(
        include_str!("fea-bullet-stack-live-mass.csv"),
        Case::LiveMass,
    );
}

fn replay(csv: &str, case: Case) {
    let resistant = case == Case::Resistance;
    let mut rows = csv.lines();
    let stride = if resistant { 17 } else { 14 };
    let settings = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    for friction in [0., 0.5] {
        let (mut mesh, mut bodies) = scene(case);
        if resistant {
            bodies[0].vertices = vec![
                Vec3::new(-3., -3., 0.),
                Vec3::new(3., -3., 0.),
                Vec3::new(-3., 3., 0.),
                Vec3::new(3., 3., 0.),
            ];
            bodies[0].faces = vec![[0, 1, 2], [1, 3, 2]];
        }
        let mut history = RigidTriangleHistory::default();
        let material = SurfaceMaterial {
            friction,
            restitution: 0.,
        };
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[..3], [friction, step as f64, step as f64 * DT]);
            let check = |col: usize, actual: f64, tol: f64| {
                let expected = row[col];
                assert!(
                    (actual - expected).abs() < tol,
                    "friction {friction}, step {step}, column {col}: {actual} vs {expected}"
                );
            };
            let vector = |col, v: Vec3, tol| {
                for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    check(col + i, x, tol);
                }
            };
            for id in 0..3 {
                let load = if step <= 32 {
                    Vec3::new(1., 0., -8.)
                } else {
                    Vec3::Z * 8.
                };
                mesh.set_load(id, load).unwrap();
            }
            let previous_velocity = mesh.node(6).unwrap().velocity;
            let mass = match (case, step) {
                (Case::LiveMass, 9..=24) => 4.,
                (Case::LiveMass, 25..) => 1.,
                _ => 2.,
            };
            if case == Case::LiveMass && matches!(step, 9 | 25) {
                let position = mesh.node(6).unwrap().position;
                mesh.set_point_mass(6, mass).unwrap();
                assert_eq!(mesh.node(6).unwrap().position, position);
                assert_eq!(mesh.node(6).unwrap().velocity, previous_velocity);
                assert_eq!(mesh.node(6).unwrap().mass, mass);
            }
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let incoming = bodies.clone();
            let (result, reactions) = if resistant {
                let law = SurfaceResistance {
                    rolling: 1. / 32.,
                    spinning: 1. / 64.,
                    rolling_compliance: 0.,
                    spinning_compliance: 0.,
                };
                mesh.step_rigid_stack_resistance_linked(
                    DT,
                    &mut bodies,
                    &[[0, 1, 2]],
                    &[[0, 6]],
                    &[
                        [3. / 32., 1. / 64.],
                        [3. / 32., 1. / 64.],
                        [1. / 32., 1. / 128.],
                    ],
                    &[material; 3],
                    &[SurfaceCompliance::default(); 3],
                    &[0.; 3],
                    &[law; 3],
                    &[(0, 0x7fff); 3],
                    &[true, false],
                    1. / 256.,
                    settings,
                    &mut history,
                )
            } else {
                mesh.step_rigid_stack_linked(
                    DT,
                    &mut bodies,
                    &[[0, 1, 2]],
                    &[[0, 6]],
                    [3. / 32., 1. / 32.],
                    [1. / 64., 1. / 128.],
                    &[material; 3],
                    1. / 256.,
                    settings,
                    &mut history,
                )
            }
            .unwrap();
            assert_eq!(mesh.time(), row[2]);
            assert!(result.surface.internal.is_empty());
            assert_eq!(reactions.len(), 1);
            let count = result.pairs.len() + result.surface.rigid.len();
            let end = 22 + stride * count;
            assert_eq!(row[21], count as f64);
            assert_eq!(row.len(), end + 2 * 19 + 9);
            for id in 0..3 {
                let node = mesh.node(id).unwrap();
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
            }
            let mut forces = [Vec3::ZERO; 2];
            let mut torques = [Vec3::ZERO; 2];
            let mut skin_impulse = Vec3::ZERO;
            let mut couple = Vec3::ZERO;
            // Sliding skin contacts precede six-row pairs, while ordinary
            // rigid pairs precede the skin in the sliding-only fixture.
            let pair_start = if resistant {
                result.surface.rigid.len()
            } else {
                0
            };
            let pair_end = pair_start + result.pairs.len();
            for i in 0..count {
                let base = 22 + stride * i;
                let (code, force, distance, normal, a, b, direct) =
                    if (pair_start..pair_end).contains(&i) {
                        let hit = result.pairs[i - pair_start];
                        assert_eq!(hit.bodies, [0, 1]);
                        let face = usize::from(resistant && hit.point_a.x + hit.point_a.y > 0.);
                        assert_eq!(hit.faces, [face, 0]);
                        couple += hit.torque;
                        (
                            2.,
                            hit.force,
                            hit.distance,
                            hit.normal,
                            hit.point_a,
                            hit.point_b,
                            hit.torque,
                        )
                    } else {
                        let index = if resistant { i } else { i - pair_end };
                        let (id, hit) = result.surface.rigid[index];
                        assert_eq!(id, 1);
                        assert_eq!(hit.face, [0, 1, 2]);
                        (
                            1.,
                            hit.force,
                            hit.distance,
                            hit.normal,
                            hit.point_a,
                            hit.point_b,
                            Vec3::ZERO,
                        )
                    };
                if resistant {
                    vector(base + 14, direct, 2e-12);
                }
                assert_eq!(row[base], code);
                vector(base + 1, force, 2e-12);
                check(base + 4, distance, 1e-13);
                vector(base + 5, normal, 1e-13);
                vector(base + 8, a, 1e-13);
                vector(base + 11, b, 1e-13);
                let lower = usize::from(code == 1.);
                forces[lower] -= force;
                torques[lower] -= (a - bodies[lower].position).cross(force);
                if lower == 0 {
                    forces[1] += force;
                    torques[1] += (b - bodies[1].position).cross(force);
                } else {
                    skin_impulse += force * DT;
                }
            }
            for (id, body) in bodies.iter().enumerate() {
                let base = end + 19 * id;
                vector(base, forces[id], 2e-12);
                vector(base + 3, torques[id], 2e-12);
                vector(base + 6, body.position, 1e-13);
                check(base + 9, body.rotation.w, 1e-13);
                vector(base + 10, body.rotation.vector(), 1e-13);
                vector(base + 13, body.velocity, 1e-13);
                vector(base + 16, body.angular_velocity, 1e-13);
            }
            if resistant {
                assert_eq!(bodies[0], incoming[0]);
                // Rolling projection can revise the normal multiplier after
                // the velocity update. These corrections have no horizontal
                // impulse or vertical moment about the incoming center.
                let body = &bodies[1];
                let prior = &incoming[1];
                let dp = (body.velocity - prior.velocity) * body.mass;
                let excess = forces[1] * DT - dp;
                assert!(excess.x.hypot(excess.y) < 1e-13 && excess.z >= -1e-13);
                let dl = (body.angular_velocity - prior.angular_velocity) * body.inertia.z;
                let torque =
                    torques[1] + (body.position - prior.position).cross(forces[1]) + couple;
                assert!((torque.z * DT - prior.rotation.rotate(dl).z).abs() < 1e-13);
            }
            let extra = mesh.node(6).unwrap();
            vector(end + 38, extra.position, 1e-13);
            vector(end + 41, extra.velocity, 1e-13);
            vector(
                end + 44,
                reactions[0],
                if case == Case::Linked { 3e-12 } else { 5e-12 },
            );

            if matches!(case, Case::PointMass | Case::LiveMass) {
                // Without a bar, gravity or applied load, the link alone
                // changes the duplicate's momentum. The force is on node 0.
                assert_eq!(mesh.point_mass(6), Some(mass));
                assert_eq!(extra.mass, mass);
                assert_eq!(free.node(6).unwrap().velocity, previous_velocity);
                let dp = (extra.velocity - previous_velocity) * mass;
                assert!((dp + reactions[0] * DT).norm() < 1e-13);
            }

            // Subtract the free prediction to remove any bar impulses.
            let impulse = |id| {
                let n = mesh.node(id).unwrap();
                (n.velocity - free.node(id).unwrap().velocity) * n.mass
            };
            assert!((impulse(6) + reactions[0] * DT).norm() < 1e-13);
            let total = impulse(0) + impulse(1) + impulse(2) + impulse(6);
            assert!((total - skin_impulse).norm() < 1e-13);
        }
    }
    assert!(rows.next().is_none());
}
