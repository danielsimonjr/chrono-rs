//! Two separately suspended XYZ faces on a free two-triangle floor.
//! Reference from src/tests/rust/fea-bullet-mobile-patches.sh.
use chrono_rs::{
    fea::{
        CoupledContacts, Error, Mesh, Projection, RigidHistory, RigidMesh, RigidTriangleHistory,
        SurfaceMaterial,
    },
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 2] = [[0, 1, 2], [3, 4, 5]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];
const ENVELOPES: [f64; 2] = [1. / 64., 1. / 128.];
const LOAD_TOLERANCE: f64 = 4e-12;
const MATERIALS: [SurfaceMaterial; 2] = [
    SurfaceMaterial {
        friction: 0.05,
        restitution: 0.1,
    },
    SurfaceMaterial {
        friction: 0.35,
        restitution: 0.4,
    },
];

enum Case {
    Separate,
    Stacked,
    Materials,
}

fn scene(self_contact: bool) -> (Mesh, RigidMesh) {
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
    let starts = if self_contact {
        [
            Vec3::new(0., 0., 0.125),
            Vec3::new(1. / 32., 1. / 32., 3. / 16.),
        ]
    } else {
        [
            Vec3::new(-0.375, 0.375, 0.125),
            Vec3::new(0.375, -0.375, 0.125 + 1. / 32.),
        ]
    };
    for start in starts {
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
    replay(
        include_str!("fea-bullet-mobile-patches.csv"),
        Case::Separate,
    );
}

#[test]
fn simultaneous_floor_and_self_contacts_match_chrono_motion_and_impulses() {
    replay(include_str!("fea-bullet-mobile-self.csv"), Case::Stacked);
}

#[test]
fn distinct_materials_match_chrono_at_floor_and_internal_contacts() {
    replay(
        include_str!("fea-bullet-mobile-materials.csv"),
        Case::Materials,
    );
}

fn material_step(
    mesh: &mut Mesh,
    floor: &mut RigidMesh,
    materials: [SurfaceMaterial; 2],
    history: &mut RigidHistory,
) -> Result<CoupledContacts, Error> {
    mesh.step_rigid_mesh_with_materials(
        DT,
        floor,
        &FACES,
        RADII,
        ENVELOPES,
        materials,
        1. / 256.,
        settings(),
        history,
    )
}

fn stack_step(
    mesh: &mut Mesh,
    floor: &mut RigidMesh,
    case: &Case,
    mu: f64,
    history: &mut RigidTriangleHistory,
) -> CoupledContacts {
    let bodies = std::slice::from_mut(floor);
    let result = if matches!(case, Case::Materials) {
        let [support, skin] = MATERIALS;
        mesh.step_rigid_stack_face_materials(
            DT,
            bodies,
            &FACES,
            &[[RADII[0], ENVELOPES[0]], [RADII[1], ENVELOPES[1]]],
            &[support, skin, skin],
            &[(0, 0x7fff); 3],
            1. / 256.,
            settings(),
            history,
        )
    } else {
        let law = SurfaceMaterial {
            friction: mu,
            restitution: 0.,
        };
        mesh.step_rigid_stack(
            DT,
            bodies,
            &FACES,
            RADII,
            ENVELOPES,
            &[law; 2],
            0.1,
            settings(),
            history,
        )
    }
    .unwrap();
    assert!(result.pairs.is_empty());
    let rigid = result
        .surface
        .rigid
        .into_iter()
        .map(|(id, hit)| {
            assert_eq!(id, 0);
            hit
        })
        .collect();
    CoupledContacts {
        rigid,
        internal: result.surface.internal,
    }
}

#[test]
fn lower_skin_coefficients_control_both_interfaces() {
    let (mut mesh, mut floor) = scene(true);
    for id in 0..6 {
        // Drive both contacts into sliding with enough approach speed
        // for the smaller restitution to clear the bounce threshold.
        let scale = if id < 3 { 1. } else { 2. };
        mesh.set_load(id, Vec3::new(40., 0., -16.) * scale).unwrap();
    }
    let [skin, support] = MATERIALS;
    let mut expected_mesh = mesh.clone();
    let mut expected_floor = floor.clone();
    let expected = expected_mesh
        .step_rigid_mesh_with_self_contact(
            DT,
            &mut expected_floor,
            &FACES,
            RADII,
            ENVELOPES,
            f64::from(skin.friction as f32),
            f64::from(skin.restitution as f32),
            1. / 256.,
            settings(),
            &mut RigidHistory::default(),
        )
        .unwrap();
    let actual = material_step(
        &mut mesh,
        &mut floor,
        [support, skin],
        &mut RigidHistory::default(),
    )
    .unwrap();
    assert!(actual
        .rigid
        .iter()
        .any(|h| h.force.x < 0. && h.force.z > 0.));
    assert!(actual.internal.iter().any(|(_, f)| f.x < 0. && f.z > 0.));
    assert_eq!(actual, expected);
    assert_eq!(floor, expected_floor);
    assert_mesh_state(&mesh, &expected_mesh);
}

fn assert_mesh_state(actual: &Mesh, expected: &Mesh) {
    assert_eq!(actual.time(), expected.time());
    for id in 0..12 {
        let a = actual.node(id).unwrap();
        let b = expected.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

fn reject_invalid_materials(mesh: &mut Mesh, floor: &mut RigidMesh, history: &mut RigidHistory) {
    let original = mesh.clone();
    let support = floor.clone();
    for side in 0..2 {
        for invalid in [-1., f64::NAN, f64::INFINITY, f64::MAX] {
            let mut materials = MATERIALS;
            materials[side].friction = invalid;
            assert_eq!(
                material_step(mesh, floor, materials, history),
                Err(Error::InvalidProjection)
            );
            let mut materials = MATERIALS;
            materials[side].restitution = invalid;
            assert_eq!(
                material_step(mesh, floor, materials, history),
                Err(Error::InvalidProjection)
            );
            assert_mesh_state(mesh, &original);
            assert_eq!(*floor, support);
        }
    }
}

#[test]
fn single_triangle_support_allows_self_contact_only_with_a_positive_skin_radius() {
    let (mut mesh, mut floor) = scene(true);
    floor.vertices = vec![
        Vec3::new(-1., -1., 0.),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 2., 0.),
    ];
    floor.faces.truncate(1);
    for id in 0..6 {
        mesh.set_load(id, Vec3::Z * if id < 3 { -8. } else { -16. })
            .unwrap();
    }
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    // Keep the combined sweep unchanged. The skin envelopes alone
    // overlap across the initial 1/16 m gap between the two patches.
    for skin in [1. / 32., 0.] {
        let mut trial = mesh.clone();
        let hits = trial
            .step_rigid_mesh_with_self_contact(
                DT,
                &mut floor.clone(),
                &FACES,
                [0.125 - skin, skin],
                [1. / 64., 5. / 128.],
                0.,
                0.,
                0.1,
                settings(),
                &mut RigidHistory::default(),
            )
            .unwrap();
        assert_eq!(hits.rigid.len(), 3);
        for hit in &hits.rigid {
            assert_eq!((hit.rigid_face, hit.face), (0, FACES[0]));
            assert!(hit.force.z > 0.);
        }
        let mut impulse = Vec3::ZERO;
        for id in FACES[1] {
            let node = trial.node(id).unwrap();
            impulse += (node.velocity - free.node(id).unwrap().velocity) * node.mass;
        }
        if skin == 0. {
            assert!(hits.internal.is_empty());
            assert_eq!(impulse, Vec3::ZERO);
        } else {
            assert_eq!(hits.internal.len(), 1);
            let (contact, force) = hits.internal[0];
            assert_eq!([contact.first, contact.second], FACES);
            assert!(force.z > 0.);
            assert!((impulse - force * DT).norm() < 1e-13);
        }
    }
}

fn replay(csv: &str, case: Case) {
    // Advance independent trajectories, including their separate contact
    // histories, and check both against the original Chrono callback order.
    replay_trajectory(csv, &case, false);
    replay_trajectory(csv, &case, true);
}

fn replay_trajectory(csv: &str, case: &Case, stack: bool) {
    let self_contact = !matches!(case, Case::Separate);
    let coefficients: &[f64] = match case {
        Case::Materials => &[MATERIALS[1].friction],
        _ => &[0., 0.5],
    };
    let mut rows = csv.lines();
    for &mu in coefficients {
        // ChContactMaterial stores floats. Skin self-contact uses the
        // skin coefficient even when the support is more slippery.
        let [floor_mu, skin_mu] = match case {
            Case::Materials => MATERIALS.map(|m| f64::from(m.friction as f32)),
            _ => [mu; 2],
        };
        let (mut mesh, mut floor) = scene(self_contact);
        let mut history = RigidHistory::default();
        let mut stack_history = RigidTriangleHistory::default();
        let mut contacts = [0; 3];
        let mut loaded = [0; 3];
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
                    "stack {stack}, friction {mu}, step {step}, column {column}, {value} vs {expected}"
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
                let load = if !self_contact {
                    Vec3::new(1., 0., if id < 3 { lift } else { -12. })
                } else if step <= 32 {
                    Vec3::new(1., 0., if id < 3 { -8. } else { -16. })
                } else {
                    Vec3::Z * 8.
                };
                mesh.set_load(id, load).unwrap();
            }
            let incoming = floor.clone();
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            if matches!(case, Case::Materials) && step == 43 {
                // Chrono retains a floor witness outside the combined
                // envelope here. A cleared history would lose that hit.
                assert!(row[44] > ENVELOPES.iter().sum::<f64>());
                if !stack {
                    reject_invalid_materials(&mut mesh, &mut floor, &mut history);
                }
            }
            let CoupledContacts { rigid, internal } = match case {
                _ if stack => stack_step(&mut mesh, &mut floor, case, mu, &mut stack_history),
                Case::Materials => {
                    material_step(&mut mesh, &mut floor, MATERIALS, &mut history).unwrap()
                }
                Case::Stacked => mesh
                    .step_rigid_mesh_with_self_contact(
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
                    .unwrap(),
                Case::Separate => CoupledContacts {
                    rigid: mesh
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
                        .unwrap(),
                    internal: Vec::new(),
                },
            };
            assert_eq!(mesh.time(), row[2]);
            let count = rigid.len() + internal.len();
            assert_eq!(count as f64, row[39], "friction {mu}, step {step}");
            let end = 40 + count * 14;
            assert_eq!(row.len(), end + 19);
            let mut loads = [Vec3::ZERO; 2];
            let mut torque = Vec3::ZERO;
            let mut incoming_torque = Vec3::ZERO;
            let check_hit = |i: usize, family: usize, force: Vec3, distance, axis: Vec3, a, b| {
                let base = 40 + 14 * i;
                assert_eq!(
                    family as f64, row[base],
                    "friction {mu}, step {step}, hit {i}"
                );
                vector(base + 8, a, 1e-13);
                vector(base + 11, b, 1e-13);
                check(base + 4, distance, 1e-13);
                vector(base + 5, axis, 1e-13);
                vector(base + 1, force, LOAD_TOLERANCE);
                let normal = force.dot(axis);
                assert!(normal >= 0.);
                assert_eq!(
                    normal > 0.,
                    row[base + 1..base + 4].iter().any(|&x| x != 0.)
                );
                let friction = if family == 2 { skin_mu } else { floor_mu };
                assert!((force - axis * normal).norm() <= friction * normal + 1e-12);
                usize::from(normal > 0.)
            };
            // In the stacked scene Bullet reports floor–lower, lower–upper,
            // then floor–upper. The API splits out the middle block.
            let mut lower_count = 0;
            for (i, hit) in rigid.iter().enumerate() {
                let side = FACES.iter().position(|&f| f == hit.face).unwrap();
                lower_count += usize::from(side == 0);
                // After patch 0 lifts and returns, patch 1 gets the first
                // three constraint blocks. Both patches carry load on step 45.
                if !self_contact && step == 14 {
                    assert_eq!(side, i / 3);
                } else if !self_contact && step == 45 {
                    assert_eq!(side, 1 - i / 3);
                }
                let arm = hit.point_a - incoming.position;
                let local = incoming.rotation.conjugate().rotate(arm);
                assert_eq!(hit.rigid_face, usize::from(local.x + local.y > 0.125));
                let index = if side == 0 { i } else { i + internal.len() };
                contacts[side] += 1;
                loaded[side] += check_hit(
                    index,
                    side,
                    hit.force,
                    hit.distance,
                    hit.normal,
                    hit.point_a,
                    hit.point_b,
                );
                loads[side] += hit.force;
                // Reported torque uses the updated COM. The solver uses
                // the incoming lever arm and body-local angular velocity.
                torque -= (hit.point_a - floor.position).cross(hit.force);
                incoming_torque -= arm.cross(hit.force);
            }
            if !self_contact && step == 45 {
                assert!(loads.iter().all(|f| f.z > 0.));
            }
            let force = -loads[0] - loads[1];
            // Internal reactions act in opposite directions on the two
            // patches and contribute no net force or torque to the floor.
            for (i, (hit, force)) in internal.iter().enumerate() {
                assert_eq!([hit.first, hit.second], FACES);
                assert_eq!(hit.friction, skin_mu);
                contacts[2] += 1;
                loaded[2] += check_hit(
                    lower_count + i,
                    2,
                    *force,
                    hit.distance,
                    hit.normal,
                    hit.point_a,
                    hit.point_b,
                );
                loads[0] -= *force;
                loads[1] += *force;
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
            assert!((dp + nodal_impulse[0] + nodal_impulse[1]).norm() < 1e-13);
            assert!((dp - force * DT).norm() < 1e-13);
            assert!((dl - local * DT).norm() < 1e-13);
        }
        if matches!(case, Case::Materials) {
            assert_eq!((contacts, loaded), ([119, 52, 92], [62, 22, 31]));
        } else if self_contact {
            let expected = if mu == 0. {
                ([119, 50, 64], [62, 22, 32])
            } else {
                ([123, 49, 106], [79, 0, 37])
            };
            assert_eq!((contacts, loaded), expected);
        } else {
            let totals = (contacts.iter().sum::<usize>(), loaded.iter().sum::<usize>());
            assert_eq!(totals, if mu == 0. { (268, 95) } else { (266, 100) });
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn interface_can_take_friction_and_restitution_from_different_surfaces() {
    let solve = |materials| {
        let (mut mesh, mut floor) = scene(false);
        for id in 0..3 {
            mesh.set_load(id, Vec3::new(40., 0., -16.)).unwrap();
        }
        let contacts = material_step(
            &mut mesh,
            &mut floor,
            materials,
            &mut RigidHistory::default(),
        )
        .unwrap();
        assert!(contacts.internal.is_empty());
        assert!(contacts
            .rigid
            .iter()
            .any(|hit| hit.force.x < 0. && hit.force.z > 0.));
        contacts
    };
    let [low, high] = MATERIALS;
    let crossed = [
        SurfaceMaterial {
            restitution: high.restitution,
            ..low
        },
        SurfaceMaterial {
            restitution: low.restitution,
            ..high
        },
    ];
    let expected = solve([low; 2]);
    assert_eq!(solve(crossed), expected);
    assert_eq!(solve([crossed[1], crossed[0]]), expected);
    assert_ne!(solve([crossed[0]; 2]), expected);
    assert_ne!(solve([crossed[1]; 2]), expected);
}
