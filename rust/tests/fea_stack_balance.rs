//! A closed, off-center impact exercises all three contact families at once.
use chrono_rs::{
    fea::{Mesh, Projection, RigidMesh, RigidTriangleHistory, SurfaceMaterial},
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

fn plate(scale: f64, z: f64, mass: f64) -> RigidMesh {
    RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.) * scale,
            Vec3::new(2., -1., 0.) * scale,
            Vec3::new(-1., 2., 0.) * scale,
        ],
        faces: vec![[0, 1, 2]],
        mass,
        inertia: Vec3::new(4., 4., 4.),
        position: Vec3::Z * z,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn momentum(mesh: &Mesh, plates: &[RigidMesh]) -> (Vec3, Vec3) {
    let mut linear = Vec3::ZERO;
    let mut angular = Vec3::ZERO;
    for i in 0..6 {
        let node = mesh.node(i).unwrap();
        let p = node.velocity * node.mass;
        linear += p;
        angular += node.position.cross(p);
    }
    for body in plates {
        let p = body.velocity * body.mass;
        linear += p;
        // The plates have isotropic inertia and store spin in local coordinates.
        angular +=
            body.position.cross(p) + body.rotation.rotate(body.angular_velocity * body.inertia.x);
    }
    (linear, angular)
}

fn layers() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    // Each layer is a free triangle. Offset the upper one to load the
    // interior of the lower face, so the reaction must distribute to its nodes.
    for (base, shift) in [(0, Vec3::ZERO), (3, Vec3::new(0.03125, 0.03125, 0.0625))] {
        for p in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25] {
            mesh.add_node(p + shift + Vec3::Z * 0.125, false).unwrap();
        }
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            mesh.add_bar(base + a, base + b, 0.25, 16., 400., 0.)
                .unwrap();
        }
    }

    mesh
}

fn impact(restitution: f64, threshold: f64) -> f64 {
    let mut mesh = layers();
    let mut plates = [plate(2., -0.1875, 8.), plate(1., 0., 12.)];
    plates[0].velocity = Vec3::Z;
    let (initial_p, initial_l) = momentum(&mesh, &plates);
    let contacts = mesh
        .step_rigid_stack(
            1. / 128.,
            &mut plates,
            &[[0, 1, 2], [3, 4, 5]],
            [3. / 32., 1. / 32.],
            [1. / 64., 1. / 128.],
            &[SurfaceMaterial {
                friction: 0.,
                restitution,
            }; 3],
            threshold,
            Projection {
                stabilization: 0.75,
                max_recovery_speed: 1.,
                solver: ChronoPsor {
                    max_iterations: 12,
                    ..ChronoPsor::default()
                },
            },
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();

    assert!(contacts.pairs.iter().any(|hit| hit.force.norm() > 1e-6));
    assert!(contacts
        .surface
        .rigid
        .iter()
        .any(|(_, hit)| hit.force.norm() > 1e-6));
    assert!(contacts
        .surface
        .internal
        .iter()
        .any(|(_, f)| f.norm() > 1e-6));
    assert!(mesh.node(3).unwrap().velocity.z > 0.);
    assert!(plates[1].angular_velocity.norm() > 1e-6);

    // Normal impulses on these parallel faces are collinear. No exterior
    // force or couple acts, even when the iterative solve stops early.
    let (p, l) = momentum(&mesh, &plates);
    assert!((p - initial_p).norm() < 1e-11, "linear momentum: {p:?}");
    assert!((l - initial_l).norm() < 1e-11, "angular momentum: {l:?}");
    plates[0].velocity.z
}

#[test]
fn stacked_impact_balances_linear_and_angular_momentum() {
    // Only the bottom pair is closing at impact, at 1 m/s. ChContactNSC
    // tests the outgoing speed strictly against the bounce threshold.
    let settled = impact(0., 0.);
    assert_eq!(impact(0.25, 0.25), settled);
    assert!(impact(0.25, 0.249) < settled - 1e-3);
}

#[test]
fn reversing_compound_slot_swaps_witnesses_and_reactions_in_registration_order() {
    check_compound_pair(plate(0.25, 11. / 64., 12.), 0, None);
}

#[test]
fn reversing_two_compounds_preserves_off_center_impact_on_nonzero_children() {
    let mut upper = plate(0.25, 11. / 64., 12.);
    // An off-center impact gives the rotated lower plate a nonzero spin.
    // Only child 2 can hit it. The other two form a distant square.
    upper.position += Vec3::new(0.125, 0.125, 0.);
    upper.vertices.extend([
        Vec3::new(5., 5., 0.),
        Vec3::new(6., 5., 0.),
        Vec3::new(5., 6., 0.),
        Vec3::new(6., 6., 0.),
    ]);
    upper.faces = vec![[3, 4, 5], [4, 6, 5], [0, 1, 2]];
    check_compound_pair(upper, 2, None);
}

#[test]
fn unequal_margins_follow_the_compound_and_triangle_when_slots_reverse() {
    // Distinct sweeps and padding on each rigid body and on the remote XYZ
    // surface. Only the sweeps contribute to the physical contact points.
    let margins = [
        [1. / 8., 1. / 128.],
        [5. / 64., 1. / 32.],
        [1. / 64., 1. / 256.],
    ];
    check_compound_pair(plate(0.25, 10. / 64., 12.), 0, Some(margins));
}

fn check_compound_pair(mut upper: RigidMesh, active: usize, margins: Option<[[f64; 2]; 3]>) {
    let mut lower = plate(2., 0., 8.);
    lower.position = Vec3::new(1., -2., 0.);
    lower.rotation = Quat::new(0., 0., 0., 1.);
    lower.velocity = Vec3::Z;
    // Child 0 lies across the diagonal from the entire upper triangle.
    lower.vertices.push(Vec3::new(4., 4., 0.));
    lower.faces.insert(0, [1, 3, 2]);
    upper.position += lower.position;
    let dt = 1. / 128.;
    let solve = |mut bodies: [RigidMesh; 2], reversed: bool| {
        // Keep the required XYZ surface well outside this pair's swept radii.
        let mut mesh = Mesh::new(Vec3::ZERO);
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            mesh.add_node(p + Vec3::Z * 8., false).unwrap();
        }
        for id in [1, 2] {
            mesh.add_bar(0, id, 1., 1., 1., 0.).unwrap();
        }
        let laws = [SurfaceMaterial {
            friction: 0.,
            restitution: 0.,
        }; 3];
        let settings = Projection {
            solver: ChronoPsor {
                max_iterations: 4,
                ..ChronoPsor::default()
            },
            ..Projection::default()
        };
        let mut history = RigidTriangleHistory::default();
        let contacts = if let Some(mut margins) = margins {
            if reversed {
                margins.swap(0, 1);
            }
            mesh.step_rigid_stack_with_margins(
                dt,
                &mut bodies,
                &[[0, 1, 2]],
                &margins,
                &laws,
                0.01,
                settings,
                &mut history,
            )
        } else {
            mesh.step_rigid_stack(
                dt,
                &mut bodies,
                &[[0, 1, 2]],
                [3. / 32., 1. / 32.],
                [1. / 64., 1. / 128.],
                &laws,
                0.01,
                settings,
                &mut history,
            )
        }
        .unwrap();
        assert!(contacts.surface.rigid.is_empty());
        assert_eq!(contacts.pairs.len(), 3);
        (bodies, contacts.pairs)
    };
    let (ab, forward) = solve([lower.clone(), upper.clone()], false);
    let (ba, reverse) = solve([upper.clone(), lower.clone()], true);
    let [bottom_radius, top_radius] = margins.map_or([3. / 32.; 2], |m| [m[0][0], m[1][0]]);
    let bottom_z = lower.position.z + bottom_radius;
    let top_z = upper.position.z - top_radius;
    for (a, b) in ab.iter().zip(ba.iter().rev()) {
        assert!((a.position - b.position).norm() < 1e-12);
        assert!((a.velocity - b.velocity).norm() < 1e-12);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-12);
        for axis in [Vec3::X, Vec3::Y] {
            assert!((a.rotation.rotate(axis) - b.rotation.rotate(axis)).norm() < 1e-12);
        }
    }
    let mut impulse = Vec3::ZERO;
    let mut angular = Vec3::ZERO;
    let mut visited = [false; 3];
    for (a, b) in forward.iter().zip(&reverse) {
        assert_eq!(a.bodies, [0, 1]);
        assert_eq!(b.bodies, [0, 1]);
        assert_eq!(a.faces, [1, active]);
        assert_eq!(b.faces, [active, 1]);
        assert!((a.normal - Vec3::Z).norm() < 1e-12);
        assert!((b.normal + a.normal).norm() < 1e-12);
        assert!((a.point_a.z - bottom_z).abs() < 1e-12);
        assert!((a.point_b.z - top_z).abs() < 1e-12);
        assert!((a.distance - (top_z - bottom_z)).abs() < 1e-12);
        assert!((b.distance - a.distance).abs() < 1e-12);
        assert!((a.point_a - b.point_b).norm() < 1e-12);
        assert!((a.point_b - b.point_a).norm() < 1e-12);
        assert!((a.point_b - a.point_a - a.normal * a.distance).norm() < 1e-12);
        let vertex = upper
            .vertices
            .iter()
            .position(|&v| (upper.position + v - Vec3::Z * top_radius - a.point_b).norm() < 1e-12)
            .unwrap();
        visited[vertex] = true;
        assert!(a.force.z > 0.);
        assert!((a.force + b.force).norm() < 1e-10);
        impulse += a.force * dt;
        angular += (a.point_b - upper.position).cross(a.force * dt);
    }
    assert!(visited.into_iter().all(|v| v));
    for (bottom, top) in [(&ab[0], &ab[1]), (&ba[1], &ba[0])] {
        assert!((top.velocity * upper.mass - impulse).norm() < 1e-11);
        assert!(((bottom.velocity - lower.velocity) * lower.mass + impulse).norm() < 1e-11);
        assert!((top.angular_velocity * upper.inertia.x - angular).norm() < 1e-11);
        let lower_spin = lower.rotation.rotate(bottom.angular_velocity) * lower.inertia.x;
        let orbital = (upper.position - lower.position).cross(impulse);
        assert!((lower_spin + orbital + angular).norm() < 1e-11);
        if active != 0 {
            assert!(lower_spin.norm() > 1e-4);
        }
    }
}

#[test]
fn one_sided_masks_match_removing_the_vetoed_surfaces() {
    const ALL: u16 = 0x7fff;
    const SKIN: u16 = 1 << 14;
    const FACES: [[usize; 3]; 2] = [[0, 1, 2], [3, 4, 5]];
    let dt = 1. / 128.;
    let mut scene = layers();
    // Each of the three interfaces is closing, even with no force transmitted
    // by the other two. A remote triangle stands in for an entirely hidden skin.
    for id in 3..6 {
        scene.set_load(id, -Vec3::Z * 64.).unwrap();
    }
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        scene.add_node(p + Vec3::Z * 8., true).unwrap();
    }
    let mut plates = [plate(2., -0.1875, 8.), plate(1., 0., 12.)];
    plates[0].velocity = Vec3::Z * 2.;
    plates[1].velocity = Vec3::Z;
    let margins = [
        [3. / 32., 1. / 64.],
        [3. / 32., 1. / 64.],
        [1. / 32., 1. / 128.],
    ];
    let laws = [SurfaceMaterial {
        friction: 0.,
        restitution: 0.,
    }; 3];

    // Body 0, body 1, and the skin have families 0, 1, and 14 respectively.
    // Each row isolates a family, testing a veto by either partner.
    for ([a, b, skin], [pair, interface, internal]) in [
        ([ALL, ALL & !SKIN, ALL & !SKIN], [true, false, false]),
        ([ALL, ALL, ALL & !2 & !SKIN], [true, false, false]),
        ([ALL & !2, ALL, ALL & !SKIN], [false, true, false]),
        ([ALL, ALL & !1, ALL & !SKIN], [false, true, false]),
        ([ALL, 0, ALL], [false, false, true]),
        ([ALL, 0, 0], [false, false, false]),
    ] {
        let filters = [(0, a), (1, b), (14, skin)];
        let mut mesh = scene.clone();
        let mut bodies = plates.clone();
        let hits = mesh
            .step_rigid_stack_filtered(
                dt,
                &mut bodies,
                &FACES,
                &margins,
                &laws,
                &filters,
                0.01,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
        assert_eq!(hits.pairs.iter().any(|hit| hit.force.z.abs() > 1e-6), pair);
        assert_eq!(
            hits.surface
                .rigid
                .iter()
                .any(|(_, hit)| hit.force.z.abs() > 1e-6),
            interface
        );
        assert_eq!(
            hits.surface.internal.iter().any(|(_, f)| f.z.abs() > 1e-6),
            internal
        );

        // Reference without filters: move unused plate geometry away, leaving
        // the mass and initial motion intact, and supply only the active faces.
        let mut reference = scene.clone();
        let mut supports = plates.clone();
        for (id, body) in supports.iter_mut().enumerate() {
            if !pair && (id == 0 || !interface) {
                for vertex in &mut body.vertices {
                    *vertex += Vec3::X * (16. * (id + 1) as f64);
                }
            }
        }
        let faces: &[[usize; 3]] = if internal {
            &FACES
        } else if interface {
            &FACES[..1]
        } else {
            &[[6, 7, 8]]
        };
        let expected = reference
            .step_rigid_stack_with_margins(
                dt,
                &mut supports,
                faces,
                &margins,
                &laws,
                0.01,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
        assert_eq!(hits, expected, "filters {filters:?}");
        for (body, support) in bodies.iter().zip(&supports) {
            assert_eq!(body.position, support.position, "filters {filters:?}");
            assert_eq!(body.rotation, support.rotation, "filters {filters:?}");
            assert_eq!(body.velocity, support.velocity, "filters {filters:?}");
            assert_eq!(
                body.angular_velocity, support.angular_velocity,
                "filters {filters:?}"
            );
        }
        assert_eq!(mesh.time(), reference.time());
        for id in 0..9 {
            let (node, expected) = (mesh.node(id).unwrap(), reference.node(id).unwrap());
            assert_eq!(
                node.position, expected.position,
                "filters {filters:?}, node {id}"
            );
            assert_eq!(
                node.velocity, expected.velocity,
                "filters {filters:?}, node {id}"
            );
        }
    }
}

#[test]
fn unrelated_filter_rebind_preserves_a_history_only_compound_witness() {
    const R: f64 = 1. / 32.;
    const ALL: u16 = 0x7fff;
    let rotation = Quat::from_axis_angle(Vec3::Y, 0.5);
    let mut tip = plate(1., 0., 8.);
    tip.vertices = vec![
        Vec3::ZERO,
        (Vec3::X + Vec3::Z) * 0.125,
        (Vec3::Y + Vec3::Z) * 0.125,
    ];
    tip.rotation = rotation;
    tip.position = rotation.rotate(Vec3::new(-0.5, -0.5, 2. * R - 0.001));
    let mut floor = plate(1., 0., 12.);
    floor.rotation = rotation;
    floor.vertices = vec![
        Vec3::new(-1., -1., 0.),
        Vec3::new(1., -1., 0.),
        Vec3::new(-1., 1., 0.),
        Vec3::new(1., 1., 0.),
    ];
    floor.faces.push([1, 3, 2]);
    let mut mesh = Mesh::new(Vec3::ZERO);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p + Vec3::Z * 8., true).unwrap();
    }
    let mut bodies = [tip, floor, plate(1., 4., 2.)];
    let filters = [(0, ALL), (1, ALL), (2, ALL), (14, ALL)];
    let run =
        |bodies: &mut [RigidMesh], masks: &[(u8, u16)], history: &mut RigidTriangleHistory| {
            mesh.clone()
                .step_rigid_stack_filtered(
                    1. / 128.,
                    bodies,
                    &[[0, 1, 2]],
                    &[[R, 0.]; 4],
                    &[SurfaceMaterial {
                        friction: 0.,
                        restitution: 0.,
                    }; 4],
                    masks,
                    0.01,
                    Projection::default(),
                    history,
                )
                .unwrap()
        };
    let mut history = RigidTriangleHistory::default();
    assert_eq!(run(&mut bodies, &filters, &mut history).pairs.len(), 1);

    // Open a 1 mm gap. The child is skipped by a fresh tree query, but
    // Bullet refreshes its stored witness because the world bounds overlap.
    bodies[1].position = rotation.rotate(-Vec3::Z * 0.002);
    bodies[0].velocity = rotation.rotate(-Vec3::Z);
    let fresh = run(
        &mut bodies.clone(),
        &filters,
        &mut RigidTriangleHistory::default(),
    );
    assert!(fresh.pairs.is_empty());
    let mut expected_bodies = bodies.clone();
    let expected = run(&mut expected_bodies, &filters, &mut history.clone());
    assert_eq!(expected.pairs.len(), 1);
    assert!((expected.pairs[0].distance - 0.001).abs() < 1e-6);
    assert!(expected.pairs[0].force.norm() > 1.);

    // ChCollisionModelBullet removes and re-adds just the edited object.
    // The remote body and remote XYZ surface have no part in the manifold.
    for id in [2, 3] {
        for replacement in [(3, ALL), (filters[id].0, 0)] {
            let mut masks = filters;
            masks[id] = replacement;
            let mut actual = bodies.clone();
            assert_eq!(run(&mut actual, &masks, &mut history.clone()), expected);
            assert_eq!(actual, expected_bodies);
        }
    }
    // Rebinding either participant discards the witness even if eligible.
    for id in [0, 1] {
        let mut changed = filters;
        changed[id] = (3, ALL);
        assert_eq!(
            run(&mut bodies.clone(), &changed, &mut history.clone()),
            fresh
        );
    }
}

#[test]
fn per_face_vetoes_isolate_the_rigid_and_internal_interfaces_after_edits() {
    const ALL: u16 = 0x7fff;
    const FACES: [[usize; 3]; 2] = [[0, 1, 2], [3, 4, 5]];
    let mut scene = layers();
    for id in 3..6 {
        scene.set_load(id, -Vec3::Z * 64.).unwrap();
    }
    // Only the lower skin face touches the moving rigid plate. Both
    // interfaces are closing, so either one can independently carry load.
    let mut plates = [plate(2., -4., 8.), plate(1., 0., 12.)];
    plates[1].velocity = Vec3::Z;
    let margins = [
        [3. / 32., 1. / 64.],
        [3. / 32., 1. / 64.],
        [1. / 32., 1. / 128.],
    ];
    let laws = [SurfaceMaterial {
        friction: 0.,
        restitution: 0.,
    }; 3];
    let run = |filters: &[(u8, u16)], history: &mut RigidTriangleHistory| {
        let mut mesh = scene.clone();
        let mut bodies = plates.clone();
        let step = if filters.len() == 3 {
            Mesh::step_rigid_stack_filtered
        } else {
            Mesh::step_rigid_stack_face_filtered
        };
        let hits = step(
            &mut mesh,
            1. / 128.,
            &mut bodies,
            &FACES,
            &margins,
            &laws,
            filters,
            0.01,
            Projection::default(),
            history,
        )
        .unwrap();
        let nodes = std::array::from_fn::<_, 6, _>(|i| {
            let node = mesh.node(i).unwrap();
            (node.position, node.velocity)
        });
        (hits, bodies, nodes)
    };

    // Reference trajectories use one common skin family. Exclude either
    // that family itself, or the moving plate's family, from its mask.
    let reference = |mask| {
        run(
            &[(0, ALL), (1, ALL), (14, mask)],
            &mut RigidTriangleHistory::default(),
        )
    };
    let rigid_only = reference(ALL & !(1 << 14));
    let internal_only = reference(ALL & !(1 << 1));
    assert!(rigid_only
        .0
        .surface
        .rigid
        .iter()
        .any(|(_, h)| h.force.norm() > 0.));
    assert!(rigid_only.0.surface.internal.is_empty());
    assert!(internal_only
        .0
        .surface
        .internal
        .iter()
        .any(|(_, f)| f.norm() > 0.));
    assert!(internal_only.0.surface.rigid.is_empty());

    // Reuse proxy history at the same input state while changing just
    // masks. A veto by either participant must suffice, in either direction.
    let mut history = RigidTriangleHistory::default();
    for ([body, lower, upper], expected) in [
        ([ALL, ALL & !(1 << 3), ALL], &rigid_only),
        ([ALL & !(1 << 14), ALL, ALL], &internal_only),
        ([ALL, ALL, ALL & !(1 << 14)], &rigid_only),
        ([ALL, ALL & !(1 << 1), ALL], &internal_only),
        ([ALL, ALL, 0], &rigid_only),
    ] {
        let filters = [(0, ALL), (1, body), (14, lower), (3, upper)];
        assert_eq!(
            &run(&filters, &mut history),
            expected,
            "filters {filters:?}"
        );
    }
}

#[test]
fn face_materials_mix_friction_and_restitution_independently() {
    let dt = 1. / 128.;
    let mut scene = layers();
    // Both interfaces have normal approach and tangential slip. Give the
    // upper face a uniform predicted velocity despite its unequal nodal masses.
    for id in 3..6 {
        let mass = scene.node(id).unwrap().mass;
        scene
            .set_load(id, Vec3::new(4., 0., -1.) * (mass / dt))
            .unwrap();
    }
    let mut plates = [plate(2., -4., 8.), plate(1., 0., 12.)];
    plates[1].velocity = Vec3::new(-4., 0., 1.);
    let material = |friction, restitution| SurfaceMaterial {
        friction,
        restitution,
    };
    let margins = [
        [3. / 32., 1. / 64.],
        [3. / 32., 1. / 64.],
        [1. / 32., 1. / 128.],
    ];

    // Veto either the moving plate or the upper face. In each case the
    // coefficient of the inactive partner must not enter the minimum.
    for (first, second, hidden) in [(1, 2, 3), (2, 3, 1)] {
        let mut filters = [(0, 0x7fff); 4];
        filters[hidden].1 = 0;
        let run = |laws: &[SurfaceMaterial]| {
            let mut mesh = scene.clone();
            let mut bodies = plates.clone();
            let step = if laws.len() == 3 {
                Mesh::step_rigid_stack_face_filtered
            } else {
                Mesh::step_rigid_stack_face_materials
            };
            let hits = step(
                &mut mesh,
                dt,
                &mut bodies,
                &[[0, 1, 2], [3, 4, 5]],
                &margins,
                laws,
                &filters,
                0.01,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
            let velocities = std::array::from_fn::<_, 6, _>(|i| mesh.node(i).unwrap().velocity);
            (hits, bodies, velocities)
        };
        // Compare with the existing shared-skin API using the precomposed law.
        // Both coefficients independently affect the motion in this fixture.
        let expected = run(&[material(0.2, 0.35); 3]);
        assert_ne!(expected.2, run(&[material(0., 0.35); 3]).2);
        assert_ne!(expected.2, run(&[material(0.2, 0.); 3]).2);
        for (a, b) in [(first, second), (second, first)] {
            let mut laws = [material(0., 0.); 4];
            laws[a] = material(0.2, 0.8);
            laws[b] = material(0.6, 0.35);
            assert_eq!(
                run(&laws),
                expected,
                "friction from {a}, restitution from {b}"
            );
        }
    }
}

#[test]
fn face_margins_follow_the_triangle_across_reversed_registration() {
    const LOWER: [usize; 3] = [0, 1, 2];
    const UPPER: [usize; 3] = [3, 4, 5];
    let lower = [17. / 512., 1. / 1024.];
    let upper = [1. / 32., 1. / 2048.];
    let plate_margin = [3. / 32., 1. / 64.];
    let mut scene = layers();
    for id in UPPER {
        scene.set_load(id, -Vec3::Z * 64.).unwrap();
    }
    let laws = [SurfaceMaterial {
        friction: 0.,
        restitution: 0.,
    }; 4];

    // Isolate the two interfaces so changing proxy order cannot change
    // convergence through the ordering of otherwise coupled rows.
    for internal in [false, true] {
        let run = |reversed: bool, shared: bool| {
            let mut mesh = scene.clone();
            let mut plates = [plate(2., -4., 8.), plate(1., 0., 12.)];
            plates[1].velocity = Vec3::Z;
            let mut faces = [LOWER, UPPER];
            let mut margins = [plate_margin, plate_margin, lower, upper];
            let mut filters = [(0, 0x7fff); 4];
            filters[if internal { 1 } else { 3 }].1 = 0;
            if reversed {
                faces.swap(0, 1);
                margins.swap(2, 3);
                filters.swap(2, 3);
            }
            // For internal contact a shared radius preserving the sum gives
            // the same gap and normal impulse, but different witness heights.
            let step = if shared {
                if internal {
                    margins[2][0] = (lower[0] + upper[0]) / 2.;
                }
                Mesh::step_rigid_stack_face_materials
            } else {
                Mesh::step_rigid_stack_face_margins
            };
            let hits = step(
                &mut mesh,
                1. / 128.,
                &mut plates,
                &faces,
                &margins[..if shared { 3 } else { 4 }],
                &laws,
                &filters,
                0.01,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();

            let force = if internal {
                assert!(hits.surface.rigid.is_empty());
                assert_eq!(hits.surface.internal.len(), 1);
                let (hit, f) = hits.surface.internal[0];
                let (lo, hi, load) = if hit.first == LOWER {
                    (hit.point_a, hit.point_b, f)
                } else {
                    (hit.point_b, hit.point_a, -f)
                };
                let r_lo = if shared { margins[2][0] } else { lower[0] };
                let r_hi = if shared { margins[2][0] } else { upper[0] };
                assert!((lo.z - (0.125 + r_lo)).abs() < 1e-12);
                assert!((hi.z - (0.1875 - r_hi)).abs() < 1e-12);
                assert!((hit.distance - (hi.z - lo.z)).abs() < 1e-12);
                load
            } else {
                assert!(hits.surface.internal.is_empty());
                assert_eq!(hits.surface.rigid.len(), 3);
                let mut load = Vec3::ZERO;
                for (id, hit) in hits.surface.rigid {
                    assert_eq!((id, hit.face), (1, LOWER));
                    assert!((hit.point_a.z - plate_margin[0]).abs() < 1e-12);
                    assert!((hit.point_b.z - (0.125 - lower[0])).abs() < 1e-12);
                    assert!((hit.distance + 1. / 512.).abs() < 1e-12);
                    load += hit.force;
                }
                load
            };
            assert!(force.z > 0.);
            let velocities = std::array::from_fn::<_, 6, _>(|i| mesh.node(i).unwrap().velocity);
            (force, velocities)
        };
        let (expected, velocities) = run(false, true);
        for reversed in [false, true] {
            let (load, actual) = run(reversed, false);
            assert!((load - expected).norm() < 1e-9);
            for (a, b) in actual.into_iter().zip(velocities) {
                assert!((a - b).norm() < 1e-11);
            }
        }
    }
}

#[test]
fn adjacent_skin_faces_share_edge_reactions_without_self_contact() {
    check_adjacent_reactions(0.);
}

#[test]
fn shared_vertices_rebound_with_the_owning_face_material() {
    check_adjacent_reactions(0.5);
}

fn check_adjacent_reactions(plate_restitution: f64) {
    let dt = 1. / 128.;
    let points =
        [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y].map(|v| v * 0.25 + Vec3::Z * 0.125);
    for faces in [[[0, 1, 2], [1, 3, 2]], [[1, 3, 2], [0, 1, 2]]] {
        let mut mesh = Mesh::new(Vec3::ZERO);
        for p in points {
            mesh.add_node(p, false).unwrap();
        }
        for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (1, 2)] {
            mesh.add_bar(a, b, 0.25, 16., 400., 0.).unwrap();
        }
        let mut bodies = [plate(1., 0., 12.), plate(1., -4., 8.)];
        bodies[0].velocity = Vec3::Z;
        // Materials stay attached to geometry as registration order changes.
        // Plate restitution clips only the triangle containing vertex 3.
        let material = |restitution| SurfaceMaterial {
            friction: 0.,
            restitution,
        };
        let [a, b] = faces.map(|f| material(if f.contains(&0) { 0.25 } else { 0.75 }));
        let hits = mesh
            .step_rigid_stack_face_margins(
                dt,
                &mut bodies,
                &faces,
                &[
                    [3. / 32., 1. / 64.],
                    [3. / 32., 1. / 64.],
                    [1. / 32., 1. / 128.],
                    [1. / 32., 1. / 128.],
                ],
                &[material(plate_restitution), material(0.), a, b],
                &[(0, 0x7fff); 4],
                0.01,
                Projection::default(),
                &mut RigidTriangleHistory::default(),
            )
            .unwrap();
        assert!(hits.pairs.is_empty());
        assert!(hits.surface.internal.is_empty());
        // The first registered triangle owns both shared endpoints. The
        // second adds only its opposite corner, even after swapping order.
        assert_eq!(hits.surface.rigid.len(), 4);
        let mut seen = [false; 4];
        let mut impulse = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        for (body, hit) in hits.surface.rigid {
            assert_eq!(body, 0);
            let id = points
                .iter()
                .position(|&p| (p - Vec3::Z * (1. / 32.) - hit.point_b).norm() < 1e-12)
                .unwrap();
            assert!(!seen[id]);
            seen[id] = true;
            assert_eq!(&hit.face, faces.iter().find(|f| f.contains(&id)).unwrap());
            assert!(hit.force.z > 0.);
            let node = mesh.node(id).unwrap();
            // Closing speed is 1 m/s. At the seam, rebound follows the
            // first face, while each outer corner retains its own material.
            let lower_restitution = match id {
                0 => true,
                3 => false,
                _ => faces[0].contains(&0),
            };
            let expected = plate_restitution.min(if lower_restitution { 0.25 } else { 0.75 });
            let plate = &bodies[0];
            let surface_velocity = plate.velocity + plate.angular_velocity.cross(hit.point_a);
            let rebound = (node.velocity - surface_velocity).z;
            assert!((rebound - expected).abs() < 1e-10, "node {id}: {rebound}");
            let delta = hit.force * dt;
            assert!((node.velocity * node.mass - delta).norm() < 1e-11);
            impulse += delta;
            moment += hit.point_a.cross(delta);
        }
        let plate = &bodies[0];
        assert!(((plate.velocity - Vec3::Z) * plate.mass + impulse).norm() < 1e-11);
        assert!((plate.angular_velocity * plate.inertia.x + moment).norm() < 1e-11);
    }
}
