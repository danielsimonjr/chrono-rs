//! Projected contacts between triangular bar meshes, compared with Bullet
//! and ChSolverLumpedPSOR via src/tests/rust/fea-bullet{,-rigid}.sh.
use chrono_rs::{
    fea::{
        triangle_reactions, Error, ExplicitMethod, Mesh, Projection, TriangleContact,
        TriangleImpact,
    },
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADII: [f64; 2] = [1. / 16.; 2];
const ENVELOPES: [f64; 2] = [1. / 256., 1. / 128.];

fn bars<const N: usize>(points: [Vec3; N], up: [bool; N]) -> Mesh {
    supported_nodes(points, up, N)
}

fn supported_nodes<const N: usize>(points: [Vec3; N], up: [bool; N], free: usize) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (i, point) in points.into_iter().enumerate() {
        mesh.add_node(point, i >= free).unwrap();
    }
    for (i, point) in points.into_iter().take(free).enumerate() {
        let anchor = point + if up[i] { Vec3::Z } else { -Vec3::Z };
        let fixed = mesh.add_node(anchor, true).unwrap();
        mesh.add_bar(i, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh
}

fn projection() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

fn project(mesh: &mut Mesh, hits: &[TriangleContact]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_mesh_contacts(DT, ExplicitMethod::SemiImplicit, &[], hits, projection())
}

fn impact(mesh: &mut Mesh, hits: &[TriangleImpact]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_mesh_impacts(DT, ExplicitMethod::SemiImplicit, &[], hits, projection())
}

enum Scene {
    Crossing,
    Bounce,
    Envelope,
    Rebound,
    Manifold,
    Rigid,
    Seam,
    Patches,
}

impl Scene {
    fn uses_envelopes(&self) -> bool {
        matches!(self, Self::Envelope | Self::Rebound)
    }

    fn single_contact(&self) -> bool {
        matches!(
            self,
            Self::Crossing | Self::Bounce | Self::Envelope | Self::Rebound
        )
    }

    fn face_pairs_in_order(&self, step: usize, mu: f64) -> &'static [[usize; 2]] {
        match self {
            Self::Bounce if matches!(step, 2 | 6 | 11 | 16 | 21 | 26 | 31) => &[[0, 0]],
            Self::Envelope if step <= 44 => &[[0, 0]],
            Self::Rebound if step <= 43 => &[[0, 0]],
            Self::Bounce | Self::Envelope | Self::Rebound => &[],
            _ if !(2..=33).contains(&step) => &[],
            Self::Crossing => &[[0, 0]],
            Self::Manifold if mu == 0. && matches!(step, 14 | 24) => &[[0, 0]],
            Self::Manifold if mu == 0. && step == 25 => &[[0, 0]; 2],
            Self::Manifold | Self::Rigid => &[[0, 0]; 3],
            Self::Seam if mu == 0. && matches!(step, 19 | 27) => &[[0, 1]; 2],
            Self::Seam => &[[0, 0], [0, 1], [0, 1]],
            Self::Patches if mu == 0. && step == 29 => &[[1, 1], [0, 1], [0, 1]],
            Self::Patches if mu == 0.5 && matches!(step, 13 | 21 | 22 | 29 | 30) => {
                &[[0, 0], [1, 1], [0, 1]]
            }
            Self::Patches => &[[0, 0], [1, 1], [0, 1], [0, 1]],
        }
    }
}

// Undo the envelope offsets before reconstructing the single-precision
// dot product from cbtPersistentManifold::refreshContactPoints.
fn refreshed_gap(hit: &TriangleContact, envelopes: [f64; 2]) -> f64 {
    let component = |a: f64, b: f64, n: f64| (b as f32 - a as f32) * n as f32;
    let n = hit.normal;
    let a = hit.point_a + n * envelopes[0];
    let b = hit.point_b - n * envelopes[1];
    f64::from(component(a.x, b.x, n.x) + component(a.y, b.y, n.y) + component(a.z, b.z, n.z))
        + envelopes[0]
        + envelopes[1]
}

fn crossing(gap: f64) -> [Vec3; 6] {
    [
        Vec3::new(-0.375, 0., 0.125 + gap),
        Vec3::new(0.625, 0., 0.125 + gap),
        Vec3::new(0., -0.5, 0.625 + gap),
        Vec3::new(0., -0.625, 0.),
        Vec3::new(0., 0.375, 0.),
        Vec3::new(-0.5, 0., -0.5),
    ]
}

#[test]
fn scalar_bullet_matches_chrono_witnesses_reactions_and_six_node_motion() {
    replay(
        include_str!("fea-bullet.csv"),
        crossing(0.),
        Scene::Crossing,
    );
}

#[test]
fn unequal_envelopes_match_chrono_approach_and_release() {
    replay(
        include_str!("fea-envelope.csv"),
        crossing(1. / 512.),
        Scene::Envelope,
    );
}

#[test]
fn swept_triangle_impacts_match_chrono_rebound_and_release() {
    replay(
        include_str!("fea-bullet-rebound.csv"),
        crossing(1. / 512.),
        Scene::Rebound,
    );
}

#[test]
fn zero_envelope_impacts_match_chrono_bounces() {
    replay(
        include_str!("fea-bullet-bounce.csv"),
        crossing(0.),
        Scene::Bounce,
    );
}

fn nested_triangles() -> [Vec3; 6] {
    [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
        Vec3::new(-1., -1., 0.),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 2., 0.),
    ]
}

#[test]
fn three_vertex_manifold_matches_chrono_in_report_order() {
    replay(
        include_str!("fea-manifold.csv"),
        nested_triangles(),
        Scene::Manifold,
    );
}

#[test]
fn fixed_lower_nodes_match_chrono_rigid_triangle_support() {
    replay(
        include_str!("fea-bullet-rigid.csv"),
        nested_triangles(),
        Scene::Rigid,
    );
}

#[test]
fn contacts_across_a_moving_seam_match_chrono_face_ids_and_solver_order() {
    let points = [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
        Vec3::new(-1., -1., 0.),
        Vec3::new(1.125, -1., 0.),
        Vec3::new(-1., 1.125, 0.),
        Vec3::new(1.125, 1.125, 0.),
    ];
    replay(include_str!("fea-bullet-seam.csv"), points, Scene::Seam);
}

#[test]
fn two_triangle_patches_match_chrono_face_pairs_and_solver_order() {
    let points = [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
        Vec3::new(-1., -1., 0.),
        Vec3::new(1.125, -1., 0.),
        Vec3::new(-1., 1.125, 0.),
        Vec3::new(1.125, 1.125, 0.),
        Vec3::new(0.25, 0.25, 0.125),
    ];
    replay(
        include_str!("fea-bullet-patches.csv"),
        points,
        Scene::Patches,
    );
}

fn replay<const N: usize>(csv: &str, points: [Vec3; N], scene: Scene) {
    let upper: &[[usize; 3]] = match scene {
        Scene::Patches => &[[0, 1, 2], [1, 7, 2]],
        _ => &[[0, 1, 2]],
    };
    let lower: &[[usize; 3]] = match scene {
        Scene::Seam | Scene::Patches => &[[3, 4, 5], [4, 6, 5]],
        _ => &[[3, 4, 5]],
    };
    let on_upper = std::array::from_fn(|i| upper.iter().any(|face| face.contains(&i)));
    let upper_ids: Vec<_> = (0..N).filter(|&i| on_upper[i]).collect();
    let (driven, radii) = if scene.single_contact() {
        (&upper_ids[..1], RADII)
    } else {
        (&upper_ids[..], [1. / 32., 3. / 32.])
    };
    let envelopes = if scene.uses_envelopes() {
        ENVELOPES
    } else {
        [0.; 2]
    };
    let rigid = matches!(scene, Scene::Rigid);
    let free_nodes = if rigid { 3 } else { N };
    let count = 3 + 6 * free_nodes;
    let fields = match scene {
        Scene::Patches => 15,
        Scene::Seam => 14,
        _ => 13,
    };
    let mut rows = csv.lines();
    for mu in [0., 0.5] {
        let mut mesh = supported_nodes(points, on_upper, free_nodes);
        for &id in driven {
            mesh.set_load(id, Vec3::new(1., 0., -8.)).unwrap();
        }
        for index in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[..3], [mu, index as f64, index as f64 * DT]);
            if index == 33 {
                for &id in driven {
                    mesh.set_load(id, Vec3::Z * 8.).unwrap();
                }
            }
            let compare = |column: usize, value: f64, tolerance: f64| {
                let expected = row[column];
                assert!(
                    (value - expected).abs() < tolerance,
                    "friction {mu}, step {index}, field {column}, {value} vs {expected}",
                );
            };
            let vector = |column: usize, v: Vec3, tolerance| {
                for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    compare(column + i, x, tolerance);
                }
            };
            // Bullet registers the fixed rigid body before the FEA surface.
            let hits = if rigid {
                mesh.bullet_surface_contacts(lower, upper, [radii[1], radii[0]], mu)
            } else if scene.uses_envelopes() {
                mesh.bullet_surface_contacts_with_envelopes(upper, lower, radii, envelopes, mu)
            } else {
                mesh.bullet_surface_contacts(upper, lower, radii, mu)
            }
            .unwrap();
            assert_eq!(hits.len() as f64, row[count], "friction {mu}, step {index}");
            let face_order = scene.face_pairs_in_order(index, mu);
            assert_eq!(hits.len(), face_order.len());
            if matches!(scene, Scene::Crossing | Scene::Bounce) {
                assert_eq!(
                    mesh.bullet_self_contacts(&[upper[0], lower[0]], RADII[0], mu)
                        .unwrap(),
                    hits
                );
            }
            let end = count + 1 + hits.len() * fields;
            if scene.single_contact() {
                assert_eq!(row.len(), 53);
                if hits.is_empty() {
                    assert_eq!(row[40..], [0.; 13]);
                }
            } else {
                assert_eq!(row.len(), end + if rigid { 6 } else { 0 });
            }
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = if matches!(scene, Scene::Rebound | Scene::Bounce) {
                let impacts: Vec<_> = hits
                    .iter()
                    .map(|&contact| TriangleImpact {
                        contact,
                        restitution: 0.75,
                        bounce_threshold: 1. / 128.,
                    })
                    .collect();
                impact(&mut mesh, &impacts)
            } else {
                project(&mut mesh, &hits)
            }
            .unwrap();
            assert_eq!(forces.len(), hits.len());
            assert_eq!(mesh.time(), row[2]);
            if rigid {
                let [floor, upper] = triangle_reactions(&hits, &forces, Vec3::ZERO).unwrap();
                vector(end, floor.0, 2e-12);
                vector(end + 3, floor.1, 2e-12);
                assert_eq!(floor.0, -upper.0);
            }
            let loaded = match scene {
                Scene::Bounce => !hits.is_empty(),
                Scene::Rebound => {
                    matches!(index, 5 | 13 | 14 | 19 | 20 | 25 | 26 | 31)
                        || (index == 30 && mu == 0.)
                }
                Scene::Envelope => (5..=32).contains(&index),
                _ => (2..=32).contains(&index),
            };
            let mut reaction = Vec3::ZERO;
            for (i, (hit, force)) in hits.iter().zip(forces).enumerate() {
                let mut start = count + 1 + fields * i;
                let [a, b] = face_order[i];
                // The CSV always reports the force and normal on the upper
                // face. The solver reports them on the second surface.
                let (top, bottom, force, normal) = if rigid {
                    (hit.second, hit.first, force, hit.normal)
                } else {
                    (hit.first, hit.second, -force, -hit.normal)
                };
                assert_eq!(
                    (top, bottom, hit.friction),
                    (upper[a], lower[b], mu),
                    "friction {mu}, step {index}, contact {i}"
                );
                if matches!(scene, Scene::Patches) {
                    assert_eq!(
                        a as f64, row[start],
                        "friction {mu}, step {index}, contact {i}"
                    );
                    start += 1;
                }
                if matches!(scene, Scene::Seam | Scene::Patches) {
                    assert_eq!(
                        b as f64, row[start],
                        "friction {mu}, step {index}, contact {i}"
                    );
                    start += 1;
                }
                // A small penetration can round to coincident witnesses
                // when Bullet refreshes the manifold in single precision.
                let rounded = match scene {
                    Scene::Rigid => index >= 16,
                    Scene::Manifold => {
                        mu == 0.5 && i == 2 && matches!(index, 16 | 18 | 20 | 22 | 25)
                    }
                    _ => false,
                };
                assert_eq!(hit.distance == 0., rounded);
                let separated = match scene {
                    Scene::Rebound => true,
                    Scene::Envelope => matches!(index, 1..=8 | 34..=44),
                    _ => false,
                };
                assert_eq!(hit.distance > 0., separated);
                assert_eq!(force != Vec3::ZERO, loaded);
                vector(start, force, 2e-12);
                compare(start + 3, hit.distance, 1e-13);
                vector(start + 4, normal, 1e-13);
                vector(
                    start + 7,
                    if rigid { hit.point_a } else { hit.point_b },
                    1e-13,
                );
                vector(
                    start + 10,
                    if rigid { hit.point_b } else { hit.point_a },
                    1e-13,
                );
                reaction += force;
                assert_eq!(refreshed_gap(hit, envelopes), hit.distance);
            }
            assert_eq!(reaction != Vec3::ZERO, loaded);
            let mut impulses = [Vec3::ZERO; 2];
            for (id, top) in on_upper.iter().copied().enumerate() {
                let node = mesh.node(id).unwrap();
                if id >= free_nodes {
                    assert_eq!((node.position, node.velocity), (points[id], Vec3::ZERO));
                    continue;
                }
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
                impulses[usize::from(top)] +=
                    (node.velocity - free.node(id).unwrap().velocity) * node.mass;
            }
            if !rigid {
                assert!((impulses[0] + reaction * DT).norm() < 1e-13);
            }
            assert!((impulses[1] - reaction * DT).norm() < 1e-13);
        }
    }
    assert!(rows.next().is_none());
}

fn parallel() -> Mesh {
    let h = Vec3::Z / 8.;
    bars(
        [Vec3::ZERO, Vec3::X, Vec3::Y, h, h + Vec3::X, h + Vec3::Y],
        [false, false, false, true, true, true],
    )
}

fn contact() -> TriangleContact {
    let center = Vec3::new(0.25, 0.25, 1. / 16.);
    TriangleContact {
        first: [0, 1, 2],
        second: [3, 5, 4],
        point_a: center,
        point_b: center,
        normal: Vec3::Z,
        distance: 0.,
        friction: 0.,
    }
}

#[test]
fn envelope_expands_the_search_without_moving_the_physical_witnesses() {
    let gap = 1. / 512.;
    let mesh = bars(crossing(gap), [true, true, true, false, false, false]);
    let faces = [[0, 1, 2], [3, 4, 5]];
    let pair = |envelopes| {
        mesh.bullet_surface_contacts_with_envelopes(&faces[..1], &faces[1..], RADII, envelopes, 0.5)
            .unwrap()
    };
    let same = |env| {
        mesh.bullet_self_contacts_with_envelope(&faces, RADII[0], env, 0.5)
            .unwrap()
    };
    // Strict cutoff, including a double precision increment lost when
    // Chrono stores the envelope in a single precision field.
    for env in [0., gap / 2., (gap / 2.).next_up()] {
        assert!(pair([env; 2]).is_empty());
        assert!(same(env).is_empty());
    }
    let expected = [TriangleContact {
        first: faces[0],
        second: faces[1],
        point_a: Vec3::Z * (RADII[0] + gap),
        point_b: Vec3::Z * RADII[1],
        normal: -Vec3::Z,
        distance: gap,
        friction: 0.5,
    }];
    assert_eq!(same(gap), expected);
    assert_eq!(pair([gap; 2]), expected);
    assert_eq!(pair([0., 2. * gap]), expected);
    assert_eq!(pair(ENVELOPES), expected);
}

#[test]
fn a_positive_gap_allows_limited_approach() {
    let mut mesh = parallel();
    mesh.set_load(3, -Vec3::Z * 8.).unwrap();
    // Unconstrained closing speed is 2*DT. Stabilization allows 3/4 of
    // the gap to close this step. The penetration recovery cap does not
    // clamp this approach speed. Combined inverse mass is 3/8 per kg.
    for (distance, expected) in [(DT * DT, 10. / 3.), (4. * DT * DT, 0.)] {
        let hit = TriangleContact {
            distance,
            point_b: contact().point_a + Vec3::Z * distance,
            ..contact()
        };
        let force = project(&mut mesh.clone(), &[hit]).unwrap()[0];
        assert!((force - Vec3::Z * expected).norm() < 1e-13);
    }
}

#[test]
fn rebound_requires_strict_predicted_speed_and_gap_checks() {
    let mut mesh = parallel();
    // Both faces translate toward each other at DT after the free step.
    // Restitution 1/2 would yield DT of relative speed away from contact.
    for id in 0..6 {
        mesh.set_load(id, Vec3::Z * if id < 3 { 2. } else { -2. })
            .unwrap();
    }
    let threshold = DT;
    let travel = DT * threshold;
    let valid = threshold.next_down();
    let center = contact().point_a;
    for (bounce_threshold, distance, target) in [
        (threshold, 0., 0.),
        (valid, 0., threshold),
        (valid, travel, -0.75 * threshold),
        (valid, travel.next_down(), threshold),
    ] {
        let hit = TriangleImpact {
            contact: TriangleContact {
                distance,
                point_b: center + Vec3::Z * distance,
                ..contact()
            },
            restitution: 0.5,
            bounce_threshold,
        };
        let mut trial = mesh.clone();
        let forces = impact(&mut trial, &[hit]).unwrap();
        // Combined inverse mass at the two interior witnesses is 3/8.
        let expected = (2. * DT + target) / (DT * (3. / 8.));
        assert!((forces[0] - Vec3::Z * expected).norm() < 1e-13);
        let speed = |id| trial.node(id).unwrap().velocity.z;
        let face_speed = |i| 0.5 * speed(i) + 0.25 * (speed(i + 1) + speed(i + 2));
        assert!((face_speed(3) - face_speed(0) - target).abs() < 1e-14);
    }
    let plain = TriangleImpact::from(contact());
    assert_eq!((plain.restitution, plain.bounce_threshold), (0., 0.1));
    let mut trial = mesh.clone();
    assert_eq!(
        impact(&mut trial, &[plain]).unwrap(),
        project(&mut mesh, &[contact()]).unwrap()
    );
    unchanged(&trial, &mesh);
}

#[test]
fn one_sided_fixed_face_reports_three_distinct_vertex_reactions() {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p, true).unwrap();
    }
    let corner = Vec3::new(0.25, 0.25, 1. / 16.);
    let points = [corner, corner + Vec3::Y / 8., corner + Vec3::X / 8.];
    for p in points {
        mesh.add_node(p, false).unwrap();
    }
    for (id, p) in points.into_iter().enumerate() {
        let anchor = mesh.add_node(p + Vec3::Z, true).unwrap();
        mesh.add_bar(id + 3, anchor, 0.25, 16., 400., 1. / 64.)
            .unwrap();
    }
    let radii = [1. / 32., 3. / 32.];
    let query = |floor| {
        mesh.bullet_surface_contacts(&[floor], &[[3, 4, 5]], radii, 0.)
            .unwrap()
    };
    assert!(query([0, 2, 1]).is_empty());
    let hits = query([0, 1, 2]);
    assert_eq!(hits.len(), 3);
    for (hit, p) in hits.iter().zip(points) {
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.distance, -1. / 16.);
        assert_eq!(hit.point_a, p - Vec3::Z / 32.);
        assert_eq!(hit.point_b, p - Vec3::Z * radii[1]);
    }
    // Each independent 2 kg vertex reaches the 1/256 m/s recovery cap.
    assert_eq!(project(&mut mesh, &hits).unwrap(), [Vec3::Z; 3]);
}

#[test]
fn contact_force_acts_on_the_second_face_with_opposite_weighted_impulses() {
    let mut mesh = parallel();
    mesh.set_load(3, -Vec3::Z * 8.).unwrap();
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    let hit = contact();
    let reverse = TriangleContact {
        first: hit.second,
        second: hit.first,
        normal: -hit.normal,
        ..hit
    };
    // The two triangles have weights 1/2, 1/4, 1/4 and nodal masses
    // of 2 kg. Their combined inverse mass at the witness is 3/8.
    let expected = Vec3::Z * (2. / (3. / 8.));
    for (hit, sign) in [(hit, 1.), (reverse, -1.)] {
        let mut trial = mesh.clone();
        let force = project(&mut trial, &[hit]).unwrap();
        assert_eq!(force.len(), 1);
        assert!((force[0] - expected * sign).norm() < 1e-13);
        for (id, weight) in [-0.5, -0.25, -0.25, 0.5, 0.25, 0.25]
            .into_iter()
            .enumerate()
        {
            let node = trial.node(id).unwrap();
            let dv = node.velocity - free.node(id).unwrap().velocity;
            assert!((dv * node.mass - expected * (weight * DT)).norm() < 1e-13);
        }
    }
}

fn unchanged(mesh: &Mesh, original: &Mesh) {
    assert_eq!(mesh.time(), original.time());
    for id in 0..12 {
        let a = mesh.node(id).unwrap();
        let b = original.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn invalid_second_contact_rejects_the_whole_step() {
    let mut mesh = parallel();
    mesh.set_load(3, -Vec3::Z * 8.).unwrap();
    let original = mesh.clone();
    let hit = contact();
    let mut reject = |bad, error| {
        assert_eq!(project(&mut mesh, &[hit, bad]), Err(error));
        unchanged(&mesh, &original);
    };
    reject(
        TriangleContact {
            first: [0, 1, 12],
            ..hit
        },
        Error::InvalidNode,
    );
    let bad = Error::InvalidProjection;
    for first in [[0, 0, 1], [0, 1, 3]] {
        reject(TriangleContact { first, ..hit }, bad);
    }
    for normal in [Vec3::ZERO, Vec3::Z * 2., Vec3::new(0., 0., f64::NAN)] {
        reject(TriangleContact { normal, ..hit }, bad);
    }
    for distance in [f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        reject(TriangleContact { distance, ..hit }, bad);
    }
    for friction in [-0.01, f64::INFINITY, f64::NAN] {
        reject(TriangleContact { friction, ..hit }, bad);
    }
    reject(
        TriangleContact {
            point_a: Vec3::new(f64::NAN, 0., 0.),
            ..hit
        },
        bad,
    );
    reject(
        TriangleContact {
            point_b: Vec3::new(0., f64::INFINITY, 0.),
            ..hit
        },
        bad,
    );
}

#[test]
fn invalid_impact_settings_and_collapsed_prediction_abort_projection() {
    let mut mesh = parallel();
    mesh.set_load(3, -Vec3::Z * 8.).unwrap();
    let original = mesh.clone();
    let hit = TriangleImpact::from(contact());
    let mut reject = |bad| {
        assert_eq!(
            impact(&mut mesh, &[hit, bad]),
            Err(Error::InvalidProjection)
        );
        unchanged(&mesh, &original);
    };
    for restitution in [-0.01, 1.01, f64::INFINITY, f64::NAN] {
        reject(TriangleImpact { restitution, ..hit });
    }
    for bounce_threshold in [-0.01, f64::INFINITY, f64::NAN] {
        reject(TriangleImpact {
            bounce_threshold,
            ..hit
        });
    }
    // Rebound samples the velocity field on the predicted triangles.
    // Translate node 4 onto node 3, keeping both supporting bars intact.
    let mut mesh = parallel();
    mesh.set_load(4, -Vec3::X * (2. / (DT * DT))).unwrap();
    let before = mesh.clone();
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    assert_eq!(
        free.node(3).unwrap().position,
        free.node(4).unwrap().position
    );
    let active = TriangleImpact {
        restitution: 0.5,
        ..hit
    };
    assert_eq!(impact(&mut mesh, &[active]), Err(Error::InvalidProjection));
    unchanged(&mesh, &before);
}

#[test]
fn invalid_surfaces_and_parameters_reject_before_collision() {
    let mesh = parallel();
    let original = mesh.clone();
    let a = [contact().first];
    let b = [contact().second];
    let invalid = Err(Error::InvalidProjection);
    let query = |faces: &[[usize; 3]]| mesh.bullet_surface_contacts(&a, faces, RADII, 0.);
    assert_eq!(query(&[[3, 5, 12]]), Err(Error::InvalidNode));
    assert_eq!(query(&[[3, 5, 1]]), invalid);
    assert_eq!(query(&[[3, 5, 5]]), invalid);
    assert_eq!(query(&[b[0], [3, 4, 5]]), invalid);
    for radii in [
        [0.; 2],
        [-0.01, 0.1],
        [f64::NAN, 0.1],
        [0.1, f64::INFINITY],
        [f64::MAX; 2],
    ] {
        assert_eq!(mesh.bullet_surface_contacts(&a, &b, radii, 0.), invalid);
    }
    for mu in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.bullet_surface_contacts(&a, &b, RADII, mu), invalid);
    }
    for bad in [-0.01, f64::NAN, f64::INFINITY, f64::MAX] {
        for envelopes in [[bad, 0.1], [0.1, bad]] {
            assert_eq!(
                mesh.bullet_surface_contacts_with_envelopes(&a, &b, RADII, envelopes, 0.),
                invalid
            );
        }
        assert_eq!(
            mesh.bullet_self_contacts_with_envelope(&[a[0], b[0]], RADII[0], bad, 0.),
            invalid
        );
    }
    unchanged(&mesh, &original);
}

#[test]
fn projected_triangle_motion_that_collapses_a_bar_rolls_back() {
    let mut mesh = parallel();
    // Free motion raises node 0 by two metres. The impulse shares this
    // equally with node 3, moving it exactly onto its fixed anchor.
    mesh.set_load(0, Vec3::Z * (4. / (DT * DT))).unwrap();
    let before = mesh.clone();
    mesh.clone().step(DT).unwrap();
    let point = Vec3::Z / 16.;
    let hit = TriangleContact {
        point_a: point,
        point_b: point,
        ..contact()
    };
    assert_eq!(project(&mut mesh, &[hit]), Err(Error::DegenerateBar));
    unchanged(&mesh, &before);
}

#[test]
fn self_contact_excludes_shared_ids_but_not_distinct_coincident_nodes() {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for p in [
        Vec3::ZERO,
        Vec3::X,
        Vec3::Y,
        Vec3::ZERO,
        Vec3::new(0.25, 0.5, 0.0625),
        Vec3::new(0.5, 0.25, 0.0625),
    ] {
        mesh.add_node(p, false).unwrap();
    }
    let faces = [[0, 1, 2], [3, 4, 5]];
    let hits = mesh.bullet_self_contacts(&faces, RADII[0], 0.).unwrap();
    assert_eq!(hits.len(), 2);
    assert_eq!(
        hits,
        mesh.bullet_surface_contacts(&faces[..1], &faces[1..], RADII, 0.)
            .unwrap()
    );
    assert!(mesh
        .bullet_self_contacts(&[faces[0], [0, 4, 5]], RADII[0], 0.)
        .unwrap()
        .is_empty());
    for radius in [0., -1., f64::INFINITY, f64::NAN] {
        assert!(mesh.bullet_self_contacts(&faces, radius, 0.).is_err());
    }
}
