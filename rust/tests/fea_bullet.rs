//! Projected contacts between triangular bar meshes, compared with Bullet
//! and ChSolverLumpedPSOR via src/tests/rust/fea-bullet.sh.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, Projection, TriangleContact},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADII: [f64; 2] = [1. / 16.; 2];

fn bars(points: [Vec3; 6], up: [bool; 6]) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for point in points {
        mesh.add_node(point, false).unwrap();
    }
    for (i, point) in points.into_iter().enumerate() {
        let anchor = point + if up[i] { Vec3::Z } else { -Vec3::Z };
        let fixed = mesh.add_node(anchor, true).unwrap();
        mesh.add_bar(i, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh
}

fn project(mesh: &mut Mesh, hits: &[TriangleContact]) -> Result<Vec<Vec3>, Error> {
    let settings = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    mesh.step_projected_mesh_contacts(DT, ExplicitMethod::SemiImplicit, &[], hits, settings)
}

#[test]
fn scalar_bullet_matches_chrono_witnesses_reactions_and_six_node_motion() {
    let points = [
        Vec3::new(-0.375, 0., 0.125),
        Vec3::new(0.625, 0., 0.125),
        Vec3::new(0., -0.5, 0.625),
        Vec3::new(0., -0.625, 0.),
        Vec3::new(0., 0.375, 0.),
        Vec3::new(-0.5, 0., -0.5),
    ];
    replay(include_str!("fea-bullet.csv"), points, RADII, false);
}

#[test]
fn three_vertex_manifold_matches_chrono_in_report_order() {
    let points = [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
        Vec3::new(-1., -1., 0.),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 2., 0.),
    ];
    replay(
        include_str!("fea-manifold.csv"),
        points,
        [1. / 32., 3. / 32.],
        true,
    );
}

fn replay(csv: &str, points: [Vec3; 6], radii: [f64; 2], manifold: bool) {
    let upper = [0, 1, 2];
    let lower = [3, 4, 5];
    let mut rows = csv.lines();
    for mu in [0., 0.5] {
        let mut mesh = bars(points, [true, true, true, false, false, false]);
        let driven = if manifold { &upper[..] } else { &upper[..1] };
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
            // The upper face is Bullet A. The CSV records the normal and
            // force on that face, while the solver reports them on B.
            let hits = mesh
                .bullet_surface_contacts(&[upper], &[lower], radii, mu)
                .unwrap();
            assert_eq!(hits.len() as f64, row[39], "friction {mu}, step {index}");
            if manifold {
                assert_eq!(row.len(), 40 + hits.len() * 13);
                let expected = match index {
                    14 | 24 if mu == 0. => 1,
                    25 if mu == 0. => 2,
                    2..=33 => 3,
                    _ => 0,
                };
                assert_eq!(hits.len(), expected);
            } else {
                assert_eq!(row.len(), 53);
                assert_eq!(hits.len(), usize::from((2..=33).contains(&index)));
                assert_eq!(
                    mesh.bullet_self_contacts(&[upper, lower], RADII[0], mu)
                        .unwrap(),
                    hits
                );
                if hits.is_empty() {
                    assert_eq!(row[40..], [0.; 13]);
                }
            }
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = project(&mut mesh, &hits).unwrap();
            assert_eq!(forces.len(), hits.len());
            assert_eq!(mesh.time(), row[2]);
            let mut reaction = Vec3::ZERO;
            for (i, (hit, force)) in hits.iter().zip(forces).enumerate() {
                assert_eq!((hit.first, hit.second, hit.friction), (upper, lower, mu));
                // A small penetration can round to coincident witnesses
                // when Bullet refreshes the manifold in single precision.
                let rounded =
                    manifold && mu == 0.5 && i == 2 && matches!(index, 16 | 18 | 20 | 22 | 25);
                assert_eq!(hit.distance == 0., rounded);
                assert!(hit.distance <= 0.);
                assert_eq!(force != Vec3::ZERO, index <= 32);
                let start = 40 + 13 * i;
                vector(start, -force, 2e-12);
                compare(start + 3, hit.distance, 1e-13);
                vector(start + 4, -hit.normal, 1e-13);
                vector(start + 7, hit.point_b, 1e-13);
                vector(start + 10, hit.point_a, 1e-13);
                reaction += force;
                // Bullet narrows the points and distance independently to float.
                let gap = (hit.point_b - hit.point_a).dot(hit.normal);
                assert!((gap - hit.distance).abs() < 1e-11);
            }
            assert_eq!(reaction != Vec3::ZERO, (2..=32).contains(&index));
            for (ids, sign) in [(upper, -1.), (lower, 1.)] {
                let mut impulse = Vec3::ZERO;
                for id in ids {
                    let node = mesh.node(id).unwrap();
                    vector(3 + 6 * id, node.position, 1e-13);
                    vector(6 + 6 * id, node.velocity, 1e-13);
                    impulse += (node.velocity - free.node(id).unwrap().velocity) * node.mass;
                }
                assert!((impulse - reaction * (sign * DT)).norm() < 1e-13);
            }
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
    for distance in [1e-15, f64::NEG_INFINITY, f64::NAN] {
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
