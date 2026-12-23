//! The Viper wheel collision mesh over a fixed box, Bullet narrow phase only
//! (src/tests/rust/mesh-viper-box.sh). Each triangle alone and the whole
//! mesh are compared with compiled Chrono: the number of contacts, then each
//! witness pair, normal and distance.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::{ConnectedAsset, TriangleMesh},
};

// The scalar detector repeats Bullet's single-precision arithmetic, so only
// the last bit of the double-precision envelope removal may differ.
const TOL: f64 = 1e-12;

fn scene(mesh: TriangleMesh, [envelope, margin, wheel_first]: [f64; 3]) -> System {
    scene_with(mesh, [envelope, margin, wheel_first], Solver::ChronoPsor)
}

fn scene_with(
    mesh: TriangleMesh,
    [envelope, margin, wheel_first]: [f64; 3],
    solver: Solver,
) -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    // ChSystemNSC solves with PSOR (ChronoPsor). The port's own projection
    // solver dispatches the scalar contacts without the incremental tree.
    world.joint_solver = solver;
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.1), Vec3::new(4., 4., 0.2)).unwrap();
    floor.fixed = true;
    floor.collision_envelope = envelope;
    floor.mesh_box_margin = margin;
    let mut wheel = Body::new(1., Vec3::new(0., 0., 0.2479)).unwrap();
    wheel.mesh = Some(CollisionMesh::new(mesh).unwrap());
    wheel.mesh_sweep_radius = 0.005;
    wheel.collision_envelope = envelope;
    if wheel_first == 1. {
        world.add_body(wheel);
        world.add_body(floor);
    } else {
        world.add_body(floor);
        world.add_body(wheel);
    }
    world
}

/// Rows of one query: distance, mesh point, box point, normal (mesh to box).
fn contacts(world: &mut System) -> Vec<[f64; 10]> {
    let wheel_id = usize::from(world.body(0).unwrap().mesh.is_none());
    world
        .contacts()
        .unwrap()
        .iter()
        .map(|hit| {
            let c = hit.contact;
            let wheel = hit.a == wheel_id;
            let (p, q, n) = if wheel {
                (c.point_a, c.point_b, c.normal)
            } else {
                (c.point_b, c.point_a, -c.normal)
            };
            [c.depth, p.x, p.y, p.z, q.x, q.y, q.z, n.x, n.y, n.z]
        })
        .collect()
}

/// One query of the table: block (envelope, margin, wheel first), kind,
/// face, face corners and contact rows.
type Query = ([f64; 3], i64, i64, [f64; 9], Vec<[f64; 10]>);

fn reference() -> Vec<Query> {
    let text = include_str!("mesh-viper-box.csv");
    let mut out: Vec<Query> = Vec::new();
    for line in text.lines() {
        let x: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let block: [f64; 3] = x[0..3].try_into().unwrap();
        let (kind, face, count) = (x[3] as i64, x[4] as i64, x[14] as usize);
        if out
            .last()
            .is_none_or(|q| (q.0, q.1, q.2) != (block, kind, face))
        {
            out.push((block, kind, face, x[5..14].try_into().unwrap(), Vec::new()));
        }
        if count > 0 {
            out.last_mut()
                .unwrap()
                .4
                .push(x[15..25].try_into().unwrap());
        }
    }
    out
}

fn compare(label: &str, expected: &[[f64; 10]], actual: &[[f64; 10]], worst: &mut f64) -> bool {
    if expected.len() != actual.len() {
        eprintln!(
            "{label}: {} contacts, expected {}",
            actual.len(),
            expected.len()
        );
        return false;
    }
    // Manifold order differs between dispatchers: match each row to the nearest.
    let mut used = vec![false; actual.len()];
    for e in expected {
        let best = actual
            .iter()
            .enumerate()
            .filter(|(i, _)| !used[*i])
            .map(|(i, a)| {
                (
                    i,
                    a.iter()
                        .zip(e)
                        .map(|(x, y)| (x - y).abs())
                        .fold(0., f64::max),
                )
            })
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((i, err)) = best else { return false };
        used[i] = true;
        *worst = worst.max(err);
        if err > TOL {
            eprintln!(
                "{label}: error {err}\n  expected {e:?}\n  actual   {:?}",
                actual[i]
            );
            return false;
        }
    }
    true
}

#[test]
fn viper_wheel_triangles_match_bullet() {
    let text = include_str!("../../data/robot/viper/col/viper_wheel.obj");
    let mesh = ConnectedAsset::from_obj(text, false, false).unwrap().mesh;
    let (v, f) = (mesh.vertices().to_vec(), mesh.faces().to_vec());
    let mut worst = 0f64;
    let mut failures = 0;
    let queries = reference();
    assert_eq!(queries.len(), 3 * (1 + f.len()));
    for (block, kind, face, corners, expected) in queries {
        for solver in [Solver::ChronoPsor, Solver::Psor] {
            let query = if kind == 0 {
                mesh.clone()
            } else {
                // Chrono reads the OBJ in single precision; so does the port.
                let points: Vec<Vec3> = f[face as usize].iter().map(|&i| v[i]).collect();
                let csv: Vec<Vec3> = corners
                    .chunks(3)
                    .map(|p| Vec3::new(p[0], p[1], p[2]))
                    .collect();
                assert_eq!(points, csv, "face {face}");
                TriangleMesh::new(points, vec![[0, 1, 2]]).unwrap()
            };
            let actual = contacts(&mut scene_with(query, block, solver));
            let label = format!("{solver:?} block {block:?} kind {kind} face {face}");
            if !compare(&label, &expected, &actual, &mut worst) {
                failures += 1;
            }
        }
    }
    eprintln!("largest error {worst:e}, {failures} failing queries");
    assert_eq!(failures, 0);
}

/// Bullet's GJK stops on triangle 88 when the triangle is shape A: the fourth
/// support lies within the equal-vertex threshold (1e-4 on a squared
/// distance, cbtVoronoiSimplexSolver.h:29) of a simplex vertex, and the
/// witness stays at an inner point 7.3 mm above the closest one. Scalar mode
/// reproduces that witness (the table above); the analytic mode gives the
/// lowest vertex, at the gap of its height minus the sweep.
#[test]
fn analytic_mode_gives_the_closest_point_of_triangle_88() {
    let text = include_str!("../../data/robot/viper/col/viper_wheel.obj");
    let mesh = ConnectedAsset::from_obj(text, false, false).unwrap().mesh;
    let corners: Vec<Vec3> = mesh.faces()[88]
        .iter()
        .map(|&i| mesh.vertices()[i])
        .collect();
    let lowest = corners[2];
    let gap = lowest.z + 0.2479 - 0.005;
    for (mode, expected) in [
        (MeshContactMode::Scalar, 0.009_329_198_859_632_015),
        (MeshContactMode::Auto, gap),
    ] {
        let triangle = TriangleMesh::new(corners.clone(), vec![[0, 1, 2]]).unwrap();
        let mut world = scene(triangle, [0.01, 0.005, 1.]);
        world.mesh_contact_mode = mode;
        let hits = contacts(&mut world);
        assert_eq!(hits.len(), 1, "{mode:?}");
        assert!((hits[0][0] - expected).abs() < 1e-7, "{mode:?} {hits:?}");
        let on_vertex =
            (hits[0][1] - lowest.x).abs() < 1e-6 && (hits[0][2] - lowest.y).abs() < 1e-6;
        assert_eq!(
            on_vertex,
            mode == MeshContactMode::Auto,
            "{mode:?} {hits:?}"
        );
    }
}
