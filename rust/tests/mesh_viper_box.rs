//! The Viper wheel collision mesh over a fixed box, Bullet narrow phase only
//! (src/tests/rust/mesh-viper-box.sh). Each triangle alone and the whole
//! mesh are compared with compiled Chrono: the number of contacts, then each
//! witness pair, normal and distance.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, Nsc, System},
    surface::{ConnectedAsset, TriangleMesh},
};

// The scalar detector repeats Bullet's single-precision arithmetic, so only
// the last bit of the double-precision envelope removal may differ.
const TOL: f64 = 1e-12;

fn scene(mesh: TriangleMesh) -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    // ChSystemNSC solves with PSOR.
    world.joint_solver = Solver::ChronoPsor;
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.1), Vec3::new(4., 4., 0.2)).unwrap();
    floor.fixed = true;
    floor.collision_envelope = 0.01;
    floor.mesh_box_margin = 0.005;
    let mut wheel = Body::new(1., Vec3::new(0., 0., 0.2479)).unwrap();
    wheel.mesh = Some(CollisionMesh::new(mesh).unwrap());
    wheel.mesh_sweep_radius = 0.005;
    wheel.collision_envelope = 0.01;
    world.add_body(floor);
    world.add_body(wheel);
    world
}

/// Rows of one query: distance, mesh point, box point, normal (mesh to box).
fn contacts(world: &mut System) -> Vec<[f64; 10]> {
    world
        .contacts()
        .unwrap()
        .iter()
        .map(|hit| {
            let c = hit.contact;
            let (p, q, n) = if hit.a == 1 {
                (c.point_a, c.point_b, c.normal)
            } else {
                (c.point_b, c.point_a, -c.normal)
            };
            [c.depth, p.x, p.y, p.z, q.x, q.y, q.z, n.x, n.y, n.z]
        })
        .collect()
}

/// One query of the table: kind, face, face corners and contact rows.
type Query = (i64, i64, [f64; 9], Vec<[f64; 10]>);

fn reference() -> Vec<Query> {
    let text = include_str!("mesh-viper-box.csv");
    let mut out: Vec<Query> = Vec::new();
    for line in text.lines() {
        let x: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let (kind, face, count) = (x[0] as i64, x[1] as i64, x[11] as usize);
        if out.last().is_none_or(|q| (q.0, q.1) != (kind, face)) {
            out.push((kind, face, x[2..11].try_into().unwrap(), Vec::new()));
        }
        if count > 0 {
            out.last_mut()
                .unwrap()
                .3
                .push(x[12..22].try_into().unwrap());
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
    for (kind, face, corners, expected) in reference() {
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
        let actual = contacts(&mut scene(query));
        if !compare(
            &format!("kind {kind} face {face}"),
            &expected,
            &actual,
            &mut worst,
        ) {
            failures += 1;
        }
    }
    eprintln!("largest error {worst:e}, {failures} failing queries");
    assert_eq!(failures, 0);
}
