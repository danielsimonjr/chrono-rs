use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::{ObjSurface, TriangleMesh},
};

#[test]
fn mesh_vehicle_contact_and_edge_traversal() {
    let impact = table(include_str!("mesh-vehicle-impact.csv"));
    let traverse = table(include_str!("mesh-vehicle-edge.csv"));
    assert_eq!(impact.len(), 92);
    assert_eq!(traverse.len(), 276);
    let wedge = table(include_str!("mesh-vehicle-wedge.csv"));
    assert_eq!(wedge.len(), 276);
    let mut hits = [0usize; 3];
    let mut errors = [0_f64; 5];
    for (i, path) in include_str!("mesh-vehicles.txt").lines().enumerate() {
        let bytes = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("..")
                .join(path),
        )
        .unwrap();
        let surface = ObjSurface::from_obj(&bytes, false, false).unwrap();
        let vehicle = CollisionMesh::new(surface.asset.mesh).unwrap();

        for k in 0..6 {
            let edge = k >= 4;
            let closed = k == 5;
            let trace = if closed {
                &wedge[12 * i..12 * i + 12]
            } else if edge {
                &traverse[12 * i..12 * i + 12]
            } else {
                &impact[4 * i + k..4 * i + k + 1]
            };
            let row = &trace[0];
            assert!(surface
                .source_faces
                .binary_search(&(row[2] as usize))
                .is_ok());
            let gravity = if edge { vec3(row, 16) } else { Vec3::ZERO };
            let (mut world, id) = setup(vehicle.clone(), row, gravity, !edge && k >= 2, closed);
            for (step, record) in trace.iter().enumerate() {
                assert_eq!(
                    record[..2],
                    [i as f64, if edge { (step + 1) as f64 } else { k as f64 }]
                );
                let expected = &record[if closed {
                    22
                } else if edge {
                    19
                } else {
                    16
                }..];
                assert_eq!(expected.len(), if closed { 16 } else { 13 });
                world.step(1. / 2048.).unwrap();
                let count = world.contact_reports().len();
                assert_eq!(count as f64, expected[0], "{path} case {k} step {step}");
                hits[edge as usize + closed as usize] += count;
                let b = world.body(id).unwrap();
                let wrench = world.contact_wrench(id).unwrap();
                for (j, x) in [
                    b.position,
                    b.velocity,
                    b.angular_velocity,
                    wrench.force,
                    wrench.torque,
                ]
                .into_iter()
                .take(if closed { 5 } else { 4 })
                .enumerate()
                {
                    let delta = (x - vec3(expected, 1 + 3 * j)).norm();
                    assert!(
                        delta <= [1e-11, 1e-9, 1e-9, 1e-6, 1e-8][j],
                        "{path}, case {k} step {step} field {j} error {delta}"
                    );
                    errors[j] = errors[j].max(delta);
                }
            }
        }
    }

    assert_eq!(hits, [49, 124, 234]);
    println!("hits {hits:?}, errors {errors:?}");
}

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|row| row.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn vec3(row: &[f64], start: usize) -> Vec3 {
    Vec3::new(row[start], row[start + 1], row[start + 2])
}

fn setup(
    vehicle: CollisionMesh,
    row: &[f64],
    gravity: Vec3,
    reverse: bool,
    closed: bool,
) -> (System, usize) {
    let v = |start| vec3(row, start);
    let mut world = System::new(gravity);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.125,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.01,
        ..Default::default()
    })));
    assert!(world.set_max_penetration_recovery_speed(Some(0.01)));
    let mut plate = Body::new(2., Vec3::ZERO).unwrap();
    // mesh-vehicle-impact.sh uses no envelope unless the case sets one.
    plate.collision_envelope = 0.;
    plate.fixed = true;
    plate.mesh = Some(vehicle);
    plate.mesh_sweep_radius = row[3];
    let mut tip = Body::new(2., v(10)).unwrap();
    // mesh-vehicle-impact.sh uses no envelope unless the case sets one.
    tip.collision_envelope = 0.;
    let probe = if closed {
        TriangleMesh::new(
            vec![Vec3::ZERO, v(4), v(7), v(19)],
            vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
    } else {
        TriangleMesh::new(vec![Vec3::ZERO, v(4), v(7)], vec![[0, 1, 2]])
    };
    tip.mesh = Some(CollisionMesh::new(probe.unwrap()).unwrap());
    tip.mesh_sweep_radius = row[3];
    tip.velocity = v(13);
    let id = if reverse {
        let id = world.add_body(tip);
        world.add_body(plate);
        id
    } else {
        world.add_body(plate);
        world.add_body(tip)
    };

    (world, id)
}
