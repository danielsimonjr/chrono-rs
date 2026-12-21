use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::{ObjSurface, TriangleMesh},
};

#[test]
fn mesh_probe_hits_vehicle_faces_in_both_body_orders() {
    let mut cases = include_str!("mesh-vehicle-impact.csv").lines();
    let mut hits = 0;
    let mut errors = [0_f64; 4];
    for (i, path) in include_str!("mesh-vehicles.txt").lines().enumerate() {
        let bytes = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("..")
                .join(path),
        )
        .unwrap();
        let surface = ObjSurface::from_obj(&bytes, false, false).unwrap();
        let vehicle = CollisionMesh::new(surface.asset.mesh).unwrap();
        for k in 0..4 {
            let row: Vec<f64> = cases
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 29);
            assert_eq!(row[..2], [i as f64, k as f64]);
            assert!(surface
                .source_faces
                .binary_search(&(row[2] as usize))
                .is_ok());
            let v = |start: usize| Vec3::new(row[start], row[start + 1], row[start + 2]);
            let mut world = System::new(Vec3::ZERO);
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
            plate.fixed = true;
            plate.mesh = Some(vehicle.clone());
            plate.mesh_sweep_radius = row[3];
            let mut tip = Body::new(2., v(10)).unwrap();
            tip.mesh = CollisionMesh::new(
                TriangleMesh::new(vec![Vec3::ZERO, v(4), v(7)], vec![[0, 1, 2]]).unwrap(),
            );
            tip.mesh_sweep_radius = row[3];
            tip.velocity = v(13);
            let id = if k >= 2 {
                let id = world.add_body(tip);
                world.add_body(plate);
                id
            } else {
                world.add_body(plate);
                world.add_body(tip)
            };
            world.step(1. / 2048.).unwrap();
            let count = world.contact_reports().len();
            assert_eq!(count, row[16] as usize, "{path} case {k}");
            hits += count;
            let b = world.body(id).unwrap();
            for (j, x) in [
                b.position,
                b.velocity,
                b.angular_velocity,
                world.contact_wrench(id).unwrap().force,
            ]
            .into_iter()
            .enumerate()
            {
                let delta = (x - v(17 + 3 * j)).norm();
                assert!(
                    delta <= [1e-11, 1e-9, 1e-9, 1e-6][j],
                    "{path}, case {k}, field {j}, error {delta}"
                );
                errors[j] = errors[j].max(delta);
            }
        }
    }
    assert!(cases.next().is_none());
    assert_eq!(hits, 49);
    println!("vehicle collision contacts {hits}, maximum errors {errors:?}");
}
