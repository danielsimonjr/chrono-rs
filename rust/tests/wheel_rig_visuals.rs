//! Installed ChWheelTestRig assembly geometry in body axes.
use chrono_rs::{
    axle::{LinkShape, VisualLink},
    math::Vec3,
    mbs_yaml::utils::VisualizationType as V,
    physics::{Smc, System},
    vehicle_core::record::ShapeKind,
    vehicle_models::wrapper::VehiclePart,
    wheel::{
        TerrainParamsRigid, TerrainPatchSize, WheelAssembly, WheelRigMode, WheelRigModel,
        WheelRigSoil, WheelRigTerrain, WheelTestRig,
    },
};

fn data(name: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{name}")).unwrap()
}

fn model(case: usize, vis: V) -> WheelRigModel {
    let mut rig = WheelTestRig::new(true);
    rig.normal_load = if case < 2 { 3500. } else { 9000. };
    rig.set_visualization_type(vis);
    let size = TerrainPatchSize {
        length: 6.,
        width: 4.,
        depth: 0.,
    };
    assert!(rig.set_terrain(WheelRigTerrain::Rigid, size));
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorwein;
    assert!(world.set_smc(Some(Smc::default())));
    let tire = [
        "TMeasyTire",
        "RigidMeshTire_Coarse",
        "TMeasyTire",
        "TMsimpleTire",
    ][case];
    let suspension = match case {
        2 => Some(data("hmmwv/suspension/HMMWV_DoubleWishboneFront.json")),
        3 => Some(data("hmmwv/suspension/HMMWV_ThreeLinkIRS.json")),
        _ => None,
    };
    let assembly = WheelAssembly::from_json(
        &data("hmmwv/wheel/HMMWV_Wheel.json"),
        &data(&format!("hmmwv/tire/HMMWV_{tire}.json")),
        suspension.as_deref(),
        |file| Some(data(file)),
        true,
    )
    .unwrap();
    WheelRigModel::new(
        world,
        rig,
        &assembly,
        WheelRigSoil::Rigid(TerrainParamsRigid::default()),
        WheelRigMode::Suspend,
        0.1,
    )
    .unwrap()
}

#[test]
fn installed_assembly_visuals() {
    let rows: Vec<Vec<f64>> = include_str!("wheel-rig-visuals.csv")
        .lines()
        .map(|l| l.split(',').map(|n| n.parse().unwrap()).collect())
        .collect();
    for case in 0..4 {
        for (mode, vis) in [V::None, V::Primitives, V::Mesh, V::Collision]
            .into_iter()
            .enumerate()
        {
            let mut expected: Vec<_> = rows
                .iter()
                .filter(|r| r[0] == case as f64 && r[1] == mode as f64)
                .collect();
            assert_eq!(expected.remove(0)[2], 0.);
            let rig = model(case, vis);
            let shapes = rig.assembly_visuals().unwrap();
            assert_eq!(
                expected.len(),
                shapes.bodies.len() + shapes.links.len(),
                "case {case} mode {mode}"
            );
            // Link and body insertion orders vary. Consume each C++ shape once.
            let mut take = |actual: [f64; 11]| {
                let i = expected
                    .iter()
                    .position(|r| {
                        r[2..]
                            .iter()
                            .zip(actual)
                            .all(|(x, y)| (x - y).abs() <= 1e-10)
                    })
                    .unwrap_or_else(|| {
                        panic!("case {case} mode {mode}: {actual:?} not found in {expected:?}")
                    });
                expected.swap_remove(i);
            };
            for shape in &shapes.bodies {
                let body = rig.system().body(shape.body).unwrap();
                let tire = match shape.part {
                    VehiclePart::Tire => {
                        assert_eq!(body.position, rig.wheel_pos().unwrap());
                        1.
                    }
                    VehiclePart::Suspension => 0.,
                    _ => panic!("unexpected part"),
                };
                let item = &shape.item;
                let p = item.frame.position;
                let z = item.frame.rotation.rotate(Vec3::Z);
                let (kind, file) = match item.kind {
                    ShapeKind::Cylinder => (1., 0.),
                    ShapeKind::Trimesh => (
                        2.,
                        match item.name.as_deref().unwrap() {
                            "hmmwv/hmmwv_tire_left.obj" => 1.,
                            "hmmwv/hmmwv_tire_coarse.obj" => 2.,
                            f => panic!("unexpected mesh {f}"),
                        },
                    ),
                    _ => panic!("unexpected geometry"),
                };
                take([
                    kind,
                    tire,
                    p.x,
                    p.y,
                    p.z,
                    z.x,
                    z.y,
                    z.z,
                    item.radius,
                    item.height,
                    file,
                ]);
            }
            for &(part, link) in &shapes.links {
                assert_eq!(part, VehiclePart::Suspension);
                let (role, shape) = match link {
                    VisualLink::Tsda(i, s) => {
                        assert!(rig.system().spring_state(i).is_some());
                        (0., s)
                    }
                    VisualLink::Distance(i, s) => {
                        assert!(rig.system().joints.get(i).is_some());
                        (2., s)
                    }
                };
                let (kind, r, n, t) = match shape {
                    LinkShape::Spring {
                        radius,
                        resolution,
                        turns,
                    } => (3., radius, resolution as f64, turns),
                    LinkShape::Segment => (4., 0., 0., 0.),
                };
                take([kind, role, 0., 0., 0., 0., 0., 0., r, n, t]);
            }
            assert!(expected.is_empty());
        }
    }
}
