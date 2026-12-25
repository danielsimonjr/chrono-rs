//! The spindle visualization assets of the JSON wheel and the JSON force-element
//! tires against the compiled classes (src/tests/rust/tire-visual.sh,
//! tire-visual.csv): ChForceElementTire::GetVisualizationWidth, ChTire::GetRadius,
//! then per tire, wheel offset, side and visualization type the shapes that
//! ChWheel::AddVisualizationAssets and TMeasyTire, FialaTire, Pac89Tire, Pac02Tire,
//! TMsimpleTire and RigidTire::AddVisualizationAssets put on the spindle, the mesh file
//! names (ChTire::GetMeshFilename, ChWheel::GetMeshFilename) and the shape count
//! after RemoveVisualizationAssets of both parts.
//!
//! Tolerance, declared before the comparison: 1e-15 absolute on every number
//! (closed-form frames: half sums, one square root and one direction-axis
//! construction per cylinder); counts, kinds and file indices exact.
use chrono_rs::{
    mbs_yaml::utils::VisualizationType,
    wheel::{
        Side, SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual, MAX_MESH_NAME,
    },
};

const TOLERANCE: f64 = 1e-15;

const TIRES: [&str; 7] = [
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac89Tire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidTire.json"),
    include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json"),
];
const HMMWV_TIR: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.tir");
const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");

fn tire(i: usize) -> TireVisual {
    TireVisual::from_json_with(TIRES[i], |name| {
        (name == "hmmwv/tire/HMMWV_Pac02Tire.tir").then(|| HMMWV_TIR.to_owned())
    })
    .unwrap()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("tire-visual.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn close(label: &str, rust: f64, cpp: f64) -> f64 {
    let error = (rust - cpp).abs();
    assert!(error <= TOLERANCE, "{label}: {rust} against {cpp}");
    error
}

fn vis_type(code: f64) -> VisualizationType {
    match code {
        1. => VisualizationType::Primitives,
        2. => VisualizationType::Mesh,
        _ => VisualizationType::Collision,
    }
}

fn file_index(file: Option<&str>, names: &[&str]) -> f64 {
    match file {
        None => -1.,
        Some(f) => names.iter().position(|n| *n == f).map_or(2., |i| i as f64),
    }
}

#[test]
fn tire_and_wheel_visualization_assets_match_the_compiled_classes() {
    let wheel = WheelVisual::from_json(WHEEL).unwrap();
    assert_eq!(wheel.mesh.as_deref(), Some("hmmwv/hmmwv_rim.obj"));
    let tires: Vec<TireVisual> = (0..7).map(tire).collect();
    let (mut largest, mut records) = (0f64, [0; 2]);
    for row in rows() {
        let tire = &tires[row[1] as usize];
        if row[0] == 0. {
            records[0] += 1;
            largest = largest.max(close("GetVisualizationWidth", tire.width, row[2]));
            largest = largest.max(close("GetRadius", tire.radius, row[3]));
            continue;
        }
        records[1] += 1;
        let side = if row[3] == 0. {
            Side::Left
        } else {
            Side::Right
        };
        let vis = vis_type(row[4]);
        let mut spindle = SpindleVisual::new(side, row[2]).unwrap();
        assert_eq!(spindle.side(), side, "ChWheel::GetSide");
        spindle.add_wheel(&wheel, vis).unwrap();
        spindle.add_tire(tire, vis).unwrap();
        let meshes = tire.meshes.clone().unwrap_or_default();
        let names = [meshes[0].as_str(), meshes[1].as_str()];
        assert_eq!(
            file_index(spindle.tire_mesh_file(), &names),
            row[5],
            "tire GetMeshFilename {row:?}"
        );
        assert_eq!(
            file_index(wheel.mesh.as_deref(), &["hmmwv/hmmwv_rim.obj"]),
            row[6]
        );
        let shapes: Vec<(SpindlePart, SpindleShape)> =
            spindle.shapes().map(|(p, s)| (p, s.clone())).collect();
        assert_eq!(shapes.len() as f64, row[7], "shape count {row:?}");
        for (k, (part, shape)) in shapes.iter().enumerate() {
            assert_eq!(
                *part,
                [SpindlePart::Wheel, SpindlePart::Tire][k],
                "the wheel adds first"
            );
            let c = &row[8 + 10 * k..18 + 10 * k];
            let frame = shape.frame();
            let (kind, radius, height) = match shape {
                SpindleShape::Cylinder { radius, height, .. } => (0., *radius, *height),
                SpindleShape::Mesh { .. } => (1., 0., 0.),
            };
            assert_eq!(kind, c[0], "shape kind {row:?}");
            let p = frame.position;
            let q = frame.rotation;
            for (j, (r, e)) in [p.x, p.y, p.z, q.w, q.x, q.y, q.z, radius, height]
                .into_iter()
                .zip(&c[1..])
                .enumerate()
            {
                largest = largest.max(close(&format!("shape {k} entry {j} {row:?}"), r, *e));
            }
        }
        if let (6., 3., (_, SpindleShape::Mesh { file, .. })) = (row[1], row[4], &shapes[1]) {
            assert_eq!(Some(file), tire.contact_mesh.as_ref());
        }
        spindle.remove_tire();
        spindle.remove_wheel();
        assert_eq!(spindle.shapes().count() as f64, row[8 + 10 * shapes.len()]);
    }
    assert_eq!(records, [7, 84]);
    println!("tire_visual: 91 records, largest error {largest:e}");
}

#[test]
fn wheel_and_tire_shapes_are_removed_separately_and_none_adds_nothing() {
    let wheel = WheelVisual::from_json(WHEEL).unwrap();
    let tire = TireVisual::from_json(TIRES[0]).unwrap();
    let mut spindle = SpindleVisual::new(Side::Right, 0.1).unwrap();
    assert_eq!(
        spindle.offset(),
        -0.1,
        "ChWheel::m_offset mirrors a right wheel"
    );
    spindle.add_wheel(&wheel, VisualizationType::None).unwrap();
    spindle.add_tire(&tire, VisualizationType::None).unwrap();
    assert_eq!(spindle.shapes().count(), 0);
    spindle
        .add_wheel(&wheel, VisualizationType::Primitives)
        .unwrap();
    spindle.add_tire(&tire, VisualizationType::Mesh).unwrap();
    // A second add replaces the part's shape.
    spindle.add_tire(&tire, VisualizationType::Mesh).unwrap();
    assert_eq!(spindle.shapes().count(), 2);
    spindle.remove_wheel();
    let left: Vec<_> = spindle.shapes().map(|(p, s)| (p, s.clone())).collect();
    assert!(
        matches!(&left[..], [(SpindlePart::Tire, SpindleShape::Mesh { file, .. })] if file == "hmmwv/hmmwv_tire_right.obj")
    );
    spindle.remove_tire();
    assert_eq!(spindle.shapes().count(), 0);
    assert_eq!(
        spindle.tire_mesh_file(),
        Some("hmmwv/hmmwv_tire_right.obj"),
        "the name stays as in C++"
    );
    // COLLISION draws primitives, and a wheel without dimensions draws nothing.
    let bare = WheelVisual {
        radius: 0.,
        width: 0.22,
        mesh: None,
    };
    spindle
        .add_wheel(&bare, VisualizationType::Collision)
        .unwrap();
    assert_eq!(spindle.shapes().count(), 0);
    spindle
        .add_wheel(&wheel, VisualizationType::Collision)
        .unwrap();
    assert!(matches!(
        spindle.shapes().next(),
        Some((SpindlePart::Wheel, SpindleShape::Cylinder { .. }))
    ));
}

/// TMeasyTire.cpp reads `Parameters` or the load capacity; the shapes take the design of either form.
#[test]
fn a_tmeasy_tire_with_full_parameters_has_the_design_dimensions() {
    let text = chrono_rs::vehicle_models::json("Duro_TMeasyTire").unwrap();
    assert!(text.contains("\"Parameters\""));
    let tire = TireVisual::from_json(&text).unwrap();
    assert_eq!((tire.radius, tire.width), (0.47400000000000003, 0.275));
}

#[test]
fn rejected_descriptions_and_dimensions_leave_the_spindle_unchanged() {
    assert!(SpindleVisual::new(Side::Left, f64::NAN).is_none());
    assert!(
        TireVisual::from_json(WHEEL).is_none(),
        "a wheel is not a tire"
    );
    assert!(
        WheelVisual::from_json(TIRES[0]).is_none(),
        "a tire is not a wheel"
    );
    assert!(
        TireVisual::from_json(TIRES[3]).is_none(),
        "the TIR file is not supplied"
    );
    let width = TIRES[1].replace("\"Width\": 0.318\n", "\"Width\": \"wide\"\n");
    assert_ne!(width, TIRES[1]);
    assert!(
        TireVisual::from_json(&width).is_none(),
        "non-numeric visualization width"
    );
    let long = WHEEL.replace("hmmwv/hmmwv_rim.obj", &"m".repeat(MAX_MESH_NAME + 1));
    assert!(
        WheelVisual::from_json(&long).is_none(),
        "over-long mesh name"
    );
    let exact = WHEEL.replace("hmmwv/hmmwv_rim.obj", &"m".repeat(MAX_MESH_NAME));
    assert!(WheelVisual::from_json(&exact).is_some());
    // One mesh entry only: the tire keeps no mesh and draws its cylinder.
    let one = TIRES[0].replace("\"Mesh Filename Right\"", "\"Other\"");
    let one = TireVisual::from_json(&one).unwrap();
    assert_eq!(one.meshes, None);

    let wheel = WheelVisual::from_json(WHEEL).unwrap();
    let tire = TireVisual::from_json(TIRES[0]).unwrap();
    let mut spindle = SpindleVisual::new(Side::Left, 0.).unwrap();
    spindle
        .add_wheel(&wheel, VisualizationType::Primitives)
        .unwrap();
    spindle
        .add_tire(&tire, VisualizationType::Primitives)
        .unwrap();
    let before = spindle.clone();
    for bad in [-0.1, f64::NAN, f64::INFINITY] {
        let w = WheelVisual {
            radius: bad,
            ..wheel.clone()
        };
        assert!(spindle.add_wheel(&w, VisualizationType::Mesh).is_none());
        let t = TireVisual {
            width: bad,
            ..tire.clone()
        };
        assert!(spindle.add_tire(&t, VisualizationType::Mesh).is_none());
        assert_eq!(spindle, before);
    }
    let flat = TireVisual { radius: 0., ..tire };
    assert!(spindle
        .add_tire(&flat, VisualizationType::Primitives)
        .is_none());
    assert_eq!(spindle, before);
}
