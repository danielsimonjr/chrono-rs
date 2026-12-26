//! The spindle visualization assets of the JSON wheel and the JSON force-element
//! tires against the compiled classes (src/tests/rust/tire-visual.sh,
//! tire-visual.csv): ChForceElementTire::GetVisualizationWidth, ChTire::GetRadius,
//! then per tire, wheel offset, side and visualization type the shapes that
//! ChWheel::AddVisualizationAssets and TMeasyTire, FialaTire, Pac89Tire, Pac02Tire,
//! TMsimpleTire and RigidTire::AddVisualizationAssets put on the spindle, the mesh file
//! names (ChTire::GetMeshFilename, ChWheel::GetMeshFilename) and the shape count
//! after RemoveVisualizationAssets of both parts.
//! The comparison and its tolerance are in common/tire_shapes.rs.
#[path = "common/tire_shapes.rs"]
mod tire_shapes;
use chrono_rs::{
    mbs_yaml::utils::VisualizationType,
    wheel::{
        Side, SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual, MAX_MESH_NAME,
    },
};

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

#[test]
fn tire_and_wheel_visualization_assets_match_the_compiled_classes() {
    let wheel = WheelVisual::from_json(WHEEL).unwrap();
    assert_eq!(wheel.mesh.as_deref(), Some("hmmwv/hmmwv_rim.obj"));
    let table = include_str!("tire-visual.csv");
    let (largest, records) = tire_shapes::replay(table, |i| (tire(i), wheel.clone()));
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
        ..wheel.clone()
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
