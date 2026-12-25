//! The visualization and side data of the tracked part classes of the M113 and
//! Marder models ([chrono_rs::vehicle_models::tracked]) against the compiled
//! classes. Generator: src/tests/rust/models-tracked-visual.sh, which writes the
//! rows of `tracked-visual.tsv` from `GetMeshFile`, `GetVehicleSide`, `GetType`,
//! `GetTreadVisualizationMeshName` and `getArmBushingData`, and the shapes that
//! `AddVisualizationAssets` adds to the bodies of four vehicles initialized at
//! the origin, for `NONE`, `PRIMITIVES` and `MESH` (models-tracked-visual.csv).
//! Columns: vehicle, visualization type, side, body kind (1 sprocket gear, 3 idler
//! wheel, 5 first road wheel, 6 first roller, 7 first shoe, 10 its web segments),
//! body index, shape index (-1: no shape), shape type (0 mesh, 1 cylinder, 2 box,
//! 3 line, -1 none), vertex and face counts of a mesh, cylinder radius, name.
//!
//! The part of each body is the description that the vehicle description names
//! for that side. The counts of a mesh file are those of the port's Wavefront
//! reader, without normals and texture coordinates, as the model classes read
//! the files. Tolerance, declared before the comparison: radii within 1e-15 m
//! (copied parameters); counts, types and names exactly.
use chrono_rs::{
    driveline::track::{TrackAssemblyDescription, TrackedVehicleDescription, VisualShape},
    mbs_yaml::utils::VisualizationType,
    surface::ObjReport,
    vehicle_models::{
        self,
        tracked::{self, GuidePinType, ModelShape},
    },
    wheel::Side,
};

const RADIUS_TOLERANCE: f64 = 1e-15;
const VEHICLES: [&str; 5] = [
    "M113_Vehicle_SinglePin",
    "M113_Vehicle_DoublePin",
    "M113_Vehicle_BandBushing",
    "Marder_Vehicle",
    "M113_Vehicle_BandANCF",
];

/// The class that the key `key` of a description names (a key that is itself
/// a file name, such as "Idler Wheel Input File").
fn input(class: &str, key: &str) -> String {
    let json = vehicle_models::json(class).unwrap();
    let at = json.find(&format!("\"{key}\":\"")).unwrap() + key.len() + 4;
    let end = json[at..].find('"').unwrap();
    json[at..at + end].to_owned()
}

/// The part class of a body kind of one side of a vehicle.
fn part(vehicle: &str, side: usize, kind: i64) -> String {
    let assembly = match vehicle.strip_prefix("M113_Vehicle_BandANCF") {
        Some(_) => [
            "M113_TrackAssemblyBandANCFLeft",
            "M113_TrackAssemblyBandANCFRight",
        ][side]
            .to_owned(),
        None => {
            let json = vehicle_models::json(vehicle).unwrap();
            TrackedVehicleDescription::from_json(&json).unwrap().tracks[side].clone()
        }
    };
    let a = TrackAssemblyDescription::from_json(&vehicle_models::json(&assembly).unwrap()).unwrap();
    match kind {
        1 => a.sprocket.file,
        3 => input(&a.idler.file, "Idler Wheel Input File"),
        5 => input(&a.suspensions[0].file, "Road Wheel Input File"),
        6 => a.rollers[0].file.clone(),
        7 | 10 => a.shoes.file,
        _ => panic!("kind {kind}"),
    }
}

fn data(file: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{file}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

struct Shape {
    kind: i64,
    vertices: usize,
    faces: usize,
    radius: f64,
    name: String,
}

/// Type code, mesh counts, radius and name of a shape of the port.
fn port_shape(shape: &ModelShape) -> Shape {
    match shape {
        ModelShape::MeshFile { file, name } => {
            let (vertices, faces) = data(file).map_or((0, 0), |text| {
                // Every triangle that Chrono's reader emits, degenerate ones included.
                let mesh = ObjReport::from_obj(&text, false, false).unwrap();
                (mesh.vertices.len(), mesh.indices.len())
            });
            Shape {
                kind: 0,
                vertices,
                faces,
                radius: 0.,
                name: name.clone(),
            }
        }
        // The counts of the gear mesh are not compared: the port does not build it
        // (ChSprocket::CreateVisualizationMesh).
        ModelShape::GearMesh { name, .. } => Shape {
            kind: 0,
            vertices: 0,
            faces: 0,
            radius: 0.,
            name: name.clone(),
        },
        ModelShape::Primitive { shape, name } => {
            let (kind, vertices, faces, radius) = match shape {
                VisualShape::Mesh { vertices, faces } => (0, vertices.len(), faces.len(), 0.),
                VisualShape::Cylinder { radius, .. } => (1, 0, 0, *radius),
                VisualShape::Box { .. } => (2, 0, 0, 0.),
                VisualShape::Outline { .. } => (3, 0, 0, 0.),
                VisualShape::Sphere { .. } => (4, 0, 0, 0.),
            };
            Shape {
                kind,
                vertices,
                faces,
                radius,
                name: name.clone(),
            }
        }
    }
}

#[test]
fn shapes_match_the_compiled_classes() {
    let types = [
        VisualizationType::None,
        VisualizationType::Primitives,
        VisualizationType::Mesh,
    ];
    let mut checked = 0;
    let mut meshes = 0;
    let mut gear_meshes = 0;
    let lines: Vec<&str> = include_str!("models-tracked-visual.csv").lines().collect();
    let mut i = 0;
    while i < lines.len() {
        let key: Vec<&str> = lines[i].split(',').take(5).collect();
        let body: Vec<Vec<&str>> = lines[i..]
            .iter()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .take_while(|f| f[..5] == key[..])
            .collect();
        i += body.len();
        let n = |k: usize| key[k].parse::<i64>().unwrap();
        let (vehicle, vis, side, kind, index) = (n(0), n(1), n(2), n(3), n(4));
        let class = part(VEHICLES[vehicle as usize], side as usize, kind);
        let bodies = tracked::part_visuals(&class, types[vis as usize]).unwrap();
        let shapes = &bodies[if kind == 10 { 1 + index as usize } else { 0 }];
        let expected: Vec<&Vec<&str>> = body.iter().filter(|f| f[5] != "-1").collect();
        assert_eq!(shapes.len(), expected.len(), "{}", lines[i - 1]);
        for (shape, f) in shapes.iter().zip(&expected) {
            let got = port_shape(shape);
            let e = |k: usize| f[k].parse::<f64>().unwrap();
            assert_eq!(got.kind, e(6) as i64, "{f:?}");
            match shape {
                ModelShape::MeshFile { .. } => meshes += 1,
                ModelShape::GearMesh {
                    radius,
                    width,
                    delta,
                    ..
                } => {
                    // ChSprocket::CreateVisualizationMesh(0.15, 0.03, 0.02), compared vertex
                    // for vertex by the generator.
                    assert_eq!([*radius, *width, *delta], [0.15, 0.03, 0.02]);
                    assert!(e(7) > 0., "{f:?}");
                    gear_meshes += 1;
                    continue;
                }
                ModelShape::Primitive { .. } => {}
            }
            assert_eq!(got.vertices, e(7) as usize, "{f:?}");
            assert_eq!(got.faces, e(8) as usize, "{f:?}");
            assert!((got.radius - e(9)).abs() <= RADIUS_TOLERANCE, "{f:?}");
            assert_eq!(got.name, f[10], "{f:?}");
            checked += 1;
        }
    }
    println!("{checked} shapes, {meshes} mesh files, {gear_meshes} gear meshes");
    assert_eq!((checked, meshes, gear_meshes), (124, 32, 4));
}

#[test]
fn wheels_report_the_side_of_their_assembly() {
    let mut count = 0;
    for vehicle in VEHICLES {
        for side in 0..2 {
            for kind in [3, 5] {
                let class = part(vehicle, side, kind);
                let want = if side == 0 { Side::Left } else { Side::Right };
                assert_eq!(tracked::vehicle_side(&class), Some(want), "{class}");
                count += 1;
            }
            if vehicle.starts_with("Marder") {
                let class = part(vehicle, side, 6);
                let want = if side == 0 { Side::Left } else { Side::Right };
                assert_eq!(tracked::vehicle_side(&class), Some(want), "{class}");
            }
        }
    }
    assert_eq!(count, 20);
    // Classes without a side.
    assert_eq!(tracked::vehicle_side("M113_SprocketSinglePinLeft"), None);
    assert_eq!(tracked::vehicle_side("no such class"), None);
}

#[test]
fn shoes_have_a_central_guide_pin() {
    for shoe in [
        "M113_TrackShoeSinglePin",
        "M113_TrackShoeDoublePin",
        "M113_TrackShoeDoublePinTwoConnectors",
        "M113_TrackShoeBandBushing",
        "M113_TrackShoeBandANCF",
        "Marder_TrackShoeSinglePin",
    ] {
        assert_eq!(
            tracked::guide_pin_type(shoe),
            Some(GuidePinType::CentralPin),
            "{shoe}"
        );
    }
    assert_eq!(tracked::guide_pin_type("M113_IdlerWheelLeft"), None);
    for shoe in ["M113_TrackShoeBandBushing", "M113_TrackShoeBandANCF"] {
        assert_eq!(tracked::tread_mesh_name(shoe), Some("M113_Tread"));
    }
    // An ANCF web is no body: only the tread has shapes.
    for vis in [
        VisualizationType::None,
        VisualizationType::Primitives,
        VisualizationType::Mesh,
    ] {
        let bodies = |shoe| tracked::part_visuals(shoe, vis).unwrap().len();
        assert_eq!(bodies("M113_TrackShoeBandANCF"), 1);
        assert_eq!(bodies("M113_TrackShoeBandBushing"), 2);
    }
    assert_eq!(tracked::tread_mesh_name("M113_TrackShoeSinglePin"), None);
}

#[test]
fn arm_bushing_follows_use_bushings() {
    for class in ["M113_Suspension_Left", "M113_Suspension_Right"] {
        assert_eq!(tracked::arm_bushing_data(class, false), Some(None));
        let b = tracked::arm_bushing_data(class, true).unwrap().unwrap();
        // M113_Suspension.cpp:99-102.
        assert_eq!(b.linear, [35e6, 100.]);
        assert_eq!(b.rotational, [300., 100.]);
        assert_eq!(b.dof, None);
    }
    assert_eq!(
        tracked::arm_bushing_data("Marder_Suspension_Left", true),
        None
    );
    assert_eq!(tracked::arm_bushing_data("no such class", false), None);
}

#[test]
fn other_classes_have_no_visuals() {
    for class in ["M113_BrakeSimple", "M113_Suspension_Left", "no such class"] {
        assert_eq!(
            tracked::part_visuals(class, VisualizationType::Mesh),
            None,
            "{class}"
        );
    }
    // A sprocket that names a mesh file that data/vehicle does not hold, and builds
    // its mesh.
    let file = tracked::mesh_file("Marder_SprocketSinglePinRight").unwrap();
    assert!(data(file).is_none());
    let bodies =
        tracked::part_visuals("Marder_SprocketSinglePinRight", VisualizationType::Mesh).unwrap();
    let [ModelShape::GearMesh { name, .. }] = &bodies[0][..] else {
        panic!("{bodies:?}");
    };
    assert_eq!(name, "Sprocket_R");
}
