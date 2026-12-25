//! Track shoe, sprocket and track assembly description files of the tracked vehicles
//! (M113, M113_RS and Marder), read by the Rust readers and compared with the values
//! that the real Chrono file constructors hold. The CSV comes from
//! src/tests/rust/track-parts.sh. Tolerance: the numbers come straight from the JSON
//! text, so only the decimal conversion differs (RapidJSON parses with a few ulp of
//! error): 2e-15 relative to the expected value. Material coefficients are Chrono
//! floats and compare exactly.
use chrono_rs::{
    driveline::track::{
        ChainKind, DoublePinShoeSpec, ShapeKind, SinglePinShoe, SinglePinSpec,
        TrackAssemblyDescription, TrackBrake, TrackShoe, TrackSprocket,
    },
    math::Vec3,
};

const TOLERANCE: f64 = 2e-15;

const SHOES: [&str; 4] = [
    "M113/track_shoe/M113_TrackShoeSinglePin.json",
    "M113/track_shoe/M113_TrackShoeDoublePin.json",
    "M113_RS/track_shoe/M113_TrackShoeSinglePin.json",
    "Marder/track_shoe/singlePin.json",
];
const BRAKES: [&str; 6] = [
    "M113/brake/M113_TrackBrakeSimple.json",
    "M113/brake/M113_TrackBrakeShafts.json",
    "M113_RS/brake/M113_TrackBrakeSimple.json",
    "M113_RS/brake/M113_TrackBrakeShafts.json",
    "Marder/brake/brake_simple.json",
    "Marder/brake/brake_shafts.json",
];
const SPROCKETS: [&str; 10] = [
    "M113/sprocket/M113_SprocketSinglePin_Left.json",
    "M113/sprocket/M113_SprocketSinglePin_Right.json",
    "M113/sprocket/M113_SprocketDoublePin_Left.json",
    "M113/sprocket/M113_SprocketDoublePin_Right.json",
    "M113_RS/sprocket/M113_SprocketSinglePin_Left.json",
    "M113_RS/sprocket/M113_SprocketSinglePin_Right.json",
    "Marder/sprocket/sprocketSingle0.json",
    "Marder/sprocket/sprocketSingle1.json",
    "M113/sprocket/M113_SprocketBand_Left.json",
    "M113/sprocket/M113_SprocketBand_Right.json",
];
const ASSEMBLIES: [&str; 16] = [
    "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblySinglePin_Right.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Right.json",
    "Marder/track_assembly/assembly_sp_bushings_shafts_0.json",
    "Marder/track_assembly/assembly_sp_bushings_shafts_1.json",
    "Marder/track_assembly/assembly_sp_bushings_simple_0.json",
    "Marder/track_assembly/assembly_sp_bushings_simple_1.json",
    "Marder/track_assembly/assembly_sp_joints_shafts_0.json",
    "Marder/track_assembly/assembly_sp_joints_shafts_1.json",
    "M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json",
    "M113/track_assembly/M113_TrackAssemblyBandBushing_Right.json",
];

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-parts.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn mutate(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "no {from} in the text");
    text.replacen(from, to, 1)
}

fn assembly(path: &str) -> chrono_rs::driveline::track::TrackAssemblyParts {
    TrackAssemblyDescription::from_json(&data(path))
        .unwrap_or_else(|| panic!("{path}: description"))
        .load(|name| Some(data(name)))
        .unwrap_or_else(|| panic!("{path}: parts"))
}

#[test]
fn files_match_the_real_constructors() {
    let mut count = [0usize; 4];
    let mut worst = 0f64;
    for row in rows() {
        let (group, file) = (row[0] as usize, row[1] as usize);
        let expected = &row[2..];
        let actual = match group {
            0 => TrackShoe::from_json(&data(SHOES[file])).map(|s| s.to_numbers()),
            1 => TrackSprocket::from_json(&data(SPROCKETS[file])).map(|s| s.to_numbers()),
            2 => Some(assembly(ASSEMBLIES[file]).to_numbers()),
            3 => TrackBrake::from_json(&data(BRAKES[file])).map(|b| b.to_numbers().to_vec()),
            _ => panic!("group {group}"),
        }
        .unwrap_or_else(|| panic!("group {group} file {file} rejected"));
        assert_eq!(actual.len(), expected.len(), "group {group} file {file}");
        for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
            let error = (a - e).abs() / e.abs().max(f64::MIN_POSITIVE);
            let error = if *e == 0. { a.abs() } else { error };
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "group {group} file {file} number {k}: {a} vs {e}"
            );
        }
        count[group] += 1;
    }
    assert_eq!(
        count,
        [SHOES.len(), SPROCKETS.len(), ASSEMBLIES.len(), BRAKES.len()]
    );
    println!("track parts: {count:?} files, largest relative error {worst:.3e}");
}

#[test]
fn m113_shoes_hold_the_documented_geometry() {
    let single = SinglePinShoe::from_json(&data(SHOES[0])).unwrap();
    assert_eq!(
        (single.height, single.pitch, single.mass),
        (0.06, 0.154, 18.02)
    );
    assert_eq!(single.guide_pin, Vec3::new(0.045, 0., 0.0375));
    assert_eq!(single.contact.materials.len(), 3);
    assert_eq!(single.contact.shapes.len(), 5);
    // Pad bottom and the two side pads touch the ground.
    assert_eq!(single.contact.ground_shapes().count(), 3);
    assert!(matches!(
        single.contact.shapes[0].kind,
        ShapeKind::Box { size, .. } if size == Vec3::new(0.11, 0.19, 0.03)
    ));
    let double = DoublePinShoeSpec::from_json(&data(SHOES[1])).unwrap();
    assert_eq!(
        double.shoe.topology,
        chrono_rs::driveline::track::DoublePinTopology::OneConnector
    );
    assert_eq!(
        double.shoe,
        chrono_rs::driveline::track::DoublePinShoe::m113().unwrap()
    );
    assert_eq!((double.length, double.connector_mass), (0.0984, 2.0));
    assert_eq!(double.contact.ground_shapes().count(), 1);
}

#[test]
fn shoe_readers_reject_bad_files() {
    let single = data(SHOES[0]);
    let double = data(SHOES[1]);
    assert!(SinglePinShoe::from_json(&double).is_none());
    assert!(DoublePinShoeSpec::from_json(&single).is_none());
    assert!(TrackShoe::from_json(&mutate(
        &single,
        "TrackShoeSinglePin",
        "TrackShoeBandBushing"
    ))
    .is_none());
    for text in [
        String::new(),
        "{}".into(),
        mutate(&single, r#""Height": 0.06"#, r#""Height": 0"#),
        mutate(&single, r#""Pitch": 0.154"#, r#""Pitch": -0.154"#),
        mutate(&single, r#""Mass": 18.02"#, r#""Mass": 1e999"#),
        mutate(
            &single,
            r#""Inertia": [ 0.22, 0.04, 0.25 ]"#,
            r#""Inertia": [ 0.22, 0, 0.25 ]"#,
        ),
        mutate(&single, "Cylinder Shape", "Cylinder Shapes"),
        mutate(&single, r#""Radius": 0.015"#, r#""Radius": 0"#),
        mutate(&single, r#""Material Index": 2"#, r#""Material Index": 3"#),
        mutate(
            &single,
            r#""Material Index": 2"#,
            r#""Material Index": 1.5"#,
        ),
        mutate(&single, r#""Material Index": 2"#, r#""Material Index": -1"#),
        mutate(&single, r#""Type": "BOX""#, r#""Type": "TORUS""#),
        mutate(
            &single,
            r#""Ground Contact": true"#,
            r#""Ground Contact": 1"#,
        ),
        mutate(&single, "[ 0.11, 0.19, 0.03 ]", "[ 0.11, 0.19, 0 ]"),
        mutate(&single, "[ 1, 0, 0, 0 ]", "[ 0, 0, 0, 0 ]"),
        mutate(&single, "[ 1, 0, 0, 0 ]", "[ 1, 0, 0 ]"),
        mutate(
            &single,
            r#""Coefficient of Restitution": 0.75"#,
            r#""Coefficient of Restitution": 2"#,
        ),
        mutate(&single, "Shoe Shapes", "Shoe Boxes"),
        mutate(&single, "Guide Pin Center", "Pin Center"),
    ] {
        assert!(TrackShoe::from_json(&text).is_none(), "{text}");
    }
    for text in [
        mutate(
            &double,
            r#""Topology": "One Connector""#,
            r#""Topology": "Three Connectors""#,
        ),
        mutate(
            &double,
            r#""Topology": "One Connector""#,
            r#""Topology": 1"#,
        ),
        mutate(&double, r#""Length": 0.054"#, r#""Length": 0"#),
        mutate(&double, "Connector Material", "Pin Material"),
        mutate(&double, r#""Width": 0.2781"#, r#""Width": 0"#),
    ] {
        assert!(TrackShoe::from_json(&text).is_none(), "{text}");
    }
    // Two connectors are the default without a topology field.
    let default = mutate(&double, r#""Topology": "One Connector","#, "");
    let TrackShoe::DoublePin(shoe) = TrackShoe::from_json(&default).unwrap() else {
        panic!("not a double pin shoe");
    };
    assert_eq!(
        shoe.shoe.topology,
        chrono_rs::driveline::track::DoublePinTopology::TwoConnectors
    );
}

#[test]
fn collision_shapes_of_every_type_are_read_in_chrono_order() {
    let text = mutate(
        &data(SHOES[0]),
        r#""Shoe Shapes": ["#,
        r#""Shoe Shapes": [
            { "Type": "CYLINDER", "Location": [0, 0, 1], "Axis": [0, 1, 0], "Radius": 0.1, "Length": 0.3, "Material Index": 1 },
            { "Type": "SPHERE", "Location": [1, 2, 3], "Radius": 0.5, "Material Index": 2, "Ground Contact": true },
            { "Type": "HULL", "Filename": "M113/shoe_collision.chulls", "Material Index": 0 },
            { "Type": "MESH", "Filename": "a.obj", "Location": [0, 1, 0], "Contact Radius": 0.01, "Material Index": 0 },"#,
    );
    let shoe = TrackShoe::from_json(&text).unwrap();
    let n = shoe.contact().unwrap().to_numbers();
    // Three materials, nine shapes: sphere, five boxes' worth in file order, cylinder, hull, mesh.
    assert_eq!(n[0], 3.);
    assert_eq!(n[13], 9.);
    let kinds: Vec<f64> = (0..9).map(|i| n[14 + 13 * i]).collect();
    assert_eq!(kinds, [0., 1., 1., 1., 1., 1., 2., 3., 4.]);
    assert_eq!(&n[14..17], &[0., 2., 1.]);
    assert_eq!(&n[17..20], &[1., 2., 3.]);
}

#[test]
fn sprocket_files() {
    let single = TrackSprocket::from_json(&data(SPROCKETS[0])).unwrap();
    assert_eq!((single.teeth, single.assembly_radius()), (10, 0.245));
    assert!(single.double_pin().is_none());
    let double = TrackSprocket::from_json(&data(SPROCKETS[2])).unwrap();
    let gear = double.double_pin().unwrap();
    assert_eq!(gear.teeth, 10);
    assert_eq!(gear.assembly_radius, 0.242);
    assert_eq!(gear.arc_center_height, 0.2371);
    assert_eq!(gear.backlash, 0.02);
    let marder = TrackSprocket::from_json(&data(SPROCKETS[6])).unwrap();
    assert_eq!(marder.teeth, 12);
    let text = data(SPROCKETS[0]);
    assert!(
        TrackSprocket::from_json(&mutate(&text, "SprocketSinglePin", "SprocketDoublePin"))
            .is_none()
    );
    for bad in [
        String::new(),
        mutate(&text, "SprocketSinglePin", "SprocketBand"),
        mutate(
            &text,
            r#""Number Teeth":                   10"#,
            r#""Number Teeth":                   0"#,
        ),
        mutate(
            &text,
            r#""Number Teeth":                   10"#,
            r#""Number Teeth":                   2.5"#,
        ),
        mutate(
            &text,
            r#""Number Teeth":                   10"#,
            r#""Number Teeth":                   -1"#,
        ),
        mutate(
            &text,
            r#""Gear Mass":                      27.68"#,
            r#""Gear Mass":                      0"#,
        ),
        mutate(&text, "[0.646, 0.883, 0.646]", "[0.646, 0.883, -1]"),
        mutate(
            &text,
            r#""Lateral Backlash":               0.02"#,
            r#""Lateral Backlash":               -0.02"#,
        ),
        mutate(&text, "Arc Centers Radius", "Arc Center Radius"),
        mutate(&text, "Addendum Radius", "Addendum"),
        mutate(
            &text,
            r#""Axle Inertia":                   0.4"#,
            r#""Axle Inertia":                   0"#,
        ),
        mutate(&text, "Contact Material", "Material"),
    ] {
        assert!(TrackSprocket::from_json(&bad).is_none(), "{bad}");
    }
    let text = data(SPROCKETS[2]);
    for bad in [
        mutate(&text, "Arc Center Offset", "Arc Offset"),
        mutate(
            &text,
            r#""Arc Center Height":          0.2371"#,
            r#""Arc Center Height":          0"#,
        ),
    ] {
        assert!(TrackSprocket::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn assembly_descriptions() {
    let left = TrackAssemblyDescription::from_json(&data(ASSEMBLIES[0])).unwrap();
    assert_eq!(left.chain, ChainKind::SinglePin);
    assert_eq!(left.shoes.count, 63);
    assert_eq!(left.suspensions.len(), 5);
    assert_eq!(left.suspensions.iter().filter(|s| s.has_shock).count(), 3);
    assert!(left.rollers.is_empty());
    assert_eq!(left.idler.location, Vec3::new(-3.95, 0., -0.12));
    let double = TrackAssemblyDescription::from_json(&data(ASSEMBLIES[2])).unwrap();
    assert_eq!(double.chain, ChainKind::DoublePin);
    assert_eq!(double.shoes.rsda, Some([1000., 10.]));
    let marder = TrackAssemblyDescription::from_json(&data(ASSEMBLIES[8])).unwrap();
    assert_eq!(
        (
            marder.shoes.count,
            marder.rollers.len(),
            marder.suspensions.len()
        ),
        (77, 3, 6)
    );
    assert_eq!(marder.shoes.rsda, Some([100., 1.]));
    let bushing = marder.shoes.bushing.unwrap();
    assert_eq!(
        (bushing.linear, bushing.rotational, bushing.dof),
        ([3e7, 100.], [300., 100.], None)
    );
    // The text starts with line comments, which Chrono accepts.
    assert!(data(ASSEMBLIES[8]).starts_with("//"));
}

#[test]
fn assembly_parts_resolve_and_build_the_chain_specification() {
    let left = assembly(ASSEMBLIES[0]);
    assert!(matches!(left.brake, TrackBrake::Simple(b) if b.max_torque == 10000.));
    let spec = left.single_pin_spec(Vec3::new(0., 1.0795, 0.)).unwrap();
    let reference = SinglePinSpec::m113(true).unwrap();
    assert_eq!(spec.count, reference.count);
    assert_eq!(spec.pitch, reference.pitch);
    assert_eq!(spec.height, reference.height);
    assert_eq!(spec.sprocket_radius, reference.sprocket_radius);
    assert_eq!(spec.idler_radius, reference.idler_radius);
    assert_eq!(spec.wheel_radius, reference.wheel_radius);
    assert_eq!(spec.sprocket, reference.sprocket);
    assert_eq!(spec.idler, reference.idler);
    for (a, b) in spec.road_wheels.iter().zip(&reference.road_wheels) {
        assert_eq!((a.x, a.z), (b.x, b.z));
    }
    let a = spec.assemble().unwrap();
    let b = reference.assemble().unwrap();
    assert_eq!(a.shoes.len(), b.shoes.len());
    assert!(a.closure_error() < 0.2);
    assert!(left.double_pin_spec(Vec3::new(0., 1.0795, 0.)).is_none());
    // Track with rollers: the rollers do not enter the chain layout
    // (ChTrackAssemblySinglePin::Assemble).
    let marder = assembly(ASSEMBLIES[8]);
    assert!(matches!(marder.brake, TrackBrake::Shafts(_)));
    let mut bare = marder.clone();
    bare.rollers.clear();
    bare.description.rollers.clear();
    let origin = Vec3::new(0., 0., 0.);
    assert_eq!(marder.single_pin_spec(origin), bare.single_pin_spec(origin));
    assert!(marder.single_pin_spec(origin).unwrap().assemble().is_some());
    let double = assembly(ASSEMBLIES[2]);
    let spec = double.double_pin_spec(Vec3::new(0., 1.0795, 0.)).unwrap();
    assert_eq!(
        spec.shoe,
        chrono_rs::driveline::track::DoublePinShoe::m113().unwrap()
    );
    assert_eq!(spec.gear.assembly_radius, 0.242);
    assert_eq!(spec.count, 63);
    assert!(spec.assemble().is_some());
    assert!(double.single_pin_spec(Vec3::new(0., 0., 0.)).is_none());
}

#[test]
fn assembly_rejects_bad_descriptions_and_parts() {
    let text = data(ASSEMBLIES[0]);
    let description = TrackAssemblyDescription::from_json(&text).unwrap();
    for bad in [
        String::new(),
        "{}".into(),
        mutate(&text, "TrackAssemblySinglePin", "TrackAssemblyBandANCF"),
        mutate(&text, "Number Shoes", "Shoes"),
        mutate(
            &text,
            r#""Number Shoes":         63"#,
            r#""Number Shoes":         0"#,
        ),
        mutate(
            &text,
            r#""Number Shoes":         63"#,
            r#""Number Shoes":         6.5"#,
        ),
        mutate(
            &text,
            r#""Has Shock":          true"#,
            r#""Has Shock":          1"#,
        ),
        mutate(
            &text,
            r#""Location":             [0, 0, 0]"#,
            r#""Location":             [0, 0]"#,
        ),
        mutate(&text, r#""Brake":"#, r#""Brakes":"#),
        mutate(
            &text,
            r#""Input File":           "M113/brake/M113_TrackBrakeSimple.json""#,
            r#""Input File": """#,
        ),
        mutate(
            &text,
            r#""Sprocket":"#,
            r#""Sprocket": {"Output": 2, "Input File": "a.json", "Location": [0,0,0]}, "X":"#,
        ),
        mutate(&text, "Suspension Subsystems", "Suspensions"),
    ] {
        assert!(TrackAssemblyDescription::from_json(&bad).is_none(), "{bad}");
    }
    // Bad spring data between the shoes is an error, not a track without springs.
    let block = r#""RSDA Data": {"Stiffness Rotational": 500, "Damping Rotational": 5}, "#;
    let shoes = r#""Number Shoes":"#;
    let with = mutate(&text, shoes, &format!("{block}{shoes}"));
    let read = TrackAssemblyDescription::from_json(&with).unwrap();
    assert_eq!(read.shoes.rsda, Some([500., 5.]));
    for bad in ["-500", "1e999"] {
        let bad = with.replace("500", bad);
        assert!(TrackAssemblyDescription::from_json(&bad).is_none(), "{bad}");
    }
    // A part that is missing, of the wrong layout, or of the wrong kind.
    assert!(description.load(|_| None).is_none());
    // A band chain with the pin sprocket and shoe of the file loads nothing.
    let band_chain = mutate(&text, "TrackAssemblySinglePin", "TrackAssemblyBandBushing");
    let band = TrackAssemblyDescription::from_json(&band_chain).unwrap();
    assert!(band.load(|name| Some(data(name))).is_none());
    let single_sprocket = SPROCKETS[0];
    let double_sprocket = data(SPROCKETS[2]);
    assert!(description
        .load(|name| Some(if name.contains(single_sprocket) {
            double_sprocket.clone()
        } else {
            data(name)
        }))
        .is_none());
    let double_shoe = data(SHOES[1]);
    assert!(description
        .load(|name| Some(if name.contains("TrackShoe") {
            double_shoe.clone()
        } else {
            data(name)
        }))
        .is_none());
    assert!(description
        .load(|name| Some(if name.contains("TrackBrake") {
            data(SHOES[0])
        } else {
            data(name)
        }))
        .is_none());
    assert!(description
        .load(|name| (!name.contains("idler_wheel")).then(|| data(name)))
        .is_none());
}

// GetTemplateName of every tracked part class that the readers build: the shoe, sprocket,
// brake, wheel, idler, suspension, driveline and assembly templates of the M113 files. No
// file has a single track wheel or a rotational damper suspension, so those two come from the
// double wheel and the translational damper files with the template key replaced.
#[test]
fn template_names_follow_the_part_classes() {
    use chrono_rs::driveline::track::{DamperSuspension, Idler, TrackDriveline, TrackWheel};
    let shoe = |f: &str| TrackShoe::from_json(&data(f)).unwrap().template_name();
    assert_eq!(shoe(SHOES[0]), "TrackShoeSinglePin");
    assert_eq!(shoe(SHOES[1]), "TrackShoeDoublePin");
    let sprocket = |f: &str| TrackSprocket::from_json(&data(f)).unwrap().template_name();
    assert_eq!(sprocket(SPROCKETS[0]), "SprocketSinglePin");
    assert_eq!(sprocket(SPROCKETS[2]), "SprocketDoublePin");
    let brake = |f: &str| TrackBrake::from_json(&data(f)).unwrap().template_name();
    assert_eq!(brake(BRAKES[0]), "TrackBrakeSimple");
    assert_eq!(brake(BRAKES[1]), "TrackBrakeShafts");
    let wheel = data("M113/road_wheel/M113_DoubleRoadWheel_Left.json");
    assert_eq!(
        TrackWheel::from_json(&wheel).unwrap().template_name(),
        "DoubleTrackWheel"
    );
    let single = wheel.replace("\"DoubleTrackWheel\"", "\"SingleTrackWheel\"");
    assert_eq!(
        TrackWheel::from_json(&single).unwrap().template_name(),
        "SingleTrackWheel"
    );
    let idler = |f: &str| Idler::from_json(&data(f)).unwrap().template_name();
    assert_eq!(
        idler("M113/idler/M113_DoubleIdler_Left.json"),
        "TranslationalIdler"
    );
    assert_eq!(
        idler("M113_RS/idler/M113_DoubleIdler_Distance_Left.json"),
        "DistanceIdler"
    );
    let damper = data("M113/suspension/M113_TranslationalDamperSuspension_Left.json");
    let translational = DamperSuspension::from_json(&damper).unwrap();
    assert_eq!(
        translational.template_name(),
        "TranslationalDamperSuspension"
    );
    let rotational = damper.replace(
        "\"TranslationalDamperSuspension\"",
        "\"RotationalDamperSuspension\"",
    );
    assert_eq!(
        DamperSuspension::from_json(&rotational)
            .unwrap()
            .template_name(),
        "RotationalDamperSuspension"
    );
    let driveline = |f: &str| TrackDriveline::from_json(&data(f)).unwrap().template_name();
    assert_eq!(
        driveline("M113/driveline/M113_SimpleTrackDriveline.json"),
        "SimpleTrackDriveline"
    );
    assert_eq!(
        driveline("M113/driveline/M113_TrackDrivelineBDS.json"),
        "TrackDrivelineBDS"
    );
    let assembly = |f: &str| {
        TrackAssemblyDescription::from_json(&data(f))
            .unwrap()
            .chain
            .template_name()
    };
    assert_eq!(
        assembly("M113/track_assembly/M113_TrackAssemblySinglePin_Left.json"),
        "TrackAssemblySinglePin"
    );
    assert_eq!(
        assembly("M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json"),
        "TrackAssemblyDoublePin"
    );
    assert_eq!(
        assembly("M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json"),
        "TrackAssemblyBandBushing"
    );
    assert_eq!(
        ChainKind::BandBushing.template_name(),
        "TrackAssemblyBandBushing"
    );
}

/// The getters of ChSprocket, ChSprocketSinglePin, ChSprocketDoublePin, ChSprocketBand and their JSON classes, by the
/// Rust item that holds each, against the values of the compiled classes in the reference rows: GetGearMass
/// (`TrackSprocket::gear_mass`), GetGearInertia (`gear_inertia`), GetAxleInertia (`axle_inertia`), GetSeparation
/// (`separation`), GetContactMaterial and CreateContactMaterial (`material`, as Chrono floats), GetAddendumRadius and
/// GetOuterRadius of the pin profiles (`SprocketProfile::addendum_radius`), GetArcRadius (`arc_radius`), and
/// GetOuterRadius, GetBaseWidth, GetTipWidth and GetToothDepth of the band profile.
#[test]
fn sprocket_getters_by_item_match_the_classes() {
    use chrono_rs::driveline::track::SprocketProfile;
    let near = |a: f64, e: f64, what: &str| {
        let error = if e == 0. {
            a.abs()
        } else {
            (a - e).abs() / e.abs()
        };
        assert!(error <= TOLERANCE, "{what}: {a} vs {e}");
    };
    let mut kinds = [0; 3];
    for row in rows().into_iter().filter(|r| r[0] == 1.) {
        let e = &row[2..];
        let s = TrackSprocket::from_json(&data(SPROCKETS[row[1] as usize])).unwrap();
        near(s.gear_mass, e[2], "gear_mass");
        let i = s.gear_inertia;
        for (k, v) in [i.x, i.y, i.z].into_iter().enumerate() {
            near(v, e[3 + k], "gear_inertia");
        }
        near(s.axle_inertia, e[6], "axle_inertia");
        near(s.separation, e[7], "separation");
        let m = s.material;
        for (k, v) in [m.friction, m.restitution, m.stiffness, m.damping]
            .into_iter()
            .enumerate()
        {
            assert_eq!(f64::from(v.unwrap_or(0.) as f32), e[9 + k], "material");
        }
        let (addendum, arc) = match s.profile {
            SprocketProfile::SinglePin {
                addendum_radius,
                arc_radius,
                ..
            } => {
                kinds[0] += 1;
                (addendum_radius, arc_radius)
            }
            SprocketProfile::DoublePin {
                addendum_radius,
                arc_radius,
                ..
            } => {
                kinds[1] += 1;
                (addendum_radius, arc_radius)
            }
            SprocketProfile::Band {
                addendum_radius,
                arc_radius,
                outer_radius,
                base_width,
                tip_width,
                tooth_depth,
                ..
            } => {
                kinds[2] += 1;
                near(outer_radius, e[16], "outer_radius");
                near(base_width, e[17], "base_width");
                near(tip_width, e[18], "tip_width");
                near(tooth_depth, e[19], "tooth_depth");
                (addendum_radius, arc_radius)
            }
        };
        near(addendum, e[13], "addendum_radius");
        near(arc, e[14], "arc_radius");
    }
    assert_eq!(kinds, [6, 2, 2]);
}

/// The getters of ChTrackShoeSinglePin, ChTrackShoeDoublePin and their JSON classes by the Rust item that holds each,
/// against the compiled classes: GetShoeInertia (`SinglePinShoe::inertia`, `DoublePinShoeSpec::inertia`),
/// GetFrontCylinderLoc (`front_offset`), GetRearCylinderLoc (`rear_offset`), GetCylinderRadius (`cylinder_radius`),
/// GetConnectorInertia (`connector_inertia`) and GetConnectorWidth (`connector_width`).
#[test]
fn shoe_getters_by_item_match_the_classes() {
    let mut kinds = [0; 2];
    for row in rows().into_iter().filter(|r| r[0] == 0.) {
        let e = &row[2..];
        let v3 = |v: Vec3| [v.x, v.y, v.z];
        match TrackShoe::from_json(&data(SHOES[row[1] as usize])).unwrap() {
            TrackShoe::SinglePin(s) => {
                kinds[0] += 1;
                assert_eq!(v3(s.inertia), [e[3], e[4], e[5]], "inertia");
                assert_eq!(
                    [s.cylinder_radius, s.front_offset, s.rear_offset],
                    [e[10], e[11], e[12]]
                );
            }
            TrackShoe::DoublePin(s) => {
                kinds[1] += 1;
                assert_eq!(v3(s.inertia), [e[3], e[4], e[5]], "inertia");
                assert_eq!(s.connector_width, e[14], "connector_width");
                assert_eq!(
                    v3(s.connector_inertia),
                    [e[16], e[17], e[18]],
                    "connector_inertia"
                );
            }
            TrackShoe::Band(_) => panic!("band shoe in the pin table"),
        }
    }
    assert_eq!(kinds, [3, 1]);
}
