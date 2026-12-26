//! The visualization assets and the characteristic plots of the tire classes of the HMMWV, Sedan, BMW E90, ARTcar,
//! G500, Gator, Cherokee, CityBus and MAN models and of the two ARTcar wheels against the compiled classes
//! (src/tests/rust/models-cars3-visual.sh): models-cars3-visual.csv (GetVisualizationWidth, AddVisualizationAssets,
//! RemoveVisualizationAssets, GetMeshName, GetMeshFile and the steady TMeasy forces) and models-cars3-plots.txt (the
//! files of GenerateCharacteristicPlots). The rim shapes of HMMWV_Wheel and Cherokee_Wheel are in the first file.
use chrono_rs::{
    collision::{CollisionModel, ShapeGeometry},
    mbs_yaml::utils::VisualizationType,
    vehicle_models::{self, plots::characteristic_plots},
    wheel::{Side, SpindleShape, SpindleVisual, TireVisual, WheelVisual},
};
use std::collections::BTreeMap;

// Declared before the comparison. Sizes are copied numbers [m]: exact. Frames are half sums, one square root and one
// direction-axis construction [m, -].
const FRAME: f64 = 1e-15;
// The plot script holds six digits, so half a unit of the sixth digit relative to a leading 1.
const SCRIPT: f64 = 5.0001e-6;

const CLASSES: [&str; 23] = [
    "HMMWV_TMeasyTire",
    "HMMWV_TMsimpleTire",
    "HMMWV_FialaTire",
    "HMMWV_Pac89Tire",
    "HMMWV_Pac02Tire",
    "Sedan_TMeasyTire",
    "Sedan_TMsimpleTire",
    "Sedan_Pac02Tire",
    "BMW_E90_TMeasyTireFront",
    "BMW_E90_TMeasyTireRear",
    "BMW_E90_TMsimpleTireFront",
    "BMW_E90_TMsimpleTireRear",
    "ARTcar_TMeasyTire",
    "ARTcar_RigidTire",
    "G500_TMeasyTireFront",
    "G500_TMeasyTireRear",
    "Gator_TMeasyTire_Front",
    "Gator_TMeasyTire_Rear",
    "Cherokee_TMeasyTire",
    "CityBus_TMeasyTire",
    "CityBus_Pac02Tire",
    "MAN_TMeasyTire",
    "MAN_TMsimpleTire",
];
const WHEELS: [&str; 2] = ["ARTcar_WheelLeft", "ARTcar_WheelRight"];

fn tire(class: &str) -> TireVisual {
    TireVisual::from_json_with(&vehicle_models::json(class).unwrap(), |name| {
        vehicle_models::tir(name).map(str::to_owned)
    })
    .unwrap_or_else(|| panic!("{class}"))
}

fn wheel(class: &str) -> WheelVisual {
    WheelVisual::from_json(&vehicle_models::json(class).unwrap()).unwrap()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("models-cars3-visual.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn side(code: f64) -> Side {
    match code {
        0. => Side::Left,
        _ => Side::Right,
    }
}

fn vis(code: f64) -> VisualizationType {
    [
        VisualizationType::None,
        VisualizationType::Primitives,
        VisualizationType::Mesh,
        VisualizationType::Collision,
    ][code as usize]
}

/// Compare the only shape of a spindle with its count, kind, frame and size in `row`; the largest frame error.
fn compare(spindle: &SpindleVisual, row: &[f64], label: &str) -> f64 {
    let shapes: Vec<SpindleShape> = spindle.shapes().map(|(_, s)| s.clone()).collect();
    assert_eq!(shapes.len() as f64, row[0], "{label}: shape count");
    let Some(shape) = shapes.first() else {
        assert!(row[1..11].iter().all(|v| *v == 0.));
        return 0.;
    };
    let size = match shape {
        SpindleShape::Cylinder { radius, height, .. } => [0., *radius, *height],
        SpindleShape::Mesh { .. } => [1., 0., 0.],
    };
    assert_eq!(size, [row[1], row[9], row[10]], "{label}: kind and size");
    let (p, q) = (shape.frame().position, shape.frame().rotation);
    let mut worst = 0f64;
    for (a, b) in [p.x, p.y, p.z, q.w, q.x, q.y, q.z].iter().zip(&row[2..9]) {
        let e = (a - b).abs();
        assert!(e <= FRAME, "{label}: {a} against {b}");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn the_assets_of_the_tire_classes_match_cpp() {
    let (mut sizes, mut assets, mut worst) = (0, 0, 0f64);
    for row in rows() {
        let class = CLASSES[row[1] as usize];
        match row[0] {
            0. => {
                let t = tire(class);
                assert_eq!([t.width, t.radius], [row[2], row[3]], "{class}");
                sizes += 1;
            }
            1. => {
                let t = tire(class);
                let label = format!("{class} {:?}", &row[2..5]);
                let mut spindle = SpindleVisual::new(side(row[3]), row[2]).unwrap();
                spindle.add_tire(&t, vis(row[4])).unwrap();
                let [left, right] = t.meshes.as_ref().unwrap();
                let file = match spindle.tire_mesh_file() {
                    None => -1.,
                    Some(f) if f == left => 0.,
                    Some(f) if f == right => 1.,
                    Some(_) => 2.,
                };
                assert_eq!(file, row[5], "{label}: GetMeshFilename");
                worst = worst.max(compare(&spindle, &row[6..17], &label));
                spindle.remove_tire();
                assert_eq!(spindle.shapes().count() as f64, row[17], "{label}: removed");
                assets += 1;
            }
            _ => {}
        }
    }
    assert_eq!([sizes, assets], [23, 368]);
    // The compiled frames are reproduced to the last bit or one off.
    println!("tire assets: 391 records, largest frame error {worst:.1e}");
}

#[test]
fn the_mesh_names_match_cpp() {
    let lines: Vec<&str> = include_str!("models-cars3-meshes.txt").lines().collect();
    let tires = CLASSES.map(|c| (c, tire(c).meshes.unwrap()));
    let wheels = WHEELS.map(|c| {
        let w = wheel(c);
        (c, [w.mesh.unwrap(), w.mesh_name.unwrap()])
    });
    let ours = tires.iter().chain(&wheels);
    let ours: Vec<String> = ours.map(|(c, [a, b])| format!("{c} {a} {b}")).collect();
    assert_eq!(ours, lines);
}

#[test]
fn the_assets_of_the_artcar_wheels_match_cpp() {
    let (mut seen, mut worst) = (0, 0f64);
    let names = WHEELS.map(|c| {
        let w = wheel(c);
        (w.mesh.unwrap(), w.mesh_name.unwrap())
    });
    assert_eq!(names[0].0, "artcar/wheel_L.obj");
    assert_eq!(names[1].0, "artcar/wheel_R.obj");
    for row in rows().iter().filter(|r| r[0] == 2.) {
        let class = WHEELS[row[1] as usize];
        let w = wheel(class);
        let label = format!("{class} {:?}", &row[2..5]);
        let mut spindle = SpindleVisual::new(side(row[3]), row[2]).unwrap();
        spindle.add_wheel(&w, vis(row[4])).unwrap();
        let mesh = spindle.shapes().any(
            |(_, s)| matches!(s, SpindleShape::Mesh { file, .. } if Some(file) == w.mesh.as_ref()),
        );
        // The compiled shape carries GetMeshName, which the table holds.
        assert_eq!(if mesh { 0. } else { -1. }, row[5], "{label}: GetMeshName");
        worst = worst.max(compare(&spindle, &row[6..17], &label));
        spindle.remove_wheel();
        assert_eq!(spindle.shapes().count() as f64, row[17], "{label}: removed");
        seen += 1;
    }
    assert_eq!(seen, 32);
    println!("wheel assets: 32 records, largest frame error {worst:.1e}");
}

/// The collision cylinder of `Construct`. The compiled classes put the offset of the wheel on the Z axis of the spindle
/// (HMMWV_Wheel.cpp:50, Cherokee_Wheel.cpp:51); by default it is on the wheel axis Y.
#[test]
fn the_rim_shapes_of_the_wheels_match_cpp() {
    let rows = rows();
    let list: Vec<_> = rows.iter().filter(|r| r[0] == 4.).collect();
    assert_eq!(list.len(), 12);
    for row in list {
        let class = ["HMMWV_Wheel", "Cherokee_Wheel"][row[1] as usize];
        let shape = |quirks| {
            let mut model = CollisionModel::default();
            assert!(wheel(class).add_rim_collision(&mut model, None, side(row[3]), row[2], quirks));
            assert_eq!(model.num_shapes(), 1);
            let rim = model.shape_instance(0).unwrap();
            let ShapeGeometry::Cylinder(Some(c)) = rim.shape.geometry() else {
                panic!("not a cylinder")
            };
            let (p, q) = (rim.frame.position, rim.frame.rotation);
            [c.radius(), c.height(), p.x, p.y, p.z, q.w, q.x, q.y, q.z]
        };
        let compiled = shape(true);
        for (a, b) in compiled.iter().zip(&row[4..]) {
            assert!((a - b).abs() <= FRAME, "{class}: {compiled:?} {row:?}");
        }
        let mut documented = compiled;
        documented.swap(3, 4);
        assert_eq!(shape(false), documented, "{class}");
        let sign = [1., -1.][row[3] as usize];
        assert_eq!(documented[3], sign * row[2], "{class}");
    }
}

/// The files of models-cars3-plots.txt: class, path with DIR and NAME, text.
fn plots() -> Vec<(&'static str, &'static str, &'static str)> {
    include_str!("models-cars3-plots.txt")
        .split("== ")
        .skip(1)
        .map(|part| {
            let (class, rest) = part.split_once('\n').unwrap();
            let (file, text) = rest.split_once('\n').unwrap();
            (class, file, text)
        })
        .collect()
}

#[test]
fn the_compiled_characteristic_plots_match_cpp() {
    let list = plots();
    assert_eq!(list.len(), 17);
    let mut beside = Vec::new();
    for (class, file, text) in list {
        let compiled = characteristic_plots(class, "DIR", "NAME", true).unwrap();
        assert_eq!(compiled.path, file, "{class}");
        assert_eq!(compiled.script, text, "{class}");
        // The documented file is in the folder, holds curves and closes its quotes.
        let plot = characteristic_plots(class, "DIR", "NAME", false).unwrap();
        let (path, script) = (plot.path, plot.script);
        assert!(
            path.starts_with("DIR/") && !path.starts_with("DIR//"),
            "{path}"
        );
        assert_eq!(script.matches("$Force").count(), 6, "{class}");
        assert!(
            script.lines().all(|l| l.matches('\'').count() % 2 == 0),
            "{class}"
        );
        if !file.starts_with("DIR/") {
            assert_eq!(path.replacen('/', "", 1), file);
            beside.push(class);
        }
    }
    assert_eq!(
        beside,
        [
            "HMMWV_TMsimpleTire",
            "BMW_E90_TMsimpleTireFront",
            "BMW_E90_TMsimpleTireRear",
            "MAN_TMsimpleTire"
        ]
    );
}

#[test]
fn the_tmeasy_curves_match_the_compiled_forces() {
    let mut scripts: BTreeMap<usize, Vec<[f64; 3]>> = BTreeMap::new();
    let (mut seen, mut worst) = (0, 0f64);
    for row in rows().iter().filter(|r| r[0] == 3.) {
        let class = row[1] as usize;
        let curves = scripts.entry(class).or_insert_with(|| {
            let plot = characteristic_plots(CLASSES[class], "", "", false).unwrap();
            plot.script
                .lines()
                .filter_map(|l| {
                    let v: Vec<f64> = l.split('\t').filter_map(|v| v.parse().ok()).collect();
                    v.try_into().ok()
                })
                .collect()
        });
        assert_eq!(curves.len(), 202, "101 slips on two axes");
        // The slips of the table are every fifth of the script.
        let k = 101 * row[2] as usize + (row[3] * 100.).round() as usize;
        let [slip, one, two] = curves[k];
        assert!((slip - row[3]).abs() < 1e-12);
        for (a, b) in [(one, row[4]), (two, row[5])] {
            let e = (a - b).abs() / b.abs().max(1.);
            assert!(
                e <= SCRIPT,
                "{} slip {slip}: {a} against {b}",
                CLASSES[class]
            );
            worst = worst.max(e);
        }
        seen += 1;
    }
    assert_eq!(seen, 504);
    println!("TMeasy curves: 504 records, largest relative error {worst:.1e} (six digits)");
}

#[test]
fn invalid_plots_are_refused() {
    let plot = |class: &str, dir: &str, name: &str| characteristic_plots(class, dir, name, false);
    let long = "d".repeat(1025);
    assert!(plot("Sedan_TMeasyTire", &long[1..], &long[1..]).is_some());
    assert!(plot("Sedan_TMeasyTire", &long, "a").is_none());
    assert!(plot("Sedan_TMeasyTire", "a", &long).is_none());
    // A Pac02 tire class writes no plots, a wheel is no tire, and an unknown class has no table rows.
    assert!(plot("Sedan_Pac02Tire", "a", "b").is_none());
    assert!(plot("ARTcar_WheelLeft", "a", "b").is_none());
    assert!(plot("Sedan", "a", "b").is_none());
    // A name that is not a text or is above the limit makes the wheel invalid.
    let text = vehicle_models::json("ARTcar_WheelLeft").unwrap();
    assert!(WheelVisual::from_json(&text).is_some());
    let bad = text.replace("\"wheel_L_POV_geom\"", "7");
    assert_ne!(bad, text);
    assert!(WheelVisual::from_json(&bad).is_none());
    let bad = text.replace("\"Mesh In Spindle Axes\":1", "\"Mesh In Spindle Axes\":2");
    assert_ne!(bad, text);
    assert!(WheelVisual::from_json(&bad).is_none());
}
