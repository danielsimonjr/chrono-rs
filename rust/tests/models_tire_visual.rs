//! The visualization of the Generic and FEDA tire classes of chrono_models from the descriptions of
//! [chrono_rs::vehicle_models] (`tire-visual.tsv`): GetVisualizationWidth, AddVisualizationAssets and
//! RemoveVisualizationAssets with the wheel of the vehicle, and the files of GenerateCharacteristicPlots. Generator:
//! src/tests/rust/models-tire-visual.sh.
#[path = "common/tire_shapes.rs"]
mod tire_shapes;
use chrono_rs::{
    collision::{model::CollisionModel, shape::ShapeGeometry},
    vehicle_models::{self, plots::characteristic_plots},
    wheel::{Side, TireVisual, WheelVisual},
};

/// The tires of the generator, with their wheel.
const CLASSES: [(&str, &str); 8] = [
    ("Generic_FialaTire", "Generic_Wheel"),
    ("Generic_Pac02Tire", "Generic_Wheel"),
    ("Generic_Pac89Tire", "Generic_Wheel"),
    ("Generic_TMeasyTire", "Generic_Wheel"),
    ("Generic_TMsimpleTire", "Generic_Wheel"),
    ("FEDA_Pac02Tire", "FEDA_Wheel"),
    ("FEDA_TMeasyTire", "FEDA_Wheel"),
    ("FEDA_TMsimpleTire", "FEDA_Wheel"),
];

fn tire(class: &str) -> TireVisual {
    let text = vehicle_models::json(class).unwrap();
    let tir = |file: &str| vehicle_models::tir(file).map(str::to_owned);
    TireVisual::from_json_with(&text, tir).unwrap_or_else(|| panic!("{class}"))
}

#[test]
fn model_tire_shapes_match_the_compiled_classes() {
    let table = include_str!("models-tire-visual.csv");
    let (largest, records) = tire_shapes::replay(table, |i| {
        let (class, wheel) = CLASSES[i];
        let wheel = vehicle_models::json(wheel).unwrap();
        (tire(class), WheelVisual::from_json(&wheel).unwrap())
    });
    assert_eq!(records, [8, 96]);
    for (class, _) in CLASSES {
        let file = if class.starts_with("FEDA") {
            "feda/meshes/feda_tire_fine.obj"
        } else {
            "generic/tire/generic_tire_coarse.obj"
        };
        let meshes = tire(class).meshes.unwrap();
        assert_eq!(meshes, [file, file], "{class}");
    }
    println!("104 records, largest error {largest:e}");
}

/// The text of the compiled files is exact. By default the path has its separator and the script its closing quotes
/// and, for the TMeasy tires, whose compiled file is empty, the curves.
#[test]
fn characteristic_plots_match_the_compiled_files() {
    let mut files = 0;
    for (i, (class, _)) in CLASSES.into_iter().enumerate() {
        let mut lines = include_str!("models-tire-plots.csv")
            .lines()
            .filter_map(|l| l.split_once(','))
            .filter(|(n, _)| n.parse() == Ok(i))
            .map(|(_, l)| l);
        let Some(path) = lines.next() else {
            assert_eq!(characteristic_plots(class, "plots", "Tire", true), None);
            continue;
        };
        files += 1;
        let expected: String = lines.map(|l| format!("{l}\n")).collect();
        let compiled = characteristic_plots(class, "plots", "Tire", true).unwrap();
        assert_eq!(compiled.path, path);
        assert_eq!(compiled.script, expected, "{class}");
        let plot = characteristic_plots(class, "plots", "Tire", false).unwrap();
        assert_eq!(
            plot.path.replacen("plots/", "", 1),
            path.replacen("plots", "", 1).replacen('/', "", 1)
        );
        assert!(plot.path.starts_with("plots/"));
        let title = if class.starts_with("FEDA") {
            "365_65_R20_60psi'"
        } else {
            "37x12.5x16.5'"
        };
        assert!(plot.script.contains(title) && plot.script.contains("$ForceY"));
        assert_eq!(plot.script.matches('\'').count() % 2, 0, "{class}");
        if class.contains("TMsimple") {
            assert_eq!(plot.script.replace(" N'\npause", " N\npause"), expected);
        }
    }
    assert_eq!(files, 4);
}

#[test]
fn plots_reject_other_classes_and_bad_names() {
    let plot = |class, directory, part| characteristic_plots(class, directory, part, false);
    assert_eq!(plot("Generic_Wheel", "plots", "Tire"), None);
    assert_eq!(plot("Generic_TMeasyTir", "plots", "Tire"), None);
    assert_eq!(plot("Generic_TMeasyTire", "plots", "a\0b"), None);
    let long = "d".repeat(1025);
    assert_eq!(plot("Generic_TMeasyTire", &long, "Tire"), None);
    assert_eq!(plot("Generic_TMeasyTire", "plots", &long), None);
    assert!(plot("Generic_TMeasyTire", &long[1..], &long[1..]).is_some());
}

/// The collision cylinder of the rim, with the compiled offset on the Z axis; by default the offset is on the wheel axis.
#[test]
fn rim_shape_matches_the_compiled_class() {
    let wheel = WheelVisual::from_json(&vehicle_models::json("Generic_Wheel").unwrap()).unwrap();
    let shapes = |side, offset, quirks| {
        let mut model = CollisionModel::default();
        let added = wheel.add_rim_collision(&mut model, None, side, offset, quirks);
        assert_eq!(model.num_shapes(), usize::from(added));
        added.then(|| {
            let rim = model.shape_instance(0).unwrap();
            let ShapeGeometry::Cylinder(Some(c)) = rim.shape.geometry() else {
                panic!("not a cylinder")
            };
            let (p, q) = (rim.frame.position, rim.frame.rotation);
            vec![c.radius(), c.height(), p.x, p.y, p.z, q.w, q.x, q.y, q.z]
        })
    };
    let mut rows = [0; 2];
    for line in include_str!("models-rim-shape.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        rows[row[0] as usize] += 1;
        if row[0] == 1. {
            // FEDA_Wheel adds no shape.
            assert_eq!(row.len(), 3);
            continue;
        }
        let side = [Side::Left, Side::Right][row[1] as usize];
        let ours = shapes(side, row[2], true).unwrap();
        for (a, b) in ours.iter().zip(&row[3..]) {
            // Measured: 0.
            assert!((a - b).abs() <= 1e-16, "{ours:?} {row:?}");
        }
        assert_eq!(ours.len(), row.len() - 3);
        let fixed = shapes(side, row[2], false).unwrap();
        assert_eq!((fixed[3], fixed[4]), (ours[4], ours[3]));
        assert_eq!((&fixed[..3], &fixed[5..]), (&ours[..3], &ours[5..]));
    }
    assert_eq!(rows, [6, 6]);
    assert_eq!(shapes(Side::Left, f64::NAN, false), None);
}
