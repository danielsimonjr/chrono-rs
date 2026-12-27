//! The visualization and plot output of the tire classes of the Duro, Kraz,
//! MTV, Unimog, UAZBUS and mrole models against the compiled classes
//! (src/tests/rust/models-tire-output.sh): GetVisualizationWidth, GetRadius,
//! AddVisualizationAssets and RemoveVisualizationAssets
//! (models-tire-output.csv), and the file name and text of
//! GenerateCharacteristicPlots (models-tire-plots.txt).
//!
//! Tolerance, declared before the comparison: 1e-15 absolute on every number
//! of the shapes (closed-form frames), counts and kinds exact; the numbers of
//! the plot files to one unit of their sixth digit.
use chrono_rs::{
    mbs_yaml::utils::VisualizationType,
    vehicle_models::{
        json,
        plots::characteristic_plots,
        tire_output::{mesh_tire_json, tire_visual},
    },
    wheel::{RigidTire, Side, SpindleShape, SpindleVisual},
};

const TOLERANCE: f64 = 1e-15;

/// The classes in the order of the tire index of the table.
const TIRES: [&str; 19] = [
    "Duro_RigidTire",
    "Duro_TMeasyTire",
    "Duro_TMsimpleTire",
    "Kraz_tractor_Tire",
    "Kraz_trailer_Tire",
    "FMTV_RigidTire",
    "FMTV_TMeasyTire",
    "U401_RigidTire",
    "U401_FialaTire",
    "U401_TMeasyTire",
    "U401_TMsimpleTire",
    "UAZBUS_RigidTire",
    "UAZBUS_TMeasyTireFront",
    "UAZBUS_TMeasyTireRear",
    "UAZBUS_Pac02Tire",
    "mrole_RigidTire",
    "mrole_TMeasyTire",
    "mrole_TMeasyTireSoil",
    "mrole_TMeasyTireSand",
];

fn close(what: &str, rust: f64, cpp: f64) -> f64 {
    let error = (rust - cpp).abs();
    assert!(error <= TOLERANCE, "{what}: {rust} against {cpp}");
    error
}

#[test]
fn visualization_assets_match_the_compiled_classes() {
    let (mut largest, mut records) = (0f64, [0; 2]);
    for line in include_str!("models-tire-output.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let class = TIRES[row[1] as usize];
        records[row[0] as usize] += 1;
        if row[0] == 0. {
            let tire = tire_visual(class, false).unwrap_or_else(|| panic!("{class}"));
            largest = largest.max(close(class, tire.width, row[2]));
            largest = largest.max(close(class, tire.radius, row[3]));
            continue;
        }
        let tire = tire_visual(class, row[2] == 1.).unwrap();
        let side = if row[4] == 0. {
            Side::Left
        } else {
            Side::Right
        };
        let vis = [
            VisualizationType::None,
            VisualizationType::Primitives,
            VisualizationType::Mesh,
            VisualizationType::Collision,
        ][row[5] as usize];
        let mut spindle = SpindleVisual::new(side, row[3]).unwrap();
        spindle.add_tire(&tire, vis).unwrap();
        // ChTire::GetMeshFilename names a file once the mesh is added.
        assert_eq!(
            spindle.tire_mesh_file().is_some(),
            row[6] == 1.,
            "{class} {line}"
        );
        assert_eq!(spindle.shapes().count() as f64, row[7], "{class} {line}");
        for (k, (_, shape)) in spindle.shapes().enumerate() {
            let c = &row[8 + 10 * k..18 + 10 * k];
            let (kind, radius, height) = match shape {
                SpindleShape::Cylinder { radius, height, .. } => (0., *radius, *height),
                SpindleShape::Mesh { file, .. } => {
                    let want = if vis == VisualizationType::Mesh {
                        &tire.meshes.as_ref().unwrap()[row[4] as usize]
                    } else {
                        tire.contact_mesh.as_ref().unwrap()
                    };
                    assert_eq!(file, want);
                    (1., 0., 0.)
                }
            };
            assert_eq!(kind, c[0], "{class} {line}");
            let (p, q) = (shape.frame().position, shape.frame().rotation);
            let values = [p.x, p.y, p.z, q.w, q.x, q.y, q.z, radius, height];
            for (r, e) in values.into_iter().zip(&c[1..]) {
                largest = largest.max(close(line, r, *e));
            }
        }
        spindle.remove_tire();
        assert_eq!(spindle.shapes().count() as f64, *row.last().unwrap());
    }
    // Five rigid classes with and without use_mesh, sixteen poses and types each.
    assert_eq!(records, [19, 24 * 16]);
    println!("models_tire_output: largest error {largest:e}");
}

/// The meshes that the classes name are files of data/vehicle.
#[test]
fn mesh_files_exist() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    let mut found = 0;
    for class in TIRES {
        let tire = tire_visual(class, false).unwrap();
        let mesh = mesh_tire_json(class).map(|_| tire_visual(class, true).unwrap());
        assert_eq!(tire.contact_mesh, None);
        let contact = mesh.and_then(|m| m.contact_mesh);
        for file in tire.meshes.unwrap().into_iter().chain(contact) {
            // The standalone package holds a few of the mesh files. The whole repository, which has the
            // CMake file of the C++ library at its root, holds all of them.
            if std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../CMakeLists.txt"))
                .exists()
            {
                assert!(std::path::Path::new(root).join(&file).exists(), "{file}");
            }
            found += 1;
        }
    }
    assert_eq!(found, 2 * 19 + 5);
}

#[test]
fn mesh_tires_are_rigid_tires_with_a_contact_mesh() {
    for class in TIRES {
        let rigid = class.ends_with("RigidTire");
        assert_eq!(mesh_tire_json(class).is_some(), rigid, "{class}");
        assert_eq!(tire_visual(class, true).is_some(), rigid, "{class}");
        if rigid {
            assert!(RigidTire::from_json(&json(class).unwrap(), |_| None).is_some());
            assert!(mesh_tire_json(class)
                .unwrap()
                .contains("\"Sweep Sphere Radius\":0.005"));
        }
    }
    assert_eq!(tire_visual("Duro_Wheel", false), None);
    assert_eq!(tire_visual("Duro_Unknown", false), None);
}

fn same_script(rust: &str, cpp: &str) {
    assert_eq!(rust.lines().count(), cpp.lines().count());
    for (a, b) in rust.lines().zip(cpp.lines()) {
        if a == b {
            continue;
        }
        let (a, b): (Vec<_>, Vec<_>) = (a.split('\t').collect(), b.split('\t').collect());
        assert_eq!(a.len(), b.len(), "{a:?} against {b:?}");
        for (x, y) in a.into_iter().zip(b) {
            let (x, y): (f64, f64) = (x.parse().unwrap(), y.parse().unwrap());
            assert!((x - y).abs() <= 1.01e-5 * y.abs(), "{x} against {y}");
        }
    }
}

#[test]
fn characteristic_plots_match_the_compiled_classes() {
    let file = include_str!("models-tire-plots.txt");
    let mut count = [0; 2];
    for section in file.split("== ").skip(1) {
        let (head, text) = section.split_once('\n').unwrap();
        let (class, name) = head.split_once(' ').unwrap();
        let compiled = characteristic_plots(class, "out", "FL", true).unwrap();
        assert_eq!(compiled.path, format!("out/{name}"));
        same_script(&compiled.script, text);
        // The documented script of either template has data and closed quotes.
        let plots = characteristic_plots(class, "out", "FL", false).unwrap();
        assert_eq!(plots.path, compiled.path);
        assert!(plots.script.contains("$ForceX << EOD\n0\t0\t0\n0.01\t"));
        let closed = |l: &str| l.matches('\'').count().is_multiple_of(2);
        assert!(plots.script.lines().all(closed));
        count[usize::from(text.is_empty())] += 1;
    }
    // Two TMsimple classes with a script, ten TMeasy classes with an empty file.
    assert_eq!(count, [2, 10]);
    // The title is the size designation of the class.
    for (class, title) in [
        ("Duro_TMeasyTire", "TMeasy: 275/80 R20 128K"),
        ("Duro_TMsimpleTire", "TMsimple: 275/80R20 128K"),
        ("Kraz_tractor_Tire", "TMeasy: 12R20"),
        ("Kraz_trailer_Tire", "TMeasy: 385_65R22p5"),
        ("FMTV_TMeasyTire", "TMeasy: 395/85R20"),
        ("U401_TMeasyTire", "TMeasy: 6.5-20"),
        ("UAZBUS_TMeasyTireFront", "TMeasy: 225/75R20"),
        ("mrole_TMeasyTireSand", "TMeasy: 37x12.5x16.5"),
    ] {
        let script = characteristic_plots(class, "", "", false).unwrap().script;
        assert!(
            script.contains(&format!("set title '{title}'\n")),
            "{class}"
        );
    }
}

#[test]
fn classes_without_plots_and_long_names_are_refused() {
    for class in ["Duro_RigidTire", "U401_FialaTire", "UAZBUS_Pac02Tire", "x"] {
        assert_eq!(
            characteristic_plots(class, ".", "FL", false),
            None,
            "{class}"
        );
    }
    let (long, most) = ("d".repeat(1024 + 1), "d".repeat(1024));
    assert_eq!(
        characteristic_plots("Duro_TMeasyTire", &long, "FL", false),
        None
    );
    assert_eq!(
        characteristic_plots("Duro_TMeasyTire", ".", &long, false),
        None
    );
    assert!(characteristic_plots("Duro_TMeasyTire", &most, &most, false).is_some());
}
