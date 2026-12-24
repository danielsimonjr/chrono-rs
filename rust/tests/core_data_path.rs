use chrono_rs::data_path::{create_output_directory, DataPaths};
use std::{fs, path::PathBuf};

struct Sandbox(PathBuf);
impl Sandbox {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("chrono-path-{name}-{}", std::process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Sandbox {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn paths_and_output_directories_match_cpp() {
    let sandbox = Sandbox::new("prefix");
    let root = &sandbox.0;
    fs::write(root.join("file"), "").unwrap();
    let mut paths = DataPaths::default();
    for (i, line) in include_str!("core-data-path.csv").lines().enumerate() {
        let fields: Vec<_> = line.split(',').collect();
        let [prefix, name, result, output, test] = fields[..] else {
            panic!()
        };
        assert!(paths.set_data_path(prefix));
        assert_eq!(paths.data_path(), prefix);
        assert_eq!(paths.data_file(name).as_deref(), Some(result));
        if i == 0 {
            assert!(paths.set_output_path(output));
            assert!(paths.set_test_output_path(test));
            assert_eq!(paths, DataPaths::default());
        }
        for (name, is_test) in [(output, false), (test, true)] {
            let dir = root.join(name);
            let path = dir.to_str().unwrap();
            let existed = dir.is_dir();
            let ok = if is_test {
                paths.set_test_output_path(path)
            } else {
                paths.set_output_path(path)
            };
            assert!(ok);
            assert_eq!(dir.is_dir(), existed);
            let value = if is_test {
                paths.test_output_path()
            } else {
                paths.output_path()
            };
            assert_eq!(value, path);
            assert_eq!(dir.is_dir(), !name.starts_with("file"));
        }
    }
    assert!(create_output_directory(root.join("x/y")));
    assert!(create_output_directory(root.join("x/y").to_str().unwrap()));
    assert!(!create_output_directory(root.join("file")));
    assert!(!create_output_directory(root.join("file/child")));
    assert!(!create_output_directory(""));
}

#[test]
fn portable_resource_names_are_separate_from_literal_prefixes() {
    let mut paths = DataPaths::default();
    assert!(paths.set_data_path("data"));
    assert_eq!(paths.resource("π/shoe 2.obj").unwrap(), "data/π/shoe 2.obj");
    assert_eq!(paths.data_file("../other").unwrap(), "data../other");
    for bad in [
        "", "/file", "a/", "a//b", "a/./b", "..", "a/../b", "C:/b", "a\\b", "a?b", "%2e%2e/b",
        "x#y", "x\0", "x\n", "a /b",
    ] {
        assert!(paths.resource(bad).is_none(), "{bad:?}");
    }
    let before = paths.clone();
    for bad in ["x\0y", &"é".repeat(2049)] {
        assert!(!paths.set_data_path(bad));
        assert!(!paths.set_output_path(bad));
        assert!(!paths.set_test_output_path(bad));
        assert!(paths.data_file(bad).is_none());
        assert_eq!(paths, before);
    }
    assert!(paths.set_data_path(""));
    assert_eq!(paths.resource("a").unwrap(), "a");
}

#[test]
fn native_readers_replay_stock_assets() {
    let sandbox = Sandbox::new("assets");
    let root = sandbox.0.join("data");
    let path = "vehicle/paths/curve.txt";
    let obj = "testing/dem/one_facet.obj";
    for (key, text) in [
        (path, include_str!("core-data-curve.txt")),
        (obj, include_str!("core-data-facet.txt")),
    ] {
        let file = root.join(key);
        fs::create_dir_all(file.parent().unwrap()).unwrap();
        fs::write(file, text).unwrap();
    }
    let mut paths = DataPaths::default();
    assert!(paths.set_data_path(root.to_str().unwrap()));
    let curve = paths.load_path(path, false).unwrap();
    let mesh = paths.load_obj(obj).unwrap();
    let mut rows = include_str!("core-data-samples.csv").lines().map(|row| {
        row.split(',')
            .map(|x| x.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    });
    assert_eq!(
        rows.next().unwrap(),
        [
            mesh.vertices().len() as f64,
            mesh.faces().len() as f64,
            mesh.area()
        ]
    );
    assert_eq!(rows.clone().count(), 13);
    for row in rows {
        let p = curve.sample(row[0]).unwrap().position;
        for (a, b) in [p.x, p.y, p.z].iter().zip(&row[1..]) {
            assert!((a - b).abs() < 1e-12);
        }
    }
    assert!(paths.load_path(obj, false).is_err());
    assert!(paths.read_text("missing").is_err());
    assert!(paths.read_text("vehicle").is_err());
    fs::write(root.join("bad"), [255]).unwrap();
    assert!(paths.read_text("bad").is_err());
    fs::File::create(root.join("big"))
        .unwrap()
        .set_len(8 * 1024 * 1024 + 1)
        .unwrap();
    assert!(paths.read_text("big").is_err());
    #[cfg(unix)]
    {
        let outside = sandbox.0.join("outside");
        fs::write(&outside, "external").unwrap();
        std::os::unix::fs::symlink(outside, root.join("link")).unwrap();
        assert!(paths.read_text("link").is_err());
    }
}

/// `SetVehicleDataPath`, `GetVehicleDataPath` and `GetVehicleDataFile` of
/// ChVehicleDataPath.cpp: a prefix of its own, default "../data/vehicle/",
/// joined to a file name by plain concatenation.
#[test]
fn vehicle_prefix_is_independent_of_the_data_prefix() {
    let mut paths = DataPaths::default();
    assert_eq!(paths.vehicle_data_path(), "../data/vehicle/");
    assert_eq!(
        paths
            .vehicle_data_file("hmmwv/hmmwv_Vehicle.json")
            .as_deref(),
        Some("../data/vehicle/hmmwv/hmmwv_Vehicle.json")
    );
    assert!(paths.set_data_path("/opt/data/"));
    assert_eq!(paths.vehicle_data_path(), "../data/vehicle/");
    assert!(paths.set_vehicle_data_path("models"));
    // No separator is inserted, as in C++.
    assert_eq!(
        paths.vehicle_data_file("x.json").as_deref(),
        Some("modelsx.json")
    );
    assert_eq!(paths.data_path(), "/opt/data/");
    let before = paths.clone();
    assert!(!paths.set_vehicle_data_path("a\0b"));
    assert!(!paths.set_vehicle_data_path(&"a".repeat(4097)));
    assert_eq!(paths, before);
    assert!(paths.vehicle_data_file("bad\0name").is_none());
}
