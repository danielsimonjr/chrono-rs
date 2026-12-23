//! The custom command hooks of ChBlender against blender-commands.sh.
use chrono_rs::{
    assets::{BlenderExport, BlenderScene, Material, VisualModel, MAX_COMMAND_BYTES},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

const SCRIPT: &str = "chrono_custom_script = 1\nchrono_custom_more = 2";

fn model() -> VisualModel {
    let mut m = VisualModel::default();
    let id = m
        .add_material(Material {
            diffuse: Color::new(1., 1., 1.),
            opacity: 1.,
        })
        .unwrap();
    let mesh = TriangleMesh::new(
        vec![
            Vec3::new(-0.375, -0.5, 0.),
            Vec3::new(0.375, -0.5, 0.),
            Vec3::new(0., 0.5, 0.),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap();
    m.add_mesh(mesh, id).unwrap();
    for _ in 0..3 {
        m.add_instance(0, Frame::IDENTITY, false).unwrap();
    }
    m
}

fn options(quirks: bool) -> BlenderScene {
    BlenderScene {
        item_axes: Some(0.125),
        background: Color::new(0.25, 0.5, 0.75),
        custom_script: SCRIPT.into(),
        compiled_quirks: quirks,
        ..Default::default()
    }
}

/// The same classification as the Python of blender-commands.sh.
fn classify(index: usize, text: &str) -> Vec<String> {
    let mut rows = Vec::new();
    let mut owner = -1i64;
    for (number, line) in text.lines().enumerate() {
        if let Some(rest) = line.strip_prefix("make_chrono_object_assetlist('body_") {
            owner = rest.split('\'').next().unwrap().parse().unwrap();
        }
        let row = if let Some(rest) = line.strip_prefix("chrono_custom_") {
            let (key, value) = rest.split_once(" = ").unwrap();
            Some(format!("{key},{value}"))
        } else if line == "# Custom user-added script:" {
            Some("header,0".into())
        } else if let Some(v) = line.strip_prefix("chrono_view_item_csys_size = ") {
            Some(format!("setting,{:?}", v.parse::<f64>().unwrap()))
        } else if line.starts_with("chrono_background") {
            Some("background,0".into())
        } else {
            None
        };
        if let Some(row) = row {
            rows.push((owner, number, row));
        }
    }
    rows.sort();
    rows.into_iter()
        .map(|(owner, _, row)| format!("{index},{owner},{row}"))
        .collect()
}

/// Run the frame sequence of blender-commands.sh and return the scripts.
fn export(quirks: bool) -> Vec<String> {
    let mut e =
        BlenderExport::with_scene(&model(), &[0, 1, 2], false, &[], &options(quirks)).unwrap();
    let mut files = vec![e.assets().to_owned()];
    for i in 0..4 {
        match i {
            0 => {
                assert!(e.set_custom_commands(0, "chrono_custom_b0 = 0"));
                assert!(e.set_custom_data("chrono_custom_data = 0"));
            }
            1 => {
                assert!(e.set_custom_commands(0, "chrono_custom_b0 = 1"));
                assert!(e.set_custom_commands(2, "chrono_custom_b2 = 1\nchrono_custom_c2 = 1"));
                assert!(e.set_custom_data("chrono_custom_data = 1"));
            }
            2 => {
                assert!(e.remove(0));
                assert!(e.set_custom_data(""));
            }
            _ => {
                e.add_all();
                assert!(e.set_custom_data("chrono_custom_data = 3\nchrono_custom_more = 3"));
            }
        }
        let poses: Vec<_> = (0..3)
            .map(|b| Frame::new(Vec3::new(b as f64, i as f64 / 8., 0.), Quat::IDENTITY))
            .collect();
        files.push(e.frame(&poses).unwrap());
    }
    files
}

fn rows(files: &[String]) -> Vec<String> {
    files
        .iter()
        .enumerate()
        .flat_map(|(i, text)| classify(i, text))
        .collect()
}

#[test]
fn compiled_quirks_match_chblender() {
    let expected: Vec<&str> = include_str!("blender-commands.csv").lines().collect();
    assert_eq!(expected.len(), 20);
    assert_eq!(rows(&export(true)), expected);
}

#[test]
fn default_writes_the_documented_background() {
    // ChBlender.h:140: the background belongs to the assets script. Only
    // that row differs from the compiled C++, before the symbol settings.
    let files = export(false);
    let mut expected: Vec<String> = include_str!("blender-commands.csv")
        .lines()
        .map(String::from)
        .collect();
    let at = expected
        .iter()
        .position(|r| r.starts_with("0,-1,setting"))
        .unwrap();
    expected.insert(at, "0,-1,background,0".into());
    assert_eq!(rows(&files), expected);
    assert!(files[0].contains("chrono_background = (0.25,0.5,0.75)\n"));
    assert!(files[0].contains(
        "bpy.context.scene.world.node_tree.nodes['Background'].inputs[0].default_value = (*chrono_background, 1)"
    ));
    // White by default, as ChBlender.cpp:47.
    let plain = BlenderExport::new(&model(), &[0, 1, 2], false).unwrap();
    assert!(plain
        .assets()
        .contains("chrono_background = (1.0,1.0,1.0)\n"));
    assert!(!plain.assets().contains("# Custom user-added script:"));
}

#[test]
fn empty_commands_write_an_empty_line_and_clear_removes_them() {
    let mut e = BlenderExport::new(&model(), &[0, 1, 2], false).unwrap();
    let poses = [Frame::IDENTITY; 3];
    let base = e.frame(&poses).unwrap();
    assert!(e.set_custom_commands(1, ""));
    assert_eq!(e.custom_commands(1), Some(""));
    let with = e.frame(&poses).unwrap();
    assert_eq!(with.len(), base.len() + 1);
    let body2 = base.find("make_chrono_object_assetlist('body_2'").unwrap();
    assert_eq!(&with[body2..body2 + 1], "\n");
    assert!(e.clear_custom_commands(1));
    assert_eq!(e.custom_commands(1), None);
    assert_eq!(e.frame(&poses).unwrap(), base);
}

#[test]
fn rejections_leave_the_exporter_unchanged() {
    let mut e = BlenderExport::new(&model(), &[0, 1, 2], false).unwrap();
    assert!(e.set_custom_commands(0, "a = 1"));
    assert!(e.set_custom_data("b = 2"));
    let big = "x".repeat(MAX_COMMAND_BYTES + 1);
    let max = "x".repeat(MAX_COMMAND_BYTES);
    assert!(!e.set_custom_commands(3, "c = 3"));
    assert!(!e.clear_custom_commands(3));
    assert!(!e.set_custom_commands(0, &big));
    assert!(!e.set_custom_data(&big));
    assert_eq!(e.custom_commands(0), Some("a = 1"));
    assert_eq!(e.custom_data(), "b = 2");
    assert!(e.set_custom_commands(1, &max) && e.set_custom_data(&max));
    // Scene options: a long script and a background outside [0, 1].
    let m = model();
    let mut o = options(false);
    o.custom_script = big;
    assert!(BlenderExport::with_scene(&m, &[0, 1, 2], false, &[], &o).is_none());
    o.custom_script = max;
    assert!(BlenderExport::with_scene(&m, &[0, 1, 2], false, &[], &o).is_some());
    o.background = Color::new(1.5, 0., 0.);
    assert!(BlenderExport::with_scene(&m, &[0, 1, 2], false, &[], &o).is_none());
    o.compiled_quirks = true;
    assert!(BlenderExport::with_scene(&m, &[0, 1, 2], false, &[], &o).is_none());
}
