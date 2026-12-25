//! The defaults of ChVisualSystem::Settings (VisualSettings::default) against
//! src/tests/rust/assets-visual-settings.sh, field by field and exact.
use chrono_rs::{math::Vec3, mbs_yaml::utils::VisualSettings};

const TABLE: &str = include_str!("assets-visual-settings.txt");

fn value(name: &str) -> &'static str {
    let prefix = format!("{name} ");
    let found = TABLE.lines().find_map(|l| l.strip_prefix(prefix.as_str()));
    found.unwrap_or_else(|| panic!("{name}"))
}

fn vec3(name: &str) -> Vec3 {
    let v: Vec<f64> = value(name).split(' ').map(|t| t.parse().unwrap()).collect();
    Vec3::new(v[0], v[1], v[2])
}

fn flag(name: &str) -> bool {
    value(name) == "1"
}

#[test]
fn settings_defaults_match_cpp() {
    let s = VisualSettings::default();
    assert_eq!(s.render, flag("render"));
    assert_eq!(s.render_fps, value("render_fps").parse::<f64>().unwrap());
    // CameraVerticalDir: Y or Z.
    assert_eq!(s.camera_vertical.to_string(), value("camera_vertical"));
    assert!(matches!(s.camera_vertical, 'Y' | 'Z'));
    assert_eq!(s.camera_location, vec3("camera_location"));
    assert_eq!(s.camera_target, vec3("camera_target"));
    assert_eq!(s.enable_shadows, flag("enable_shadows"));
    assert_eq!(s.write_images, flag("write_images"));
    assert_eq!(s.image_type, value("image_type"));
}
