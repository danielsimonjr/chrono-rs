//! ChVisualModel::Erase, EnableWireframe(bool), AddShapeFEA, GetNumShapesFEA, GetShapesFEA,
//! GetShapeFEA and Clear against src/tests/rust/assets-visual-model.sh. The lines are compared
//! as text: shape letters, frame positions and flags are exact.
use chrono_rs::{
    assets::{Material, VisualModel},
    color::Color,
    math::{Frame, Quat, Vec3},
    render::fea::{DataType, Settings},
    surface::TriangleMesh,
};

const TABLE: &str = include_str!("assets-visual-model.txt");

fn line(prefix: &str) -> &'static str {
    let found = TABLE.lines().find_map(|l| l.strip_prefix(prefix));
    found.unwrap_or_else(|| panic!("{prefix}"))
}

// Meshes A, B, C and D; instances A(x=1), B(x=2), A(x=3) and C(x=4) in wireframe.
fn model() -> VisualModel {
    let mut model = VisualModel::default();
    let material = model
        .add_material(Material {
            diffuse: Color::new(0.5, 0.5, 0.5),
            opacity: 1.,
        })
        .unwrap();
    for _ in 0..4 {
        let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]);
        model.add_mesh(mesh.unwrap(), material).unwrap();
    }
    for (mesh, x, wireframe) in [
        (0, 1., false),
        (1, 2., false),
        (0, 3., false),
        (2, 4., true),
    ] {
        let frame = Frame::new(Vec3::new(x, 0., 0.), Quat::IDENTITY);
        model.add_instance(mesh, frame, wireframe).unwrap();
    }
    model
}

fn listing(model: &VisualModel) -> String {
    let snapshot = model.snapshot(Frame::IDENTITY).unwrap();
    let mut out = snapshot.instances.len().to_string();
    for p in &snapshot.instances {
        let letter = ['A', 'B', 'C', 'D'][p.mesh];
        let x = p.frame.position.x;
        out.push_str(&format!(" {letter} {x} {}", u8::from(p.wireframe)));
    }
    out
}

#[test]
fn erase_matches_cpp() {
    for (mesh, name) in ['A', 'B', 'C', 'D'].into_iter().enumerate() {
        let expected = line(&format!("erase {name} "));
        let mut quirks = model();
        let removed = quirks.erase(mesh, true);
        assert_eq!(listing(&quirks), expected, "{name}");
        assert_eq!(removed, usize::from(mesh < 3));
        // The documented behaviour erases every instance of the shape: it differs from the
        // C++ result only for A, which has two instances.
        let mut documented = model();
        let removed = documented.erase(mesh, false);
        if name == 'A' {
            assert_eq!(removed, 2);
            assert_eq!(listing(&documented), "2 B 2 0 C 4 1");
        } else {
            assert_eq!(listing(&documented), expected, "{name}");
        }
    }
    // An unknown mesh removes nothing.
    let mut m = model();
    assert_eq!(m.erase(99, false), 0);
    assert_eq!(listing(&m), line("erase D "));
}

#[test]
fn wireframe_fea_and_clear_match_cpp() {
    for value in [true, false] {
        let mut m = model();
        m.set_wireframe_all(value);
        let flags = m.snapshot(Frame::IDENTITY).unwrap().instances;
        let text: Vec<String> = flags
            .iter()
            .map(|p| u8::from(p.wireframe).to_string())
            .collect();
        let expected = line(&format!("wireframe {} ", u8::from(value)));
        assert_eq!(text.join(" "), expected);
    }
    let mut m = model();
    let second = Settings {
        data: DataType::SpeedNorm,
        ..Settings::default()
    };
    assert_eq!(m.add_fea_shape(Settings::default()), Some(0));
    assert_eq!(m.add_fea_shape(second), Some(1));
    let types: Vec<String> = m
        .fea_shapes()
        .iter()
        .map(|s| (s.data as i32).to_string())
        .collect();
    let same = u8::from(m.fea_shape(1) == Some(&second));
    let text = format!("{} {} {same}", m.fea_shapes().len(), types.join(" "));
    assert_eq!(text, line("fea "));
    assert_eq!(m.fea_shape(2), None);
    assert_eq!(m.num_shapes().to_string(), line("shapes "));
    // Rejected settings leave the model unchanged.
    let bad = Settings {
        range: [0., f64::NAN],
        ..Settings::default()
    };
    assert_eq!(m.add_fea_shape(bad), None);
    let bad = Settings {
        shrink: Some(f64::INFINITY),
        ..Settings::default()
    };
    assert_eq!(m.add_fea_shape(bad), None);
    assert_eq!(m.fea_shapes().len(), 2);
    let mut full = VisualModel::default();
    for i in 0..VisualModel::MAX_ITEMS {
        assert_eq!(full.add_fea_shape(Settings::default()), Some(i));
    }
    assert_eq!(full.add_fea_shape(Settings::default()), None);
    assert_eq!(full.fea_shapes().len(), VisualModel::MAX_ITEMS);
    m.clear();
    assert!(m.snapshot(Frame::IDENTITY).unwrap().instances.is_empty());
    let text = format!("{} {}", m.num_shapes(), m.fea_shapes().len());
    assert_eq!(text, line("clear "));
    // The meshes outlive Clear: a new instance of mesh 0 is accepted.
    assert!(m.mesh(0).is_some());
    assert_eq!(m.add_instance(0, Frame::IDENTITY, false), Some(0));
}
