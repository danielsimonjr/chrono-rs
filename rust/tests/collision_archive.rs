//! Archives of the collision shapes and models and the unsupported-shape
//! report against compiled C++ (src/tests/rust/geometry-any.sh).
use chrono_rs::{
    collision::{
        shape::{ConnectedTriangle, SegmentShape},
        CollisionModel, CollisionShape, CollisionShapeType, ShapeGeometry, UnsupportedShapes,
    },
    math::Vec3,
    physics::contact_material::ContactMaterial,
};

fn archives() -> Vec<(&'static str, &'static str)> {
    include_str!("collision-archive.txt")
        .lines()
        .map(|l| l.split_once('\t').unwrap())
        .collect()
}

fn archive(name: &str) -> &'static str {
    archives().iter().find(|a| a.0 == name).unwrap().1
}

/// The text without spaces and with every number in one form.
fn normal(text: &str) -> String {
    let mut out = String::new();
    for part in text
        .replace(' ', "")
        .split_inclusive(['{', '}', '[', ']', ',', ':'])
    {
        let (word, end) = part.split_at(part.len() - 1);
        match word.parse::<f64>() {
            Ok(x) => out += &format!("{x}"),
            Err(_) => out += word,
        }
        out += end;
    }
    out
}

#[test]
fn collision_archives_match_cpp() {
    let archives = archives();
    assert_eq!(archives.len(), 25);
    for (name, text) in archives.iter().filter(|(name, _)| *name != "model-shared") {
        let (quirks, default) = if name.starts_with("model") {
            let m = CollisionModel::from_archive(text).expect(name);
            (m.to_archive(true), m.to_archive(false))
        } else {
            let s = CollisionShape::from_archive(text).expect(name);
            (s.to_archive(true), s.to_archive(false))
        };
        assert_eq!(normal(&quirks.expect(name)), normal(text), "{name}");
        // The default differs only where C++ loses data.
        let lossy = ["segment", "connected-triangle", "model", "model-empty"].contains(name);
        assert_eq!(normal(&default.unwrap()) != normal(text), lossy, "{name}");
    }
    let shape = |name| CollisionShape::from_archive(archive(name)).unwrap();
    let ContactMaterial::Nsc(m) = shape("sphere").material().copied().unwrap() else {
        panic!("NSC");
    };
    assert_eq!((m.friction.sliding_friction, m.compliance), (0.75, 0.125));
    let ContactMaterial::Smc(m) = shape("ellipsoid").material().copied().unwrap() else {
        panic!("SMC");
    };
    assert_eq!((m.young_modulus, m.poisson_ratio), (3e6, 0.25));
    assert!(shape("mesh").is_mutable() && !shape("box").is_mutable());
    assert_eq!(shape("ellipsoid").lengths(), Some(Vec3::new(1., 2., 3.)));
    assert_eq!(shape("sphere-empty").radius(), Some(0.));
    let model = CollisionModel::from_archive(archive("model")).unwrap();
    assert_eq!((model.envelope(), model.safe_margin()), (0.0625, 0.03125));
    assert_eq!(model.num_shapes(), 4);
    // C++ wrote {} for the family of a model in family 3.
    assert_eq!((model.family(), model.collides_with(5)), (0, Some(true)));
    let materials = model.shape_instances().iter().map(|s| s.shape.material());
    let materials: Vec<_> = materials.collect();
    assert!(materials[0] == materials[1] && materials[2] != materials[1]);
    assert!(materials[3].is_none());

    // C++ writes the second use of a shape, a mesh or a path as a reference
    // (ChArchiveJSON.cpp:209-245); each use reads as a copy.
    let shared = CollisionModel::from_archive(archive("model-shared")).expect("model-shared");
    let s = shared.shape_instances();
    assert_eq!(s.len(), 6);
    assert_eq!(s[0].shape.radius(), Some(0.5));
    assert_eq!(s[1].shape.radius(), Some(0.5));
    assert_eq!(s[1].frame.position, Vec3::X);
    let faces = |i: usize| s[i].shape.any_geometry().map(|g| format!("{:?}", g));
    assert!(faces(2).is_some() && faces(2) == faces(3));
    assert!(faces(4).is_some() && faces(4) == faces(5));
    // The written copy reads back.
    let text = shared.to_archive(false).unwrap();
    assert_eq!(CollisionModel::from_archive(&text).unwrap().num_shapes(), 6);
    // A reference to an object not read before is refused.
    let dangling = archive("model-shared").replace(
        "\"_reference_ID\": 1000000001",
        "\"_reference_ID\": 1000000099",
    );
    assert!(CollisionModel::from_archive(&dangling).is_none());
}

#[test]
fn default_archives_keep_what_cpp_loses() {
    let segment = SegmentShape {
        points: [Vec3::X, Vec3::Y],
        owns: [true, false],
        radius: 0.125,
    };
    let triangle = ConnectedTriangle {
        vertices: [Vec3::X, Vec3::Y, Vec3::Z],
        neighbors: [None, Some(Vec3::X), None],
        owns_vertex: [true, false, true],
        owns_edge: [false, true, false],
        sphere_radius: 0.25,
    };
    let shape = |g| CollisionShape::new(g, None).unwrap();
    let copy = |s: &CollisionShape, quirks| {
        CollisionShape::from_archive(&s.to_archive(quirks).unwrap()).unwrap()
    };
    let s = shape(ShapeGeometry::Segment(segment));
    let t = shape(ShapeGeometry::ConnectedTriangle(triangle));
    let points = |s: &CollisionShape| match s.geometry() {
        ShapeGeometry::Segment(s) => *s,
        _ => panic!("segment"),
    };
    let corners = |s: &CollisionShape| match s.geometry() {
        ShapeGeometry::ConnectedTriangle(t) => *t,
        _ => panic!("triangle"),
    };
    assert_eq!(points(&copy(&s, false)), segment);
    assert_eq!(corners(&copy(&t, false)), triangle);
    let lost = SegmentShape {
        radius: 0.125,
        ..SegmentShape::default()
    };
    assert_eq!(points(&copy(&s, true)), lost);
    assert_eq!(corners(&copy(&t, true)), ConnectedTriangle::default());
    let mut m = CollisionModel::default();
    assert!(m.set_family(3) && m.disallow_collisions_with(5));
    let read = |quirks| CollisionModel::from_archive(&m.to_archive(quirks).unwrap()).unwrap();
    assert_eq!(
        (read(false).family_group(), read(false).family_mask()),
        (8, 0x7FDF)
    );
    assert_eq!(
        (read(true).family_group(), read(true).family_mask()),
        (1, 0x7FFF)
    );
    m.set_contactable(Some(0));
    assert!(m.to_archive(false).is_none());
}

#[test]
fn invalid_collision_archives_are_rejected() {
    let sphere = archive("sphere");
    for (from, to) in [
        ("0.75", "-0.75"),
        ("SPHERE\",\"gsphere", "BOX\",\"gsphere"),
        ("ChContactMaterialNSC\",", "ChContactMaterialXYZ\","),
        ("\"is_mutable\"", "\"mutable\""),
    ] {
        let text = sphere.replace(from, to);
        assert_ne!(text, sphere, "{from}");
        assert!(CollisionShape::from_archive(&text).is_none(), "{from}");
    }
    assert!(CollisionShape::from_archive("{}").is_none());
    let model = archive("model");
    for (from, to) in [
        ("0.0625", "-1"),
        // A reference to a material that was not written.
        (
            "\"_reference_ID\": 1000000002",
            "\"_reference_ID\": 1000000099",
        ),
        (
            "\"contactable\": { \"_reference_ID\": 0}",
            "\"contactable\": { \"_reference_ID\": 1}",
        ),
        ("\"family_group\": {}", "\"family_group\": 3"),
    ] {
        let text = model.replace(from, to);
        assert_ne!(text, model, "{from}");
        assert!(CollisionModel::from_archive(&text).is_none(), "{from}");
    }
}

#[test]
fn unsupported_shapes_are_reported_once() {
    let mut reports = UnsupportedShapes::default();
    let text = reports
        .report(CollisionShapeType::Cone, "Bullet collision")
        .unwrap();
    assert_eq!(
        text,
        "Warning: the Bullet collision system does not support collision shapes of type CONE; \
         the shape is excluded from the collision model. Further occurrences of this shape type \
         are not reported."
    );
    assert_eq!(
        reports.report(CollisionShapeType::Cone, "Bullet collision"),
        None
    );
    assert!(reports
        .report(CollisionShapeType::Barrel, "Bullet collision")
        .is_some());
    assert!(reports
        .report(CollisionShapeType::Cone, "Multicore collision")
        .is_some());
    assert_eq!(reports.len(), 3);
}
