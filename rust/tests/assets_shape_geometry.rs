//! The primitive visual shapes built from their geometry objects (ChVisualShapeBox(const
//! ChBox&) and the others) and GetGeometry, against src/tests/rust/assets-shape-geometry.sh:
//! the bounding box and the sizes, exact.
use chrono_rs::{
    geometry::{
        AnyGeometry, Capsule, Cone, Cuboid, Cylinder, Ellipsoid, RoundedBox, RoundedCylinder,
        Sphere,
    },
    math::Vec3,
    render::model::Shape,
};

const TABLE: &str = include_str!("assets-shape-geometry.txt");

fn row(name: &str) -> Vec<f64> {
    let line = TABLE.lines().find(|l| l.split(' ').next() == Some(name));
    let line = line.unwrap_or_else(|| panic!("{name}"));
    line.split(' ')
        .skip(1)
        .map(|t| t.parse().unwrap())
        .collect()
}

fn sizes(g: &AnyGeometry) -> Vec<f64> {
    let z = Vec3::new(0., 0., 0.);
    let xyz = |v: Vec3| vec![v.x, v.y, v.z];
    match g {
        AnyGeometry::Box(b) => xyz(b.map_or(z, |b| b.lengths())),
        AnyGeometry::Sphere(s) => vec![s.map_or(0., |s| s.radius())],
        AnyGeometry::Ellipsoid(e) => xyz(e.map_or(z, |e| e.semiaxes())),
        AnyGeometry::Cylinder(c) => {
            vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())]
        }
        AnyGeometry::Capsule(c) => vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())],
        AnyGeometry::Cone(c) => vec![c.map_or(0., |c| c.radius()), c.map_or(0., |c| c.height())],
        AnyGeometry::RoundedBox(b) => {
            let mut v = xyz(b.map_or(z, |b| b.lengths()));
            v.push(b.map_or(0., |b| b.sphere_radius()));
            v
        }
        AnyGeometry::RoundedCylinder(c) => vec![
            c.map_or(0., |c| c.radius()),
            c.map_or(0., |c| c.height()),
            c.map_or(0., |c| c.sphere_radius()),
        ],
        _ => unreachable!(),
    }
}

fn check(name: &str, geometry: AnyGeometry) {
    let shape = Shape::from_geometry(&geometry).unwrap();
    let expected = row(name);
    assert_eq!(sizes(&shape.geometry().unwrap()), expected[6..], "{name}");
    // Shape::bounding_box has no box for zero sizes, where C++ gives a box of zeros.
    if let Some(b) = shape.bounding_box() {
        let out = [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z];
        assert_eq!(out, expected[..6], "{name}");
    } else {
        assert!(name.starts_with("default-") && expected[..6].iter().all(|&v| v == 0.));
    }
}

#[test]
fn shapes_from_geometry_match_cpp() {
    check(
        "box",
        AnyGeometry::Box(Cuboid::new(Vec3::new(1.5, 0.25, 3.))),
    );
    check("sphere", AnyGeometry::Sphere(Sphere::new(0.7)));
    check(
        "ellipsoid",
        AnyGeometry::Ellipsoid(Ellipsoid::new(Vec3::new(1., 2.5, 0.5))),
    );
    check("cylinder", AnyGeometry::Cylinder(Cylinder::new(0.4, 1.9)));
    check("capsule", AnyGeometry::Capsule(Capsule::new(0.3, 1.1)));
    check("cone", AnyGeometry::Cone(Cone::new(0.6, 1.3)));
    let rounded = RoundedBox::new(Vec3::new(2., 1., 0.5), 0.1);
    check("roundedbox", AnyGeometry::RoundedBox(rounded));
    let rounded = RoundedCylinder::new(0.8, 2.2, 0.15);
    check("roundedcylinder", AnyGeometry::RoundedCylinder(rounded));
    // The default geometry gives zero sizes.
    for (name, g) in [
        ("default-box", AnyGeometry::Box(None)),
        ("default-sphere", AnyGeometry::Sphere(None)),
        ("default-ellipsoid", AnyGeometry::Ellipsoid(None)),
        ("default-cylinder", AnyGeometry::Cylinder(None)),
        ("default-capsule", AnyGeometry::Capsule(None)),
        ("default-cone", AnyGeometry::Cone(None)),
        ("default-roundedbox", AnyGeometry::RoundedBox(None)),
        (
            "default-roundedcylinder",
            AnyGeometry::RoundedCylinder(None),
        ),
    ] {
        check(name, g);
    }
}

#[test]
fn other_shapes_and_bad_sizes_have_no_geometry() {
    assert!(Shape::from_geometry(&AnyGeometry::Mesh(None)).is_none());
    assert!(Shape::Sphere(-1.).geometry().is_none());
    assert!(Shape::Box(Vec3::new(f64::NAN, 1., 1.)).geometry().is_none());
    assert!(Shape::zero("BARREL").unwrap().geometry().is_none());
}
