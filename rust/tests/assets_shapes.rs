//! GetBoundingBox, getters and GetTypeAsString of the primitive visual shapes
//! against src/tests/rust/assets-shapes.sh.
use chrono_rs::{
    math::Vec3,
    render::{
        model::{report_unsupported, Shape, SHAPE_TYPES},
        shapes::Barrel,
    },
};
use std::collections::HashSet;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn barrel(low: f64, high: f64, vertical_axis: f64, horizontal_axis: f64, offset: f64) -> Shape {
    // The C++ constructor takes full axes; the shape keeps semiaxes.
    Shape::Barrel(Barrel {
        low,
        high,
        vertical: vertical_axis / 2.,
        horizontal: horizontal_axis / 2.,
        offset,
    })
}

// The getters of each shape, in the order of the generator.
fn getters(s: &Shape) -> Vec<f64> {
    let xyz = |p: Vec3| [p.x, p.y, p.z];
    match *s {
        Shape::Box(_) => [xyz(s.lengths().unwrap()), xyz(s.half_lengths().unwrap())].concat(),
        Shape::Sphere(_) => vec![s.radius().unwrap()],
        Shape::Ellipsoid(_) => [xyz(s.semiaxes().unwrap()), xyz(s.axes().unwrap())].concat(),
        Shape::Cylinder { .. } | Shape::Cone { .. } => {
            vec![s.radius().unwrap(), s.height().unwrap()]
        }
        Shape::Capsule { .. } => vec![
            s.radius().unwrap(),
            s.height().unwrap(),
            s.length().unwrap(),
        ],
        Shape::RoundedBox { .. } => [
            &xyz(s.lengths().unwrap())[..],
            &xyz(s.half_lengths().unwrap()),
            &[s.sphere_radius().unwrap()],
        ]
        .concat(),
        Shape::RoundedCylinder { .. } => {
            vec![
                s.radius().unwrap(),
                s.height().unwrap(),
                s.sphere_radius().unwrap(),
            ]
        }
        Shape::Barrel(b) => vec![b.low, b.high, b.vertical, b.horizontal, b.offset],
        Shape::Die(_) => vec![],
    }
}

#[test]
fn shapes_match_chrono() {
    let shapes = [
        Shape::Box(v(0.4, 1.5, 2.25)),
        Shape::Sphere(0.7),
        Shape::Ellipsoid(v(0.3, 1.25, 2.) * 0.5),
        Shape::Cylinder {
            radius: 0.6,
            height: 1.8,
        },
        Shape::Capsule {
            radius: 0.35,
            height: 1.1,
        },
        Shape::Cone {
            radius: 0.9,
            height: 2.6,
        },
        Shape::RoundedBox {
            lengths: v(1.2, 0.8, 2.4),
            radius: 0.15,
        },
        Shape::RoundedCylinder {
            radius: 0.5,
            height: 1.4,
            rim: 0.1,
        },
        barrel(-0.4, 0.9, 0.7, 0.5, 0.2),
        barrel(-1.2, 1.3, 0.7, 0.5, 0.2),
    ];
    let csv = include_str!("assets-shapes.csv");
    let mut rows = csv.lines().map(|l| l.split(',').collect::<Vec<_>>());
    // The bounding boxes are sums and halvings of the inputs: exact up to
    // one rounding of the halved values.
    let tol = 1e-15;
    let mut worst = 0f64;
    for s in &shapes {
        let row = rows.next().unwrap();
        let expected: Vec<f64> = row.iter().map(|x| x.parse().unwrap()).collect();
        assert_eq!(expected[0], 0.);
        assert_eq!(SHAPE_TYPES[expected[1] as usize], s.type_name());
        let b = s.bounding_box().unwrap();
        let actual: Vec<f64> = [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
            .into_iter()
            .chain(getters(s))
            .collect();
        assert_eq!(actual.len(), expected.len() - 2, "{row:?}");
        for (a, e) in actual.iter().zip(&expected[2..]) {
            assert!((a - e).abs() <= tol, "{} {a} vs {e}", s.type_name());
            worst = worst.max((a - e).abs());
        }
    }
    for (t, ty) in SHAPE_TYPES.iter().enumerate() {
        let row = rows.next().unwrap();
        assert_eq!((row[0], row[1].parse::<usize>().unwrap()), ("1", t));
        let name: String = row[2..]
            .iter()
            .map(|c| c.parse::<u8>().unwrap() as char)
            .collect();
        assert_eq!(&name, ty);
    }
    // Defaults of a visual shape: not mutable, single faced, no material.
    assert_eq!(rows.next().unwrap(), ["2", "0", "0", "0"]);
    let mut reported = HashSet::new();
    let first = report_unsupported(&mut reported, "SURFACE", "VSG");
    let second = report_unsupported(&mut reported, "SURFACE", "VSG");
    let other = report_unsupported(&mut reported, "SURFACE", "Irrlicht");
    let row = rows.next().unwrap();
    assert_eq!(
        row,
        [
            "3",
            &(first as u8).to_string(),
            &(second as u8).to_string(),
            &(other as u8).to_string()
        ]
    );
    assert!(rows.next().is_none());
    println!("{} shapes, largest error {worst:e}", shapes.len());
}

#[test]
fn defaults_and_rejections() {
    for name in [
        "BOX",
        "DIE",
        "SPHERE",
        "ELLIPSOID",
        "CYLINDER",
        "CAPSULE",
        "CONE",
        "ROUNDEDBOX",
        "ROUNDEDCYL",
        "BARREL",
    ] {
        let zero = Shape::zero(name).unwrap();
        assert_eq!(zero.type_name(), name);
        // The default shape has a box of zeros, as in C++ (assets-shape-geometry.txt).
        let b = zero.bounding_box().unwrap();
        assert_eq!((b.min, b.max), (v(0., 0., 0.), v(0., 0., 0.)), "{name}");
    }
    assert!(Shape::zero("GLYPH").is_none() && Shape::zero("LINE").is_none());
    // Negative sizes have no geometry, so no bounding box.
    assert!(Shape::Die(v(1., -1., 1.)).bounding_box().is_none());
    assert!(Shape::Cylinder {
        radius: -1.,
        height: 1.
    }
    .bounding_box()
    .is_none());
    assert_eq!(Shape::Sphere(1.).lengths(), None);
    assert_eq!(Shape::Box(v(1., 2., 3.)).radius(), None);
    assert_eq!(
        Shape::Capsule {
            radius: 1.,
            height: 2.
        }
        .semiaxes(),
        None
    );
    assert_eq!(
        Shape::Cone {
            radius: 1.,
            height: 2.
        }
        .length(),
        None
    );
    assert_eq!(Shape::Sphere(1.).sphere_radius(), None);
    assert_eq!(Shape::Sphere(1.).height(), None);
}
