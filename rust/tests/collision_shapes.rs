//! The `ChCollisionShape` classes against compiled C++
//! (src/tests/rust/collision-shapes.sh): constructors, type, material and
//! contact method, mutable flag, parent link, bounding box and getters.
use chrono_rs::{
    collision::{
        shape::{BarrelShape, ConnectedTriangle, SegmentShape},
        CollisionShape, CollisionShapeType, ShapeGeometry,
    },
    line_path::{LinePath, Piece},
    math::{Frame, Quat, Vec3},
    physics::contact_material::{ContactMaterial, ContactMethod},
    surface::{Triangle, TriangleMesh},
};
use std::f64::consts::FRAC_PI_2;

// Copies, halvings and sums of exactly representable inputs: exact.
const TOL: f64 = 0.;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The shapes in the generator's order, with their getter values.
fn shapes() -> Vec<(CollisionShape, Vec<f64>)> {
    let nsc = Some(ContactMaterial::default_material(ContactMethod::Nsc));
    let smc = Some(ContactMaterial::default_material(ContactMethod::Smc));
    let mut out = Vec::new();
    let new = |g, m| CollisionShape::new(g, m).unwrap();
    let mut push = |s: CollisionShape, f: &dyn Fn(&CollisionShape) -> Vec<f64>| {
        let values = f(&s);
        out.push((s, values));
    };
    let radius = |s: &CollisionShape| vec![s.radius().unwrap()];
    for s in [
        CollisionShape::empty(CollisionShapeType::Sphere),
        CollisionShape::sphere(nsc, 0.3).unwrap(),
        CollisionShape::sphere(smc, 0.4).unwrap(),
    ] {
        push(s, &radius);
    }
    let halves = |s: &CollisionShape| {
        let mut x = xyz(s.half_lengths().unwrap()).to_vec();
        x.extend(xyz(s.lengths().unwrap()));
        x
    };
    for s in [
        CollisionShape::empty(CollisionShapeType::Ellipsoid),
        CollisionShape::ellipsoid(nsc, v(1., 2., 3.)).unwrap(),
        CollisionShape::ellipsoid(smc, v(0.5, 0.25, 4.)).unwrap(),
        CollisionShape::ellipsoid(nsc, v(0.1, 0.2, 0.3)).unwrap(),
        CollisionShape::empty(CollisionShapeType::Box),
        CollisionShape::cuboid(nsc, v(1., 2., 3.)).unwrap(),
        CollisionShape::cuboid(smc, v(0.5, 0.25, 4.)).unwrap(),
        CollisionShape::cuboid(nsc, v(0.1, 0.2, 0.3)).unwrap(),
    ] {
        push(s, &halves);
    }
    for s in [
        CollisionShape::empty(CollisionShapeType::RoundedBox),
        CollisionShape::rounded_box(nsc, v(1., 2., 3.), 0.1).unwrap(),
        CollisionShape::rounded_box(smc, v(0.5, 0.25, 4.), 0.05).unwrap(),
        CollisionShape::rounded_box(nsc, v(0.1, 0.2, 0.3), 0.01).unwrap(),
    ] {
        push(s, &|s| {
            let mut x = halves(s);
            x.push(s.sweep_radius().unwrap());
            x
        });
    }
    let rh = |s: &CollisionShape| vec![s.radius().unwrap(), s.height().unwrap()];
    for s in [
        CollisionShape::empty(CollisionShapeType::Cylinder),
        CollisionShape::cylinder(nsc, 0.5, 2.).unwrap(),
        CollisionShape::cylinder(smc, 0.25, 3.).unwrap(),
    ] {
        push(s, &rh);
    }
    for s in [
        CollisionShape::empty(CollisionShapeType::RoundedCylinder),
        CollisionShape::rounded_cylinder(nsc, 0.5, 2., 0.1).unwrap(),
        CollisionShape::rounded_cylinder(smc, 0.25, 3., 0.05).unwrap(),
    ] {
        push(s, &|s| {
            vec![
                s.radius().unwrap(),
                s.height().unwrap(),
                s.sweep_radius().unwrap(),
            ]
        });
    }
    for s in [
        CollisionShape::empty(CollisionShapeType::Capsule),
        CollisionShape::capsule(nsc, 0.5, 2.).unwrap(),
        CollisionShape::capsule(smc, 0.25, 3.).unwrap(),
    ] {
        push(s, &|s| {
            vec![
                s.radius().unwrap(),
                s.height().unwrap(),
                s.capsule_length().unwrap(),
            ]
        });
    }
    for s in [
        CollisionShape::empty(CollisionShapeType::Cone),
        CollisionShape::cone(nsc, 0.5, 2.).unwrap(),
        CollisionShape::cone(smc, 0.25, 3.).unwrap(),
    ] {
        push(s, &rh);
    }
    let hull = |s: &CollisionShape| match s.geometry() {
        ShapeGeometry::ConvexHull(p) if p.is_empty() => vec![0.],
        ShapeGeometry::ConvexHull(p) => [vec![p.len() as f64], xyz(p[0]).to_vec()].concat(),
        _ => unreachable!(),
    };
    push(CollisionShape::empty(CollisionShapeType::ConvexHull), &hull);
    let points = vec![
        v(1., 2., 3.),
        v(-1., 0.5, 2.),
        v(0., -4., 1.),
        v(0.25, 0., -2.),
    ];
    push(new(ShapeGeometry::ConvexHull(points), nsc), &hull);
    let mesh = TriangleMesh::new(
        vec![
            v(0., 0., 0.),
            v(1., 0., 0.),
            v(0., 2., 0.5),
            v(1., 2., -0.5),
        ],
        vec![[0, 1, 2], [1, 3, 2]],
    )
    .unwrap();
    for (m, is_static, is_convex, radius) in [(nsc, true, false, 0.01), (smc, false, true, 0.)] {
        let g = ShapeGeometry::TriangleMesh {
            mesh: Some(mesh.clone()),
            is_static,
            is_convex,
            radius,
        };
        push(new(g, m), &|s| match s.geometry() {
            ShapeGeometry::TriangleMesh {
                mesh: Some(mesh),
                is_static,
                is_convex,
                ..
            } => vec![
                f64::from(u8::from(*is_static)),
                f64::from(u8::from(*is_convex)),
                s.radius().unwrap(),
                mesh.faces().len() as f64,
            ],
            _ => unreachable!(),
        });
    }
    for (m, b) in [
        (nsc, [-0.2, 0.3, 0.8, 1.2, 0.1]),
        (smc, [-0.5, 0.1, 0.4, 0.6, 0.05]),
    ] {
        let barrel = BarrelShape {
            y_low: b[0],
            y_high: b[1],
            axis_vert: b[2],
            axis_hor: b[3],
            r_offset: b[4],
        };
        push(
            new(ShapeGeometry::Barrel(barrel), m),
            &|s| match s.geometry() {
                ShapeGeometry::Barrel(b) => {
                    vec![b.y_low, b.y_high, b.axis_vert, b.axis_hor, b.r_offset]
                }
                _ => unreachable!(),
            },
        );
    }
    let point = |s: &CollisionShape| match s.geometry() {
        ShapeGeometry::Point { point, .. } => {
            [xyz(*point).to_vec(), vec![s.radius().unwrap()]].concat()
        }
        _ => unreachable!(),
    };
    push(CollisionShape::empty(CollisionShapeType::Point), &point);
    let g = ShapeGeometry::Point {
        point: v(1., -2., 0.5),
        radius: 0.05,
    };
    push(new(g, nsc), &point);
    let segment = SegmentShape {
        points: [v(0.5, 1., -1.), v(2., -1., 3.)],
        owns: [true, false],
        radius: 0.02,
    };
    push(
        new(ShapeGeometry::Segment(segment), smc),
        &|s| match s.geometry() {
            ShapeGeometry::Segment(g) => {
                let mut x = [xyz(g.points[0]), xyz(g.points[1])].concat();
                x.extend([
                    f64::from(u8::from(g.owns[0])),
                    f64::from(u8::from(g.owns[1])),
                    s.radius().unwrap(),
                ]);
                x
            }
            _ => unreachable!(),
        },
    );
    let triangle = |s: &CollisionShape| match s.geometry() {
        ShapeGeometry::Triangle(t) => t.0.iter().flat_map(|&p| xyz(p)).collect(),
        _ => unreachable!(),
    };
    push(
        CollisionShape::empty(CollisionShapeType::Triangle),
        &triangle,
    );
    let t = Triangle([v(0., 0., 1.), v(2., -1., 0.), v(-1., 3., 2.)]);
    push(new(ShapeGeometry::Triangle(t), nsc), &triangle);
    let t = Triangle([v(1., 1., 1.), v(1., 2., 1.), v(3., 1., -1.)]);
    push(new(ShapeGeometry::Triangle(t), smc), &triangle);
    let connected = ConnectedTriangle {
        vertices: [v(0., 0., 0.), v(1., 0., 0.5), v(0., 2., -0.5)],
        neighbors: [None, Some(v(2., 2., 0.)), None],
        owns_vertex: [true, false, true],
        owns_edge: [false, true, true],
        sphere_radius: 0.005,
    };
    push(
        new(ShapeGeometry::ConnectedTriangle(connected), nsc),
        &|s| match s.geometry() {
            ShapeGeometry::ConnectedTriangle(t) => {
                let flag = |b: bool| f64::from(u8::from(b));
                let mut x: Vec<f64> = t
                    .owns_vertex
                    .iter()
                    .chain(&t.owns_edge)
                    .map(|&b| flag(b))
                    .collect();
                x.push(t.sphere_radius);
                x.extend(t.neighbors.iter().map(|n| flag(n.is_some())));
                x
            }
            _ => unreachable!(),
        },
    );
    let path = LinePath::new(
        vec![
            (
                Piece::Segment {
                    start: Vec3::ZERO,
                    end: Vec3::X,
                },
                1.,
            ),
            (
                Piece::Arc {
                    origin: Frame::new(v(1., 0.5, 0.), Quat::IDENTITY),
                    radius: 0.5,
                    angle1: -FRAC_PI_2,
                    angle2: FRAC_PI_2,
                    counterclockwise: true,
                },
                1.,
            ),
        ],
        false,
    )
    .unwrap();
    for (m, sweep_radius) in [(nsc, 0.001), (smc, 0.02)] {
        let g = ShapeGeometry::Path2D {
            path: Some(path.clone()),
            sweep_radius,
        };
        push(new(g, m), &|s| match s.geometry() {
            ShapeGeometry::Path2D { path: Some(p), .. } => {
                vec![s.sweep_radius().unwrap(), p.elements().len() as f64]
            }
            _ => unreachable!(),
        });
    }
    let g = ShapeGeometry::Segment2D {
        segment: Piece::Segment {
            start: v(0., 1., 0.),
            end: v(2., 1., 0.),
        },
        sweep_radius: 0.01,
    };
    push(new(g, nsc), &|s| match s.geometry() {
        ShapeGeometry::Segment2D {
            segment: Piece::Segment { start, end },
            ..
        } => [
            vec![s.sweep_radius().unwrap()],
            xyz(*start).to_vec(),
            xyz(*end).to_vec(),
        ]
        .concat(),
        _ => unreachable!(),
    });
    let g = ShapeGeometry::Arc2D {
        arc: Piece::Arc {
            origin: Frame::new(v(1., 2., 0.), Quat::IDENTITY),
            radius: 0.75,
            angle1: 0.5,
            angle2: 2.5,
            counterclockwise: true,
        },
        sweep_radius: 0.03,
    };
    push(new(g, smc), &|s| match s.geometry() {
        ShapeGeometry::Arc2D {
            arc:
                Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                },
            ..
        } => {
            let mut x = vec![s.sweep_radius().unwrap(), *radius, *angle1, *angle2];
            x.push(f64::from(u8::from(*counterclockwise)));
            x.extend(xyz(origin.position));
            x
        }
        _ => unreachable!(),
    });
    push(
        CollisionShape::base(CollisionShapeType::Tetrahedron, nsc),
        &|_| vec![],
    );
    push(
        CollisionShape::empty(CollisionShapeType::Unknown),
        &|_| vec![],
    );
    out
}

#[test]
fn collision_shapes_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-shapes.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let shapes = shapes();
    assert_eq!(rows.len(), 46);
    assert_eq!(shapes.len(), rows.len());
    let mut worst = 0f64;
    for (k, ((mut shape, mut values), x)) in shapes.into_iter().zip(&rows).enumerate() {
        assert_eq!(x.len(), 23);
        let method = shape
            .contact_method()
            .map_or(-1., |m| f64::from(u8::from(m == ContactMethod::Smc)));
        let before = shape.is_mutable();
        shape.set_mutable(true);
        shape.set_parent_shape(k.checked_sub(1));
        let b = shape.bounding_box();
        values.resize(10, 0.);
        let flag = |b: bool| f64::from(u8::from(b));
        let mut actual = vec![
            k as f64,
            f64::from(shape.kind().code()),
            flag(shape.material().is_some()),
            method,
            flag(before),
            flag(shape.is_mutable()),
            flag(shape.parent_shape().is_some()),
        ];
        actual.extend(xyz(b.min));
        actual.extend(xyz(b.max));
        actual.extend(values);
        for (j, (a, e)) in actual.iter().zip(x).enumerate() {
            let err = (a - e).abs();
            worst = worst.max(err);
            assert!(err <= TOL, "row {k} column {j}: {a} != {e}");
        }
    }
    eprintln!(
        "collision-shapes: {} shapes, largest error {worst:e}",
        rows.len()
    );
}

#[test]
fn shape_type_names_match_get_type_as_string() {
    // ChCollisionShape::GetTypeAsString, in enumerator order.
    let names = "SPHERE ELLIPSOID BOX ROUNDEDBOX CYLINDER ROUNDEDCYL CAPSULE CONVEXHULL TRIANGLEMESH BARREL POINT \
                 SEGMENT TRIANGLE CONNECTEDTRIANGLE CONE TETRAHEDRON PATH2D SEGMENT2D ARC2D UNKNOWN_SHAPE";
    let ours: Vec<&str> = CollisionShapeType::ALL.iter().map(|t| t.as_str()).collect();
    assert_eq!(
        ours.join(" "),
        names.split_whitespace().collect::<Vec<_>>().join(" ")
    );
}

/// C++ stores any size, and its default constructors make zero sizes. A
/// zero radius, height or length builds a shape with that size, its getters,
/// its bounding box and an archive that reads back; negative sizes stay
/// refused.
#[test]
fn zero_sizes_are_kept() {
    let b = |s: &CollisionShape| {
        let b = s.bounding_box();
        (b.min, b.max)
    };
    let s = CollisionShape::sphere(None, 0.).unwrap();
    assert_eq!((s.radius(), b(&s)), (Some(0.), (Vec3::ZERO, Vec3::ZERO)));
    let s = CollisionShape::cylinder(None, 1., 0.).unwrap();
    assert_eq!(
        (s.radius(), s.height(), b(&s)),
        (Some(1.), Some(0.), (v(-1., -1., 0.), v(1., 1., 0.)))
    );
    let s = CollisionShape::cylinder(None, 0., 2.).unwrap();
    assert_eq!(b(&s), (v(0., 0., -1.), v(0., 0., 1.)));
    let s = CollisionShape::cone(None, 0.5, 0.).unwrap();
    assert_eq!((s.radius(), s.height()), (Some(0.5), Some(0.)));
    let s = CollisionShape::capsule(None, 0., 2.).unwrap();
    assert_eq!(s.radius(), Some(0.));
    let s = CollisionShape::cuboid(None, v(1., 2., 0.)).unwrap();
    assert_eq!(
        (s.lengths(), b(&s)),
        (Some(v(1., 2., 0.)), (v(-0.5, -1., 0.), v(0.5, 1., 0.)))
    );
    let s = CollisionShape::ellipsoid(None, v(0., 2., 4.)).unwrap();
    assert_eq!(b(&s), (v(0., -1., -2.), v(0., 1., 2.)));
    let s = CollisionShape::rounded_box(None, v(1., 0., 3.), 0.25).unwrap();
    assert_eq!(
        (s.lengths(), s.sweep_radius()),
        (Some(v(1., 0., 3.)), Some(0.25))
    );
    assert_eq!(b(&s), (v(-0.5, 0., -1.5), v(0.5, 0., 1.5)));
    let s = CollisionShape::rounded_cylinder(None, 0.5, 0., 0.1).unwrap();
    assert_eq!(
        (s.radius(), s.height(), s.sweep_radius()),
        (Some(0.5), Some(0.), Some(0.1))
    );
    for s in [
        CollisionShape::sphere(None, 0.).unwrap(),
        CollisionShape::cylinder(None, 1., 0.).unwrap(),
        CollisionShape::cuboid(None, v(1., 2., 0.)).unwrap(),
        CollisionShape::rounded_cylinder(None, 0.5, 0., 0.1).unwrap(),
    ] {
        let text = s.to_archive(false).unwrap();
        let back = CollisionShape::from_archive(&text).unwrap();
        assert_eq!(
            (back.radius(), back.height(), back.lengths()),
            (s.radius(), s.height(), s.lengths())
        );
    }
    assert!(CollisionShape::sphere(None, -0.1).is_none());
    assert!(CollisionShape::cylinder(None, 1., -1.).is_none());
}

/// An Arc2D shape with radius 0 or -1, which C++ builds and reads, reads its
/// own archive back.
#[test]
fn arc_shapes_with_any_radius_read_back() {
    for radius in [0., -1., 0.75] {
        let arc = Piece::Arc {
            origin: Frame::new(v(1., 2., 0.), Quat::IDENTITY),
            radius,
            angle1: 0.5,
            angle2: 2.5,
            counterclockwise: true,
        };
        let g = ShapeGeometry::Arc2D {
            arc,
            sweep_radius: 0.03,
        };
        let shape = CollisionShape::new(g, None).unwrap();
        let text = shape.to_archive(false).unwrap();
        let back = CollisionShape::from_archive(&text).expect("arc");
        assert_eq!(back.to_archive(false).unwrap(), text);
    }
}

#[test]
fn invalid_shapes_are_rejected() {
    assert!(CollisionShape::sphere(None, f64::NAN).is_none());
    assert!(CollisionShape::cuboid(None, v(1., -1., 1.)).is_none());
    assert!(CollisionShape::capsule(None, 0.1, f64::INFINITY).is_none());
    let g = ShapeGeometry::Segment(SegmentShape {
        radius: -0.1,
        ..SegmentShape::default()
    });
    assert!(CollisionShape::new(g, None).is_none());
    let g = ShapeGeometry::ConvexHull(vec![v(f64::NAN, 0., 0.)]);
    assert!(CollisionShape::new(g, None).is_none());
    let mut shape = CollisionShape::empty(CollisionShapeType::Point);
    assert_eq!(shape.parent_shape(), None);
    shape.set_parent_shape(Some(3));
    assert_eq!(shape.parent_shape(), Some(3));
    assert_eq!(shape.contact_method(), None);
}
