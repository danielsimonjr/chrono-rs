//! Replay the functions of ChCollisionUtils.h on the shapes of
//! ChConvexShape.h, over a table of directions that holds the axes, the
//! thresholds of the cylinder and the cone, and directions of any length.
use chrono_rs::{
    collision::{
        broadphase::{
            grid_broadphase, hash_decode, leaf_grid, GridBody, GridShape, GridType, MAX_GRID_BINS,
        },
        mpr::{shape_center, support_point, support_vertex, FlatShape},
        prims::{box_closest_corner, find_tri_index, get_face_normal, snap_to_triangle_bary},
        ConvexBody, ConvexShape,
    },
    math::{Quat, Vec3},
};

// Closed formulas of a few operations in the C++ order; indices are exact.
const TOL: f64 = 1e-12;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("collision-utils.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn near(a: Vec3, b: &[f64]) {
    let d = a - v(b);
    let e = d.x.abs().max(d.y.abs()).max(d.z.abs());
    assert!(e <= TOL, "{a:?} {b:?}");
}

fn custom(r: &[f64]) -> ConvexShape {
    let (d, sweep) = (v(&r[2..]), r[5]);
    match r[1] as i32 {
        0 => ConvexShape::Sphere { radius: d.x },
        1 => ConvexShape::Ellipsoid { semi_axes: d },
        2 => ConvexShape::Box { half: d },
        3 => ConvexShape::RoundedBox { half: d, sweep },
        4 => ConvexShape::Cylinder {
            radius: d.x,
            half_length: d.z,
        },
        5 => ConvexShape::RoundedCylinder {
            radius: d.x,
            half_length: d.z,
            sweep,
        },
        6 => ConvexShape::Capsule {
            radius: d.x,
            half_length: d.y,
        },
        14 => ConvexShape::Cone {
            radius: d.x,
            half_height: d.z,
        },
        _ => unreachable!(),
    }
}

#[test]
fn support_functions_match_the_reference() {
    let table = rows(1.);
    assert_eq!(table.len(), 8 * 22);
    for r in &table {
        let shape = custom(r);
        let body = ConvexBody {
            shape: shape.clone(),
            position: v(&r[6..]),
            rotation: Quat::new(r[9], r[10], r[11], r[12]),
        };
        let (envelope, n) = (r[13], v(&r[14..]));
        near(support_point(&shape, n, true).unwrap(), &r[17..]);
        let local = ConvexBody {
            shape: shape.clone(),
            ..Default::default()
        };
        near(support_vertex(&local, n, envelope, true).unwrap(), &r[20..]);
        near(support_vertex(&body, n, envelope, true).unwrap(), &r[23..]);
        assert_eq!(shape_center(&body), Some(body.position));
        // The documented capsule stands on local Z, the compiled one on X.
        let documented = support_point(&shape, n, false).unwrap();
        if let ConvexShape::Capsule {
            radius,
            half_length,
        } = shape
        {
            let z = if n.z == 0. { 0. } else { n.z.signum() };
            near(
                documented,
                &[radius * n.x, radius * n.y, half_length * z + radius * n.z],
            );
        } else {
            near(documented, &r[17..]);
        }
    }
}

#[test]
fn point_sets_match_the_reference() {
    let table = rows(2.);
    assert_eq!(table.len(), 3 * 22);
    for r in &table {
        let count = r[2] as usize;
        let points: Vec<Vec3> = (0..count).map(|k| v(&r[3 + 3 * k..])).collect();
        let t = &r[3 + 3 * count..];
        let shape = match r[1] as i32 {
            7 => ConvexShape::ConvexHull(points),
            12 => ConvexShape::Triangle([points[0], points[1], points[2]]),
            _ => ConvexShape::tetrahedron([0, 1, 2, 3], &points).unwrap(),
        };
        let hull = r[1] == 7.;
        let body = ConvexBody {
            shape: shape.clone(),
            position: v(t),
            rotation: Quat::new(t[3], t[4], t[5], t[6]),
        };
        let n = v(&t[8..]);
        near(support_point(&shape, n, false).unwrap(), &t[11..]);
        near(support_vertex(&body, n, t[7], false).unwrap(), &t[14..]);
        // GetCenter_Convex is local; the global center adds the position.
        let shift = if hull { body.position } else { Vec3::ZERO };
        near(shape_center(&body).unwrap() - shift, &t[17..]);
    }
}

#[test]
fn flat_shapes_match_the_reference() {
    let table = rows(3.);
    assert_eq!(table.len(), 3 * 22);
    let mut axis = 0;
    for r in &table {
        let half = v(&r[2..]);
        let shape = match r[1] as i32 {
            0 => FlatShape::Plane { half },
            1 => FlatShape::Disk { radius: half.x },
            _ => FlatShape::Rectangle { half },
        };
        let n = v(&r[5..]);
        let (default, compiled) = (shape.support(n, false).unwrap(), shape.support(n, true));
        if r[8] == 1. {
            near(compiled.unwrap(), &r[9..]);
            assert_eq!(compiled, Some(default));
        } else {
            // The axis of the disk, where C++ returns NaN.
            assert!(r[1] == 1. && n.x == 0. && n.y == 0.);
            assert_eq!((compiled, default), (None, Vec3::new(half.x, 0., 0.)));
            axis += 1;
        }
        assert_eq!(shape.center(), Vec3::ZERO);
    }
    assert_eq!(axis, 3);
    let up = Vec3::new(0., 0., 1.);
    let bad = [f64::NAN, -1.];
    for x in bad {
        let half = Vec3::new(x, 1., 1.);
        assert_eq!(FlatShape::Plane { half }.support(up, false), None);
        assert_eq!(FlatShape::Disk { radius: x }.support(up, false), None);
        assert_eq!(FlatShape::Rectangle { half }.support(up, false), None);
    }
    let disk = FlatShape::Disk { radius: 1. };
    assert_eq!(disk.support(Vec3::new(f64::INFINITY, 0., 0.), false), None);
}

#[test]
fn triangle_and_tetrahedron_projections_match_the_reference() {
    let table = rows(4.);
    assert_eq!(table.len(), 40);
    let mut inside = 0;
    for r in &table {
        let t = [v(&r[1..]), v(&r[4..]), v(&r[7..])];
        let p = v(&r[10..]);
        let s = snap_to_triangle_bary(t, p, true).unwrap();
        assert_eq!(s.on_edge, r[13] == 1.);
        near(s.point, &r[14..]);
        near(s.barycentric, &r[17..]);
        // The documented weights give the point back in every branch.
        let d = snap_to_triangle_bary(t, p, false).unwrap();
        assert_eq!((d.on_edge, d.point), (s.on_edge, s.point));
        let b = d.barycentric;
        near(t[0] * b.x + t[1] * b.y + t[2] * b.z, &r[14..]);
        assert_eq!(d.barycentric == s.barycentric, s.on_edge);
        inside += usize::from(!s.on_edge);
    }
    assert!((5..35).contains(&inside), "{inside}");

    let table = rows(5.);
    assert_eq!(table.len(), 40);
    let mut faces = [0; 4];
    for r in &table {
        let nodes: Vec<Vec3> = (0..5).map(|k| v(&r[4 + 3 * k..])).collect();
        let index = [r[19], r[20], r[21], r[22]].map(|x| x as usize);
        let Some(ConvexShape::Tetrahedron(t)) = ConvexShape::tetrahedron(index, &nodes) else {
            panic!();
        };
        let (face, b) = find_tri_index(v(&r[1..]), t, true).unwrap();
        assert_eq!(face as f64, r[23]);
        near(b, &r[24..]);
        faces[face] += 1;
    }
    assert!(faces.iter().all(|&n| n > 0), "{faces:?}");

    // The centroid of a face has equal weights, and a point near a vertex of
    // the face the largest weight on that vertex.
    let t = [
        Vec3::ZERO,
        Vec3::new(1., 0., 0.),
        Vec3::new(0., 1., 0.),
        Vec3::new(0., 0., 1.),
    ];
    let p = Vec3::new(0.7, 0.2, -1.);
    let (face, b) = find_tri_index(p, t, false).unwrap();
    assert_eq!(face, 3);
    near(b, &[0.1, 0.7, 0.2]);
    let (_, b) = find_tri_index(p, t, true).unwrap();
    near(b, &[0.7, 0.2, 0.1]);

    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert_eq!(snap_to_triangle_bary([t[0], t[1], nan], p, false), None);
    assert_eq!(snap_to_triangle_bary([t[0], t[1], t[2]], nan, false), None);
    assert_eq!(find_tri_index(nan, t, false), None);
    assert_eq!(ConvexShape::tetrahedron([0, 1, 2, 4], &t), None);
    assert_eq!(
        ConvexShape::tetrahedron([0, 1, 2, 3], &[t[0], t[1], t[2], nan]),
        None
    );
}

#[test]
fn box_and_bin_utilities_match_the_reference() {
    let table = rows(6.);
    assert_eq!(table.len(), 9);
    for r in &table {
        near(get_face_normal(v(&r[1..]), r[4] as u32).unwrap(), &r[5..]);
    }
    for code in [0, 3, 5, 6, 7, 8] {
        assert_eq!(get_face_normal(Vec3::new(1., 1., 1.), code), None);
    }
    let table = rows(7.);
    assert_eq!(table.len(), 22);
    for r in &table {
        near(box_closest_corner(v(&r[1..]), v(&r[4..])), &r[7..]);
    }
    let table = rows(0.);
    assert_eq!(table.len(), 10);
    for r in &table {
        let bins = [r[2] as u32, r[3] as u32, r[4] as u32];
        let c = hash_decode(r[1] as u64, bins).unwrap();
        assert_eq!(c.map(|x| x as f64), r[5..8]);
    }
    for bins in [[0, 1, 1], [1, 0, 1], [1, 1, 0]] {
        assert_eq!(hash_decode(3, bins), None);
    }
}

#[test]
fn empty_and_invalid_shapes_have_no_support() {
    // ConvexBase and ConvexShapeCustom without arguments: a sphere of radius
    // zero at the origin.
    let empty = ConvexBody::default();
    assert_eq!(empty.shape, ConvexShape::Sphere { radius: 0. });
    assert_eq!(
        (empty.position, empty.rotation),
        (Vec3::ZERO, Quat::IDENTITY)
    );
    let n = Vec3::new(0., 0., 1.);
    assert_eq!(support_point(&empty.shape, n, false), None);
    assert_eq!(support_vertex(&empty, n, 0., false), None);
    assert_eq!(shape_center(&empty), None);
    let body = |shape| ConvexBody {
        shape,
        ..Default::default()
    };
    let ball = body(ConvexShape::Sphere { radius: 1. });
    assert_eq!(support_vertex(&ball, n, 0.5, false), Some(n * 1.5));
    assert_eq!(support_vertex(&ball, n, -0.5, false), None);
    assert_eq!(support_vertex(&ball, Vec3::ZERO, 0.5, false), None);
    // The direction of a triangle is not normalized, so that zero would give a vertex.
    let corners = [n * 3., Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)];
    let face = body(ConvexShape::Triangle(corners));
    assert_eq!(support_vertex(&face, n, 0.5, false), Some(n * 3.5));
    assert_eq!(support_vertex(&face, Vec3::ZERO, 0.5, false), None);
    assert_eq!(
        support_point(&ball.shape, Vec3::ZERO, false),
        Some(Vec3::ZERO)
    );
    assert_eq!(support_point(&ConvexShape::Other, n, false), None);
    assert_eq!(
        support_vertex(&body(ConvexShape::Other), n, 0., false),
        None
    );
    let egg = ConvexShape::Ellipsoid {
        semi_axes: Vec3::new(1., 2., 3.),
    };
    assert_eq!(support_point(&egg, Vec3::ZERO, false), None);
}

struct Scene {
    shapes: Vec<GridShape>,
    bodies: Vec<GridBody>,
    grid: GridType,
    expected: Vec<f64>,
}

fn scenes() -> Vec<Scene> {
    let table = rows(8.);
    (0..6)
        .map(|k| {
            let of = |kind: f64| {
                table
                    .iter()
                    .filter(move |r| r[1] == f64::from(k) && r[2] == kind)
            };
            let g = of(2.).next().unwrap();
            Scene {
                shapes: of(0.)
                    .map(|r| GridShape {
                        body: Some(r[4] as usize),
                        family: r[5] as i16,
                        mask: r[6] as i16,
                        aabb_min: v(&r[7..]),
                        aabb_max: v(&r[10..]),
                    })
                    .collect(),
                bodies: of(1.)
                    .map(|_| GridBody {
                        active: true,
                        collide: true,
                    })
                    .collect(),
                grid: GridType::FixedResolution([g[4] as u32, g[5] as u32, g[6] as u32]),
                expected: of(3.).next().unwrap()[3..].to_vec(),
            }
        })
        .collect()
}

#[test]
fn leaf_grids_match_the_reference() {
    let mut entries = 0;
    for s in scenes() {
        for quirks in [false, true] {
            let g = grid_broadphase(&s.shapes, &s.bodies, s.grid, quirks).unwrap();
            let l = leaf_grid(&s.shapes, &g, s.expected[0], quirks).unwrap();
            let mut out = vec![s.expected[0], l.leaves.len() as f64];
            out.extend(l.leaves.iter().chain(&l.intersections).map(|&x| x as f64));
            out.push(l.entries.len() as f64);
            out.extend(l.entries.iter().map(|e| e.0 as f64));
            out.extend(l.entries.iter().map(|e| e.1 as f64));
            assert_eq!(out, s.expected);
            entries += l.entries.len();
        }
    }
    assert_eq!(entries, 2 * (113 + 124 + 185 + 291 + 327 + 425));
}

#[test]
fn leaf_grid_limits_and_flat_boxes() {
    let s = &scenes()[0];
    let g = grid_broadphase(&s.shapes, &s.bodies, s.grid, false).unwrap();
    for density in [0., -1., f64::NAN, f64::INFINITY, 1e12] {
        assert_eq!(leaf_grid(&s.shapes, &g, density, false), None);
    }
    assert_eq!(leaf_grid(&s.shapes[1..], &g, 2., false), None);
    let mut other = g.clone();
    other.entries.last_mut().unwrap().0 = 4;
    assert_eq!(leaf_grid(&s.shapes, &other, 2., false), None);
    other.bins_per_axis = [0; 3];
    assert_eq!(leaf_grid(&s.shapes, &other, 2., false), None);

    // One flat box in one bin of unit size: 256^3 leaves are accepted and
    // 257^3 are not.
    let flat = [GridShape {
        aabb_min: Vec3::new(0.25, 0.25, 0.5),
        aabb_max: Vec3::new(0.25, 0.25, 0.5),
        ..s.shapes[0]
    }];
    let unit = chrono_rs::collision::broadphase::GridOutcome {
        bins_per_axis: [1; 3],
        bin_size: Vec3::new(1., 1., 1.),
        origin: Vec3::ZERO,
        top: Vec3::new(1., 1., 1.),
        pairs: Vec::new(),
        entries: vec![(0, 0)],
    };
    let most = leaf_grid(&flat, &unit, 256.5f64.powi(3), false).unwrap();
    assert_eq!(most.leaves, [MAX_GRID_BINS]);
    assert_eq!(leaf_grid(&flat, &unit, 257.5f64.powi(3), false), None);
    // With two leaves per axis the box lies on a boundary in Z: C++ files it
    // nowhere, the default in the leaf above.
    let l = leaf_grid(&flat, &unit, 2.5f64.powi(3), false).unwrap();
    assert_eq!((l.leaves[0], l.entries), (8, vec![(4, 0)]));
    let l = leaf_grid(&flat, &unit, 2.5f64.powi(3), true).unwrap();
    assert_eq!((l.intersections[0], l.entries.len()), (0, 0));

    // A box that ends on the lower corner of the bin: the C++ text clamps
    // both limits to the leaves (ChCollisionUtilsBroadphase.cpp:273), so the
    // first leaf holds it.
    let below = [GridShape {
        aabb_min: Vec3::new(-0.25, -0.25, -0.25),
        aabb_max: Vec3::ZERO,
        ..s.shapes[0]
    }];
    for quirks in [false, true] {
        let l = leaf_grid(&below, &unit, 2.5f64.powi(3), quirks).unwrap();
        assert_eq!((l.intersections[0], l.entries), (1, vec![(0, 0)]));
    }
}
