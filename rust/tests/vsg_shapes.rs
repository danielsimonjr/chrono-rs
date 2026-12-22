//! Vertex buffers of ShapeBuilder and createEllipticalMesh, from src/tests/rust/vsg-shapes.sh.
use chrono_rs::{
    math::Vec3,
    render::shapes::{self, Barrel, Geometry},
};

fn barrel(horizontal: f64, vertical: f64, low: f64, high: f64, offset: f64) -> Geometry {
    shapes::barrel(Barrel {
        low,
        high,
        vertical,
        horizontal,
        offset,
    })
    .unwrap()
}

#[test]
fn buffers_match_the_shape_builder() {
    let shapes = [
        shapes::unit_box(),
        shapes::unit_die(),
        shapes::unit_sphere(24),
        shapes::unit_cylinder(24),
        shapes::unit_cone(24),
        shapes::capsule(1., 2., 24),
        shapes::rounded_box(Vec3::new(2., 1., 0.5), 0.125, 24),
        shapes::rounded_box(Vec3::new(1., 1.5, 1.), f64::from(0.8f32), 8),
        shapes::rounded_cylinder(0.75, 2., 0.25, 24),
        shapes::rounded_cylinder(0.5, 3., 1., 12),
        barrel(1., 2., -1., 1.5, 0.5),
        barrel(1., 2., -3., 1., 0.),
        barrel(0.5, 1., -0.25, 2., 0.25),
        barrel(1., 1., -1., 1., 0.),
    ];
    let (mut vertices, mut indices, mut largest) = ([0; 14], [0; 14], 0f32);
    for line in include_str!("vsg-shapes.csv").lines() {
        let row: Vec<f32> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let id = row[0] as usize;
        let shape = &shapes[id];
        if row[1] == 0. {
            let k = vertices[id];
            vertices[id] += 1;
            let actual = shape.positions[k]
                .into_iter()
                .chain(shape.normals[k])
                .chain(shape.uv[k]);
            for (channel, (a, b)) in actual.zip(&row[2..]).enumerate() {
                largest = largest.max((a - b).abs());
                assert!(
                    (a - b).abs() <= 1e-6,
                    "shape {id} vertex {k} channel {channel}: {a} {b}"
                );
            }
        } else {
            let k = indices[id];
            indices[id] += 3;
            let expected: Vec<u32> = row[2..].iter().map(|&v| v as u32).collect();
            assert_eq!(shape.indices[k..k + 3], expected, "shape {id} index {k}");
        }
    }
    for (id, shape) in shapes.iter().enumerate() {
        assert!(shape.valid(), "shape {id}");
        assert_eq!(shape.positions.len(), vertices[id], "shape {id}");
        assert_eq!(shape.indices.len(), indices[id], "shape {id}");
    }
    println!("largest difference {largest:e}");
}

/// A point on the surface of a capsule has the distance `radius` from the axis segment.
#[test]
fn capsule_ends_are_hemispheres() {
    for (radius, length) in [(1., 4.), (0.25, 3.), (2., 0.5), (1., 0.)] {
        let g = shapes::capsule(radius, length, 24);
        assert!(g.valid());
        for (p, n) in g.positions.iter().zip(&g.normals) {
            let p = Vec3::new(p[0].into(), p[1].into(), p[2].into());
            let n = Vec3::new(n[0].into(), n[1].into(), n[2].into());
            let center = Vec3::Z * p.z.clamp(-length / 2., length / 2.);
            assert!(((p - center).norm() - radius).abs() < 1e-6 * (1. + length));
            assert!((p - center - n * radius).norm() < 1e-6 * (1. + length));
        }
    }
}

#[test]
fn degenerate_rounded_shapes_stay_finite() {
    for (radius, height, rim) in [(1., 2., 0.), (2., 1., 0.5), (0.5, 1., 0.5)] {
        assert!(shapes::rounded_cylinder(radius, height, rim, 24).valid());
    }
    assert!(shapes::rounded_box(Vec3::new(1., 2., 3.), 0., 24).valid());
    assert!(shapes::barrel(Barrel {
        low: 1.,
        high: 0.,
        vertical: 1.,
        horizontal: 1.,
        offset: 0.
    })
    .is_none());
}

#[test]
fn surfaces_and_lines() {
    let plane = |u: f64, v: f64| Some((Vec3::new(u, 2. * v, 0.), Vec3::Z));
    let g = shapes::surface_patch([1, 2], plane).unwrap();
    assert_eq!((g.positions.len(), g.indices.len()), (45, 192));
    let area: f64 = g
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| g.positions[i as usize].map(f64::from));
            0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        })
        .sum();
    assert!((area - 2.).abs() < 1e-6);
    assert!(shapes::surface_patch([0, 2], plane).is_none());
    assert!(shapes::surface_patch([1, 1], |_, _| None).is_none());

    let spring = shapes::unit_spring(65, 5.);
    assert_eq!(spring.len(), 64);
    for (i, [a, b]) in spring.iter().enumerate() {
        assert!((a.x.hypot(a.z) - 1.).abs() < 1e-12);
        assert!((a.y - (i as f64 / 65. - 0.5)).abs() < 1e-12);
        assert!((b.y - a.y - 1. / 65.).abs() < 1e-12);
    }
    let grid = shapes::grid([0.5, 0.25], [20, 10]).unwrap();
    assert_eq!(grid.len(), 21 + 11);
    assert_eq!(
        grid[0],
        [Vec3::new(-5., 1.25, 0.), Vec3::new(-5., -1.25, 0.)]
    );
    assert_eq!(
        grid[31],
        [Vec3::new(5., 1.25, 0.), Vec3::new(-5., 1.25, 0.)]
    );
    // Integer halves in the C++ drop one division of an odd count.
    assert_eq!(shapes::grid([1., 1.], [3, 3]).unwrap().len(), 6);
    assert_eq!(shapes::edges(&shapes::unit_box().indices).len(), 6 * 5);
}
