//! Translational geometry query, independent of the discrete contact solver.
use chrono_rs::{
    geometry::{triangle_sweep, CollisionMesh, InvalidSweep},
    math::{Frame, Vec3},
    surface::TriangleMesh,
};

const ZERO: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

#[test]
fn static_chrono_distances_bracket_the_same_first_hits() {
    let mut counts = [0usize; 2];
    for (i, line) in include_str!("triangle-sweep.csv").lines().enumerate() {
        let values: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(values.len(), 27);
        let p = |j: usize| Vec3::new(values[j], values[j + 1], values[j + 2]);
        let a = [p(0), p(3), p(6)];
        let b = [p(9), p(12), p(15)];
        let v = [p(18), p(21)];
        let r = [values[24], values[25]];
        let t = triangle_sweep(a, b, v, r).unwrap();
        counts[usize::from(t.is_some())] += 1;
        for time in [t, triangle_sweep(b, a, [v[1], v[0]], [r[1], r[0]]).unwrap()] {
            assert!(
                (time.unwrap_or(-1.) - values[26]).abs() < 1e-11,
                "row {i}: {time:?} vs {}",
                values[26]
            );
        }
    }
    assert_eq!(counts, [40, 88]);
}

#[test]
fn high_speed_pass_is_invisible_at_both_step_boundaries() {
    let a = [-X - Y, X - Y, Y];
    let b = [Z, Z + X * 0.125, Z + Y * 0.125];
    let mesh = |face: [Vec3; 3]| {
        CollisionMesh::new(TriangleMesh::new(face.to_vec(), vec![[0, 1, 2]]).unwrap()).unwrap()
    };
    let (base, tip) = (mesh(a), mesh(b));
    let hits = |t: f64| {
        base.mesh_contacts(
            Frame::IDENTITY,
            &tip,
            Frame {
                position: -2. * t * Z,
                ..Frame::IDENTITY
            },
            1. / 32.,
            1. / 32.,
        )
        .unwrap()
    };
    assert!(hits(0.).is_empty() && hits(1.).is_empty());
    assert!(!hits(0.48).is_empty());
    let time = triangle_sweep(a, b, [ZERO, -2. * Z], [1. / 32.; 2])
        .unwrap()
        .unwrap();
    assert_eq!(time, 15. / 32.);
}

#[test]
fn skew_edges_grazing_and_overlaps() {
    let a = [-X, X, Y - Z];
    let b = [-Y + Z, Y + Z, X + 2. * Z];
    for scale in [1e-125, 1., 1e125] {
        let t = triangle_sweep(
            a.map(|p| p * scale),
            b.map(|p| p * scale),
            [scale * Z, -scale * Z],
            [0., scale / 4.],
        )
        .unwrap()
        .unwrap();
        assert!((t - 0.375).abs() < 1e-13);
    }
    let a = [ZERO, -X, -Y];
    let b = [X, X + Y, X + Z];
    assert_eq!(
        triangle_sweep(a, b, [ZERO, -0.75 * X], [0., 0.25]),
        Ok(Some(1.))
    );
    assert_eq!(triangle_sweep(a, b, [Y, Y], [0., 0.25]), Ok(None));
    let grazing = [X + Y * 0.25, 2. * X + Y * 0.25, X + Y];
    assert_eq!(
        triangle_sweep(a, grazing, [ZERO, -2. * X], [0.25, 0.]),
        Ok(Some(0.5))
    );
    let piercing = [Z, -Z, X + Z];
    assert_eq!(
        triangle_sweep([-X - Y, X - Y, Y], piercing, [ZERO, Z], [1e-4, 0.]),
        Ok(Some(0.))
    );
    assert_eq!(triangle_sweep(a, a, [ZERO, Z], [0.25, 0.]), Ok(Some(0.)));
}

#[test]
fn malformed_sweeps_are_not_misses() {
    let face = [ZERO, X, Y];
    for radii in [[0., 0.], [-1., 2.], [f64::NAN, 1.], [f64::MAX; 2]] {
        assert_eq!(
            triangle_sweep(face, face, [ZERO; 2], radii),
            Err(InvalidSweep)
        );
    }
    assert_eq!(
        triangle_sweep(face, [ZERO, X, -X], [ZERO; 2], [1.; 2]),
        Err(InvalidSweep)
    );
    assert_eq!(
        triangle_sweep(face, face, [ZERO, X * f64::INFINITY], [1.; 2]),
        Err(InvalidSweep)
    );
}

#[test]
fn endpoint_tangency_with_a_non_binary_extent() {
    let face = [ZERO, 5. * X, 5. * Y];
    let p = X + Y + Z;
    let tip = [p, p + X + Z, p + Y + Z];
    assert_eq!(
        triangle_sweep(face, tip, [ZERO, -0.75 * Z], [0.25, 0.]),
        Ok(Some(1.))
    );
    assert_eq!(
        triangle_sweep(face, tip, [ZERO, -(0.75 - 1e-12) * Z], [0.25, 0.]),
        Ok(None)
    );
}

#[test]
fn oblique_touch_and_neighboring_representable_radii() {
    let a = [ZERO, -X, -Y];
    // The nearest vertex pair is (0,0) and (5,12) at the interior
    // minimum, then (0,0) and (3,4) at the end in the second example.
    for (p, v, radius, t) in [
        (
            Vec3::new(2., 13.25, 0.),
            Vec3::new(6., -2.5, 0.),
            13_f64,
            0.5,
        ),
        (Vec3::new(5., 7., 0.), Vec3::new(-2., -3., 0.), 5_f64, 1.),
    ] {
        let b = [p, p + X, p + Y];
        for (first, second, travel) in [(a, b, [ZERO, v]), (b, a, [v, ZERO])] {
            let query = |r| triangle_sweep(first, second, travel, [r, 0.]).unwrap();
            assert_eq!(query(radius.next_down()), None);
            assert_eq!(query(radius), Some(t));
            assert!(query(radius.next_up()).unwrap() < t);
        }
    }
}
