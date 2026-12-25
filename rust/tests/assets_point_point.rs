//! ChVisualShapeSegment, ChVisualShapeSpring and ChVisualShapeRotSpring against
//! src/tests/rust/assets-point-point.sh: end points and line segments after each update.
use chrono_rs::{
    assets::point_point::{PointPointKind, PointPointShape, RotSpringShape, MAX_RESOLUTION},
    math::{Frame, Quat, Vec3},
};

// The helix rotates and moves each point through Quat and Frame, whose operation order
// differs from ChQuaternion::Rotate and ChCoordsys in the last bits.
const TOLERANCE: f64 = 1e-12;

fn rows() -> Vec<Vec<f64>> {
    let row = |l: &str| l.split(',').map(|v| v.parse().unwrap()).collect();
    include_str!("assets-point-point.csv")
        .lines()
        .map(row)
        .collect()
}

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn compare(segments: &[[Vec3; 2]], row: &[f64], largest: &mut f64) {
    assert_eq!(segments.len(), row[0] as usize);
    for (i, [a, b]) in segments.iter().enumerate() {
        let e = &row[1 + 6 * i..];
        for (x, y) in [*a, *b].iter().zip([xyz(e), xyz(&e[3..])]) {
            let d = (*x - y).norm();
            *largest = largest.max(d);
            assert!(d < TOLERANCE, "segment {i}: {x:?} vs {y:?}");
        }
    }
}

#[test]
fn point_point_shapes_match_chrono() {
    let mut shape = PointPointShape::segment();
    let mut current = (-1., 0., 0., 0.);
    let mut rot: Option<RotSpringShape> = None;
    let (mut count, mut largest) = (0, 0f64);
    for r in rows() {
        let (kind, radius, resolution, turns, disabled) = (r[1], r[2], r[3], r[4], r[5]);
        if kind == 2. {
            let make = || RotSpringShape::new(radius, resolution as usize).unwrap();
            let s = rot.get_or_insert_with(make);
            if s.radius() != radius || s.resolution() != resolution as usize {
                *s = make();
            }
            s.update(r[6]).unwrap();
            compare(s.segments(), &r[25..], &mut largest);
            assert_eq!(s.line_geometry().is_some(), resolution > 0.);
            count += 1;
            continue;
        }
        if current != (kind, radius, resolution, disabled) {
            current = (kind, radius, resolution, disabled);
            shape = if kind == 0. {
                PointPointShape::segment()
            } else {
                let mut s = PointPointShape::spring(radius, resolution as usize, turns).unwrap();
                s.set_geometry_updates_disabled(disabled == 1.).unwrap();
                s
            };
            assert!(shape.line.properties.is_mutable());
        }
        let frame = Frame::new(xyz(&r[12..]), Quat::new(r[15], r[16], r[17], r[18]));
        shape.update(xyz(&r[6..]), xyz(&r[9..]), frame).unwrap();
        assert_eq!(shape.point1_abs(), xyz(&r[19..]));
        assert_eq!(shape.point2_abs(), xyz(&r[22..]));
        compare(shape.segments(), &r[25..], &mut largest);
        count += 1;
    }
    println!("assets-point-point: {count} updates, largest error {largest:e} m");
    assert_eq!(count, 61);
}

#[test]
fn getters_defaults_and_rejections() {
    let mut spring = PointPointShape::spring(0.05, 65, 5.).unwrap();
    assert_eq!(spring.radius(), Some(0.05));
    assert_eq!(spring.resolution(), Some(65));
    assert_eq!(spring.turns(), Some(5.));
    assert!(matches!(
        spring.kind(),
        PointPointKind::Spring {
            updates_disabled: false,
            ..
        }
    ));
    // Before the first update the C++ base holds a zero-length segment.
    assert_eq!(spring.segments(), [[Vec3::ZERO; 2]]);
    let segment = PointPointShape::segment();
    assert_eq!(segment.kind(), PointPointKind::Segment);
    assert_eq!(segment.radius(), None);
    assert_eq!(segment.resolution(), None);
    assert_eq!(segment.turns(), None);
    assert!(PointPointShape::segment()
        .set_geometry_updates_disabled(true)
        .is_none());
    assert!(PointPointShape::spring(f64::NAN, 65, 5.).is_none());
    assert!(PointPointShape::spring(0.1, MAX_RESOLUTION + 1, 5.).is_none());
    assert!(PointPointShape::spring(0.1, MAX_RESOLUTION, 5.).is_some());
    assert!(RotSpringShape::new(0.1, MAX_RESOLUTION + 1).is_none());
    assert!(RotSpringShape::new(f64::INFINITY, 4).is_none());
    // A rejected update leaves the points and the line as they were.
    spring
        .update(Vec3::ZERO, Vec3::new(1., 0., 0.), Frame::IDENTITY)
        .unwrap();
    let before = spring.segments().to_vec();
    assert!(spring
        .update(Vec3::splat(f64::NAN), Vec3::ZERO, Frame::IDENTITY)
        .is_none());
    assert_eq!(spring.segments(), before);
    assert_eq!(spring.point2_abs(), Vec3::new(1., 0., 0.));
    // With updates disabled the points move and the line stays.
    spring.set_geometry_updates_disabled(true).unwrap();
    spring
        .update(
            Vec3::new(1., 1., 1.),
            Vec3::new(4., 1., 1.),
            Frame::IDENTITY,
        )
        .unwrap();
    assert_eq!(spring.segments(), before);
    assert_eq!(spring.point1_abs(), Vec3::new(1., 1., 1.));
    assert!(spring.line_geometry().is_some());
    let mut rot = RotSpringShape::new(0.5, 8).unwrap();
    rot.update(1.).unwrap();
    let before = rot.segments().to_vec();
    assert!(rot.update(f64::NAN).is_none());
    assert_eq!(rot.segments(), before);
}

#[test]
fn overflowing_lines_leave_the_shape_unchanged() {
    let mut s = PointPointShape::segment();
    s.update(Vec3::X, Vec3::Y, Frame::IDENTITY).unwrap();
    let kept = s.segments().to_vec();
    let far = Frame::new(Vec3::X * -1.7e308, Quat::IDENTITY);
    assert!(s.update(Vec3::X * 1.7e308, Vec3::Y, far).is_none());
    assert_eq!((s.segments(), s.point1_abs()), (&kept[..], Vec3::X));
    assert!(PointPointShape::spring(0.1, 8, f64::NAN).is_none());
    let mut r = RotSpringShape::new(1e308, 8).unwrap();
    // Only ChVisualShapePointPoint sets the shape mutable.
    assert!(!r.line.properties.is_mutable());
    r.update(1.).unwrap();
    let kept = r.segments().to_vec();
    assert!(r.update(1e300).is_none());
    assert_eq!(r.segments(), kept);
}
