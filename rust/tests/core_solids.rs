//! ChBox, ChSphere, ChCylinder, ChCapsule, ChAABB, ChIntAABB and ChOverlapTestAABB.
use chrono_rs::{
    geometry::{Aabb, Capsule, Cuboid, Cylinder, IntAabb, Sphere},
    math::{Frame, Quat, Vec3},
};

// Closed-form properties and box operations: 1e-12 relative to max(1, |value|).
// The transformed box multiplies rotation entries by coordinates up to 5.
const TOL: f64 = 1e-12;

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("core-solids.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn near(a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() <= TOL * y.abs().max(1.), "{a:?} vs {b:?}");
    }
}

fn v(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

#[test]
fn solid_properties_match_chrono() {
    let mut count = 0;
    for kind in 0..4 {
        for r in rows(kind as f64) {
            let (volume, g, b, radius) = match kind {
                0 => {
                    let s = Cuboid::new(Vec3::new(r[2], r[3], r[4])).unwrap();
                    (s.volume(), s.gyration(), s.bounds(), s.bounding_radius())
                }
                1 => {
                    let s = Sphere::new(r[2]).unwrap();
                    (s.volume(), s.gyration(), s.bounds(), s.bounding_radius())
                }
                2 => {
                    let s = Cylinder::new(r[2], r[3]).unwrap();
                    (
                        s.volume(),
                        s.gyration(),
                        s.bounds(Frame::IDENTITY),
                        s.bounding_radius(),
                    )
                }
                _ => {
                    let s = Capsule::new(r[2], r[3]).unwrap();
                    (
                        s.volume(),
                        s.gyration(),
                        s.bounds(Frame::IDENTITY),
                        s.bounding_radius(),
                    )
                }
            };
            near(&[volume], &r[5..6]);
            near(&v(g), &r[6..9]);
            // The C++ gyration matrices are diagonal.
            assert_eq!(r[9], 0.);
            near(&[v(b.min), v(b.max)].concat(), &r[10..16]);
            near(&[radius], &r[16..17]);
            count += 1;
        }
    }
    assert_eq!(count, 12);
}

#[test]
fn box_evaluate_matches_chrono_with_quirks() {
    let lengths = [
        Vec3::new(1., 2., 3.),
        Vec3::new(0.25, 4., 0.5),
        Vec3::new(2., 2., 2.),
    ];
    let rows = rows(4.);
    assert_eq!(rows.len(), 12);
    for r in rows {
        let cuboid = Cuboid::new(lengths[r[1] as usize]).unwrap();
        let uvw = Vec3::new(r[2], r[3], r[4]);
        near(&v(cuboid.evaluate(uvw, true).unwrap()), &r[5..8]);
        // The documented map covers the whole box: twice the C++ offset.
        near(&v(cuboid.evaluate(uvw, false).unwrap() * 0.5), &r[5..8]);
    }
    let unit = Cuboid::new(Vec3::new(1., 2., 3.)).unwrap();
    assert_eq!(
        unit.evaluate(Vec3::new(1., 1., 1.), false),
        Some(Vec3::new(0.5, 1., 1.5))
    );
    assert_eq!(unit.evaluate(Vec3::new(f64::NAN, 0., 0.), false), None);
}

fn aabb(r: &[f64]) -> Aabb {
    Aabb {
        min: Vec3::new(r[0], r[1], r[2]),
        max: Vec3::new(r[3], r[4], r[5]),
    }
}

fn check(b: Aabb, r: &[f64]) {
    near(&[v(b.min), v(b.max)].concat(), &r[2..8]);
    assert_eq!(f64::from(b.is_inverted_all_axes()), r[8]);
}

fn int_check(b: IntAabb, r: &[f64]) {
    let values: Vec<f64> = b.min.iter().chain(&b.max).map(|&x| f64::from(x)).collect();
    assert_eq!(values, r[2..8]);
    assert_eq!(f64::from(b.is_inverted()), r[8]);
}

#[test]
fn aabb_operations_match_chrono() {
    let rows = rows(5.);
    assert_eq!(rows.len(), 15);
    let a = aabb(&[0., 1., 2., 3., 4., 5.]);
    let b = aabb(&[-1., 2., 0., 1., 6., 1.]);
    let frame = Frame::new(Vec3::new(1., -2., 0.5), Quat::new(0.8, 0.2, -0.4, 0.4));
    let partial = aabb(&[0., 0., 0., 1., -1., 1.]);
    let ia = IntAabb {
        min: [1, -2, 3],
        max: [4, 5, 6],
    };
    check(Aabb::default(), &rows[0]);
    near(&[v(a.center()), v(a.size())].concat(), &rows[1][2..8]);
    assert_eq!(f64::from(a.is_inverted_all_axes()), rows[1][8]);
    check(a.union(b), &rows[2]);
    let mut p = a;
    p.include(Vec3::new(7., -1., 3.));
    check(p, &rows[3]);
    check(a.inflate(Vec3::new(0.5, 1., 0.25)), &rows[4]);
    check(a.transform(frame), &rows[5]);
    // A partly inverted box is not inverted in C++ and transforms interval by
    // interval. The shared method treats any inverted axis as an empty box.
    check(partial, &rows[6]);
    assert!(partial.is_inverted());
    check(partial.transform_as_compiled(frame), &rows[7]);
    assert_eq!(partial.transform(frame), Aabb::default());
    check(Aabb::default().transform_as_compiled(frame), &rows[8]);
    check(Aabb::default().transform(frame), &rows[8]);
    check(a.transform_as_compiled(frame), &rows[5]);
    check(ia.scaled(0.25).unwrap(), &rows[9]);
    int_check(IntAabb::default(), &rows[10]);
    let mut ib = ia;
    ib.include([7, -3, 4]);
    int_check(ib, &rows[11]);
    int_check(
        ia.union(IntAabb {
            min: [-1, 0, 5],
            max: [2, 9, 7],
        }),
        &rows[12],
    );
    let size = ia.size().unwrap().map(f64::from);
    assert_eq!(size, rows[13][2..5]);
    assert_eq!(
        f64::from(
            IntAabb {
                min: [0; 3],
                max: [1, -1, 1]
            }
            .is_inverted()
        ),
        rows[13][8]
    );
    let geometry = Cuboid::new(Vec3::new(1., 2., 3.)).unwrap().bounds();
    check(a.inflate_by(geometry, true), &rows[14]);
    assert_eq!(a.inflate_by(geometry, false), a.union(geometry));
}

#[test]
fn overlap_tests_match_chrono() {
    let a = aabb(&[0., 1., 2., 3., 4., 5.]);
    let rows = rows(6.);
    // The last box is inverted on X only and overlaps, as in C++.
    assert_eq!(rows.len(), 11);
    for r in rows {
        let result = if r[1] == 0. {
            a.contains(Vec3::new(r[2], r[3], r[4]))
        } else {
            let other = aabb(&r[2..8]);
            // An empty box overlaps nothing by default.
            assert_eq!(
                a.overlaps(other),
                r[8] == 1. && !other.is_inverted(),
                "{r:?}"
            );
            a.overlaps_as_compiled(other)
        };
        assert_eq!(f64::from(result), r[8], "{r:?}");
    }
}

#[test]
fn empty_boxes_overlap_nothing_by_default() {
    // Inverted on all three axes, yet every C++ comparison passes.
    let inverted = aabb(&[1., 1., 1., 0., 0., 0.]);
    let large = aabb(&[-5., -5., -5., 5., 5., 5.]);
    assert!(inverted.is_inverted_all_axes());
    assert!(inverted.overlaps_as_compiled(large));
    assert!(large.overlaps_as_compiled(inverted));
    assert!(!inverted.overlaps(large));
    assert!(!large.overlaps(inverted));
    // Inverted on one axis: empty, so no overlap by default either.
    let partial = aabb(&[0., 0., 0., 1., -1., 1.]);
    assert!(large.overlaps_as_compiled(partial));
    assert!(!large.overlaps(partial));
}

#[test]
fn rejects_invalid_input() {
    assert_eq!(Cuboid::new(Vec3::new(0., 1., 1.)), None);
    assert_eq!(Sphere::new(-1.), None);
    assert_eq!(Cylinder::new(1., f64::NAN), None);
    assert_eq!(Capsule::new(0., 1.), None);
    assert_eq!(Capsule::new(0.5, 2.).unwrap().length(), 3.);
    assert_eq!(IntAabb::default().size(), None);
    assert_eq!(IntAabb::default().scaled(f64::INFINITY), None);
    assert!(!Aabb::default().overlaps(Aabb::default()));
}

#[test]
fn inversion_on_one_axis_is_not_compiled_inversion() {
    // ChVector3 operator> needs all three axes; each single axis is checked.
    for axis in 0..3 {
        let mut max = [1.; 3];
        max[axis] = -1.;
        let b = aabb(&[0., 0., 0., max[0], max[1], max[2]]);
        assert!(b.is_inverted() && !b.is_inverted_all_axes(), "{axis}");
        let mut imax = [1; 3];
        imax[axis] = -1;
        let ib = IntAabb {
            min: [0; 3],
            max: imax,
        };
        assert!(!ib.is_inverted(), "{axis}");
    }
    assert!(aabb(&[1., 1., 1., 0., 0., 0.]).is_inverted_all_axes());
}

#[test]
fn capsule_mass_properties_have_a_continuous_sphere_limit() {
    for (h, transverse, axial) in [(0., 0.4, 0.4), (1e-14, 0.4, 0.4), (2., 1.21, 0.46)] {
        let s = Capsule::new(1., h).unwrap();
        near(&v(s.gyration()), &[transverse, transverse, axial]);
    }
}
