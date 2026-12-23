//! Replay VehicleObjTag and the ChPart inertia composition against the C++ table.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    vehicle_core::{
        extract_part_tag, extract_vehicle_tag, generate_tag, transform_inertia_matrix, InertiaSum,
        PartInertia,
    },
};

/// Tags are integers and must match exactly. Rotated tensors use at most a
/// few dozen rounded operations per entry; entries are compared within
/// 1e-14 times the largest entry of the same matrix (at least 1). The
/// largest measured error is 3.6e-16, a few rounding steps.
const RELATIVE: f64 = 1e-14;

fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-part.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn q(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

fn frame(r: &[f64]) -> Frame {
    Frame::new(v(r), q(&r[3..]))
}

fn m(r: &[f64]) -> Matrix33 {
    chrono_rs::mbd_matrix::Matrix([[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]])
}

fn close_matrix(actual: Matrix33, expected: &[f64], what: &str) -> f64 {
    let scale = expected.iter().fold(1f64, |a, x| a.max(x.abs()));
    let mut worst = 0f64;
    for (a, e) in actual.0.as_flattened().iter().zip(expected) {
        let err = (a - e).abs();
        assert!(err <= RELATIVE * scale, "{what}: {a} vs {e}");
        worst = worst.max(err / scale);
    }
    worst
}

#[test]
fn tags_match_cpp() {
    let mut count = 0;
    for r in rows().iter().filter(|r| r[0] < 2.) {
        if r[0] == 0. {
            let tag = generate_tag(r[1] as u16, r[2] as u16);
            assert_eq!(f64::from(tag), r[3]);
            assert_eq!(f64::from(extract_vehicle_tag(tag)), r[4]);
            assert_eq!(f64::from(extract_part_tag(tag)), r[5]);
        } else {
            let tag = r[1] as i32;
            assert_eq!(f64::from(extract_vehicle_tag(tag)), r[2]);
            assert_eq!(f64::from(extract_part_tag(tag)), r[3]);
        }
        count += 1;
    }
    assert_eq!(count, 7 * 18 + 11);
}

#[test]
fn transform_inertia_matches_cpp() {
    let mut count = 0;
    let mut worst = 0f64;
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let rot = |s: &[f64]| Matrix33::from_quaternion(q(s)).unwrap();
        let j =
            transform_inertia_matrix(v(&r[1..]), v(&r[4..]), rot(&r[7..]), rot(&r[11..])).unwrap();
        worst = worst.max(close_matrix(j, &r[15..24], "transform"));
        count += 1;
    }
    assert_eq!(count, 3 * 6 * 6);
    eprintln!("largest relative error {worst:e}");
}

#[test]
fn composition_matches_cpp() {
    let mut count = 0;
    let mut sum = InertiaSum::default();
    for r in rows().iter().filter(|r| r[0] == 3.) {
        if r[2] == 0. {
            sum = InertiaSum::default();
        }
        let part = PartInertia {
            mass: r[3],
            com: frame(&r[4..]),
            inertia: m(&r[11..]),
            transform: frame(&r[20..]),
        };
        sum.add(&part).unwrap();
        assert_eq!(sum.mass, r[27]);
        let com = &r[28..31];
        let scale = com.iter().fold(1f64, |a, x| a.max(x.abs()));
        for (a, e) in [sum.weighted_com.x, sum.weighted_com.y, sum.weighted_com.z]
            .iter()
            .zip(com)
        {
            assert!((a - e).abs() <= RELATIVE * scale, "com {a} vs {e}");
        }
        close_matrix(sum.inertia, &r[31..40], "inertia");
        count += 1;
    }
    assert_eq!(count, 6);
}

#[test]
fn defaults_match_cpp() {
    let r = rows().into_iter().find(|r| r[0] == 4.).unwrap();
    // IsInitialized, OutputEnabled, mass, body tag -1 and vehicle tag 0.
    assert_eq!(&r[1..6], &[0., 0., 0., -1., 0.]);
    let zero = PartInertia::ZERO;
    assert_eq!(zero.mass, r[3]);
    assert_eq!(zero.inertia.0.as_flattened(), &r[6..15]);
    let f = |f: Frame| {
        [
            f.position.x,
            f.position.y,
            f.position.z,
            f.rotation.w,
            f.rotation.x,
            f.rotation.y,
            f.rotation.z,
        ]
    };
    assert_eq!(f(zero.com), r[15..22]);
    assert_eq!(f(zero.transform), r[22..29]);
    // The default body tag -1 decodes as vehicle 0xFFFF, part 0xFFFF.
    assert_eq!(
        (
            extract_vehicle_tag(r[4] as i32),
            extract_part_tag(r[4] as i32)
        ),
        (0xFFFF, 0xFFFF)
    );
}

#[test]
fn rejections_keep_state() {
    let i = Matrix33::scale(1.);
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(transform_inertia_matrix(nan, Vec3::ZERO, i, i).is_none());
    assert!(transform_inertia_matrix(Vec3::X, nan, i, i).is_none());
    assert!(
        transform_inertia_matrix(Vec3::X, Vec3::ZERO, Matrix33::scale(f64::INFINITY), i).is_none()
    );
    let mut sum = InertiaSum::default();
    let part = PartInertia {
        mass: 1.,
        ..PartInertia::ZERO
    };
    sum.add(&part).unwrap();
    let before = sum;
    for bad in [
        PartInertia {
            mass: f64::NAN,
            ..part
        },
        PartInertia {
            inertia: Matrix33::scale(f64::NAN),
            ..part
        },
        PartInertia {
            transform: Frame {
                position: nan,
                rotation: Quat::IDENTITY,
            },
            ..part
        },
    ] {
        assert!(sum.add(&bad).is_none());
        assert_eq!(sum, before);
    }
    let mut big = InertiaSum::default();
    big.add(&PartInertia {
        mass: f64::MAX,
        ..part
    })
    .unwrap();
    assert!(big
        .add(&PartInertia {
            mass: f64::MAX,
            ..part
        })
        .is_none());
    assert_eq!(big.mass, f64::MAX);
}
