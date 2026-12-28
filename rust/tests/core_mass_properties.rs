//! Replay ChInertiaUtils, CompositeInertia::InertiaShiftMatrix and the
//! ChMassProperties constructors. The matrix products follow a different
//! summation order than Eigen's unrolled kernels, so values agree to a few
//! ulps: tolerance 1e-12 relative to the largest entry of each row, with
//! an absolute floor of 1e-15.
use chrono_rs::composite::{
    from_components, inertia_from_cluster, inertia_shift_matrix, rotate_inertia, symmetric_tensor,
    translate_inertia, Component, MassProperties, Tensor,
};
use chrono_rs::math::{Frame, Quat, Vec3};

const RELATIVE: f64 = 1e-12;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-mass-properties.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn tensor(v: &[f64]) -> Tensor {
    [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]]
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn compare(label: &str, actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len(), "{label}");
    let scale = expected.iter().fold(0f64, |m, x| m.max(x.abs()));
    let tolerance = (RELATIVE * scale).max(1e-15);
    for (k, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!((a - e).abs() <= tolerance, "{label} field {k}: {a} vs {e}");
    }
}

fn flat(t: &Tensor) -> Vec<f64> {
    t.iter().flatten().copied().collect()
}

#[test]
fn inertia_utilities_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 80);
    let mut counts = [0; 7];
    for (n, row) in rows.iter().enumerate() {
        let label = format!("row {n}");
        let tag = row[0] as usize;
        counts[tag] += 1;
        match tag {
            0 => {
                let out = rotate_inertia(&tensor(&row[1..10]), &tensor(&row[10..19])).unwrap();
                compare(&label, &flat(&out), &row[19..28]);
            }
            1 => {
                let out = translate_inertia(&tensor(&row[1..10]), vec3(&row[10..13]), row[13]);
                compare(&label, &flat(&out.unwrap()), &row[14..23]);
            }
            2 => compare(
                &label,
                &flat(&inertia_shift_matrix(vec3(&row[1..4]))),
                &row[4..13],
            ),
            3 => {
                let count = row[1] as usize;
                assert_eq!(row.len(), 2 + 22 * count + 13);
                let body = |i: usize| &row[2 + 22 * i..2 + 22 * (i + 1)];
                let positions: Vec<_> = (0..count).map(|i| vec3(body(i))).collect();
                let rotations: Vec<_> = (0..count).map(|i| tensor(&body(i)[3..12])).collect();
                let local: Vec<_> = (0..count).map(|i| tensor(&body(i)[12..21])).collect();
                let masses: Vec<_> = (0..count).map(|i| body(i)[21]).collect();
                let p = inertia_from_cluster(&positions, &rotations, &local, &masses).unwrap();
                let at = 2 + 22 * count;
                compare(&label, &[p.mass], &row[at..at + 1]);
                compare(&label, &[p.com.x, p.com.y, p.com.z], &row[at + 1..at + 4]);
                compare(&label, &flat(&p.inertia), &row[at + 4..]);
            }
            4 => {
                let t = symmetric_tensor(vec3(&row[5..8]), vec3(&row[8..11]));
                let p = MassProperties {
                    mass: row[1],
                    com: vec3(&row[2..5]),
                    inertia: t,
                };
                compare(&label, &[p.mass, p.com.x, p.com.y, p.com.z], &row[11..15]);
                compare(&label, &flat(&t), &row[15..24]);
            }
            5 => {
                // The incremental C++ divides zero by zero once the void
                // cancels the solid, and its COM stays NaN afterwards.
                assert_eq!(row[1..], [1., 0., 0., 1., 2., 1.]);
                let part = |mass, is_void| Component {
                    frame: Frame {
                        position: Vec3::new(0.5, 0., 0.),
                        rotation: Quat::IDENTITY,
                    },
                    mass,
                    inertia: symmetric_tensor(Vec3::new(0.1, 0.1, 0.1), Vec3::ZERO),
                    is_void,
                };
                let p =
                    from_components(&[part(1., false), part(1., true), part(2., false)]).unwrap();
                assert_eq!(p.mass, 2.);
                assert_eq!(p.com, Vec3::new(0.5, 0., 0.));
                assert!(from_components(&[part(1., false), part(1., true)]).is_none());
            }
            6 => {
                let p = MassProperties::default();
                assert_eq!([p.mass, p.com.x, p.com.y, p.com.z], row[1..]);
                assert_eq!(p.inertia, [[0.; 3]; 3]);
            }
            _ => panic!("tag {tag}"),
        }
    }
    assert_eq!(counts, [20, 48, 4, 4, 2, 1, 1]);
}

#[test]
fn cluster_and_translation_reject_invalid_input() {
    let i = symmetric_tensor(Vec3::new(1., 1., 1.), Vec3::ZERO);
    let p = [Vec3::ZERO, Vec3::X];
    assert!(inertia_from_cluster(&p, &[i, i], &[i, i], &[1., 1.]).is_some());
    assert!(inertia_from_cluster(&p, &[i], &[i, i], &[1., 1.]).is_none());
    assert!(inertia_from_cluster(&p, &[i, i], &[i, i], &[0., 1.]).is_none());
    assert!(inertia_from_cluster(&p, &[i, i], &[i, i], &[1., f64::NAN]).is_none());
    assert!(inertia_from_cluster(&[], &[], &[], &[]).is_none());
    let mut bad = i;
    bad[1][2] = f64::INFINITY;
    assert!(inertia_from_cluster(&p, &[i, i], &[i, bad], &[1., 1.]).is_none());
    assert!(rotate_inertia(&i, &bad).is_none());
    assert!(translate_inertia(&i, Vec3::new(f64::MAX, 0., 0.), 2.).is_none());
    assert!(translate_inertia(&i, Vec3::X, f64::NAN).is_none());
    // A point mass of 2 kg at unit distance along x adds 2 about y and z.
    let t = translate_inertia(&i, Vec3::X, 2.).unwrap();
    assert_eq!(t, symmetric_tensor(Vec3::new(1., 3., 3.), Vec3::ZERO));
}

#[test]
fn axial_offset_preserves_transverse_moment() {
    let x = 134217728.;
    let d = Vec3::new(x, 1., 0.);
    let j = symmetric_tensor(Vec3::new(0.5, 0.5, 0.5), Vec3::ZERO);
    let r = symmetric_tensor(Vec3::new(1., 1., 1.), Vec3::ZERO);
    let t = translate_inertia(&j, d, 1.).unwrap();
    assert_eq!(t[0], [1.5, -x, 0.]);
    assert_eq!(t[1][0], -x);
    assert!(t[0][0] * t[1][1] > t[0][1] * t[1][0]);
    let cluster = inertia_from_cluster(&[d, -d], &[r, r], &[j, j], &[1., 1.]).unwrap();
    assert_eq!(cluster.mass, 2.);
    assert_eq!(cluster.com, Vec3::ZERO);
    assert_eq!(cluster.inertia[0], [3., -2. * x, 0.]);
}

#[test]
fn centroidal_moments_survive_large_reference_offsets() {
    for (x, moment) in [(0., 0.5), (134217728., 0.5), (6371000., 0.001)] {
        let part = Component {
            frame: Frame {
                position: Vec3::new(x, 0., 0.),
                rotation: Quat::IDENTITY,
            },
            mass: 1.,
            inertia: symmetric_tensor(Vec3::new(moment, moment, moment), Vec3::ZERO),
            is_void: false,
        };
        let p = from_components(&[part]).unwrap();
        assert_eq!(p.com, part.frame.position);
        assert_eq!(p.inertia, part.inertia);
        assert_eq!(p.inertia_about(Vec3::ZERO).unwrap()[1][1], moment + x * x);
        let second = Component {
            frame: Frame {
                position: Vec3::new(x + 2., 0., 0.),
                ..part.frame
            },
            ..part
        };
        let pair = from_components(&[part, second]).unwrap();
        assert_eq!(pair.com, Vec3::new(x + 1., 0., 0.));
        assert_eq!(pair.inertia[0][0], 2. * moment);
        assert_eq!(pair.inertia[1][1], 2. * (moment + 1.));
    }
}
