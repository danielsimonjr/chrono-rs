//! Chrono closest-point oracle and closed-form spinning-tip checks.
use chrono_rs::{
    geometry::{rotating_triangle_sweep, ImpactInterval, RotationSweepError},
    math::{Frame, Quat, Vec3},
};
const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const I: Frame = Frame::IDENTITY;

#[test]
fn two_moving_frames_match_chrono_speed_bound_reference() {
    let mut hits = 0;
    let mut misses = 0;
    let mut peak = 0_f64;
    for (i, row) in include_str!("rotating-sweep.csv").lines().enumerate() {
        let values: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(values.len(), 47);
        let p = |i: usize| Vec3::new(values[i], values[i + 1], values[i + 2]);
        let tri = |i: usize| [p(i), p(i + 3), p(i + 6)];
        let pose = |i: usize| {
            Frame::new(
                p(i),
                Quat::new(values[i + 3], values[i + 4], values[i + 5], values[i + 6]),
            )
        };
        for (a, b) in [(0, 1), (1, 0)] {
            let hit = rotating_triangle_sweep(
                [tri(a * 9), tri(b * 9)],
                [pose(18 + 7 * a), pose(18 + 7 * b)],
                [p(32 + 3 * a), p(32 + 3 * b)],
                [p(38 + 3 * a), p(38 + 3 * b)],
                [values[44 + a], values[44 + b]],
                1e-10,
            )
            .unwrap_or_else(|err| panic!("trial {i}: {err:?}"));
            let expected = values[46];
            if expected < 0. {
                assert_eq!(hit, None);
                misses += 1;
            } else {
                hits += 1;
                let ImpactInterval { lower, upper } = hit.unwrap();
                assert!(0. <= lower && lower <= upper && upper <= 1. && upper - lower <= 1e-10);
                assert!(
                    lower <= expected + 1e-13 && upper >= expected - 1e-13,
                    "trial {i}: {hit:?} vs {expected}"
                );
                peak = peak.max((upper - expected).abs());
            }
        }
    }
    assert_eq!((hits, misses), (162, 30));
    eprintln!("Peak upper bound error {peak:e}");
}

const WALL: [Vec3; 3] = [
    Vec3::new(0., -4., -4.),
    Vec3::new(0., 4., -4.),
    Vec3::new(0., 0., 4.),
];
const TIP: [Vec3; 3] = [X, Vec3::new(0.5, 0., 0.25), Vec3::new(0.5, 0., -0.25)];
fn spin(
    overlap: f64,
    angle: f64,
    tolerance: f64,
) -> Result<Option<ImpactInterval>, RotationSweepError> {
    let f = Frame::new((1.125 - overlap) * X, Quat::IDENTITY);
    rotating_triangle_sweep(
        [WALL, TIP],
        [I, f],
        [O; 2],
        [O, angle * Z],
        [0., 0.125],
        tolerance,
    )
}

#[test]
fn many_complete_turns_with_identical_endpoints_find_the_first_narrow_passage() {
    let angle = std::f64::consts::TAU * 16.;
    let overlap = 1. / 65536.;
    let expected = (overlap - 1_f64).acos() / angle;
    let hit = spin(overlap, angle, 1e-9).unwrap().unwrap();
    assert!(hit.lower <= expected && hit.upper >= expected && hit.upper - hit.lower <= 1e-9);
    assert_eq!(spin(-overlap, angle, 1e-9), Ok(None));
    assert_eq!(spin(overlap, 0., 1e-9), Ok(None));
    assert_eq!(
        spin(overlap, angle, 1e-20),
        Err(RotationSweepError::NonConvergence)
    );
}

#[test]
fn initial_overlap_translation_limit_and_invalid_parameters() {
    let hit = rotating_triangle_sweep([TIP, TIP], [I; 2], [O, Y], [X, -Z], [0.125, 0.], 1e-10);
    assert_eq!(
        hit,
        Ok(Some(ImpactInterval {
            lower: 0.,
            upper: 0.
        }))
    );
    let hit = rotating_triangle_sweep([WALL, TIP], [I; 2], [O, -X], [O; 2], [0., 0.125], 1e-10);
    assert_eq!(
        hit,
        Ok(Some(ImpactInterval {
            lower: 0.375,
            upper: 0.375
        }))
    );
    for (angle, tol) in [
        (f64::NAN, 1e-9),
        (1e6, 1e-9),
        (1., 0.),
        (1., 1.1),
        (1., f64::NAN),
    ] {
        assert_eq!(spin(0., angle, tol), Err(RotationSweepError::InvalidInput));
    }
    assert_eq!(
        rotating_triangle_sweep([[O; 3], TIP], [I; 2], [O; 2], [X, Y], [0.125, 0.], 1e-9),
        Err(RotationSweepError::InvalidInput)
    );
}

#[test]
fn parallel_plates_counter_rotate_without_closing_the_axial_gap() {
    // A direction-independent acceleration bound would exhaust the budget.
    let angle = 256. * std::f64::consts::TAU;
    let top = Frame::new((0.125 + 1e-9) * Z, Quat::IDENTITY);
    assert_eq!(
        rotating_triangle_sweep(
            [[O, X, Y]; 2],
            [I, top],
            [O; 2],
            [angle * Z, -angle * Z],
            [0.125, 0.],
            1e-9
        ),
        Ok(None)
    );
}

#[test]
fn first_touch_just_after_a_dyadic_subdivision() {
    // Spin about X preserves the gap; the first left endpoint at 3/8
    // is still separated, but by less than the projection slack.
    let shift = 2_f64.powi(-47);
    let tip = Frame::new(shift * X, Quat::IDENTITY);
    let hit = rotating_triangle_sweep([WALL, TIP], [I, tip], [O, -X], [O, X], [0., 0.125], 1e-10)
        .unwrap()
        .unwrap();
    let expected = 0.375 + shift;
    assert!(hit.lower <= expected && expected <= hit.upper && hit.upper - hit.lower <= 1e-10);
}
