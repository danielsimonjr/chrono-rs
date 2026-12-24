//! Double-pin track assembly, replayed from Chrono's original Assemble and
//! Initialize. Tolerance: the layout is a recurrence of about 60 sine, cosine and
//! arctangent evaluations, so 1e-11 absolute (metres and unit quaternions).
use chrono_rs::{
    driveline::track::{
        DoublePinFrames, DoublePinJoint, DoublePinShoe, DoublePinSpec, DoublePinSprocket,
        DoublePinTopology,
    },
    math::{Frame, Quat, Vec3},
};

const TOLERANCE: f64 = 1e-11;

fn frame(r: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(r[0], r[1], r[2]),
        rotation: Quat::new(r[3], r[4], r[5], r[6]),
    }
}

// The configuration row of the generator, as a specification.
fn spec(r: &[f64]) -> DoublePinSpec {
    let sign = if r[4] != 0. { -1. } else { 1. };
    let left = r[5] != 0.;
    let y = if left { 1.0795 } else { -1.0795 };
    let xs = if left {
        [-0.655, -1.322, -1.989, -2.656, -3.322]
    } else {
        [-0.740, -1.407, -2.074, -2.740, -3.407]
    };
    DoublePinSpec {
        sprocket: Vec3::new(0., y, 0.),
        idler: Vec3::new(-3.83 * sign, y, -0.12),
        road_wheels: xs.map(|x| Vec3::new(sign * x, y, -0.215)).to_vec(),
        gear: DoublePinSprocket {
            teeth: r[6] as usize,
            assembly_radius: r[7],
            ..DoublePinSprocket::m113().unwrap()
        },
        shoe: DoublePinShoe {
            topology: if r[3] != 0. {
                DoublePinTopology::TwoConnectors
            } else {
                DoublePinTopology::OneConnector
            },
            width: r[12],
            connector_length: r[11],
            ..DoublePinShoe::m113().unwrap()
        },
        shoe_length: r[10],
        shoe_height: r[13],
        idler_radius: r[8],
        wheel_radius: r[9],
        count: r[2] as usize,
    }
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-double-pin.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn near(a: Frame, b: Frame, context: &str, worst: &mut f64) {
    for (x, y) in [
        (a.position.x, b.position.x),
        (a.position.y, b.position.y),
        (a.position.z, b.position.z),
        (a.rotation.w, b.rotation.w),
        (a.rotation.x, b.rotation.x),
        (a.rotation.y, b.rotation.y),
        (a.rotation.z, b.rotation.z),
    ] {
        *worst = worst.max((x - y).abs());
        assert!((x - y).abs() < TOLERANCE, "{context}: {x} vs {y}");
    }
}

#[test]
fn chains_match_chrono_and_join_pin_to_pin() {
    let rows = rows();
    let mut worst: f64 = 0.;
    let (mut cases, mut open, mut closed, mut clockwise) = (0, 0, 0, 0);
    let mut shoes = 0;
    for config in rows.iter().filter(|r| r[1] == -1.) {
        let case = config[0];
        let spec = spec(config);
        let layout = spec.assemble().unwrap();
        let expected: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == case && r[1] >= 0.).collect();
        assert_eq!(layout.shoes.len(), expected.len(), "case {case}");
        assert_eq!(layout.ccw, expected[0][2] != 0.);
        let two = spec.shoe.topology == DoublePinTopology::TwoConnectors;
        for (i, (frames, r)) in layout.shoes.iter().zip(&expected).enumerate() {
            assert_eq!(r[1], i as f64);
            let context = format!("case {case} shoe {i}");
            near(frames.shoe, frame(&r[3..10]), &context, &mut worst);
            near(
                frames.connector_left,
                frame(&r[10..17]),
                &context,
                &mut worst,
            );
            if two {
                near(
                    frames.connector_right,
                    frame(&r[17..24]),
                    &context,
                    &mut worst,
                );
            } else {
                assert_eq!(frames.connector_right, frames.connector_left);
            }
            shoes += 1;
        }
        // Each connector pin meets the shoe pin of its successor, and the shoe
        // pins meet the connector pins, wherever the layout runs on.
        let sign = if layout.ccw { 1. } else { -1. };
        for (pair, frames) in layout.shoes.windows(2).zip(&layout.shoes) {
            let pins = spec.shoe.pins(spec.shoe_length, frames, layout.ccw);
            let half = spec.shoe.width / 2.;
            let rear = |f: &DoublePinFrames, y: f64| {
                f.shoe
                    .transform_point(Vec3::new(-sign * spec.shoe_length / 2., y, 0.))
            };
            let (y_left, y_right) = if two { (half, -half) } else { (0., 0.) };
            assert!(
                (pins.next_left - rear(&pair[1], y_left)).norm() < 1e-12,
                "case {case}"
            );
            assert!(
                (pins.next_right - rear(&pair[1], y_right)).norm() < 1e-12,
                "case {case}"
            );
            let connector = |f: &Frame| {
                f.transform_point(Vec3::new(-sign * spec.shoe.connector_length / 2., 0., 0.))
            };
            assert!((pins.shoe_left - connector(&frames.connector_left)).norm() < 1e-12);
            assert!((pins.shoe_right - connector(&frames.connector_right)).norm() < 1e-12);
        }
        let last = layout.shoes.last().unwrap();
        let pins = spec.shoe.pins(spec.shoe_length, last, layout.ccw);
        assert!(
            (pins.next_left
                - layout.last_pin
                - Vec3::Y * (if two { spec.shoe.width / 2. } else { 0. }))
            .norm()
                < 1e-12
        );
        if layout.missing_distance > 0. {
            open += 1;
            assert!(layout.closure_error() > 0.);
        } else {
            closed += 1;
            if layout.ccw {
                assert!(layout.closure_error() < 1e-9, "case {case}");
            }
        }
        clockwise += usize::from(!layout.ccw);
        cases += 1;
    }
    println!("double-pin tracks: {cases} cases, {shoes} shoes, largest error {worst:.3e}");
    assert_eq!((cases, shoes, open, closed, clockwise), (16, 931, 6, 10, 1));
}

#[test]
fn shoe_count_and_geometry_limits() {
    let base = DoublePinSpec::m113(true).unwrap();
    assert!(base.assemble().is_some());
    // Chrono lays 1 + teeth / 2 shoes around the sprocket without a count test.
    for (count, ok) in [(5, false), (6, true), (0, false), (4097, false)] {
        let spec = DoublePinSpec {
            count,
            ..base.clone()
        };
        assert_eq!(spec.assemble().is_some(), ok, "count {count}");
    }
    let nan = Vec3::new(f64::NAN, 0., 0.);
    for bad in [
        DoublePinSpec {
            sprocket: nan,
            ..base.clone()
        },
        DoublePinSpec {
            idler: Vec3::new(0., 1.0795, -0.12),
            ..base.clone()
        },
        DoublePinSpec {
            road_wheels: vec![],
            ..base.clone()
        },
        DoublePinSpec {
            road_wheels: vec![nan],
            ..base.clone()
        },
        DoublePinSpec {
            shoe_length: 0.,
            ..base.clone()
        },
        DoublePinSpec {
            shoe_height: -0.06,
            ..base.clone()
        },
        DoublePinSpec {
            idler_radius: 0.,
            ..base.clone()
        },
        DoublePinSpec {
            wheel_radius: f64::INFINITY,
            ..base.clone()
        },
        // The pitch cannot exceed the diameter of the inflated idler circle.
        DoublePinSpec {
            idler_radius: 0.01,
            ..base.clone()
        },
        DoublePinSpec {
            gear: DoublePinSprocket {
                teeth: 2,
                ..base.gear
            },
            ..base.clone()
        },
        DoublePinSpec {
            shoe: DoublePinShoe {
                connector_length: 0.,
                ..base.shoe
            },
            ..base.clone()
        },
    ] {
        assert!(bad.assemble().is_none());
    }
}

#[test]
fn joints_follow_the_connect_rules() {
    use DoublePinJoint::{Revolute, Spherical, Universal};
    let shoe = |topology| DoublePinShoe {
        topology,
        ..DoublePinShoe::m113().unwrap()
    };
    let one = shoe(DoublePinTopology::OneConnector);
    let two = shoe(DoublePinTopology::TwoConnectors);
    assert_eq!(one.joints(false, 0), Some([Spherical, Universal]));
    assert_eq!(one.joints(false, 1), Some([Revolute, Revolute]));
    assert_eq!(one.joints(true, 0), Some([Revolute, Revolute]));
    assert_eq!(one.joints(true, 9), Some([Revolute, Revolute]));
    assert_eq!(two.joints(true, 0), Some([Revolute, Revolute]));
    assert_eq!(two.joints(false, 0), None);
    assert_eq!(two.joints(false, 3), None);
}

#[test]
fn pins_of_a_straight_shoe_lie_on_the_body_axes() {
    let spec = DoublePinSpec::m113(true).unwrap();
    let one = spec.shoe;
    let two = DoublePinShoe {
        topology: DoublePinTopology::TwoConnectors,
        ..one
    };
    let frames = DoublePinFrames {
        shoe: Frame::new(Vec3::new(1., 2., 3.), Quat::IDENTITY),
        connector_left: Frame::new(Vec3::new(1.1, 2.1, 3.), Quat::IDENTITY),
        connector_right: Frame::new(Vec3::new(1.1, 1.9, 3.), Quat::IDENTITY),
    };
    let pins = two.pins(0.1, &frames, true);
    assert_eq!(pins.shoe_left, Vec3::new(1.05, 2. + two.width / 2., 3.));
    assert_eq!(pins.shoe_right, Vec3::new(1.05, 2. - two.width / 2., 3.));
    assert_eq!(
        pins.next_left,
        Vec3::new(1.1 + two.connector_length / 2., 2.1, 3.)
    );
    assert_eq!(
        pins.next_right,
        Vec3::new(1.1 + two.connector_length / 2., 1.9, 3.)
    );
    let clockwise = one.pins(0.1, &frames, false);
    assert_eq!(clockwise.shoe_left, Vec3::new(0.95, 2., 3.));
    assert_eq!(clockwise.shoe_left, clockwise.shoe_right);
    assert_eq!(
        clockwise.next_left,
        Vec3::new(1.1 - one.connector_length / 2., 2.1, 3.)
    );
}
