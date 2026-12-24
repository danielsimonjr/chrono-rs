//! Geometric contacts in Chrono callback order, before force-law filtering.
use chrono_rs::{
    driveline::track::{m113_sprocket_contacts, SinglePinSpec},
    math::{Frame, Quat, Vec3},
};

fn frame(r: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(r[0], r[1], r[2]),
        rotation: Quat::new(r[3], r[4], r[5], r[6]),
    }
}

#[test]
fn m113_gear_planes_and_lateral_guide() {
    let mut totals = [0; 4];
    let mut cases = 0;
    for (i, line) in include_str!("track-sprocket.csv").lines().enumerate() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r[0], i as f64);
        let gear = frame(&r[2..9]);
        let shoe = frame(&r[9..16]);
        let hits = m113_sprocket_contacts(gear, shoe, r[1] != 0.).unwrap();
        assert_eq!(hits.len() as f64, r[16], "case {i}");
        assert_eq!(r.len(), 17 + 12 * hits.len());
        for (hit, expected) in hits.iter().zip(r[17..].as_chunks::<12>().0) {
            let c = hit.contact;
            let (a, b, n) = (c.point_a, c.point_b, c.normal);
            assert!(((b - a) - n * c.depth).norm() < 1e-13);
            assert!((n.norm() - 1.).abs() < 1e-13);
            let fields = [
                f64::from(hit.guide),
                c.depth,
                n.x,
                n.y,
                n.z,
                a.x,
                a.y,
                a.z,
                b.x,
                b.y,
                b.z,
                c.effective_radius,
            ];
            for (j, (x, y)) in fields.iter().zip(expected).enumerate() {
                assert!((x - y).abs() < 1e-12, "case {i} field {j}: {x} vs {y}");
            }
            if hit.guide {
                assert!(r[1] != 0. && c.depth <= 0.);
                assert_eq!(hits.last(), Some(hit));
                totals[2 + usize::from(c.depth == 0.)] += 1;
            } else {
                assert!(c.depth < 0.01);
                assert!((gear.inverse_transform_point(a).y.abs() - 0.1125).abs() < 1e-13);
                totals[usize::from(c.depth > 0.)] += 1;
            }
        }
        cases += 1;
    }
    assert_eq!(cases, 102);
    assert_eq!(totals, [220, 58, 2, 2]);
}

#[test]
fn assembled_tracks_and_invalid_frames() {
    for left in [true, false] {
        let spec = SinglePinSpec::m113(left).unwrap();
        let chain = spec.assemble().unwrap();
        for (angle, count) in [(0., 8), (0.2, 22)] {
            let gear = Frame::new(spec.sprocket, Quat::from_axis_angle(Vec3::Y, angle));
            let total: usize = chain
                .shoes
                .iter()
                .map(|&shoe| m113_sprocket_contacts(gear, shoe, true).unwrap().len())
                .sum();
            assert_eq!(total, count);
        }
    }
    let gear = Frame::IDENTITY;
    let far = Frame::new(Vec3::new(1e16, 1e16, 1e16), Quat::IDENTITY);
    assert!(m113_sprocket_contacts(far, far, true).is_none());
    for invalid in [
        Frame {
            position: Vec3::X * f64::NAN,
            ..gear
        },
        Frame {
            rotation: Quat::new(2., 0., 0., 0.),
            ..gear
        },
        Frame::new(
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        ),
    ] {
        assert!(m113_sprocket_contacts(gear, invalid, true).is_none());
        assert!(m113_sprocket_contacts(invalid, gear, true).is_none());
    }
}
