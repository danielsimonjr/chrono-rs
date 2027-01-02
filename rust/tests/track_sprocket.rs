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

#[test]
fn step_23_sprocket_contacts_match_cpp_witnesses() {
    // Isolate the callback from trajectory drift using the C++ poses at step 23.
    let trace = include_str!("vehicle-cosim-tracked-steps.csv");
    let pose = |id| {
        let prefix = format!("B,23,{id},");
        let row = trace.lines().find_map(|s| s.strip_prefix(&prefix)).unwrap();
        frame(
            &row.split(',')
                .take(7)
                .map(|s| s.parse().unwrap())
                .collect::<Vec<_>>(),
        )
    };
    for (a, b) in [(1, 18), (77, 94)] {
        let gear = pose(a);
        let mut shoe = pose(b);
        let prefix = format!("C,23,{a},{b},");
        let mut rows = trace.lines().filter_map(|s| s.strip_prefix(&prefix));
        let hits = m113_sprocket_contacts(gear, shoe, true).unwrap();
        assert_eq!(hits.len(), 4);
        let mut penetrating = hits.iter().filter(|h| h.contact.depth < 0.);
        for _ in 0..2 {
            let hit = penetrating.next().unwrap();
            assert!(!hit.guide);
            let c = hit.contact;
            let (p, q) = (c.point_a, c.point_b);
            // Contact reporting normalizes the callback normal once more.
            let n = c.normal * c.normal.norm_squared().sqrt().recip();
            let row = rows.next().unwrap();
            let expected: Vec<f64> = row
                .split(',')
                .take(10)
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(
                [p.x, p.y, p.z, q.x, q.y, q.z, n.x, n.y, n.z, c.depth],
                expected[..]
            );
        }
        assert!(rows.next().is_none() && penetrating.next().is_none());

        // A 1 mm translation keeps the rollers in the envelope but separates them.
        shoe.position.x += 0.001;
        let separated = m113_sprocket_contacts(gear, shoe, true).unwrap();
        assert_eq!(separated.len(), 4);
        assert!(separated.iter().all(|h| !h.guide && h.contact.depth > 0.));
    }
}
