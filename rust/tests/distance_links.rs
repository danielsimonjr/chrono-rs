//! Live ChLinkDistance endpoints and body-relative frames.
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, System},
};

fn pair() -> System {
    let mut sys = System::default();
    for _ in 0..2 {
        sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    sys
}

fn coordinates(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

#[test]
fn distance_link_lifecycle() {
    let mut rows = include_str!("distance-links.csv").lines();
    let modes = [Mode::Rod, Mode::MaxDistance, Mode::MinDistance];
    let mut peak = 0f64;
    for model in 0..6 {
        let mut sys = pair();
        let mut id = 0;
        for stage in 0..6 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 51);
            assert_eq!(&row[..2], &[model as f64, stage as f64]);
            if stage == 0 || stage == 2 {
                sys.state_scatter(&row[4..18], &[0.; 12], 0.).unwrap();
            }
            match stage {
                0 => {
                    id = sys
                        .add_distance_link(
                            [0, 1],
                            [Vec3::new(0.125, -0.25, 0.5), Vec3::new(0.125, 1.25, 0.5)],
                            row[2] != 0.,
                            (row[3] == 0.).then_some(2.75),
                            modes[model % 3],
                        )
                        .unwrap();
                }
                1 => {
                    sys.set_distance_endpoint(id, 0, Vec3::new(0.25, 0.125, -0.25), true)
                        .unwrap();
                    sys.set_distance_endpoint(id, 1, Vec3::new(-0.5, 0.375, 1.25), false)
                        .unwrap();
                }
                2 => {}
                3 => {
                    sys.set_distance_endpoint(id, 0, Vec3::new(0.25, -1.5, 0.75), false)
                        .unwrap();
                    sys.set_distance_endpoint(id, 1, Vec3::new(0.125, 0.25, -0.625), true)
                        .unwrap();
                    sys.set_distance_mode(id, modes[(model + 1) % 3]).unwrap();
                    sys.set_imposed_distance(id, 1.75).unwrap();
                }
                4 => {
                    id = sys.clone_distance_link(id).unwrap();
                    assert_eq!(id, 1);
                }
                _ => {
                    sys.set_distance_mode(id, modes[(model + 2) % 3]).unwrap();
                    sys.set_imposed_distance(id, 3.125).unwrap();
                    sys.set_distance_endpoint(id, 0, Vec3::new(-0.375, 0.625, 0.5), true)
                        .unwrap();
                }
            }
            let link = sys.distance_link(id).unwrap();
            assert_eq!(link.bodies, [0, 1]);
            assert_eq!(link.mode, modes[row[18] as usize]);
            assert_eq!(link.bilateral_count(), row[19] as usize);
            assert_eq!(link.unilateral_count(), row[20] as usize);
            let mut values = vec![link.imposed_distance, link.current_distance, link.gap];
            values.extend(
                link.local()
                    .into_iter()
                    .chain(link.absolute)
                    .flat_map(coordinates),
            );
            for f in link.frames {
                values.extend(coordinates(f.position));
                let q = f.rotation;
                values.extend([q.w, q.x, q.y, q.z]);
            }
            values.push(sys.distance_link(0).unwrap().imposed_distance);
            assert_eq!(values.len(), 30);
            for (value, expected) in values.into_iter().zip(&row[21..]) {
                let error = (value - expected).abs();
                assert!(error < 2e-14, "{model} {stage} {value} vs {expected}");
                peak = peak.max(error);
            }
            let constraint = &sys.load_constraint_jacobians().unwrap()[id];
            let (mode, _) = constraint.distance.unwrap();
            assert_eq!((mode, constraint.gap), (link.mode, link.gap));
        }
    }
    assert!(rows.next().is_none());
    println!("36 ChLinkDistance frames, peak difference {peak:e}");
}

#[test]
fn center_links_edits_and_validation() {
    let mut sys = pair();
    assert!(sys
        .add_distance_link([0, 1], [Vec3::ZERO; 2], false, None, Mode::Rod)
        .is_err());
    assert!(sys
        .add_distance_link([0, 0], [Vec3::X, Vec3::Y], false, None, Mode::Rod)
        .is_err());
    assert!(sys.joints.is_empty());
    sys.joints.push(Joint::Distance {
        a: 0,
        b: 1,
        length: 1.,
        mode: Mode::Rod,
    });
    assert_eq!(sys.distance_link(0).unwrap().local(), [Vec3::ZERO; 2]);
    sys.state_scatter_reactions(&[-1.]).unwrap();
    let before = sys.checkpoint().unwrap();
    assert!(sys.set_imposed_distance(0, 0.).is_err());
    assert!(sys.set_distance_endpoint(0, 2, Vec3::Z, true).is_err());
    assert!(sys
        .set_distance_endpoint(0, 0, Vec3::new(f64::INFINITY, 0., 0.), true)
        .is_err());
    assert!(sys.clone_distance_link(1).is_err());
    assert_eq!(sys.checkpoint().unwrap(), before);
    assert_eq!(sys.distance_reaction(0), Some(1.));
    sys.set_distance_endpoint(0, 1, Vec3::Y, true).unwrap();
    assert!(sys.distance_reaction(0).is_none());
    let saved = sys.checkpoint().unwrap();
    let info = sys.distance_link(0).unwrap();
    sys.set_imposed_distance(0, 3.).unwrap();
    sys = System::from_checkpoint(&saved).unwrap();
    assert_eq!(sys.distance_link(0).unwrap(), info);
}
