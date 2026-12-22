//! Replay ChAntirollBarRSD placement and composite inertia
//! (`src/tests/rust/antiroll-inertia.sh`): the generic AntirollBarRSD of
//! Vehicle_DoubleWishbones_ARB.json on a chassis at three poses.
use chrono_rs::{
    antiroll::AntirollBarSpec,
    math::{Quat, Vec3},
    physics::{Body, System},
};

/// Rigid transforms of metre-sized offsets and sums of a few products of
/// 1 kg arm masses: a few ulp of 2.3 kg m^2.
const TOL: f64 = 1e-12;

const BAR: &str = include_str!("../../data/vehicle/generic/antirollbar/AntirollBarRSD.json");

#[test]
fn antiroll_inertia_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("antiroll-inertia.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 3);
    let spec = AntirollBarSpec::from_json(BAR).unwrap();
    let mut worst = 0.0f64;
    for row in &rows {
        let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let mut world = System::default();
        let mut base = Body::new(1500., v(1)).unwrap();
        base.orientation = Quat::new(row[4], row[5], row[6], row[7]);
        let chassis = world.add_body(base);
        let location = v(8);
        let base = world.body(chassis).unwrap().clone();
        let supports = [0.5, -0.5].map(|y| {
            world.add_body(
                Body::new(10., base.point_to_world(location + Vec3::new(0.3, y, -0.2))).unwrap(),
            )
        });
        let bar = spec
            .install(&mut world, chassis, supports, location)
            .unwrap();
        let total = bar.inertia_properties(&world, chassis, location).unwrap();
        let mut actual = vec![total.mass, total.com.x, total.com.y, total.com.z];
        actual.extend(total.inertia.iter().flatten());
        for arm in bar.arms {
            let p = world.body(arm).unwrap().position;
            actual.extend([p.x, p.y, p.z]);
        }
        assert_eq!(actual.len(), row.len() - 11);
        for (j, (a, e)) in actual.iter().zip(&row[11..]).enumerate() {
            let err = (a - e).abs();
            assert!(err <= TOL, "pose {} field {j}: {a} vs {e}", row[0]);
            worst = worst.max(err);
        }
        // The arms are mirrored about the bar location, so the table has a
        // zero COM. A frame moved by d in chassis axes sees the COM at -d and
        // the same inertia about the COM.
        let d = Vec3::new(0.1, -0.2, 0.3);
        let moved = bar
            .inertia_properties(&world, chassis, location + d)
            .unwrap();
        assert_eq!(moved.mass, total.mass);
        assert!((moved.com + d).norm() <= TOL, "{:?}", moved.com);
        for (a, e) in moved
            .inertia
            .iter()
            .flatten()
            .zip(total.inertia.iter().flatten())
        {
            assert!((a - e).abs() <= TOL, "{a} vs {e}");
        }
        // Rejections leave nothing to report.
        assert!(bar
            .inertia_properties(&world, chassis, Vec3::X * f64::NAN)
            .is_none());
        assert!(bar.inertia_properties(&world, 99, location).is_none());
    }
    println!("antiroll-inertia: 3 poses, largest error {worst:.3e}");
}
