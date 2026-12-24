//! Original ChShaftsClutch trajectories with PSOR and SparseQR.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    ClutchState, Link, Shaft,
};

const DT: f64 = 1. / 128.;
fn scene() -> Train {
    let mut train = Train {
        shafts: vec![
            Shaft {
                inertia: 2.,
                angle: 0.375,
                speed: 0.25,
                torque: 0.,
                fixed: false,
            },
            Shaft {
                inertia: 0.5,
                angle: -0.125,
                speed: -0.125,
                torque: 0.,
                fixed: false,
            },
        ],
        ..Train::default()
    };
    assert_eq!(train.add_controlled_clutch(0, 1), Some(0));
    train
}

#[test]
fn directional_limits_and_live_release_match_chrono() {
    let mut rows = include_str!("shaft-clutch.csv").lines();
    for direct in [false, true] {
        let mut train = scene();
        assert!(train.set_linear_clutch(0, direct));
        let mut work = 0.;
        for n in 1..=96 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 24);
            assert_eq!(row[0], f64::from(direct));
            assert_eq!(row[1], f64::from(n));
            assert!(match n {
                5 => train.set_clutch_torque_limit(0, -4.),
                17 => train.set_clutch_torque_limits(0, -1.5, 6.),
                41 => train.set_clutch_torque_limits(0, 0., 3.),
                65 => train.set_clutch_torque_limits(0, -5., 0.),
                81 => train.set_clutch_torque_limit(0, 8.),
                _ => true,
            });
            assert!(train.set_clutch_modulation(0, row[4]));
            assert!(train.set_clutch_disabled(0, row[5] == 1.));
            let start = train.clutch_state(0).unwrap();
            let initial = [train.shafts[0].speed, train.shafts[1].speed];
            train.shafts[0].torque = row[2];
            train.shafts[1].torque = row[3];
            train.step(DT).unwrap();
            let state = train.clutch_state(0).unwrap();
            assert_eq!(state.linear, direct);
            assert_eq!(state.disabled, (57..=60).contains(&n));
            let transmitted = train.reactions[0];
            if state.disabled {
                // C++ retains the cached getter through a disabled step.
                assert_eq!(state.reactions, [3., -3.]);
                assert_eq!(transmitted, 0.);
            } else {
                assert_eq!(state.reactions, [transmitted, -transmitted]);
            }
            work += transmitted * (state.angle - start.angle);
            let [low, high] = state.limits;
            let mut actual = vec![low, high, high, state.modulation];
            for (i, s) in train.shafts.iter().enumerate() {
                let acc = (s.speed - initial[i]) / DT;
                let reaction = if i == 0 { transmitted } else { -transmitted };
                assert!((acc * s.inertia - s.torque - reaction).abs() < 1e-10);
                actual.extend([s.angle, s.speed, acc]);
            }
            actual.extend([
                state.angle,
                state.speed,
                state.acceleration.unwrap(),
                f64::from(state.slipping),
            ]);
            actual.extend(state.reactions);
            actual.extend([work, ClutchState::BILATERAL_CONSTRAINTS as f64]);
            assert_eq!(actual.len(), 18);
            for (i, x) in actual.into_iter().enumerate() {
                let y = row[i + 6];
                assert!(
                    (x - y).abs() < 1e-9,
                    "direct {direct} step {n} field {}: {x} vs {y}",
                    i + 6
                );
            }
            if matches!(n, 9 | 18 | 41 | 58 | 60 | 63 | 80) {
                let bytes = save_train(&train).unwrap();
                train = load(&bytes).unwrap();
                assert_eq!(train.clutch_state(0), Some(state));
                assert_eq!(save_train(&train).unwrap(), bytes);
            }
        }
        assert!(work < -0.29);
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn invalid_controls_do_not_replace_links_or_history() {
    let mut train = scene();
    train.links.push(Link::Gear {
        a: 0,
        b: 1,
        ratio: 1.,
    });
    let original = save_train(&train).unwrap();
    assert_eq!(train.clutch_state(0).unwrap().acceleration, None);
    for id in [1, usize::MAX] {
        assert!(!train.set_clutch_torque_limit(id, 4.));
        assert!(!train.set_clutch_disabled(id, true));
        assert!(!train.set_clutch_modulation(id, 0.5));
        assert!(train.clutch_state(id).is_none());
    }
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!train.set_clutch_torque_limit(0, bad));
        assert!(!train.set_clutch_torque_limits(0, bad, 1.));
        assert!(!train.set_clutch_torque_limits(0, -1., bad));
        assert!(!train.set_clutch_modulation(0, bad));
    }
    assert!(train.add_controlled_clutch(1, 1).is_none());
    assert!(train.add_controlled_clutch(0, 2).is_none());
    assert!(!train.set_clutch_torque_limits(0, 1., 2.));
    assert!(!train.set_clutch_torque_limits(0, -2., -1.));
    assert!(!train.set_modulation(0, 2.));
    assert_eq!(save_train(&train).unwrap(), original);

    let mut clone = train.clone();
    assert!(clone.set_clutch_torque_limits(0, -2., 4.));
    assert!(clone.set_linear_clutch(0, true));
    assert_eq!(clone.clutch_state(0).unwrap().limits, [-2., 4.]);
    assert!(clone.set_linear_clutch(0, false));
    assert_eq!(clone.clutch_state(0).unwrap().limits, [-2., 4.]);
    assert_eq!(save_train(&train).unwrap(), original);
}

#[test]
fn one_way_limits_on_existing_legacy_links() {
    let mut train = scene();
    train.links[0] = Link::Clutch {
        a: 0,
        b: 1,
        capacity: 3.,
        modulation: 1.,
    };
    let original = save_train(&train).unwrap();
    assert_eq!(train.clutch_state(0).unwrap().limits, [-3., 3.]);
    assert_eq!(save_train(&train).unwrap(), original);
    assert!(train.set_clutch_torque_limits(0, 0., 3.));
    train.step(DT).unwrap();
    assert_eq!(train.reactions, [0.]);
    assert!(train.set_clutch_torque_limits(0, -3., 0.));
    train.step(DT).unwrap();
    assert_eq!(train.reactions, [-3.]);
    let state = train.clutch_state(0).unwrap();
    assert_eq!(state.acceleration, Some(-7.5));
}
