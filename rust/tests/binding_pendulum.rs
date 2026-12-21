// Exercise exactly the entry points used by Python and C#.
#![cfg(not(target_arch = "wasm32"))]

use chrono_rs::native::*;

#[test]
fn two_lock_revolute_trajectories_match_chrono() {
    let mut rows = include_str!("binding-pendulum.csv").lines();
    for scene in 0..=1 {
        let id = chrono_rs_create(0., 0., -9.80665, 300, 5e-8);
        assert_ne!(id, 0);
        let (x, y, z) = if scene == 0 {
            (0., 0., 0.)
        } else {
            (1., 2., 3.)
        };
        let (s, c) = (-std::f64::consts::PI / if scene == 0 { 4. } else { 8. }).sin_cos();
        assert_eq!(
            chrono_rs_body(id, 1., 1, 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.),
            0
        );
        assert_eq!(
            chrono_rs_body(id, 1., 0, x + 2., y, z, c, s, 0., 0., 0.04, 0.1, 0.1),
            1
        );
        assert_eq!(chrono_rs_revolute(id, 1, 0, x, y, z, c, s, 0., 0.), 0);
        for at in 0..=500 {
            if at > 0 {
                for _ in 0..20 {
                    assert_eq!(chrono_rs_step(id, 0.0005), 1);
                }
            }
            let m = chrono_rs_motion(id, 1);
            let actual = [scene as f64, m.time, m.x, m.y, m.z, m.vx, m.vy, m.vz];
            let expected: Vec<_> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect();
            assert_eq!(expected.len(), actual.len());
            for (value, target) in actual.into_iter().zip(expected) {
                assert!(
                    (value - target).abs() < 1e-9,
                    "scene {scene}, sample {at}: {value} vs {target}"
                );
            }
        }
        assert_eq!(chrono_rs_destroy(id), 1);
    }
    assert!(rows.next().is_none());
}

#[test]
fn native_worlds_are_isolated_and_released_handles_are_invalid() {
    assert_eq!(chrono_rs_create(f64::NAN, 0., 0., 50, 0.), 0);
    let a = chrono_rs_create(0., 0., 0., 50, 0.);
    let b = chrono_rs_create(0., 0., -10., 50, 0.);
    assert_ne!(a, b);
    for id in [a, b] {
        assert_eq!(
            chrono_rs_body(
                id,
                f64::from_bits(1),
                0,
                0.,
                0.,
                0.,
                1.,
                0.,
                0.,
                0.,
                1.,
                1.,
                1.
            ),
            -1
        );
        assert_eq!(
            chrono_rs_body(id, 1., 0, 0., 0., 0., 0., 0., 0., 0., 1., 1., 1.),
            -1
        );
        assert_eq!(
            chrono_rs_body(id, 1., 0, 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.),
            0
        );
        assert_eq!(chrono_rs_revolute(id, 0, 1, 0., 0., 0., 1., 0., 0., 0.), -1);
        assert_eq!(chrono_rs_step(id, 0.), 0);
        assert!(chrono_rs_motion(id, 1).time.is_nan());
    }
    assert_eq!(
        std::thread::spawn(move || chrono_rs_step(b, 0.1))
            .join()
            .unwrap(),
        1
    );
    assert_eq!(chrono_rs_motion(a, 0).time, 0.);
    assert_eq!(chrono_rs_motion(b, 0).vz, -1.);
    assert_eq!(chrono_rs_destroy(a), 1);
    assert_eq!(chrono_rs_destroy(a), 0);
    assert!(chrono_rs_motion(a, 0).time.is_nan());
    assert_eq!(chrono_rs_step(a, 0.1), 0);
    assert_eq!(chrono_rs_destroy(b), 1);
}
