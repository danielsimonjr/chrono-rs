//! Compare complete left and right M113 free chains against ChSystemSMC.
use chrono_rs::{driveline::track::M113Track, math::Vec3};

const DT: f64 = 0.000125;

#[test]
fn unequal_shaft_loads_match_chrono() {
    let mut trace = include_str!("track-drive.csv").lines();
    for (side, load) in [600., 120.].into_iter().enumerate() {
        let mut rig = M113Track::new(side == 0, 0.055, 8.).unwrap();
        assert_eq!(rig.state().shoes.len(), 63 + side);
        for step in 1..=24 {
            let row: Vec<f64> = trace
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 44);
            assert_eq!(&row[..2], &[side as f64, step as f64]);
            let check = |i: usize, value: f64, tol: f64| {
                let expected = row[i];
                assert!(
                    (value - expected).abs() <= tol,
                    "side {side} step {step} column {i}: {value} vs {expected}"
                );
            };
            let old = rig.state().clone();
            let s = rig.step(DT, load).unwrap();
            check(2, s.time, 1e-14);
            check(3, s.contacts as f64, 0.);
            check(4, s.shaft_speed, 1e-10);
            check(5, s.angle, 1e-12);
            check(6, s.speed, 1e-10);
            check(7, s.gear_force.x, 1e-6);
            check(8, s.gear_force.z, 1e-6);
            check(9, s.gear_torque, 1e-6);
            check(10, s.chassis_force.x, 1e-6);
            check(11, s.chassis_force.z, 1e-6);
            for (k, i) in [0, 1, 4, 62 + side].into_iter().enumerate() {
                let shoe = &s.shoes[i];
                let j = 12 + 8 * k;
                check(j, shoe.frame.position.x, 1e-12);
                check(j + 1, shoe.frame.position.z, 1e-12);
                check(j + 2, shoe.velocity.x, 1e-10);
                check(j + 3, shoe.velocity.z, 1e-10);
                check(j + 4, shoe.speed, 1e-9);
                check(j + 5, shoe.contact_force.x, 1e-6);
                check(j + 6, shoe.contact_force.z, 1e-6);
                check(j + 7, shoe.tension, 2e-5);
            }
            // All pin impulses cancel around the chain. The shaft and gear
            // have opposite signs but their inertias both resist acceleration.
            let mut momentum_change = Vec3::ZERO;
            let mut net = s.gear_force;
            for (shoe, previous) in s.shoes.iter().zip(old.shoes) {
                momentum_change += (shoe.velocity - previous.velocity) * 18.02;
                net += shoe.contact_force;
            }
            assert!(net.norm() < 1e-9);
            assert!((momentum_change + s.gear_force * DT).norm() < 1e-10);
            assert!((1.283 * (s.speed - old.speed) - (s.gear_torque - load) * DT).abs() < 1e-12);
        }
        assert!(rig.state().speed < 0.);
        assert_eq!(rig.state().contacts, 6);
    }
    assert!(trace.next().is_none());
}

#[test]
fn failed_step_preserves_active_reactions_and_continuation() {
    assert!(M113Track::new(true, f64::NAN, 8.).is_none());
    assert!(M113Track::new(false, 0., f64::INFINITY).is_none());
    let mut rig = M113Track::new(true, 0.06, 8.).unwrap();
    assert!(rig.step(DT, 0.).unwrap().contacts > 0);
    let mut control = rig.clone();
    for (dt, load) in [
        (0., 0.),
        (-DT, 0.),
        (f64::NAN, 0.),
        (DT, f64::INFINITY),
        (f64::MAX, f64::MAX),
    ] {
        assert!(rig.step(dt, load).is_none());
        assert_eq!(rig.state(), control.state());
    }
    assert_eq!(
        rig.step(DT, -400.).unwrap(),
        control.step(DT, -400.).unwrap()
    );
}
