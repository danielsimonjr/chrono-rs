//! Reversed loading of ChShaftsGear, both fixed/free and free/free.
use chrono_rs::{
    gear,
    shaft::{GearPair, Link, Shaft},
};

fn shafts(free: bool) -> [Shaft; 2] {
    let a = Shaft {
        inertia: 100.,
        angle: if free { 0.25 } else { 0. },
        speed: 0.,
        torque: 0.,
        fixed: !free,
    };
    let b = Shaft {
        inertia: 314.,
        angle: if free { -0.125 } else { 0. },
        fixed: false,
        ..a
    };
    [a, b]
}

#[test]
fn test_four_reversal_and_damped_pair_match_chrono() {
    let stiffness = gear::analyze(4., 2., 1000., 20f64.to_radians(), 10f64.to_radians(), 1e6)
        .unwrap()
        .torsional_stiffness;
    let mut rows = include_str!("shaft-gear.csv").lines();
    for free in [false, true] {
        let mut pair = GearPair::new(
            shafts(free),
            -2.,
            stiffness,
            if free { 1500. } else { 0. },
            -0.2,
        )
        .unwrap()
        .with_history([0.; 2], if free { 0. } else { 1000. })
        .unwrap();
        for step in 0..=80 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 15);
            assert_eq!(row[0], f64::from(u8::from(free)));
            assert_eq!(row[1], f64::from(step));
            assert_eq!(row[4], if step <= 40 { 1000. } else { -1000. });
            if step > 0 {
                let before = pair.state().torques;
                pair.step(row[2], [row[3], row[4]]).unwrap();
                for (i, s) in pair.shafts().iter().enumerate() {
                    if !s.fixed {
                        let net = s.torque + 0.8 * pair.state().torques[i] + 0.2 * before[i];
                        assert!((net - s.inertia * pair.acceleration()[i]).abs() < 1e-8);
                    }
                }
            }
            let [a, b] = *pair.shafts();
            let [aa, ab] = pair.acceleration();
            let [ra, rb] = pair.reactions();
            let state = pair.state();
            let values = [
                a.angle,
                a.speed,
                aa,
                b.angle,
                b.speed,
                ab,
                -state.slip,
                state.tangential_force(2.).unwrap(),
                ra,
                rb,
            ];
            for (i, (&value, &expected)) in values.iter().zip(&row[5..]).enumerate() {
                let tol = match i {
                    2 | 5 => 1e-10,
                    7.. => 1e-8,
                    _ => 1e-12,
                };
                assert!(
                    (value - expected).abs() < tol,
                    "free={free} step={step} field={i}: {value} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn tooth_power_and_state_validation() {
    let mut s = shafts(true);
    let link = Link::compliant_gear(0, 1, -2., 200., 4., &s).unwrap();
    s[0].angle += 0.125;
    s[1].speed = 0.5;
    let load = link.compliant_gear_state(&s).unwrap();
    assert_eq!(load.slip, 0.25);
    assert_eq!(load.rate, 0.5);
    assert_eq!(load.torques, [-104., -52.]);
    assert_eq!(load.energy, 6.25);
    assert_eq!(load.loss_power, 1.);
    assert!(load.tangential_force(0.).is_none());
    assert!(load.tangential_force(f64::INFINITY).is_none());
    assert!(link.compliant_gear_state(&s[..1]).is_none());
    let make = |alpha| GearPair::new(shafts(false), -2., 100., 0., alpha);
    assert!(make(-0.34).is_none());
    assert!(make(0.1).is_none());
    assert!(make(f64::NAN).is_none());
    assert!(make(0.).unwrap().with_history([1., 0.], 0.).is_none());
    let mut pair = make(0.).unwrap();
    let mut control = pair.clone();
    for (h, torque) in [(0., 2.), (f64::MAX, 2.), (1., f64::NAN)] {
        assert!(pair.step(h, [0., torque]).is_none());
    }
    for p in [&mut pair, &mut control] {
        p.step(0.125, [0., 10.]).unwrap();
    }
    assert_eq!(pair.shafts(), control.shafts());
    assert_eq!(pair.state(), control.state());
    assert_eq!(pair.reactions(), control.reactions());
}
