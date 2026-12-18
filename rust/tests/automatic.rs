//! Shaft-based automatic transmission state and gear reactions.
use chrono_rs::shaft::{
    automatic::Automatic,
    checkpoint::{load, save_train, Train},
    Shaft,
};

const DT: f64 = 0.125;

fn fixture() -> Train {
    let shaft = |inertia| Shaft {
        inertia,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    };
    let mut train = Train {
        shafts: vec![shaft(2.), shaft(1.), shaft(1.)],
        transmissions: vec![Automatic {
            shafts: [0, 1, 2],
            forward: vec![0.5, 0.75, 1.],
            reverse: -0.5,
            downshift: 4.,
            upshift: 10.,
            latency: 2. * DT,
            gear: 1,
            automatic: true,
            elapsed: 0.,
            output_torque: 0.,
        }],
        ..Train::default()
    };
    train.shafts[2].fixed = true;
    train
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} vs {expected}");
}

#[test]
fn moving_block_participates_in_the_gear_equation_and_torque_balance() {
    let mut train = fixture();
    train.shafts[2].fixed = false;
    train.shafts[0].speed = 10.;
    train.shafts[1].speed = 6.;
    train.shafts[2].speed = 2.;
    train.shafts[0].torque = 22.;
    train.step(DT).unwrap();
    // J=[0.5,-1,0.5] gives a -4 Nm multiplier, hence port torques
    // [-2,4,-2]. Including the engine torque gives accelerations [10,4,-2].
    let s = &train.shafts;
    close(s[0].speed, 10. + 10. * DT);
    close(s[1].speed, 6. + 4. * DT);
    close(s[2].speed, 2. - 2. * DT);
    close(s[1].speed - s[2].speed, 0.5 * (s[0].speed - s[2].speed));
    close(train.transmissions[0].output_torque, 4.);
    close(2. * s[0].speed + s[1].speed + s[2].speed, 28. + 22. * DT);
    assert!(train.reactions.is_empty());
}

#[test]
fn automatic_shift_uses_pre_step_signed_speed_strict_thresholds_and_latency() {
    let mut train = fixture();
    // Each input is imposed before a step. An eligible shift must apply
    // the new ratio immediately, even if the constraint then slows the input.
    for (speed, gear, elapsed) in [
        (12., 1, DT),
        (12., 1, 2. * DT),
        (10., 1, 3. * DT),
        (12., 2, DT),
        (12., 2, 2. * DT),
        (12., 3, DT),
        (0., 3, 2. * DT),
        (4., 3, 3. * DT),
        (-12., 2, DT),
        (-12., 2, 2. * DT),
        (-12., 1, DT),
    ] {
        train.shafts[0].speed = speed;
        train.shafts[1].speed = 0.;
        train.step(DT).unwrap();
        let t = &train.transmissions[0];
        assert_eq!(t.gear, gear);
        close(t.elapsed, elapsed);
        let ratio = t.forward[gear as usize - 1];
        close(train.shafts[1].speed, ratio * train.shafts[0].speed);
        close(t.output_torque, train.shafts[1].speed / DT);
    }
}

#[test]
fn reverse_and_neutral_are_not_automatically_shifted() {
    let mut train = fixture();
    assert!(train.transmissions[0].select(-1, true));
    train.shafts[0].torque = 18.;
    // Effective inertia 2+0.5², output acceleration -4 rad/s².
    for _ in 0..12 {
        train.step(DT).unwrap();
        assert_eq!(train.transmissions[0].gear, -1);
        close(train.transmissions[0].output_torque, -4.);
    }
    close(train.shafts[0].speed, 12.);
    close(train.shafts[1].speed, -6.);
    assert!(train.transmissions[0].select(0, true));
    for _ in 0..4 {
        train.step(DT).unwrap();
        assert_eq!(train.transmissions[0].gear, 0);
        close(train.transmissions[0].output_torque, 0.);
    }
    close(train.shafts[0].speed, 12. + 4. * DT * 9.);
    close(train.shafts[1].speed, -6.);
    assert!(train.transmissions[0].select(1, false));
    for _ in 0..5 {
        train.step(DT).unwrap();
        assert_eq!(train.transmissions[0].gear, 1);
        close(train.shafts[1].speed, 0.5 * train.shafts[0].speed);
    }
}

#[test]
fn failed_shift_preserves_gear_elapsed_time_reaction_and_checkpoint_replay() {
    let mut train = fixture();
    train.shafts[0].speed = 12.;
    train.step(DT).unwrap();
    train.shafts[0].speed = 14.;
    train.step(DT).unwrap();
    assert!(train.transmissions[0].output_torque > 0.);
    train.shafts[0].speed = 16.;
    let before = save_train(&train).unwrap();
    let mut replay = load(&before).unwrap();
    // Overflow in a separate shaft occurs after the trial gear decision.
    train.shafts.push(Shaft {
        angle: f64::MAX,
        speed: f64::MAX,
        ..train.shafts[0]
    });
    assert!(train.step(DT).is_err());
    train.shafts.pop();
    assert_eq!(save_train(&train).unwrap(), before);
    train.step(DT).unwrap();
    replay.step(DT).unwrap();
    assert_eq!(train.transmissions[0].gear, 2);
    close(train.transmissions[0].elapsed, DT);
    assert_eq!(save_train(&train).unwrap(), save_train(&replay).unwrap());
}

#[test]
fn invalid_selections_and_malformed_transmissions_leave_the_train_unchanged() {
    let mut train = fixture();
    let saved = save_train(&train).unwrap();
    for gear in [-2, 4, i32::MAX] {
        assert!(!train.transmissions[0].select(gear, false));
        assert_eq!(save_train(&train).unwrap(), saved);
    }
    let valid = train.transmissions[0].clone();
    for invalid in [
        Automatic {
            shafts: [0, 0, 2],
            ..valid.clone()
        },
        Automatic {
            shafts: [0, 1, 3],
            ..valid.clone()
        },
        Automatic {
            forward: Vec::new(),
            ..valid.clone()
        },
        Automatic {
            forward: vec![0.],
            ..valid.clone()
        },
        Automatic {
            latency: -DT,
            ..valid.clone()
        },
        Automatic {
            elapsed: f64::NAN,
            ..valid.clone()
        },
        Automatic {
            upshift: 1.,
            ..valid.clone()
        },
    ] {
        train.transmissions.push(invalid);
        assert!(train.step(DT).is_err());
        train.transmissions.pop();
        assert_eq!(save_train(&train).unwrap(), saved);
    }
}

#[test]
fn neutral_box_does_not_consume_another_transmissions_reaction() {
    let mut train = fixture();
    let mut reverse = train.transmissions[0].clone();
    reverse.shafts = [3, 4, 2];
    assert!(reverse.select(-1, false));
    train.transmissions.push(reverse);
    let mut neutral = train.transmissions[0].clone();
    assert!(neutral.select(0, false));
    train.transmissions.insert(1, neutral);
    train.shafts.extend_from_within(0..2);
    train.shafts[0].torque = 9.;
    train.shafts[3].torque = 18.;
    // Keep an ordinary link in the train to verify that its reaction
    // retains its index across steps with temporary transmission rows.
    train.links.push(chrono_rs::shaft::Link::Clutch {
        a: 0,
        b: 3,
        capacity: 5.,
        modulation: 0.,
    });
    for _ in 0..2 {
        train.step(DT).unwrap();
        assert_eq!(train.links.len(), 1);
        assert_eq!(train.reactions, [0.]);
        close(train.transmissions[0].output_torque, 2.);
        close(train.transmissions[1].output_torque, 0.);
        close(train.transmissions[2].output_torque, -4.);
    }
}
