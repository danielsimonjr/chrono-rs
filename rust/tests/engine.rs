//! Explicit crank/block torques following ChShaftsThermalEngine.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    converter::Converter,
    engine::Engine,
    Link, Shaft,
};

const DT: f64 = 0.125;

fn shaft(inertia: f64, speed: f64) -> Shaft {
    Shaft {
        inertia,
        speed,
        torque: 0.,
        angle: 0.,
        fixed: false,
    }
}

fn engine() -> Engine {
    Engine {
        shafts: [0, 1],
        torque: vec![[-16., -32.], [0., 32.], [16., 96.]],
        losses: vec![[-16., 16.], [16., -16.]],
        throttle: 0.5,
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn relative_speed_indexes_signed_maps_and_only_drive_torque_scales_with_throttle() {
    let mut shafts = [shaft(4., 10.), shaft(2., 2.)];
    let mut motor = engine();
    for throttle in [0., 0.5, 1.] {
        motor.throttle = throttle;
        let sample = motor.evaluate(&shafts).unwrap();
        close(sample.speed, 8.);
        close(sample.drive, throttle * 64.);
        close(sample.loss, -8.);
        close(sample.torque, throttle * 64. - 8.);
        assert!(!sample.backward);
    }
    // A forward-moving crank can still be running backward relative to
    // the block. Signed drive and loss values must both be retained.
    shafts[1].speed = 22.;
    motor.throttle = 0.5;
    let reverse = motor.evaluate(&shafts).unwrap();
    assert!(reverse.backward);
    close(reverse.speed, -12.);
    close(reverse.drive, -8.);
    close(reverse.loss, 12.);
    close(reverse.torque, 4.);
    motor.losses.clear();
    let bare = motor.evaluate(&shafts).unwrap();
    close(bare.loss, 0.);
    close(bare.torque, -8.);
}

#[test]
fn free_block_receives_equal_and_opposite_impulse_without_persistent_load_changes() {
    let mut train = Train {
        shafts: vec![shaft(4., 10.), shaft(2., 2.)],
        engines: vec![engine()],
        ..Train::default()
    };
    train.step(DT).unwrap();
    let (a, b) = (train.shafts[0], train.shafts[1]);
    close(a.speed, 10. + 24. * DT / 4.);
    close(b.speed, 2. - 24. * DT / 2.);
    close(a.angle, a.speed * DT);
    close(b.angle, b.speed * DT);
    close(a.inertia * a.speed + b.inertia * b.speed, 44.);
    assert_eq!((a.torque, b.torque), (0., 0.));
    assert!(train.reactions.is_empty());
    train.engines[0].throttle = 0.;
    train.step(DT).unwrap();
    // The next explicit evaluation uses the updated relative speed.
    let loss = -(a.speed - b.speed);
    close(train.shafts[0].speed, a.speed + loss * DT / 4.);
    close(train.shafts[1].speed, b.speed - loss * DT / 2.);
}

fn mixed() -> Train {
    let mut train = Train {
        shafts: vec![shaft(4., 8.), shaft(1., 0.), shaft(2., 4.), shaft(1., -8.)],
        engines: vec![engine()],
        converters: vec![Converter {
            shafts: [0, 2, 1],
            capacity: vec![[0., 2.]],
            torque_ratio: vec![[0., 2.]],
        }],
        links: vec![Link::Gear {
            a: 2,
            b: 3,
            ratio: -2.,
        }],
        ..Train::default()
    };
    train.shafts[0].torque = 4.;
    train.shafts[1].fixed = true;
    train.shafts[2].torque = -2.;
    train
}

#[test]
fn engine_converter_and_gear_share_pre_step_speeds_and_replay_from_checkpoint() {
    let mut train = mixed();
    train.step(DT).unwrap();
    // Engine +24, pump -16 and applied +4 yield 3 rad/s^2 on the
    // crank. The turbine drives a reflected inertia of 6 with 30 Nm.
    for (s, speed) in train
        .shafts
        .iter()
        .zip([8. + 3. * DT, 0., 4. + 5. * DT, -8. - 10. * DT])
    {
        close(s.speed, speed);
    }
    close(train.reactions[0], 10.);
    let bytes = save_train(&train).unwrap();
    let mut replay = load(&bytes).unwrap();
    assert_eq!(replay.engines.len(), 1);
    assert_eq!(replay.engines[0].shafts, [0, 1]);
    assert_eq!(replay.engines[0].torque, train.engines[0].torque);
    assert_eq!(replay.engines[0].losses, train.engines[0].losses);
    assert_eq!(replay.engines[0].throttle, 0.5);
    for throttle in [0.75, 0., 1.] {
        for model in [&mut train, &mut replay] {
            model.engines[0].throttle = throttle;
            model.step(DT).unwrap();
            assert_eq!(model.shafts[0].torque, 4.);
            assert_eq!(model.shafts[2].torque, -2.);
        }
        assert_eq!(train.shafts, replay.shafts);
        assert_eq!(train.reactions, replay.reactions);
    }
}

#[test]
fn bad_engine_maps_and_failed_integrations_do_not_change_the_train() {
    let mut train = mixed();
    train.step(DT).unwrap();
    let saved = save_train(&train).unwrap();
    for bad in [
        Engine {
            shafts: [0, 0],
            ..engine()
        },
        Engine {
            shafts: [0, 4],
            ..engine()
        },
        Engine {
            torque: vec![],
            ..engine()
        },
        Engine {
            torque: vec![[0., 3.], [0., 1.]],
            ..engine()
        },
        Engine {
            losses: vec![[1., 0.], [0., 1.]],
            ..engine()
        },
        Engine {
            losses: vec![[0., f64::INFINITY]],
            ..engine()
        },
        Engine {
            throttle: -0.1,
            ..engine()
        },
        Engine {
            throttle: 1.1,
            ..engine()
        },
        Engine {
            throttle: f64::NAN,
            ..engine()
        },
    ] {
        assert!(bad.evaluate(&train.shafts).is_none());
        train.engines.push(bad);
        assert!(train.step(DT).is_err());
        train.engines.pop();
        assert_eq!(save_train(&train).unwrap(), saved);
    }
    // Overflow during angle integration, after computing all drive loads.
    train.shafts.push(Shaft {
        angle: f64::MAX,
        ..shaft(1., f64::MAX)
    });
    assert!(train.step(DT).is_err());
    train.shafts.pop();
    assert_eq!(save_train(&train).unwrap(), saved);
}
