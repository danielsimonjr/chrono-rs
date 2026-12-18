//! Two-port shaft motors with speed, angle and torque targets.
use chrono_rs::shaft::{step, Link, MotorMode, Shaft};
use std::f64::consts::TAU;

const DT: f64 = 0.125;

fn shaft(inertia: f64) -> Shaft {
    Shaft {
        inertia,
        speed: 0.,
        angle: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn speed_motor_changes_relative_speed_without_changing_total_momentum() {
    let mut shafts = [shaft(2.), shaft(3.)];
    shafts[0].speed = 1.;
    shafts[1].speed = -1.;
    let mut motor = Link::motor(0, 1, MotorMode::Speed, 7., None, &shafts).unwrap();
    // Effective inverse inertia 1/2 + 1/3 needs an impulse of 6
    // to move the relative speed from 2 to 7 rad/s.
    close(step(&mut shafts, &[motor], DT).unwrap()[0], 48.);
    close(shafts[0].speed, 4.);
    close(shafts[1].speed, -3.);
    assert!(motor.set_motor_target(-3.));
    assert!(!motor.set_motor_target(f64::NAN));
    close(step(&mut shafts, &[motor], DT).unwrap()[0], -96.);
    close(shafts[0].speed - shafts[1].speed, -3.);
    close(2. * shafts[0].speed + 3. * shafts[1].speed, -1.);
    close(step(&mut shafts, &[motor], DT).unwrap()[0], 0.);
}

#[test]
fn position_motor_tracks_unwrapped_end_of_step_angle_and_then_holds() {
    let mut shafts = [shaft(2.), shaft(3.)];
    shafts[0].angle = 4. * TAU + 0.25;
    shafts[1].angle = -TAU;
    let target = 3. * TAU + 1.25;
    let mut motor = Link::motor(0, 1, MotorMode::Position, target, None, &shafts).unwrap();
    let speed = (1. - 2. * TAU) / DT;
    let torque = speed / (DT * (0.5 + 1. / 3.));
    close(step(&mut shafts, &[motor], DT).unwrap()[0], torque);
    close(shafts[0].angle - shafts[1].angle, target);
    close(shafts[0].speed - shafts[1].speed, speed);
    // The second step brakes the relative motion to remain on target.
    close(step(&mut shafts, &[motor], DT).unwrap()[0], -torque);
    close(shafts[0].speed, 0.);
    close(shafts[1].speed, 0.);
    assert!(motor.set_motor_target(target + TAU));
    step(&mut shafts, &[motor], DT).unwrap();
    close(shafts[0].angle - shafts[1].angle, target + TAU);
}

#[test]
fn torque_mode_applies_opposite_torques_and_preserves_external_loads() {
    let mut shafts = [shaft(2.), shaft(3.)];
    shafts[0].torque = 2.;
    shafts[1].torque = -3.;
    let mut motor = Link::motor(0, 1, MotorMode::Torque, 30., Some(6.), &shafts).unwrap();
    close(step(&mut shafts, &[motor], DT).unwrap()[0], 6.);
    close(shafts[0].speed, 4. * DT);
    close(shafts[1].speed, -3. * DT);
    assert!(motor.set_motor_target(-3.));
    close(step(&mut shafts, &[motor], DT).unwrap()[0], -3.);
    close(shafts[0].speed, 3.5 * DT);
    close(shafts[1].speed, -3. * DT);
    assert_eq!([shafts[0].torque, shafts[1].torque], [2., -3.]);
}

#[test]
fn saturated_motors_drive_a_reversing_gear_against_reflected_inertia() {
    for mode in [MotorMode::Speed, MotorMode::Position, MotorMode::Torque] {
        let mut shafts = [shaft(2.), shaft(1.), shaft(1.)];
        shafts[2].fixed = true;
        let mut links = [
            Link::Gear {
                a: 0,
                b: 1,
                ratio: -2.,
            },
            Link::motor(0, 2, mode, 24., Some(18.), &shafts).unwrap(),
        ];
        // Reflected inertia is 2 + 4*1 = 6. A saturated motor accelerates
        // the input at 3 rad/s² and the gear output at -6 rad/s².
        let reactions = step(&mut shafts, &links, DT).unwrap();
        close(reactions[0], 6.);
        close(reactions[1], 18.);
        close(shafts[0].speed, 3. * DT);
        close(shafts[1].speed, -6. * DT);
        assert!(links[1].set_motor_target(-24.));
        let reverse = step(&mut shafts, &links, DT).unwrap();
        close(reverse[0], -6.);
        close(reverse[1], -18.);
        close(shafts[0].speed, 0.);
        close(shafts[1].speed, 0.);
    }
}

#[test]
fn zero_limit_and_rejected_settings_or_steps_do_not_inject_motion() {
    let mut shafts = [shaft(1.), shaft(1.)];
    for mode in [MotorMode::Speed, MotorMode::Position, MotorMode::Torque] {
        let disabled = Link::motor(0, 1, mode, 1., Some(0.), &shafts).unwrap();
        close(step(&mut shafts, &[disabled], DT).unwrap()[0], 0.);
        assert_eq!(shafts, [shaft(1.); 2]);
        for (a, b, target, limit) in [
            (0, 0, 1., None),
            (0, 2, 1., None),
            (0, 1, f64::INFINITY, None),
            (0, 1, 1., Some(-1.)),
            (0, 1, 1., Some(f64::NAN)),
        ] {
            assert!(Link::motor(a, b, mode, target, limit, &shafts).is_none());
        }
    }
    let motor = Link::motor(0, 1, MotorMode::Torque, 16., None, &shafts).unwrap();
    let mut gear = Link::Gear {
        a: 0,
        b: 1,
        ratio: 2.,
    };
    assert!(!gear.set_motor_target(12.));
    let mut train = [
        shafts[0],
        shafts[1],
        Shaft {
            angle: f64::MAX,
            speed: f64::MAX,
            ..shaft(1.)
        },
    ];
    let before = train;
    assert!(step(&mut train, &[motor], DT).is_err());
    assert_eq!(train, before);
    train[2] = shaft(1.);
    close(step(&mut train, &[motor], DT).unwrap()[0], 16.);
    close(train[0].speed, 2.);
    close(train[1].speed, -2.);
}
