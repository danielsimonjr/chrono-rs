//! GetMotorNumTurns and GetMotorAngleWrapped of ChLinkMotorRotation against a compiled ChLinkMotorRotationAngle that turns
//! through -9 to 9 rad (src/tests/rust/motor-angle-parts.sh), and the spindle and guide type strings. The turn count and
//! the compiled wrapped angle (an fmod) are exact functions of GetMotorAngle: compared exactly. The documented wrapped
//! angle differs from the compiled one by whole turns and lies in [-pi, pi].
use chrono_rs::{
    coupled::{Guide, Spindle},
    joints::{motor_angle_wrapped, motor_num_turns},
};
use std::f64::consts::{PI, TAU};

#[test]
fn turns_and_wrapped_angle_match_the_compiled_motor() {
    let rows: Vec<Vec<f64>> = include_str!("motor-angle-parts.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 121);
    let mut beyond_pi = 0;
    for row in &rows {
        let (angle, turns, compiled) = (row[1], row[2], row[3]);
        assert_eq!(f64::from(motor_num_turns(angle).unwrap()), turns, "{row:?}");
        assert_eq!(
            motor_angle_wrapped(angle, true).unwrap(),
            compiled,
            "{row:?}"
        );
        let wrapped = motor_angle_wrapped(angle, false).unwrap();
        assert!((-PI..=PI).contains(&wrapped), "{row:?}");
        let whole = (compiled - wrapped) / TAU;
        assert!(
            (whole - whole.round()).abs() < 1e-12 && whole.round().abs() <= 1.,
            "{row:?}"
        );
        beyond_pi += usize::from(compiled.abs() > PI);
    }
    // The compiled class leaves the documented range on part of the sweep.
    assert!(beyond_pi > 20, "{beyond_pi}");
    assert_eq!(motor_angle_wrapped(4.5, false), Some(4.5 - TAU));
    assert_eq!(motor_angle_wrapped(-4.5, false), Some(TAU - 4.5));
    assert_eq!(motor_angle_wrapped(-4.5, true), Some(-4.5));
    // An angle inside the range, its ends included, keeps every bit; only whole turns are taken off.
    for angle in [-PI, -1., -1e-9, -1e-20, 0., 1e-20, 0.3, PI] {
        assert_eq!(motor_angle_wrapped(angle, false), Some(angle));
    }
    // The counts at the ends of the C++ int, and one turn past them.
    let turns = |n: f64| motor_num_turns((n + 0.5) * TAU);
    assert_eq!(turns(f64::from(i32::MAX)), Some(i32::MAX));
    assert_eq!(turns(f64::from(i32::MIN)), Some(i32::MIN));
    assert_eq!(turns(f64::from(i32::MAX) + 1.), None);
    assert_eq!(turns(f64::from(i32::MIN) - 1.), None);
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(motor_num_turns(bad).is_none() && motor_angle_wrapped(bad, true).is_none());
    }
    assert!(motor_num_turns(TAU * 3e9).is_none());
    assert_eq!(motor_num_turns(-1e-9), Some(-1));
}

// GetSpindleTypeString (ChLinkMotorRotation.cpp:109-122) and GetGuideTypeString (ChLinkMotorLinear.cpp:92-103).
#[test]
fn type_strings_are_those_of_the_compiled_classes() {
    let spindles = [
        Spindle::Free,
        Spindle::Revolute,
        Spindle::Cylindrical,
        Spindle::Oldham,
    ]
    .map(Spindle::type_string);
    assert_eq!(spindles, ["free", "revolute", "cylindrical", "oldham"]);
    assert_eq!(
        Guide::ALL.map(Guide::type_string),
        ["free", "prismatic", "spherical"]
    );
}
