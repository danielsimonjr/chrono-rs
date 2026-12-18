//! Steering and torque distribution for Chrono's tracked drivelines.
use crate::powertrain::differential_split;

/// ChSimpleTrackDriveline drive speed and left/right sprocket torques.
/// Supply signed axle shaft speeds in rad/s, drive torque in N·m and
/// maximum differential bias ≥ 1. The drive speed is the raw shaft mean.
/// Returned sprocket torques are the negatives of the applied axle loads.
/// Positive steering reduces the left torque. Gyration allows reversal.
pub fn simple_split(
    speeds: [f64; 2],
    torque: f64,
    steering: f64,
    bias: f64,
    gyration: bool,
) -> Option<[f64; 3]> {
    if !(-1.0..=1.0).contains(&steering) {
        return None;
    }
    let [left, right] = speeds;
    let [mut tl, mut tr] = differential_split(torque, bias, left, right);
    if !tl.is_finite() || !tr.is_finite() {
        return None;
    }
    let turn = if gyration { 2. * steering } else { steering };
    if turn > 0. {
        tl *= 1. - turn;
    } else if turn < 0. {
        tr *= 1. + turn;
    }
    Some([left.midpoint(right), tl, tr])
}

/// Left/right brake clutch modulations after ChTrackDrivelineBDS steering
/// and the unit saturation applied by ChShaftsClutch::SetModulation.
pub fn brake_inputs(steering: f64, braking: f64) -> Option<[f64; 2]> {
    if !(-1.0..=1.0).contains(&steering) || !(0.0..=1.0).contains(&braking) {
        return None;
    }
    Some([
        (braking + steering.max(0.)).min(1.),
        (braking - steering.min(0.)).min(1.),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn differential_precedes_steering_and_preserves_raw_speed_sign() {
        // At 0.375 rad/s difference the bias has reached 2:1.
        assert_eq!(
            simple_split([-2., -2.375], 120., 0.25, 3., false),
            Some([-2.1875, 60., 40.])
        );
        assert_eq!(
            simple_split([-2.375, -2.], -120., -0.25, 3., false),
            Some([-2.1875, -40., -60.])
        );
        // Equal absolute speeds use Chrono's right-side tie break.
        assert_eq!(
            simple_split([-1., 1.], 120., 0., 3., false),
            Some([0., 30., 90.])
        );
    }

    #[test]
    fn gyration_reverses_the_inside_sprocket_after_half_steering() {
        let split = |turn, gyration| simple_split([4., 4.], 100., turn, 1., gyration).unwrap();
        assert_eq!(split(1., false), [4., 0., 50.]);
        assert_eq!(split(0.5, true), [4., 0., 50.]);
        assert_eq!(split(1., true), [4., -50., 50.]);
        assert_eq!(split(-1., true), [4., 50., -50.]);
    }

    #[test]
    fn brake_steering_adds_to_one_side_then_saturates() {
        assert_eq!(brake_inputs(0., 0.25), Some([0.25, 0.25]));
        assert_eq!(brake_inputs(0.5, 0.25), Some([0.75, 0.25]));
        assert_eq!(brake_inputs(-1., 0.5), Some([0.5, 1.]));
        assert_eq!(brake_inputs(1., 1.), Some([1., 1.]));
    }

    #[test]
    fn invalid_controls_speeds_and_bias_are_rejected() {
        for turn in [f64::NAN, -1.01, 1.01] {
            assert!(simple_split([0., 1.], 1., turn, 2., true).is_none());
            assert!(brake_inputs(turn, 0.).is_none());
        }
        for brake in [-0.1, 1.1, f64::NAN] {
            assert!(brake_inputs(0., brake).is_none());
        }
        assert!(simple_split([0., 0.], 1., 0., 0.5, false).is_none());
        assert!(simple_split([0., f64::NAN], 1., 0., 2., false).is_none());
        assert!(simple_split([0., 0.], f64::INFINITY, 0., 2., false).is_none());
    }
}
