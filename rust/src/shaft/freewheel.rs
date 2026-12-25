//! Ratchet history and tooth grid following ChShaftsFreewheel.
use super::{Link, Shaft};
use std::f64::consts::TAU;

/// The queries of ChShaftsFreewheel at the current shaft angles. The train solves the freewheel as a one-sided row of a
/// variational inequality, the case in which the C++ class has no engaged or free state: `IsEngaged` and the private
/// `IsFree` are false there, as here.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreewheelState {
    /// `GetRatchetingStep`: the angular step between teeth in rad, zero in jamming mode.
    pub ratcheting_step: f64,
    /// `IsModeJamming`: a sprag clutch without backlash (pitch zero).
    pub jamming: bool,
    /// `IsModeRatcheting`: the opposite of `jamming`.
    pub ratcheting: bool,
    /// `IsFreeForward`: shaft A turns freely forward relative to shaft B.
    pub free_forward: bool,
    /// `GetPhase`: the angle of the first tooth relative to zero rotation of shaft A, in rad.
    pub phase: f64,
    /// `GetMaxReachedRelativeRotation`: the largest relative rotation reached (the smallest if free backward), in rad.
    pub max_reached: f64,
    /// `GetConstraintViolation`: the relative rotation past the last tooth passed, on the side that the freewheel blocks
    /// (zero when free and in jamming mode), in rad.
    pub violation: f64,
    /// `GetCurrentTeethVane`: the index of the last tooth passed, counted from the phase; zero in jamming mode.
    pub teeth_vane: f64,
    /// `IsEngaged`: false, as in C++ with a VI solver.
    pub engaged: bool,
    /// The private `IsFree`: false, as in C++ with a VI solver.
    pub free: bool,
}

impl FreewheelState {
    /// `GetNumConstraintsBilateral`: the one row of the freewheel, which C++ counts as bilateral although its reaction is
    /// boxed to one sign.
    pub const BILATERAL_CONSTRAINTS: usize = 1;

    /// `GetReaction1` and `GetReaction2` for the reaction `reaction` of the link in the train (the torque on shaft A).
    pub fn reactions(reaction: f64) -> [f64; 2] {
        [reaction, -reaction]
    }
}

/// `SetRatchetingModeTeeth`: the step `2 pi / teeth` of a ratchet with `teeth` teeth, for a positive count.
pub fn ratcheting_step(teeth: u32) -> Option<f64> {
    (teeth > 0).then(|| TAU / f64::from(teeth))
}

impl Link {
    /// The queries of a freewheel at the current shaft angles; None for another link or an invalid state.
    pub fn freewheel_query(self, shafts: &[Shaft]) -> Option<FreewheelState> {
        let Self::Freewheel {
            a,
            b,
            forward,
            pitch,
            phase,
            ..
        } = self
        else {
            return None;
        };
        let (max_reached, gap) = self.freewheel_state(shafts)?;
        let jamming = pitch == 0.;
        let dir = if forward { 1. } else { -1. };
        // The last tooth passed is the relative rotation minus the gap; count it from the phase.
        let teeth_vane = if jamming {
            0.
        } else {
            let relative = shafts.get(a)?.angle - shafts.get(b)?.angle;
            ((relative - gap - phase) / pitch).round()
        };
        Some(FreewheelState {
            ratcheting_step: pitch,
            jamming,
            ratcheting: !jamming,
            free_forward: forward,
            phase,
            max_reached,
            violation: if jamming {
                0.
            } else {
                // Adding zero gives +0 for a free backward wheel, as std::max does.
                dir * (dir * gap).min(0.) + 0.
            },
            teeth_vane: teeth_vane + 0.,
            engaged: false,
            free: false,
        })
    }
}

pub(super) fn valid(pitch: f64, phase: f64, record: Option<f64>) -> bool {
    (pitch == 0. || (pitch > 0. && pitch.is_normal()))
        && phase.is_finite()
        && record.is_none_or(f64::is_finite)
}

/// Return the furthest relative angle reached and the signed displacement
/// from the last tooth. Penetration has the opposite sign to free motion.
pub(super) fn evaluate(link: Link, relative: f64) -> Option<(f64, f64)> {
    let Link::Freewheel {
        forward,
        pitch,
        phase,
        record,
        compiled_quirks,
        ..
    } = link
    else {
        return None;
    };
    if !relative.is_finite() || !valid(pitch, phase, record) {
        return None;
    }
    let previous = record.unwrap_or(relative);
    let reached = if forward {
        previous.max(relative)
    } else {
        previous.min(relative)
    };
    if pitch == 0. {
        return Some((reached, 0.));
    }
    if compiled_quirks {
        let tooth = if forward {
            phase + pitch * ((reached - phase) / pitch).floor()
        } else {
            phase - pitch * ((phase - reached) / pitch).floor()
        };
        let gap = relative - tooth;
        return gap.is_finite().then_some((reached, gap));
    }

    // Reduce both angles before subtracting. This keeps the difference
    // representable even for opposite, very large angles, and avoids a
    // potentially overflowing tooth index for fine pitches.
    let centered = |angle: f64| {
        let r = angle % pitch;
        if r > pitch * 0.5 {
            r - pitch
        } else if r < -pitch * 0.5 {
            r + pitch
        } else {
            r
        }
    };
    let dir = if forward { 1. } else { -1. };
    let mut backlash = (dir * (centered(reached) - centered(phase))).rem_euclid(pitch);
    // Avoid losing an entire tooth if a computed boundary falls a few
    // ulps short. Cap the tolerance so it cannot swallow real backlash.
    let tolerance =
        (8. * f64::EPSILON * reached.abs().max(phase.abs()).max(pitch)).min(1e-8 * pitch);
    if backlash <= tolerance || pitch - backlash <= tolerance {
        backlash = 0.;
    }
    let gap = (relative - reached) + dir * backlash;
    gap.is_finite().then_some((reached, gap))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ratchet(forward: bool, pitch: f64, phase: f64, record: Option<f64>) -> Link {
        Link::Freewheel {
            a: 0,
            b: 1,
            forward,
            pitch,
            phase,
            record,
            compiled_quirks: false,
        }
    }

    #[test]
    fn first_sample_and_reversal_use_the_last_passed_tooth() {
        for dir in [1., -1.] {
            let wheel = |record| ratchet(dir > 0., 0.5, dir * 0.125, record);
            // Start below phase, so the tooth index is negative.
            assert_eq!(
                evaluate(wheel(None), -dir * 0.25),
                Some((-dir * 0.25, dir * 0.125))
            );
            let old = wheel(Some(dir * 1.375));
            assert_eq!(evaluate(old, dir * 1.25), Some((dir * 1.375, dir * 0.125)));
            assert_eq!(evaluate(old, dir * 1.0), Some((dir * 1.375, -dir * 0.125)));
            assert_eq!(evaluate(old, dir * 2.25), Some((dir * 2.25, dir * 0.125)));
        }
    }

    #[test]
    fn near_boundary_roundoff_does_not_add_a_tooth_of_backlash() {
        for dir in [1., -1.] {
            let link = ratchet(dir > 0., 0.1, dir * 0.1, None);
            assert_eq!(evaluate(link, dir * 0.3), Some((dir * 0.3, 0.)));
            let (_, gap) = evaluate(link, dir * (0.3 - 1e-9)).unwrap();
            assert!((gap - dir * (0.1 - 1e-9)).abs() < 1e-15);
        }
        // Even an unrepresentable tooth index can have a finite gap.
        let tiny = ratchet(true, f64::MIN_POSITIVE, 0., None);
        assert_eq!(evaluate(tiny, f64::MAX), Some((f64::MAX, 0.)));
    }

    // The snap onto a tooth has a width of 8 epsilon times the largest of the record, the phase and the pitch, and never
    // more than 1e-8 of the pitch. A record inside it counts the tooth as reached; one outside it does not.
    #[test]
    fn the_snap_onto_a_tooth_ends_at_its_tolerance() {
        for dir in [1., -1.] {
            // Tooth 4 rad, pitch 0.5: the tolerance is 32 epsilon, and the numbers just below 4 are 2 epsilon apart.
            let wheel = ratchet(dir > 0., 0.5, 0., None);
            for (below, gap) in [(15., 0.), (17., 0.5 - 34. * f64::EPSILON)] {
                let record = 4. - below * 2. * f64::EPSILON;
                assert_eq!(
                    evaluate(wheel, dir * record),
                    Some((dir * record, dir * gap))
                );
            }
            // Past the tooth they are 4 epsilon apart.
            for (above, gap) in [(8., 0.), (9., 36. * f64::EPSILON)] {
                let record = 4. + above * 4. * f64::EPSILON;
                assert_eq!(
                    evaluate(wheel, dir * record),
                    Some((dir * record, dir * gap))
                );
            }
            // At 2^20 rad with a pitch of 2^-7 rad, 8 epsilon of the record is 1.9e-9 rad and the cap is 7.8e-11 rad;
            // the numbers are 2^-32 = 2.3e-10 rad apart, so the next number is outside the cap.
            let fine = ratchet(dir > 0., 0.0078125, 0., None);
            let (tooth, next) = (1048576., 1048576. + 2f64.powi(-32));
            assert_eq!(evaluate(fine, dir * tooth), Some((dir * tooth, 0.)));
            assert_eq!(
                evaluate(fine, dir * next),
                Some((dir * next, dir * 2f64.powi(-32)))
            );
        }
    }

    // GetLastTooth of the compiled class (ChShaftsFreewheel.cpp:123): (0.3 - 0.1) / 0.1 rounds below 2.
    #[test]
    fn the_compiled_floor_loses_a_tooth_that_the_default_keeps() {
        for dir in [1., -1.] {
            let shafts = [0.3 * dir, 0.].map(|angle| Shaft {
                angle,
                ..Shaft::default()
            });
            let (forward, phase) = (dir > 0., 0.1 * dir);
            let default = Link::freewheel(0, 1, forward, 0.1, phase, &shafts).unwrap();
            let compiled = Link::freewheel_compiled(0, 1, forward, 0.1, phase, &shafts).unwrap();
            let teeth = |link: Link| link.freewheel_query(&shafts).unwrap().teeth_vane;
            assert_eq!((teeth(default), teeth(compiled)), (2. * dir, dir));
            assert_eq!(default.freewheel_state(&shafts), Some((0.3 * dir, 0.)));
            let (record, gap) = compiled.freewheel_state(&shafts).unwrap();
            assert!(record == 0.3 * dir && (gap - 0.1 * dir).abs() < 1e-15);
        }
    }

    // std::min and std::max of the compiled GetConstraintViolation give +0 for a wheel that runs free.
    #[test]
    fn a_free_wheel_has_a_violation_of_plus_zero() {
        for dir in [1., -1.] {
            let shafts = [0.03 * dir, 0.].map(|angle| Shaft {
                angle,
                ..Shaft::default()
            });
            let wheel = Link::freewheel(0, 1, dir > 0., 0.1, 0., &shafts).unwrap();
            let violation = wheel.freewheel_query(&shafts).unwrap().violation;
            assert_eq!(violation.to_bits(), 0f64.to_bits());
        }
    }

    #[test]
    fn jamming_has_no_gap_and_invalid_parameters_fail() {
        assert_eq!(
            evaluate(ratchet(true, 0., 0.2, Some(4.)), 3.),
            Some((4., 0.))
        );
        assert_eq!(
            evaluate(ratchet(false, 0., 0.2, Some(4.)), 3.),
            Some((3., 0.))
        );
        for pitch in [-1., f64::MIN_POSITIVE / 2., f64::INFINITY, f64::NAN] {
            assert!(!valid(pitch, 0., None));
        }
        assert!(!valid(0., f64::NAN, None));
        assert!(!valid(1., 0., Some(f64::INFINITY)));
        assert!(evaluate(ratchet(true, 0., 0., None), f64::NAN).is_none());
        assert!(evaluate(
            Link::Gear {
                a: 0,
                b: 1,
                ratio: 1.
            },
            0.
        )
        .is_none());
    }
}
