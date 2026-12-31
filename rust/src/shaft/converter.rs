//! Quasi-steady hydrodynamic coupling following ChShaftsTorqueConverter.
use super::{lookup, Shaft};

/// Piecewise linear performance maps, held constant beyond their endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct Converter {
    /// Pump (input), turbine (output), and stator shaft indices.
    pub shafts: [usize; 3],
    /// [speed ratio, pump speed in rad/s divided by sqrt(input torque magnitude in N·m)].
    pub capacity: Vec<[f64; 2]>,
    /// [speed ratio, output to input torque magnitude ratio].
    pub torque_ratio: Vec<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConverterState {
    /// Turbine speed divided by pump speed, both relative to the stator,
    /// before reflecting or clamping the ratio for map evaluation.
    pub speed_ratio: f64,
    /// Applied torques in N·m, ordered as pump, turbine, stator.
    pub torques: [f64; 3],
    pub reverse_flow: bool,
    pub wrong_direction: bool,
}

/// A map of finite points with increasing speed ratios, as ChFunctionInterp
/// takes them, whose values over the speed ratios that [Converter::evaluate]
/// looks up (0 to 1) are positive (`positive`) or not negative. Points outside
/// 0 to 1 are accepted: `FMTV_AutomaticTransmissionShafts` gives its capacity
/// factor map in rad/s from -10.5 to 283, which reads 200 to 202 there.
pub(crate) fn valid_map(map: &[[f64; 2]], positive: bool) -> bool {
    let sign = |y: f64| y.is_finite() && if positive { y > 0. } else { y >= 0. };
    !map.is_empty()
        && map.iter().all(|&[x, y]| x.is_finite() && y.is_finite())
        && map.windows(2).all(|w| w[0][0] < w[1][0])
        && sign(lookup(map, 0.))
        && sign(lookup(map, 1.))
        && map
            .iter()
            .all(|&[x, y]| !(0.0..=1.0).contains(&x) || sign(y))
}

impl ConverterState {
    /// One minus the raw speed ratio, before reflection or clamping.
    pub fn slippage(self) -> f64 {
        1. - self.speed_ratio
    }
}

impl Converter {
    /// ChShaftsTorqueConverter defaults: two constant 0.9 functions.
    pub fn new(shafts: [usize; 3]) -> Self {
        Self {
            shafts,
            capacity: vec![[0., 0.9]],
            torque_ratio: vec![[0., 0.9]],
        }
    }

    /// Replace the capacity map. Invalid input leaves the old map intact.
    pub fn set_capacity_curve(&mut self, curve: Vec<[f64; 2]>) -> bool {
        if !valid_map(&curve, true) {
            return false;
        }
        self.capacity = curve;
        true
    }

    /// Replace the torque ratio map independently of the capacity factor.
    pub fn set_torque_ratio_curve(&mut self, curve: Vec<[f64; 2]>) -> bool {
        if !valid_map(&curve, false) {
            return false;
        }
        self.torque_ratio = curve;
        true
    }

    /// Validate the indices against a shaft count and both map domains.
    pub fn valid(&self, count: usize) -> bool {
        let [a, b, c] = self.shafts;
        a < count
            && b < count
            && c < count
            && a != b
            && b != c
            && a != c
            && valid_map(&self.capacity, true)
            && valid_map(&self.torque_ratio, false)
    }

    /// Compute instantaneous loads without changing shaft state. A fixed
    /// shaft turns at the speed that it stores, as ChShaft::GetPosDt reads it
    /// (zero unless it was given one), and can still carry a reaction torque.
    pub fn evaluate(&self, shafts: &[Shaft]) -> Option<ConverterState> {
        self.evaluate_ordered(shafts, false)
    }

    pub(crate) fn evaluate_ordered(
        &self,
        shafts: &[Shaft],
        ordered: bool,
    ) -> Option<ConverterState> {
        let lookup = |map: &[[f64; 2]], x: f64| {
            if ordered {
                super::lookup_map(map, x, true)
            } else {
                lookup(map, x)
            }
        };
        if !self.valid(shafts.len()) {
            return None;
        }
        // A fixed shaft keeps the speed it was given, which ChShaft::GetPosDt returns.
        let [pump, turbine, stator] = self.shafts.map(|i| shafts[i].speed);
        let input = pump - stator;
        let output = turbine - stator;
        if !input.is_finite() || !output.is_finite() {
            return None;
        }
        let speed_ratio = if input.abs() < 1e-8 || output.abs() < 1e-8 {
            0.
        } else {
            output / input
        };
        if !speed_ratio.is_finite() {
            return None;
        }
        let reverse_flow = speed_ratio > 1.;
        let wrong_direction = input < 0.;
        let mut torques = [0.; 3];
        if !wrong_direction {
            let ratio = if reverse_flow {
                2. - speed_ratio
            } else {
                speed_ratio
            }
            .max(0.);
            // Chrono uses absolute pump shaft speed here even though the
            // ratio and direction checks use speeds relative to the stator.
            // In debug builds powi can call the Windows CRT pow, which
            // rounds some squares differently from a single multiplication.
            let scaled = pump / lookup(&self.capacity, ratio);
            let magnitude = scaled * scaled;
            let (a, b) = if reverse_flow {
                (magnitude, -magnitude)
            } else {
                (-magnitude, lookup(&self.torque_ratio, ratio) * magnitude)
            };
            torques = [a, b, -b - a];
            if !torques.iter().all(|v| v.is_finite()) {
                return None;
            }
        }
        Some(ConverterState {
            speed_ratio,
            torques,
            reverse_flow,
            wrong_direction,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn converter() -> Converter {
        Converter {
            shafts: [0, 1, 2],
            capacity: vec![[0.25, 2.], [0.75, 4.]],
            torque_ratio: vec![[0., 2.], [1., 1.]],
        }
    }

    fn shafts(speeds: [f64; 3]) -> [Shaft; 3] {
        speeds.map(|speed| Shaft {
            inertia: 1.,
            angle: 0.,
            speed,
            torque: 0.,
            fixed: false,
        })
    }

    #[test]
    fn moving_stator_and_stall_follow_distinct_speed_conventions() {
        let c = converter();
        let state = c.evaluate(&shafts([12., 8., 4.])).unwrap();
        assert_eq!(state.speed_ratio, 0.5);
        assert_eq!(state.torques, [-16., 24., -8.]);
        assert!(!state.reverse_flow && !state.wrong_direction);
        // A fixed shaft reads its stored speed; a stalled turbine is fixed at rest.
        let mut fixed = shafts([12., 8., 4.]);
        fixed[1].fixed = true;
        assert_eq!(c.evaluate(&fixed), c.evaluate(&shafts([12., 8., 4.])));
        let mut stalled = shafts([12., 0., 4.]);
        stalled[1].fixed = true;
        let state = c.evaluate(&stalled).unwrap();
        assert_eq!(state.speed_ratio, -0.5);
        assert_eq!(state.torques, [-36., 72., -36.]);
        assert_eq!(
            c.evaluate(&shafts([12., 12., 0.])).unwrap().torques,
            [-9., 9., 0.]
        );
    }

    #[test]
    fn reverse_converter_square_rounds_once() {
        // The HMMWV in reverse at 0.536 s. The exact square of the rounded
        // quotient is just above the midpoint between adjacent floats.
        let c = Converter {
            shafts: [0, 1, 2],
            capacity: vec![[0., 15.], [0.25, 15.]],
            torque_ratio: vec![[0., 2.], [0.25, 1.8]],
        };
        let state = c
            .evaluate(&shafts([
                60.38322788211137,
                8.79188373892562,
                0.0033238252909882585,
            ]))
            .unwrap();
        assert_eq!(
            state.torques,
            [-16.205040930946634, 30.523110024501765, -14.318069093555131]
        );
    }

    #[test]
    fn reverse_flow_reflects_capacity_and_bypasses_torque_multiplication() {
        for (speed, expected) in [(18., 16.), (30., 36.)] {
            let state = converter().evaluate(&shafts([12., speed, 0.])).unwrap();
            assert!(state.reverse_flow && !state.wrong_direction);
            assert_eq!(state.speed_ratio, speed / 12.);
            assert_eq!(state.torques, [expected, -expected, 0.]);
        }
        let state = converter().evaluate(&shafts([2., 0., 4.])).unwrap();
        assert!(state.wrong_direction && state.reverse_flow);
        assert_eq!(state.torques, [0.; 3]);
    }

    #[test]
    fn nearly_stationary_shafts_use_zero_ratio() {
        for speeds in [[1e-9, 12., 0.], [12., -1e-9, 0.], [10., 14., 10.]] {
            assert_eq!(
                converter().evaluate(&shafts(speeds)).unwrap().speed_ratio,
                0.
            );
        }
        let mut locked = shafts([0., 14., 0.]);
        locked[0].fixed = true;
        locked[2].fixed = true;
        assert_eq!(converter().evaluate(&locked).unwrap().torques, [0.; 3]);
    }

    #[test]
    fn invalid_maps_indices_and_overflow_are_rejected() {
        let mut c = converter();
        assert!(!c.valid(2));
        c.shafts = [0, 1, 1];
        assert!(!c.valid(3));
        c.shafts = [0, 1, 2];
        c.torque_ratio = vec![[0., 0.]];
        assert!(c.valid(3));
        assert!(c.evaluate(&shafts([f64::MAX, 0., 0.])).is_none());
        for map in [
            vec![],
            vec![[0., 0.]],
            vec![[0., 1.], [0., 2.]],
            // Negative at the speed ratio 1, between the points 0 and 1.5.
            vec![[0., 1.], [1.5, -1.]],
            vec![[0., f64::INFINITY]],
            vec![[f64::NEG_INFINITY, 1.], [0., 1.]],
        ] {
            c.capacity = map;
            assert!(!c.valid(3));
        }
        // Points outside the speed ratios 0 to 1, positive between them.
        c.capacity = vec![[-10., 200.], [0., 200.], [50., 300.], [300., -400.]];
        assert!(c.valid(3));
        let state = c.evaluate(&shafts([100., 50., 0.])).unwrap();
        assert_eq!(state.torques[0], -(100_f64 / 201.).powi(2));
    }
}
