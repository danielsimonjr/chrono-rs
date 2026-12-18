//! Fixed-latency shift logic from ChAutomaticTransmissionShafts::Synchronize.

/// Automatic gearbox configuration and state. Speeds are in rad/s and
/// the shift clock measures seconds since the most recent gear change.
#[derive(Clone, Debug, PartialEq)]
pub struct Automatic {
    /// Input, output and transmission block shaft indices.
    pub shafts: [usize; 3],
    /// Forward ratios in gear order, starting with first gear.
    pub forward: Vec<f64>,
    pub reverse: f64,
    pub downshift: f64,
    pub upshift: f64,
    pub latency: f64,
    /// Reverse is -1, neutral is 0, forward gears are one-based.
    pub gear: i32,
    pub automatic: bool,
    pub elapsed: f64,
    /// Most recent torque delivered to the output shaft, in N·m.
    pub output_torque: f64,
}

pub(crate) fn valid_parameters(
    forward: &[f64],
    reverse: f64,
    downshift: f64,
    upshift: f64,
    latency: f64,
) -> bool {
    !forward.is_empty()
        && forward.len() <= i32::MAX as usize
        && forward.iter().all(|r| r.is_finite() && *r > 0.)
        && reverse.is_finite()
        && reverse < 0.
        && downshift >= 0.
        && downshift < upshift
        && upshift.is_finite()
        && latency.is_finite()
        && latency >= 0.
}

impl Automatic {
    pub fn valid(&self, count: usize) -> bool {
        let [a, b, c] = self.shafts;
        a < count
            && b < count
            && c < count
            && a != b
            && b != c
            && a != c
            && valid_parameters(
                &self.forward,
                self.reverse,
                self.downshift,
                self.upshift,
                self.latency,
            )
            && self.elapsed.is_finite()
            && self.elapsed >= 0.
            && self.output_torque.is_finite()
            && self.ratio(self.gear).is_some()
    }

    /// Signed transmission ratio. Zero denotes a disconnected gearbox.
    pub fn ratio(&self, gear: i32) -> Option<f64> {
        match gear {
            -1 => Some(self.reverse),
            0 => Some(0.),
            1.. => self.forward.get(gear as usize - 1).copied(),
            _ => None,
        }
    }

    /// Select a gear and shift mode. Changing mode alone preserves the
    /// clock and output torque. Invalid gear numbers leave both unchanged.
    pub fn select(&mut self, gear: i32, automatic: bool) -> bool {
        if self.ratio(gear).is_none() {
            return false;
        }
        if self.gear != gear {
            self.gear = gear;
            self.elapsed = 0.;
            self.output_torque = 0.;
        }
        self.automatic = automatic;
        true
    }

    /// Decide at the start of the step using the signed ingear shaft speed.
    /// Return the gear for this step and elapsed time at its end, leaving
    /// the current state intact until the caller commits the step.
    pub fn next(&self, speed: f64, dt: f64) -> Option<(i32, f64)> {
        if !self.valid(usize::MAX) || !speed.is_finite() || !dt.is_finite() || dt <= 0. {
            return None;
        }
        let mut gear = self.gear;
        // Repeated additions of dt can leave the clock just below latency.
        let ready = self.latency - self.elapsed <= 1e-12 * self.latency;
        if self.automatic && gear > 0 && ready {
            if speed > self.upshift && gear < self.forward.len() as i32 {
                gear += 1;
            } else if speed < self.downshift && gear > 1 {
                gear -= 1;
            }
        }
        let elapsed = if gear != self.gear {
            dt
        } else {
            self.elapsed + dt
        };
        elapsed.is_finite().then_some((gear, elapsed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gearbox() -> Automatic {
        Automatic {
            shafts: [0, 1, 2],
            forward: vec![0.25, 0.5, 1.],
            reverse: -0.2,
            downshift: 80.,
            upshift: 200.,
            latency: 1.,
            gear: 1,
            automatic: true,
            elapsed: 0.,
            output_torque: 25.,
        }
    }

    #[test]
    fn latency_checked_before_advance_and_restarted_at_shift() {
        let mut g = gearbox();
        for _ in 0..10 {
            let (gear, elapsed) = g.next(300., 0.1).unwrap();
            assert_eq!(gear, 1);
            g.elapsed = elapsed;
        }
        // Ten 0.1 s steps sum to slightly less than one second.
        assert_eq!(g.next(300., 0.1), Some((2, 0.1)));
        assert_eq!(g.gear, 1);
        g.gear = 2;
        g.elapsed = 0.1;
        assert_eq!(g.next(300., 2.), Some((2, 2.1)));
        g.elapsed = 2.1;
        assert_eq!(g.next(300., 2.), Some((3, 2.)));
    }

    #[test]
    fn signed_thresholds_are_strict_and_stops_preserve_clock() {
        let mut g = gearbox();
        g.elapsed = 1.;
        assert_eq!(g.next(-300., 0.5), Some((1, 1.5)));
        g.gear = 2;
        assert_eq!(g.next(-300., 0.5), Some((1, 0.5)));
        assert_eq!(g.next(80., 0.5), Some((2, 1.5)));
        assert_eq!(g.next(200., 0.5), Some((2, 1.5)));
        g.gear = 3;
        assert_eq!(g.next(300., 0.5), Some((3, 1.5)));
    }

    #[test]
    fn manual_and_non_forward_selections_hold_their_gear() {
        let mut g = gearbox();
        g.elapsed = 2.;
        assert!(g.select(1, false));
        assert_eq!(g.output_torque, 25.);
        assert_eq!(g.next(300., 1.), Some((1, 3.)));
        for gear in [-1, 0] {
            assert!(g.select(gear, true));
            assert_eq!((g.elapsed, g.output_torque), (0., 0.));
            g.elapsed = 2.;
            assert_eq!(g.next(300., 1.), Some((gear, 3.)));
        }
        assert_eq!(g.ratio(-1), Some(-0.2));
        assert_eq!(g.ratio(0), Some(0.));
        assert_eq!(g.ratio(2), Some(0.5));
        let original = g.clone();
        for gear in [i32::MIN, -2, 4, i32::MAX] {
            assert!(!g.select(gear, false));
            assert_eq!(g, original);
        }
    }

    #[test]
    fn rejects_invalid_configuration_and_clock_overflow() {
        let mut g = gearbox();
        assert!(g.valid(3));
        assert!(!g.valid(2));
        assert!(g.next(f64::NAN, 1.).is_none());
        assert!(g.next(1., 0.).is_none());
        g.elapsed = f64::MAX;
        assert!(g.next(100., f64::MAX).is_none());
        for invalid in [
            Automatic {
                shafts: [0, 1, 1],
                ..gearbox()
            },
            Automatic {
                forward: vec![],
                ..gearbox()
            },
            Automatic {
                forward: vec![1., f64::NAN],
                ..gearbox()
            },
            Automatic {
                reverse: 0.,
                ..gearbox()
            },
            Automatic {
                latency: -1.,
                ..gearbox()
            },
            Automatic {
                downshift: 200.,
                ..gearbox()
            },
            Automatic {
                elapsed: f64::INFINITY,
                ..gearbox()
            },
            Automatic {
                gear: 4,
                ..gearbox()
            },
        ] {
            assert!(!invalid.valid(3));
        }
    }
}
