//! Thermal drive and independent engine brake following ChEngineShafts.
use super::{lookup, Shaft};

/// Signed, piecewise linear torque maps evaluated at crank speed relative
/// to the engine block. Outside a map's domain the endpoint value is held.
#[derive(Clone, Debug, PartialEq)]
pub struct Engine {
    /// Crankshaft and engine block indices, respectively.
    pub shafts: [usize; 2],
    /// Full-throttle drive map, as (rad/s, N·m) pairs.
    pub torque: Vec<[f64; 2]>,
    /// Signed losses in the same units. Empty disables engine braking.
    pub losses: Vec<[f64; 2]>,
    /// Drive fraction in [0, 1]. Losses apply even at zero throttle.
    pub throttle: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineState {
    /// Crank speed minus block speed in rad/s.
    pub speed: f64,
    /// Throttle-scaled drive torque in N·m.
    pub drive: f64,
    /// Signed loss torque in N·m.
    pub loss: f64,
    /// Net torque on the crankshaft. The block receives its opposite.
    pub torque: f64,
    /// Reverse rotation is reported but still samples both maps.
    pub backward: bool,
}

fn valid_map(map: &[[f64; 2]]) -> bool {
    map.iter().flatten().all(|x| x.is_finite()) && map.windows(2).all(|w| w[0][0] < w[1][0])
}

impl EngineState {
    /// Current reactions on the crank and block, including braking losses.
    pub fn reactions(self) -> [f64; 2] {
        [self.torque, -self.torque]
    }
}

impl Engine {
    /// ChShaftsThermalEngine defaults: zero torque curve, full throttle.
    pub fn new(shafts: [usize; 2]) -> Self {
        Self {
            shafts,
            torque: vec![[0., 0.]],
            losses: Vec::new(),
            throttle: 1.,
        }
    }

    /// Replace the drive curve without changing throttle or the loss curve.
    /// Returns false and leaves the curve unchanged on invalid input.
    pub fn set_torque_curve(&mut self, curve: Vec<[f64; 2]>) -> bool {
        if curve.is_empty() || !valid_map(&curve) {
            return false;
        }
        self.torque = curve;
        true
    }

    /// Empty disables the unthrottled second engine used for braking.
    pub fn set_loss_curve(&mut self, curve: Vec<[f64; 2]>) -> bool {
        if !valid_map(&curve) {
            return false;
        }
        self.losses = curve;
        true
    }

    /// Accept a finite throttle fraction in the documented `[0, 1]` range.
    pub fn set_throttle(&mut self, value: f64) -> bool {
        if !(0.0..=1.0).contains(&value) {
            return false;
        }
        self.throttle = value;
        true
    }

    pub fn valid(&self, count: usize) -> bool {
        let [crank, block] = self.shafts;
        crank < count
            && block < count
            && crank != block
            && (0.0..=1.0).contains(&self.throttle)
            && !self.torque.is_empty()
            && valid_map(&self.torque)
            && valid_map(&self.losses)
    }

    /// Evaluate the current torques without modifying either shaft.
    pub fn evaluate(&self, shafts: &[Shaft]) -> Option<EngineState> {
        self.evaluate_ordered(shafts, false)
    }

    pub(crate) fn evaluate_ordered(&self, shafts: &[Shaft], ordered: bool) -> Option<EngineState> {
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
        let [crank, block] = self.shafts.map(|i| shafts[i].speed);
        let speed = crank - block;
        if !speed.is_finite() {
            return None;
        }
        let drive = self.throttle * lookup(&self.torque, speed);
        let loss = if self.losses.is_empty() {
            0.
        } else {
            lookup(&self.losses, speed)
        };
        let torque = drive + loss;
        torque.is_finite().then_some(EngineState {
            speed,
            drive,
            loss,
            torque,
            backward: speed < 0.,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engine() -> Engine {
        Engine {
            shafts: [0, 1],
            torque: vec![[-100., -20.], [0., 40.], [200., 120.]],
            losses: vec![[-100., 10.], [0., 0.], [100., -20.]],
            throttle: 0.5,
        }
    }

    fn pair(crank: f64, block: f64) -> [Shaft; 2] {
        [crank, block].map(|speed| Shaft {
            inertia: 1.,
            angle: 0.,
            speed,
            torque: 0.,
            fixed: false,
        })
    }

    #[test]
    fn relative_speed_and_throttle_affect_drive_without_scaling_losses() {
        let mut model = engine();
        let shafts = pair(150., 100.);
        assert_eq!(
            model.evaluate(&shafts),
            Some(EngineState {
                speed: 50.,
                drive: 30.,
                loss: -10.,
                torque: 20.,
                backward: false,
            })
        );
        model.throttle = 0.;
        assert_eq!(model.evaluate(&shafts).unwrap().torque, -10.);
        model.losses.clear();
        assert_eq!(model.evaluate(&shafts).unwrap().torque, 0.);
    }

    #[test]
    fn reverse_motion_and_fixed_shafts_sample_signed_maps() {
        let model = engine();
        let mut shafts = pair(300., 50.);
        assert_eq!(model.evaluate(&shafts).unwrap().torque, 40.);
        // A fixed shaft reads its stored speed; a stalled crank is fixed at rest.
        shafts[0].fixed = true;
        assert_eq!(model.evaluate(&shafts).unwrap().torque, 40.);
        shafts[0].speed = 0.;
        assert_eq!(
            model.evaluate(&shafts),
            Some(EngineState {
                speed: -50.,
                drive: 5.,
                loss: 5.,
                torque: 10.,
                backward: true,
            })
        );
        shafts[1].fixed = true;
        shafts[1].speed = 0.;
        let stalled = model.evaluate(&shafts).unwrap();
        assert_eq!(stalled.torque, 20.);
        assert!(!stalled.backward);
    }

    #[test]
    fn invalid_ids_maps_throttle_and_overflow_fail() {
        let mut model = engine();
        assert!(!model.valid(1));
        model.shafts = [0, 0];
        assert!(!model.valid(2));
        model.shafts = [0, 1];
        for t in [-0.1, 1.1, f64::NAN] {
            model.throttle = t;
            assert!(!model.valid(2));
        }
        model.throttle = 1.;
        model.torque.clear();
        assert!(!model.valid(2));
        model.torque.push([0., f64::MAX]);
        for map in [
            vec![[0., 2.], [0., 3.]],
            vec![[1., 0.], [-1., 0.]],
            vec![[0., f64::INFINITY]],
            vec![[f64::NAN, 0.]],
        ] {
            model.losses = map;
            assert!(!model.valid(2));
        }
        model.losses = vec![[0., f64::MAX]];
        assert!(model.evaluate(&pair(0., 0.)).is_none());
        model.losses.clear();
        assert!(model.evaluate(&pair(f64::MAX, -f64::MAX)).is_none());
    }
}
