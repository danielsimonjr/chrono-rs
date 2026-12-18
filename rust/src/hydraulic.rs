//! Lumped hydraulic circuits from ChHydraulicCircuit.cpp and ChHydraulicActuator.cpp.
//! SI units throughout. Positive stroke extends the cylinder.
mod cylinder;
mod mount;
pub use mount::Mount;
mod step;
mod valve;
pub use cylinder::Cylinder;
pub use step::Load;
pub use valve::{Throttle, Valve};

/// Normalized valve position and pressures in Pa. The third slot is the
/// throttle supply line and remains constant in a two-volume model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub spool: f64,
    pub pressure: [f64; 3],
}

impl Default for State {
    fn default() -> Self {
        Self {
            spool: 0.,
            pressure: [3.3e6, 4.4e6, 0.],
        }
    }
}

/// Instantaneous chamber force, valve flows in m³/s and state derivatives.
#[derive(Clone, Copy, Debug)]
pub struct Response {
    pub force: f64,
    /// Positive into the piston side and out of the rod side.
    pub flows: [f64; 2],
    pub throttle_flow: f64,
    pub rate: State,
}

/// A four-way directional valve feeding two chambers and an optional third line.
/// Pressures and bulk moduli are in Pa. Hose volumes are in m³.
#[derive(Clone, Copy, Debug)]
pub struct Actuator {
    pub pump: f64,
    pub tank: f64,
    pub oil_bulk: f64,
    pub hose_bulk: f64,
    pub cylinder_bulk: f64,
    pub hoses: [f64; 3],
    pub cylinder: Cylinder,
    pub valve: Valve,
    pub throttle: Option<Throttle>,
}

impl Default for Actuator {
    fn default() -> Self {
        Self {
            pump: 7.6e6,
            tank: 0.1e6,
            oil_bulk: 1500e6,
            hose_bulk: 150e6,
            cylinder_bulk: 31500e6,
            hoses: [3.14e-5, 7.85e-5, 4.71e-5],
            cylinder: Cylinder::default(),
            valve: Valve::default(),
            throttle: None,
        }
    }
}

impl Actuator {
    /// Evaluate the continuous ODE at a stroke in metres and speed in m/s.
    /// The command is clamped to [-1, 1]. As in Chrono, the third pressure
    /// tracks the flow imbalance across the throttle without feeding back
    /// into the first two equations. There is no cavitation model.
    pub fn evaluate(
        &self,
        state: State,
        stroke: f64,
        speed: f64,
        command: f64,
    ) -> Result<Response, String> {
        if [self.oil_bulk, self.hose_bulk, self.cylinder_bulk]
            .iter()
            .any(|&v| !v.is_finite() || v <= 0.)
            || self.hoses.iter().any(|&v| !v.is_finite() || v < 0.)
            || !state.pressure.iter().all(|v| v.is_finite())
            || (self.throttle.is_some() && self.hoses[2] == 0.)
        {
            return Err("invalid hydraulic pressure, bulk modulus or hose volume".into());
        }
        let [p0, p1, p2] = state.pressure;
        let force = self.cylinder.force([p0, p1], stroke, speed)?;
        let areas = self.cylinder.areas()?;
        let volumes = self.cylinder.volumes(stroke)?;
        let spool = self.valve.rate(state.spool, command)?;
        let flows = self
            .valve
            .flows(state.spool, [p0, p1], self.pump, self.tank)?;
        // V / B_eff is the sum of the fluid and wall compliances.
        let pressure_rate = |flow: f64, chamber: f64, hose: f64| -> Result<f64, String> {
            let compliance = (chamber + hose) / self.oil_bulk
                + chamber / self.cylinder_bulk
                + hose / self.hose_bulk;
            let rate = flow / compliance;
            if !compliance.is_finite() || !rate.is_finite() {
                return Err("invalid hydraulic compliance or pressure rate".into());
            }
            Ok(rate)
        };
        let mut pressure = [
            pressure_rate(flows[0] - areas[0] * speed, volumes[0], self.hoses[0])?,
            pressure_rate(areas[1] * speed - flows[1], volumes[1], self.hoses[1])?,
            0.,
        ];
        let mut throttle_flow = 0.;
        if let Some(throttle) = self.throttle {
            throttle_flow = throttle.flow(p2, p0)?;
            pressure[2] = pressure_rate(flows[0] - throttle_flow, 0., self.hoses[2])?;
        }
        Ok(Response {
            force,
            flows,
            throttle_flow,
            rate: State { spool, pressure },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_spool_static_and_moving() {
        let actuator = Actuator::default();
        let state = State::default();
        let rest = actuator.evaluate(state, 0., 0., 0.).unwrap();
        assert_eq!(rest.rate.pressure, [0.; 3]);
        let moving = actuator.evaluate(state, 0., 0.01, 0.).unwrap();
        assert!(moving.rate.pressure[0] < 0. && moving.rate.pressure[1] > 0.);
        assert!((rest.force - moving.force - 1000.).abs() < 1e-9);
    }

    #[test]
    fn invalid_compliance_and_inactive_nonfinite_state() {
        let mut a = Actuator::default();
        let mut state = State::default();
        state.pressure[2] = f64::NAN;
        assert!(a.evaluate(state, 0., 0., 0.).is_err());
        a.hoses[2] = 0.;
        a.throttle = Some(Throttle::default());
        assert!(a.evaluate(State::default(), 0., 0., 0.).is_err());
        a.throttle = None;
        a.oil_bulk = 0.;
        assert!(a.evaluate(State::default(), 0., 0., 0.).is_err());
    }
}
