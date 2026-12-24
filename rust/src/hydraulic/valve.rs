//! Directional and throttle valves from src/chrono/physics/ChHydraulicCircuit.cpp.
use core::f64::consts::{PI, TAU};

/// Four-port, three-position valve with first-order spool dynamics.
#[derive(Clone, Copy, Debug)]
pub struct Valve {
    /// Pressure difference at the transition to turbulent flow (Pa).
    pub limit: f64,
    /// Shut when the normalized spool position has smaller magnitude.
    pub dead_zone: f64,
    /// Frequency at −45° phase shift (Hz).
    pub frequency: f64,
    /// Full-opening flow (m³/s) at the nominal pressure difference.
    pub nominal_flow: f64,
    /// Nominal pressure difference (Pa).
    pub nominal_drop: f64,
}

impl Default for Valve {
    fn default() -> Self {
        Self {
            limit: 2e5,
            dead_zone: 0.1e-5,
            frequency: 35.,
            nominal_flow: 24e-3 / 60.,
            nominal_drop: 35e5,
        }
    }
}

/// Fixed circular throttle orifice.
#[derive(Clone, Copy, Debug)]
pub struct Throttle {
    /// Orifice diameter (m).
    pub diameter: f64,
    /// Fluid density (kg/m³).
    pub density: f64,
    /// Pressure difference at the transition to turbulent flow (Pa).
    pub limit: f64,
    /// Dimensionless discharge coefficient.
    pub discharge: f64,
}

impl Default for Throttle {
    fn default() -> Self {
        Self {
            diameter: 0.006,
            density: 850.,
            limit: 2e5,
            discharge: 0.8,
        }
    }
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}

// Linearize through zero, matching the signed square-root law at ±limit.
fn flow(coefficient: f64, drop: f64, limit: f64) -> Result<f64, String> {
    let scale = if drop.abs() < limit {
        drop / limit.sqrt()
    } else {
        drop.abs().sqrt().copysign(drop)
    };
    let value = coefficient * scale;
    if !value.is_finite() {
        return Err("hydraulic flow overflow".into());
    }
    Ok(value)
}

impl Valve {
    fn validate(&self, spool: f64) -> Result<(), String> {
        if !spool.is_finite()
            || !(0.0..=1.0).contains(&self.dead_zone)
            || ![
                self.limit,
                self.frequency,
                self.nominal_flow,
                self.nominal_drop,
            ]
            .into_iter()
            .all(positive)
        {
            return Err("invalid directional valve parameters or spool position".into());
        }
        Ok(())
    }

    /// Normalized spool rate (1/s). Saturation applies to the command.
    pub fn rate(&self, spool: f64, command: f64) -> Result<f64, String> {
        self.validate(spool)?;
        if !command.is_finite() {
            return Err("nonfinite valve command".into());
        }
        let rate = (command.clamp(-1., 1.) - spool) * TAU * self.frequency;
        if !rate.is_finite() {
            return Err("valve spool rate overflow".into());
        }
        Ok(rate)
    }

    // In the finite-difference Jacobian for an absolute-state solve the
    // laminar limit must be evaluated before multiplying by the drop.
    pub(crate) fn linearized_flows(
        &self,
        spool: f64,
        pressure: [f64; 2],
        pump: f64,
        tank: f64,
    ) -> Result<[f64; 2], String> {
        let mut q = self.flows(spool, pressure, pump, tank)?;
        if spool.abs() >= self.dead_zone {
            let [a, b] = pressure;
            let drops = if spool >= 0. {
                [pump - a, b - tank]
            } else {
                [a - tank, pump - b]
            };
            let limit = (self.nominal_flow / self.nominal_drop.sqrt()) * spool * self.limit.sqrt();
            for (i, drop) in drops.into_iter().enumerate() {
                if drop.abs() < self.limit {
                    q[i] = if i == 1 && spool >= 0. {
                        (drop / self.limit) * limit
                    } else {
                        limit * drop / self.limit
                    };
                }
            }
        }
        Ok(q)
    }

    /// Flows in m³/s, positive into the piston chamber and out of the rod
    /// chamber, respectively. All pressures are in Pa. Either path can reverse
    /// if its pressure difference changes sign.
    pub fn flows(
        &self,
        spool: f64,
        pressure: [f64; 2],
        pump: f64,
        tank: f64,
    ) -> Result<[f64; 2], String> {
        self.validate(spool)?;
        let [piston, rod] = pressure;
        if ![piston, rod, pump, tank].into_iter().all(f64::is_finite) {
            return Err("nonfinite valve pressure".into());
        }
        if spool.abs() < self.dead_zone || spool == 0. {
            return Ok([0.; 2]);
        }
        let [a, b] = if spool > 0. {
            [pump - piston, rod - tank]
        } else {
            [piston - tank, pump - rod]
        };
        let coefficient = (self.nominal_flow / self.nominal_drop.sqrt()) * spool;
        Ok([
            flow(coefficient, a, self.limit)?,
            flow(coefficient, b, self.limit)?,
        ])
    }
}

impl Throttle {
    // Keep ChHydraulicThrottleValve's linear branch operation order for
    // the absolute-state finite-difference Jacobian.
    pub(crate) fn linearized_flow(&self, p1: f64, p2: f64) -> Result<f64, String> {
        let flow = self.flow(p1, p2)?;
        if (p1 - p2).abs() > self.limit {
            return Ok(flow);
        }
        let area = PI * self.diameter * self.diameter / 4.;
        let limit = self.discharge * area * (2. / self.density).sqrt() * self.limit.sqrt();
        Ok(limit * (p1 - p2) / self.limit)
    }

    /// Volume flow (m³/s) from port 1 to port 2 for pressures in Pa.
    pub fn flow(&self, p1: f64, p2: f64) -> Result<f64, String> {
        if ![self.diameter, self.density, self.limit, self.discharge]
            .into_iter()
            .all(positive)
            || !p1.is_finite()
            || !p2.is_finite()
        {
            return Err("invalid throttle parameters or pressures".into());
        }
        let area = PI * self.diameter * self.diameter / 4.;
        flow(
            self.discharge * area * (2. / self.density).sqrt(),
            p1 - p2,
            self.limit,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-13 * expected.abs().max(1e-10),
            "{actual} != {expected}"
        );
    }

    #[test]
    fn default_operating_point_and_saturated_command() {
        let valve = Valve::default();
        near(valve.rate(0.25, 2.).unwrap(), 0.75 * TAU * 35.);
        near(valve.rate(0.25, -2.).unwrap(), -1.25 * TAU * 35.);
        let [a, b] = valve.flows(1., [3.5e6; 2], 7e6, 0.).unwrap();
        near(a, 0.0004);
        near(b, 0.0004);
        assert_eq!(valve.flows(0.5e-6, [0.; 2], 7e6, 0.).unwrap(), [0.; 2]);
        near(valve.flows(-1e-6, [3.5e6; 2], 7e6, 0.).unwrap()[0], -4e-10);
    }

    #[test]
    fn signed_port_connections_and_both_flow_regimes() {
        // Cv = 1. The pressure gain below 4 Pa is 1/2 at full opening.
        let valve = Valve {
            limit: 4.,
            nominal_drop: 16.,
            nominal_flow: 4.,
            ..Valve::default()
        };
        assert_eq!(valve.flows(0.5, [2., 2.], 11., 0.).unwrap(), [1.5, 0.5]);
        assert_eq!(valve.flows(-0.5, [2., 2.], 11., 0.).unwrap(), [-0.5, -1.5]);
        assert_eq!(valve.flows(1., [13., 0.], 11., 4.).unwrap(), [-1., -2.]);
        assert_eq!(valve.flows(-1., [0., 13.], 11., 4.).unwrap(), [2., 1.]);
    }

    #[test]
    fn throttle_is_odd_and_continuous_at_the_linear_limit() {
        let throttle = Throttle::default();
        let limit = throttle.limit;
        let reference = 0.8 * PI * 0.003_f64.powi(2) * (2. * limit / 850.).sqrt();
        for (drop, ratio) in [(0., 0.), (limit / 2., 0.5), (limit, 1.), (4. * limit, 2.)] {
            near(throttle.flow(drop, 0.).unwrap(), reference * ratio);
            near(throttle.flow(0., drop).unwrap(), -reference * ratio);
        }
    }

    #[test]
    fn invalid_coefficients_inputs_and_overflow_fail() {
        let mut valve = Valve::default();
        assert!(valve.rate(0., f64::INFINITY).is_err());
        assert!(valve.flows(0., [f64::NAN, 0.], 1., 0.).is_err());
        assert!(valve.flows(1., [-f64::MAX, 0.], f64::MAX, 0.).is_err());
        valve.dead_zone = -0.1;
        assert!(valve.rate(0., 1.).is_err());
        valve.dead_zone = 0.;
        valve.nominal_drop = 0.;
        assert!(valve.flows(0., [0.; 2], 1., 0.).is_err());
        let throttle = Throttle::default();
        assert!(throttle.flow(f64::NAN, 1.).is_err());
        for invalid in [
            Throttle {
                density: -1.,
                ..throttle
            },
            Throttle {
                diameter: 0.,
                ..throttle
            },
            Throttle {
                discharge: f64::NAN,
                ..throttle
            },
            Throttle {
                limit: 0.,
                ..throttle
            },
        ] {
            assert!(invalid.flow(1., 0.).is_err());
        }
    }
}
