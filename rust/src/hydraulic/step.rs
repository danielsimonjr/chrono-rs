//! Classical RK4 for prescribed motion or a coupled piston and load.
use super::{Actuator, State};
use crate::timestepper::Method;

/// Translating load with a spring at zero stroke and viscous damping.
#[derive(Clone, Copy, Debug)]
pub struct Load {
    /// Moving mass in kg.
    pub mass: f64,
    /// Constant force in N, positive for extension.
    pub force: f64,
    /// Spring stiffness in N/m.
    pub stiffness: f64,
    /// Viscous damping coefficient in N·s/m.
    pub damping: f64,
}

impl Actuator {
    /// Advance the hydraulic state by `dt` seconds with constant command
    /// and speed. Stroke starts at `stroke` and ends at `stroke + speed * dt`.
    pub fn step(
        &self,
        state: State,
        stroke: f64,
        speed: f64,
        command: f64,
        dt: f64,
    ) -> Result<State, String> {
        self.integrate(state, stroke, speed, command, dt, None)
            .map(|(state, _, _)| state)
    }

    /// Advance the hydraulic state, stroke (m) and speed (m/s) together.
    /// The valve command is constant over the step. Hydraulic and load
    /// forces are recomputed at every RK4 stage.
    pub fn step_mass(
        &self,
        state: State,
        stroke: f64,
        speed: f64,
        command: f64,
        dt: f64,
        load: Load,
    ) -> Result<(State, f64, f64), String> {
        if !load.mass.is_finite()
            || load.mass <= 0.
            || !load.force.is_finite()
            || !load.stiffness.is_finite()
            || load.stiffness < 0.
            || !load.damping.is_finite()
            || load.damping < 0.
        {
            return Err("invalid hydraulic load".into());
        }
        self.integrate(state, stroke, speed, command, dt, Some(load))
    }

    fn integrate(
        &self,
        state: State,
        stroke: f64,
        speed: f64,
        command: f64,
        dt: f64,
        load: Option<Load>,
    ) -> Result<(State, f64, f64), String> {
        if !dt.is_finite() || dt <= 0. {
            return Err("hydraulic time step must be finite and positive".into());
        }
        let pack = |s: State, x, v| {
            let [a, b, c] = s.pressure;
            [s.spool, a, b, c, x, v]
        };
        let unpack = |[spool, a, b, c, x, v]: [f64; 6]| {
            (
                State {
                    spool,
                    pressure: [a, b, c],
                },
                x,
                v,
            )
        };
        let derivative = |values| -> Result<_, String> {
            let (s, x, v) = unpack(values);
            let response = self.evaluate(s, x, v, command)?;
            let acceleration = load.map_or(0., |l| {
                (response.force + l.force - l.stiffness * x - l.damping * v) / l.mass
            });
            if !acceleration.is_finite() {
                return Err("hydraulic load acceleration overflow".into());
            }
            Ok(pack(response.rate, v, acceleration))
        };

        // The fixed-size timestepper has an infallible callback. Preserve
        // the first model error and skip all subsequent stage evaluations.
        let mut failure = None;
        let next = Method::RungeKutta4.step(0., pack(state, stroke, speed), dt, |_, values| {
            if failure.is_some() {
                return [0.; 6];
            }
            derivative(values).unwrap_or_else(|err| {
                failure = Some(err);
                [0.; 6]
            })
        });
        if let Some(err) = failure {
            return Err(err);
        }
        // The final weighted sum generally differs from the last RK stage.
        let (s, x, v) = unpack(next);
        self.evaluate(s, x, v, command)?;
        Ok((s, x, v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LOAD: Load = Load {
        mass: 100.,
        force: 5000.,
        stiffness: 20000.,
        damping: 3000.,
    };

    #[test]
    fn closed_valve_motion_uses_volumes_at_each_stage() {
        let actuator = Actuator::default();
        let state = State::default();
        let speed = 0.1;
        let dt = 0.01;
        // With the valve closed the rates depend only on piston motion,
        // so RK4 reduces to Simpson quadrature along the prescribed path.
        let rate = |t| {
            actuator
                .evaluate(state, speed * t, speed, 0.)
                .unwrap()
                .rate
                .pressure
        };
        let a = rate(0.);
        let b = rate(dt / 2.);
        let c = rate(dt);
        let next = actuator.step(state, 0., speed, 0., dt).unwrap();
        for i in 0..2 {
            let expected = state.pressure[i] + dt * (a[i] + 4. * b[i] + c[i]) / 6.;
            assert!((next.pressure[i] - expected).abs() < 1e-7);
        }
        assert!(next.pressure[0] < state.pressure[0]);
        assert!(next.pressure[1] > state.pressure[1]);
    }

    #[test]
    fn throttled_actuator_tracks_command_and_updates_third_pressure() {
        let actuator = Actuator {
            throttle: Some(Default::default()),
            ..Actuator::default()
        };
        let state = State::default();
        let dt = 1e-6;
        let next = actuator.step(state, 0., 0., 0.5, dt).unwrap();
        let expected = -0.5 * (-std::f64::consts::TAU * 35. * dt).exp_m1();
        assert!((next.spool - expected).abs() < 1e-14);
        assert_ne!(next.pressure[2], state.pressure[2]);
    }

    #[test]
    fn applied_load_moves_piston_and_compresses_rod_chamber() {
        let actuator = Actuator::default();
        let state = State::default();
        let dt = 1e-6;
        let force = actuator.evaluate(state, 0., 0., 0.).unwrap().force;
        let acceleration = (force + LOAD.force) / LOAD.mass;
        let (next, x, v) = actuator.step_mass(state, 0., 0., 0., dt, LOAD).unwrap();
        assert!((v / (acceleration * dt) - 1.).abs() < 0.001);
        assert!((x / (acceleration * dt * dt / 2.) - 1.).abs() < 0.001);
        assert!(next.pressure[0] < state.pressure[0]);
        assert!(next.pressure[1] > state.pressure[1]);
    }

    #[test]
    fn spring_and_external_force_hold_equilibrium() {
        let actuator = Actuator::default();
        let state = State::default();
        let stroke = 0.05;
        let force = actuator.evaluate(state, stroke, 0., 0.).unwrap().force;
        let load = Load {
            force: LOAD.stiffness * stroke - force,
            ..LOAD
        };
        let (next, x, v) = actuator
            .step_mass(state, stroke, 0., 0., 1e-4, load)
            .unwrap();
        assert_eq!(next.pressure, state.pressure);
        assert_eq!(x, stroke);
        assert!(v.abs() < 1e-14);
    }

    #[test]
    fn invalid_load_step_or_intermediate_geometry_fails() {
        let actuator = Actuator::default();
        let s = State::default();
        for load in [
            Load { mass: 0., ..LOAD },
            Load {
                stiffness: -1.,
                ..LOAD
            },
            Load {
                damping: f64::NAN,
                ..LOAD
            },
            Load {
                force: f64::INFINITY,
                ..LOAD
            },
        ] {
            assert!(actuator.step_mass(s, 0., 0., 0., 1e-4, load).is_err());
        }
        for dt in [0., -1., f64::NAN] {
            assert!(actuator.step(s, 0., 0., 0., dt).is_err());
        }
        assert!(actuator.step(s, 0., 1., 0., 0.4).is_err());
    }
}
