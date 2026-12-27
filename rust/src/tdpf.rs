//! One-axis potential-flow heave in regular waves or still water.
//!
//! Uses the sequential exchange of `ChFsiSystemTDPF`. The force is sampled
//! once at the beginning of each step. The guided body then advances with
//! infinite-frequency added mass and a linear damper. The radiation history
//! follows SEA-Stack's unprocessed RIRF convolution. This model assumes a
//! single wave heading and omits all coupling to the other five rigid DOFs.

use std::f64::consts::{PI, TAU};

// The heave model follows SEA-Stack c02556b563fa7f52209afca38f350637edd57848,
// Copyright (c) 2026 Simocean Ltd. and The National Laboratory of the Rockies
// (NLR). See rust/seastack-LICENSE for the MIT terms.

pub mod added_mass;
pub mod bemio;
pub mod constraints;
pub mod floating;
pub mod hydro;
pub mod rm3;
pub mod state_space;
// Preserve exact decimal phases from the source BEMIO datasets.
#[allow(clippy::approx_constant)]
mod rm3_data;
#[allow(clippy::approx_constant)]
mod sphere;
pub mod view;
pub mod waves;

/// Limit on the velocity samples within the kernel's time horizon, including the
/// interpolation point before its start. The memory keeps one more sample when a
/// sample lies exactly on the horizon, as `PruneHistory` does.
const MAX_HISTORY: usize = 100_000;

/// Dimensional, single-heading hydrodynamic coefficients for heave.
#[derive(Clone, Debug)]
pub struct HeaveModel {
    /// Equilibrium center height (m), positive upward.
    pub reference_z: f64,
    /// Buoyancy at equilibrium (N), excluding body weight.
    pub buoyancy: f64,
    /// Linear hydrostatic restoring coefficient (N/m).
    pub stiffness: f64,
    /// Infinite-frequency heave added mass (kg).
    pub added_mass: f64,
    /// Rows `[omega (rad/s), magnitude (N/m), phase (rad)]`. Use an
    /// evenly spaced grid. Like SEA-Stack, the interpolation uses the two
    /// endpoint frequencies and the number of samples. Values outside
    /// the grid clamp to its ends. A single sample is constant.
    pub excitation: Vec<[f64; 3]>,
    /// Rows `[lag (s), retardation kernel (N/m)]`, starting at zero.
    /// Nonuniform spacing is allowed. Empty disables radiation memory.
    pub radiation: Vec<[f64; 2]>,
}

impl HeaveModel {
    /// The 5 m radius sphere in `data/fsi-tdpf/sphere_5.0/sphere.h5`.
    /// Scale the zero-heading BEMIO data as in SEA-Stack's HDF5 reader.
    pub fn sphere_5m() -> Self {
        let [rho, g, volume, reference_z, area, added_volume] = sphere::PARAMETERS;
        Self {
            reference_z,
            buoyancy: rho * g * volume,
            stiffness: rho * g * area,
            added_mass: rho * added_volume,
            excitation: sphere::EXCITATION
                .iter()
                .map(|[w, m, p]| [*w, m * (rho * g), *p])
                .collect(),
            radiation: sphere::RADIATION
                .iter()
                .map(|[t, k]| [*t, k * rho])
                .collect(),
        }
    }

    /// Cartesian interpolation of the conjugated complex excitation
    /// transfer in N/m, for a phase convention of `phase - omega*time`.
    pub fn excitation_transfer(&self, omega: f64) -> Option<[f64; 2]> {
        excitation_transfer(&self.excitation, omega)
    }
}

fn excitation_transfer(grid: &[[f64; 3]], omega: f64) -> Option<[f64; 2]> {
    if !omega.is_finite()
        || omega < 0.
        || grid
            .iter()
            .any(|r| r.iter().any(|x| !x.is_finite()) || r[0] < 0. || r[1] < 0.)
        || grid.windows(2).any(|p| p[0][0] >= p[1][0])
    {
        return None;
    }
    grid.first()?;
    let freq: Vec<f64> = grid.iter().map(|r| r[0]).collect();
    let (i, j, fraction) = hydro::frequency_bracket(&freq, omega);
    let cartesian = |[_, m, p]: [f64; 3]| [m * p.cos(), -m * p.sin()];
    let a = cartesian(grid[i]);
    let b = cartesian(grid[j]);
    let transfer: [f64; 2] = std::array::from_fn(|j| a[j] + fraction * (b[j] - a[j]));
    transfer.iter().all(|x| x.is_finite()).then_some(transfer)
}

/// Initial conditions and regular-wave settings. Defaults are those of
/// `demo_FSI-TDPF_sphere_reg_waves.cpp`. Set amplitude to zero for decay.
#[derive(Clone, Copy, Debug)]
pub struct HeaveConfig {
    pub mass: f64,
    /// Signed acceleration of the body in m/s². Fluid loads in
    /// [HeaveModel] are already dimensional.
    pub gravity: f64,
    pub position: f64,
    pub velocity: f64,
    /// Viscous damping to ground in N s/m.
    pub damping: f64,
    pub amplitude: f64,
    pub period: f64,
    pub phase: f64,
    /// Duration in seconds of a half-cosine ramp on excitation alone.
    pub ramp_duration: f64,
}

impl Default for HeaveConfig {
    fn default() -> Self {
        Self {
            mass: 261800.,
            gravity: -9.81,
            position: -2.,
            velocity: 0.,
            damping: 1e5,
            amplitude: 2.5,
            period: 5.,
            phase: 0.,
            ramp_duration: 0.,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeaveState {
    pub time: f64,
    pub position: f64,
    pub velocity: f64,
}

/// Incoming free-surface elevation (m), signed vertical forces (N) and
/// resulting acceleration (m/s²), together with both endpoint states.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeaveStep {
    pub start: HeaveState,
    pub end: HeaveState,
    pub elevation: f64,
    pub hydrostatic: f64,
    pub radiation: f64,
    pub excitation: f64,
    pub damping: f64,
    pub acceleration: f64,
}

/// Fully developed regular-wave response. The predicted position is
/// `mean + amplitude*cos(phase - omega*time + lag)`. Lag is in radians
/// relative to the incoming wave at the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegularResponse {
    pub mean: f64,
    pub amplitude: f64,
    pub lag: f64,
}

/// A single vertical degree of freedom with a finite history of velocity.
#[derive(Clone, Debug)]
pub struct Heave {
    model: HeaveModel,
    config: HeaveConfig,
    omega: f64,
    transfer: [f64; 2],
    widths: Vec<f64>,
    state: HeaveState,
    /// The shared radiation convolution; `None` without a kernel.
    memory: Option<hydro::RadiationMemory>,
}

impl Heave {
    pub fn new(model: HeaveModel, config: HeaveConfig) -> Option<Self> {
        let c = config;
        let omega = TAU / c.period;
        if ![
            c.mass,
            c.gravity,
            c.position,
            c.velocity,
            c.damping,
            c.amplitude,
            c.period,
            c.phase,
            c.ramp_duration,
            omega,
            model.reference_z,
            model.buoyancy,
            model.stiffness,
            model.added_mass,
            model.added_mass + c.mass,
            c.mass * c.gravity,
        ]
        .iter()
        .all(|x| x.is_finite())
            || c.mass <= 0.
            || c.damping < 0.
            || c.period <= 0.
            || c.amplitude < 0.
            || c.ramp_duration < 0.
            || model.buoyancy < 0.
            || model.stiffness < 0.
            || model.added_mass < 0.
        {
            return None;
        }
        let transfer = if c.amplitude == 0. && model.excitation.is_empty() {
            [0.; 2]
        } else {
            model.excitation_transfer(omega)?
        };
        let kernel = &model.radiation;
        if kernel.len() == 1
            || kernel.first().is_some_and(|r| r[0] != 0.)
            || kernel.iter().flatten().any(|x| !x.is_finite())
            || kernel.windows(2).any(|r| r[0][0] >= r[1][0])
        {
            return None;
        }
        // Trapezoid widths belong to the kernel grid, not the solver step.
        let lags: Vec<f64> = kernel.iter().map(|r| r[0]).collect();
        let widths = waves::widths(&lags);
        let memory = if kernel.is_empty() {
            None
        } else {
            let values = kernel.iter().map(|r| r[1]).collect();
            Some(hydro::RadiationMemory::new(
                lags,
                widths.clone(),
                values,
                1,
                MAX_HISTORY + 1,
            )?)
        };
        Some(Self {
            model,
            config,
            omega,
            transfer,
            widths,
            state: HeaveState {
                time: 0.,
                position: c.position,
                velocity: c.velocity,
            },
            memory,
        })
    }

    pub fn model(&self) -> &HeaveModel {
        &self.model
    }

    pub fn state(&self) -> HeaveState {
        self.state
    }

    #[cfg(test)]
    fn history_len(&self) -> usize {
        self.memory.as_ref().map_or(0, |m| m.len())
    }

    pub fn reset(&mut self) {
        if let Some(m) = &mut self.memory {
            m.clear();
        }
        self.state = HeaveState {
            time: 0.,
            position: self.config.position,
            velocity: self.config.velocity,
        };
    }

    /// Solve the fixed-step harmonic balance without advancing the body.
    /// Includes the same delayed-velocity interpolation and semi-implicit
    /// time discretization as [Self::step]. This is the response after any
    /// excitation ramp, assuming the transient decays. It does not check
    /// stability. Requires positive stiffness and more than two samples per
    /// wave period. A vanishing response is assigned zero lag.
    pub fn regular_response(&self, dt: f64) -> Option<RegularResponse> {
        let c = self.config;
        let angle = self.omega * dt;
        let k = self.model.stiffness;
        // Check the sample interval directly. Multiplying by omega can
        // round an exact half-period below pi.
        if !(angle > 0. && dt < 0.5 * c.period) || k <= 0. {
            return None;
        }
        let mean = self.model.reference_z + (self.model.buoyancy + c.mass * c.gravity) / k;
        // For exp(-i omega t), a delay of n steps multiplies velocity
        // by exp(i n angle). Interpolate neighboring samples before summing.
        let mut real = c.damping;
        let mut imag = 0.;
        for (&[lag, kernel], &width) in self.model.radiation.iter().zip(&self.widths) {
            // Count the current endpoint as well as every previous
            // sample required to interpolate this lag. Compare intervals
            // directly so that lag / (lag / max_steps) cannot round up.
            let max_steps = (MAX_HISTORY - 1) as f64;
            if dt < lag / max_steps {
                return None;
            }
            let steps = (lag / dt).min(max_steps);
            let n = steps.floor();
            let f = steps - n;
            let (s0, c0) = (n * angle).sin_cos();
            let (s1, c1) = ((n + 1.) * angle).sin_cos();
            real += kernel * width * (c0 + f * (c1 - c0));
            imag += kernel * width * (s0 + f * (s1 - s0));
        }
        // v(t) = (1-exp(i angle))*z(t)/dt. Combining both differences
        // gives a(t) = -(2 sin(angle/2)/dt)^2 * z(t).
        let half = (0.5 * angle).sin();
        let vr = 2. * half * half / dt;
        let vi = -angle.sin() / dt;
        let inertia = (c.mass + self.model.added_mass) * (2. * half / dt).powi(2);
        let dr = k - inertia + real * vr - imag * vi;
        let di = real * vi + imag * vr;
        let magnitude = dr.hypot(di);
        if !magnitude.is_finite() || magnitude <= f64::EPSILON * k.max(inertia) {
            return None;
        }
        let [re, im] = self.transfer;
        let amplitude = c.amplitude * re.hypot(im) / magnitude;
        let lag = if amplitude == 0. {
            0.
        } else {
            let phase = im.atan2(re) - di.atan2(dr);
            phase.sin().atan2(phase.cos())
        };
        (mean.is_finite() && amplitude.is_finite() && lag.is_finite()).then_some(RegularResponse {
            mean,
            amplitude,
            lag,
        })
    }

    /// The radiation force at the current state (N) and the number of older samples to
    /// keep, by the shared convolution of [hydro::RadiationMemory].
    fn radiation_force(&self) -> Option<(f64, usize)> {
        match &self.memory {
            None => Some((0., 0)),
            Some(m) => {
                let (keep, out) = m.compute(self.state.time, &[self.state.velocity])?;
                Some((0. - out[0], keep))
            }
        }
    }

    /// Advance the guided body with the incoming hydrodynamic force held
    /// constant and a semi-implicit velocity update. Invalid steps, numerical
    /// overflow and more than 100,001 retained samples leave state unchanged.
    pub fn step(&mut self, dt: f64) -> Option<HeaveStep> {
        let start = self.state;
        let time = start.time + dt;
        if !time.is_finite() || time <= start.time {
            return None;
        }
        let c = self.config;
        let theta = c.phase - self.omega * start.time;
        let elevation = c.amplitude * theta.cos();
        let ramp = if start.time < c.ramp_duration {
            0.5 * (1. - (PI * start.time / c.ramp_duration).cos())
        } else {
            1.
        };
        let excitation =
            (self.transfer[0] * elevation - self.transfer[1] * (c.amplitude * theta.sin())) * ramp;
        let hydrostatic =
            self.model.buoyancy - self.model.stiffness * (start.position - self.model.reference_z);
        let (radiation, keep) = self.radiation_force()?;
        let damping = -c.damping * start.velocity;
        let force = hydrostatic + radiation + excitation + damping + c.mass * c.gravity;
        let acceleration = force / (c.mass + self.model.added_mass);
        let velocity = start.velocity + dt * acceleration;
        let position = start.position + dt * velocity;
        if ![position, velocity, acceleration]
            .iter()
            .all(|x| x.is_finite())
        {
            return None;
        }
        if let Some(m) = &mut self.memory {
            m.commit(start.time, vec![start.velocity], keep);
        }
        let end = HeaveState {
            time,
            position,
            velocity,
        };
        self.state = end;
        Some(HeaveStep {
            start,
            end,
            elevation,
            hydrostatic,
            radiation,
            excitation,
            damping,
            acceleration,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(radiation: Vec<[f64; 2]>) -> HeaveModel {
        HeaveModel {
            reference_z: 0.,
            buoyancy: 0.,
            stiffness: 1e3,
            added_mass: 10.,
            excitation: vec![],
            radiation,
        }
    }

    /// `RadiationRirfConvolution::PruneHistory` drops the oldest sample while the one
    /// after it is strictly older than the horizon, so a sample exactly on the horizon
    /// keeps one older sample.
    #[test]
    fn heave_prunes_history_as_seastack() {
        let config = HeaveConfig {
            amplitude: 0.,
            mass: 100.,
            ..HeaveConfig::default()
        };
        let mut heave = Heave::new(model(vec![[0., 1.], [0.5, 2.], [1., 3.]]), config).unwrap();
        for _ in 0..9 {
            heave.step(0.25).unwrap();
        }
        // Recorded at 2.0 with the horizon at 1.0: samples 2.0, 1.75, ..., 1.0 and 0.75.
        assert_eq!(heave.history_len(), 6);
    }
}
