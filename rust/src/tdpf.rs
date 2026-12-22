//! One-axis potential-flow heave in regular waves or still water.
//!
//! Uses the sequential exchange of `ChFsiSystemTDPF`. The force is sampled
//! once at the beginning of each step. The guided body then advances with
//! infinite-frequency added mass and a linear damper. The radiation history
//! follows SEA-Stack's unprocessed RIRF convolution. This model assumes a
//! single wave heading and omits all coupling to the other five rigid DOFs.

use std::{
    collections::VecDeque,
    f64::consts::{PI, TAU},
};

// The heave model follows SEA-Stack c02556b563fa7f52209afca38f350637edd57848,
// Copyright (c) 2026 Simocean Ltd. and The National Laboratory of the Rockies
// (NLR). See rust/seastack-LICENSE for the MIT terms.

pub mod bemio;
pub mod floating;
pub mod hydro;
pub mod rm3;
// Preserve exact decimal phases from the source BEMIO datasets.
#[allow(clippy::approx_constant)]
mod rm3_data;
#[allow(clippy::approx_constant)]
mod sphere;
pub mod waves;

/// Limit on retained velocity samples, including the extra interpolation
/// point before the start of the kernel's time horizon.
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
    let first = grid.first()?[0];
    let last = grid.last()?[0];
    let index = if grid.len() > 1 {
        (omega.clamp(first, last) - first) / (last - first) * (grid.len() - 1) as f64
    } else {
        0.
    };
    let i = (index as usize).min(grid.len().saturating_sub(2));
    let fraction = (index - i as f64).clamp(0., 1.);
    let cartesian = |[_, m, p]: [f64; 3]| [m * p.cos(), -m * p.sin()];
    let a = cartesian(grid[i]);
    let b = cartesian(grid[(i + 1).min(grid.len() - 1)]);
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
    history: VecDeque<(f64, f64)>,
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
        let mut widths = vec![0.; kernel.len()];
        for (i, pair) in kernel.windows(2).enumerate() {
            let half = 0.5 * (pair[1][0] - pair[0][0]);
            widths[i] += half;
            widths[i + 1] += half;
        }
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
            history: VecDeque::new(),
        })
    }

    pub fn model(&self) -> &HeaveModel {
        &self.model
    }

    pub fn state(&self) -> HeaveState {
        self.state
    }

    pub fn reset(&mut self) {
        self.history.clear();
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

    fn radiation_force(&self) -> f64 {
        // Newest first. Treat the incoming sample as part of the history
        // without committing it until the entire update has succeeded.
        let mut newer = (self.state.time, self.state.velocity);
        let mut older = self.history.iter().copied().peekable();
        let mut force = 0.;
        for (&[lag, k], &width) in self.model.radiation.iter().zip(&self.widths) {
            let query = self.state.time - lag;
            while older.peek().is_some_and(|sample| sample.0 > query) {
                newer = older.next().unwrap();
            }
            let Some(&(t, v)) = older.peek() else {
                break;
            };
            let speed = if query == t {
                v
            } else if query == newer.0 {
                newer.1
            } else {
                let weight = (newer.0 - query) / (newer.0 - t);
                weight * v + (1. - weight) * newer.1
            };
            force -= k * (speed * width);
        }
        force
    }

    /// Advance the guided body with the incoming hydrodynamic force held
    /// constant and a semi-implicit velocity update. Invalid steps, numerical
    /// overflow and more than 100,000 retained samples leave state unchanged.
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
        let radiation = self.radiation_force();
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
        if let Some([last, _]) = self.model.radiation.last() {
            // Preserve an older bracket unless the horizon itself was sampled.
            let cutoff = start.time - last;
            let mut keep = self.history.len();
            while keep > 1 && self.history[keep - 2].0 <= cutoff {
                keep -= 1;
            }
            if keep >= MAX_HISTORY {
                return None;
            }
            self.history.truncate(keep);
            self.history.push_front((start.time, start.velocity));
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
