//! RM3 float and spar-plate heave, based on demo_FSI-TDPF_rm3_reg_waves.
//!
//! Keep the two vertical coordinates, including the independent off-diagonal
//! added masses and both cross-radiation kernels. The nonhydrodynamic top
//! sphere follows the plate vertically. Its bearing force is recovered from
//! the constrained equation. All other degrees of freedom are suppressed.
//! All arrays are in float, plate order. Units are SI, positive upward.

use super::{
    excitation_transfer,
    rm3_data::{BODIES, EXCITATION, RADIATION, WATER},
    VecDeque, MAX_HISTORY, PI, TAU,
};

const TOP: f64 = (4. / 3.) * PI * 8. * 100.;
const MASS: [f64; 2] = [725834., 886691. + TOP];

#[derive(Clone, Copy, Debug)]
pub struct Rm3Config {
    /// Incident wave amplitude (m), or zero for still water.
    pub amplitude: f64,
    /// Wave period (s).
    pub period: f64,
    /// Initial wave phase (rad).
    pub phase: f64,
    /// Linear power take-off damping between float and plate (N s/m).
    pub damping: f64,
}

impl Default for Rm3Config {
    fn default() -> Self {
        Self {
            amplitude: 1.,
            period: 3.,
            phase: 0.,
            damping: 0.,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rm3State {
    pub time: f64,
    pub position: [f64; 2],
    pub velocity: [f64; 2],
    pub acceleration: [f64; 2],
    /// Revolute constraint force on the top sphere (N).
    pub bearing_force: f64,
}

impl Default for Rm3State {
    fn default() -> Self {
        Self {
            time: 0.,
            position: [BODIES[0][1], BODIES[1][1]],
            velocity: [0.; 2],
            acceleration: [0.; 2],
            bearing_force: 0.,
        }
    }
}

impl Rm3State {
    /// Increment in vertical separation relative to the initial configuration.
    pub fn stroke(self) -> f64 {
        self.position[0] - self.position[1] - (BODIES[0][1] - BODIES[1][1])
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rm3Step {
    pub start: Rm3State,
    pub end: Rm3State,
    /// Buoyancy including linear restoring, sampled at start of step (N).
    pub hydrostatic: [f64; 2],
    /// Wave excitation at start of step (N).
    pub excitation: [f64; 2],
    /// Total memory force at start of step (N).
    pub radiation: [f64; 2],
    /// Portion of each memory force due to the other body (N).
    pub cross_radiation: [f64; 2],
    /// End-of-step force on the float from the power take-off (N).
    pub pto_force: f64,
}

pub struct Rm3 {
    config: Rm3Config,
    state: Rm3State,
    omega: f64,
    transfer: [[f64; 2]; 2],
    history: VecDeque<(f64, [f64; 2])>,
}

impl Rm3 {
    /// Use the unscaled zero-heading BEMIO data in `data/fsi-tdpf/rm3/rm3.h5`.
    pub fn new(config: Rm3Config) -> Option<Self> {
        if ![
            config.amplitude,
            config.period,
            config.phase,
            config.damping,
        ]
        .iter()
        .all(|v| v.is_finite())
            || config.amplitude < 0.
            || config.period <= 0.
            || config.damping < 0.
        {
            return None;
        }
        let omega = TAU / config.period;
        let transfer = |i: usize| {
            let rows: Vec<_> = EXCITATION
                .iter()
                .map(|r| [r[0], r[i] * (WATER[0] * WATER[1]), r[i + 1]])
                .collect();
            excitation_transfer(&rows, omega)
        };
        Some(Self {
            config,
            state: Rm3State::default(),
            omega,
            transfer: [transfer(1)?, transfer(3)?],
            history: VecDeque::new(),
        })
    }

    pub fn state(&self) -> Rm3State {
        self.state
    }

    pub fn reset(&mut self) {
        self.history.clear();
        self.state = Rm3State::default();
    }

    fn memory(&self) -> ([f64; 2], [f64; 2]) {
        // SEA-Stack RIRF convolution. Each body uses the same interpolation
        // bracket. Accumulate in delay, source body, receiving body order.
        let mut newer = (self.state.time, self.state.velocity);
        let mut older = self.history.iter().copied().peekable();
        let mut total = [0.; 2];
        let mut cross = [0.; 2];
        for (i, row) in RADIATION.iter().enumerate() {
            let query = self.state.time - row[0];
            while older.peek().is_some_and(|s| s.0 > query) {
                newer = older.next().unwrap();
            }
            let Some(&(t, v)) = older.peek() else {
                break;
            };
            let w = (newer.0 - query) / (newer.0 - t);
            let width = 0.5
                * (RADIATION[(i + 1).min(RADIATION.len() - 1)][0]
                    - RADIATION[i.saturating_sub(1)][0]);
            for (source, speed) in v.iter().enumerate() {
                let scale = (w * speed + (1. - w) * newer.1[source]) * width;
                for body in 0..2 {
                    let f = -(row[1 + 2 * body + source] * WATER[0]) * scale;
                    total[body] += f;
                    if body != source {
                        cross[body] += f;
                    }
                }
            }
        }
        (total, cross)
    }

    /// Sequential force exchange and implicit HHT update with Chrono's
    /// default alpha = -0.2. Failed steps do not advance radiation history.
    pub fn step(&mut self, dt: f64) -> Option<Rm3Step> {
        let start = self.state;
        let time = start.time + dt;
        if !time.is_finite() || time <= start.time {
            return None;
        }
        let [rho, g] = WATER;
        let theta = self.config.phase - self.omega * start.time;
        let excitation = self.transfer.map(|[re, im]| {
            re * (self.config.amplitude * theta.cos()) - im * (self.config.amplitude * theta.sin())
        });
        let hydrostatic: [f64; 2] = std::array::from_fn(|i| {
            let [volume, z, area, _, _] = BODIES[i];
            rho * g * volume - rho * g * (area * (start.position[i] - z))
        });
        let (radiation, cross_radiation) = self.memory();
        // Both HHT force evaluations see the same hydrodynamic and gravity loads.
        // The TSDA sees both old and new relative speeds. Eliminate its
        // velocity dependence in the 2x2 mass system, retaining A01 != A10.
        let damp = self.config.damping;
        let delta = start.velocity[0] - start.velocity[1];
        let pto =
            -damp * (delta + 0.8 * (0.3 * dt) * (start.acceleration[0] - start.acceleration[1]));
        let k = damp * (0.8 * 0.7 * dt);
        let a = MASS[0] + rho * BODIES[0][3] + k;
        let b = rho * BODIES[0][4] - k;
        let c = rho * BODIES[1][3] - k;
        let d = MASS[1] + rho * BODIES[1][4] + k;
        let det = a * d - b * c;
        if !det.is_finite() || det <= 0. {
            return None;
        }
        let net = |i: usize| hydrostatic[i] + excitation[i] + radiation[i] - g * MASS[i];
        let (f, h) = (net(0) + pto, net(1) - pto);
        let acceleration = [(d * f - b * h) / det, (a * h - c * f) / det];
        let velocity: [f64; 2] = std::array::from_fn(|i| {
            start.velocity[i] + dt * (0.3 * start.acceleration[i] + 0.7 * acceleration[i])
        });
        let position: [f64; 2] = std::array::from_fn(|i| {
            start.position[i]
                + dt * start.velocity[i]
                + dt * dt * (0.14 * start.acceleration[i] + 0.36 * acceleration[i])
        });
        let pto_force = -damp * (velocity[0] - velocity[1]);
        let bearing_force = (TOP * (g + acceleration[1]) - 0.2 * start.bearing_force) / 0.8;
        let end = Rm3State {
            time,
            position,
            velocity,
            acceleration,
            bearing_force,
        };
        if ![
            position,
            velocity,
            acceleration,
            hydrostatic,
            excitation,
            radiation,
            cross_radiation,
            [bearing_force, pto_force],
        ]
        .iter()
        .flatten()
        .all(|v| v.is_finite())
            || !end.stroke().is_finite()
        {
            return None;
        }
        let cutoff = start.time - RADIATION.last()?[0];
        let mut keep = self.history.len();
        while keep > 1 && self.history[keep - 2].0 <= cutoff {
            keep -= 1;
        }
        if keep >= MAX_HISTORY {
            return None;
        }
        self.history.truncate(keep);
        self.history.push_front((start.time, start.velocity));
        self.state = end;
        Some(Rm3Step {
            start,
            end,
            hydrostatic,
            excitation,
            radiation,
            cross_radiation,
            pto_force,
        })
    }
}
