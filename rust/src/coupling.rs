//! In-process explicit and implicit exchanges for `demo_PRECICE_sphere_drop.cpp`.
//! The sphere uses one vertex with vertical motion and loading.
//! The independent interface map transfers vectors between 3D meshes.
//! The fixed-point controller and nearest-neighbor map run locally.
//! No preCICE runtime, socket transport or XML parser is needed.

use crate::math::Vec3;

/// The demo's `Fluid_BUOY` participant. The free surface is z = 0.
#[derive(Clone, Copy, Debug)]
pub struct Buoyancy {
    pub radius: f64,
    pub density: f64,
    pub drag_coefficient: f64,
    /// Positive magnitude used to calculate displaced weight.
    pub gravity: f64,
}

impl Default for Buoyancy {
    fn default() -> Self {
        Self {
            radius: 0.12,
            density: 1000.,
            drag_coefficient: 0.47,
            gravity: 9.81,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FluidLoad {
    /// Signed depth of the bottom of the sphere, capped at its diameter.
    /// Dry samples retain a negative depth as in the demo's CFD output.
    pub depth: f64,
    pub buoyancy: f64,
    /// Signed force opposing the vertical velocity.
    pub drag: f64,
    /// Net vertical force on the sphere in newtons.
    pub force: f64,
}

impl Buoyancy {
    fn valid(self) -> bool {
        self.radius > 0.
            && (2. * self.radius).is_finite()
            && self.density.is_finite()
            && self.density > 0.
            && self.gravity.is_finite()
            && self.gravity >= 0.
            && self.drag_coefficient.is_finite()
            && self.drag_coefficient >= 0.
    }

    fn depth(self, height: f64) -> f64 {
        (self.radius - height).min(2. * self.radius)
    }

    /// Evaluate the signed load at the incoming center height and speed.
    /// The demo uses the full projected disk for drag as soon as the sphere
    /// is wet, even for a very small submerged cap.
    pub fn sample(self, height: f64, velocity: f64) -> Option<FluidLoad> {
        if !self.valid() || !height.is_finite() || !velocity.is_finite() {
            return None;
        }
        let h = self.depth(height);
        let (buoyancy, drag) = if h > 0. {
            let r = self.radius;
            let pi = std::f64::consts::PI;
            let volume = pi * h * h * (r - (1. / 3.) * h);
            let magnitude =
                0.5 * self.drag_coefficient * self.density * velocity * velocity * (pi * r * r);
            (
                self.density * self.gravity * volume,
                if velocity < 0. { magnitude } else { -magnitude },
            )
        } else {
            (0., 0.)
        };
        let force = buoyancy + drag;
        force.is_finite().then_some(FluidLoad {
            depth: h,
            buoyancy,
            drag,
            force,
        })
    }
}

/// Defaults follow the explicit XML and Solid YAML from `data/precice/sphere_drop`.
#[derive(Clone, Copy, Debug)]
pub struct SphereDropConfig {
    pub fluid: Buoyancy,
    pub mass: f64,
    /// Signed solid acceleration, distinct from the fluid gravity magnitude.
    pub gravity: f64,
    pub height: f64,
    pub velocity: f64,
    /// Window in seconds, at most 0.01 as in the explicit fluid participant.
    pub window_size: f64,
    pub windows: u32,
    /// Maximum HHT substep within each exchange window.
    pub solid_step: f64,
}

impl Default for SphereDropConfig {
    fn default() -> Self {
        Self {
            fluid: Buoyancy::default(),
            mass: 3.522,
            gravity: -9.8,
            height: 0.18,
            velocity: 0.,
            window_size: 0.001,
            windows: 1000,
            solid_step: 0.001,
        }
    }
}

/// The participants share a clock at every accepted boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DropState {
    /// Number of completed windows.
    pub window: u32,
    pub time: f64,
    pub height: f64,
    pub velocity: f64,
    /// HHT history, initially zero.
    pub acceleration: f64,
}

/// Both impulses integrate the exchanged load alone, excluding gravity.
/// HHT weights the incoming acceleration too, so the solid's velocity
/// increment is generally not the net external impulse divided by mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exchange {
    pub start: DropState,
    pub end: DropState,
    pub substeps: u32,
    pub depth: f64,
    pub force: f64,
    pub solid_impulse: f64,
    pub fluid_impulse: f64,
}

/// A serial interface with one pending window at a time. Staging
/// keeps the last accepted position, speed, acceleration and time intact.
#[derive(Clone, Debug)]
pub struct SphereDrop {
    config: SphereDropConfig,
    state: DropState,
    pending: Option<Exchange>,
}

impl SphereDrop {
    /// Rejects invalid settings and windows requiring over 100,000 substeps.
    pub fn new(config: SphereDropConfig) -> Option<Self> {
        let c = config;
        if !c.fluid.valid()
            || !c.mass.is_finite()
            || c.mass <= 0.
            || !(c.gravity * c.mass).is_finite()
            || !c.height.is_finite()
            || !c.velocity.is_finite()
            || c.windows == 0
            || !(c.window_size > 0. && c.window_size <= 0.01)
            || !c.solid_step.is_finite()
            || c.solid_step <= 0.
            || c.window_size / c.solid_step > 100_000.
        {
            return None;
        }
        Some(Self {
            config,
            state: DropState {
                window: 0,
                time: 0.,
                height: c.height,
                velocity: c.velocity,
                acceleration: 0.,
            },
            pending: None,
        })
    }

    pub fn state(&self) -> DropState {
        self.state
    }

    pub fn fluid(&self) -> Buoyancy {
        self.config.fluid
    }

    /// The fluid reads the start state. The solid reads the force at
    /// WINDOW_END, so this same window consumes the newly computed load.
    pub fn trial(&mut self) -> Option<Exchange> {
        let load = self
            .fluid()
            .sample(self.state.height, self.state.velocity)?;
        self.trial_with_force(load.force)
    }

    /// Stage a window with a caller-provided vertical interface force in N.
    /// The load replaces the previous one and is held for every solid substep.
    pub fn trial_with_force(&mut self, force: f64) -> Option<Exchange> {
        let exchange = self.solid_trial(force)?;
        self.pending = Some(exchange);
        Some(exchange)
    }

    fn solid_trial(&self, force: f64) -> Option<Exchange> {
        let c = self.config;
        if self.pending.is_some() || self.state.window == c.windows || !force.is_finite() {
            return None;
        }
        let mut end = self.state;
        end.window += 1;
        end.time += c.window_size;
        // ChTimestepperHHT with alpha=-0.2 for a free translating mass.
        // The accumulator has the same value in both force evaluations.
        let acceleration = (c.mass * c.gravity + force) / c.mass;
        let beta = 0.36;
        let gamma = 0.7;
        let mut substeps = 0;
        for h in steps(c.window_size, c.solid_step) {
            end.height = end.height
                + end.velocity * h
                + end.acceleration * (h * h * (0.5 - beta))
                + acceleration * (h * h * beta);
            end.velocity =
                end.velocity + end.acceleration * (h * (1. - gamma)) + acceleration * (h * gamma);
            end.acceleration = acceleration;
            substeps += 1;
        }
        if !end.height.is_finite() || !end.velocity.is_finite() || !end.acceleration.is_finite() {
            return None;
        }
        let solid_impulse = force * c.window_size;
        Some(Exchange {
            start: self.state,
            end,
            substeps,
            depth: c.fluid.depth(self.state.height),
            force,
            solid_impulse,
            fluid_impulse: -solid_impulse,
        })
    }

    /// Commit the current trial and advance both participants together.
    pub fn accept(&mut self) -> Option<Exchange> {
        let exchange = self.pending.take()?;
        self.state = exchange.end;
        Some(exchange)
    }

    /// Discard a trial so the same window can be solved again.
    pub fn reject(&mut self) -> bool {
        self.pending.take().is_some()
    }

    /// Evaluate and commit one complete window without an intervening trial.
    pub fn step(&mut self) -> Option<Exchange> {
        self.trial()?;
        self.accept()
    }
}

// Use the substep count to compute time remaining. Repeatedly subtracting
// the cap can create a spurious last step in a nominally divisible window.
fn steps(width: f64, cap: f64) -> impl Iterator<Item = f64> {
    (0..100_000)
        .map(move |i| (width - f64::from(i) * cap).min(cap))
        .take_while(|&dt| dt > 0.)
}

/// Controls for the local serial implicit driver. The first estimate is
/// the fluid force at the accepted state. A relaxed fixed-point update
/// corrects that estimate using each candidate's end-state fluid response.
#[derive(Clone, Copy, Debug)]
pub struct IterationSettings {
    /// Maximum fluid participant step in seconds, at most 0.01.
    pub fluid_step: f64,
    /// Absolute tolerance on the exchanged force residual (N).
    pub tolerance: f64,
    /// Fraction of the residual applied per iteration in `(0, 1]`.
    pub relaxation: f64,
    pub max_iterations: u32,
}

impl Default for IterationSettings {
    fn default() -> Self {
        Self {
            fluid_step: 0.01,
            tolerance: 1e-7,
            relaxation: 1.,
            max_iterations: 50,
        }
    }
}

/// A single tentative solve of the entire window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Iteration {
    /// Held trial load and resulting HHT state.
    pub exchange: Exchange,
    /// Fluid sampled at the tentative end state.
    pub response: FluidLoad,
    /// Signed difference `response.force - exchange.force` in N.
    pub residual: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImplicitWindow {
    /// A converged trial is staged until the caller accepts or rejects it.
    pub converged: bool,
    /// Solid and fluid step durations from the common window start.
    pub solid_steps: Vec<f64>,
    pub fluid_steps: Vec<f64>,
    pub iterations: Vec<Iteration>,
}

impl SphereDrop {
    /// Stage an in-process implicit window, advancing the solid first.
    /// Each participant clips its independent steps at the same endpoint.
    /// The second participant samples WINDOW_END, so the algebraic fluid
    /// response is identical on every fluid substep and is evaluated once.
    ///
    /// Every retry starts from the full accepted state including the HHT
    /// acceleration. Exhaustion returns an unconverged trace with nothing
    /// pending. Invalid settings, nonfinite values or an already pending
    /// window return `None` without changing either state. There are at most
    /// 100,000 steps per participant per iteration and 1,000 iterations.
    pub fn trial_implicit(&mut self, settings: IterationSettings) -> Option<ImplicitWindow> {
        let c = self.config;
        let s = settings;
        if self.pending.is_some()
            || self.state.window == c.windows
            || !(s.fluid_step > 0. && s.fluid_step <= 0.01)
            || c.window_size / s.fluid_step > 100_000.
            || !(s.tolerance > 0. && s.tolerance.is_finite())
            || !(s.relaxation > 0. && s.relaxation <= 1.)
            || !(1..=1000).contains(&s.max_iterations)
        {
            return None;
        }
        let mut trace = ImplicitWindow {
            converged: false,
            solid_steps: steps(c.window_size, c.solid_step).collect(),
            fluid_steps: steps(c.window_size, s.fluid_step).collect(),
            iterations: Vec::new(),
        };
        let mut force = c
            .fluid
            .sample(self.state.height, self.state.velocity)?
            .force;
        for _ in 0..s.max_iterations {
            let exchange = self.solid_trial(force)?;
            let response = c.fluid.sample(exchange.end.height, exchange.end.velocity)?;
            let residual = response.force - force;
            if !residual.is_finite() {
                return None;
            }
            trace.iterations.push(Iteration {
                exchange,
                response,
                residual,
            });
            if residual.abs() <= s.tolerance {
                self.pending = Some(exchange);
                trace.converged = true;
                break;
            }
            force += s.relaxation * residual;
        }
        Some(trace)
    }
}

/// Fixed correspondence between solid and fluid reference vertices, as
/// used by the sphere drop's nearest-neighbor coupling configuration.
/// The same map transfers kinematics and transposes the load transfer.
#[derive(Clone, Debug)]
pub struct InterfaceMap {
    solid_count: usize,
    indices: Vec<usize>,
}

impl InterfaceMap {
    /// For each fluid vertex choose the nearest solid vertex, preferring
    /// the first index for an exact tie. At most 100,000 vertices per side
    /// and 16 million pair comparisons for the direct search.
    pub fn new(solid: &[Vec3], fluid: &[Vec3]) -> Option<Self> {
        if solid.is_empty()
            || fluid.is_empty()
            || solid.len().max(fluid.len()) > 100_000
            || solid.len().checked_mul(fluid.len())? > 16_000_000
            || !solid.iter().chain(fluid).all(|v| v.is_finite())
        {
            return None;
        }
        let mut indices = Vec::with_capacity(fluid.len());
        for &target in fluid {
            let mut best = f64::INFINITY;
            let mut index = 0;
            for (i, &source) in solid.iter().enumerate() {
                let distance = (target - source).norm();
                if distance < best {
                    best = distance;
                    index = i;
                }
            }
            if !best.is_finite() {
                return None;
            }
            indices.push(index);
        }
        Some(Self {
            solid_count: solid.len(),
            indices,
        })
    }

    /// Solid vertex index for each fluid vertex, in input order.
    pub fn indices(&self) -> &[usize] {
        &self.indices
    }

    /// Interpolate solid quantities such as position or velocity to the fluid.
    pub fn consistent(&self, solid: &[Vec3]) -> Option<Vec<Vec3>> {
        if solid.len() != self.solid_count || !solid.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(self.indices.iter().map(|&i| solid[i]).collect())
    }

    /// Sum fluid-side loads onto the solid. Preserves total force and
    /// discrete interface work with `consistent` velocities. The caller
    /// determines the sign convention of the loads.
    pub fn conservative(&self, fluid: &[Vec3]) -> Option<Vec<Vec3>> {
        if fluid.len() != self.indices.len() {
            return None;
        }
        let mut loads = vec![Vec3::ZERO; self.solid_count];
        for (&i, &force) in self.indices.iter().zip(fluid) {
            loads[i] += force;
            if !loads[i].is_finite() {
                return None;
            }
        }
        Some(loads)
    }

    /// Apply the mapped fluid forces at the current world positions of
    /// the solid vertices. Return total force and moment about `center`.
    pub fn resultant(
        &self,
        fluid: &[Vec3],
        positions: &[Vec3],
        center: Vec3,
    ) -> Option<(Vec3, Vec3)> {
        if positions.len() != self.solid_count || !center.is_finite() {
            return None;
        }
        let mut force = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        for (&point, load) in positions.iter().zip(self.conservative(fluid)?) {
            force += load;
            moment += (point - center).cross(load);
        }
        (force.is_finite() && moment.is_finite()).then_some((force, moment))
    }
}
