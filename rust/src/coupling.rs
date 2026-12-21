//! In-process, fluid-first serial exchange for `demo_PRECICE_sphere_drop.cpp`.
//! A single 3D interface vertex carries only vertical motion and loading.
//! There is no preCICE runtime, socket transport, or implicit iteration here.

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
    /// One fluid evaluation per window, at most 0.01 s as in ParticipantCFD.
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

/// A serial-explicit interface with one pending window at a time. Staging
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
        let mut left = c.window_size;
        while left > 0. {
            let h = left.min(c.solid_step);
            end.height = end.height
                + end.velocity * h
                + end.acceleration * (h * h * (0.5 - beta))
                + acceleration * (h * h * beta);
            end.velocity =
                end.velocity + end.acceleration * (h * (1. - gamma)) + acceleration * (h * gamma);
            end.acceleration = acceleration;
            substeps += 1;
            left = c.window_size - f64::from(substeps) * c.solid_step;
        }
        if !end.height.is_finite() || !end.velocity.is_finite() || !end.acceleration.is_finite() {
            return None;
        }
        let solid_impulse = force * c.window_size;
        self.pending = Some(Exchange {
            start: self.state,
            end,
            substeps,
            depth: c.fluid.depth(self.state.height),
            force,
            solid_impulse,
            fluid_impulse: -solid_impulse,
        });
        self.pending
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
