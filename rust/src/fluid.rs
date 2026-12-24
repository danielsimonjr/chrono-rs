//! CPU weakly compressible SPH for equal-mass fluid particles and prescribed walls.
//!
//! Implements the laminar and unilateral artificial viscosity laws of `CfdCalcDvDt_D` in
//! `src/chrono_fsi/sph/physics/SphForceWCSPH.cu`. Uses continuity to evolve
//! density. Defaults to an isothermal equation of state and cubic spline.
//! Use a fixed step or [Fluid::step_adaptive]. [Fluid::set_stabilization] enables
//! optional delta-SPH density diffusion and XSPH transport. Both default to
//! zero. Use [Fluid::step_markers] for Adami boundaries and
//! [Fluid::set_periodic_domain] to connect opposite sides of the domain.
//! [Fluid::set_shifting] adds PPST or diffusion-based redistribution.
//! [Fluid::set_consistency] enables corrected gradients and Laplacians.
//! [Fluid::diagnostics] estimates forces, surface status and density.
//! Use [Fluid::set_density_reinitialization] for periodic corrections.

mod consistency;
mod density;
mod piston;
mod shifting;
mod timestep;
pub use density::{DensityMethod, Diagnostic, SurfaceBin, SurfaceGrid};

/// Particles of one fluid. A step stores about 400 bytes per particle, so a
/// wasm32 instance holds at most 2^16 particles and, with the same count of
/// boundary markers and [crate::neighbors::MAX_PAIRS] pairs, stays below 96 MiB.
/// Elsewhere the bound is the largest vector of particles.
pub const MAX_PARTICLES: usize = if cfg!(target_arch = "wasm32") {
    1 << 16
} else {
    isize::MAX as usize / size_of::<Particle>()
};
pub use piston::{Piston, PistonStep, WaveTankStep};
use shifting::ShiftSum;
pub use shifting::Shifting;
pub use timestep::StepLimits;

use crate::{
    math::Vec3,
    neighbors::{NeighborGrid, PeriodicDomain},
    sph::{
        boundary::{AdamiSums, EPSILON},
        Eos, Kernel,
    },
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
    pub density: f64,
    pub pressure: f64,
}

/// Kinematics of a boundary condition enforcing (BCE) point at step start.
/// For stationary walls, leave velocity and acceleration at their zero defaults.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Marker {
    pub position: Vec3,
    pub velocity: Vec3,
    pub acceleration: Vec3,
}

impl Marker {
    fn at(self, t: f64, model: Model) -> Result<Self, Error> {
        let velocity = self.velocity + self.acceleration * t;
        let motion = (self.velocity + self.acceleration * (0.5 * t)) * t;
        let position = model.marker_position(self.position, motion);
        if !position.is_finite() || !velocity.is_finite() || !self.acceleration.is_finite() {
            return Err(Error::InvalidState);
        }
        Ok(Self {
            position,
            velocity,
            acceleration: self.acceleration,
        })
    }
}

// CfdAdamiBC_D: the ghost state of a wall marker from its fluid-only sums. Wall markers never contribute
// to each other's extrapolation, even when several layers occupy one kernel support.
fn ghost(sums: AdamiSums, model: Model, marker: Marker) -> Result<Particle, Error> {
    if sums.weight <= EPSILON {
        return Ok(Particle {
            position: marker.position,
            velocity: Vec3::ZERO,
            pressure: 0.,
            density: model.rest_density,
        });
    }
    let accel = model.gravity - marker.acceleration;
    let velocity = sums.mirrored_velocity(2. * marker.velocity);
    let pressure = sums.extrapolated_pressure(accel);
    let density = model.eos.density(
        pressure,
        model.rest_density,
        model.sound_speed,
        model.base_pressure,
    );
    if !velocity.is_finite() || !pressure.is_finite() || !density.is_finite() || density <= 0. {
        return Err(Error::InvalidState);
    }
    Ok(Particle {
        position: marker.position,
        velocity,
        pressure,
        density,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidStep,
    InvalidGrid,
    InvalidState,
}

/// Explicit fluid integration schemes in Chrono's SphFluidDynamics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Integrator {
    /// Forward Euler, using the initial force and transport velocity.
    Euler,
    /// RK2 using the predicted half-step velocity for advection.
    #[default]
    Midpoint,
    /// Chrono's two-stage position update with initial velocity and
    /// half-step acceleration. Shifting is evaluated at the midpoint.
    Symplectic,
}

#[derive(Clone, Copy, Debug)]
struct Model {
    kernel: Kernel,
    eos: Eos,
    base_pressure: f64,
    h: f64,
    mass: f64,
    rest_density: f64,
    sound_speed: f64,
    viscosity: f64,
    artificial_viscosity: Option<f64>,
    domain: Option<PeriodicDomain>,
    delta_sph: f64,
    xsph: f64,
    shifting: Option<Shifting>,
    consistency_volume: Option<f64>,
    gravity: Vec3,
}

impl Model {
    fn displacement(self, a: Vec3, b: Vec3) -> Vec3 {
        match self.domain {
            Some(domain) => domain.displacement(a, b),
            None => a - b,
        }
    }

    // The periodic displacement routine reduces the operands separately
    // before summing them. A large world coordinate can otherwise absorb
    // an entire attachment offset or a midpoint's worth of wall motion.
    fn marker_position(self, origin: Vec3, offset: Vec3) -> Vec3 {
        self.displacement(origin, -offset)
    }

    // `pressure` None takes the equation-of-state pressure of `density`.
    fn particle(
        self,
        position: Vec3,
        velocity: Vec3,
        density: f64,
        pressure: Option<f64>,
    ) -> Option<Particle> {
        let position = self.domain.map_or(position, |domain| domain.wrap(position));
        let pressure = pressure.unwrap_or_else(|| {
            self.eos.pressure(
                density,
                self.rest_density,
                self.sound_speed,
                self.base_pressure,
            )
        });
        (position.is_finite()
            && velocity.is_finite()
            && density > 0.
            && density.is_finite()
            && pressure.is_finite())
        .then_some(Particle {
            position,
            velocity,
            density,
            pressure,
        })
    }
}

#[derive(Clone, Copy, Debug)]
struct Rate {
    // Transport velocity for position integration, including any XSPH shift.
    velocity: Vec3,
    acceleration: Vec3,
    density_rate: f64,
}

// Retain stage buffers across steps, including the grid used for both passes.
#[derive(Clone, Default, Debug)]
struct Workspace {
    grid: NeighborGrid,
    positions: Vec<Vec3>,
    density_sums: Vec<density::Sums>,
    stencil: consistency::Stencil,
    rates: Vec<Rate>,
    shifts: Vec<ShiftSum>,
    walls: Vec<Marker>,
    averages: Vec<AdamiSums>,
    ghosts: Vec<Particle>,
}

#[derive(Clone, Copy)]
enum Evaluation<'a> {
    Initial,
    Estimate,
    Correct {
        offset: f64,
        // Only the symplectic corrector uses the initial physical velocity.
        initial: Option<&'a [Particle]>,
    },
}

impl Workspace {
    // Density corrections and force evaluations use the same positions,
    // minimum-image convention and strict kernel support cutoff.
    fn prepare_grid(
        &mut self,
        model: Model,
        particles: &[Particle],
        markers: &[Marker],
        offset: f64,
    ) -> Result<(), Error> {
        self.positions.clear();
        self.positions.extend(particles.iter().map(|p| p.position));
        self.walls.clear();
        for &marker in markers {
            let wall = marker.at(offset, model)?;
            self.positions.push(wall.position);
            self.walls.push(wall);
        }
        let radius = model.kernel.support_radius(model.h);
        self.grid
            .fluid_pairs(&self.positions, particles.len(), radius, model.domain)
            .ok_or(Error::InvalidGrid)?;
        Ok(())
    }

    fn evaluate(
        &mut self,
        model: Model,
        particles: &[Particle],
        markers: &[Marker],
        stage: Evaluation<'_>,
        reactions: &mut [Vec3],
    ) -> Result<f64, Error> {
        let measure_speed = matches!(stage, Evaluation::Estimate);
        let (offset, initial) = match stage {
            Evaluation::Correct { offset, initial } => (offset, initial),
            _ => (0., None),
        };
        let mut max_speed: f64 = 0.;
        self.prepare_grid(model, particles, markers, offset)?;
        self.rates.clear();
        self.shifts.clear();
        let separate_xsph = model.domain.is_some() && model.xsph > 0.;
        for (i, p) in particles.iter().enumerate() {
            if model.shifting.is_some() {
                self.shifts.push(ShiftSum::new(p.velocity.norm()));
            } else if separate_xsph {
                self.shifts.push(ShiftSum::default());
            }
            self.rates.push(Rate {
                velocity: initial.map_or(p.velocity, |start| start[i].velocity),
                acceleration: model.gravity,
                density_rate: 0.,
            });
        }
        let n = particles.len();
        self.averages.clear();
        self.averages.resize(markers.len(), AdamiSums::default());
        self.ghosts.clear();
        reactions.fill(Vec3::ZERO);
        let kernel = model.kernel;
        let pairs = self.grid.current_pairs();
        // The grid returns i < j. Appending walls after fluid particles
        // ensures every mixed pair has its wall at j.
        if !markers.is_empty() {
            for &(i, j) in pairs {
                if i >= n || j < n {
                    continue;
                }
                let p = particles[i];
                let r = model.displacement(self.positions[j], p.position);
                let w = kernel.value(r.norm(), model.h);
                let sum = &mut self.averages[j - n];
                sum.add(w, p.pressure, p.density, p.velocity, r);
            }
            for (&sum, &wall) in self.averages.iter().zip(&self.walls) {
                self.ghosts.push(ghost(sum, model, wall)?);
            }
        }
        for &(i, j) in pairs {
            if i >= n {
                continue;
            }
            let a = particles[i];
            let b = if j < n {
                particles[j]
            } else {
                self.ghosts[j - n]
            };
            let r = model.displacement(a.position, b.position);
            let v = a.velocity - b.velocity;
            let grad = kernel.gradient(r, model.h);

            // Reversing the pair changes both v and grad signs, so each
            // particle gets the same continuity term and opposite acceleration.
            let drho = model.mass * v.dot(grad);
            self.rates[i].density_rate += drho;
            if j < n {
                self.rates[j].density_rate += drho;
            }
            let r2 = r.norm_squared();
            // Chrono's default epsMinMarkersDis regularizes diffusion and viscosity.
            let regularizer = 0.01 * model.h.powi(2);

            if model.delta_sph > 0. || (model.xsph > 0. && j < n) || model.shifting.is_some() {
                // SphGeneral.cuh::Distance clamps near-coincident markers.
                // Apply this only to the new terms, leaving legacy forces intact.
                let min_d = 0.01 * model.h;
                let d2 = r2.max(min_d * min_d);
                let (dr, gradient) = if r2 < d2 {
                    let offset = Vec3::X * min_d;
                    (offset, kernel.gradient(offset, model.h))
                } else {
                    (r, grad)
                };
                if let Some(method) = model.shifting {
                    self.shifts[i].accumulate(method, model.mass, dr, gradient, b.density, j >= n);
                    if j < n {
                        // Chrono uses +X in both directions below its minimum distance.
                        let (back, grad_back) = if r2 < d2 {
                            (dr, gradient)
                        } else {
                            (-dr, -gradient)
                        };
                        self.shifts[j]
                            .accumulate(method, model.mass, back, grad_back, a.density, false);
                    }
                }
                if model.delta_sph > 0. {
                    // CfdCalcDvDt_D includes Adami ghosts. Reversing the pair
                    // negates the density difference and swaps the denominator.
                    let radial = dr.dot(gradient);
                    let diffusion = 2.
                        * model.delta_sph
                        * model.h
                        * model.sound_speed
                        * model.mass
                        * (a.density - b.density)
                        * radial
                        / (d2 + regularizer);
                    self.rates[i].density_rate += diffusion / b.density;
                    if j < n {
                        self.rates[j].density_rate -= diffusion / a.density;
                    }
                }
                // Pure XSPH in Calc_Shifting_D excludes boundary markers.
                if model.xsph > 0. && j < n {
                    let mean = 0.5 * (a.density + b.density);
                    let shift =
                        v * (model.xsph * model.mass * kernel.value(d2.sqrt(), model.h) / mean);
                    if separate_xsph {
                        self.shifts[i].xsph -= shift;
                        self.shifts[j].xsph += shift;
                    } else {
                        self.rates[i].velocity -= shift;
                        self.rates[j].velocity += shift;
                    }
                }
            }

            let pressure = a.pressure / a.density.powi(2) + b.pressure / b.density.powi(2);
            let distance_sq = r2 + regularizer;
            // CfdCalcDvDt_D estimates the Courant limit from fluid pairs
            // only. Artificial viscosity also applies to approaching ghosts.
            let radial_speed = if model.artificial_viscosity.is_some() || (measure_speed && j < n) {
                let speed = model.h * v.dot(r) / distance_sq;
                if !speed.is_finite() {
                    return Err(Error::InvalidState);
                }
                if measure_speed && j < n {
                    max_speed = max_speed.max(speed.abs());
                }
                speed
            } else {
                0.
            };
            let acceleration = if let Some(alpha) = model.artificial_viscosity {
                // Monaghan's unilateral law damps compression only. It has
                // no component transverse to the line between particles.
                let pi = if radial_speed < 0. {
                    -alpha * model.sound_speed * 2. / (a.density + b.density) * radial_speed
                } else {
                    0.
                };
                -model.mass * (pressure + pi) * grad
            } else {
                let viscous = 8. * model.viscosity * r.dot(grad)
                    / distance_sq
                    / (a.density + b.density).powi(2);
                model.mass * (viscous * v - pressure * grad)
            };
            self.rates[i].acceleration += acceleration;
            if j < n {
                self.rates[j].acceleration -= acceleration;
            } else {
                reactions[j - n] -= model.mass * acceleration;
                if !reactions[j - n].is_finite() {
                    return Err(Error::InvalidState);
                }
            }
        }
        if let Some(volume) = model.consistency_volume {
            self.stencil.apply(
                model,
                volume,
                particles,
                &self.ghosts,
                pairs,
                &mut self.rates,
            )?;
        }
        Ok(max_speed)
    }
}

#[derive(Clone, Debug)]
pub struct Fluid {
    model: Model,
    particles: Vec<Particle>,
    stage: Vec<Particle>,
    workspace: Workspace,
    density_schedule: Option<density::Schedule>,
    time: f64,
}

impl Fluid {
    /// Construct an empty system. Units are m, kg, kg/m³, m/s, Pa·s and m/s².
    /// The default cubic spline has a full support radius of 2h.
    pub fn new(
        h: f64,
        mass: f64,
        rest_density: f64,
        sound_speed: f64,
        viscosity: f64,
        gravity: Vec3,
    ) -> Option<Self> {
        if ![h, mass, rest_density, sound_speed]
            .into_iter()
            .all(|x| x.is_finite() && x > 0.)
            || !viscosity.is_finite()
            || viscosity < 0.
            || !gravity.is_finite()
            || !Kernel::CubicSpline.support_radius(h).is_finite()
        {
            return None;
        }
        Some(Self {
            model: Model {
                kernel: Kernel::CubicSpline,
                eos: Eos::Isothermal,
                base_pressure: 0.,
                h,
                mass,
                rest_density,
                sound_speed,
                viscosity,
                artificial_viscosity: None,
                domain: None,
                delta_sph: 0.,
                xsph: 0.,
                shifting: None,
                consistency_volume: None,
                gravity,
            },
            particles: Vec::new(),
            stage: Vec::new(),
            workspace: Workspace::default(),
            density_schedule: None,
            time: 0.,
        })
    }

    /// Select a kernel and pressure law before seeding the fluid.
    /// A nonzero base pressure requires the Tait law.
    pub fn configure(&mut self, kernel: Kernel, eos: Eos, base_pressure: f64) -> Result<(), Error> {
        if !self.particles.is_empty()
            || !kernel.support_radius(self.model.h).is_finite()
            || self
                .model
                .domain
                .is_some_and(|d| !d.supports(kernel.support_radius(self.model.h)))
            || !base_pressure.is_finite()
            || (eos == Eos::Isothermal && base_pressure != 0.)
        {
            return Err(Error::InvalidState);
        }
        self.model.kernel = kernel;
        self.model.eos = eos;
        self.model.base_pressure = base_pressure;
        Ok(())
    }

    /// Set periodic axes before adding particles. The full kernel support
    /// must fit at least three times along each periodic axis. Other axes
    /// remain unbounded. Positions wrap to `[min, max)` at each stage.
    /// A rejected configuration leaves the previous domain intact.
    pub fn set_periodic_domain(&mut self, min: Vec3, max: Vec3, axes: [bool; 3]) -> bool {
        let Some(domain) = PeriodicDomain::new(min, max, axes) else {
            return false;
        };
        if !self.particles.is_empty()
            || !domain.supports(self.model.kernel.support_radius(self.model.h))
        {
            return false;
        }
        self.model.domain = axes.into_iter().any(|x| x).then_some(domain);
        true
    }

    pub(crate) fn marker_position(&self, origin: Vec3, offset: Vec3) -> Vec3 {
        self.model.marker_position(origin, offset)
    }

    pub(crate) fn is_periodic(&self) -> bool {
        self.model.domain.is_some()
    }

    /// Select unilateral artificial viscosity with dimensionless alpha >= 0.
    /// Some(0) turns off viscous forces. None restores the laminar dynamic
    /// viscosity given to [Fluid::new]. Invalid settings leave the law intact.
    pub fn set_artificial_viscosity(&mut self, alpha: Option<f64>) -> bool {
        if alpha.is_some_and(|a| !a.is_finite() || a < 0.) {
            return false;
        }
        self.model.artificial_viscosity = alpha;
        true
    }

    /// Set dimensionless delta-SPH diffusion and XSPH transport coefficients.
    /// Each must be in [0, 1]. Invalid input leaves both settings unchanged.
    /// Zero disables the corresponding term. XSPH changes only advection.
    pub fn set_stabilization(&mut self, delta_sph: f64, xsph: f64) -> bool {
        if !(0.0..=1.0).contains(&delta_sph) || !(0.0..=1.0).contains(&xsph) {
            return false;
        }
        self.model.delta_sph = delta_sph;
        self.model.xsph = xsph;
        true
    }

    /// Add a particle and return its stable zero-based index, or `None`
    /// for an invalid state or a fluid that already holds [MAX_PARTICLES].
    pub fn add_particle(&mut self, position: Vec3, velocity: Vec3, density: f64) -> Option<usize> {
        self.push_particle(position, velocity, density, None)
    }

    /// [Self::add_particle] with an initial pressure (Pa) in place of the equation-of-state
    /// pressure of `density`, as `FsiDataManager::AddSphParticle` stores the pressure of a
    /// `ParticlePropertiesCallback`. The next density step recomputes the pressure from the
    /// equation of state. `None` for a non-finite pressure, as for an invalid state.
    pub fn add_particle_with_pressure(
        &mut self,
        position: Vec3,
        velocity: Vec3,
        density: f64,
        pressure: f64,
    ) -> Option<usize> {
        self.push_particle(position, velocity, density, Some(pressure))
    }

    fn push_particle(
        &mut self,
        position: Vec3,
        velocity: Vec3,
        density: f64,
        pressure: Option<f64>,
    ) -> Option<usize> {
        let p = self.model.particle(position, velocity, density, pressure)?;
        let index = self.particles.len();
        if index >= MAX_PARTICLES {
            return None;
        }
        self.particles.push(p);
        Some(index)
    }

    pub fn particle(&self, i: usize) -> Option<&Particle> {
        self.particles.get(i)
    }

    pub fn particles(&self) -> &[Particle] {
        &self.particles
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Explicit midpoint RK2. Evaluate velocity, acceleration and density
    /// rate at the half step. Failed steps leave all particles and time intact.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_with(dt, Integrator::Midpoint)
    }

    /// First-order forward Euler, as in SphFluidDynamics::EulerStep.
    pub fn step_euler(&mut self, dt: f64) -> Result<(), Error> {
        self.step_with(dt, Integrator::Euler)
    }

    /// Advance by one fixed step with the selected integration scheme.
    pub fn step_with(&mut self, dt: f64, method: Integrator) -> Result<(), Error> {
        self.step_markers_with(dt, &[], method).map(|_| ())
    }

    /// Advance by midpoint RK2 with no-slip Adami boundary markers.
    /// Returns the force in newtons exerted by the fluid on each marker at
    /// the midpoint, in input order. Each marker represents one particle
    /// volume. Its acceleration is held constant for the marker prediction.
    /// The caller advances marker kinematics between calls. Errors leave
    /// particle state and time unchanged.
    pub fn step_markers(&mut self, dt: f64, markers: &[Marker]) -> Result<Vec<Vec3>, Error> {
        self.step_markers_with(dt, markers, Integrator::Midpoint)
    }

    /// As [Self::step_markers] with an explicit integration scheme. Euler
    /// returns the initial reactions. Both two-stage schemes return the
    /// reactions evaluated at the predicted midpoint.
    pub fn step_markers_with(
        &mut self,
        dt: f64,
        markers: &[Marker],
        method: Integrator,
    ) -> Result<Vec<Vec3>, Error> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        let mut reactions = vec![Vec3::ZERO; markers.len()];
        self.workspace.evaluate(
            self.model,
            &self.particles,
            markers,
            Evaluation::Initial,
            &mut reactions,
        )?;
        self.finish_step(dt, method, markers, &mut reactions)?;
        Ok(reactions)
    }

    // The start-of-step rates are already available, including when used
    // for the step size estimate. Only the midpoint needs another evaluation.
    fn finish_step(
        &mut self,
        dt: f64,
        method: Integrator,
        markers: &[Marker],
        reactions: &mut [Vec3],
    ) -> Result<(), Error> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time {
            return Err(Error::InvalidStep);
        }
        if method != Integrator::Euler {
            self.write_stage(dt / 2., dt, false)?;
            let stage = Evaluation::Correct {
                offset: dt / 2.,
                initial: (method == Integrator::Symplectic).then_some(&self.particles),
            };
            self.workspace
                .evaluate(self.model, &self.stage, markers, stage, reactions)?;
        }
        self.write_stage(dt, dt, method == Integrator::Symplectic)?;
        if let Some(schedule) = &mut self.density_schedule {
            schedule.finish(
                &mut self.workspace,
                self.model,
                &mut self.stage,
                markers,
                dt,
            )?;
        }
        std::mem::swap(&mut self.particles, &mut self.stage);
        self.time = time;
        Ok(())
    }

    /// Restore the previous state immediately after a successful fluid step
    /// when another subsystem rejects the coupled step.
    pub(crate) fn undo_step(&mut self, previous_time: f64) {
        std::mem::swap(&mut self.particles, &mut self.stage);
        if let Some(schedule) = &mut self.density_schedule {
            schedule.undo();
        }
        self.time = previous_time;
    }

    fn write_stage(&mut self, dt: f64, full_dt: f64, symplectic: bool) -> Result<(), Error> {
        self.stage.clear();
        for (i, (p, rate)) in self.particles.iter().zip(&self.workspace.rates).enumerate() {
            // SphFluidDynamics::PositionMidpointStep uses the initial
            // velocity with the current shift and half-step acceleration.
            let correction = if symplectic {
                (rate.acceleration * (0.5 * dt)) * dt
            } else {
                Vec3::ZERO
            };
            // Reduce each contribution separately. Whole laps at high
            // speed must not erase small acceleration or shift terms.
            let mut motion = self.model.displacement(rate.velocity * dt, -correction);
            if let Some(sum) = self.workspace.shifts.get(i) {
                if self.model.xsph > 0. && self.is_periodic() {
                    motion = self.model.displacement(motion, -(sum.xsph * dt));
                }
                if let Some(method) = self.model.shifting {
                    let shift = sum.velocity(method, self.model.h, full_dt)?;
                    motion = self.model.displacement(motion, -(shift * dt));
                }
            }
            self.stage.push(
                self.model
                    .particle(
                        p.position + motion,
                        p.velocity + rate.acceleration * dt,
                        p.density + rate.density_rate * dt,
                        None,
                    )
                    .ok_or(Error::InvalidState)?,
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn midpoint_matches_free_fall_without_neighbors() {
        let mut f = Fluid::new(1., 1., 1000., 20., 0., -10. * Vec3::Y).unwrap();
        for x in [0., 3.] {
            f.add_particle(x * Vec3::X, Vec3::ZERO, 1001.).unwrap();
        }
        f.step(0.5).unwrap();
        for p in f.particles() {
            assert_eq!(p.velocity, -5. * Vec3::Y);
            assert_eq!(p.position.y, -1.25);
            assert_eq!(p.pressure, 400.);
        }
    }

    #[test]
    fn euler_matches_pair_equations_at_one_smoothing_length() {
        let mut f = Fluid::new(1., 2., 1., 3., 0.5, Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::X, 2.).unwrap();
        f.add_particle(Vec3::X, -Vec3::X, 2.).unwrap();
        f.step_euler(0.01).unwrap();
        // At r=h=1, grad W(-X) = 3 X / (4 pi); the initial pressure is 9.
        let g = 0.75 / std::f64::consts::PI;
        let acceleration = -2. * g * (2. * 9. / 4. + 8. * 0.5 * 2. / (1.01 * 16.));
        let a = f.particle(0).unwrap();
        let b = f.particle(1).unwrap();
        assert!((a.velocity.x - (1. + acceleration * 0.01)).abs() < 1e-12);
        assert_eq!(a.velocity, -b.velocity);
        assert!((a.density - (2. + 0.04 * g)).abs() < 1e-12);
        assert_eq!(a.density, b.density);
        assert_eq!(a.pressure, 9. * (a.density - 1.));
    }

    #[test]
    fn delta_sph_diffuses_density_with_the_neighbors_volume() {
        let mut f = Fluid::new(2., 2., 2., 3., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::ZERO, 4.).unwrap();
        f.add_particle(2. * Vec3::X, Vec3::ZERO, 2.).unwrap();
        let mut baseline = f.clone();
        assert!(f.set_stabilization(0.1, 0.));
        f.step_euler(0.01).unwrap();
        baseline.step_euler(0.01).unwrap();
        // At r = h, r dot grad W = -3 / (4 pi h^3).
        let radial = -0.75 / (std::f64::consts::PI * 8.);
        let change = 0.01 * 2. * 0.1 * 2. * 3. * 2. * (4. - 2.) * radial / 4.04;
        let a = f.particle(0).unwrap();
        let b = f.particle(1).unwrap();
        assert!((a.density - (4. + change / 2.)).abs() < 1e-12);
        assert!((b.density - (2. - change / 4.)).abs() < 1e-12);
        for (p, q) in f.particles().iter().zip(baseline.particles()) {
            assert_eq!(p.velocity, q.velocity);
            assert_eq!(p.position, q.position);
        }
    }

    #[test]
    fn xsph_advects_without_changing_euler_momentum_or_continuity() {
        let mut f = Fluid::new(1., 2., 2., 3., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, 2. * Vec3::Y, 4.).unwrap();
        f.add_particle(Vec3::X, -Vec3::Y, 2.).unwrap();
        assert!(f.set_stabilization(0., 0.5));
        f.step_euler(0.01).unwrap();
        // W(h) = 1 / (4 pi), relative speed = 3, mean density = 3.
        let shift = 0.25 / std::f64::consts::PI;
        let a = f.particle(0).unwrap();
        let b = f.particle(1).unwrap();
        assert!((a.position.y - 0.01 * (2. - shift)).abs() < 1e-12);
        assert!((b.position.y - 0.01 * (-1. + shift)).abs() < 1e-12);
        assert_eq!(a.velocity + b.velocity, Vec3::Y);
        assert_eq!((a.velocity.y, b.velocity.y), (2., -1.));
        assert_eq!((a.density, b.density), (4., 2.));
    }

    #[test]
    fn midpoint_recomputes_xsph_at_the_shifted_separation() {
        let mut f = Fluid::new(1., 1., 1., 1., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::Y, 1.).unwrap();
        f.add_particle(Vec3::X, -Vec3::Y, 1.).unwrap();
        assert!(f.set_stabilization(0., 0.5));
        let dt = 0.2;
        f.step(dt).unwrap();
        // No initial acceleration or density rate. At the half step the
        // separation in Y is dt times the first transport speed.
        let w = |d: f64| (2. - d).powi(3) / (4. * std::f64::consts::PI);
        let distance = crate::math::hypot(1_f64, dt * (1. - w(1.)));
        let y = dt * (1. - w(distance));
        assert!((f.particles()[0].position.y - y).abs() < 1e-12);
        assert!((f.particles()[1].position.y + y).abs() < 1e-12);
    }

    #[test]
    fn coincident_particles_use_chronos_minimum_distance_for_stabilization() {
        let mut f = Fluid::new(1., 1., 1., 1., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::Y, 2.).unwrap();
        f.add_particle(Vec3::ZERO, -Vec3::Y, 1.).unwrap();
        assert!(f.set_stabilization(0.1, 0.5));
        f.step_euler(0.01).unwrap();
        let r = 0.01 * Vec3::X;
        let kernel = Kernel::CubicSpline;
        let diffusion = 0.2 * r.dot(kernel.gradient(r, 1.)) / 0.0101;
        let transport = 1. - kernel.value(0.01, 1.) / 1.5;
        let p = f.particles()[0];
        assert!((p.density - (2. + 0.01 * diffusion)).abs() < 1e-12);
        assert!((p.position.y - 0.01 * transport).abs() < 1e-12);
    }

    #[test]
    fn adami_ghost_contributes_to_diffusion_but_not_xsph() {
        let mut f = Fluid::new(1., 2., 1., 10., 0., -10. * Vec3::Y).unwrap();
        f.add_particle(Vec3::Y, Vec3::X, 1.).unwrap();
        let mut baseline = f.clone();
        assert!(f.set_stabilization(0.1, 1.));
        let wall = [Marker::default()];
        let loads = f.step_markers_with(0.01, &wall, Integrator::Euler).unwrap();
        assert_eq!(
            loads,
            baseline
                .step_markers_with(0.01, &wall, Integrator::Euler)
                .unwrap()
        );
        // Ghost velocity is -X, density 1.1. Only diffusion changes density.
        let change = 0.01 * 2. * 0.1 * 10. * 2. * 0.1 * 0.75 / (std::f64::consts::PI * 1.01 * 1.1);
        let p = f.particle(0).unwrap();
        assert!((p.density - (1. + change)).abs() < 1e-12);
        assert_eq!(p.position, Vec3::Y + Vec3::X * 0.01);
    }

    #[test]
    fn stabilization_rejects_invalid_settings_and_rolls_back_failed_midpoints() {
        let mut f = Fluid::new(1., 2., 2., 3., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::Y, 4.).unwrap();
        f.add_particle(Vec3::X, -Vec3::Y, 2.).unwrap();
        assert!(f.set_stabilization(1., 1.));
        let mut control = f.clone();
        for x in [f64::NAN, f64::INFINITY, -0.1, 1.01] {
            assert!(!f.set_stabilization(x, 0.));
            assert!(!f.set_stabilization(0., x));
        }
        // Excessive diffusion would drive the denser particle below zero.
        assert_eq!(f.step(4.), Err(Error::InvalidState));
        assert_eq!(f.time(), 0.);
        assert_eq!(f.particles(), control.particles());
        f.step(0.001).unwrap();
        control.step(0.001).unwrap();
        assert_eq!(f.particles(), control.particles());
    }

    #[test]
    fn viscosity_damps_shear_and_preserves_momentum() {
        let mut f = Fluid::new(1., 1., 1., 1., 1., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::ZERO, Vec3::Y, 1.).unwrap();
        f.add_particle(Vec3::X, -Vec3::Y, 1.).unwrap();
        f.step(0.01).unwrap();
        let a = f.particle(0).unwrap();
        let b = f.particle(1).unwrap();
        assert!(a.velocity.norm() < 1.);
        assert_eq!(a.velocity + b.velocity, Vec3::ZERO);
    }

    #[test]
    fn invalid_density_rolls_back_and_allows_retry() {
        let mut f = Fluid::new(1., 1., 1., 1., 0., Vec3::ZERO).unwrap();
        assert!(f.add_particle(Vec3::ZERO, Vec3::ZERO, 0.).is_none());
        f.add_particle(Vec3::ZERO, -Vec3::X, 1.).unwrap();
        f.add_particle(Vec3::X, Vec3::X, 1.).unwrap();
        let original = f.particles().to_vec();
        assert_eq!(f.step(f64::NAN), Err(Error::InvalidStep));
        assert_eq!(f.step(10.), Err(Error::InvalidState));
        assert_eq!(f.particles(), original);
        assert_eq!(f.time(), 0.);
        f.step(0.01).unwrap();
        assert_eq!(f.time(), 0.01);
    }

    #[test]
    fn fixed_wall_extrapolates_hydrostatic_pressure() {
        let mut f = Fluid::new(1., 2., 1., 10., 0., -10. * Vec3::Y).unwrap();
        f.add_particle(Vec3::Y, Vec3::ZERO, 1.).unwrap();
        let dt = 0.01;
        let forces = f.step_markers(dt, &[Marker::default()]).unwrap();
        // A marker one meter below the fluid gets pressure 10, density 1.1.
        // With zero initial velocity the RK2 midpoint positions are unchanged.
        let grad = 0.75 / std::f64::consts::PI;
        let expected = -2. * 2. * 10. * grad / 1.1_f64.powi(2);
        assert!((forces[0].y - expected).abs() < 1e-12);
        let impulse = 2. * (f.particles()[0].velocity + 10. * dt * Vec3::Y);
        assert!((impulse + forces[0] * dt).norm() < 1e-12);
    }

    #[test]
    fn falling_wall_and_fluid_share_free_fall() {
        let gravity = -10. * Vec3::Y;
        let mut f = Fluid::new(1., 1., 1., 10., 1., gravity).unwrap();
        f.add_particle(Vec3::Y, Vec3::X, 1.).unwrap();
        let marker = Marker {
            position: Vec3::ZERO,
            velocity: Vec3::X,
            acceleration: gravity,
        };
        let forces = f.step_markers(0.1, &[marker]).unwrap();
        assert!(forces[0].norm() < 1e-12);
        assert_eq!(f.particles()[0].velocity, Vec3::X - Vec3::Y);
    }

    #[test]
    fn moving_wall_transfers_shear_and_preserves_marker_order() {
        let mut f = Fluid::new(1., 2., 1., 10., 1., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::Y, Vec3::ZERO, 1.).unwrap();
        let wall = Marker {
            velocity: Vec3::X,
            ..Marker::default()
        };
        let distant = Marker {
            position: 10. * Vec3::Y,
            ..wall
        };
        let dt = 0.01;
        let forces = f.step_markers(dt, &[distant, wall]).unwrap();
        assert_eq!(forces[0], Vec3::ZERO);
        assert!(forces[1].x < 0.);
        let impulse = f.particles()[0].velocity * 2.;
        assert!((impulse + forces[1] * dt).norm() < 1e-12);
    }

    #[test]
    fn marker_failure_and_coupled_undo_preserve_initial_state() {
        let mut f = Fluid::new(1., 1., 1., 1., 0., Vec3::ZERO).unwrap();
        f.add_particle(Vec3::Y, Vec3::X, 1.).unwrap();
        let initial = f.particles().to_vec();
        let invalid = Marker {
            acceleration: -2. * Vec3::Y,
            ..Marker::default()
        };
        assert_eq!(f.step_markers(0.01, &[invalid]), Err(Error::InvalidState));
        assert_eq!(f.particles(), initial);
        assert_eq!(f.time(), 0.);
        let previous = f.time();
        f.step_markers(0.01, &[Marker::default()]).unwrap();
        assert_ne!(f.particles(), initial);
        f.undo_step(previous);
        assert_eq!(f.particles(), initial);
        assert_eq!(f.time(), previous);
    }
}
