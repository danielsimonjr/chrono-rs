//! WCSPH density filters and current-state measurements. Reference kernels
//! are calcRho_kernel in SphForceWCSPH.cu and ReCalcDensityD_F1 in
//! SphFluidDynamics.cu. Both use the minimum distance in SphGeneral.cuh.
use super::{Error, Evaluation, Fluid, Marker, Model, Particle, Vec3, Workspace};
use crate::math::{Frame, Quat};

/// How to reconstruct density from neighbors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DensityMethod {
    /// Normalized kernel average of other fluid particles. Keep the current
    /// density if no neighbor has positive weight.
    Shepard,
    /// Direct kernel mass sum, including self and boundary markers. This
    /// can underestimate density where the kernel is only partly filled.
    Summation,
}

/// One fluid particle's instantaneous measurements, in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Diagnostic {
    /// Includes gravity and any boundary forces.
    pub acceleration: Vec3,
    /// Particle mass times acceleration.
    pub force: Vec3,
    pub density_rate: f64,
    /// Discrete divergence of the position field using nominal volume.
    pub position_divergence: f64,
    /// True strictly below the requested divergence threshold.
    pub free_surface: bool,
    /// Other fluid particles strictly inside kernel support.
    pub fluid_neighbors: usize,
    pub boundary_neighbors: usize,
    /// Predicted densities from [DensityMethod::Summation] and [DensityMethod::Shepard].
    pub summed_density: f64,
    pub shepard_density: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Schedule {
    method: DensityMethod,
    interval: u32,
    elapsed: u32,
}

impl Schedule {
    // Commit only once, after the final stage. Estimation and midpoint
    // evaluations must never consume a slot in the schedule.
    pub(super) fn finish(
        &mut self,
        workspace: &mut Workspace,
        model: Model,
        stage: &mut [Particle],
        markers: &[Marker],
        dt: f64,
    ) -> Result<(), Error> {
        if self.elapsed + 1 == self.interval {
            workspace.correct(model, stage, markers, dt, self.method)?;
            self.elapsed = 0;
        } else {
            self.elapsed += 1;
        }
        Ok(())
    }

    pub(super) fn undo(&mut self) {
        self.elapsed = self.elapsed.checked_sub(1).unwrap_or(self.interval - 1);
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Sums {
    fluid_mass: f64,
    volume: f64,
    total: f64,
    divergence: f64,
    fluid_neighbors: usize,
    boundary_neighbors: usize,
}

impl Sums {
    fn add_fluid(&mut self, weight: f64, density: f64) {
        self.fluid_neighbors += 1;
        self.fluid_mass += weight;
        self.volume += weight / density;
    }

    fn shepard(self, current: f64) -> f64 {
        if self.fluid_mass > 0. {
            self.fluid_mass / self.volume
        } else {
            current
        }
    }
}

impl Workspace {
    // Read all source densities before modifying any destination. Diagnostics
    // reuse the force grid. A scheduled filter rebuilds it at the final state.
    fn accumulate_density(
        &mut self,
        model: Model,
        particles: &[Particle],
        nominal_volume: Option<f64>,
    ) -> Result<(), Error> {
        let n = particles.len();
        let min_d = 0.01 * model.h;
        self.density_sums.clear();
        self.density_sums.resize(
            n,
            Sums {
                fluid_mass: 0.,
                volume: 1e-7,
                total: model.mass * model.kernel.value(min_d, model.h),
                divergence: 0.,
                fluid_neighbors: 0,
                boundary_neighbors: 0,
            },
        );
        for &(i, j) in self.grid.current_pairs() {
            if i >= n {
                continue;
            }
            let r = model.displacement(self.positions[i], self.positions[j]);
            let distance = r.norm();
            let weight = model.mass * model.kernel.value(distance.max(min_d), model.h);
            if !weight.is_finite() || weight < 0. {
                return Err(Error::InvalidState);
            }
            let divergence = if let Some(volume) = nominal_volume {
                let offset = if distance < min_d { min_d * Vec3::X } else { r };
                -volume * offset.dot(model.kernel.gradient(offset, model.h))
            } else {
                0.
            };
            let a = &mut self.density_sums[i];
            a.total += weight;
            a.divergence += divergence;
            if j < n {
                a.add_fluid(weight, particles[j].density);
                let b = &mut self.density_sums[j];
                b.total += weight;
                b.divergence += divergence;
                b.add_fluid(weight, particles[i].density);
            } else {
                a.boundary_neighbors += 1;
            }
        }
        Ok(())
    }

    // Operate on the trial buffer. A rejected density or EOS result must
    // leave the entire simulation unchanged.
    fn correct(
        &mut self,
        model: Model,
        particles: &mut [Particle],
        markers: &[Marker],
        offset: f64,
        method: DensityMethod,
    ) -> Result<usize, Error> {
        let walls = match method {
            DensityMethod::Shepard => &[][..],
            DensityMethod::Summation => markers,
        };
        self.prepare_grid(model, particles, walls, offset)?;
        self.accumulate_density(model, particles, None)?;
        let mut count = 0;
        for (p, &s) in particles.iter_mut().zip(&self.density_sums) {
            let density = match method {
                DensityMethod::Shepard if s.fluid_mass == 0. => continue,
                DensityMethod::Shepard => s.shepard(p.density),
                DensityMethod::Summation => s.total,
            };
            *p = model
                .particle(p.position, p.velocity, density, None)
                .ok_or(Error::InvalidState)?;
            count += 1;
        }
        Ok(count)
    }
}

impl Fluid {
    /// Correct density after every N accepted full steps, with the first
    /// correction after N steps. Pass `None` to disable corrections (default).
    /// Changing the schedule restarts the interval. Zero is rejected without
    /// changing the current schedule. Prescribed marker positions for
    /// summation are predicted at the end of the step.
    pub fn set_density_reinitialization(&mut self, schedule: Option<(DensityMethod, u32)>) -> bool {
        self.density_schedule = match schedule {
            Some((_, 0)) => return false,
            Some((method, interval)) => Some(Schedule {
                method,
                interval,
                elapsed: 0,
            }),
            None => None,
        };
        true
    }

    /// Recalculate density and EOS pressure without advancing time. Returns
    /// the number of particles updated, excluding isolated Shepard samples.
    /// A successful manual correction restarts any automatic interval.
    pub fn reinitialize_density(&mut self, method: DensityMethod) -> Result<usize, Error> {
        self.reinitialize_density_with_markers(method, &[])
    }

    /// As [Self::reinitialize_density]. Summation counts each prescribed
    /// boundary marker as one particle mass. Shepard uses only other fluid
    /// particles and the original WCSPH denominator regularizer of 1e-7.
    pub fn reinitialize_density_with_markers(
        &mut self,
        method: DensityMethod,
        markers: &[Marker],
    ) -> Result<usize, Error> {
        self.stage.clone_from(&self.particles);
        let count = self
            .workspace
            .correct(self.model, &mut self.stage, markers, 0., method)?;
        std::mem::swap(&mut self.particles, &mut self.stage);
        if let Some(schedule) = &mut self.density_schedule {
            schedule.elapsed = 0;
        }
        Ok(count)
    }

    /// Measure current rates, kernel support and density estimates in
    /// particle order. Neither the clock nor the correction schedule advances.
    /// Use the nominal initial particle spacing in metres for the volume
    /// in the position divergence. Chrono's surface threshold is 2.4.
    pub fn diagnostics(&mut self, spacing: f64, threshold: f64) -> Result<Vec<Diagnostic>, Error> {
        self.diagnostics_with_markers(spacing, threshold, &[])
    }

    /// Include current Adami markers in forces, position divergence and
    /// density summation. This does not commit any marker reaction loads.
    pub fn diagnostics_with_markers(
        &mut self,
        spacing: f64,
        threshold: f64,
        markers: &[Marker],
    ) -> Result<Vec<Diagnostic>, Error> {
        let volume = spacing.powi(3);
        if !volume.is_finite() || volume <= 0. || !threshold.is_finite() || threshold < 0. {
            return Err(Error::InvalidState);
        }
        let workspace = &mut self.workspace;
        workspace.evaluate(
            self.model,
            &self.particles,
            markers,
            Evaluation::Initial,
            &mut vec![Vec3::ZERO; markers.len()],
        )?;
        workspace.accumulate_density(self.model, &self.particles, Some(volume))?;
        let mut results = Vec::with_capacity(self.particles.len());
        for (i, &s) in workspace.density_sums.iter().enumerate() {
            let rate = workspace.rates[i];
            let force = self.model.mass * rate.acceleration;
            let shepard_density = s.shepard(self.particles[i].density);
            if !rate.acceleration.is_finite()
                || !force.is_finite()
                || !rate.density_rate.is_finite()
                || !s.divergence.is_finite()
                || !s.total.is_finite()
                || s.total <= 0.
                || !shepard_density.is_finite()
                || shepard_density <= 0.
            {
                return Err(Error::InvalidState);
            }
            results.push(Diagnostic {
                acceleration: rate.acceleration,
                force,
                density_rate: rate.density_rate,
                position_divergence: s.divergence,
                free_surface: s.divergence < threshold,
                fluid_neighbors: s.fluid_neighbors,
                boundary_neighbors: s.boundary_neighbors,
                summed_density: s.total,
                shepard_density,
            });
        }
        Ok(results)
    }

    /// Return particle indices in insertion order for an oriented box.
    /// `size` gives the full positive dimensions. As in FindParticlesInBox,
    /// include the faces and use stored positions without periodic copies.
    pub fn find_particles_in_box(&self, frame: Frame, size: Vec3) -> Result<Vec<usize>, Error> {
        let q = frame.rotation;
        let scale = q.w.abs().max(q.x.abs()).max(q.y.abs()).max(q.z.abs());
        if !size.is_finite()
            || size.x <= 0.
            || size.y <= 0.
            || size.z <= 0.
            || !frame.position.is_finite()
            || !q.is_finite()
            || scale == 0.
        {
            return Err(Error::InvalidState);
        }
        // Compute the three unit axes once. Rescale before the products to
        // avoid overflow and preserve exact quarter turns on inclusive faces.
        let q = Quat::new(q.w / scale, q.x / scale, q.y / scale, q.z / scale);
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| {
            (q * Quat::new(0., axis.x, axis.y, axis.z) * q.conjugate())
                .vector()
                .normalized()
        });
        let half = size * 0.5;
        let mut indices = Vec::new();
        for (i, p) in self.particles.iter().enumerate() {
            let r = p.position - frame.position;
            if r.dot(x).abs() <= half.x && r.dot(y).abs() <= half.y && r.dot(z).abs() <= half.z {
                indices.push(i);
            }
        }
        Ok(indices)
    }
}

/// Equal-width strips along world X, covering the full transverse width.
/// Uses stored particle positions (no periodic copies). Each strip includes
/// its lower bound and excludes its upper bound.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceGrid {
    pub x_min: f64,
    pub width: f64,
    pub bins: usize,
    /// Nominal particle spacing, used to estimate particle volume.
    pub spacing: f64,
    /// Flag a particle if the position divergence is below this value.
    pub threshold: f64,
}

/// Height is the highest free-surface particle center, without interpolation.
/// Empty strips have no height. Counts only include flagged particles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceBin {
    pub count: usize,
    pub height: Option<f64>,
}

impl SurfaceGrid {
    pub const MAX_BINS: usize = 65536;

    fn volume(self) -> Result<f64, Error> {
        let v = self.spacing.powi(3);
        let end = self.x_min + self.width * self.bins as f64;
        if !self.x_min.is_finite()
            || !end.is_finite()
            || self.x_min + self.width <= self.x_min
            || !v.is_finite()
            || v <= 0.
            || !self.threshold.is_finite()
            || self.threshold < 0.
            || !(1..=Self::MAX_BINS).contains(&self.bins)
        {
            return Err(Error::InvalidState);
        }
        Ok(v)
    }
}

impl Fluid {
    /// Sample the current free surface using the same position divergence
    /// as [Self::diagnostics_with_markers], including all boundary markers.
    pub fn surface_profile(
        &mut self,
        grid: SurfaceGrid,
        markers: &[Marker],
    ) -> Result<Vec<SurfaceBin>, Error> {
        let volume = grid.volume()?;
        self.workspace
            .prepare_grid(self.model, &self.particles, markers, 0.)?;
        self.workspace
            .accumulate_density(self.model, &self.particles, Some(volume))?;
        let mut bins = vec![SurfaceBin::default(); grid.bins];
        for (p, s) in self.particles.iter().zip(&self.workspace.density_sums) {
            if !s.divergence.is_finite() {
                return Err(Error::InvalidState);
            }
            if s.divergence >= grid.threshold || p.position.x < grid.x_min {
                continue;
            }
            let index = ((p.position.x - grid.x_min) / grid.width).floor() as usize;
            if let Some(bin) = bins.get_mut(index) {
                bin.count += 1;
                let z = p.position.z;
                bin.height = Some(bin.height.map_or(z, |h| h.max(z)));
            }
        }
        Ok(bins)
    }
}
