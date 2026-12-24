//! Prescribed +X wave maker from demo_FSI-SPH_WaveTank.

use super::{Error, Fluid, Marker, SurfaceBin, SurfaceGrid, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piston {
    /// Start of the first cycle in simulation seconds.
    pub delay: f64,
    /// Total travel from the rest position in metres.
    pub stroke: f64,
    /// Number of cycles per second.
    pub frequency: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PistonStep {
    /// Step-start translation and its derivatives, relative to the rest plane.
    pub motion: Marker,
    /// Midpoint reaction on all moving markers in newtons.
    pub force: Vec3,
    /// Fluid impulse on the piston over this step in N s.
    pub impulse: Vec3,
}

/// Fluid loads sampled at the midpoint and optional final-state gauges.
#[derive(Clone, Debug, PartialEq)]
pub struct WaveTankStep {
    pub piston: PistonStep,
    /// Net force of fluid on all nonmoving markers (N).
    pub fixed_force: Vec3,
    /// Net impulse on the fixed walls (N s).
    pub fixed_impulse: Vec3,
    /// Empty if no gauges requested.
    pub surface: Vec<SurfaceBin>,
}

impl Piston {
    /// Evaluate the delayed cosine. At onset use the acceleration from the
    /// right so a step starting exactly at the delay drives the fluid.
    pub fn motion(self, time: f64) -> Result<Marker, Error> {
        let omega = std::f64::consts::TAU * self.frequency;
        let speed = self.stroke * 0.5 * omega;
        let acceleration = speed * omega;
        if !time.is_finite()
            || !self.delay.is_finite()
            || self.delay < 0.
            || self.stroke < 0.
            || self.frequency <= 0.
            || !acceleration.is_finite()
        {
            return Err(Error::InvalidState);
        }
        if time < self.delay {
            return Ok(Marker::default());
        }
        let phase = (time - self.delay) * omega;
        if !phase.is_finite() {
            return Err(Error::InvalidState);
        }
        let (sin, cos) = phase.sin_cos();
        Ok(Marker {
            position: Vec3::X * (0.5 * self.stroke * (1. - cos)),
            velocity: Vec3::X * (speed * sin),
            acceleration: Vec3::X * (acceleration * cos),
        })
    }
}

impl Fluid {
    /// Translate the moving rest points along +X and integrate one RK2 step
    /// against them and the fixed walls. Only the piston reaction is returned.
    /// As for [Self::step_markers], the predictor holds acceleration constant.
    /// Split steps at the initial delay to resolve the discontinuity.
    pub fn step_piston(
        &mut self,
        dt: f64,
        piston: Piston,
        moving: &[Vec3],
        fixed: &[Vec3],
    ) -> Result<PistonStep, Error> {
        Ok(self.step_wave_tank(dt, piston, moving, fixed, None)?.piston)
    }

    /// As [Self::step_piston], including the reaction from all fixed walls
    /// and an optional free-surface measurement at the end of the step.
    /// The measurement uses the exact prescribed end position. Failed
    /// measurements roll back the entire step, including density filters.
    pub fn step_wave_tank(
        &mut self,
        dt: f64,
        piston: Piston,
        moving: &[Vec3],
        fixed: &[Vec3],
        grid: Option<SurfaceGrid>,
    ) -> Result<WaveTankStep, Error> {
        if moving.is_empty() {
            return Err(Error::InvalidState);
        }
        let previous = self.time();
        let motion = piston.motion(previous)?;
        let mut markers: Vec<_> = moving
            .iter()
            .map(|&origin| Marker {
                position: self.marker_position(origin, motion.position),
                ..motion
            })
            .chain(fixed.iter().map(|&position| Marker {
                position,
                ..Marker::default()
            }))
            .collect();
        let reactions = self.step_markers(dt, &markers)?;
        let force = reactions[..moving.len()]
            .iter()
            .fold(Vec3::ZERO, |a, &b| a + b);
        let impulse = force * dt;
        let fixed_force = reactions[moving.len()..]
            .iter()
            .fold(Vec3::ZERO, |a, &b| a + b);
        let fixed_impulse = fixed_force * dt;
        if ![force, impulse, fixed_force, fixed_impulse]
            .iter()
            .all(|v| v.is_finite())
        {
            self.undo_step(previous);
            return Err(Error::InvalidState);
        }
        let mut surface = Vec::new();
        if let Some(grid) = grid {
            let sample = piston.motion(self.time()).and_then(|end| {
                for (marker, &origin) in markers.iter_mut().zip(moving) {
                    *marker = Marker {
                        position: self.marker_position(origin, end.position),
                        ..end
                    };
                }
                self.surface_profile(grid, &markers)
            });
            surface = match sample {
                Ok(v) => v,
                Err(e) => {
                    self.undo_step(previous);
                    return Err(e);
                }
            };
        }
        Ok(WaveTankStep {
            piston: PistonStep {
                motion,
                force,
                impulse,
            },
            fixed_force,
            fixed_impulse,
            surface,
        })
    }
}
