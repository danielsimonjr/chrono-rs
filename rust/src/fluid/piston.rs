//! Prescribed +X wave maker from demo_FSI-SPH_WaveTank.

use super::{Error, Fluid, Marker, Vec3};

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
        if moving.is_empty() {
            return Err(Error::InvalidState);
        }
        let previous = self.time();
        let motion = piston.motion(previous)?;
        let markers: Vec<_> = moving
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
        if !force.is_finite() || !impulse.is_finite() {
            self.undo_step(previous);
            return Err(Error::InvalidState);
        }
        Ok(PistonStep {
            motion,
            force,
            impulse,
        })
    }
}
