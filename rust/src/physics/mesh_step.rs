//! Optional continuous free flight followed by bounded discrete NSC steps.
use super::{Body, Error, MeshContactMode, MeshImpactPrediction, System, Vec3};
use crate::{geometry::RotationSweepError, joints::Solver};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshStepError {
    InvalidInput,
    UnsupportedScene,
    Prediction(RotationSweepError),
    /// Step count or cumulative geometry work limit reached.
    BudgetExceeded,
    /// A discrete impulse invalidated the free flight or travel bound.
    /// Retry with a smaller horizon or contact step.
    TravelLimit,
    Dynamics(Error),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshPairStep {
    /// First geometric impact of bodies 0 and 1, relative to the start time.
    pub first: Option<MeshImpactPrediction>,
    /// Number of accepted discrete steps, including free flight.
    pub steps: usize,
    /// Number of steps with a nonzero net contact impulse.
    pub loaded_steps: usize,
    /// Total world contact impulse on body 1 in N s.
    pub impulse: Vec3,
}

use MeshStepError::*;

fn extent(body: &Body) -> Result<f64, MeshStepError> {
    body.validate().map_err(Dynamics)?;
    let mesh = body.mesh.as_ref().ok_or(UnsupportedScene)?;
    let inertia = body.inertia;
    if (!body.fixed && (inertia.x != inertia.y || inertia.y != inertia.z))
        || body.force != Vec3::ZERO
        || body.torque != Vec3::ZERO
        || body
            .accumulators
            .iter()
            .any(|slot| *slot != Default::default())
        || body.collision_envelope != 0.
        || body.mesh_sweep_radius <= 0.
        || body.cohesion_impulse != 0.
        || body.compliance != Default::default()
        || body.resistance != Default::default()
    {
        return Err(UnsupportedScene);
    }
    let mut radius: f64 = 0.;
    for &p in mesh.vertices() {
        let r = body.reference_to_com.transform_point(p).norm();
        if !r.is_finite() {
            return Err(InvalidInput);
        }
        radius = radius.max(r);
    }
    Ok(radius)
}

fn surface_speed(world: &System, extents: [f64; 2]) -> Result<f64, MeshStepError> {
    let motion = |i: usize| {
        let b = &world.bodies[i];
        if b.fixed {
            (Vec3::ZERO, 0.)
        } else {
            let (v, w) = b.limited_velocities();
            (v, extents[i] * w.norm())
        }
    };
    let (a, spin_a) = motion(0);
    let (b, spin_b) = motion(1);
    let bound = (b - a).norm() + spin_a + spin_b;
    bound.is_finite().then_some(bound).ok_or(InvalidInput)
}

impl System {
    /// Advance exactly two isolated swept meshes with the scalar BB NSC
    /// solver. Requires zero gravity, envelopes, applied loads, cohesion,
    /// compliance and rolling/spinning resistance, no other mechanisms,
    /// positive sweep radii and isotropic inertia on moving bodies.
    ///
    /// The [Self::mesh_impact] prediction determines the first split only.
    /// An initially separated pair advances to the upper contact time, or
    /// the horizon on a miss. Thereafter each step is bounded by
    /// `max_contact_step` and one eighth of the combined radius divided by
    /// the relative surface speed bound. Reject if outgoing motion travels
    /// more than a quarter radius in that step. This reduces tunneling but
    /// does not guarantee a discrete impulse for grazing, back-face or
    /// endpoint touches. Only the ordinary discrete solver applies forces.
    ///
    /// `max_steps` is in `1..=4096`. The cumulative face-product plus
    /// vertex workload is limited to 2^24. On success the last substep
    /// supplies the usual contact reports. On any error nothing changes.
    pub fn step_mesh_pair(
        &mut self,
        dt: f64,
        max_contact_step: f64,
        max_steps: usize,
    ) -> Result<MeshPairStep, MeshStepError> {
        let end = self.time + dt;
        if !end.is_finite()
            || end <= self.time
            || !max_contact_step.is_finite()
            || max_contact_step <= 0.
            || !(1..=4096).contains(&max_steps)
        {
            return Err(InvalidInput);
        }
        if self.bodies.len() != 2
            || self.bodies.iter().all(|b| b.fixed)
            || self.mesh_contact_mode != MeshContactMode::Scalar
            || self.joint_solver != Solver::BarzilaiBorweinContact
            || self.nsc.is_none()
            || self.gravity != Vec3::ZERO
            || self.scm.is_some()
            || !self.joints.is_empty()
            || !self.wheels.is_empty()
            || !self.loads.is_empty()
            || !self.springs.is_empty()
            || !self.torsion.is_empty()
            || !self.hydraulics.is_empty()
            || !self.bushings.is_empty()
        {
            return Err(UnsupportedScene);
        }
        let (a, b) = (&self.bodies[0], &self.bodies[1]);
        let extents = [extent(a)?, extent(b)?];
        let radius = a.mesh_sweep_radius + b.mesh_sweep_radius;
        if !radius.is_finite() || !(radius as f32).is_normal() {
            return Err(InvalidInput);
        }
        let (ma, mb) = (a.mesh.as_ref().unwrap(), b.mesh.as_ref().unwrap());
        let work = ma
            .faces()
            .len()
            .saturating_mul(mb.faces().len())
            .saturating_add(ma.vertices().len() + mb.vertices().len());
        let budget = max_steps.min((1 << 24) / work.max(1));
        if budget == 0 {
            return Err(BudgetExceeded);
        }
        let speed = surface_speed(self, extents)?;
        let tolerance = if speed > 0. {
            (radius / 8. / speed / dt).min(1e-10)
        } else {
            1e-10
        };
        let first = self.mesh_impact(0, 1, dt, tolerance).map_err(Prediction)?;
        let mut elapsed = first.map_or(dt, |hit| hit.upper);
        let mut trial = self.clone();
        let mut report = MeshPairStep {
            first,
            steps: 0,
            loaded_steps: 0,
            impulse: Vec3::ZERO,
        };
        if elapsed > 0. {
            trial.step(elapsed).map_err(Dynamics)?;
            // An old scalar manifold or float-rounded hit must never
            // silently move the pair under impulse for a long free flight.
            if trial
                .contact_reports()
                .iter()
                .any(|r| r.force != Vec3::ZERO)
            {
                return Err(TravelLimit);
            }
            report.steps = 1;
        }
        // Compensated summation prevents a run of decimal-sized steps
        // from requiring a spurious final solve just to spend roundoff.
        let mut lost = 0.;
        while elapsed < dt {
            if report.steps >= budget {
                return Err(BudgetExceeded);
            }
            let speed = surface_speed(&trial, extents)?;
            let remaining = (dt - elapsed) + lost;
            let mut h = remaining.min(max_contact_step);
            if speed > 0. {
                h = h.min(radius / 8. / speed);
            }
            let corrected = h - lost;
            let next = if h == remaining {
                dt
            } else {
                elapsed + corrected
            };
            if h <= 0. || next <= elapsed {
                return Err(InvalidInput);
            }
            trial.step(h).map_err(Dynamics)?;
            // ChBody caps stored rates *after* moving. The acceleration
            // stores the pre-cap rate change, so a speed limit cannot
            // conceal an excessive displacement during recovery.
            let outgoing = if trial.bodies.iter().any(|b| b.limit_speed && !b.fixed) {
                let mut bound = speed;
                for (body, r) in trial.bodies.iter().zip(extents) {
                    bound += h * (body.acceleration.norm() + r * body.angular_acceleration.norm());
                }
                bound
            } else {
                surface_speed(&trial, extents)?
            };
            if !outgoing.is_finite() || h * outgoing > radius / 4. {
                return Err(TravelLimit);
            }
            let impulse = h * trial.contact_load(1).unwrap().force;
            report.steps += 1;
            report.loaded_steps += usize::from(impulse != Vec3::ZERO);
            report.impulse += impulse;
            if !report.impulse.is_finite() {
                return Err(InvalidInput);
            }
            lost = (next - elapsed) - corrected;
            elapsed = next;
        }
        // Avoid exposing the roundoff of repeatedly adding small substeps.
        trial.time = end;
        *self = trial;
        Ok(report)
    }
}
