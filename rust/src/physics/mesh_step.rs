//! Optional continuous free flight followed by bounded discrete NSC steps.
use super::{Body, Error, MeshContactMode, MeshImpactPrediction, System, Vec3};
use crate::{
    geometry::{CollisionMesh, RotationSweepError},
    joints::Solver,
};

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

/// The earliest confirmed geometry. IDs are ascending and the prediction
/// uses that order. Its lower bound encloses the earliest possible hit
/// across the whole group, even for overlapping uncertainty intervals.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshGroupImpact {
    pub bodies: [usize; 2],
    pub prediction: MeshImpactPrediction,
}

/// Net contact impulse on a single pair during a single discrete step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshStepImpulse {
    /// Ascending body IDs.
    pub bodies: [usize; 2],
    /// Elapsed seconds at the *start* of the solving substep.
    pub time: f64,
    /// World impulse (N s) on the higher ID. The other sees its opposite.
    pub impulse: Vec3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MeshGroupStep {
    pub first: Option<MeshGroupImpact>,
    pub steps: usize,
    /// Nonzero net impulses in time order, then lexicographic ID order.
    /// A pair can appear repeatedly. The first predicted geometry may
    /// never appear here if the solver applies no impulse.
    pub impulses: Vec<MeshStepImpulse>,
}

/// A bounded discrete advance with variable speeds, without a free-flight prediction.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedMeshGroupStep {
    pub steps: usize,
    /// Same ordering and impulse convention as [MeshGroupStep].
    pub impulses: Vec<MeshStepImpulse>,
}

/// Integrated world-space contact reactions on one body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MeshBodyImpulse {
    /// Linear impulse in N s.
    pub linear: Vec3,
    /// Angular impulse in N m s. Sum of the moments about this body's
    /// start-of-substep mass centers, including direct rolling and spin couples.
    pub angular: Vec3,
}

/// Pair impulses and per-body totals for one loaded mesh advance.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedMeshBalance {
    pub steps: usize,
    /// Same ordering and impulse convention as [MeshGroupStep].
    pub impulses: Vec<MeshStepImpulse>,
    /// In body ID order. Includes fixed supports and zero-load bodies.
    pub body_impulses: Vec<MeshBodyImpulse>,
}

impl MeshGroupStep {
    pub const MAX_IMPULSES: usize = 1 << 16;
}

use std::collections::BTreeMap;
use MeshStepError::*;

fn extent(body: &Body, loaded: bool) -> Result<f64, MeshStepError> {
    body.validate().map_err(Dynamics)?;
    let mesh = body.mesh.as_ref().ok_or(UnsupportedScene)?;
    let inertia = body.inertia;
    let anisotropic = !body.fixed && (inertia.x != inertia.y || inertia.y != inertia.z);
    if !loaded
        && (anisotropic
            || body.force != Vec3::ZERO
            || body.torque != Vec3::ZERO
            || body
                .accumulators
                .iter()
                .any(|slot| *slot != Default::default()))
    {
        return Err(UnsupportedScene);
    }
    if body.collision_envelope != 0.
        || body.mesh_sweep_radius <= 0.
        || body.cohesion_impulse != 0.
        || body.compliance != Default::default()
        || (!loaded && body.resistance != Default::default())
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

fn surface_speed(world: &System, extents: &[f64], ids: [usize; 2]) -> Result<f64, MeshStepError> {
    let motion = |i: usize| {
        let b = &world.bodies[i];
        if b.fixed {
            (Vec3::ZERO, 0.)
        } else {
            let (v, w) = b.limited_velocities();
            (v, extents[i] * w.norm())
        }
    };
    let (a, spin_a) = motion(ids[0]);
    let (b, spin_b) = motion(ids[1]);
    let bound = (b - a).norm() + spin_a + spin_b;
    bound.is_finite().then_some(bound).ok_or(InvalidInput)
}

// Bound the increase in a surface speed over this one semi-implicit
// Euler update, before contact impulses. Shift I by its smallest moment
// in w × Iw: this leaves the cross product unchanged and gives zero for
// isotropic inertia. Include every persistent accumulator as well.
fn acceleration_bound(body: &Body, extent: f64, gravity: Vec3) -> f64 {
    if body.fixed {
        return 0.;
    }
    let mut force = body.force.norm();
    let mut moment = body.torque.norm();
    for slot in &body.accumulators {
        force += slot.force.norm();
        moment += slot.torque.norm();
    }
    let i = body.inertia;
    let min = i.x.min(i.y).min(i.z);
    if body.use_gyro_torque {
        let spin = body.limited_velocities().1.norm();
        moment += (i.x.max(i.y).max(i.z) - min) * spin * spin;
    }
    gravity.norm() + force / body.mass + extent * (moment / min)
}

struct Pair {
    radius: f64,
    incoming: f64,
    net: Vec3,
    sum: Vec3,
}

struct Candidates {
    extents: Vec<f64>,
    pairs: BTreeMap<[usize; 2], Pair>,
    budget: usize,
    work_steps: usize,
}

impl Candidates {
    fn new(world: &System, max_steps: usize, loaded: bool) -> Result<Self, MeshStepError> {
        let extents = world
            .bodies
            .iter()
            .map(|body| extent(body, loaded))
            .collect::<Result<Vec<_>, _>>()?;
        let mut work = 0usize;
        let mut pairs = BTreeMap::new();
        for (i, a) in world.bodies.iter().enumerate() {
            let ma = a.mesh.as_ref().ok_or(UnsupportedScene)?;
            work = work.saturating_add(ma.vertices().len());
            if loaded {
                work = work.saturating_add(a.accumulator_count());
            }
            for (j, b) in world.bodies.iter().enumerate().skip(i + 1) {
                if (a.fixed && b.fixed)
                    || a.partners() & (1 << b.family) == 0
                    || b.partners() & (1 << a.family) == 0
                {
                    continue;
                }
                let mb = b.mesh.as_ref().ok_or(UnsupportedScene)?;
                work = work.saturating_add(ma.faces().len().saturating_mul(mb.faces().len()));
                let radius = a.mesh_sweep_radius + b.mesh_sweep_radius;
                if !(radius as f32).is_normal() {
                    return Err(InvalidInput);
                }
                pairs.insert(
                    [i, j],
                    Pair {
                        radius,
                        incoming: 0.,
                        net: Vec3::ZERO,
                        sum: Vec3::ZERO,
                    },
                );
            }
        }
        let work_steps = (1 << 24) / work.max(1);
        let budget = max_steps.min(work_steps);
        if budget == 0 {
            return Err(BudgetExceeded);
        }
        Ok(Self {
            extents,
            pairs,
            budget,
            work_steps,
        })
    }

    fn first(&self, world: &System, dt: f64) -> Result<Option<MeshGroupImpact>, MeshStepError> {
        let mut best: Option<MeshGroupImpact> = None;
        let mut lower = dt;
        for (&ids, pair) in &self.pairs {
            let speed = surface_speed(world, &self.extents, ids)?;
            let tolerance = if speed > 0. {
                (pair.radius / 8. / speed / dt).min(1e-10)
            } else {
                1e-10
            };
            let Some(prediction) = world
                .mesh_impact(ids[0], ids[1], dt, tolerance)
                .map_err(Prediction)?
            else {
                continue;
            };
            lower = lower.min(prediction.lower);
            // BTreeMap visits candidates in ascending ID order.
            if best.is_none_or(|hit| prediction.upper < hit.prediction.upper) {
                best = Some(MeshGroupImpact {
                    bodies: ids,
                    prediction,
                });
                if prediction.upper == 0. {
                    break;
                }
            }
        }
        if let Some(hit) = &mut best {
            hit.prediction.lower = lower;
        }
        Ok(best)
    }

    fn limit(&mut self, world: &System, mut h: f64, loaded: bool) -> Result<f64, MeshStepError> {
        let mut acceleration = [0.; 16];
        if loaded {
            for (i, body) in world.bodies.iter().enumerate() {
                acceleration[i] = acceleration_bound(body, self.extents[i], world.gravity);
            }
        }
        for (&ids, pair) in &mut self.pairs {
            pair.incoming = surface_speed(world, &self.extents, ids)?;
            let a = acceleration[ids[0]] + acceleration[ids[1]];
            if !a.is_finite() {
                return Err(InvalidInput);
            }
            // Bound h*v + h²*a by one eighth of the summed sweep radius.
            let distance = pair.radius / 8.;
            if a > 0. {
                let root = crate::math::hypot(pair.incoming, 2. * a.sqrt() * distance.sqrt());
                h = h.min(distance / (0.5 * pair.incoming + 0.5 * root));
            } else if pair.incoming > 0. {
                h = h.min(distance / pair.incoming);
            }
        }
        Ok(h)
    }

    fn check_travel(&self, world: &System, h: f64) -> Result<(), MeshStepError> {
        for (&ids, pair) in &self.pairs {
            // Scatter moves bodies before applying speed caps. Pre-cap
            // acceleration provides a conservative bound when caps are on.
            let outgoing = if ids
                .iter()
                .any(|&i| world.bodies[i].limit_speed && !world.bodies[i].fixed)
            {
                let mut bound = pair.incoming;
                for i in ids {
                    let b = &world.bodies[i];
                    bound += h
                        * (b.acceleration.norm() + self.extents[i] * b.angular_acceleration.norm());
                }
                bound
            } else {
                surface_speed(world, &self.extents, ids)?
            };
            if !outgoing.is_finite() || h * outgoing > pair.radius / 4. {
                return Err(TravelLimit);
            }
        }
        Ok(())
    }

    fn observe(
        &mut self,
        world: &System,
        time: f64,
        h: f64,
        impulses: &mut Vec<MeshStepImpulse>,
    ) -> Result<(), MeshStepError> {
        for r in world.contact_reports() {
            let (a, b) = (r.hit.a, r.hit.b);
            let (ids, force) = if a < b {
                ([a, b], r.force)
            } else {
                ([b, a], -r.force)
            };
            let pair = self.pairs.get_mut(&ids).ok_or(UnsupportedScene)?;
            pair.net += force;
        }
        for (&ids, pair) in &mut self.pairs {
            let impulse = h * pair.net;
            pair.net = Vec3::ZERO;
            if impulse == Vec3::ZERO {
                continue;
            }
            pair.sum += impulse;
            if !pair.sum.is_finite() {
                return Err(InvalidInput);
            }
            if impulses.len() >= MeshGroupStep::MAX_IMPULSES {
                return Err(BudgetExceeded);
            }
            impulses.try_reserve(1).map_err(|_| BudgetExceeded)?;
            impulses.push(MeshStepImpulse {
                bodies: ids,
                time,
                impulse,
            });
        }
        Ok(())
    }
}

// A small travel bound alone cannot catch an arc dipping just inside the
// swept surface and leaving again before the next discrete collision pass.
struct CrossingGuard {
    meshes: Vec<CollisionMesh>,
    subdivisions: usize,
}

impl CrossingGuard {
    fn new(world: &System) -> Result<Self, MeshStepError> {
        let meshes = world
            .bodies
            .iter()
            .map(super::impact::mesh_about_com)
            .collect::<Result<_, _>>()
            .map_err(Prediction)?;
        Ok(Self {
            meshes,
            subdivisions: 1 << 18,
        })
    }

    // Reconstruct the actual semi-implicit drift, including solver impulses,
    // applied loads and the gyroscopic term. Scatter limits stored speeds
    // *after* moving. Recover uncapped angular velocities in the old frame.
    fn skipped(
        &mut self,
        pairs: &Candidates,
        old: &System,
        new: &System,
        h: f64,
    ) -> Result<bool, MeshStepError> {
        let drift = |i: usize| {
            let (a, b) = (&old.bodies[i], &new.bodies[i]);
            if a.fixed {
                return (Vec3::ZERO, Vec3::ZERO);
            }
            if !a.limit_speed {
                return (h * b.velocity, h * b.angular_velocity);
            }
            let (v, w) = a.limited_velocities();
            let alpha = a.direction_to_world(b.direction_to_local(b.angular_acceleration));
            (h * (v + h * b.acceleration), h * (w + h * alpha))
        };
        for &[i, j] in pairs.pairs.keys() {
            let (u, p) = drift(i);
            let (v, q) = drift(j);
            if p == Vec3::ZERO && q == Vec3::ZERO && u == v {
                continue;
            }
            let (a, b) = (&old.bodies[i], &old.bodies[j]);
            if self.meshes[i]
                .transient_crossing(
                    &self.meshes[j],
                    [a.frame(), b.frame()],
                    [u, v],
                    [p, q],
                    [a.mesh_sweep_radius, b.mesh_sweep_radius],
                    &mut self.subdivisions,
                )
                .map_err(Prediction)?
            {
                return Ok(true);
            }
        }
        Ok(false)
    }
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
        self.step_failure = None;
        if self.bodies.len() != 2 {
            return Err(UnsupportedScene);
        }
        let group = self.step_mesh_group(dt, max_contact_step, max_steps)?;
        let impulse = group
            .impulses
            .iter()
            .fold(Vec3::ZERO, |sum, s| sum + s.impulse);
        Ok(MeshPairStep {
            first: group.first.map(|hit| hit.prediction),
            steps: group.steps,
            loaded_steps: group.impulses.len(),
            impulse,
        })
    }

    /// Like [Self::step_mesh_pair] for 2 to 16 swept meshes. Only pairs
    /// admitted by both masks and with at least one moving body participate.
    /// Compare upper times, breaking exact ties by ascending body IDs.
    /// After the first split every substep uses the strictest surface speed
    /// bound across *all* eligible pairs, including initially stationary ones.
    /// Later strikes are sampled by the existing discrete solver, without
    /// extrapolating stale free-flight velocities. A single solve includes
    /// simultaneous contacts. At most 65,536 pair impulses are recorded.
    /// Work per step counts all vertices plus each eligible face product.
    pub fn step_mesh_group(
        &mut self,
        dt: f64,
        max_contact_step: f64,
        max_steps: usize,
    ) -> Result<MeshGroupStep, MeshStepError> {
        self.advance_mesh_group(dt, max_contact_step, max_steps, false, &mut [])
    }

    /// Bounded discrete stepping for 2 to 16 swept meshes under loads.
    /// Allows anisotropic inertia, gravity, world forces and torques,
    /// indexed accumulators, and rolling and spinning resistance. One-step
    /// loads are held for the whole call and consumed only on success.
    /// Accumulators keep their usual lifetime.
    /// Change the applied loads between calls for time-varying inputs.
    /// Each accumulator slot counts towards the work budget like one vertex.
    ///
    /// Uses the same solver, geometry and work limits as [Self::step_mesh_group],
    /// without assuming constant angular speed or skipping free flight.
    /// For each eligible pair, restrict each substep to `max_contact_step`
    /// and one eighth of the summed radii in predicted relative surface
    /// travel, including applied and gyroscopic acceleration. Reject if
    /// post-impulse travel exceeds one quarter of the summed radii.
    /// If a swept face pair touches during the solved drift but is separated
    /// at both endpoints, retry with half the step. The solver still applies
    /// impulses only at discrete samples under the usual winding and scalar
    /// rules. An endpoint hit, tangency, or back face need not produce a load.
    /// Up to 32 halvings per accepted step and 262,144 total rotation sweep
    /// subdivisions. Rejected trials count towards the geometry work limit.
    /// Unresolved crossings fail the whole call without advancing time.
    pub fn step_loaded_mesh_group(
        &mut self,
        dt: f64,
        max_contact_step: f64,
        max_steps: usize,
    ) -> Result<LoadedMeshGroupStep, MeshStepError> {
        let result = self.advance_mesh_group(dt, max_contact_step, max_steps, true, &mut [])?;
        Ok(LoadedMeshGroupStep {
            steps: result.steps,
            impulses: result.impulses,
        })
    }

    /// Like [Self::step_loaded_mesh_group], with the contact impulses on
    /// each body integrated over all accepted substeps. Excludes gravity
    /// and applied loads. Angular impulses use each moving mass center.
    /// The usual contact reports still refer
    /// only to the last substep.
    pub fn step_loaded_mesh_group_with_balance(
        &mut self,
        dt: f64,
        max_contact_step: f64,
        max_steps: usize,
    ) -> Result<LoadedMeshBalance, MeshStepError> {
        self.step_failure = None;
        if !(2..=16).contains(&self.bodies.len()) {
            return Err(UnsupportedScene);
        }
        let mut body_impulses = vec![MeshBodyImpulse::default(); self.bodies.len()];
        let step =
            self.advance_mesh_group(dt, max_contact_step, max_steps, true, &mut body_impulses)?;
        Ok(LoadedMeshBalance {
            steps: step.steps,
            impulses: step.impulses,
            body_impulses,
        })
    }

    fn advance_mesh_group(
        &mut self,
        dt: f64,
        max_contact_step: f64,
        max_steps: usize,
        loaded: bool,
        balance: &mut [MeshBodyImpulse],
    ) -> Result<MeshGroupStep, MeshStepError> {
        self.step_failure = None;
        if self.sleeping_in_use() {
            return Err(UnsupportedScene);
        }
        let end = self.time + dt;
        if !end.is_finite()
            || end <= self.time
            || !max_contact_step.is_finite()
            || max_contact_step <= 0.
            || !(1..=4096).contains(&max_steps)
        {
            return Err(InvalidInput);
        }
        if !(2..=16).contains(&self.bodies.len())
            || self.bodies.iter().all(|b| b.fixed)
            || self.mesh_contact_mode != MeshContactMode::Scalar
            || self.joint_solver != Solver::BarzilaiBorweinContact
            || self.nsc.is_none()
            || (!loaded && self.gravity != Vec3::ZERO)
            || self.scm.is_some()
            || !self.joints.is_empty()
            || !self.wheels.is_empty()
            || !self.loads.is_empty()
            || !self.custom_loads.is_empty()
            || !self.feeders.is_empty()
            || !self.springs.is_empty()
            || !self.torsion.is_empty()
            || !self.hydraulics.is_empty()
            || !self.bushings.is_empty()
            || !self.external_items().is_empty()
            || self.has_mesh_or_shaft()
        {
            return Err(UnsupportedScene);
        }
        let mut candidates = Candidates::new(self, max_steps, loaded)?;
        let first = if loaded {
            None
        } else {
            candidates.first(self, dt)?
        };
        let mut elapsed = if loaded {
            0.
        } else {
            first.map_or(dt, |hit| hit.prediction.upper)
        };
        let mut guard = loaded.then(|| CrossingGuard::new(self)).transpose()?;
        let mut trial = self.clone();
        let mut report = MeshGroupStep {
            first,
            steps: 0,
            impulses: Vec::new(),
        };
        if elapsed > 0. {
            self.step_copy(&mut trial, elapsed).map_err(Dynamics)?;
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
            if report.steps >= candidates.budget {
                return Err(BudgetExceeded);
            }
            if loaded && report.steps > 0 {
                // The discrete step consumed these one-step loads. Restore
                // the original world loads before estimating the next bound.
                for (body, initial) in trial.bodies.iter_mut().zip(&self.bodies) {
                    body.force = initial.force;
                    body.torque = initial.torque;
                }
            }
            let remaining = (dt - elapsed) + lost;
            let mut h = candidates.limit(&trial, remaining.min(max_contact_step), loaded)?;
            if let Some(check) = &mut guard {
                let mut halvings = 0;
                loop {
                    if candidates.work_steps == 0 || halvings > 32 {
                        return Err(BudgetExceeded);
                    }
                    if h <= 0. || elapsed + (h - lost) <= elapsed {
                        return Err(InvalidInput);
                    }
                    candidates.work_steps -= 1;
                    let mut proposal = trial.clone();
                    self.step_copy(&mut proposal, h).map_err(Dynamics)?;
                    candidates.check_travel(&proposal, h)?;
                    if !check.skipped(&candidates, &trial, &proposal, h)? {
                        trial = proposal;
                        break;
                    }
                    h *= 0.5;
                    halvings += 1;
                }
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
            if !loaded {
                self.step_copy(&mut trial, h).map_err(Dynamics)?;
                candidates.check_travel(&trial, h)?;
            }
            candidates.observe(&trial, elapsed, h, &mut report.impulses)?;
            for (id, total) in balance.iter_mut().enumerate() {
                let load = trial.contact_load(id).ok_or(InvalidInput)?;
                total.linear += h * load.force;
                total.angular += h * load.torque;
                if !total.linear.is_finite() || !total.angular.is_finite() {
                    return Err(InvalidInput);
                }
            }
            report.steps += 1;
            lost = (next - elapsed) - corrected;
            elapsed = next;
        }
        // Avoid exposing the roundoff of repeatedly adding small substeps.
        trial.time = end;
        *self = trial;
        Ok(report)
    }
}
