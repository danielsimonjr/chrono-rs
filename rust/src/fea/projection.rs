//! ChTimestepperExplicitProjected with ChLinkNodeNode bilateral constraints.
use super::{Error, ExplicitMethod, Mesh, Vec3};
use crate::solver::{ChronoPsor, Constraint, SolveError};

/// Velocity projection after an unconstrained explicit structural step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    /// Fraction of the predicted separation to recover, in [0, 1].
    pub stabilization: f64,
    /// Absolute recovery limit on each axis (m/s). Zero disables gap recovery.
    pub max_recovery_speed: f64,
    /// Each step constructs new constraints with zero initial impulses.
    pub solver: ChronoPsor,
}

impl Default for Projection {
    fn default() -> Self {
        Self {
            stabilization: 0.8,
            max_recovery_speed: 0.,
            solver: ChronoPsor::default(),
        }
    }
}

impl Mesh {
    /// Advance with coincidence links supplied as ordered node pairs.
    /// Returns the reaction force on the first node of each pair, in world axes.
    /// The second receives the opposite force. At most one endpoint can be fixed.
    /// Resupply the links each step. Only cold starts are supported.
    /// Failed predictions and projections leave the accepted state unchanged.
    pub fn step_projected(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        settings: Projection,
    ) -> Result<Vec<Vec3>, Error> {
        let limit = settings.max_recovery_speed;
        if !limit.is_finite()
            || limit < 0.
            || !(0. ..=1.).contains(&settings.stabilization)
            || settings.solver.warm_start
            || !settings.solver.valid()
        {
            return Err(Error::InvalidProjection);
        }
        for &[a, b] in links {
            let first = self.node(a).ok_or(Error::InvalidNode)?;
            let second = self.node(b).ok_or(Error::InvalidNode)?;
            if a == b || (first.fixed && second.fixed) {
                return Err(Error::InvalidProjection);
            }
        }
        if links.is_empty() {
            self.step_with(dt, method)?;
            return Ok(Vec::new());
        }
        let time = self.predict(dt, method)?;
        let scale = settings.stabilization / dt;
        if !scale.is_finite() || !dt.recip().is_finite() {
            return Err(Error::NonFinite);
        }
        // Pack the active degrees of freedom in node order. Internal and
        // external forces have already been included in the predicted velocity.
        let mut offsets = vec![None; self.next.len()];
        let mut mass = Vec::new();
        let mut rhs = Vec::new();
        for (offset, node) in offsets.iter_mut().zip(&self.next) {
            if !node.fixed {
                *offset = Some(mass.len());
                mass.extend([node.mass; 3]);
                let p = node.velocity * node.mass;
                rhs.extend([p.x, p.y, p.z]);
            }
        }
        let mut rows = Vec::with_capacity(3 * links.len());
        for &[a, b] in links {
            let gap = self.next[a].position - self.next[b].position;
            if !gap.is_finite() {
                return Err(Error::NonFinite);
            }
            for (axis, distance) in [gap.x, gap.y, gap.z].into_iter().enumerate() {
                let mut jacobian = Vec::with_capacity(2);
                for (id, sign) in [(a, 1.), (b, -1.)] {
                    if let Some(base) = offsets[id] {
                        jacobian.push((base + axis, sign));
                    }
                }
                rows.push(Constraint::bilateral(
                    jacobian,
                    (distance * scale).clamp(-limit, limit),
                ));
            }
        }
        let solved = settings
            .solver
            .solve_lumped(&mass, &rhs, &mut rows)
            .map_err(|e| match e {
                SolveError::InvalidSettings => Error::InvalidProjection,
                _ => Error::NonFinite,
            })?;
        for (node, v) in self
            .next
            .iter_mut()
            .filter(|n| !n.fixed)
            .zip(solved.velocity.as_chunks::<3>().0)
        {
            let corrected = Vec3::new(v[0], v[1], v[2]);
            node.position += (corrected - node.velocity) * dt;
            node.velocity = corrected;
            if !node.position.is_finite() {
                return Err(Error::NonFinite);
            }
        }
        let mut reactions = Vec::with_capacity(links.len());
        for triple in rows.as_chunks::<3>().0 {
            let force =
                Vec3::new(triple[0].lambda, triple[1].lambda, triple[2].lambda) * dt.recip();
            if !force.is_finite() {
                return Err(Error::NonFinite);
            }
            reactions.push(force);
        }
        self.commit(time)?;
        Ok(reactions)
    }
}
