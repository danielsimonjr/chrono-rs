//! ChTimestepperExplicitProjected with node links and fixed contact planes.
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

/// A stationary plane acting on a free node. The allowed half-space is
/// dot(unit normal, position) >= offset. Friction is the sliding coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodePlane {
    pub node: usize,
    pub normal: Vec3,
    pub offset: f64,
    pub friction: f64,
}

impl NodePlane {
    fn contact(&self, mesh: &Mesh) -> Result<Option<([Vec3; 3], f64)>, Error> {
        let node = mesh.node(self.node).ok_or(Error::InvalidNode)?;
        let length = self.normal.norm();
        if node.fixed
            || !length.is_finite()
            || length == 0.
            || !self.offset.is_finite()
            || !self.friction.is_finite()
            || self.friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        let axes = crate::math::contact_axes(self.normal / length);
        let gap = axes[0].dot(node.position) - self.offset;
        if !gap.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((gap <= 0.).then_some((axes, gap)))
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
        self.step_projected_contacts(dt, method, links, &[], settings)
    }

    /// Project bilateral links followed by unilateral contacts with fixed planes.
    /// Detect contacts on the incoming state, then solve the normal and both
    /// friction rows together using the predicted velocities. Return world
    /// forces for the links followed by each plane, including zeros for gaps.
    pub fn step_projected_contacts(
        &mut self,
        dt: f64,
        method: ExplicitMethod,
        links: &[[usize; 2]],
        planes: &[NodePlane],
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
        let mut contacts = Vec::new();
        for (index, plane) in planes.iter().enumerate() {
            if let Some((axes, gap)) = plane.contact(self)? {
                contacts.push((index, axes, gap));
            }
        }
        if links.is_empty() && contacts.is_empty() {
            self.step_with(dt, method)?;
            return Ok(vec![Vec3::ZERO; planes.len()]);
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
        let mut rows = Vec::with_capacity(3 * (links.len() + contacts.len()));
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
        let joint_rows = rows.len();
        let mut friction = Vec::with_capacity(contacts.len());
        for &(index, axes, gap) in &contacts {
            let plane = planes[index];
            let base = offsets[plane.node].ok_or(Error::InvalidProjection)?;
            let jacobian = |v: Vec3| vec![(base, v.x), (base + 1, v.y), (base + 2, v.z)];
            rows.push(Constraint::unilateral(
                jacobian(axes[0]),
                (gap * scale).max(-limit),
            ));
            rows.push(Constraint::bilateral(jacobian(axes[1]), 0.));
            rows.push(Constraint::bilateral(jacobian(axes[2]), 0.));
            friction.push(plane.friction);
        }
        let solved = settings
            .solver
            .solve_lumped_contacts(&mass, &rhs, &mut rows, joint_rows, &friction)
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
        let mut reactions = vec![Vec3::ZERO; links.len() + planes.len()];
        let (link_rows, contact_rows) = rows.split_at(joint_rows);
        for (out, [x, y, z]) in reactions.iter_mut().zip(link_rows.as_chunks::<3>().0) {
            *out = Vec3::new(x.lambda, y.lambda, z.lambda) * dt.recip();
        }
        for ((index, [n, u, v], _), [a, b, c]) in
            contacts.into_iter().zip(contact_rows.as_chunks::<3>().0)
        {
            reactions[links.len() + index] =
                (n * a.lambda + u * b.lambda + v * c.lambda) * dt.recip();
        }
        if reactions.iter().any(|force| !force.is_finite()) {
            return Err(Error::NonFinite);
        }
        self.commit(time)?;
        Ok(reactions)
    }
}
