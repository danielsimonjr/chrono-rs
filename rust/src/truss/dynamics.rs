//! Linearized implicit Euler for linked nodes and moving rigid frames.
use super::{
    frame::FrameRow, AnalysisError, Assembly, CsrMatrix, Error, FaceLink, FrameLink, Mesh,
    StaticBody, Vec3,
};

/// A rigid body with inertia expressed in its local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicBody {
    /// Centre of mass pose, mass, world force and moment.
    pub body: StaticBody,
    /// Diagonal entries of inertia (kg m²).
    pub inertia: Vec3,
    /// World velocity of the centre of mass (m/s).
    pub velocity: Vec3,
    /// Angular velocity in body coordinates (rad/s).
    pub angular_velocity: Vec3,
}

// ChSystem clamps bilateral position recovery independently per coordinate.
fn recovery(gap: f64, dt: f64) -> Result<f64, Error> {
    if !gap.is_finite() {
        return Err(Error::NonFinite);
    }
    Ok((gap / dt).clamp(-0.6, 0.6))
}

impl Mesh {
    /// Advance one Chrono linearized implicit Euler step with node coincidence
    /// constraints. Return world forces on the first endpoints in link order.
    /// Each connected component must be acyclic with at most one fixed node.
    pub fn step_chrono_links(
        &mut self,
        dt: f64,
        links: &[[usize; 2]],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        self.step_node_constraints(dt, links, &[], &[])
    }

    /// Advance one linearized implicit Euler step with node-to-face constraints.
    /// Each returned world force acts on the attached node. The face Jacobian
    /// includes the rotation of the normal at nonzero offset.
    pub fn step_chrono_faces(
        &mut self,
        dt: f64,
        faces: &[FaceLink],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        self.step_node_constraints(dt, &[], faces, &[])
    }

    pub(super) fn step_node_constraints(
        &mut self,
        dt: f64,
        links: &[[usize; 2]],
        faces: &[FaceLink],
        loads: &[Vec3],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        if links.is_empty() && faces.is_empty() {
            self.implicit_step(dt, true, loads)?;
            return Ok(Vec::new());
        }
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time || !dt.recip().is_finite() {
            return Err(Error::InvalidStep.into());
        }
        self.validate_links(links)?;
        if !links.is_empty() {
            self.check_independent_links(links)?;
        }
        if faces.len() > self.nodes.len() {
            return Err(Error::InvalidProjection.into());
        }
        let Assembly {
            bases,
            mut rhs,
            mut entries,
            ..
        } = self.assemble_system(Some(dt), &[], true, loads)?;
        let impulses = rhs.len();
        for &[a, b] in links {
            let gap = self.nodes[b].position - self.nodes[a].position;
            for (j, delta) in [gap.x, gap.y, gap.z].into_iter().enumerate() {
                let row = rhs.len();
                rhs.push(recovery(delta, dt)?);
                for (id, sign) in [(a, 1.), (b, -1.)] {
                    if let Some(base) = bases[id] {
                        entries.push((row, base + j, sign));
                        entries.push((base + j, row, sign));
                    }
                }
            }
        }
        for link in faces {
            let (gap, blocks) = link.evaluate(self)?;
            let row = rhs.len();
            for value in [gap.x, gap.y, gap.z] {
                rhs.push(recovery(-value, dt)?);
            }
            let point = (link.node, [Vec3::X, Vec3::Y, Vec3::Z]);
            for (id, columns) in std::iter::once(point).chain(link.face.into_iter().zip(blocks)) {
                let Some(base) = bases[id] else { continue };
                for (j, column) in columns.into_iter().enumerate() {
                    for (k, value) in [column.x, column.y, column.z].into_iter().enumerate() {
                        if value != 0. {
                            entries.push((row + k, base + j, value));
                            entries.push((base + j, row + k, value));
                        }
                    }
                }
            }
        }
        let solution = CsrMatrix::from_triplets(rhs.len(), entries)?
            .factor_lu()?
            .solve(&rhs)?;
        // With +Jᵀ in the velocity equation the multipliers are negative impulses.
        let forces: Vec<_> = solution[impulses..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| -Vec3::new(x, y, z) / dt)
            .collect();
        if !forces.iter().all(|v| v.is_finite()) {
            return Err(Error::NonFinite.into());
        }
        self.accept_solution(Some(dt), &[], bases, &solution, faces)?;
        self.time = time;
        Ok(forces)
    }

    /// Advance mesh nodes and rigid bodies together by one Chrono linearized
    /// implicit Euler step. Return world forces on nodes in attachment order,
    /// using the incoming orientation for consistency with the solved impulses.
    /// Error leaves the mesh, clock and all bodies unchanged.
    pub fn step_chrono_bodies(
        &mut self,
        dt: f64,
        bodies: &mut [DynamicBody],
        links: &[(usize, FrameLink)],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        self.step_bodies(dt, bodies, links, None)
    }

    /// As in [Self::step_chrono_bodies], with one vector of symmetric
    /// off-diagonal inertia entries (xy, xz, yz) per body, in kg m².
    /// The local tensor must be positive definite.
    pub fn step_chrono_bodies_with_inertia_xy(
        &mut self,
        dt: f64,
        bodies: &mut [DynamicBody],
        links: &[(usize, FrameLink)],
        inertia_xy: &[Vec3],
    ) -> Result<Vec<Vec3>, AnalysisError> {
        if inertia_xy.len() != bodies.len() {
            return Err(Error::InvalidMass.into());
        }
        self.step_bodies(dt, bodies, links, Some(inertia_xy))
    }

    fn step_bodies(
        &mut self,
        dt: f64,
        bodies: &mut [DynamicBody],
        links: &[(usize, FrameLink)],
        inertia_xy: Option<&[Vec3]>,
    ) -> Result<Vec<Vec3>, AnalysisError> {
        let time = self.time + dt;
        if !time.is_finite() || time <= self.time || !dt.recip().is_finite() {
            return Err(Error::InvalidStep.into());
        }
        if bodies.is_empty() {
            return Err(Error::InvalidProjection.into());
        }
        let rows = FrameRow::build(self, links, bodies.len(), false)?;
        let Assembly {
            bases,
            mut rhs,
            mut entries,
            ..
        } = self.assemble_system(Some(dt), &[], true, &[])?;
        let start = rhs.len();
        let mut trial = bodies.to_vec();
        for (id, state) in trial.iter_mut().enumerate() {
            state.body.validate()?;
            let b = state.body;
            let i = state.inertia;
            if !i.is_finite() || i.x <= 0. || i.y <= 0. || i.z <= 0. {
                return Err(Error::InvalidMass.into());
            }
            let off = inertia_xy.map_or(Vec3::ZERO, |values| values[id]);
            let w = state.angular_velocity;
            let mut momentum = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
            if off != Vec3::ZERO {
                // Cholesky pivots after scaling the diagonal to one.
                let xy = off.x / i.x.sqrt() / i.y.sqrt();
                let xz = off.y / i.x.sqrt() / i.z.sqrt();
                let yz = off.z / i.y.sqrt() / i.z.sqrt();
                let pivot = 1. - xy * xy;
                let residual = yz - xy * xz;
                if !(pivot > 0. && (1. - xz * xz) * pivot > residual * residual) {
                    return Err(Error::InvalidMass.into());
                }
                momentum += Vec3::new(
                    off.x * w.y + off.y * w.z,
                    off.x * w.x + off.z * w.z,
                    off.y * w.x + off.z * w.y,
                );
                let spin = rhs.len() + 3;
                for (r, c, v) in [(0, 1, off.x), (0, 2, off.y), (1, 2, off.z)] {
                    entries.push((spin + r, spin + c, v));
                    entries.push((spin + c, spin + r, v));
                }
            }
            let torque = b.frame.rotation.conjugate().rotate(b.torque) - w.cross(momentum);
            let angular = momentum + torque * dt;
            let linear = state.velocity * b.mass + (self.gravity * b.mass + b.force) * dt;
            let base = rhs.len();
            for (j, m) in [b.mass, b.mass, b.mass, i.x, i.y, i.z]
                .into_iter()
                .enumerate()
            {
                entries.push((base + j, base + j, m));
            }
            rhs.extend([
                linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
            ]);
        }
        let impulses = rhs.len();
        for link in &rows {
            let b = trial[link.body].body;
            let point = self.nodes[link.node].position;
            let (axis, spin) = b.jacobian(point, link.axis);
            let gap = axis.dot(b.frame.transform_point(link.origin) - point);
            let row = rhs.len();
            rhs.push(recovery(gap, dt)?);
            let mut block = |base: usize, v: Vec3| {
                for (j, value) in [v.x, v.y, v.z].into_iter().enumerate() {
                    if value != 0. {
                        entries.push((row, base + j, value));
                        entries.push((base + j, row, value));
                    }
                }
            };
            if let Some(base) = bases[link.node] {
                block(base, axis);
            }
            let base = start + 6 * link.body;
            block(base, -axis);
            block(base + 3, spin);
        }
        let solution = CsrMatrix::from_triplets(rhs.len(), entries)?
            .factor_lu()?
            .solve(&rhs)?;
        let mut forces = vec![Vec3::ZERO; links.len()];
        for (link, &negative_impulse) in rows.iter().zip(&solution[impulses..]) {
            let axis = trial[link.body].body.frame.rotation.rotate(link.axis);
            forces[link.link] -= axis * (negative_impulse / dt);
        }
        if !forces.iter().all(|v| v.is_finite()) {
            return Err(Error::NonFinite.into());
        }
        for (state, &v) in trial
            .iter_mut()
            .zip(solution[start..impulses].as_chunks::<6>().0)
        {
            state.velocity = Vec3::new(v[0], v[1], v[2]);
            state.angular_velocity = Vec3::new(v[3], v[4], v[5]);
            state.body.increment(&v.map(|x| dt * x))?;
        }
        self.accept_solution(Some(dt), &[], bases, &solution, &[])?;
        bodies.copy_from_slice(&trial);
        self.time = time;
        Ok(forces)
    }
}
