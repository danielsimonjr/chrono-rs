//! ChStaticNonLinearAnalysis for linked XYZ nodes
//! and fixed supports. Each correction freezes the current polar frames.
use super::{
    assemble, frame::FrameRow, incremental::LineSearch, AnalysisError, CsrMatrix, Error, FaceLink,
    FrameLink, LinearError, Mesh, NodeMotion, StaticAnalysis, StaticBody, StaticTolerance, Vec3,
};

pub(super) enum Finish<'a, 'b> {
    Rheonomic {
        initial: &'a [Vec3],
        motion: &'a [NodeMotion],
    },
    Strict,
    Retain,
    Increment(&'a mut LineSearch<'b>),
}

impl Mesh {
    /// Solve for equilibrium from the current positions with corotated solids.
    /// Return the number of corrections. The largest absolute free force
    /// component must fall below `tolerance` (N). On success free velocities are
    /// cleared and the clock and dynamic force selection are preserved.
    /// Failure leaves the entire mesh unchanged.
    pub fn solve_static_nonlinear(
        &mut self,
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<usize, AnalysisError> {
        self.solve_static_links(&[], max_iterations, tolerance)
            .map(|(count, _)| count)
    }

    /// Enforce coincidence of each pair of nodes during nonlinear equilibrium.
    /// Return the correction count and world forces on the first nodes (N).
    /// The tolerance bounds both free force components (N) and link gaps (m).
    pub fn solve_static_links(
        &mut self,
        links: &[[usize; 2]],
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        if !tolerance.is_finite() || tolerance <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        self.validate_links(links)?;
        if !links.is_empty() {
            self.check_independent_links(links)?;
        }
        self.equilibrate(
            max_iterations,
            StaticTolerance::Residual(tolerance),
            links,
            &[],
            &[],
            &mut [],
        )
    }

    /// Constrain nodes to moving triangle points during nonlinear equilibrium.
    /// Return the correction count and physical world forces on the linked nodes.
    pub fn solve_static_faces(
        &mut self,
        faces: &[FaceLink],
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        if !tolerance.is_finite() || tolerance <= 0. || faces.len() > self.nodes.len() {
            return Err(LinearError::InvalidInput.into());
        }
        self.equilibrate(
            max_iterations,
            StaticTolerance::Residual(tolerance),
            &[],
            faces,
            &[],
            &mut [],
        )
    }

    /// Lock selected coordinates in prescribed attachment frames.
    /// Returns corrections and world forces on the nodes in link order.
    pub fn solve_static_frames(
        &mut self,
        frames: &[FrameLink],
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        if !tolerance.is_finite() || tolerance <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        self.equilibrate(
            max_iterations,
            StaticTolerance::Residual(tolerance),
            &[],
            &[],
            &frames.iter().map(|&link| (0, link)).collect::<Vec<_>>(),
            &mut [],
        )
    }

    /// Solve one mobile body's pose and mesh equilibrium together.
    /// Attachments are body-local. Forces on nodes are returned in world XYZ.
    /// The mesh and body are both unchanged on failure.
    pub fn solve_static_body(
        &mut self,
        body: &mut StaticBody,
        frames: &[FrameLink],
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        let indexed: Vec<_> = frames.iter().map(|&link| (0, link)).collect();
        self.solve_static_bodies(
            std::slice::from_mut(body),
            &indexed,
            max_iterations,
            tolerance,
        )
    }

    /// Solve all movable bodies and the mesh in a single equilibrium system.
    /// Each attachment contains a zero-based body index and a body-local frame.
    /// World reactions follow attachment order. Failure preserves all inputs.
    pub fn solve_static_bodies(
        &mut self,
        bodies: &mut [StaticBody],
        frames: &[(usize, FrameLink)],
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        if bodies.is_empty() || !tolerance.is_finite() || tolerance <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        let mut trial = bodies.to_vec();
        for body in &mut trial {
            body.validate()?;
        }
        let result = self.equilibrate(
            max_iterations,
            StaticTolerance::Residual(tolerance),
            &[],
            &[],
            frames,
            &mut trial,
        )?;
        bodies.copy_from_slice(&trial);
        Ok(result)
    }

    /// Stop when the weighted RMS of the applied position correction is
    /// strictly below one. Scale each free world coordinate by
    /// `absolute + relative * abs(new_position)`. Returns the number of
    /// corrections applied. Failure leaves the mesh unchanged.
    pub fn solve_static_correction(
        &mut self,
        max_iterations: usize,
        relative: f64,
        absolute: f64,
    ) -> Result<usize, AnalysisError> {
        if !relative.is_finite() || relative < 0. || !absolute.is_finite() || absolute <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        self.equilibrate(
            max_iterations,
            StaticTolerance::Correction { relative, absolute },
            &[],
            &[],
            &[],
            &mut [],
        )
        .map(|(count, _)| count)
    }

    // All fixed supports have zero correction. Treat them as one vertex
    // so a second support in a connected component also closes a cycle.
    pub(super) fn check_independent_links(&self, links: &[[usize; 2]]) -> Result<(), Error> {
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        let ground = self.nodes.len();
        let mut parent: Vec<_> = (0..=ground).collect();
        for (i, node) in self.nodes.iter().enumerate() {
            if node.fixed {
                parent[i] = ground;
            }
        }
        for &[a, b] in links {
            let a = root(&mut parent, a);
            let b = root(&mut parent, b);
            if a == b {
                return Err(Error::InvalidProjection);
            }
            parent[a] = b;
        }
        Ok(())
    }

    fn equilibrate(
        &mut self,
        max_iterations: usize,
        test: StaticTolerance,
        links: &[[usize; 2]],
        faces: &[FaceLink],
        frames: &[(usize, FrameLink)],
        bodies: &mut [StaticBody],
    ) -> Result<(usize, Vec<Vec3>), AnalysisError> {
        let analysis = StaticAnalysis::Nonlinear {
            max_iterations,
            tolerance: test,
        };
        self.run_equilibrium(analysis, Finish::Strict, links, faces, frames, bodies)
            .map(|(count, _, reactions)| (count, reactions))
    }

    pub(super) fn run_equilibrium(
        &mut self,
        analysis: StaticAnalysis,
        mut finish: Finish<'_, '_>,
        links: &[[usize; 2]],
        faces: &[FaceLink],
        frames: &[(usize, FrameLink)],
        bodies: &mut [StaticBody],
    ) -> Result<(usize, bool, Vec<Vec3>), AnalysisError> {
        let commit_limit = !matches!(finish, Finish::Strict);
        let (max_iterations, test) = match analysis {
            StaticAnalysis::Linear => (1, None),
            StaticAnalysis::Nonlinear {
                max_iterations,
                tolerance,
            } => (max_iterations, Some(tolerance)),
        };
        if self.nodes.is_empty() || (!commit_limit && max_iterations == 0) {
            return Err(LinearError::InvalidInput.into());
        }
        if !self.gravity.is_finite() {
            return Err(Error::NonFinite.into());
        }
        let mut trial = self.clone();
        if !matches!(finish, Finish::Rheonomic { .. }) {
            for node in &mut trial.nodes {
                if !node.fixed {
                    node.velocity = Vec3::ZERO;
                }
            }
        }
        let (mut size, bases) = trial.equilibrium_bases();
        let mut reactions = match &finish {
            Finish::Increment(search) => search.initial.to_vec(),
            Finish::Rheonomic { initial, .. } => initial.to_vec(),
            _ => vec![Vec3::ZERO; links.len() + faces.len()],
        };
        if reactions.len() > size / 3 {
            return Err(Error::InvalidProjection.into());
        }
        let mut frame_rows = FrameRow::build(self, frames, bodies.len(), true)?;
        let body_start = size;
        size += 6 * bodies.len();
        let mut previous_frame = vec![None; frame_rows.len()];
        let frame_start = size + 3 * reactions.len();
        let mut residual = vec![0.; frame_start + frame_rows.len()];
        let mut entries = Vec::new();
        let mut current = Vec::new();
        let mut previous_blocks = vec![None; faces.len()];
        let mut correction_passed = false;
        for count in 0..=max_iterations {
            entries.clear();
            residual.fill(0.);
            trial.assemble_equilibrium(&bases, &mut residual, &mut entries)?;
            trial.assemble_ties(&bases, links, &reactions, size, &mut residual, &mut entries);
            for (rigid, rhs) in bodies
                .iter()
                .zip(residual[body_start..size].as_chunks_mut::<6>().0)
            {
                let f = rigid.force + self.gravity * rigid.mass;
                let t = rigid.frame.rotation.conjugate().rotate(rigid.torque);
                rhs.copy_from_slice(&[f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            if !bodies.is_empty() {
                current.clear();
                current.extend_from_slice(&residual[..size]);
            }
            for (i, constraint) in frame_rows.iter().enumerate() {
                let row = frame_start + i;
                let point = trial.nodes[constraint.node].position;
                let (axis, spin, origin) = if let Some(rigid) = bodies.get(constraint.body) {
                    let (axis, spin) = rigid.jacobian(point, constraint.axis);
                    (axis, spin, rigid.frame.transform_point(constraint.origin))
                } else {
                    (constraint.axis, Vec3::ZERO, constraint.origin)
                };
                residual[row] = axis.dot(origin - point);
                // Chrono loads reactions with the previous Jacobian, then
                // refreshes the local lever arm for the next correction.
                let (prev_axis, prev_spin) = previous_frame[i]
                    .replace((axis, spin))
                    .unwrap_or((axis, spin));
                let mut block = |base: usize, v: Vec3, old: Vec3| {
                    for (j, (value, prior)) in [v.x, v.y, v.z]
                        .into_iter()
                        .zip([old.x, old.y, old.z])
                        .enumerate()
                    {
                        residual[base + j] += prior * constraint.multiplier;
                        if !bodies.is_empty() {
                            current[base + j] += value * constraint.multiplier;
                        }
                        if value != 0. {
                            entries.push((row, base + j, value));
                            entries.push((base + j, row, value));
                        }
                    }
                };
                if let Some(base) = bases[constraint.node] {
                    block(base, axis, prev_axis);
                }
                if !bodies.is_empty() {
                    let base = body_start + 6 * constraint.body;
                    block(base, -axis, -prev_axis);
                    block(base + 3, spin, prev_spin);
                }
            }
            if !faces.is_empty() {
                current.clear();
                current.extend_from_slice(&residual[..size]);
            }
            for (i, link) in faces.iter().enumerate() {
                let index = links.len() + i;
                let row = size + 3 * index;
                let (gap, blocks) = link.evaluate(&trial)?;
                residual[row..row + 3].copy_from_slice(&[-gap.x, -gap.y, -gap.z]);
                // ChSystem loads Jᵀλ from the preceding solve before refreshing
                // the Jacobian for this correction. The initial multiplier is zero.
                let previous = previous_blocks[i].replace(blocks).unwrap_or(blocks);
                let identity = [Vec3::X, Vec3::Y, Vec3::Z];
                let point = (link.node, (identity, identity));
                let vertices = link.face.into_iter().zip(blocks.into_iter().zip(previous));
                for (id, (columns, old)) in std::iter::once(point).chain(vertices) {
                    let Some(base) = bases[id] else { continue };
                    for (j, column) in columns.into_iter().enumerate() {
                        residual[base + j] += old[j].dot(reactions[index]);
                        current[base + j] += column.dot(reactions[index]);
                        for (k, value) in [column.x, column.y, column.z].into_iter().enumerate() {
                            if value != 0. {
                                entries.push((base + j, row + k, value));
                                entries.push((row + k, base + j, value));
                            }
                        }
                    }
                }
            }
            if let Finish::Rheonomic { motion, .. } = &finish {
                trial.subtract_inertia(motion, &mut residual[..size]);
            }
            if !residual.iter().chain(&current).all(|v| v.is_finite()) {
                return Err(Error::NonFinite.into());
            }
            if let Finish::Increment(search) = &mut finish {
                if count < max_iterations
                    && !correction_passed
                    && search.reduce(count, &residual[..size], &mut trial, &mut reactions)
                {
                    continue;
                }
            }
            // Validate the updated elements before accepting even a small correction.
            let converged = match test {
                None => count == 1 || size == 0,
                // C++ checks the residual before each Newton correction,
                // with no additional convergence test after the last solve.
                Some(StaticTolerance::Residual(_)) if commit_limit && count == max_iterations => {
                    false
                }
                Some(StaticTolerance::Residual(tolerance)) => {
                    let balanced = residual.iter().all(|v| v.abs() < tolerance);
                    // A changed normal derivative can leave a stale reaction
                    // balanced only in the preceding frame. Correct it before commit.
                    if balanced && current.iter().any(|v| v.abs() >= tolerance) {
                        residual[..size].copy_from_slice(&current);
                        false
                    } else {
                        balanced
                    }
                }
                Some(StaticTolerance::Correction { .. }) => size == 0 || correction_passed,
            };
            if converged || (commit_limit && count == max_iterations) {
                // Even a balanced initial state can hide dependent face constraints.
                if count == 0 && (!faces.is_empty() || !bodies.is_empty()) {
                    CsrMatrix::from_triplets(residual.len(), entries)?.factor_lu()?;
                }
                let start = reactions.len();
                reactions.resize(start + frames.len(), Vec3::ZERO);
                for constraint in &frame_rows {
                    let axis = bodies
                        .get(constraint.body)
                        .map_or(constraint.axis, |rigid| {
                            rigid.frame.rotation.rotate(constraint.axis)
                        });
                    reactions[start + constraint.link] += axis * constraint.multiplier;
                }
                if !reactions.iter().all(|force| force.is_finite()) {
                    return Err(Error::NonFinite.into());
                }
                self.nodes = trial.nodes;
                return Ok((count, converged, reactions));
            }
            if count == max_iterations {
                break;
            }
            // Compression can give a bar negative transverse stiffness.
            let mut dx = CsrMatrix::from_triplets(residual.len(), std::mem::take(&mut entries))?
                .factor_lu()?
                .solve(&residual)?;
            if let Finish::Increment(search) = &mut finish {
                search.apply(&mut dx);
            }
            for (force, &[x, y, z]) in reactions
                .iter_mut()
                .zip(dx[size..frame_start].as_chunks::<3>().0)
            {
                *force -= Vec3::new(x, y, z);
                if !force.is_finite() {
                    return Err(Error::NonFinite.into());
                }
            }
            for (constraint, delta) in frame_rows.iter_mut().zip(&dx[frame_start..]) {
                constraint.multiplier -= delta;
            }
            for (rigid, delta) in bodies
                .iter_mut()
                .zip(dx[body_start..size].as_chunks::<6>().0)
            {
                rigid.increment(delta)?;
            }
            let mut squared = 0.;
            for (node, base) in trial.nodes.iter_mut().zip(&bases) {
                if let Some(i) = *base {
                    let old = node.position;
                    node.position += Vec3::new(dx[i], dx[i + 1], dx[i + 2]);
                    if !node.position.is_finite() {
                        return Err(Error::NonFinite.into());
                    }
                    if let Some(StaticTolerance::Correction { relative, absolute }) = test {
                        let p = node.position;
                        for (new, previous) in [(p.x, old.x), (p.y, old.y), (p.z, old.z)] {
                            let scale = absolute + relative * new.abs();
                            if !scale.is_finite() {
                                return Err(Error::NonFinite.into());
                            }
                            // Chrono multiplies by the reciprocal. Division also
                            // handles tiny scales whose reciprocal overflows.
                            let weight = scale.recip();
                            let weighted = if weight.is_finite() {
                                (new - previous) * weight
                            } else {
                                (new - previous) / scale
                            };
                            squared += weighted * weighted;
                        }
                    }
                }
            }
            correction_passed = matches!(test, Some(StaticTolerance::Correction { .. }))
                && (squared / size as f64).sqrt() < 1.;
        }
        Err(LinearError::NoConvergence.into())
    }

    pub(super) fn equilibrium_bases(&self) -> (usize, Vec<Option<usize>>) {
        let mut size = 0;
        let bases: Vec<_> = self
            .nodes
            .iter()
            .map(|n| {
                if n.fixed {
                    None
                } else {
                    size += 3;
                    Some(size - 3)
                }
            })
            .collect();
        (size, bases)
    }

    pub(super) fn assemble_ties(
        &self,
        bases: &[Option<usize>],
        links: &[[usize; 2]],
        reactions: &[Vec3],
        size: usize,
        residual: &mut [f64],
        entries: &mut Vec<(usize, usize, f64)>,
    ) {
        // [K Jᵀ; J 0] [dx; -dλ] = [F + Jᵀλ; -gap].
        for (i, &[a, b]) in links.iter().enumerate() {
            let row = size + 3 * i;
            let gap = self.nodes[a].position - self.nodes[b].position;
            residual[row..row + 3].copy_from_slice(&[-gap.x, -gap.y, -gap.z]);
            let f = reactions[i];
            for (id, sign) in [(a, 1.), (b, -1.)] {
                if let Some(base) = bases[id] {
                    for (j, force) in [f.x, f.y, f.z].into_iter().enumerate() {
                        residual[base + j] += sign * force;
                        entries.push((base + j, row + j, sign));
                        entries.push((row + j, base + j, sign));
                    }
                }
            }
        }
    }

    pub(super) fn subtract_inertia(&self, motion: &[NodeMotion], residual: &mut [f64]) {
        // StateSetup packs active XYZ nodes in mesh order. Bars,
        // solids and point masses all contribute to the diagonal.
        let active = self.nodes.iter().filter(|n| !n.fixed);
        for ((r, node), rates) in residual
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .zip(active)
            .zip(motion)
        {
            let f = rates.acceleration * node.mass;
            r[0] -= f.x;
            r[1] -= f.y;
            r[2] -= f.z;
        }
    }

    pub(super) fn assemble_equilibrium(
        &self,
        bases: &[Option<usize>],
        residual: &mut [f64],
        entries: &mut Vec<(usize, usize, f64)>,
    ) -> Result<(), AnalysisError> {
        let add = |rhs: &mut [f64], id: usize, force: Vec3| {
            if let Some(i) = bases[id] {
                rhs[i] += force.x;
                rhs[i + 1] += force.y;
                rhs[i + 2] += force.z;
            }
        };
        for (i, node) in self.nodes.iter().enumerate() {
            add(residual, i, node.load + self.gravity_force(i));
        }
        // Supports stay at their current positions and have zero correction.
        for (id, bar) in self.bars.iter().enumerate() {
            let (axis, state) = bar.evaluate(&self.nodes)?;
            let force = axis * state.force;
            add(residual, bar.a, force);
            add(residual, bar.b, -force);
            assemble(
                entries,
                bases,
                &[bar.a, bar.b],
                &self.krm(id, 1., 0., 0.)?,
                1.,
                &[],
                residual,
            );
        }
        for solid in &self.solids {
            let positions = solid.ids.map(|i| self.nodes[i].position);
            let reference = solid.ids.map(|i| self.nodes[i].reference);
            let (state, k) = solid
                .element
                .frozen_response(positions, reference)
                .map_err(|_| Error::InvalidTetra)?;
            let mut forces = state.forces;
            if solid.damping != crate::tetra::Rayleigh::default() {
                let drag = solid.damping_forces(&self.nodes, true, false)?;
                for (force, viscous) in forces.iter_mut().zip(drag) {
                    *force += viscous;
                }
            }
            for (id, force) in solid.ids.into_iter().zip(forces) {
                add(residual, id, force);
            }
            assemble(entries, bases, &solid.ids, &k, 1., &[], residual);
        }
        Ok(())
    }
}
