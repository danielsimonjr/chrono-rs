//! ChStaticNonLinearAnalysis for unconstrained XYZ nodes
//! and fixed supports. Each correction freezes the current polar frames.
use super::{assemble, AnalysisError, CsrMatrix, Error, LinearError, Mesh, Vec3};

#[derive(Clone, Copy)]
enum Convergence {
    Residual(f64),
    Correction { relative: f64, absolute: f64 },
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
        if !tolerance.is_finite() || tolerance <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        self.equilibrate(max_iterations, Convergence::Residual(tolerance))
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
            Convergence::Correction { relative, absolute },
        )
    }

    fn equilibrate(
        &mut self,
        max_iterations: usize,
        test: Convergence,
    ) -> Result<usize, AnalysisError> {
        if self.nodes.is_empty() || max_iterations == 0 {
            return Err(LinearError::InvalidInput.into());
        }
        if !self.gravity.is_finite() {
            return Err(Error::NonFinite.into());
        }
        let mut trial = self.clone();
        for node in &mut trial.nodes {
            if !node.fixed {
                node.velocity = Vec3::ZERO;
            }
        }
        let mut size = 0;
        let bases: Vec<_> = trial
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
        let mut residual = vec![0.; size];
        let mut entries = Vec::new();
        let mut correction_passed = false;
        for count in 0..=max_iterations {
            entries.clear();
            residual.fill(0.);
            trial.assemble_equilibrium(&bases, &mut residual, &mut entries)?;
            if !residual.iter().all(|v| v.is_finite()) {
                return Err(Error::NonFinite.into());
            }
            // Validate the updated elements before accepting even a small correction.
            let converged = match test {
                Convergence::Residual(tolerance) => residual.iter().all(|v| v.abs() < tolerance),
                Convergence::Correction { .. } => size == 0 || correction_passed,
            };
            if converged {
                self.nodes = trial.nodes;
                return Ok(count);
            }
            if count == max_iterations {
                break;
            }
            // Compression can give a bar negative transverse stiffness.
            let dx = CsrMatrix::from_triplets(size, std::mem::take(&mut entries))?
                .factor_lu()?
                .solve(&residual)?;
            let mut squared = 0.;
            for (node, base) in trial.nodes.iter_mut().zip(&bases) {
                if let Some(i) = *base {
                    let old = node.position;
                    node.position += Vec3::new(dx[i], dx[i + 1], dx[i + 2]);
                    if !node.position.is_finite() {
                        return Err(Error::NonFinite.into());
                    }
                    if let Convergence::Correction { relative, absolute } = test {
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
            correction_passed = (squared / size as f64).sqrt() < 1.;
        }
        Err(LinearError::NoConvergence.into())
    }

    fn assemble_equilibrium(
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
            add(residual, i, node.load + self.gravity * node.mass);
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
                let drag = solid.damping_forces(&self.nodes, true, true)?;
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
