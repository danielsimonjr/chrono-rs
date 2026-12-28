//! Scalar Schur operations in ChSystemDescriptor.cpp, with compact,
//! active multiplier vectors and no assembled constraint matrix.
use super::{
    checked, finite, DescriptorRow, InvalidInput, NumericalBreakdown, Result, SystemDescriptor,
};
use crate::dense::dot;

impl SystemDescriptor {
    /// Supply the inverse mass in row-major active DOF order, including
    /// additional pure-mass blocks. Its numerical correctness is up to the caller.
    pub fn set_mass_inverse(&mut self, values: &[f64]) -> Result<()> {
        if self.n == 0 || self.n.checked_mul(self.n) != Some(values.len()) || !finite(values) {
            return Err(InvalidInput);
        }
        self.inverse_mass = Some(values.to_vec());
        Ok(())
    }

    pub fn has_mass_inverse(&self) -> bool {
        self.inverse_mass.is_some()
    }

    fn row_product(&self, row: &DescriptorRow, x: &[f64]) -> f64 {
        self.sides(row)
            .map(|(offset, j)| dot(j, &x[offset..offset + j.len()]))
            .sum()
    }

    /// Maximum absolute violation and maximum absolute unilateral
    /// residual times multiplier. Chrono includes disabled rows here.
    pub fn feasibility(&self) -> Result<(f64, f64)> {
        let x = self.state();
        let (mut violation, mut complementarity) = (0.0_f64, 0.0_f64);
        for row in &self.rows {
            let residual =
                self.row_product(row, &x) + row.flags.compliance() * row.lambda + row.bias;
            if !residual.is_finite() {
                return Err(NumericalBreakdown);
            }
            let error = if row.flags.is_unilateral() {
                complementarity = complementarity.max((residual * row.lambda).abs());
                residual.min(0.)
            } else {
                residual
            };
            violation = violation.max(error.abs());
        }
        if !complementarity.is_finite() {
            return Err(NumericalBreakdown);
        }
        Ok((violation, complementarity))
    }

    /// Replay the pre-#585 Schur routines, which ignored the descriptor mass factor.
    /// This override applies to the current layout. A fresh insertion resets it, as for the supplied inverse.
    pub fn set_legacy_schur_mass_factor(&mut self, on: bool) {
        self.legacy_schur_mass = on;
    }

    // Zero may be used for stiffness-only matrix assembly, but not an inverse-mass correction.
    fn schur_scale(&self) -> Result<f64> {
        let scale = if self.legacy_schur_mass {
            1.
        } else {
            self.mass_factor.recip()
        };
        if !self.supports_schur() || scale <= 0. || !scale.is_finite() {
            return Err(InvalidInput);
        }
        Ok(scale)
    }

    fn apply_inverse(&self, x: &[f64]) -> Result<Vec<f64>> {
        let scale = self.schur_scale()?;
        if let Some(inverse) = &self.inverse_mass {
            return checked(
                inverse
                    .chunks_exact(self.n)
                    .map(|r| scale * dot(r, x))
                    .collect(),
            );
        }
        let mut result = Vec::with_capacity(self.n);
        for v in self.active() {
            let start = v.offset() as usize;
            result.extend(
                v.inverse_times(&x[start..start + v.dof()])?
                    .into_iter()
                    .map(|v| scale * v),
            );
        }
        checked(result)
    }

    fn schur_correction(&self, lambda: &[f64]) -> Result<Vec<f64>> {
        if lambda.len() != self.k || !finite(lambda) {
            return Err(InvalidInput);
        }
        let mut impulse = vec![0.; self.n];
        for (row, l) in self.active_rows().zip(lambda) {
            for (offset, j) in self.sides(row) {
                for (slot, a) in impulse[offset..].iter_mut().zip(j) {
                    *slot += a * l;
                }
            }
        }
        self.apply_inverse(&impulse)
    }

    /// Select consecutive normal and two tangential rows for Schur diagonal
    /// averaging. Pass sorted, disjoint starts in **stored** constraint order.
    /// Each triplet must be fully enabled and span the same pair of variables.
    /// An empty list restores independent rows. The product itself and scalar
    /// projection rules never change. As in Chrono, an explicit system-level
    /// mass inverse bypasses the per-contact diagonal preconditioner.
    pub fn set_friction_averaging(&mut self, starts: &[usize]) -> Result<()> {
        let mut groups = Vec::with_capacity(starts.len().min(self.k / 3));
        let mut cursor = 0;
        let mut active = 0;
        for &start in starts {
            let gap = self.rows.get(cursor..start).ok_or(InvalidInput)?;
            let group = self.rows[start..].get(..3).ok_or(InvalidInput)?;
            if group
                .iter()
                .any(|r| !r.flags.is_active() || r.variables != group[0].variables)
            {
                return Err(InvalidInput);
            }
            active += gap.iter().filter(|r| r.flags.is_active()).count();
            groups.push(active);
            active += 3;
            cursor = start + 3;
        }
        self.friction_starts = groups;
        Ok(())
    }

    /// Diagonal of J (c_a M)⁻¹ Jᵀ + compliance with any selected local averages.
    pub fn schur_diagonal(&self) -> Result<Vec<f64>> {
        let scale = self.schur_scale()?;
        let mut result = Vec::with_capacity(self.k);
        for row in self.active_rows() {
            let mut entry = row.flags.compliance();
            if let Some(m) = &self.inverse_mass {
                for (offset, j) in self.sides(row) {
                    for (i, a) in j.iter().enumerate() {
                        let start = (offset + i) * self.n;
                        entry += scale * a * self.row_product(row, &m[start..start + self.n]);
                    }
                }
            } else {
                for (&id, j) in row.variables.iter().zip(&row.jacobian) {
                    let v = &self.variables[id];
                    if v.is_active() {
                        entry += scale * dot(j, &v.inverse_times(j)?);
                    }
                }
            }
            result.push(entry);
        }
        if self.inverse_mass.is_none() {
            for &start in &self.friction_starts {
                let triplet = &mut result[start..start + 3];
                let average = triplet.iter().sum::<f64>() * (1. / 3.);
                triplet.fill(average);
            }
        }
        checked(result)
    }

    /// Compute (J (c_a M)⁻¹ Jᵀ + compliance) λ, optionally returning the
    /// reciprocal diagonal. The local inverse path also writes (c_a M)⁻¹ Jᵀ λ
    /// to active variables, as in Chrono. External inverses leave them alone.
    pub fn schur_product(
        &mut self,
        lambda: &[f64],
        inverse_diagonal: bool,
    ) -> Result<(Vec<f64>, Option<Vec<f64>>)> {
        let correction = self.schur_correction(lambda)?;
        let result = checked(
            self.active_rows()
                .zip(lambda)
                .map(|(r, l)| self.row_product(r, &correction) + r.flags.compliance() * l)
                .collect(),
        )?;
        let diagonal = if inverse_diagonal {
            Some(checked(
                self.schur_diagonal()?.into_iter().map(f64::recip).collect(),
            )?)
        } else {
            None
        };
        if self.k != 0 && !self.has_mass_inverse() {
            self.set_state(&correction)?;
        }
        Ok((result, diagonal))
    }

    /// Write (c_a M)⁻¹f to the active variables and return −J (c_a M)⁻¹f − b.
    pub fn schur_rhs(&mut self) -> Result<Vec<f64>> {
        let mif = self.apply_inverse(&self.forces())?;
        let result = checked(
            self.active_rows()
                .map(|r| -self.row_product(r, &mif) - r.bias)
                .collect(),
        )?;
        self.set_state(&mif)?;
        Ok(result)
    }

    /// Apply the stored multipliers to a supplied base velocity. With no
    /// base Chrono uses current state for local inverses and zero for an
    /// external inverse.
    pub fn schur_increment(&mut self, base: Option<&[f64]>) -> Result<()> {
        if base.is_some_and(|x| x.len() != self.n || !finite(x)) {
            return Err(InvalidInput);
        }
        let mut q = self.schur_correction(&self.multipliers())?;
        if let Some(x) = base {
            for (a, b) in q.iter_mut().zip(x) {
                *a += b;
            }
        } else if !self.has_mass_inverse() {
            for (a, b) in q.iter_mut().zip(self.state()) {
                *a += b;
            }
        }
        self.set_state(&checked(q)?)
    }

    /// Add (c_a M)⁻¹Jᵀλ to the current state. Supply one value per active row.
    pub fn schur_increment_by(&mut self, lambda: &[f64]) -> Result<()> {
        let q = self.schur_correction(lambda)?;
        let state = checked(
            self.state()
                .into_iter()
                .zip(q)
                .map(|(x, y)| x + y)
                .collect(),
        )?;
        self.set_state(&state)
    }
}
