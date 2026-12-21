//! Dense and diagonal variable blocks for Chrono solver descriptors.
//!
//! Corresponds to `ChVariablesGeneric` and `ChVariablesGenericDiagonalMass`.
//! The disabled flag is a descriptor filter. Individual block operations
//! still apply when disabled, just as in Chrono.
use crate::{linear::LinearError, sparsity::SparseMatrix, vehicle_json::Object};

/// A single variable's differential state, right-hand side and mass.
/// Dense matrices use row-major storage, diagonal blocks store only the diagonal.
#[derive(Clone, Debug, PartialEq)]
pub struct Variables {
    state: Vec<f64>,
    force: Vec<f64>,
    mass: Vec<f64>,
    // As in ChVariablesGeneric, this is separate user-provided storage.
    // A diagonal block instead divides by mass directly.
    inverse: Option<Vec<f64>>,
    offset: u32,
    disabled: bool,
}

fn validate(v: &[f64], len: usize) -> Result<(), LinearError> {
    if v.len() != len || v.iter().any(|x| !x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    Ok(())
}

fn assign(dst: &mut [f64], src: &[f64]) -> Result<(), LinearError> {
    validate(src, dst.len())?;
    dst.copy_from_slice(src);
    Ok(())
}

fn checked(x: f64) -> Result<f64, LinearError> {
    x.is_finite()
        .then_some(x)
        .ok_or(LinearError::NumericalBreakdown)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl Default for Variables {
    fn default() -> Self {
        Self::dense(1).unwrap()
    }
}

impl Variables {
    /// Create a dense block with zero state and force and identity mass
    /// and inverse. Supports 1 to 1024 degrees of freedom.
    pub fn dense(dof: usize) -> Result<Self, LinearError> {
        if !(1..=1024).contains(&dof) {
            return Err(LinearError::InvalidInput);
        }
        let mut block = Self::diagonal(dof)?;
        let mut mass = vec![0.; dof * dof];
        for x in mass.iter_mut().step_by(dof + 1) {
            *x = 1.;
        }
        block.inverse = Some(mass.clone());
        block.mass = mass;
        Ok(block)
    }

    /// Create a diagonal block with unit masses and zero state and force.
    /// Supports 1 to 250,000 degrees of freedom.
    pub fn diagonal(dof: usize) -> Result<Self, LinearError> {
        if !(1..=250_000).contains(&dof) {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            state: vec![0.; dof],
            force: vec![0.; dof],
            mass: vec![1.; dof],
            inverse: None,
            offset: 0,
            disabled: false,
        })
    }

    pub fn dof(&self) -> usize {
        self.state.len()
    }
    pub fn is_diagonal(&self) -> bool {
        self.inverse.is_none()
    }
    pub fn is_active(&self) -> bool {
        !self.disabled
    }
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }
    pub fn offset(&self) -> u32 {
        self.offset
    }
    pub fn set_offset(&mut self, offset: u32) {
        self.offset = offset;
    }
    pub fn state(&self) -> &[f64] {
        &self.state
    }
    pub fn force(&self) -> &[f64] {
        &self.force
    }
    pub fn mass(&self) -> &[f64] {
        &self.mass
    }
    pub fn inverse_mass(&self) -> Option<&[f64]> {
        self.inverse.as_deref()
    }
    pub fn set_state(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(&mut self.state, v)
    }
    pub fn set_force(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(&mut self.force, v)
    }
    /// Set the row-major dense mass or just the diagonal. This leaves any
    /// stored dense inverse untouched. No positivity assumption is imposed.
    pub fn set_mass(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(&mut self.mass, v)
    }
    /// Dense blocks only. The caller supplies the inverse coefficients.
    pub fn set_inverse_mass(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(self.inverse.as_mut().ok_or(LinearError::InvalidInput)?, v)
    }

    /// Apply the stored dense inverse or perform componentwise division.
    /// Returns an error on division by zero or a nonfinite result.
    pub fn inverse_times(&self, x: &[f64]) -> Result<Vec<f64>, LinearError> {
        validate(x, self.dof())?;
        match &self.inverse {
            Some(m) => m
                .chunks(self.dof())
                .map(|row| checked(dot(row, x)))
                .collect(),
            None => x
                .iter()
                .zip(&self.mass)
                .map(|(v, d)| checked(v / d))
                .collect(),
        }
    }

    /// Add the local product to an existing vector. Failed products and
    /// accumulations leave the destination unchanged.
    pub fn add_mass_times(&self, result: &mut [f64], x: &[f64]) -> Result<(), LinearError> {
        validate(result, self.dof())?;
        validate(x, self.dof())?;
        self.add(result, Some(x), 1.)
    }

    fn range(&self) -> Result<std::ops::Range<usize>, LinearError> {
        let i = self.offset as usize;
        Ok(i..i.checked_add(self.dof()).ok_or(LinearError::InvalidInput)?)
    }

    /// Accumulate the scaled product in the global block at this offset.
    pub fn add_mass_times_into(
        &self,
        result: &mut [f64],
        x: &[f64],
        scale: f64,
    ) -> Result<(), LinearError> {
        let range = self.range()?;
        let x = x.get(range.clone()).ok_or(LinearError::InvalidInput)?;
        let y = result.get_mut(range).ok_or(LinearError::InvalidInput)?;
        self.add(y, Some(x), scale)
    }

    /// Accumulate the scaled mass diagonal starting at the global offset.
    pub fn add_mass_diagonal_into(
        &self,
        result: &mut [f64],
        scale: f64,
    ) -> Result<(), LinearError> {
        let y = result
            .get_mut(self.range()?)
            .ok_or(LinearError::InvalidInput)?;
        self.add(y, None, scale)
    }

    fn add(&self, y: &mut [f64], x: Option<&[f64]>, scale: f64) -> Result<(), LinearError> {
        if !scale.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        let mut next = Vec::with_capacity(self.dof());
        for (i, &old) in y.iter().enumerate() {
            let product = match (self.is_diagonal(), x) {
                (true, Some(x)) => self.mass[i] * x[i],
                (true, None) => self.mass[i],
                (false, Some(x)) => dot(&self.mass[i * x.len()..(i + 1) * x.len()], x),
                (false, None) => self.mass[i * (self.dof() + 1)],
            };
            next.push(checked(old + scale * product)?);
        }
        y.copy_from_slice(&next);
        Ok(())
    }

    /// Overwrite the mass at `(start_row + offset, start_column + offset)`.
    /// Dense blocks include every zero. Diagonal blocks touch only diagonal entries.
    pub fn paste_mass_into(
        &self,
        matrix: &mut SparseMatrix,
        start_row: usize,
        start_column: usize,
        scale: f64,
    ) -> Result<(), LinearError> {
        let offset = self.offset as usize;
        let row = start_row
            .checked_add(offset)
            .ok_or(LinearError::InvalidInput)?;
        let col = start_column
            .checked_add(offset)
            .ok_or(LinearError::InvalidInput)?;
        matrix.overwrite_block(
            [row, col],
            self.dof(),
            self.is_diagonal(),
            &self.mass,
            scale,
        )
    }

    /// Chrono's Linux JSON archive stores only the degree count, disabled
    /// flag and offset. It does not include the mass, state or force arrays.
    pub fn metadata_json(&self) -> String {
        format!(
            r#"{{"variables":{{"_version_N6chrono11ChVariablesE":0,"ndof":{},"disabled":{},"offset":{}}}}}"#,
            self.dof(),
            self.disabled,
            self.offset
        )
    }

    /// Restore a named ChVariables metadata record to a compatible block.
    /// A mismatched dimension is rejected to avoid invalidating its storage.
    pub fn read_metadata(&mut self, text: &str) -> Result<(), LinearError> {
        const VERSION: &str = "_version_N6chrono11ChVariablesE";
        if text.len() > 4096 {
            return Err(LinearError::InvalidInput);
        }
        let root = Object::parse_archive(text).ok_or(LinearError::InvalidInput)?;
        let obj = root.object("variables").ok_or(LinearError::InvalidInput)?;
        if !root.only_keys(&["variables"])
            || !obj.only_keys(&[VERSION, "ndof", "disabled", "offset"])
            || obj.id(VERSION) != Some(0)
            || obj.id("ndof") != Some(self.dof() as u32)
        {
            return Err(LinearError::InvalidInput);
        }
        let offset = obj.id("offset").ok_or(LinearError::InvalidInput)?;
        let disabled = obj.boolean("disabled").ok_or(LinearError::InvalidInput)?;
        self.offset = offset;
        self.disabled = disabled;
        Ok(())
    }
}
