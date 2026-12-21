//! Warm-start data for ChSolverADMM-style descriptors whose active rows
//! change between steps. The caller identifies the physical constraints.
use std::collections::{BTreeMap, BTreeSet};

use super::{finite, AdmmSolution, Constraint, SolveError};
use crate::{dense::MAX_DOF, math::Vec3};

/// A persistent contact point, with the current directions of the normal
/// and two tangential impulses in world space. Always use directions on
/// the same side of the contact. Assign a new key for a different witness.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdmmContactKey {
    pub id: u32,
    pub basis: [Vec3; 3],
}

/// One ID per leading bilateral scalar and one per trailing N/U/V triple.
/// IDs are unique within each category. Changing a bilateral coordinate's
/// meaning or sign requires a fresh ID. DOF order must remain unchanged.
#[derive(Clone, Copy, Debug, Default)]
pub struct AdmmRowKeys<'a> {
    pub bilateral: &'a [u32],
    pub contacts: &'a [AdmmContactKey],
}

impl AdmmRowKeys<'_> {
    pub(crate) fn validate(&self) -> Result<usize, SolveError> {
        if self.bilateral.len() > MAX_DOF
            || self.contacts.len() > (MAX_DOF - self.bilateral.len()) / 3
        {
            return Err(SolveError::InvalidSettings);
        }
        let mut seen = BTreeSet::new();
        for &key in self.bilateral {
            if !seen.insert(key) {
                return Err(SolveError::InvalidSettings);
            }
        }
        seen.clear();
        for contact in self.contacts {
            if !seen.insert(contact.id) {
                return Err(SolveError::InvalidSettings);
            }
            // Either handedness is allowed because the negative of an
            // orthonormal contact Jacobian is also a valid impulse basis.
            for (i, axis) in contact.basis.iter().enumerate() {
                if !axis.is_finite()
                    || (axis.norm_squared() - 1.).abs() > 1e-9
                    || contact.basis[..i]
                        .iter()
                        .any(|&other| axis.dot(other).abs() > 1e-9)
                {
                    return Err(SolveError::InvalidSettings);
                }
            }
        }
        Ok(self.bilateral.len() + 3 * self.contacts.len())
    }

    fn check_rows(&self, rows: &[Constraint]) -> Result<(), SolveError> {
        if self.validate()? != rows.len() {
            return Err(SolveError::InvalidSettings);
        }
        let joints = self.bilateral.len();
        for (i, row) in rows.iter().enumerate() {
            let normal = i >= joints && (i - joints).is_multiple_of(3);
            let lower_ok = if normal {
                row.lower.is_finite() && row.lower <= 0.
            } else {
                row.lower == f64::NEG_INFINITY
            };
            if !lower_ok || row.upper != f64::INFINITY {
                return Err(SolveError::InvalidConstraint(i));
            }
        }
        Ok(())
    }
}

/// Immutable snapshot of one ADMM result. Replace it after a successful
/// step so contacts absent for even one step lose their previous impulses.
#[derive(Clone, Debug)]
pub struct AdmmWarmStart {
    velocity: Vec<f64>,
    bilateral: BTreeMap<u32, f64>,
    contacts: BTreeMap<u32, ([Vec3; 3], [f64; 3])>,
}

impl AdmmWarmStart {
    /// Capture the output of a solve. The original rows can then be reused.
    pub fn capture(
        keys: AdmmRowKeys<'_>,
        rows: &[Constraint],
        result: &AdmmSolution,
    ) -> Result<Self, SolveError> {
        keys.check_rows(rows)?;
        let impulses: Vec<_> = rows.iter().map(|row| row.lambda).collect();
        Self::from_impulses(keys, &impulses, &result.velocity)
    }

    /// Import previously computed physical impulses and descriptor velocity.
    pub fn from_impulses(
        keys: AdmmRowKeys<'_>,
        impulses: &[f64],
        velocity: &[f64],
    ) -> Result<Self, SolveError> {
        if keys.validate()? != impulses.len()
            || impulses.iter().chain(velocity).any(|v| !v.is_finite())
        {
            return Err(SolveError::InvalidState);
        }
        let (locks, triples) = impulses.split_at(keys.bilateral.len());
        let bilateral = keys
            .bilateral
            .iter()
            .copied()
            .zip(locks.iter().copied())
            .collect();
        let contacts = keys
            .contacts
            .iter()
            .zip(triples.as_chunks::<3>().0)
            .map(|(key, &xyz)| (key.id, (key.basis, xyz)))
            .collect();
        Ok(Self {
            velocity: velocity.to_vec(),
            bilateral,
            contacts,
        })
    }

    pub fn velocity(&self) -> &[f64] {
        &self.velocity
    }

    /// Seed new rows with zeros. For surviving contacts preserve the world
    /// impulse by expressing it in the new frame. ADMM handles projection.
    pub fn remap(&self, keys: AdmmRowKeys<'_>) -> Result<Vec<f64>, SolveError> {
        let mut values = Vec::with_capacity(keys.validate()?);
        for id in keys.bilateral {
            values.push(self.bilateral.get(id).copied().unwrap_or(0.));
        }
        for key in keys.contacts {
            let triple = match self.contacts.get(&key.id) {
                None => [0.; 3],
                Some(&(basis, impulse)) if basis == key.basis => impulse,
                Some(&(basis, [n, u, v])) => {
                    let world = basis[0] * n + basis[1] * u + basis[2] * v;
                    key.basis.map(|axis| axis.dot(world))
                }
            };
            for value in triple {
                values.push(finite(value)?);
            }
        }
        Ok(values)
    }

    /// Atomically seed the current rows and return the previous velocity
    /// for [super::AdmmOptions::warm_velocity].
    pub fn apply(
        &self,
        keys: AdmmRowKeys<'_>,
        rows: &mut [Constraint],
    ) -> Result<&[f64], SolveError> {
        keys.check_rows(rows)?;
        let values = self.remap(keys)?;
        for (row, value) in rows.iter_mut().zip(values) {
            row.lambda = value;
        }
        Ok(self.velocity())
    }
}
