//! ChSystemDescriptor projection for scalar constraints and contact groups.
use super::{finite, InvalidInput, NumericalBreakdown, Result, SystemDescriptor};
use crate::solver::{project_cones, SolveError};

/// Overrides for selected rows, indexed in stored constraint order.
/// Contact rows must be enabled, share their variable pair and appear in
/// N,U,V order. A positive rolling or spinning coefficient adds three more
/// rows in spin, roll-U, roll-V order.
#[derive(Clone, Copy, Debug)]
pub enum ProjectionRule {
    /// ChConstraintTwoGenericBoxed with finite inclusive bounds.
    Boxed { row: usize, lower: f64, upper: f64 },
    /// Cohesion is an impulse. Rolling and spinning have units of length.
    Contact {
        row: usize,
        friction: f64,
        rolling: f64,
        spinning: f64,
        cohesion: f64,
    },
}

impl SystemDescriptor {
    /// Project active multipliers or the negative multiplier suffix of
    /// packed unknowns. Rules must be ordered and disjoint. Other rows
    /// use their scalar projection. No state is written on failure.
    pub fn project_mixed(
        &mut self,
        x: &[f64],
        packed: bool,
        rules: &[ProjectionRule],
    ) -> Result<Vec<f64>> {
        let n = if packed { self.n } else { 0 };
        if x.len() != n + self.k || !finite(x) {
            return Err(InvalidInput);
        }
        let sign = if packed { -1. } else { 1. };
        let mut out = x.to_vec();
        let values = &mut out[n..];
        for v in values.iter_mut() {
            *v *= sign;
        }
        let mut cursor = 0;
        let mut offset = 0;
        for &rule in rules {
            let row = match rule {
                ProjectionRule::Boxed { row, .. } | ProjectionRule::Contact { row, .. } => row,
            };
            for r in self
                .rows
                .get(cursor..row)
                .ok_or(InvalidInput)?
                .iter()
                .filter(|r| r.flags.is_active())
            {
                if r.flags.is_unilateral() {
                    values[offset] = values[offset].max(0.);
                }
                offset += 1;
            }
            let first = self.rows.get(row).ok_or(InvalidInput)?;
            if !first.flags.is_active() {
                return Err(InvalidInput);
            }
            let width = match rule {
                ProjectionRule::Boxed { lower, upper, .. } => {
                    if !finite(&[lower, upper]) || upper < lower {
                        return Err(InvalidInput);
                    }
                    values[offset] = values[offset].clamp(lower, upper);
                    1
                }
                ProjectionRule::Contact {
                    friction,
                    rolling,
                    spinning,
                    cohesion,
                    ..
                } => {
                    let width = if rolling > 0. || spinning > 0. { 6 } else { 3 };
                    let group = self.rows[row..].get(..width).ok_or(InvalidInput)?;
                    if group
                        .iter()
                        .any(|r| !r.flags.is_active() || r.variables != first.variables)
                    {
                        return Err(InvalidInput);
                    }
                    project_cones(
                        &mut values[offset..offset + width],
                        &[[friction, rolling, spinning]],
                        |_| cohesion,
                    )
                    .map_err(|e| match e {
                        SolveError::NumericalOverflow => NumericalBreakdown,
                        _ => InvalidInput,
                    })?;
                    width
                }
            };
            cursor = row + width;
            offset += width;
        }
        for r in self.rows[cursor..].iter().filter(|r| r.flags.is_active()) {
            if r.flags.is_unilateral() {
                values[offset] = values[offset].max(0.);
            }
            offset += 1;
        }
        self.set_multipliers(values)?;
        for v in values {
            *v *= sign;
        }
        Ok(out)
    }
}
