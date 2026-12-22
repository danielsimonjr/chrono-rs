//! Linearised implicit Euler terms of stiff loads, as ChTimestepperEulerImplicitLinearized applies them to
//! ChLoadBodyBodyBushing*: the velocity after the step solves `(M + dt R + dt² K) v = M v0 + dt f` under the constraints, with
//! `R = -dQ/dv` and `K = -dQ/dx` of the load. The projection solvers keep a diagonal inverse mass. With `H = L Lᵀ` the change of
//! variables `y = Lᵀ v` turns the system matrix into the identity, the free velocity into `L⁻¹ M v_free` and every constraint row
//! `J` into `J L⁻ᵀ`, so the same solvers handle the coupled block. The multipliers are the same in both variables. The matrix of a bushing
//! is not symmetric: the factorization takes its symmetric part and the antisymmetric part acts on the velocity of the start of
//! the step (one pass). The terms apply only to steps without NSC contact and to blocks of at most 192 degrees of freedom; other
//! steps keep the bushing as an explicit force.
use crate::{dense::Cholesky, solver::Constraint};
use std::collections::BTreeMap;

/// Largest block of coupled degrees of freedom, the limit of the dense factorization.
const MAX_DOF: usize = 192;

/// `dt R + dt² K` of the stiff loads of one step, as sparse entries between degrees of freedom of the projection (six per body:
/// world velocity, then angular velocity in the frame of the body at the start of the step).
#[derive(Default)]
pub(crate) struct Stiffness {
    entries: BTreeMap<(usize, usize), f64>,
}

impl Stiffness {
    /// Add the 12 × 12 terms of a load between the bodies `ids`. Fixed bodies carry no degrees of freedom.
    pub(crate) fn add(&mut self, ids: [usize; 2], fixed: [bool; 2], terms: &[[f64; 12]; 12]) {
        for (i, row) in terms.iter().enumerate() {
            for (j, &value) in row.iter().enumerate() {
                if !fixed[i / 6] && !fixed[j / 6] {
                    let key = (6 * ids[i / 6] + i % 6, 6 * ids[j / 6] + j % 6);
                    *self.entries.entry(key).or_insert(0.) += value;
                }
            }
        }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

/// The change of variables of one projection. `restore` undoes it.
pub(super) struct Frame {
    dofs: Vec<usize>,
    factor: Cholesky,
    saved: Vec<(usize, Vec<(usize, f64)>)>,
}

impl Frame {
    /// Transform the free velocity, the inverse masses and the rows. Returns None, leaving all inputs unchanged, when the block is
    /// too large or not positive definite: the caller then keeps the explicit load.
    pub(super) fn apply(
        stiffness: &Stiffness,
        inverse: &mut [f64],
        free: &mut [f64],
        start: &[f64],
        constraints: &mut [Constraint],
    ) -> Option<Self> {
        let mut dofs: Vec<usize> = stiffness
            .entries
            .keys()
            .flat_map(|&(i, j)| [i, j])
            .collect();
        dofs.sort_unstable();
        dofs.dedup();
        let n = dofs.len();
        if n == 0 || n > MAX_DOF || dofs.iter().any(|&d| d >= inverse.len()) {
            return None;
        }
        let slot = |dof: usize| dofs.binary_search(&dof).ok();
        let mass: Vec<f64> = dofs.iter().map(|&d| 1. / inverse[d]).collect();
        if !mass.iter().all(|m| m.is_finite() && *m > 0.) {
            return None;
        }
        let mut matrix = vec![0.; n * n];
        let mut skew = vec![0.; n * n];
        for (&(i, j), &value) in &stiffness.entries {
            let (i, j) = (slot(i)?, slot(j)?);
            matrix[i * n + j] += 0.5 * value;
            matrix[j * n + i] += 0.5 * value;
            skew[i * n + j] += 0.5 * value;
            skew[j * n + i] -= 0.5 * value;
        }
        for (i, m) in mass.iter().enumerate() {
            matrix[i * n + i] += m;
        }
        let factor = Cholesky::new(&matrix).ok()?;
        // Chrono solves the full matrix. The factorization takes its symmetric part, and the antisymmetric part acts on the
        // velocity of the start of the step, which the new velocity differs from by one step of acceleration.
        let rhs: Vec<f64> = dofs
            .iter()
            .enumerate()
            .zip(&mass)
            .map(|((i, &d), m)| {
                let lag: f64 = dofs
                    .iter()
                    .enumerate()
                    .map(|(j, &e)| skew[i * n + j] * start.get(e).copied().unwrap_or(0.))
                    .sum();
                m * free[d] - lag
            })
            .collect();
        let y = forward(factor.lower(), &rhs);
        if !y.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut saved = Vec::new();
        let mut rows = Vec::new();
        for (index, row) in constraints.iter().enumerate() {
            let mut column = vec![0.; n];
            let mut touched = false;
            let mut rest = Vec::new();
            for &(dof, value) in row.jacobian() {
                match slot(dof) {
                    Some(k) => {
                        column[k] += value;
                        touched = true;
                    }
                    None => rest.push((dof, value)),
                }
            }
            if touched {
                let z = forward(factor.lower(), &column);
                if !z.iter().all(|v| v.is_finite()) {
                    return None;
                }
                rest.extend(
                    dofs.iter()
                        .zip(&z)
                        .filter(|(_, v)| **v != 0.)
                        .map(|(&d, &v)| (d, v)),
                );
                saved.push((index, row.jacobian().to_vec()));
                rows.push((index, rest));
            }
        }
        for (index, row) in rows {
            constraints[index].set_jacobian(row);
        }
        for (&d, &value) in dofs.iter().zip(&y) {
            free[d] = value;
            inverse[d] = 1.;
        }
        Some(Self {
            dofs,
            factor,
            saved,
        })
    }

    /// Return the rows to their own variables and the velocity from `y` to `v = L⁻ᵀ y`.
    pub(super) fn restore(self, velocity: &mut [f64], constraints: &mut [Constraint]) {
        let y: Vec<f64> = self.dofs.iter().map(|&d| velocity[d]).collect();
        for (&d, v) in self.dofs.iter().zip(backward(self.factor.lower(), &y)) {
            velocity[d] = v;
        }
        for (index, row) in self.saved {
            constraints[index].set_jacobian(row);
        }
    }
}

/// Solve `L x = rhs` for a lower triangle stored by rows.
fn forward(l: &[f64], rhs: &[f64]) -> Vec<f64> {
    let n = rhs.len();
    let mut x = rhs.to_vec();
    for i in 0..n {
        for j in 0..i {
            x[i] -= l[i * n + j] * x[j];
        }
        x[i] /= l[i * n + i];
    }
    x
}

/// Solve `Lᵀ x = rhs`.
fn backward(l: &[f64], rhs: &[f64]) -> Vec<f64> {
    let n = rhs.len();
    let mut x = rhs.to_vec();
    for i in (0..n).rev() {
        for j in i + 1..n {
            x[i] -= l[j * n + i] * x[j];
        }
        x[i] /= l[i * n + i];
    }
    x
}
