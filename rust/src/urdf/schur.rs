//! Eliminate the six unconstrained floating-base velocities while retaining
//! the active joint coordinates for friction and travel constraints.

use super::Result;
use crate::dense::Cholesky;

#[derive(Debug)]
pub(super) struct Reduction {
    /// Row-major Schur complement in active joint order.
    pub(super) matrix: Vec<f64>,
    /// Joint bias in declaration order, with zeros at fixed joints.
    pub(super) bias: Vec<f64>,
    base: Cholesky,
    base_bias: [f64; 6],
    // Columns of the base-to-joint coupling, in active joint order.
    coupling: Vec<[f64; 6]>,
}

impl Reduction {
    /// Recover Δv_b by solving M_bb Δv_b = −dt b_b − M_bj Δv_j.
    pub(super) fn base_delta(&self, dt: f64, joint_delta: &[f64]) -> Result<[f64; 6]> {
        if !dt.is_finite()
            || dt <= 0.0
            || joint_delta.len() != self.coupling.len()
            || !joint_delta.iter().all(|v| v.is_finite())
        {
            return Err("invalid floating-base velocity update".into());
        }
        let mut impulse = self.base_bias.map(|v| -dt * v);
        for (column, delta) in self.coupling.iter().zip(joint_delta) {
            for (value, m) in impulse.iter_mut().zip(column) {
                *value -= m * delta;
            }
        }
        self.base
            .solve(&impulse)
            .map_err(|_| "floating-base velocity solve failed")?
            .try_into()
            .map_err(|_| "invalid floating-base dimension".into())
    }
}

/// The full matrix is ordered as six base coordinates followed by all joint
/// coordinates, including fixed joints. Active indices count from joint zero.
pub(super) fn reduce(mass: &[f64], bias: &[f64], active: &[usize]) -> Result<Reduction> {
    let n = bias.len();
    if n < 6
        || n.checked_mul(n) != Some(mass.len())
        || active.len() > n - 6
        || !mass.iter().chain(bias).all(|x| x.is_finite())
    {
        return Err("invalid floating-base system".into());
    }
    let mut used = vec![false; n - 6];
    for &id in active {
        if id >= used.len() || used[id] {
            return Err("invalid active joint indices".into());
        }
        used[id] = true;
    }
    let mut block = [0.; 36];
    for i in 0..6 {
        block[i * 6..i * 6 + 6].copy_from_slice(&mass[i * n..i * n + 6]);
    }
    let base = Cholesky::new(&block).map_err(|_| "singular or invalid floating-base inertia")?;
    for i in 0..6 {
        let d = 7 * i;
        if base.lower()[d].powi(2) <= 64. * f64::EPSILON * block[d] {
            return Err("numerically singular floating-base inertia".into());
        }
    }
    let base_bias = std::array::from_fn(|i| bias[i]);
    let free = base
        .solve(&base_bias)
        .map_err(|_| "floating-base bias solve failed")?;
    let size = active.len();
    let mut matrix = vec![0.; size * size];
    let mut reduced_bias = vec![0.; n - 6];
    let mut coupling = Vec::with_capacity(size);
    for (j, &id) in active.iter().enumerate() {
        let column = std::array::from_fn(|k| mass[k * n + 6 + id]);
        let response = base
            .solve(&column)
            .map_err(|_| "floating-base coupling solve failed")?;
        coupling.push(column);
        // Compute b_j − M_jb M_bb⁻¹ b_b and the upper triangle of
        // M_jj − M_jb M_bb⁻¹ M_bj. Mirror to avoid asymmetric roundoff.
        let project = |joint: usize, mut value: f64, x: &[f64]| -> Result<f64> {
            let start = (joint + 6) * n;
            for k in 0..6 {
                value -= mass[start + k] * x[k];
            }
            if !value.is_finite() {
                return Err("floating-base reduction overflow".into());
            }
            Ok(value)
        };
        reduced_bias[id] = project(id, bias[6 + id], &free)?;
        for (i, &row) in active[..=j].iter().enumerate() {
            let value = project(row, mass[(row + 6) * n + 6 + id], &response)?;
            // A joint moving a body relative to a massless base can lose
            // its entire inertia here, leaving a small positive roundoff.
            if i == j && value <= 64. * f64::EPSILON * mass[(6 + id) * n + 6 + id] {
                return Err("singular floating joint inertia".into());
            }
            matrix[i * size + j] = value;
            matrix[j * size + i] = value;
        }
    }
    Ok(Reduction {
        matrix,
        bias: reduced_bias,
        base,
        base_bias,
        coupling,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn identity(n: usize) -> Vec<f64> {
        let mut matrix = vec![0.; n * n];
        for i in 0..n {
            matrix[i * n + i] = 1.;
        }
        matrix
    }

    #[test]
    fn reversed_active_order_and_fixed_slot_match_full_equations() {
        let n = 9;
        let mut m = identity(n);
        // A coupled base block, two active joints and a zero row at joint 1.
        for (i, j, value) in [
            (0, 0, 3.),
            (5, 5, 2.),
            (0, 5, 1.),
            (6, 6, 4.),
            (7, 7, 0.),
            (8, 8, 5.),
            (0, 6, 1.),
            (5, 6, -1.),
            (0, 8, 2.),
            (6, 8, 0.5),
        ] {
            m[i * n + j] = value;
            m[j * n + i] = value;
        }
        let bias = [2., -3., 5., 0., 1., -2., 7., 0., 9.];
        let active = [2, 0];
        let reduced = reduce(&m, &bias, &active).unwrap();
        assert_eq!(reduced.bias[1], 0.);
        assert_eq!(reduced.matrix[1], reduced.matrix[2]);
        let dt = 0.125;
        let joint_delta = [-0.75, 1.25];
        let base = reduced.base_delta(dt, &joint_delta).unwrap();
        let mut delta = base.to_vec();
        delta.extend([joint_delta[1], 0., joint_delta[0]]);
        for i in 0..n {
            let full: f64 = m[i * n..(i + 1) * n]
                .iter()
                .zip(&delta)
                .map(|(a, b)| a * b)
                .sum::<f64>()
                + dt * bias[i];
            if i < 6 || i == 7 {
                assert!(full.abs() < 1e-12);
            } else {
                let row = if i == 8 { 0 } else { 1 };
                let condensed = dt * reduced.bias[i - 6]
                    + reduced.matrix[2 * row] * joint_delta[0]
                    + reduced.matrix[2 * row + 1] * joint_delta[1];
                assert!((full - condensed).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn no_active_joints_still_advances_the_base() {
        let base = reduce(&identity(6), &[2.; 6], &[]).unwrap();
        assert!(base.matrix.is_empty() && base.bias.is_empty());
        assert_eq!(base.base_delta(0.25, &[]).unwrap(), [-0.5; 6]);
        let fixed = reduce(&identity(7), &[0.; 7], &[]).unwrap();
        assert_eq!(fixed.bias, [0.]);
        assert!(fixed.matrix.is_empty());
    }

    #[test]
    fn cancellation_of_joint_inertia_rejects_roundoff_pivot() {
        let mut matrix = identity(7);
        matrix[6] = 1.;
        matrix[42] = 1.;
        matrix[48] += f64::EPSILON;
        assert!(reduce(&matrix, &[0.; 7], &[0]).is_err());
    }

    #[test]
    fn singular_base_invalid_indices_and_nonfinite_inputs_fail() {
        let mass = identity(8);
        assert!(reduce(&[0.; 64], &[0.; 8], &[0]).is_err());
        assert!(reduce(&mass, &[0.; 8], &[0, 0]).is_err());
        assert!(reduce(&mass, &[0.; 8], &[2]).is_err());
        assert!(reduce(&mass, &[0.; 7], &[]).is_err());
        assert!(reduce(&mass, &[f64::NAN; 8], &[]).is_err());
        let reduced = reduce(&mass, &[0.; 8], &[1]).unwrap();
        assert!(reduced.base_delta(1., &[]).is_err());
        assert!(reduced.base_delta(1., &[f64::INFINITY]).is_err());
        assert!(reduced.base_delta(0., &[0.]).is_err());
    }
}
