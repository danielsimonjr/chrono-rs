//! Assembly for two-node elements with six velocity DOFs per node.
use crate::{linear::CsrMatrix, math::Vec3};

pub(crate) struct Equation {
    pub tangent: super::Matrix12,
    pub rhs: [Vec3; 4],
}

/// Eliminate clamped DOFs and solve for free velocities. On return, rows
/// of rhs for clamped DOFs hold the residual for reaction recovery.
pub(super) fn solve(
    active: &[Option<usize>],
    dofs: usize,
    rhs: &mut [Vec3],
    equations: impl Iterator<Item = Option<Equation>>,
) -> Option<Vec<f64>> {
    solve_indexed(
        active,
        dofs,
        rhs,
        &[],
        equations.enumerate().map(|(e, eq)| ([e, e + 1], eq)),
    )
}

/// Assemble member ends into shared nodes, including closed loops and branches.
/// The caller validates connectivity when constructing the mesh.
pub(super) fn solve_indexed(
    active: &[Option<usize>],
    dofs: usize,
    rhs: &mut [Vec3],
    prescribed: &[[Vec3; 2]],
    equations: impl Iterator<Item = ([usize; 2], Option<Equation>)>,
) -> Option<Vec<f64>> {
    let mut entries = Vec::new();
    let mut constrained = Vec::new();
    for (ends, equation) in equations {
        let Equation {
            tangent,
            rhs: local,
        } = equation?;
        for i in 0..4 {
            rhs[2 * ends[i / 2] + i % 2] += local[i];
        }
        for (i, row) in tangent.iter().enumerate() {
            for (j, &value) in row.iter().enumerate() {
                if !value.is_finite() {
                    return None;
                }
                if value == 0. {
                    continue;
                }
                if let Some(col) = active[ends[j / 6]] {
                    let c = col + j % 6;
                    if let Some(r) = active[ends[i / 6]] {
                        entries.push((r + i % 6, c, value));
                    } else {
                        constrained.push((6 * ends[i / 6] + i % 6, c, value));
                    }
                } else if !prescribed.is_empty() {
                    // Eliminate known end velocities from every equation,
                    // including supported rows used for reaction recovery.
                    rhs[2 * ends[i / 6] + (i % 6) / 3][i % 3] -=
                        value * prescribed[ends[j / 6]][(j % 6) / 3][j % 3];
                }
            }
        }
    }
    let mut velocity = vec![0.; dofs];
    for (node, &offset) in active.iter().enumerate() {
        if let Some(i) = offset {
            for j in 0..6 {
                velocity[i + j] = rhs[2 * node + j / 3][j % 3];
            }
        }
    }
    if dofs > 0 {
        velocity = CsrMatrix::from_triplets(dofs, entries)
            .ok()?
            .factor_lu_with_limit(64 * dofs)
            .ok()?
            .solve(&velocity)
            .ok()?;
    }
    for (row, col, value) in constrained {
        rhs[row / 3][row % 3] -= value * velocity[col];
    }
    Some(velocity)
}
