//! Assembly for two-node elements with six velocity DOFs per node.
use crate::{linear::CsrMatrix, math::Vec3};

pub(crate) struct Equation {
    pub tangent: super::Matrix12,
    pub rhs: [Vec3; 4],
}

/// Bilateral velocity constraint at a pair of nodes. Each multiplier
/// times the negative Jacobian transpose gives the nodal impulses.
pub(super) struct Constraint {
    pub nodes: [usize; 2],
    pub jacobian: [Vec3; 4],
    pub target: f64,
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
    constraints: &[Constraint],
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
    // Append the symmetric constraint blocks J and J^T to the tangent.
    // A prescribed end contributes to both the required speed and the
    // support reaction in the same way as a prescribed member column.
    let size = dofs + constraints.len();
    let mut velocity = vec![0.; size];
    for (k, constraint) in constraints.iter().enumerate() {
        let row = dofs + k;
        velocity[row] = constraint.target;
        for (end, node) in constraint.nodes.into_iter().enumerate() {
            for j in 0..6 {
                let x = constraint.jacobian[2 * end + j / 3][j % 3];
                if x == 0. {
                    continue;
                }
                if let Some(col) = active[node] {
                    entries.push((row, col + j, x));
                    entries.push((col + j, row, x));
                } else {
                    constrained.push((6 * node + j, row, x));
                    if !prescribed.is_empty() {
                        velocity[row] -= x * prescribed[node][j / 3][j % 3];
                    }
                }
            }
        }
    }
    for (node, &offset) in active.iter().enumerate() {
        if let Some(i) = offset {
            for j in 0..6 {
                velocity[i + j] = rhs[2 * node + j / 3][j % 3];
            }
        }
    }
    if size > 0 {
        velocity = CsrMatrix::from_triplets(size, entries)
            .ok()?
            .factor_lu_with_limit(64 * size)
            .ok()?
            .solve(&velocity)
            .ok()?;
    }
    for (row, col, value) in constrained {
        rhs[row / 3][row % 3] -= value * velocity[col];
    }
    Some(velocity)
}
