//! The backward-difference Jacobians of `ChLoad::ComputeJacobian` and `ChLoadCustomMultiple::ComputeJacobian`
//! (ChLoad.cpp:419), shared by the node-to-body loads of the mixed mesh, the rigid-body bushings and the hinge
//! springs of the Euler beams.

/// `K = -dQ/dx` and `R = -dQ/dv` of a generalized force `Q` on `n` coordinates, row-major `n x n`: column `col` is
/// `(Q1 - Q0) * (-1 / delta)` with `Q1 = q(col, velocity)`, the force after the caller incremented position-level
/// (`velocity` false) or velocity-level coordinate `col` by `delta`. Without `rates`, `R` is left empty for a force
/// that does not depend on velocities, whose differences would vanish. `q` runs once per column, the position-level
/// columns in order and then the velocity-level ones, so a caller can carry state from one column to the next (the
/// compiled bushing does). `None` when `q` fails, returns a force of another length, or a difference is not finite.
pub(crate) fn backward_jacobians(
    q0: &[f64],
    n: usize,
    rates: bool,
    delta: f64,
    mut q: impl FnMut(usize, bool) -> Option<Vec<f64>>,
) -> Option<(Vec<f64>, Vec<f64>)> {
    if q0.len() != n {
        return None;
    }
    let mut k = vec![0.; n * n];
    let mut r = if rates { vec![0.; n * n] } else { Vec::new() };
    for (matrix, velocity) in [(&mut k, false), (&mut r, true)] {
        if matrix.is_empty() {
            continue;
        }
        for col in 0..n {
            let q1 = q(col, velocity)?;
            if q1.len() != n {
                return None;
            }
            for row in 0..n {
                matrix[row * n + col] = (q1[row] - q0[row]) * (-1.0 / delta);
            }
        }
    }
    k.iter().chain(&r).all(|x| x.is_finite()).then_some((k, r))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn columns_are_the_backward_differences() {
        // Q = -(A x + B v) for a linear force gives K = A and R = B to the rounding of the differences.
        let a = [2., -1., 0.5, 3.];
        let b = [0.25, 0., -2., 1.];
        let force = |x: [f64; 2], v: [f64; 2]| {
            (0..2)
                .map(|i| {
                    -(a[2 * i] * x[0] + a[2 * i + 1] * x[1] + b[2 * i] * v[0] + b[2 * i + 1] * v[1])
                })
                .collect::<Vec<_>>()
        };
        let (x, v) = ([0.3, -0.7], [1.1, 0.2]);
        let q0 = force(x, v);
        let (k, r) = backward_jacobians(&q0, 2, true, 1e-8, |col, velocity| {
            let (mut x1, mut v1) = (x, v);
            if velocity {
                v1[col] += 1e-8
            } else {
                x1[col] += 1e-8
            }
            Some(force(x1, v1))
        })
        .unwrap();
        for i in 0..4 {
            assert!(
                (k[i] - a[i]).abs() < 1e-6 && (r[i] - b[i]).abs() < 1e-6,
                "{k:?} {r:?}"
            );
        }
        assert!(
            backward_jacobians(&q0, 2, false, 1e-8, |_, _| Some(q0.clone()))
                .unwrap()
                .1
                .is_empty()
        );
        assert!(backward_jacobians(&q0, 2, true, 1e-8, |_, _| Some(vec![0.])).is_none());
        assert!(backward_jacobians(&q0, 2, true, 1e-8, |_, _| None).is_none());
        assert!(backward_jacobians(&q0, 3, true, 1e-8, |_, _| Some(q0.clone())).is_none());
        assert!(
            backward_jacobians(&q0, 2, true, 1e-8, |_, _| Some(vec![f64::INFINITY; 2])).is_none()
        );
    }
}
