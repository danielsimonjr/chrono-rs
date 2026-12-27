//! Shared core of the ANCF finite elements (`ChElementShellANCF_*`,
//! `ChElementBeamANCF_*`, `ChElementHexaANCF_*`): Gauss-Legendre quadrature
//! as in `ChQuadrature`, small dense matrix helpers, one error type and a
//! dense mesh that assembles any ANCF element the way Chrono's linearized
//! implicit Euler and `DoStaticLinear` do.
//!
//! Positions are in metres, time in seconds, forces in newtons. A node holds
//! its position (3 values) and its slope vectors (3 values each); the
//! generalised coordinates of an element are the node values in node order.
#![allow(clippy::needless_range_loop)]

use crate::quadrature::GaussLegendre;

pub mod solid;

/// Reasons an ANCF object refuses an input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A density, modulus or Poisson ratio is not finite or not admissible.
    InvalidMaterial,
    /// A layer has a non-positive thickness or a non-finite angle.
    InvalidLayer,
    /// The reference geometry is not finite or has a non-positive Jacobian.
    InvalidGeometry,
    /// A number is not finite, an index is unknown or a size is wrong.
    InvalidInput,
    /// A matrix that must be inverted is singular.
    Degenerate,
    /// The Jacobian was requested before the internal forces.
    NotEvaluated,
    /// A computation produced a value that is not finite.
    NumericalFailure,
    /// The linear system of a mesh is singular.
    SolveFailed,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid material",
            Self::InvalidLayer => "invalid layer",
            Self::InvalidGeometry => "invalid reference geometry",
            Self::InvalidInput => "invalid input",
            Self::Degenerate => "singular matrix",
            Self::NotEvaluated => "internal forces were not evaluated yet",
            Self::NumericalFailure => "non-finite result",
            Self::SolveFailed => "singular linear system",
        })
    }
}

impl std::error::Error for Error {}

/// Integral of `f(x, y, z)` over a box with `order` Gauss points per direction, with the
/// rule of `crate::quadrature::GaussLegendre` (`ChQuadrature::Integrate3D`). `limits` are
/// `[x_min, x_max, y_min, y_max, z_min, z_max]`. The first error of `f` is returned.
pub fn integrate_box<const N: usize>(
    limits: [f64; 6],
    order: usize,
    mut f: impl FnMut(f64, f64, f64) -> Result<[f64; N], Error>,
) -> Result<[f64; N], Error> {
    let rule = GaussLegendre::new(order).ok_or(Error::InvalidInput)?;
    let mut failure = None;
    let sum = rule.integrate_3d(
        [limits[0], limits[1]],
        [limits[2], limits[3]],
        [limits[4], limits[5]],
        |x, y, z| {
            f(x, y, z).unwrap_or_else(|e| {
                failure.get_or_insert(e);
                [0.; N]
            })
        },
    );
    match (failure, sum) {
        (Some(e), _) => Err(e),
        (None, Some(v)) => Ok(v),
        (None, None) => Err(Error::NumericalFailure),
    }
}

/// Product of an `R x K` and a `K x C` matrix.
pub fn mat_mul<const R: usize, const K: usize, const C: usize>(
    a: &[[f64; K]; R],
    b: &[[f64; C]; K],
) -> [[f64; C]; R] {
    let mut out = [[0.; C]; R];
    for i in 0..R {
        for k in 0..K {
            let aik = a[i][k];
            for j in 0..C {
                out[i][j] += aik * b[k][j];
            }
        }
    }
    out
}

/// Transpose of an `R x C` matrix.
pub fn transpose<const R: usize, const C: usize>(a: &[[f64; C]; R]) -> [[f64; R]; C] {
    let mut out = [[0.; R]; C];
    for i in 0..R {
        for j in 0..C {
            out[j][i] = a[i][j];
        }
    }
    out
}

/// Product of an `R x C` matrix and a vector.
pub fn mat_vec<const R: usize, const C: usize>(a: &[[f64; C]; R], x: &[f64; C]) -> [f64; R] {
    std::array::from_fn(|i| (0..C).map(|j| a[i][j] * x[j]).sum())
}

/// Inverse of a small square matrix by Gauss-Jordan elimination with partial
/// pivoting, or `None` when it is singular or not finite.
pub fn invert<const N: usize>(a: &[[f64; N]; N]) -> Option<[[f64; N]; N]> {
    let mut m = *a;
    let mut inv = [[0.; N]; N];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.;
    }
    for col in 0..N {
        let pivot = (col..N).max_by(|&p, &q| m[p][col].abs().total_cmp(&m[q][col].abs()))?;
        let p = m[pivot][col];
        if p == 0. || !p.is_finite() {
            return None;
        }
        m.swap(col, pivot);
        inv.swap(col, pivot);
        for k in 0..N {
            m[col][k] /= p;
            inv[col][k] /= p;
        }
        for row in 0..N {
            if row != col {
                let factor = m[row][col];
                if factor != 0. {
                    for k in 0..N {
                        m[row][k] -= factor * m[col][k];
                        inv[row][k] -= factor * inv[col][k];
                    }
                }
            }
        }
    }
    inv.iter().flatten().all(|v| v.is_finite()).then_some(inv)
}

/// Solution of `A x = b` for a dense row-major `n x n` matrix with partial pivoting.
pub fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>, n: usize) -> Result<Vec<f64>, Error> {
    if a.len() != n * n || b.len() != n {
        return Err(Error::InvalidInput);
    }
    for col in 0..n {
        let mut pivot = col;
        for row in col + 1..n {
            if a[row * n + col].abs() > a[pivot * n + col].abs() {
                pivot = row;
            }
        }
        let p = a[pivot * n + col];
        if p == 0. || !p.is_finite() {
            return Err(Error::SolveFailed);
        }
        if pivot != col {
            for k in 0..n {
                a.swap(col * n + k, pivot * n + k);
            }
            b.swap(col, pivot);
        }
        for row in col + 1..n {
            let factor = a[row * n + col] / p;
            if factor != 0. {
                for k in col..n {
                    a[row * n + k] -= factor * a[col * n + k];
                }
                b[row] -= factor * b[col];
            }
        }
    }
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= a[row * n + k] * b[k];
        }
        b[row] = s / a[row * n + row];
    }
    if b.iter().all(|v| v.is_finite()) {
        Ok(b)
    } else {
        Err(Error::SolveFailed)
    }
}

mod mesh;
pub(crate) use mesh::chrono_normalized;
pub(crate) use mesh::{BodyPose, Contacts, JoinedStep, MeshNode, MAX_MATRIX_ENTRIES};
pub use mesh::{
    ContactMaterial, ContactSettings, Element, LinearSolver, Link, Mesh, MeshContact,
    MeshMassProperties, MeshSystem, SavedState, MAX_ACCUMULATORS, MAX_BODY_LOADS,
    MAX_CONTACT_BOXES, MAX_DENSE, MAX_ELEMENTS, MAX_FACTOR_ENTRIES, MAX_MESH_SURFACES,
    MAX_NODE_CLOUDS, MAX_UNKNOWNS, RECOVERY_CLAMP, SPARSE_FROM, STATIC_CORRECTION_LIMIT,
    STATIC_RESIDUAL_LIMIT,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_integral_of_a_cubic_is_exact() {
        let v = integrate_box([0., 2., -1., 1., 0., 3.], 2, |x, y, z| {
            Ok([x * x * x + y * y + z])
        })
        .unwrap();
        // int x^3 = 4, int y^2 = 2/3, int z = 4.5 over the other extents.
        let expect = 4. * 2. * 3. + (2. / 3.) * 2. * 3. + 4.5 * 2. * 2.;
        assert!((v[0] - expect).abs() < 1e-12);
    }

    #[test]
    fn inverse_and_solve_agree() {
        let a = [[4., 1., 2.], [1., 3., 0.], [2., 0., 5.]];
        let inv = invert(&a).unwrap();
        let id = mat_mul(&a, &inv);
        for i in 0..3 {
            for j in 0..3 {
                assert!((id[i][j] - f64::from(u8::from(i == j))).abs() < 1e-14);
            }
        }
        assert!(invert(&[[1., 2.], [2., 4.]]).is_none());
        let x = solve_dense(vec![2., 1., 1., 3.], vec![3., 5.], 2).unwrap();
        assert!((x[0] - 0.8).abs() < 1e-14 && (x[1] - 1.4).abs() < 1e-14);
        assert_eq!(
            solve_dense(vec![1., 2., 2., 4.], vec![1., 1.], 2),
            Err(Error::SolveFailed)
        );
    }
}
