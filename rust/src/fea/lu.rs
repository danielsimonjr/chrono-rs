//! `LU_factor` and `LU_solve` of ChUtilsFEA.h: Crout's LU decomposition with implicit row scaling and partial
//! pivoting (Numerical Recipes `ludcmp` and `lubksb`), on a fixed-size dense matrix stored row-major as `[[f64; N]; N]`.
//! ChUtilsFEA.h documents that `LU_factor` returns false for a singular matrix, but the compiled function replaces an
//! exact zero pivot by 1e-20 and returns true. [`lu_factor`] follows the documentation and rejects an exact zero pivot;
//! [`lu_factor_with`] with `compiled_quirks` gives the compiled factors.

/// The pivot that replaces an exact zero on the diagonal.
pub const TINY: f64 = 1e-20;

/// A factorization: the combined L (unit diagonal, below) and U (on and above the diagonal) factors, the pivot row
/// chosen at each column (`INDX`), and whether any rows were exchanged.
#[derive(Clone, Debug, PartialEq)]
pub struct LuFactor<const N: usize> {
    pub lu: [[f64; N]; N],
    pub pivots: [usize; N],
    pub pivoting: bool,
}

/// `LU_factor`. Returns `None` for a matrix with a zero row (C++ returns false), for an exact zero pivot (a singular
/// matrix, as the header documents) and for non-finite entries, where the C++ pivot index stays uninitialized.
pub fn lu_factor<const N: usize>(a: &[[f64; N]; N]) -> Option<LuFactor<N>> {
    lu_factor_with(a, false)
}

/// `LU_factor` with `compiled_quirks`: an exact zero pivot becomes [`TINY`] and the factorization goes on, as compiled.
pub fn lu_factor_with<const N: usize>(
    a: &[[f64; N]; N],
    compiled_quirks: bool,
) -> Option<LuFactor<N>> {
    if N == 0 || !a.iter().flatten().all(|x| x.is_finite()) {
        return None;
    }
    let mut vv = [0.; N];
    for (scale, row) in vv.iter_mut().zip(a) {
        let largest = row
            .iter()
            .fold(0f64, |m, x| if x.abs() > m { x.abs() } else { m });
        if largest == 0. {
            return None;
        }
        *scale = 1. / largest;
    }
    let mut a = *a;
    let mut pivots = [0; N];
    let mut pivoting = false;
    for j in 0..N {
        for i in 0..j {
            let mut sum = a[i][j];
            for k in 0..i {
                sum -= a[i][k] * a[k][j];
            }
            a[i][j] = sum;
        }
        let mut largest = 0.;
        let mut imax = j;
        for i in j..N {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= a[i][k] * a[k][j];
            }
            a[i][j] = sum;
            let dum = vv[i] * sum.abs();
            if dum >= largest {
                imax = i;
                largest = dum;
            }
        }
        if j != imax {
            a.swap(imax, j);
            pivoting = true;
            vv[imax] = vv[j];
        }
        pivots[j] = imax;
        if a[j][j] == 0. {
            if !compiled_quirks {
                return None;
            }
            a[j][j] = TINY;
        }
        if j != N - 1 {
            let dum = 1. / a[j][j];
            for row in a.iter_mut().skip(j + 1) {
                row[j] *= dum;
            }
        }
    }
    a.iter()
        .flatten()
        .all(|x| x.is_finite())
        .then_some(LuFactor {
            lu: a,
            pivots,
            pivoting,
        })
}

impl<const N: usize> LuFactor<N> {
    /// `LU_solve`: the solution of `A x = b`, with forward substitution that skips the leading zeros of `b`.
    pub fn solve(&self, b: &[f64; N]) -> Option<[f64; N]> {
        if !b.iter().all(|x| x.is_finite()) || self.pivots.iter().any(|&p| p >= N) {
            return None;
        }
        let a = &self.lu;
        let mut b = *b;
        let mut first = 0;
        for i in 0..N {
            let ll = self.pivots[i];
            let mut sum = b[ll];
            b[ll] = b[i];
            if first != 0 {
                for j in first - 1..i {
                    sum -= a[i][j] * b[j];
                }
            } else if sum != 0. {
                first = i + 1;
            }
            b[i] = sum;
        }
        for i in (0..N).rev() {
            let mut sum = b[i];
            for j in i + 1..N {
                sum -= a[i][j] * b[j];
            }
            b[i] = sum / a[i][i];
        }
        b.iter().all(|x| x.is_finite()).then_some(b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solves_a_pivoted_system() {
        let a = [[0., 2., 1.], [1., 1., 0.], [3., 0., 1.]];
        let f = lu_factor(&a).unwrap();
        assert!(f.pivoting);
        let x = f.solve(&[3., 2., 4.]).unwrap();
        for (row, b) in a.iter().zip([3., 2., 4.]) {
            let r: f64 = row.iter().zip(&x).map(|(p, q)| p * q).sum();
            assert!((r - b).abs() < 1e-14);
        }
    }

    #[test]
    fn rejects_zero_rows_and_non_finite_values() {
        assert!(lu_factor(&[[1., 2.], [0., 0.]]).is_none());
        assert!(lu_factor(&[[1., f64::NAN], [0., 1.]]).is_none());
        let f = lu_factor(&[[1., 0.], [0., 1.]]).unwrap();
        assert!(f.solve(&[f64::INFINITY, 0.]).is_none());
        // A zero column is singular: rejected by default, the pivot TINY as compiled.
        assert!(lu_factor(&[[1., 0.], [1., 0.]]).is_none());
        let g = lu_factor_with(&[[1., 0.], [1., 0.]], true).unwrap();
        assert_eq!(g.lu[1][1], TINY);
    }
}
