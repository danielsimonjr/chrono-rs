//! Compact records for the integer vectors, symmetric matrices and
//! quaternion helpers in Chrono's multicore_math.
use crate::{
    collision::{prims::mat33, system::abs_rotate},
    math::{Quat, Vec3},
};

/// Operations in Wasm opcode order. Every 32-bit integer is exactly
/// representable in the f64 transport, including the unsigned upper half.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompactOperation {
    SubtractInt3,
    SubtractIntScalar,
    AddInt3,
    AddIntScalar,
    ClampInt3,
    MaxInt3,
    MinInt3,
    ToUint3,
    SortUint4,
    SortUint3,
    SubtractUint3,
    LessUint3,
    GreaterUint3,
    EqualUint3,
    NearestPow,
    Expand,
    QuaternionMatrix,
    DiagonalVector,
    Shift33,
    Shift22,
    Cofactor22,
    LargestColumn22,
    Cofactor33,
    LargestColumn33,
    NormalizeQuaternion,
    AbsRotate,
}

impl CompactOperation {
    pub const ALL: [Self; 26] = {
        use CompactOperation::*;
        [
            SubtractInt3,
            SubtractIntScalar,
            AddInt3,
            AddIntScalar,
            ClampInt3,
            MaxInt3,
            MinInt3,
            ToUint3,
            SortUint4,
            SortUint3,
            SubtractUint3,
            LessUint3,
            GreaterUint3,
            EqualUint3,
            NearestPow,
            Expand,
            QuaternionMatrix,
            DiagonalVector,
            Shift33,
            Shift22,
            Cofactor22,
            LargestColumn22,
            Cofactor33,
            LargestColumn33,
            NormalizeQuaternion,
            AbsRotate,
        ]
    };

    /// Left, right and result widths. Expand produces a variable number of
    /// values, so its result width is zero. ClampInt3 uses lower then upper XYZ.
    pub const fn widths(self) -> (usize, usize, usize) {
        use CompactOperation::*;
        match self {
            SubtractInt3 | AddInt3 | MaxInt3 | MinInt3 | SubtractUint3 | DiagonalVector => {
                (3, 3, 3)
            }
            SubtractIntScalar | AddIntScalar | Shift22 => (3, 1, 3),
            ClampInt3 => (3, 6, 3),
            ToUint3 | SortUint3 | Cofactor22 => (3, 0, 3),
            SortUint4 | NormalizeQuaternion => (4, 0, 4),
            LessUint3 | GreaterUint3 | EqualUint3 => (3, 3, 1),
            NearestPow => (1, 0, 1),
            Expand => (1, 1, 0),
            QuaternionMatrix => (4, 0, 9),
            Shift33 => (6, 1, 6),
            LargestColumn22 => (3, 0, 2),
            Cofactor33 => (6, 0, 6),
            LargestColumn33 => (6, 0, 3),
            AbsRotate => (4, 3, 3),
        }
    }

    /// Use signed i32 inputs for Int and u32 for Uint. Reject signed overflow
    /// and wrap unsigned subtraction as in C++. ToUint3 truncates before
    /// checking the range. Expand takes values then counts, with at most
    /// 65,536 output elements. Matrices use the lower triangle by columns.
    pub fn apply(self, left: &[f64], right: &[f64]) -> Option<Vec<f64>> {
        let (a, b, c) = self.widths();
        let count = left.len() / a;
        if !left.len().is_multiple_of(a)
            || count.checked_mul(b)? != right.len()
            || !left.iter().chain(right).all(|x| x.is_finite())
        {
            return None;
        }
        let mut out = Vec::new();
        out.try_reserve_exact(count.checked_mul(c)?).ok()?;
        for (i, x) in left.chunks_exact(a).enumerate() {
            self.append(x, &right[i * b..(i + 1) * b], &mut out)?;
        }
        out.iter().all(|x| x.is_finite()).then_some(out)
    }

    fn append(self, x: &[f64], y: &[f64], out: &mut Vec<f64>) -> Option<()> {
        use CompactOperation::*;
        match self {
            SubtractInt3 | SubtractIntScalar | AddInt3 | AddIntScalar | ClampInt3 | MaxInt3
            | MinInt3 => {
                for (i, &value) in x.iter().enumerate() {
                    let a = signed(value)?;
                    let b = signed(y[if y.len() == 1 { 0 } else { i }])?;
                    let result = match self {
                        AddInt3 | AddIntScalar => a.checked_add(b)?,
                        SubtractInt3 | SubtractIntScalar => a.checked_sub(b)?,
                        ClampInt3 => b.max(a.min(signed(y[3 + i])?)),
                        MaxInt3 => a.max(b),
                        MinInt3 => a.min(b),
                        _ => unreachable!(),
                    };
                    out.push(result.into());
                }
            }
            ToUint3 => {
                for &value in x {
                    out.push(unsigned(value.trunc())?.into());
                }
            }
            SortUint4 | SortUint3 => {
                let mut v = [0; 4];
                for (a, &b) in v.iter_mut().zip(x) {
                    *a = unsigned(b)?;
                }
                v[..x.len()].sort_unstable();
                out.extend(v[..x.len()].iter().copied().map(f64::from));
            }
            SubtractUint3 | LessUint3 | GreaterUint3 | EqualUint3 => {
                let xyz = |v: &[f64]| Some([unsigned(v[0])?, unsigned(v[1])?, unsigned(v[2])?]);
                let (a, b) = (xyz(x)?, xyz(y)?);
                match self {
                    SubtractUint3 => out.extend(
                        a.into_iter()
                            .zip(b)
                            .map(|(l, r)| f64::from(l.wrapping_sub(r))),
                    ),
                    LessUint3 => out.push(f64::from(a < b)),
                    GreaterUint3 => out.push(f64::from(a > b)),
                    EqualUint3 => out.push(f64::from(a == b)),
                    _ => unreachable!(),
                }
            }
            NearestPow => out.push(
                unsigned(x[0])?
                    .checked_next_power_of_two()
                    .unwrap_or(0)
                    .into(),
            ),
            Expand => {
                let n = unsigned(y[0])? as usize;
                if n > 65_536 - out.len() {
                    return None;
                }
                out.try_reserve(n).ok()?;
                out.resize(out.len() + n, x[0]);
            }
            QuaternionMatrix => {
                let m = mat33(Quat::new(x[0], x[1], x[2], x[3]));
                for j in 0..3 {
                    out.extend(m.map(|r| r[j]));
                }
            }
            DiagonalVector => out.extend(x.iter().zip(y).map(|(l, r)| l * r)),
            Shift33 => out.extend([x[0] - y[0], x[1], x[2], x[3] - y[0], x[4], x[5] - y[0]]),
            Shift22 => out.extend([x[0] - y[0], x[1], x[2] - y[0]]),
            Cofactor22 => out.extend([x[2], -x[1], x[0]]),
            LargestColumn22 => out.extend(largest([[x[0], x[1]], [x[1], x[2]]])),
            Cofactor33 => {
                let &[a, b, c, d, e, f] = x else {
                    return None;
                };
                out.extend([
                    d * f - e * e,
                    -b * f + e * c,
                    b * e - d * c,
                    a * f - c * c,
                    -a * e + b * c,
                    a * d - b * b,
                ]);
            }
            LargestColumn33 => {
                let &[a, b, c, d, e, f] = x else {
                    return None;
                };
                out.extend(largest([[a, b, c], [b, d, e], [c, e, f]]));
            }
            NormalizeQuaternion => {
                // simd_non.h sums the vector part first and multiplies by
                // the reciprocal. The scalar fallback guards tiny lengths.
                let &[w, a, b, c] = x else {
                    return None;
                };
                let length = (a * a + b * b + c * c + w * w).sqrt();
                if length < f64::EPSILON {
                    out.extend([1., 0., 0., 0.]);
                } else if !length.is_finite() {
                    return None;
                } else {
                    let inverse = 1. / length;
                    out.extend(x.iter().map(|v| v * inverse));
                }
            }
            AbsRotate => {
                let v = abs_rotate(
                    Quat::new(x[0], x[1], x[2], x[3]),
                    Vec3::new(y[0], y[1], y[2]),
                );
                out.extend([v.x, v.y, v.z]);
            }
        }
        Some(())
    }
}

fn signed(x: f64) -> Option<i32> {
    let value = x as i32;
    (f64::from(value) == x).then_some(value)
}
fn unsigned(x: f64) -> Option<u32> {
    let value = x as u32;
    (f64::from(value) == x).then_some(value)
}

// The last maximum wins ties. Both symmetric types default to the first
// coordinate axis if all the columns vanish.
fn largest<const N: usize>(columns: [[f64; N]; N]) -> [f64; N] {
    let mut best = [0.; N];
    best[0] = 1.;
    let mut scale = 0.;
    for column in columns {
        let norm = column.iter().map(|v| v * v).sum::<f64>();
        if norm > 0. && norm >= scale {
            scale = norm;
            best = column;
        }
    }
    if scale == 0. {
        best
    } else {
        best.map(|v| v / scale.sqrt())
    }
}
