//! Packed arithmetic from real2.cpp, real3.cpp, real4.cpp and simd_non.h.
//! Four lanes are XYZW for real4 or WXYZ for quaternions. Arithmetic here
//! is componentwise, including scalar broadcasts. Use Quat for rotations.
use std::ops::{Add, Div, Mul, Neg, Sub};

/// Scalar and vector operations in Wasm opcode order. See [Self::widths].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VectorOperation {
    Add,
    Subtract,
    Multiply,
    Divide,
    AddScalar,
    SubtractScalar,
    Scale,
    DivideScalar,
    Negate,
    Broadcast,
    Xyz,
    Dot4,
    Round,
    SubtractXyz,
    Add2,
    Subtract2,
    Add3,
    Subtract3,
    ReciprocalScale3,
    Min2,
    Max2,
    Less3,
    Greater3,
    Max3,
    Min3,
    MaxScalar3,
    MinScalar3,
    Sign,
    Square,
    Cube,
    Minimum,
    Maximum,
    IsZero,
    IsEqual,
    Lerp,
    Swap,
    Sort3,
    SwapIfGreater,
    Clamp,
    ClampMin,
    ClampMax,
    Normalize2,
    Normalize3,
    Sqrt3,
    SafeLength3,
    SafeNormalize3,
    MaxComponent3,
    MinComponent3,
    IsZero3,
    Sign3,
    Clamp3,
    Orthogonal3,
    UnitOrthogonal3,
    ClampLength3,
}

impl VectorOperation {
    pub const ALL: [Self; 54] = {
        use VectorOperation::*;
        [
            Add,
            Subtract,
            Multiply,
            Divide,
            AddScalar,
            SubtractScalar,
            Scale,
            DivideScalar,
            Negate,
            Broadcast,
            Xyz,
            Dot4,
            Round,
            SubtractXyz,
            Add2,
            Subtract2,
            Add3,
            Subtract3,
            ReciprocalScale3,
            Min2,
            Max2,
            Less3,
            Greater3,
            Max3,
            Min3,
            MaxScalar3,
            MinScalar3,
            Sign,
            Square,
            Cube,
            Minimum,
            Maximum,
            IsZero,
            IsEqual,
            Lerp,
            Swap,
            Sort3,
            SwapIfGreater,
            Clamp,
            ClampMin,
            ClampMax,
            Normalize2,
            Normalize3,
            Sqrt3,
            SafeLength3,
            SafeNormalize3,
            MaxComponent3,
            MinComponent3,
            IsZero3,
            Sign3,
            Clamp3,
            Orthogonal3,
            UnitOrthogonal3,
            ClampLength3,
        ]
    };

    /// Number of left, right and output components per record.
    /// Dot4 takes an XYZ vector and four successive XYZ vectors. SubtractXyz
    /// preserves the fourth lane. Less3 and Greater3 compare lexicographically.
    pub const fn widths(self) -> (usize, usize, usize) {
        use VectorOperation::*;
        match self {
            Add | Subtract | Multiply | Divide => (4, 4, 4),
            AddScalar | SubtractScalar | Scale | DivideScalar => (4, 1, 4),
            Negate => (4, 0, 4),
            Broadcast => (1, 0, 4),
            Xyz => (4, 0, 3),
            Dot4 => (3, 12, 4),
            Round => (3, 0, 3),
            SubtractXyz => (4, 3, 4),
            Add2 | Subtract2 => (2, 1, 2),
            Add3 | Subtract3 | ReciprocalScale3 | MaxScalar3 | MinScalar3 => (3, 1, 3),
            Min2 | Max2 => (2, 2, 2),
            Less3 | Greater3 => (3, 3, 1),
            Max3 | Min3 => (3, 3, 3),
            Sign | Square | Cube | IsZero => (1, 0, 1),
            Minimum | Maximum | MaxComponent3 | MinComponent3 | IsZero3 | SafeLength3 => (3, 0, 1),
            IsEqual | ClampMin | ClampMax => (1, 1, 1),
            Lerp | Clamp => (1, 2, 1),
            Swap | SwapIfGreater => (2, 0, 2),
            Sort3 | Normalize3 | Sqrt3 | Sign3 | Orthogonal3 | UnitOrthogonal3 => (3, 0, 3),
            Normalize2 => (2, 0, 2),
            SafeNormalize3 => (3, 3, 3),
            Clamp3 => (3, 6, 3),
            ClampLength3 => (3, 1, 3),
        }
    }

    /// Set compiled_quirks for the C++ scalar fallback at 7b1e0ed9a9. It adds lane 1
    /// during four-component subtraction and rounds half away from zero.
    /// Otherwise subtraction is componentwise and ties round to even as on
    /// SSE and AVX. ClampLength3 caps the length by default. Quirks
    /// reproduce the historical squared-length versus square-root comparison.
    /// Reject malformed batches and non-finite inputs or results.
    pub fn apply(self, left: &[f64], right: &[f64], compiled_quirks: bool) -> Option<Vec<f64>> {
        self.batch(left, right, compiled_quirks)
    }

    /// Same as [Self::apply], using single precision for every operation.
    pub fn apply_f32(self, left: &[f32], right: &[f32], compiled_quirks: bool) -> Option<Vec<f32>> {
        self.batch(left, right, compiled_quirks)
    }

    fn batch<T: Lane>(self, left: &[T], right: &[T], scalar: bool) -> Option<Vec<T>> {
        use VectorOperation::*;
        let (a, b, c) = self.widths();
        let count = left.len() / a;
        if !left.len().is_multiple_of(a)
            || count.checked_mul(b)? != right.len()
            || !left.iter().chain(right).all(|&x| x.into().is_finite())
        {
            return None;
        }
        let mut output = Vec::new();
        output.try_reserve_exact(count.checked_mul(c)?).ok()?;
        let zero = T::from(0);
        let one = T::from(1);
        let flag = |v| T::from(u8::from(v));
        for (k, x) in left.chunks_exact(a).enumerate() {
            let y = &right[k * b..(k + 1) * b];
            match self {
                Negate => output.extend(x.iter().map(|&v| -v)),
                Broadcast => output.extend([x[0]; 4]),
                Xyz => output.extend_from_slice(&x[..3]),
                Round => output.extend(x.iter().copied().map(|v| v.round_lane(scalar))),
                Dot4 => output.extend(
                    y.as_chunks::<3>()
                        .0
                        .iter()
                        .map(|r| x[0] * r[0] + x[1] * r[1] + x[2] * r[2]),
                ),
                Less3 => output.push(flag(x < y)),
                Greater3 => output.push(flag(x > y)),
                Sign => output.push(if x[0] < zero {
                    -one
                } else if x[0] > zero {
                    one
                } else {
                    zero
                }),
                Square => output.push(x[0] * x[0]),
                Cube => output.push(x[0] * x[0] * x[0]),
                Minimum | MinComponent3 => output.push(min(min(x[0], x[1]), x[2])),
                Maximum | MaxComponent3 => output.push(max(max(x[0], x[1]), x[2])),
                IsZero | IsZero3 => output.push(flag(x.iter().all(|v| v.abs() < T::EPSILON))),
                IsEqual => {
                    let diff = (x[0] - y[0]).abs();
                    output.push(flag(
                        diff < T::EPSILON || diff < T::EPSILON * max(x[0].abs(), y[0].abs()),
                    ));
                }
                Lerp => output.push(x[0] + (y[0] - x[0]) * y[1]),
                Swap | SwapIfGreater => {
                    if self == Swap || x[0] > x[1] {
                        output.extend([x[1], x[0]]);
                    } else {
                        output.extend_from_slice(x);
                    }
                }
                Sort3 => {
                    let mut v = [x[0], x[1], x[2]];
                    for i in [0, 1, 0] {
                        if v[i] > v[i + 1] {
                            v.swap(i, i + 1);
                        }
                    }
                    output.extend(v);
                }
                Clamp => {
                    let (l, h) = if y[0] > y[1] {
                        (y[1], y[0])
                    } else {
                        (y[0], y[1])
                    };
                    output.push(min(max(x[0], l), h));
                }
                ClampMin => output.push(max(y[0], x[0])),
                ClampMax => output.push(min(x[0], y[0])),
                Normalize2 | Normalize3 => {
                    let length = norm_squared(x).sqrt();
                    output.extend(x.iter().map(|&v| v / length));
                }
                Sqrt3 => output.extend(x.iter().copied().map(T::sqrt)),
                SafeLength3 => output.push(norm_squared(x).sqrt()),
                SafeNormalize3 => {
                    let d = norm_squared(x);
                    if d > zero {
                        let scale = one / d.sqrt();
                        output.extend(x.iter().map(|&v| v * scale));
                    } else {
                        output.extend_from_slice(y);
                    }
                }
                // Unlike the scalar Sign, Sign(real3) saturates each lane.
                Sign3 => output.extend(x.iter().map(|&v| max(min(v, one), -one))),
                Clamp3 => output.extend((0..3).map(|i| max(y[i], min(x[i], y[i + 3])))),
                Orthogonal3 | UnitOrthogonal3 => {
                    let [a, b, c] = [x[0], x[1], x[2]];
                    let v = if a.abs() < b.abs() && a.abs() < c.abs() {
                        [zero, c, -b]
                    } else if b.abs() <= a.abs() && b.abs() < c.abs() {
                        [-c, zero, a]
                    } else {
                        [b, -a, zero]
                    };
                    if self == Orthogonal3 {
                        output.extend(v);
                    } else {
                        let length = norm_squared(&v).sqrt();
                        output.extend(v.map(|s| s / length));
                    }
                }
                ClampLength3 => {
                    let limit = y[0];
                    if limit < zero {
                        return None;
                    }
                    if !scalar {
                        output.extend(clamp_length([x[0], x[1], x[2]], limit));
                        continue;
                    }
                    // The original real3.cpp:194 compares |x|² against sqrt(limit). This
                    // can lengthen a short vector or leave a long one alone.
                    let d = norm_squared(x);
                    if d > limit.sqrt() {
                        let scale = limit / d.sqrt();
                        output.extend(x.iter().map(|&v| v * scale));
                    } else {
                        output.extend_from_slice(x);
                    }
                }
                _ => {
                    for (i, &v) in x.iter().enumerate() {
                        if self == SubtractXyz && i == 3 {
                            output.push(v);
                            continue;
                        }
                        let w = y[if b == 1 { 0 } else { i }];
                        // std::min/max preserve the first signed zero on ties.
                        // SSE and AVX take the second. real2 always uses std.
                        let second = !scalar && a == 3 && w == v;
                        output.push(match self {
                            Add | AddScalar | Add2 | Add3 => v + w,
                            Subtract | SubtractScalar | SubtractXyz if scalar && i == 1 => v + w,
                            Subtract | SubtractScalar | SubtractXyz | Subtract2 | Subtract3 => {
                                v - w
                            }
                            Scale | Multiply => v * w,
                            Divide | DivideScalar => v / w,
                            ReciprocalScale3 => w / v,
                            Min2 | Min3 | MinScalar3 => {
                                if w < v || second {
                                    w
                                } else {
                                    v
                                }
                            }
                            Max2 | Max3 | MaxScalar3 => {
                                if w > v || second {
                                    w
                                } else {
                                    v
                                }
                            }
                            _ => unreachable!(),
                        });
                    }
                }
            }
        }
        output
            .iter()
            .all(|&x| x.into().is_finite())
            .then_some(output)
    }
}

fn min<T: Lane>(a: T, b: T) -> T {
    if b < a {
        b
    } else {
        a
    }
}
fn max<T: Lane>(a: T, b: T) -> T {
    if b > a {
        b
    } else {
        a
    }
}
fn norm_squared<T: Lane>(x: &[T]) -> T {
    x.iter().fold(T::from(0), |sum, &v| sum + v * v)
}

fn clamp_length<T: Lane>(x: [T; 3], limit: T) -> [T; 3] {
    if limit == T::from(0) {
        return x.map(|v| v * limit);
    }
    let peak = max(x[0].abs(), max(x[1].abs(), x[2].abs()));
    if peak <= limit - peak {
        return x;
    }
    let d = norm_squared(&x);
    let mut result =
        if d < T::MIN_POSITIVE || !d.into().is_finite() || limit < T::MIN_POSITIVE * peak {
            let unit = x.map(|v| v / peak);
            let length = norm_squared(&unit).sqrt();
            let ratio = limit / peak;
            if length <= ratio {
                return x;
            }
            // Keep minor lanes which would underflow on division by peak. Only
            // reconstruct from unit when the combined scale loses precision.
            let scale = ratio / length;
            if scale >= T::MIN_POSITIVE {
                x.map(|v| v * scale)
            } else {
                unit.map(|v| v * (limit / length))
            }
        } else {
            let length = d.sqrt();
            if length <= limit {
                return x;
            }
            x.map(|v| v * (limit / length))
        };
    // Rounding a diagonal to subnormal lanes can exceed the limit. Compare
    // in units of the limit to avoid overflow and underflow when squaring.
    while norm_squared(&result.map(|v| v / limit)).sqrt() > T::from(1) {
        result = result.map(T::towards_zero);
    }
    result
}

// Keep intermediate arithmetic at the precision selected by the caller.
trait Lane:
    Copy
    + Into<f64>
    + From<u8>
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    const EPSILON: Self;
    const MIN_POSITIVE: Self;
    fn sqrt(self) -> Self;
    fn abs(self) -> Self;
    fn towards_zero(self) -> Self;
    fn round_lane(self, scalar: bool) -> Self;
}
macro_rules! lane {
    ($t:ty) => {
        impl Lane for $t {
            const EPSILON: Self = <$t>::EPSILON;
            const MIN_POSITIVE: Self = <$t>::MIN_POSITIVE;
            fn sqrt(self) -> Self {
                self.sqrt()
            }
            fn abs(self) -> Self {
                self.abs()
            }
            fn towards_zero(self) -> Self {
                if self > 0. {
                    self.next_down()
                } else if self < 0. {
                    self.next_up()
                } else {
                    self
                }
            }
            fn round_lane(self, scalar: bool) -> Self {
                if scalar {
                    self.round()
                } else {
                    self.round_ties_even()
                }
            }
        }
    };
}
lane!(f32);
lane!(f64);
