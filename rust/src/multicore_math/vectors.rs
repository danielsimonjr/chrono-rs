//! Packed arithmetic from real2.cpp, real3.cpp, real4.cpp and simd_non.h.
//! Four lanes are XYZW for real4 or WXYZ for quaternions. Arithmetic here
//! is componentwise, including scalar broadcasts. Use Quat for rotations.
use std::ops::{Add, Div, Mul, Neg, Sub};

/// Operations in Wasm opcode order. Unqualified operations use four lanes.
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
}

impl VectorOperation {
    pub const ALL: [Self; 27] = {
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
        }
    }

    /// Set compiled_quirks for the C++ scalar fallback. It adds lane 1
    /// during four-component subtraction and rounds half away from zero.
    /// Otherwise subtraction is componentwise and ties round to even as on
    /// SSE and AVX. Reject malformed batches and non-finite inputs or results.
    pub fn apply(self, left: &[f64], right: &[f64], compiled_quirks: bool) -> Option<Vec<f64>> {
        self.batch(
            left,
            right,
            compiled_quirks,
            if compiled_quirks {
                f64::round
            } else {
                f64::round_ties_even
            },
        )
    }

    /// Same as [Self::apply], using single precision for every operation.
    pub fn apply_f32(self, left: &[f32], right: &[f32], compiled_quirks: bool) -> Option<Vec<f32>> {
        self.batch(
            left,
            right,
            compiled_quirks,
            if compiled_quirks {
                f32::round
            } else {
                f32::round_ties_even
            },
        )
    }

    fn batch<T>(self, left: &[T], right: &[T], scalar: bool, round: fn(T) -> T) -> Option<Vec<T>>
    where
        T: Copy
            + Into<f64>
            + From<u8>
            + PartialOrd
            + Add<Output = T>
            + Sub<Output = T>
            + Mul<Output = T>
            + Div<Output = T>
            + Neg<Output = T>,
    {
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
        for (k, x) in left.chunks_exact(a).enumerate() {
            let y = &right[k * b..(k + 1) * b];
            match self {
                Negate => output.extend(x.iter().map(|&v| -v)),
                Broadcast => output.extend([x[0]; 4]),
                Xyz => output.extend_from_slice(&x[..3]),
                Round => output.extend(x.iter().copied().map(round)),
                Dot4 => output.extend(
                    y.as_chunks::<3>()
                        .0
                        .iter()
                        .map(|r| x[0] * r[0] + x[1] * r[1] + x[2] * r[2]),
                ),
                Less3 => output.push(T::from(u8::from(x < y))),
                Greater3 => output.push(T::from(u8::from(x > y))),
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
