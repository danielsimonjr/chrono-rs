// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Symmetric stress and strain tensors in the order used by ChTensors.h.

use crate::eigen3::symmetric_eigen;

/// Physical normal and shear components in `[xx, yy, zz, yz, xz, xy]` order.
/// Engineering strain uses twice the physical off-diagonal entries.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tensor([f64; 6]);

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

impl Tensor {
    pub fn from_voigt(values: [f64; 6]) -> Option<Self> {
        values.iter().all(|x| x.is_finite()).then_some(Self(values))
    }

    pub fn from_engineering(mut values: [f64; 6]) -> Option<Self> {
        for v in &mut values[3..] {
            *v *= 0.5;
        }
        Self::from_voigt(values)
    }

    /// Require a symmetric row-major matrix of physical components.
    pub fn from_matrix(m: [[f64; 3]; 3]) -> Option<Self> {
        if m[0][1] != m[1][0] || m[0][2] != m[2][0] || m[1][2] != m[2][1] {
            return None;
        }
        Self::from_upper_triangle(m)
    }

    /// Use the diagonal and upper triangle of a finite matrix, mirroring
    /// `ChVoigtTensor::ConvertFromMatrix`. The lower half need not match.
    pub fn from_upper_triangle(m: [[f64; 3]; 3]) -> Option<Self> {
        if !m.as_flattened().iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(Self([m[0][0], m[1][1], m[2][2], m[1][2], m[0][2], m[0][1]]))
    }

    // Voigt order xx, yy, zz, yz, xz, xy, symmetric about the diagonal.
    fn index(row: usize, column: usize) -> Option<usize> {
        const SLOTS: [[usize; 3]; 3] = [[0, 5, 4], [5, 1, 3], [4, 3, 2]];
        SLOTS.get(row)?.get(column).copied()
    }

    /// Physical component at zero-based (row, column), including for a
    /// strain constructed from doubled engineering shear entries.
    pub fn component(self, row: usize, column: usize) -> Option<f64> {
        Some(self.0[Self::index(row, column)?])
    }

    /// Replace a physical component and its symmetric counterpart.
    /// For engineering strain use `engineering()` to recover doubled shear.
    pub fn with_component(mut self, row: usize, column: usize, value: f64) -> Option<Self> {
        self.0[Self::index(row, column)?] = value;
        Self::from_voigt(self.0)
    }

    pub fn voigt(self) -> [f64; 6] {
        self.0
    }

    pub fn engineering(self) -> [f64; 6] {
        let mut result = self.0;
        for v in &mut result[3..] {
            *v *= 2.;
        }
        result
    }

    pub fn matrix(self) -> [[f64; 3]; 3] {
        let [x, y, z, yz, xz, xy] = self.0;
        [[x, xy, xz], [xy, y, yz], [xz, yz, z]]
    }

    /// Apply `R T Rᵀ` with a proper row-major rotation.
    pub fn rotate(self, r: [[f64; 3]; 3]) -> Option<Self> {
        if !r.iter().flatten().all(|x| x.is_finite()) {
            return None;
        }
        for (i, a) in r.iter().enumerate() {
            if (dot(*a, *a) - 1.).abs() > 1e-12 || r[..i].iter().any(|b| dot(*a, *b).abs() > 1e-12)
            {
                return None;
            }
        }
        let [a, b, c] = r;
        let cross = [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ];
        if dot(cross, c) < 0. {
            return None;
        }
        let m = self.matrix();
        let rt = r.map(|v| m.map(|row| dot(v, row)));
        Self::from_voigt([
            dot(rt[0], a),
            dot(rt[1], b),
            dot(rt[2], c),
            dot(rt[1], c),
            dot(rt[0], c),
            dot(rt[0], b),
        ])
    }

    pub fn trace(self) -> f64 {
        self.0[0] + self.0[1] + self.0[2]
    }
    pub fn mean(self) -> f64 {
        self.trace() * (1. / 3.)
    }

    pub fn deviator(self) -> Self {
        let mut values = self.0;
        for v in &mut values[..3] {
            *v -= self.mean();
        }
        Self(values)
    }

    /// Principal invariants `[trace, sum of principal minors, determinant]`.
    pub fn invariants(self) -> [f64; 3] {
        let [x, y, z, yz, xz, xy] = self.0;
        [
            self.trace(),
            x * y + y * z + x * z - xy * xy - yz * yz - xz * xz,
            x * y * z + 2. * xy * yz * xz - xy * xy * z - yz * yz * x - xz * xz * y,
        ]
    }

    /// Chrono's `[J1,J2,J3]`, with nonnegative second deviatoric invariant.
    pub fn deviatoric_invariants(self) -> [f64; 3] {
        let [a, b, c] = self.invariants();
        [
            0.,
            (a * a / 3. - b).max(0.),
            a * a * a * (2. / 27.) - a * b / 3. + c,
        ]
    }

    pub fn von_mises(self) -> f64 {
        let [x, y, z, yz, xz, xy] = self.0;
        (0.5 * ((x - y).powi(2) + (y - z).powi(2) + (z - x).powi(2))
            + 3. * (xy * xy + xz * xz + yz * yz))
            .sqrt()
    }

    /// Normal component on an octahedral plane (the hydrostatic mean).
    pub fn octahedral_normal(self) -> f64 {
        self.mean()
    }

    pub fn octahedral_shear(self) -> f64 {
        (2. / 3. * self.deviatoric_invariants()[1]).sqrt()
    }

    /// Principal stresses or strains in Chrono's values-only order
    /// `[largest, smallest, middle]`. Uses the symmetric eigensolver so that
    /// isotropic tensors have three equal values even when the C++ closed
    /// form divides by zero. For paired axes and values use [Self::principal].
    pub fn principal_values(self) -> Option<[f64; 3]> {
        let ([low, middle, high], _) = self.principal()?;
        Some([high, low, middle])
    }

    /// Ascending values and their axes as columns. Direction signs are arbitrary.
    pub fn principal(self) -> Option<([f64; 3], [[f64; 3]; 3])> {
        symmetric_eigen(self.matrix())
    }

    /// Double contraction with strain, counting both symmetric shear entries.
    pub fn work(self, strain: Self) -> f64 {
        self.0
            .into_iter()
            .zip(strain.engineering())
            .map(|(s, e)| s * e)
            .sum()
    }
}
