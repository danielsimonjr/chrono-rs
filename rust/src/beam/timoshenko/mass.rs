// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChBeamSectionTimoshenkoAdvancedGeneric transport and Rayleigh end blocks.
use super::{Cholesky, Element, Law, Matrices, Matrix};

/// Per-unit-length first moments and inertia about a rotated Y/Z frame.
/// Set rotation and center to zero to supply centerline properties directly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassReference {
    pub mass_per_length: f64,
    /// Jyy, Jzz and Jyz. The off-diagonal tensor entry is -Jyz.
    pub moments: [f64; 3],
    /// Angle about the positive local X axis, in radians.
    pub rotation: f64,
    /// Qy and Qz, the integrals of density times Z and Y respectively.
    pub first_moments: [f64; 2],
    /// Y and Z origin offsets from the centerline.
    pub center: [f64; 2],
}

fn mass_law(mu: f64, [yy, zz, yz]: [f64; 3], [qy, qz]: [f64; 2]) -> Option<Law> {
    let m = Matrix([
        [mu, 0., 0., 0., qy, -qz],
        [0., mu, 0., -qy, 0., 0.],
        [0., 0., mu, qz, 0., 0.],
        [0., -qy, qz, yy + zz, 0., 0.],
        [qy, 0., 0., 0., yy, -yz],
        [-qz, 0., 0., 0., -yz, zz],
    ]);
    Cholesky::new(m.0.as_flattened()).ok()?;
    Some(m)
}

pub(super) fn density(m: &Law) -> f64 {
    (m.0[0][0] + m.0[1][1] + m.0[2][2]) / 3.
}

impl MassReference {
    /// Convert a translated, rotated inertia to the centerline mass law.
    /// Includes the first moment terms even if the origin differs from
    /// the actual center of mass.
    pub fn matrix(self) -> Option<Law> {
        let mu = self.mass_per_length;
        let [y, z] = self.center;
        let [a, b, d] = self.moments;
        let [u, v] = self.first_moments;
        let (s, c) = self.rotation.sin_cos();
        let (s2, c2) = (2. * self.rotation).sin_cos();
        let qy = c * u + s * v;
        let qz = c * v - s * u;
        mass_law(
            mu,
            [
                mu * z * z + 2. * z * qy + c * c * a + s * s * b + s2 * d,
                mu * y * y + 2. * y * qz + s * s * a + c * c * b - s2 * d,
                mu * y * z + y * qy + z * qz + 0.5 * s2 * (b - a) + c2 * d,
            ],
            [mu * z + qy, mu * y + qz],
        )
    }

    /// Recover Chrono's mass reference for a given Y/Z offset. The angle
    /// is estimated before correcting the first moments, so the recovered
    /// Jyz may remain nonzero. Only the standard rigid-section mass
    /// coefficients are read from a general FPM matrix.
    pub fn recover(m: Law, center: [f64; 2]) -> Option<Self> {
        Cholesky::new(m.0.as_flattened()).ok()?;
        let mu = density(&m);
        let [y, z] = center;
        let qy = m.0[0][4] - mu * z;
        let qz = -m.0[0][5] - mu * y;
        let yy = m.0[4][4] - mu * z * z;
        let zz = m.0[5][5] - mu * y * y;
        let tyz = m.0[4][5] + mu * z * y;
        let yz = -tyz;
        let h = (zz - yy) * 0.5;
        let rotation = if h == 0. && yz == 0. {
            0.
        } else {
            -0.5 * tyz.atan2(h)
        };
        let (s, c) = rotation.sin_cos();
        let (s2, c2) = (2. * rotation).sin_cos();
        let a = yy - 2. * z * qy;
        let b = zz - 2. * y * qz;
        let d = yz - y * qy - z * qz;
        let moments = [
            c * c * a + s * s * b - s2 * d,
            s * s * a + c * c * b + s2 * d,
            0.5 * s2 * (a - b) + c2 * d,
        ];
        let first_moments = [c * qy - s * qz, s * qy + c * qz];
        moments
            .into_iter()
            .chain(first_moments)
            .chain([mu, rotation])
            .all(f64::is_finite)
            .then_some(Self {
                mass_per_length: mu,
                moments,
                rotation,
                first_moments,
                center,
            })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Lumping {
    /// Set separately from Qy and Qz, just as in ChBeamSectionRayleigh.
    pub center: [f64; 2],
    /// Additional transverse inertia divided by mass per unit length.
    pub artificial_inertia: f64,
}
impl Default for Lumping {
    fn default() -> Self {
        Self {
            center: [0.; 2],
            artificial_inertia: 1. / 500.,
        }
    }
}

impl Element {
    /// Assemble with Rayleigh mass blocks instead of consistent mass.
    /// The returned mass includes the L/2 multiplier omitted by Chrono's
    /// GetKRMmatricesLocal; mass-proportional damping uses this same mass.
    pub fn lumped_matrices(&self, ends: [Lumping; 2]) -> Option<Matrices> {
        let mut mass = Matrix([[0.; 12]; 12]);
        for (i, option) in ends.into_iter().enumerate() {
            let [y, z] = option.center;
            let factor = option.artificial_inertia;
            if factor < 0. || !factor.is_finite() {
                return None;
            }
            let m = &self.ends[i].mass;
            let mu = density(m);
            let mut block = mass_law(mu, [m.0[4][4], m.0[5][5], -m.0[4][5]], [mu * z, mu * y])?;
            for j in [4, 5] {
                block.0[j][j] += factor * mu;
            }
            for (r, row) in block.0.into_iter().enumerate() {
                for (c, value) in row.into_iter().enumerate() {
                    mass.0[6 * i + r][6 * i + c] = value * (self.length * 0.5);
                }
            }
        }
        self.integrate(Some(mass))
    }
}
