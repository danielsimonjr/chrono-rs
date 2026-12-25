//! Mass-less spring-damper between two FEA nodes, following Chrono's
//! `ChElementSpring`. Positions are in metres, the spring coefficient in N/m
//! and the damping coefficient in N s/m. The element carries no mass, so the
//! mass factor of the KRM matrix has no effect.
//!
//! The tangent stiffness adds a geometric term
//! `Kfactor k (L - L0) / L0 (I - d d^T)`, with the rest length `L0` in the
//! denominator, as Chrono does. The exact derivative of the force would use
//! the current length `L`, so the tangent matches finite differences of the
//! force only while `L = L0`. Chrono divides by the rest length without a
//! check, so two nodes created at the same point give non-finite matrices;
//! this port rejects such a reference with [`Error::Degenerate`].

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A coefficient is negative or not finite.
    InvalidCoefficient,
    /// A position or velocity is not finite.
    InvalidInput,
    /// The two reference positions coincide.
    Degenerate,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidCoefficient => "invalid spring or damping coefficient",
            Self::InvalidInput => "invalid position, velocity or factor",
            Self::Degenerate => "spring nodes coincide in the reference shape",
        })
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    reference: [Vec3; 2],
    stiffness: f64,
    damping: f64,
}

impl Spring {
    /// Coefficient of `ChElementSpring::ChElementSpring`.
    pub const DEFAULT_STIFFNESS: f64 = 1.0;
    /// Damping coefficient of `ChElementSpring::ChElementSpring`.
    pub const DEFAULT_DAMPING: f64 = 0.01;

    /// `reference` are the initial node positions that define the rest length.
    pub fn new(reference: [Vec3; 2], stiffness: f64, damping: f64) -> Result<Self, Error> {
        if ![stiffness, damping]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
        {
            return Err(Error::InvalidCoefficient);
        }
        if !reference.iter().all(|p| p.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let spring = Self {
            reference,
            stiffness,
            damping,
        };
        let rest = spring.rest_length();
        if rest.is_finite() && rest > 0. {
            Ok(spring)
        } else {
            Err(Error::Degenerate)
        }
    }

    /// `GetSpringCoefficient`, in N/m.
    pub fn stiffness(&self) -> f64 {
        self.stiffness
    }

    /// `GetDampingCoefficient`, in N s/m.
    pub fn damping(&self) -> f64 {
        self.damping
    }

    /// `GetNode(n)`: the reference position of node `n` (0 or 1); `None`
    /// beyond.
    pub fn node(&self, n: usize) -> Option<Vec3> {
        self.reference.get(n).copied()
    }

    pub fn rest_length(&self) -> f64 {
        (self.reference[1] - self.reference[0]).norm()
    }

    /// Node positions as `GetStateBlock` returns them (world frame).
    pub fn state_block(positions: [Vec3; 2]) -> [f64; 6] {
        [
            positions[0].x,
            positions[0].y,
            positions[0].z,
            positions[1].x,
            positions[1].y,
            positions[1].z,
        ]
    }

    fn check(positions: &[Vec3; 2], velocities: &[Vec3; 2]) -> Result<(), Error> {
        if positions.iter().chain(velocities).all(|v| v.is_finite()) {
            Ok(())
        } else {
            Err(Error::InvalidInput)
        }
    }

    /// Axial force in newtons, positive in tension: `k (L - L0) + r dL/dt`.
    pub fn current_force(&self, positions: [Vec3; 2], velocities: [Vec3; 2]) -> Result<f64, Error> {
        Self::check(&positions, &velocities)?;
        let along = positions[1] - positions[0];
        let dir = along.normalized();
        let rate = (velocities[1] - velocities[0]).dot(dir);
        Ok(self.stiffness * (along.norm() - self.rest_length()) + self.damping * rate)
    }

    /// Forces on the two nodes: the first is pulled along the spring axis by
    /// the tension, the second is pushed the opposite way.
    pub fn internal_forces(
        &self,
        positions: [Vec3; 2],
        velocities: [Vec3; 2],
    ) -> Result<[Vec3; 2], Error> {
        let force = self.current_force(positions, velocities)?;
        let dir = (positions[1] - positions[0]).normalized();
        Ok([dir * force, -dir * force])
    }

    /// `ComputeKRMmatricesGlobal`: `(k Kfactor + r Rfactor) V` blocks plus the
    /// geometric term, with `V = d d^T`. The matrix is row-major.
    pub fn krm(
        &self,
        positions: [Vec3; 2],
        kfactor: f64,
        rfactor: f64,
        _mfactor: f64,
    ) -> Result<[[f64; 6]; 6], Error> {
        Self::check(&positions, &[Vec3::ZERO; 2])?;
        if !kfactor.is_finite() || !rfactor.is_finite() {
            return Err(Error::InvalidInput);
        }
        let along = positions[1] - positions[0];
        let dir = along.normalized();
        let d = [dir.x, dir.y, dir.z];
        let common = self.stiffness * kfactor + self.damping * rfactor;
        let rest = self.rest_length();
        let tension = self.stiffness * (along.norm() - rest);
        let mut h = [[0.; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                let v = d[i] * d[j];
                let identity = if i == j { 1. } else { 0. };
                let block = common * v + kfactor * (tension / rest) * (identity - v);
                h[i][j] = block;
                h[i + 3][j + 3] = block;
                h[i][j + 3] = -block;
                h[i + 3][j] = -block;
            }
        }
        Ok(h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spring() -> Spring {
        Spring::new([Vec3::ZERO, Vec3::new(2., 0., 0.)], 30., 0.5).unwrap()
    }

    #[test]
    fn force_follows_stretch_and_rate() {
        let s = spring();
        let rest = [Vec3::ZERO, Vec3::new(2., 0., 0.)];
        assert_eq!(
            s.internal_forces(rest, [Vec3::ZERO; 2]).unwrap(),
            [Vec3::ZERO; 2]
        );
        let stretched = [Vec3::ZERO, Vec3::new(2.5, 0., 0.)];
        let moving = [Vec3::ZERO, Vec3::new(0.4, 1., 0.)];
        let f = s.internal_forces(stretched, moving).unwrap();
        assert!((f[0].x - (30. * 0.5 + 0.5 * 0.4)).abs() < 1e-13);
        assert_eq!(f[1], -f[0]);
        assert!((s.current_force(stretched, moving).unwrap() - 15.2).abs() < 1e-13);
    }

    #[test]
    fn tangent_matches_force_differences_at_the_rest_length() {
        let s = spring();
        let q = crate::math::Quat::from_axis_angle(Vec3::new(1., 2., -2.) / 3., 1.1);
        let rest = [q.rotate(Vec3::ZERO), q.rotate(Vec3::new(2., 0., 0.))];
        let h = s.krm(rest, 1., 0., 0.).unwrap();
        let eps = 1e-6;
        for col in 0..6 {
            let mut plus = rest;
            let mut minus = rest;
            let step = [Vec3::X, Vec3::Y, Vec3::Z][col % 3] * eps;
            plus[col / 3] += step;
            minus[col / 3] -= step;
            let up = s.internal_forces(plus, [Vec3::ZERO; 2]).unwrap();
            let down = s.internal_forces(minus, [Vec3::ZERO; 2]).unwrap();
            for row in 0..6 {
                let df = (down[row / 3] - up[row / 3]) / (2. * eps);
                let expected = [df.x, df.y, df.z][row % 3];
                assert!((h[row][col] - expected).abs() < 1e-7, "{row},{col}");
                assert_eq!(h[row][col], h[col][row]);
            }
        }
    }

    #[test]
    fn invalid_input_is_rejected() {
        let two = [Vec3::ZERO, Vec3::X];
        assert_eq!(
            Spring::new(two, -1., 0.).unwrap_err(),
            Error::InvalidCoefficient
        );
        assert_eq!(
            Spring::new(two, 1., f64::NAN).unwrap_err(),
            Error::InvalidCoefficient
        );
        assert_eq!(
            Spring::new([Vec3::X; 2], 1., 0.).unwrap_err(),
            Error::Degenerate
        );
        assert_eq!(
            Spring::new([Vec3::ZERO, Vec3::new(f64::NAN, 0., 0.)], 1., 0.).unwrap_err(),
            Error::InvalidInput
        );
        let s = spring();
        assert!(s.krm(two, f64::INFINITY, 0., 0.).is_err());
        assert!(s
            .internal_forces([Vec3::ZERO, Vec3::new(f64::NAN, 0., 0.)], [Vec3::ZERO; 2])
            .is_err());
    }
}
