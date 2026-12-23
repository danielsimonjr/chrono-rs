//! Von Mises plasticity on the Green–Lagrange strain, with its history in
//! the data of each integration point (ChFieldData).
//!
//! The multiphysics framework ships no plastic stress material. This one
//! uses only the hooks the framework defines for it:
//! CreateMaterialPointData gives each point its plastic strain εp,
//! ComputeStress runs the return map of ChContinuumPlasticVonMises on the
//! elastic guess E − εp and keeps the result as a trial, and
//! ComputeUpdateEndStep commits the trial. The tangent is the elastic C of
//! ChMaterial3DStressStVenant.
//!
//! The point data hold εp in engineering Voigt order xx, yy, zz, xy, yz,
//! xz (the order of `plasticity`), so shear entries are twice the tensor
//! components.

use super::{Elastic, Error, Matrix3, Modulus, Voigt};
use crate::plasticity::VonMises;

/// Values per point of one plastic material: εp in engineering order.
pub const PLASTIC_WIDTH: usize = 6;

/// St Venant–Kirchhoff elasticity with von Mises flow on E − εp and no
/// hardening.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VonMisesPlastic {
    elastic: Elastic,
    yield_strain: f64,
}

impl VonMisesPlastic {
    /// The elastic constants and a positive equivalent yield strain; the
    /// yield stress is 2 μ times this strain, as in
    /// ChContinuumPlasticVonMises.
    pub fn new(elastic: Elastic, yield_strain: f64) -> Result<Self, Error> {
        let m = Self {
            elastic,
            yield_strain,
        };
        m.law()?;
        Ok(m)
    }

    pub fn elastic(&self) -> &Elastic {
        &self.elastic
    }

    pub(super) fn elastic_mut(&mut self) -> &mut Elastic {
        &mut self.elastic
    }

    pub fn yield_strain(&self) -> f64 {
        self.yield_strain
    }

    fn law(&self) -> Result<VonMises, Error> {
        VonMises::from_lame(
            self.elastic.lame_first(),
            self.elastic.shear_modulus(),
            self.yield_strain,
        )
        .map_err(|_| Error::InvalidParameter)
    }

    /// ComputeStress from the right Cauchy–Green tensor C and the committed
    /// plastic strain; returns S and the trial plastic strain.
    pub(super) fn stress(
        &self,
        c: &Matrix3,
        committed: &[f64],
    ) -> Result<(Voigt, [f64; 6]), Error> {
        let committed: &[f64; PLASTIC_WIDTH] =
            committed.try_into().map_err(|_| Error::InvalidParameter)?;
        let e = [
            0.5 * (c[0][0] - 1.),
            0.5 * (c[1][1] - 1.),
            0.5 * (c[2][2] - 1.),
            c[0][1],
            c[1][2],
            c[0][2],
        ];
        let guess = std::array::from_fn(|i| e[i] - committed[i]);
        let state = self
            .law()?
            .trial(guess)
            .map_err(|_| Error::InvalidDeformation)?;
        let s = state.stress;
        let trial = std::array::from_fn(|i| committed[i] + state.plastic[i]);
        if !trial.iter().all(|v: &f64| v.is_finite()) {
            return Err(Error::InvalidDeformation);
        }
        Ok(([s[0], s[1], s[2], s[4], s[5], s[3]], trial))
    }

    /// ComputeTangentModulus: the elastic C, whatever the history.
    pub(super) fn tangent(&self) -> Modulus {
        self.elastic.stress_strain_matrix()
    }
}
